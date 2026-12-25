#!/usr/bin/env python3
"""Drives the forklift, the transport AMR and the tugger with its cart on fixed routes (simulation only).

The vehicles brake for each other and wait at crossings, but they ignore rbi_bot on purpose:
rbi_bot has to see them and replan its path. They use Gazebo's true positions.
/traffic/state (String, JSON): distance driven and what each vehicle is doing.
"""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from warehouse_layout import VEHICLES, ZONES, Route, gap

SIDE = 0.30       # m, free space kept beside the path
STOP_GAP = 0.70   # m, free space kept in front when waiting


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Vehicle:
    def __init__(self, name, cfg):
        self.name, self.cfg = name, cfg
        self.route = Route(cfg['route'], cfg['radius'])
        self.s, self.v, self.driven = cfg['start'], 0.0, 0.0
        self.trailer = cfg.get('trailer')
        self.state, self.waiting, self.done = 'starting', 0.0, None
        self.stops = [(self.route.nearest(x, y), t) for x, y, t in cfg['stops']]
        # highest speed along the route: slow in corners, braking in time before them
        self.step = 0.1
        n = int(self.route.length / self.step)
        top = np.array([min(cfg['speed'], cfg['turn_rate'] / max(self.route.curvature[self.route.index(i * self.step)], 1e-6))
                        for i in range(n)])
        for i in range(2 * n - 1, -1, -1):
            top[i % n] = min(top[i % n], math.sqrt(top[(i + 1) % n] ** 2 + cfg['brake'] * self.step))
        self.top = top

    def shapes(self, s):
        out = [(*self.route.pose(s), *self.cfg['size'])]
        if self.trailer:
            out.append((*self.route.pose(s - self.trailer[0]), *self.trailer[1:]))
        return out

    def plan(self, dt, obstacles, zones):
        """Moves the reference point along the route for dt seconds."""
        brake = self.cfg['brake']
        limit, state = float(self.top[int(self.s % self.route.length / self.step) % len(self.top)]), 'driving'
        for k, (stop, pause) in enumerate(self.stops):
            ahead = (stop - self.s) % self.route.length
            if self.done == k:
                if 1.0 < ahead < self.route.length - 1.0:
                    self.done = None
                continue
            if ahead < 0.05:
                self.waiting += dt
                limit, state = 0.0, 'loading'
                if self.waiting > pause:
                    self.done, self.waiting = k, 0.0
            else:
                limit = min(limit, max(0.05, math.sqrt(brake * ahead)))
        reach = self.v ** 2 / (2 * brake) + 0.3 * self.v + STOP_GAP + 0.6
        x, y, _ = self.route.pose(self.s)
        near = [(n, o) for n, o in obstacles if math.hypot(o[0] - x, o[1] - y) < reach + self.cfg['size'][0] / 2 + o[3] + SIDE]
        for ahead in np.arange(0.1, reach, 0.15):
            front = self.shapes(self.s + ahead)[0]
            blocked = next((n for n, o in near if gap(front, o) < SIDE), None)
            room = ahead - STOP_GAP
            if blocked is None:
                for zone, (x0, x1, y0, y1) in ZONES.items():
                    area = ((x0 + x1) / 2, (y0 + y1) / 2, 0.0, x1 - x0, y1 - y0)
                    if zones.get(zone, self.name) != self.name and gap(front, area) == 0:
                        blocked, room = f'crossing {zone}', ahead - 0.3
                        break
                    if gap(front, area) == 0:
                        zones[zone] = self.name
            if blocked:
                allowed = math.sqrt(2 * brake * max(0.0, room))
                if allowed < limit:
                    limit, state = allowed, f'waiting for {blocked}'
                break
        self.v = min(limit, self.v + self.cfg['accel'] * dt) if limit > self.v else max(limit, self.v - 1.5 * brake * dt)
        self.state = state
        self.s += self.v * dt
        self.driven += self.v * dt


class Traffic(Node):
    def __init__(self):
        super().__init__('warehouse_traffic')
        self.vehicles = [Vehicle(n, c) for n, c in VEHICLES.items()]
        self.names = [v.name for v in self.vehicles] + ['tugger_cart']
        self.real, self.zones, self.last, self.ticks = {}, {}, None, 0
        self.pub = {n: self.create_publisher(Twist, f'/traffic/{n}/cmd_vel', 1) for n in self.names}
        self.state = self.create_publisher(String, '/traffic/state', 1)
        for n in self.names:
            self.create_subscription(Odometry, f'/traffic/{n}/pose', lambda m, n=n: self.on_pose(n, m), 1)

    @staticmethod
    def flat(msg):
        p = msg.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def on_pose(self, name, msg):
        self.real[name] = self.flat(msg)
        if name == self.names[0] and len(self.real) == len(self.names):   # 20 times per simulated second
            now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.last is not None and 0 < now - self.last < 1.0:
                self.step(now - self.last)
            self.last = now

    def step(self, dt):
        shapes = {v.name: v.shapes(v.s) for v in self.vehicles}
        for zone, owner in list(self.zones.items()):
            x0, x1, y0, y1 = ZONES[zone]
            area = ((x0 + x1) / 2, (y0 + y1) / 2, 0.0, x1 - x0, y1 - y0)
            v = next(v for v in self.vehicles if v.name == owner)
            # keep it while inside or about to enter
            if all(gap(r, area) > 0 for a in (0.0, 1.0, 2.0) for r in v.shapes(v.s + a)):
                del self.zones[zone]
        for v in self.vehicles:
            obstacles = [(o, r) for o, rs in shapes.items() if o != v.name for r in rs]
            x, y, _ = v.route.pose(v.s)
            if math.dist((x, y), self.real[v.name][:2]) > 0.4:   # pushed away: let it return first
                v.v, v.state = 0.0, 'returning to its route'
            else:
                v.plan(dt, obstacles, self.zones)
            self.command(v.name, v, v.s)
            if v.trailer:
                self.command('tugger_cart', v, v.s - v.trailer[0])
        self.ticks += 1
        if self.ticks % 20 == 0:
            self.state.publish(String(data=json.dumps(
                {v.name: {'driven': round(v.driven, 1), 'route': round(v.route.length, 1), 'speed': round(v.v, 2),
                          'state': v.state} for v in self.vehicles})))

    def command(self, name, v, s):
        x, y, yaw = v.route.pose(s)
        rx, ry, ryaw = self.real[name]
        turn = wrap(v.route.pose(s + 0.1)[2] - v.route.pose(s - 0.1)[2]) / 0.2 * v.v
        vx, vy = v.v * math.cos(yaw) + 1.5 * (x - rx), v.v * math.sin(yaw) + 1.5 * (y - ry)
        msg = Twist()   # in the vehicle's own frame
        msg.linear.x = math.cos(ryaw) * vx + math.sin(ryaw) * vy
        msg.linear.y = -math.sin(ryaw) * vx + math.cos(ryaw) * vy
        msg.angular.z = turn + 1.5 * wrap(yaw - ryaw)
        self.pub[name].publish(msg)


def main():
    rclpy.init()
    node = Traffic()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
