#!/usr/bin/env python3
"""Navigation test for any of the three mapping systems. Start the system with sim:=true first, rbi_bot standing still.

  navigation_test.py [tour] [picture.png] [--traffic]
--traffic: fail if no traffic is running; without it, traffic is checked only if its node is found
tours: short (30 m), loop (about 95 m through aisles and across traffic, back to the start),
       east, west (40 m along the two forklift lanes; start with x:=-24.5 y:=1.4 yaw:=0 or x:=16.2 y:=-1 yaw:=3.1416),
       lanes (about 130 m along the forklift and tugger lanes)
Drives the tour with Nav2 and compares position and map with the true warehouse. Truth is used for judging only.
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_warehouse'), 'lib', 'rbi_bot_warehouse'))
from warehouse_layout import VEHICLES, gap, static_boxes  # noqa: E402

# None: back to the start
TOURS = {'short': [(-22.0, -10.0), (-21.5, -3.0), (-22.0, -12.0), None],
         'loop': [(-17.0, -14.7), (0.0, -14.7), (13.2, -13.0), (13.2, -3.8), (0.0, -3.8), (-15.5, -3.8), (-22.0, -9.0), None],
         'east': [(16.2, -1.0)], 'west': [(-24.5, 1.4)],      # one pass along the forklift lanes
         'docks': [(-26.0, -11.0), (-25.4, -1.0), (-25.4, 4.5), (-24.6, -8.0), None],     # past the pallets in front of the dock doors
         'pallet': [(-28.0, 5.0), (-28.0, 0.0)],     # an empty pallet, 15 cm high, in the way; start with x:=-28 y:=-0.8 yaw:=1.5708
         'lanes': [(-20.0, -8.0), (-18.0, 1.4), (13.0, 1.4), (15.0, 11.7), (-16.0, 11.7), (-21.0, 0.0), None]}
ROBOT = (0.98, 0.70, 0.01)     # length, width, middle ahead of base_footprint


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Test(Node):
    def __init__(self):
        super().__init__('rbi_bot_navigation_test')
        self.truth = self.map = self.home = None
        self.plan, self.tracks = None, ''
        self.history, self.moving, self.visible = [], [], []
        self.hits, self.vehicles, self.failed = [], {}, 0
        self.first, self.moved = {}, {}      # vehicles: first position, largest distance from it
        self.path, self.last, self.errors, self.close, self.touched = 0.0, None, [], {}, {}
        self.min_static, self.track, self.seen, self.clock_wall, self.t = 99.0, [], 0, None, 0.0
        self.min_place = ''
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 5)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), latched)
        self.create_subscription(String, '/collisions', lambda m: setattr(self, 'hits', json.loads(m.data)['hits']), latched)
        self.create_subscription(PointCloud2, '/moving_objects', self.on_moving, 5)
        self.create_subscription(PointCloud2, '/moving_objects/tracks', self.on_tracks, 5)
        self.create_subscription(Path, '/plan', lambda m: setattr(self, 'plan', m), 1)
        for n in [*VEHICLES, 'tugger_cart']:
            self.create_subscription(Odometry, f'/traffic/{n}/pose', lambda m, n=n: self.on_vehicle(n, m), 1)
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.boxes = static_boxes()
        self.create_timer(0.1, self.judge)

    def check(self, ok, text):
        self.failed += not ok
        print(('PASS  ' if ok else 'FAIL  ') + text, flush=True)

    def on_vehicle(self, name, msg):
        self.vehicles[name] = msg
        p = msg.pose.pose.position
        self.first.setdefault(name, (p.x, p.y))
        self.moved[name] = max(self.moved.get(name, 0.0), math.dist((p.x, p.y), self.first[name]))

    def judge_traffic(self):
        names = [*VEHICLES, 'tugger_cart']
        silent, moved = [n for n in names if n not in self.vehicles], [n for n in names if self.moved.get(n, 0) > 0.5]
        gap_text = min((g[0], n) for n, g in self.close.items()) if self.close else '-'
        self.check(not silent and moved, f'traffic: {len(moved)} of {len(names)} vehicles moved, no data from {silent or "none"}, closest gap {gap_text}')

    def on_moving(self, msg):
        self.seen += msg.width > 0
        p = np.frombuffer(msg.data, np.float32).reshape(-1, 3)
        self.moving = p[p[:, 2] == 0][:, :2]      # odom frame

    def on_tracks(self, msg):
        """Text with the area and speed of the vehicles as the robot sees them, in true coordinates (odometry drift ignored)."""
        p, out = np.frombuffer(msg.data, np.float32).reshape(-1, msg.point_step // 4)[:, :4], []
        if self.home is None:
            return
        c, s = math.cos(self.home[2]), math.sin(self.home[2])
        for v in np.unique(p[:, 2:], axis=0):
            q = p[(p[:, 2:] == v).all(1)]
            x, y = self.to_world(q[:, 0], q[:, 1])
            out.append(f'x {x.min():.1f}..{x.max():.1f} y {y.min():.1f}..{y.max():.1f} v ({c * v[0] - s * v[1]:.1f}, {s * v[0] + c * v[1]:.1f})')
        self.tracks = '; '.join(out)

    def ahead(self):
        """Planned position about 2 m ahead."""
        if self.plan is None or len(self.plan.poses) < 2:
            return '-'
        q = self.plan.poses[min(20, len(self.plan.poses) - 1)].pose.position
        return '({:.1f}, {:.1f})'.format(*self.to_world(q.x, q.y))

    def on_truth(self, msg):
        self.truth = msg
        if self.home is None:     # the map starts where the robot starts
            self.home = self.pose()
        self.t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def pose(self):
        p = self.truth.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def judge(self):
        """Ten times per second: distances and error of the robot's own idea of its position."""
        if self.truth is None:
            return
        x, y, yaw = self.pose()
        if self.last:
            self.path += math.dist((x, y), self.last)
        self.last = (x, y)
        around = []
        body = (x + ROBOT[2] * math.cos(yaw), y + ROBOT[2] * math.sin(yaw), yaw, *ROBOT[:2])
        near = min((gap(body, b), n) for n, b in self.boxes.items() if abs(b[0] - x) < b[3] / 2 + 2 and abs(b[1] - y) < b[4] / 2 + 2) \
            if any(abs(b[0] - x) < b[3] / 2 + 2 and abs(b[1] - y) < b[4] / 2 + 2 for b in self.boxes.values()) else (99.0, '')
        if near[0] < self.min_static:
            self.min_static, self.min_place = near[0], f'at {near[1]}, rbi_bot at ({x:.1f}, {y:.1f}, {math.degrees(yaw):.0f} deg)'
        for n, m in self.vehicles.items():
            p = m.pose.pose
            size = VEHICLES['tugger']['trailer'][1:] if n == 'tugger_cart' else VEHICLES[n]['size']
            g = gap(body, (p.position.x, p.position.y, yaw_of(p.orientation), *size))
            if g < 7:
                around.append(f'{n} {g:.1f} m away, {self.side(m, x, y, yaw):+.0f} deg')
                v = m.twist.twist.linear
                if g < 6 and abs(self.side(m, x, y, yaw)) < 38 and math.hypot(v.x, v.y) > 0.4:
                    self.visible.append(len(self.moving) > 0)
            if g < 0.02 and n not in self.touched:
                self.touched[n] = f'at {self.t:.0f} s in ({x:.1f}, {y:.1f})'
            if g < self.close.get(n, (99,))[0]:
                self.close[n] = (round(g, 2), round(self.t, 1), round(x, 1), round(y, 1))
        v = self.truth.twist.twist
        self.history.append(f'{self.t:.1f} s ({x:.1f}, {y:.1f}) heading {math.degrees(yaw):.0f}, {v.linear.x:+.2f} m/s, {v.angular.z:+.2f} rad/s | '
                            f'{"; ".join(around) or "nothing near"} | sees: {self.tracks or "-"} | plan {self.ahead()}')
        try:
            stamp = self.tf.get_latest_common_time('map', 'base_footprint')
            tf = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            return
        if abs(self.t - stamp.nanoseconds * 1e-9) < 0.06:
            mx, my = self.to_world(tf.translation.x, tf.translation.y)
            self.errors.append(math.dist((mx, my), (x, y)))
            self.track.append((x, y, mx, my, self.t, yaw))

    @staticmethod
    def side(m, x, y, yaw):
        """Direction of the vehicle's centre from straight ahead; the camera sees 45 deg to each side."""
        a = math.atan2(m.pose.pose.position.y - y, m.pose.pose.position.x - x) - yaw
        return math.degrees(math.atan2(math.sin(a), math.cos(a)))

    def to_world(self, x, y):
        c, s = math.cos(self.home[2]), math.sin(self.home[2])
        return self.home[0] + c * x - s * y, self.home[1] + s * x + c * y

    def to_map(self, x, y):
        c, s = math.cos(self.home[2]), math.sin(self.home[2])
        x, y = x - self.home[0], y - self.home[1]
        return c * x + s * y, -s * x + c * y

    def spin(self, seconds):
        end = self.t + seconds
        wall = time.monotonic()
        while (self.truth is None or self.t < end) and time.monotonic() - wall < 8 * seconds + 30:
            rclpy.spin_once(self, timeout_sec=0.05)

    def go(self, x, y, heading, limit):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        mx, my = self.to_map(x, y)
        goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
        yaw = heading - self.home[2]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        start, feedback = self.t, {}
        send = self.nav.send_goal_async(goal, feedback_callback=lambda f: feedback.update(r=f.feedback.number_of_recoveries))
        while not send.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not send.result().accepted:
            return False, 'not accepted'
        result = send.result().get_result_async()
        while not result.done() and self.t - start < limit and not self.hits and not self.touched:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not result.done():
            send.result().cancel_goal_async()
            return False, 'collision' if self.touched or self.hits else f'not finished in {limit:.0f} s'
        ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
        return ok, f'{self.t - start:.0f} s, {feedback.get("r", 0)} recoveries'

    def tour(self, name, picture, traffic):
        self.spin(1)
        if not self.nav.wait_for_server(timeout_sec=30):
            self.check(False, 'Nav2 did not start')
            return
        wall = time.monotonic()
        while (self.map is None or not self.errors) and time.monotonic() - wall < 60:
            rclpy.spin_once(self, timeout_sec=0.1)
        ready = self.map is not None and bool(self.errors)
        self.check(ready, 'map and position are there')
        if not ready:
            return
        self.spin(3)
        begin, wall, self.path = self.t, time.monotonic(), 0.0
        points = [p or self.home[:2] for p in TOURS[name]]
        here, reached = self.pose()[:2], 0
        for i, p in enumerate(points):
            after = points[i + 1] if i + 1 < len(points) else None
            heading = math.atan2(after[1] - p[1], after[0] - p[0]) if after else self.home[2]
            ok, text = self.go(*p, heading, 40 + math.dist(here, p) * 4)
            here = self.pose()[:2]
            reached += ok and math.dist(here, p) < 1.0
            print(f'      goal {i + 1} ({p[0]:.1f}, {p[1]:.1f}): {"reached" if ok else "FAILED"}, {text}, true distance {math.dist(here, p):.2f} m, '
                  f'position error {self.errors[-1]:.2f} m', flush=True)
            if not ok and not self.hits and not self.touched:
                print('      the last 12 seconds of it:\n        ' + '\n        '.join(self.history[-120::12]), flush=True)
            traffic = traffic or self.count_publishers('/traffic/state') > 0
            if self.hits or self.touched:      # pushed by a vehicle: nothing after this would be meaningful
                self.check(False, f'collision {self.touched} {self.hits[:1]}')
                print('      the 13 seconds before it:\n        ' + '\n        '.join(self.history[-130::5]))
                return
        self.spin(3)
        for _ in range(2):      # seeing the start again corrects the position; use that, as the robot itself would
            tf = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
            if TOURS[name][-1] is None and math.hypot(tf.translation.x, tf.translation.y) > 0.2:
                print('      corrected position at the start:', self.go(*points[-1], self.home[2], 40))
                self.spin(3)
        print(f'      drove {self.path:.0f} m in {self.t - begin:.0f} s, simulation speed {(self.t - begin) / (time.monotonic() - wall):.2f} x')
        self.check(reached == len(points), f'{reached} of {len(points)} goals reached')
        self.check(not self.hits, f'collisions: {len(self.hits)} {sorted(set(self.hits))[:4] or ""}')
        self.check(self.min_static > 0.05, f'smallest gap to walls, racks and machines {self.min_static:.2f} m (over 0.05) {self.min_place}')
        if traffic:
            self.judge_traffic()
        if self.close:
            print(f'      smallest gaps to vehicles (m, time, place): { {n: g for n, g in self.close.items() if g[0] < 4} }; '
                  f'detected in {100 * np.mean(self.visible or [0]):.0f}% of {len(self.visible) / 10:.0f} s with a moving vehicle in front within 6 m')
        for n, text in self.touched.items():
            print(f'      touched {n}: {text}')
        e = np.array(self.errors)
        self.check(e.max() < 1.0 and (e[-1] < 0.25 or TOURS[name][-1] is not None),
                   f'position error: median {np.median(e):.2f}, largest {e.max():.2f} (under 1.0), end {e[-1]:.2f} m (under 0.25 after a return)')
        x, y, _ = self.pose()
        if TOURS[name][-1] is None:
            self.check(math.dist((x, y), self.home[:2]) < 0.35, f'back at the start: {math.dist((x, y), self.home[:2]):.2f} m away (under 0.35)')
        self.judge_map(picture)

    def judge_map(self, picture):
        m = self.map
        g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        r, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        iy, ix = np.nonzero(g > 50)
        wx, wy = self.to_world(ox + (ix + 0.5) * r, oy + (iy + 0.5) * r)
        off = np.full(len(wx), 99.0)
        for (x, y, _, a, b) in self.boxes.values():     # distance to the solid shape, 0 inside
            off = np.minimum(off, np.hypot(np.maximum(np.abs(wx - x) - a / 2, 0), np.maximum(np.abs(wy - y) - b / 2, 0)))
        fx, fy = np.nonzero(g == 0)[::-1]
        self.check(len(off) > 200 and np.mean(off < 0.25) > 0.9, f'map: {100 * np.mean(off < 0.25):.0f}% of {len(off)} occupied cells are within 0.25 m of '
                   f'real objects (over 90%), {100 * np.mean(off > 0.6):.1f}% are false, {len(fx) * r * r:.0f} m2 free floor')
        if picture:
            from PIL import Image, ImageDraw
            k = 20
            im = Image.new('RGB', (60 * k, 40 * k), (120, 120, 120))
            d = ImageDraw.Draw(im)

            def px(x, y):
                return (x + 30) * k, (20 - y) * k
            for a, b, c in ((*self.to_world(ox + (fx + 0.5) * r, oy + (fy + 0.5) * r), (235, 235, 235)), (wx, wy, (0, 0, 0))):
                for p in zip(*px(a, b)):
                    d.rectangle([p[0] - .5, p[1] - .5, p[0] + .5, p[1] + .5], fill=c)
            for x, y, _, a, b in self.boxes.values():
                d.rectangle([*px(x - a / 2, y + b / 2), *px(x + a / 2, y - b / 2)], outline=(60, 110, 230))
            t = np.array(self.track)
            d.line([px(*p) for p in t[:, :2]], fill=(0, 160, 60), width=2)
            d.line([px(*p) for p in t[:, 2:4]], fill=(230, 60, 30), width=1)
            im.save(picture)
            np.save(picture + '.npy', t)


def main():
    args = [a for a in sys.argv[1:] if a != '--traffic']
    name = args[0] if args else 'loop'
    rclpy.init()
    test = Test()
    test.tour(name, args[1] if len(args) > 1 else None, '--traffic' in sys.argv)
    print(f'\nNAVIGATION TEST {name.upper()} {"FAILED" if test.failed else "PASSED"}')
    sys.exit(1 if test.failed else 0)


if __name__ == '__main__':
    main()
