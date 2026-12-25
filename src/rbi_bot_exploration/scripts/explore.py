#!/usr/bin/env python3
"""rbi_bot explores the building by itself, drives back to its start and waits until the map is saved.

Works with each of the three mapping systems; needs /map, TF map -> base_footprint, /moving_objects/tracks and Nav2.
/exploration/state (JSON text, kept for late listeners): state (exploring, returning, saving, finished, stopped), goals, driven m, text
/exploration/markers: next place and remaining frontiers, for RViz
Parameters: max_time (s, then it drives home), map_file (a file that is rewritten when the map is saved; empty: do not wait)
"""
import json
import math
import signal
import os
import time

import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from planning import CELL, LOOK, STAND, Planner, coarse

AHEAD = 7.0           # m, rbi_bot is led along the way in pieces of this length
SOON = 2.5            # m before the end of a piece the next one is given, so that it does not stop
NEAR_ENOUGH = 4.0     # m: what is looked at from this close counts double
LOOKS = 8             # a frontier that stays unknown after this many looks (one per second) cannot be seen at all
STUCK = 25.0          # s without coming 0.5 m closer: this place is given up
HOME, TURNED = 0.20, 0.25     # m, rad


class Explorer(Node):
    def __init__(self):
        super().__init__('rbi_bot_explorer')
        self.max_time = self.declare_parameter('max_time', 1500.0).value
        self.file = os.path.expanduser(self.declare_parameter('map_file', '').value)
        self.state, self.goals, self.driven, self.last = 'exploring', 0, 0.0, None
        self.map = self.begin = self.target = self.drive = self.piece = None
        self.traffic, self.looked, self.avoid, self.tries = {}, {}, [], 0
        self.best, self.best_time, self.nothing, self.busy, self.returned = 1e9, 0.0, 0, False, 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.steps = 0
        self.status = self.create_publisher(String, '/exploration/state', latched)
        self.markers = self.create_publisher(Marker, '/exploration/markers', 1)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), latched)
        self.create_subscription(PointCloud2, '/moving_objects/tracks', self.on_tracks, 1)
        self.create_timer(1.0, self.step)

    # ---- what is known
    def pose(self):
        t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def on_tracks(self, msg):
        """Remembers where vehicles drive."""
        p = np.frombuffer(msg.data, np.float32).reshape(-1, msg.point_step // 4)
        p = p[np.hypot(p[:, 2], p[:, 3]) > 0.5]
        if msg.point_step // 4 > 5:
            p = p[p[:, 5] > 0.5]
        if not len(p):
            return
        try:
            t = self.tf.lookup_transform('map', msg.header.frame_id, Time()).transform
        except tf2_ros.TransformException:
            return
        a = 2 * math.atan2(t.rotation.z, t.rotation.w)
        x, y = (math.cos(a) * p[:, 0] - math.sin(a) * p[:, 1] + t.translation.x, math.sin(a) * p[:, 0] + math.cos(a) * p[:, 1] + t.translation.y)
        for c in set(zip(np.floor(y / 0.4).astype(int).tolist(), np.floor(x / 0.4).astype(int).tolist())):
            self.traffic[c] = self.traffic.get(c, 0) + 1

    def planner(self):
        info = self.map.info
        step = max(1, round(CELL / info.resolution))
        grid = coarse(np.array(self.map.data, np.int8).reshape(info.height, info.width), step)
        self.origin = np.array([info.origin.position.y, info.origin.position.x])
        self.size = step * info.resolution
        traffic, done = np.zeros(grid.shape, bool), np.zeros(grid.shape, bool)
        for mask, cells, size, least, wide in ((traffic, self.traffic, 0.4, 3, 2), (done, self.looked, CELL, LOOKS, 1)):
            for (a, b), n in cells.items():
                if n >= least:
                    i, j = self.cell(((a + 0.5) * size, (b + 0.5) * size))
                    mask[max(i - wide, 0):max(i + wide + 1, 0), max(j - wide, 0):max(j + wide + 1, 0)] = True
        return Planner(grid, traffic, done)

    def cell(self, yx):
        return tuple(np.floor((np.asarray(yx) - self.origin) / self.size).astype(int).tolist())

    def place(self, c):
        return (np.asarray(c) + 0.5) * self.size + self.origin        # y, x

    # ---- driving
    def send(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.piece, self.busy = (x, y), True
        mine = self.piece
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.accepted(f.result(), mine))

    def accepted(self, handle, mine):
        if mine is not self.piece:
            return
        self.drive = handle
        if handle.accepted:
            handle.get_result_async().add_done_callback(lambda f: self.ended(f.result().status, mine))
        else:
            self.ended(GoalStatus.STATUS_ABORTED, mine)

    def ended(self, status, mine):
        if mine is not self.piece:
            return                    # replaced by a newer one
        self.busy = False
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.tries += 1

    def first_step(self, plan, me, here):
        """A short drive to open floor. The map of a robot that has not moved yet is almost empty, and turning does not help:
        slam_toolbox takes a new scan only after 0.3 m."""
        cost = plan.ways(me)
        near = np.argwhere((cost > 1.0) & (cost < 4.0) & (plan.room > STAND - 0.15))
        if len(near):
            y, x = self.place(near[np.argmax(plan.room[near[:, 0], near[:, 1]] + 0.3 * cost[near[:, 0], near[:, 1]])])
        else:
            y, x = here[1] + 1.0 * math.sin(here[2]), here[0] + 1.0 * math.cos(here[2])
        self.steps += 1
        self.tell('exploring', f'first look around, step {self.steps}')
        self.send(x, y, math.atan2(y - here[1], x - here[0]))

    def lead(self, plan, here, end, yaw):
        """Leads rbi_bot along the way of the planner to the cell 'end'."""
        way = np.array([self.place(c) for c in plan.way(end)])[:, ::-1]
        far = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(way, axis=0).T))]) if len(way) > 1 else np.zeros(1)
        i = int(np.searchsorted(far, AHEAD))
        last = far[-1] <= AHEAD + 2.0
        if last:
            to = (*self.place(end)[::-1], yaw)
        else:
            j = min(i + 5, len(way) - 1)
            to = (*way[i], math.atan2(way[j][1] - way[i][1], way[j][0] - way[i][0]))
        if self.busy and self.piece is not None:
            left = math.dist(self.piece, here[:2])
            if math.dist(self.piece, to[:2]) < 0.6 or (left > SOON and not last and self.on_way(way, self.piece)):
                return far[-1]
        self.send(*to)
        return far[-1]

    @staticmethod
    def on_way(way, p):
        return np.hypot(*(way - np.asarray(p)).T).min() < 1.0

    # ---- once per second
    def step(self):
        if self.state in ('finished', 'stopped'):
            return
        if self.map is None or not self.nav.server_is_ready():
            return
        try:
            here = self.pose()
        except tf2_ros.TransformException:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.begin is None:
            self.begin = now
        if self.last is not None:
            self.driven += math.dist(here[:2], self.last)
        self.last = here[:2]
        if self.state == 'saving':
            if not self.file or os.path.exists(self.file) and os.path.getmtime(self.file) > self.returned:
                self.tell('finished', f'map saved, {now - self.begin:.0f} s')
            return
        plan = self.planner()
        me = self.cell((here[1], here[0]))
        if self.state == 'exploring':
            if now - self.begin > self.max_time:
                self.go_home('time is over')
            else:
                self.explore(plan, me, here, now)
        if self.state == 'returning':
            self.back(plan, me, here, now)

    def explore(self, plan, me, here, now):
        # what stays unknown although it was looked at long enough cannot be seen at all
        for c in plan.seen_from(me, LOOK):
            y, x = self.place(c)
            k = (int(np.floor(y / CELL)), int(np.floor(x / CELL)))
            self.looked[k] = self.looked.get(k, 0) + (2 if math.dist((x, y), here[:2]) < NEAR_ENOUGH else 1)
        if self.target is not None:
            to, seen = self.target
            left = math.dist(here[:2], to)
            if left < self.best - 0.5:
                self.best, self.best_time = left, now
            end = self.cell(to[::-1])
            inside = all(0 <= a < n for a, n in zip(end, plan.grid.shape))
            still = len(plan.seen_from(end, LOOK)) * CELL if inside else 0.0
            if self.tries >= 2 or now - self.best_time > STUCK:
                self.get_logger().info(f'Could not reach ({to[0]:.1f}, {to[1]:.1f})')
                self.avoid.append(to)
                self.target = None
            elif still < 0.35 * seen or left < 0.6 or not inside or plan.room[end] < STAND - 0.15:
                self.target = None        # seen already on the way there
        if self.target is None:
            found = plan.choose(me, here[2], [self.cell(a[::-1]) for a in self.avoid])
            if found is None:
                self.nothing += 1
                if self.steps < 5 and self.goals == 0:
                    if not self.busy:
                        self.first_step(plan, me, here)
                elif self.nothing >= 5:       # five new looks at the map
                    if self.avoid:            # one more chance: a vehicle may have stood there
                        self.avoid, self.nothing = [], 0
                        self.chances = getattr(self, 'chances', 0) + 1
                        if self.chances < 2:
                            return
                    self.go_home('nothing unknown is left that can be reached')
                return
            c, middle, gain = found
            y, x = self.place(c)
            my, mx = self.place(middle)
            if math.dist((x, y), here[:2]) < 0.7:
                self.nothing = 0
                return                    # it stands there already: look a little longer
            self.target, self.yaw = ((x, y), gain), math.atan2(my - y, mx - x)
            self.goals, self.nothing, self.tries, self.best, self.best_time = self.goals + 1, 0, 0, 1e9, now
            self.tell('exploring', f'goal {self.goals}: ({x:.1f}, {y:.1f}), {gain:.0f} m of open edge there, {plan.cost[c]:.0f} m to go')
            self.show(plan, (x, y))
        else:
            plan.ways(me)
        end = self.cell(self.target[0][::-1])
        if np.isfinite(plan.cost[end]):
            self.lead(plan, here, end, self.yaw)
        elif not self.busy:
            self.tries += 1

    def go_home(self, why):
        self.target, self.tries, self.best, self.best_time = None, 0, 1e9, self.get_clock().now().nanoseconds * 1e-9
        self.tell('returning', why)

    def back(self, plan, me, here, now):
        left = math.hypot(here[0], here[1])
        turn = abs(math.atan2(math.sin(here[2]), math.cos(here[2])))
        if left < HOME and turn < TURNED and not self.busy:
            self.returned = time.time()
            self.tell('saving', f'back at the start, {left:.2f} m beside it')
            return
        if left < self.best - 0.5:
            self.best, self.best_time = left, now
        if now - self.best_time > 240.0:
            self.tell('stopped', f'could not get back, {left:.1f} m are left')
            if self.drive is not None:
                self.drive.cancel_goal_async()
            return
        home = self.cell((0.0, 0.0))
        plan.ways(me)
        if np.isfinite(plan.cost[home]) and left > 3.0:
            self.lead(plan, here, home, 0.0)
        elif not self.busy or self.piece != (0.0, 0.0):
            self.send(0.0, 0.0, 0.0)

    # ---- for people
    def tell(self, state, text):
        self.state = state
        self.get_logger().info(f'{state}: {text}')
        self.status.publish(String(data=json.dumps({'state': state, 'goals': self.goals, 'driven': round(self.driven, 1), 'text': text})))

    def show(self, plan, to):
        m = Marker(type=Marker.POINTS, ns='frontiers')
        m.header.frame_id = 'map'
        m.scale.x = m.scale.y = 0.15
        m.color.r, m.color.g, m.color.a = 1.0, 0.6, 1.0
        m.pose.orientation.w = 1.0
        for e in plan.frontiers():
            m.points += [Point(x=float(x), y=float(y), z=0.05) for y, x in self.place(e)]
        self.markers.publish(m)
        g = Marker(type=Marker.CYLINDER, ns='next')
        g.header.frame_id = 'map'
        g.scale.x = g.scale.y = 0.6
        g.scale.z = 0.05
        g.color.g = g.color.a = 1.0
        g.pose.position.x, g.pose.position.y, g.pose.orientation.w = float(to[0]), float(to[1]), 1.0
        self.markers.publish(g)


def main():
    signal.alarm(25)       # it hung once while starting, before its first line of own code: then end, the launch file starts it again
    rclpy.init()
    node = Explorer()
    signal.alarm(0)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
