#!/usr/bin/env python3
"""Sensors test. Start sim.launch.py first, rbi_bot standing still.

  sensors_test.py sensors [all|camera|lidar2d|lidar3d]   rates, TF, and measurements against the known warehouse
  sensors_test.py drive                                  drives about 20 m near the chargers and checks the odometry
Best place for 'sensors', in front of the control room:  x:=-26 y:=11 yaw:=1.5708
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
import tf2_ros
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, LaserScan, PointCloud2

sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_warehouse'), 'lib', 'rbi_bot_warehouse'))
from warehouse_layout import OBJECTS, RACK_HEIGHT, static_boxes  # noqa: E402

BASE = {'/wheel_odom': (Odometry, 50, 'odom'), '/odom': (Odometry, 50, 'odom'), '/imu/data': (Imu, 100, 'imu_link')}
SENSORS = {
    'camera': {'/camera/color/image_raw': (Image, 15, 'camera_optical_frame'),
               '/camera/depth/image_raw': (Image, 15, 'camera_optical_frame'),
               '/camera/color/camera_info': (CameraInfo, 15, 'camera_optical_frame')},
    'lidar2d': {'/scan': (LaserScan, 10, 'lidar2d_link'),      # with the normal RGB camera
                '/camera/color/image_raw/compressed': (CompressedImage, 15, 'camera_optical_frame'),
                '/camera/color/camera_info': (CameraInfo, 15, 'camera_optical_frame')},
    'lidar3d': {'/lidar3d/points': (PointCloud2, 10, 'lidar3d_link')}}
FLAT = ('office', 'cube', 'wall', 'pillar', 'charger')   # things with plain faces, good for comparing


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def expected(origin, angles, height):
    """Distance along the floor to the nearest known object that is higher than height, and whether it has plain faces."""
    best, flat = np.full(len(angles), np.inf), np.zeros(len(angles), bool)
    dx, dy = np.cos(angles) + 1e-12, np.sin(angles) + 1e-12
    for name, (x, y, _, a, b) in static_boxes().items():
        top = RACK_HEIGHT if name.startswith('rack') else 10 if name.startswith('wall') else OBJECTS[name][4]
        if top < height:
            continue
        tx = np.sort(np.stack([(x - a / 2 - origin[0]) / dx, (x + a / 2 - origin[0]) / dx]), axis=0)
        ty = np.sort(np.stack([(y - b / 2 - origin[1]) / dy, (y + b / 2 - origin[1]) / dy]), axis=0)
        near, far = np.maximum(tx[0], ty[0]), np.minimum(tx[1], ty[1])
        hit = (near < far) & (near > 0) & (near < best)
        best[hit], flat[hit] = near[hit], name.startswith(FLAT)
    return best, flat


class Test(Node):
    def __init__(self, topics):
        super().__init__('rbi_bot_sensors_test')
        self.stamps, self.last, self.truth, self.failed = {t: [] for t in topics}, {}, None, 0
        for t, (kind, _, _) in topics.items():
            self.create_subscription(kind, t, lambda m, t=t: self.on_data(t, m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth', lambda m: setattr(self, 'truth', m), 1)
        self.drive = self.create_publisher(Twist, '/cmd_vel', 1)
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)

    def on_data(self, topic, msg):
        self.stamps[topic].append(seconds(msg.header.stamp))
        self.last[topic] = msg

    def check(self, ok, text):
        self.failed += not ok
        print(('PASS  ' if ok else 'FAIL  ') + text, flush=True)

    def now(self):
        return seconds(self.truth.header.stamp) if self.truth else 0.0

    def run(self, duration, v=None, w=0.0):
        """Spins for a simulated duration, sending a drive command if v is given."""
        while self.truth is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        start, wall, send = self.now(), time.monotonic(), 0
        while self.now() - start < duration and time.monotonic() - wall < 6 * duration + 10:
            if v is not None and time.monotonic() > send:
                msg = Twist()
                msg.linear.x, msg.angular.z = float(v), float(w)
                self.drive.publish(msg)
                send = time.monotonic() + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)

    def pose(self, frame):
        """Rotation and position of a frame in base_footprint."""
        t = self.tf.lookup_transform('base_footprint', frame, Time()).transform
        x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
        return (np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]),
                np.array([t.translation.x, t.translation.y, t.translation.z]))

    def compare(self, name, points, height, limit):
        """Points in base_footprint against the known warehouse, seen from the first point's sensor position."""
        points, origin = points
        p = self.truth.pose.pose
        yaw = yaw_of(p.orientation)
        c, s = math.cos(yaw), math.sin(yaw)
        eye = (p.position.x + c * origin[0] - s * origin[1], p.position.y + s * origin[0] + c * origin[1])
        d = points[:, :2] - origin[:2]
        want, flat = expected(eye, np.arctan2(d[:, 1], d[:, 0]) + yaw, height)
        error = (np.hypot(d[:, 0], d[:, 1]) - want)[flat]
        if len(error) < 50:
            self.check(False, f'{name}: only {len(error)} points on known objects')
            return
        middle, spread = np.median(error), np.percentile(np.abs(error), 75)
        self.check(abs(middle) < limit and spread < 3 * limit, f'{name} against the known warehouse: median error {middle * 100:+.1f} cm, '
                   f'75% within {spread * 100:.1f} cm, {len(error)} points (median under {limit * 100:.0f} cm)')

    def sensors(self, topics, active):
        self.run(6.0)    # gyro calibration and start of all nodes
        for t in self.stamps:
            self.stamps[t].clear()
        begin, wall = self.now(), time.monotonic()
        self.run(8.0)
        print(f'      simulation speed {(self.now() - begin) / (time.monotonic() - wall):.2f} x real time')
        for t, (_, rate, frame) in topics.items():
            s = np.array(self.stamps[t])
            if len(s) < 5:
                self.check(False, f'{t}: no data')
                continue
            hz, gap = (len(s) - 1) / (s[-1] - s[0]), np.diff(s).max()
            ok = hz > 0.9 * rate and gap < 3.5 / rate and self.last[t].header.frame_id == frame
            self.check(ok, f'{t}: {hz:.1f} of {rate} Hz, longest gap {gap * 1000:.0f} ms, frame {self.last[t].header.frame_id}')
        publishers = sorted({i.node_name for i in self.get_publishers_info_by_topic('/tf')})
        self.check(publishers == ['rbi_bot_ekf', 'robot_state_publisher'], f'/tf publishers: {publishers}')
        frames = ['camera_optical_frame', 'lidar2d_link', 'lidar3d_link', 'imu_link', 'left_wheel', 'finger_rear']
        if active == 'lidar2d':
            frames.remove('lidar3d_link')
        missing = [f for f in frames if not self.tf.can_transform('odom', f, Time())]
        self.check(not missing, f'TF from odom to all sensors, wheels and gripper, missing: {missing or "none"}')
        q = self.last['/imu/data'].orientation if '/imu/data' in self.last else None
        if q:
            tilt = math.degrees(2 * math.asin(min(1, math.hypot(q.x, q.y))))
            self.check(tilt < 1.0, f'IMU tilt on the flat floor {tilt:.2f} deg (under 1)')

        if active in ('all', 'lidar2d') and '/scan' in self.last:
            m = self.last['/scan']
            r = np.array(m.ranges)
            a = m.angle_min + m.angle_increment * np.arange(len(r))
            blind = np.isinf(r)
            rot, at = self.pose('lidar2d_link')
            p = np.column_stack([r * np.cos(a), r * np.sin(a), 0 * a])[~blind] @ rot.T + at
            self.compare('2D lidar', (p, at), at[2], 0.03)
            print(f'      2D lidar: {np.mean(blind) * 360:.0f} deg without data: robot arm base and distances over {m.range_max:.0f} m')
        if active in ('all', 'lidar3d') and '/lidar3d/points' in self.last:
            m = self.last['/lidar3d/points']
            p = np.frombuffer(m.data, np.float32).reshape(-1, m.point_step // 4)[:, :3]
            rot, at = self.pose('lidar3d_link')
            p = p @ rot.T + at
            near = p[np.hypot(p[:, 0], p[:, 1]) < 5]
            floor = near[np.abs(near[:, 2]) < 0.10][:, 2]
            self.check(len(floor) > 300 and abs(np.median(floor)) < 0.02, f'3D lidar floor height {np.median(floor) * 100:+.1f} cm, {len(floor)} points (within 2)')
            tall = p[(p[:, 2] > 3.8) & (p[:, 2] < 6.0)]
            self.compare('3D lidar', (tall, at), 6.2, 0.05)
            print(f'      3D lidar: {m.width} points per scan')
        if active in ('all', 'camera') and '/camera/depth/image_raw' in self.last:
            m, info = self.last['/camera/depth/image_raw'], self.last['/camera/color/camera_info']
            z = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)[::3, ::3] / 1000.0
            v, u = np.mgrid[0:m.height:3, 0:m.width:3]
            k = info.k
            p = np.stack([(u - k[2]) / k[0] * z, (v - k[5]) / k[4] * z, z], -1)[z > 0]
            rot, at = self.pose('camera_optical_frame')
            p = p @ rot.T + at
            for low, high in ((0.8, 1.6), (1.6, 3.0)):
                f = p[(p[:, 0] > low) & (p[:, 0] < high) & (np.abs(p[:, 2]) < 0.12)][:, 2]
                height = np.median(f) if len(f) else 9
                self.check(len(f) > 300 and abs(height) < 0.02, f'camera floor height {low} to {high} m ahead: {height * 100:+.1f} cm, {len(f)} points (within 2)')
            self.compare('camera depth', (p[(p[:, 2] > 0.5) & (p[:, 2] < 1.2)], at), 1.5, 0.05)

    def odometry(self):
        self.run(5.0)

        def both():
            out = []
            for m in (self.truth, self.last['/odom'], self.last['/wheel_odom']):
                p = m.pose.pose
                out.append(np.array([p.position.x, p.position.y, yaw_of(p.orientation)]))
            return out
        a = both()
        path, last = 0.0, a[0]
        for duration, v, w in ((5, .4, 0), (20, .4, -.3), (4, .4, 0), (17, .4, -.3), (1.5, 0, 0)):
            begin = self.now()
            while self.now() - begin < duration:
                self.run(0.2, v, w)
                here = both()[0]
                path += math.dist(here[:2], last[:2])
                last = here
        b = both()

        def moved(p, q):
            c, s = math.cos(p[2]), math.sin(p[2])
            d = q - p
            return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], math.atan2(math.sin(d[2]), math.cos(d[2]))])
        t, o = moved(a[0], b[0]), moved(a[1], b[1])
        error, turn = math.dist(t[:2], o[:2]), math.degrees(abs(math.atan2(math.sin(t[2] - o[2]), math.cos(t[2] - o[2]))))
        self.check(path > 15 and error < 0.02 * path, f'odometry after {path:.1f} m with two full turns: {error * 100:.0f} cm off, '
                   f'{100 * error / path:.1f}% (under 2%)')
        self.check(turn < 2.0, f'direction {turn:.2f} deg off (under 2)')


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'sensors'
    active = sys.argv[2] if len(sys.argv) > 2 else 'all'
    topics = dict(BASE)
    if mode == 'sensors':
        for name, t in SENSORS.items():
            if active in ('all', name):
                topics.update(t)
    rclpy.init()
    test = Test(topics)
    if mode == 'sensors':
        test.sensors(topics, active)
    else:
        test.odometry()
    print(f'\nSENSORS TEST {mode.upper()} {active if mode == "sensors" else ""} {"PASSED" if not test.failed else "FAILED"}')
    sys.exit(1 if test.failed else 0)


if __name__ == '__main__':
    main()
