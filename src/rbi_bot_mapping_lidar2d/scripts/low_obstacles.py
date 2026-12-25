#!/usr/bin/env python3
"""Low things on the floor, such as empty pallets, from a normal RGB camera. The 2D lidar looks over them.

One picture has no distances. While rbi_bot drives, corners in the picture are followed; from the way they shift and
the known movement of the robot their position and height follow. Limits: nothing is found while standing still,
turning on the spot or on surfaces without any pattern. It adds to the lidar, it is not a safety sensor.

/camera/color/image_raw/compressed (JPEG) + camera_info -> /low_points     (every measured corner: x, y, height above the floor; odom frame; for tests)
                                         /low_obstacles  (all confirmed things so far; odom frame; for the costmap and the map)
"""
import os
import sys

import cv2
import numpy as np
import rclpy
import tf2_ros
from ament_index_python.packages import get_package_prefix
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan, PointCloud2
from std_msgs.msg import Header

sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_navigation'), 'lib', 'rbi_bot_navigation'))
from moving_camera import cloud, rotation  # noqa: E402

CORNERS, SPACING = 500, 9     # corners followed at the same time, pixels between them
BASELINE = 0.20               # m the camera must have moved
ANGLE = np.radians(1.5)       # smallest angle between the first and last view of a corner
TURN = 0.3                    # rad/s; in faster turns small time errors shift the picture too much
RESIDUAL = 0.8                # pixels
SLOW = 0.3                    # m/s; when slower, a far vehicle coming closer looks like a near thing
APART = 0.2                  # m between the places from which a thing was seen
NEAR, FAR = 0.3, 4.0          # m
LOW, HIGH = 0.06, 1.35        # m above the floor: obstacles for rbi_bot
RISE = (0.03, 0.03)           # m, and m per m: far away the floor is measured up to 3 cm per metre wrong
SEEN = 0.35                   # m: what is this close to a lidar point is left to the lidar, which also clears it again
WAIT = 2.5                    # s: a new vehicle is recognised late; until then what was marked in its direction is taken back
PASSED = 0.35                 # m: where a vehicle drives, nothing fixed can stand; what was marked there was the vehicle itself
BEHIND = (0.0, 0.15, 0.3, 0.45, 0.6)   # m behind a low edge: hidden, so taken as blocked until bare floor is seen there
VIEWS = 30                    # pictures kept for each corner


def locate(rays, eyes):
    """Point closest to all rays. rays, eyes: views x N x 3; NaN where a corner has no view."""
    ok = np.isfinite(rays[..., 0])
    d = np.where(ok[..., None], rays, 0.0)
    m = np.eye(3) * ok[..., None, None] - d[..., None] * d[..., None, :]
    a, b = m.sum(0), (m @ np.where(ok[..., None], eyes, 0.0)[..., None]).sum(0)
    return np.linalg.solve(a + 1e-9 * np.eye(3), b)[..., 0]


class LowObstacles(Node):
    def __init__(self):
        super().__init__('rbi_bot_low_obstacles')
        self.times = []
        self.k = self.d = self.gray = self.before = None
        self.pixels = np.zeros((0, 2), np.float32)
        self.rays = np.zeros((0, 0, 3))      # views x corners x 3, in odom
        self.eyes = np.zeros((0, 3))
        self.wait, self.busy, self.busy_time, self.cells, self.held, self.sure = [], [], 0.0, {}, [], set()
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.points = self.create_publisher(PointCloud2, '/low_points', 5)
        self.obstacles = self.create_publisher(PointCloud2, '/low_obstacles', 1)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/moving_objects/boxes', self.on_vehicles, 1)
        self.scan = np.zeros((0, 2))
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.01, self.work)
        self.create_timer(0.2, self.show)

    def on_info(self, msg):
        self.k, self.d = np.array(msg.k).reshape(3, 3), np.array(msg.d)

    def on_vehicles(self, msg):
        p, t = np.frombuffer(msg.data, np.float32).reshape(-1, 4), msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.busy, self.busy_time = [b for b in self.busy if t - b[0] < WAIT + 0.5] + [(t, p)], t
        p = p[np.hypot(p[:, 2], p[:, 3]) > 0.3, :2]
        if len(p) and self.cells:
            names = list(self.cells)
            for c, d in zip(names, cKDTree(p).query(np.array(names) * 0.1 + 0.05)[0]):
                if d < PASSED:
                    del self.cells[c]
                    self.sure.discard(c)

    def on_scan(self, msg):
        try:
            tf = self.tf.lookup_transform('odom', msg.header.frame_id, Time()).transform
        except tf2_ros.TransformException:
            return
        d = np.array(msg.ranges)
        a = msg.angle_min + msg.angle_increment * np.arange(len(d))
        near = np.isfinite(d) & (d < FAR + 2)
        p = np.column_stack([d[near] * np.cos(a[near]), d[near] * np.sin(a[near]), np.zeros(near.sum())]) @ rotation(tf.rotation).T
        self.scan = p[:, :2] + [tf.translation.x, tf.translation.y]

    def on_image(self, msg):
        self.wait = [*self.wait[-2:], msg]

    def work(self):
        if not self.wait or self.k is None:
            return
        msg = self.wait[0]
        try:
            tf = self.tf.lookup_transform('odom', msg.header.frame_id, Time.from_msg(msg.header.stamp), Duration()).transform
        except tf2_ros.TransformException:
            return
        self.wait.pop(0)
        self.look(msg, rotation(tf.rotation), np.array([tf.translation.x, tf.translation.y, tf.translation.z]))

    def look(self, msg, rot, eye):
        gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return
        height, width = gray.shape
        if len(self.eyes) and np.linalg.norm(eye - self.eyes[-1]) < 0.002:
            return            # stands still: nothing to learn
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.before is not None:
            turned = np.arccos(np.clip((np.trace(self.before[1].T @ rot) - 1) / 2, -1, 1))
            if turned > TURN * max(stamp - self.before[0], 1e-3):       # start again after the turn
                self.pixels, self.rays, self.eyes = np.zeros((0, 2), np.float32), np.zeros((0, 0, 3)), np.zeros((0, 3))
        self.before = stamp, rot
        if self.gray is not None and len(self.pixels):
            new, ok, _ = cv2.calcOpticalFlowPyrLK(self.gray, gray, self.pixels, None, winSize=(15, 15), maxLevel=3)
            back, ok2, _ = cv2.calcOpticalFlowPyrLK(gray, self.gray, new, None, winSize=(15, 15), maxLevel=3)
            inside = ((new > 3) & (new < [width - 4, height - 4])).all(1)
            keep = (ok[:, 0] > 0) & (ok2[:, 0] > 0) & (np.linalg.norm(back - self.pixels, axis=1) < 0.5) & inside
            self.pixels, self.rays = new[keep], self.rays[:, keep]
        self.gray = gray
        self.times = [*self.times, stamp][-VIEWS:] if len(self.eyes) else [stamp]
        self.add_view(rot, eye)
        if len(self.pixels):
            self.measure(msg, rot)
        self.new_corners(gray, rot)

    def directions(self, pixels, rot):
        q = cv2.undistortPoints(pixels.reshape(-1, 1, 2), self.k, self.d).reshape(-1, 2)
        r = np.column_stack([q, np.ones(len(q))])
        return (r / np.linalg.norm(r, axis=1)[:, None]) @ rot.T

    def add_view(self, rot, eye):
        rays = self.directions(self.pixels, rot) if len(self.pixels) else np.zeros((0, 3))
        self.rays = np.concatenate([self.rays.reshape(len(self.eyes), len(self.pixels), 3), rays[None]])[-VIEWS:]
        self.eyes = np.concatenate([self.eyes, eye[None]])[-VIEWS:]

    def new_corners(self, gray, rot):
        if len(self.pixels) > CORNERS * 0.8:
            return
        mask = np.full(gray.shape, 255, np.uint8)
        mask[:int(gray.shape[0] * 0.25)] = 0       # high up: the lidar and the racks take care of that
        for x, y in self.pixels:
            cv2.circle(mask, (int(x), int(y)), SPACING, 0, -1)
        found = cv2.goodFeaturesToTrack(gray, CORNERS - len(self.pixels), 0.005, SPACING, mask=mask, blockSize=5)
        if found is None:
            return
        found = found.reshape(-1, 2).astype(np.float32)
        old = np.full((len(self.eyes), len(found), 3), np.nan)
        old[-1] = self.directions(found, rot)
        self.pixels, self.rays = np.concatenate([self.pixels, found]), np.concatenate([self.rays, old], 1)

    def measure(self, msg, rot):
        ok = np.isfinite(self.rays[..., 0])
        first = ok.argmax(0)
        moved = np.linalg.norm(self.eyes[first] - self.eyes[-1], axis=1)
        moved[moved < SLOW * (self.times[-1] - np.array(self.times)[first])] = 0
        use = np.flatnonzero((moved > BASELINE) & (ok.sum(0) >= 4))
        if not len(use):
            return
        eyes = np.broadcast_to(self.eyes[:, None], (len(self.eyes), len(use), 3))
        rays = self.rays[:, use]
        p = locate(rays, eyes)
        to = p[None] - eyes
        far = np.linalg.norm(to, axis=2)
        off = np.linalg.norm(np.cross(np.nan_to_num(rays), to), axis=2) / np.maximum(far, 1e-3) * self.k[0, 0]     # pixels
        off = np.where(ok[:, use], off, 0).max(0)
        # angle under which the way driven is seen from the point: only that gives distance
        a, b = to[first[use], np.arange(len(use))], to[-1]
        wide = np.arccos(np.clip((a * b).sum(1) / np.maximum(np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1), 1e-6), -1, 1))
        ahead = (to[-1] * self.rays[-1][use]).sum(1)
        good = (off < RESIDUAL) & (wide > ANGLE) & (ahead > NEAR) & (ahead < FAR) & (p[:, 2] > -0.10) & (p[:, 2] < 2.5)
        done = use[good]
        if len(self.scan):
            good &= np.array([np.hypot(*(self.scan - q[:2]).T).min() for q in p]) > SEEN
        # a measured corner starts again from here, so that each result is a new measurement
        keep = np.ones(len(self.pixels), bool)
        keep[done] = False
        self.pixels, self.rays = self.pixels[keep], self.rays[:, keep]
        p = p[good]
        low = p[:, 2] < RISE[0] + RISE[1] * ahead[good]      # too uncertain: neither floor nor thing
        p = p[(np.abs(p[:, 2]) < 0.03) | ~low]
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        eye = self.eyes[-1]
        for h in self.held:
            late = self.on_vehicle(h[0], h[1], h[2])
            if late.any():
                self.take(h[1], h[2][late], -1)
                h[2] = h[2][~late]
        p = p[~self.on_vehicle(now, eye, p)]
        self.held = [h for h in self.held if now - h[0] < WAIT] + [[now, eye, p]]
        self.take(eye, p, 1)

    def on_vehicle(self, t, eye, p):
        """Points seen in the direction of a moving vehicle or close to one: their distance would be wrong."""
        if not self.busy or not len(p):
            return np.zeros(len(p), bool)
        # where the vehicles were then: as seen at that time, and calculated back for those only recognised later
        q = np.concatenate([b[:, :2] - b[:, 2:] * (s - t) for s, b in (min(self.busy, key=lambda b: abs(b[0] - t)), self.busy[-1])])
        if not len(q):
            return np.zeros(len(p), bool)
        a, b = np.arctan2(*(p[:, 1::-1] - eye[1::-1]).T), np.arctan2(*(q[:, ::-1] - eye[1::-1]).T)
        side = np.abs((a[:, None] - b[None] + np.pi) % (2 * np.pi) - np.pi)
        gap = np.hypot(*(p[:, None, :2] - q[None]).transpose(2, 0, 1))
        return (side < np.radians(5)).any(1) | (gap < 0.8).any(1)

    def take(self, eye, p, vote):
        """Counts measured points for their cells; vote -1 takes them back."""
        if not len(p):
            return
        thing = (p[:, 2] > LOW) & (p[:, 2] < HIGH)
        away = p[thing] - eye
        away = away * [1, 1, 0] / np.maximum(np.hypot(away[:, 0], away[:, 1]), 0.1)[:, None]
        p = np.concatenate([p[~thing], *[p[thing] + away * b for b in BEHIND]])
        if vote > 0:
            self.points.publish(cloud(p, Header(frame_id='odom', stamp=self.get_clock().now().to_msg())))
        changed = set()
        for x, y, z in p:
            if abs(z) < 0.03 or LOW < z < HIGH:
                c = (int(np.floor(x / 0.1)), int(np.floor(y / 0.1)))
                n = self.cells.setdefault(c, [0, 0, eye, eye])      # looks: floor, thing; first and last place it was seen from
                n[int(z > LOW)] = max(n[int(z > LOW)] + vote, 0)
                if z > LOW and vote > 0:
                    n[2:] = [n[2] if n[1] > 1 else eye, eye]
                changed |= {(c[0] + i, c[1] + j) for i in (-1, 0, 1) for j in (-1, 0, 1)}
        for c in changed & self.cells.keys():
            around = [self.cells[q] for q in ((c[0] + i, c[1] + j) for i in (-1, 0, 1) for j in (-1, 0, 1)) if q in self.cells]
            things = [q for q in around if q[1]]
            looks, places = sum(q[1] for q in things), [e for q in things for e in q[2:]]
            # several looks from different places, and more than looks at the bare floor
            if self.cells[c][1] and looks >= 5 and looks > sum(q[0] for q in around) \
                    and max(np.linalg.norm(e - places[0]) for e in places) > APART:
                self.sure.add(c)
            else:
                self.sure.discard(c)

    def show(self):
        """Always sent, also while standing: the costmap forgets what is no longer sent."""
        # 10 cm more on each side: only single corners are measured, not the whole outline
        cells = {(a + i, b + j) for a, b in self.sure for i in (-1, 0, 1) for j in (-1, 0, 1)}
        p = np.array([(a * 0.1 + 0.05, b * 0.1 + 0.05, 0.0) for a, b in cells], np.float32).reshape(-1, 3)
        self.obstacles.publish(cloud(p, Header(frame_id='odom', stamp=self.get_clock().now().to_msg())))


def main():
    rclpy.init()
    node = LowObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
