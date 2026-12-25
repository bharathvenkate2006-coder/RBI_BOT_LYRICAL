#!/usr/bin/env python3
"""Moving vehicles seen by the 2D lidar, all around the robot.

/scan -> /moving_objects          (now and the next 5 s, for Nav2)
         /moving_objects/tracks   (outline and speed, for the controller)
         /moving_objects/boxes    (whole vehicles, also those standing for a moment, for the camera)
         /scan_static             (without moving vehicles, for the map)
         /moving_objects/markers  (arrows for RViz)
"""
import os
import sys

import numpy as np
import rclpy
import tf2_ros
from ament_index_python.packages import get_package_prefix
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from visualization_msgs.msg import MarkerArray

sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_navigation'), 'lib', 'rbi_bot_navigation'))
from moving_camera import arrows, cloud, rotation  # noqa: E402
import moving_objects  # noqa: E402
from turning import Starters, Vehicles, boxes, lines, places, solid  # noqa: E402

MAX_RANGE = 16.0    # m
moving_objects.WINDOW = int(MAX_RANGE / moving_objects.CELL) + 5
ARRIVED = 6.0       # s, what stands longer in a place is an ordinary obstacle


class MovingLidar(Node):
    def __init__(self):
        super().__init__('rbi_bot_moving_lidar2d')
        self.finder, self.tracker, self.wait = moving_objects.MovingObjects(), moving_objects.Tracker(), []
        self.vehicles, self.starters = Vehicles(), Starters()
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.objects = self.create_publisher(PointCloud2, '/moving_objects', 1)
        self.tracks = self.create_publisher(PointCloud2, '/moving_objects/tracks', 1)
        self.boxes = self.create_publisher(PointCloud2, '/moving_objects/boxes', 1)
        self.markers = self.create_publisher(MarkerArray, '/moving_objects/markers', 1)
        self.static = self.create_publisher(LaserScan, '/scan_static', 5)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.01, self.work)

    def on_scan(self, msg):
        self.wait = [*self.wait[-2:], msg]

    def work(self):
        while self.wait:
            msg = self.wait[0]
            try:
                tf = self.tf.lookup_transform('odom', msg.header.frame_id, Time.from_msg(msg.header.stamp), Duration()).transform
            except tf2_ros.TransformException:
                return
            self.wait.pop(0)
            self.look(msg, tf)

    def look(self, msg, tf):
        r = np.array(msg.ranges, np.float32)
        good = np.flatnonzero(np.isfinite(r))
        a = msg.angle_min + msg.angle_increment * good
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        p = np.column_stack([r[good] * np.cos(a), r[good] * np.sin(a), np.zeros(len(good))]) @ rotation(tf.rotation).T + origin
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # twice: the finder ignores cells with a single point, but far from a 2D lidar there is only one
        moving, objects = self.finder.update(stamp, np.concatenate([p, p]), origin, MAX_RANGE, self.tracker.known(), 'lidar2d')
        hit = moving[:len(p)]
        found = self.tracker.update(stamp, objects)
        # everything in places that were free a few seconds ago can belong to a vehicle
        near = np.flatnonzero(np.hypot(*(p - origin)[:, :2].T) < MAX_RANGE)
        ij = np.clip(np.floor(p[near, :2] / moving_objects.CELL).astype(int) + moving_objects.SIZE // 2, 0, moving_objects.SIZE - 1)
        fresh = stamp - self.finder.t0 - self.finder.filled[ij[:, 0], ij[:, 1]] < ARRIVED
        found = [*found, *self.starters.update(stamp, p[near, :2], origin[:2], self.vehicles.all)]
        hit[near[self.vehicles.update(stamp, p[near, :2], found, fresh)]] = True
        vehicles = [k for k in self.vehicles.all if np.hypot(*k['v']) > 0.1]
        if hit.any():
            r[good[hit]] = np.inf
            msg.ranges = r.tolist()
        self.static.publish(msg)
        header = msg.header
        header.frame_id = 'odom'
        self.objects.publish(cloud(places(vehicles, origin[:2]), header))
        self.tracks.publish(cloud(lines(vehicles, solid(p[near, :2], vehicles), origin[:2]), header, ('x', 'y', 'vx', 'vy', 'turning', 'sure')))
        self.boxes.publish(cloud(boxes(self.vehicles.all, origin[:2]), header, ('x', 'y', 'vx', 'vy')))
        self.markers.publish(arrows([(k['v'], k['cells']) for k in vehicles], header))


def main():
    rclpy.init()
    node = MovingLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
