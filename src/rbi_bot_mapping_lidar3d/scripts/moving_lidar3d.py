#!/usr/bin/env python3
"""Moving vehicles seen by the 3D lidar, all around the robot.

/lidar3d/points -> /moving_objects         (now and the next 5 s, for Nav2)
                   /moving_objects/tracks  (outline and speed, for the controller)
                   /lidar3d/points_static  (without moving vehicles, for the map)
                   /moving_objects/markers (arrows for RViz)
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
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray

sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_navigation'), 'lib', 'rbi_bot_navigation'))
import moving_objects  # noqa: E402
from moving_camera import arrows, cloud, rotation  # noqa: E402
from turning import Starters, Vehicles, lines, places, solid  # noqa: E402

moving_objects.BINS = 360     # the lidar has a point every 0.72 deg; finer directions would stay empty
MIN_RANGE, MAX_RANGE = 0.25, 11.4     # m; nearer is only the mast
ARRIVED = 6.0                 # s, what stands longer in a place is an ordinary obstacle


class MovingLidar(Node):
    def __init__(self):
        super().__init__('rbi_bot_moving_lidar3d')
        self.finder, self.tracker, self.wait = moving_objects.MovingObjects(), moving_objects.Tracker(), None
        self.vehicles, self.starters = Vehicles(), Starters()
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.objects = self.create_publisher(PointCloud2, '/moving_objects', 1)
        self.tracks = self.create_publisher(PointCloud2, '/moving_objects/tracks', 1)
        self.static = self.create_publisher(PointCloud2, '/lidar3d/points_static', 5)
        self.markers = self.create_publisher(MarkerArray, '/moving_objects/markers', 1)
        self.create_subscription(PointCloud2, '/lidar3d/points', lambda m: setattr(self, 'wait', m), qos_profile_sensor_data)
        self.create_timer(0.01, self.look)

    def look(self):
        """Uses the newest scan as soon as the robot's position at that moment is known."""
        msg = self.wait
        if msg is None:
            return
        try:
            tf = self.tf.lookup_transform('odom', msg.header.frame_id, Time.from_msg(msg.header.stamp), Duration()).transform
        except tf2_ros.TransformException:
            return
        self.wait = None
        at = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
        local = np.column_stack([raw[:, at[n]:at[n] + 4].copy().view('<f4')[:, 0] for n in 'xyz'])
        local = local[np.hypot(local[:, 0], local[:, 1]) > MIN_RANGE]
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        points = local @ rotation(tf.rotation).T + origin
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        moving, objects = self.finder.update(stamp, points, origin, MAX_RANGE, self.tracker.known())
        found = self.tracker.update(stamp, objects)

        # everything in places that were free a few seconds ago can belong to a vehicle
        near = np.flatnonzero((points[:, 2] > moving_objects.LOW) & (points[:, 2] < moving_objects.HIGH)
                              & (np.hypot(*(points - origin)[:, :2].T) < MAX_RANGE))
        ij = np.clip(np.floor(points[near, :2] / moving_objects.CELL).astype(int) + moving_objects.SIZE // 2, 0, moving_objects.SIZE - 1)
        fresh = stamp - self.finder.t0 - self.finder.filled[ij[:, 0], ij[:, 1]] < ARRIVED
        flat = np.unique(np.round(points[near, :2] / 0.05).astype(int), axis=0) * 0.05      # seen from above, each place once
        found = [*found, *self.starters.update(stamp, flat, origin[:2], self.vehicles.all)]
        moving[near[self.vehicles.update(stamp, points[near, :2], found, fresh)]] = True
        vehicles = [k for k in self.vehicles.all if np.hypot(*k['v']) > 0.1]

        self.static.publish(cloud(local[~self.vehicle(points, moving)], msg.header))
        header = msg.header
        header.frame_id = 'odom'
        self.objects.publish(cloud(places(vehicles, origin[:2]), header))
        self.tracks.publish(cloud(lines(vehicles, solid(flat, vehicles), origin[:2]), header, ('x', 'y', 'vx', 'vy', 'turning', 'sure')))
        self.markers.publish(arrows([(k['v'], k['cells']) for k in vehicles], header))

    @staticmethod
    def vehicle(points, moving):
        """Also the parts of moving vehicles above and below the heights that are searched, but not the floor."""
        if not moving.any():
            return moving
        cells = np.round(points[:, :2] / 0.2).astype(np.int64)
        key = cells[:, 0] * 1000003 + cells[:, 1]
        return np.isin(key, np.unique(key[moving])) & (points[:, 2] > 0.05)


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
