#!/usr/bin/env python3
"""Removes rbi_bot's own body from the lidar data.

/scan_raw -> /scan and /lidar3d/points_raw -> /lidar3d/points. Uses the sensor positions from TF.
"""
import array

import numpy as np
import rclpy
import tf2_ros
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

BODY = np.array([0.51, 0.38, 1.40])   # half length, half width, height; a little more than the robot


class Filter(Node):
    def __init__(self):
        super().__init__('rbi_bot_lidar_filter')
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.poses = {}
        self.scan = self.create_publisher(LaserScan, '/scan', 5)
        self.cloud = self.create_publisher(PointCloud2, '/lidar3d/points', 5)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/lidar3d/points_raw', self.on_cloud, qos_profile_sensor_data)

    def pose(self, frame):
        """Rotation and position of a sensor on the robot; it does not change, so it is read once."""
        if frame not in self.poses:
            try:
                t = self.tf.lookup_transform('base_link', frame, Time()).transform
            except tf2_ros.TransformException:
                return None
            x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
            rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], np.float32)
            self.poses[frame] = rot, np.array([t.translation.x, t.translation.y, t.translation.z], np.float32)
        return self.poses[frame]

    @staticmethod
    def own(points):
        return (np.abs(points[:, 0]) < BODY[0]) & (np.abs(points[:, 1]) < BODY[1]) & (points[:, 2] < BODY[2])

    def on_scan(self, msg):
        pose = self.pose(msg.header.frame_id)
        if pose is None:
            return
        r = np.array(msg.ranges, np.float32)
        good = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        r[~good] = np.inf
        a = msg.angle_min + msg.angle_increment * np.arange(len(r), dtype=np.float32)
        d = np.where(good, r, 0)
        p = np.column_stack([d * np.cos(a), d * np.sin(a), np.zeros_like(d)]) @ pose[0].T + pose[1]
        r[self.own(p)] = np.inf
        msg.ranges = r.tolist()
        self.scan.publish(msg)

    def on_cloud(self, msg):
        pose = self.pose(msg.header.frame_id)
        if pose is None:
            return
        fields = {f.name: f.offset for f in msg.fields}
        names = [n for n in ('x', 'y', 'z', 'intensity') if n in fields]
        raw = np.frombuffer(msg.data, np.dtype({'names': names, 'formats': ['<f4'] * len(names),
                                                'offsets': [fields[n] for n in names], 'itemsize': msg.point_step}))
        p = np.column_stack([raw[n] for n in names])
        p = p[np.isfinite(p[:, :3]).all(axis=1)]
        p = p[~self.own(p[:, :3] @ pose[0].T + pose[1])]
        out = PointCloud2(header=msg.header, height=1, width=len(p), is_dense=True, is_bigendian=False,
                          point_step=4 * len(names), row_step=4 * len(names) * len(p),
                          fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                  for i, n in enumerate(names)])
        out.data = array.array('B', p.astype('<f4').tobytes())   # bytes alone would be slow
        self.cloud.publish(out)


def main():
    rclpy.init()
    node = Filter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
