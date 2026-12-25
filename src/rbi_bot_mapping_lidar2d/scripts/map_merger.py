#!/usr/bin/env python3
"""One 2D map from both sensors, and saving it.

/map_lidar (slam_toolbox) + /low_obstacles (RGB camera) -> /map
A new map is saved every 10 s, so nothing is lost if the computer stops:
  <file>.posegraph, .data  for going on with this map (localization:=true)
  <file>.pgm, .yaml        ordinary ROS map of both sensors
  <file>_low.npz           what the camera found
"""
import os

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from slam_toolbox.srv import SerializePoseGraph


class Merger(Node):
    def __init__(self):
        super().__init__('rbi_bot_map_merger')
        self.file = os.path.expanduser(self.declare_parameter('file', '~/rbi_bot_ws/maps/lidar2d/warehouse').value)
        self.known = self.declare_parameter('localization', False).value
        self.low = {}                    # cell of the camera node -> place in the map when it was first confirmed
        if self.known and os.path.exists(self.file + '_low.npz'):
            with np.load(self.file + '_low.npz') as f:
                self.low = dict(enumerate(map(tuple, f['points'])))
        self.lidar, self.changed, self.saving = None, False, False
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.create_publisher(OccupancyGrid, '/map', latched)
        self.create_subscription(OccupancyGrid, '/map_lidar', self.on_map, latched)
        if not self.known:
            self.create_subscription(PointCloud2, '/low_obstacles', self.on_points, 1)
            self.create_timer(10.0, self.save)
        self.graph = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.create_timer(1.0, self.publish)

    def on_map(self, msg):
        self.lidar, self.changed = msg, True

    def on_points(self, msg):
        try:
            t = self.tf.lookup_transform('map', 'odom', Time()).transform
        except tf2_ros.TransformException:
            return
        p = np.frombuffer(msg.data, np.float32).reshape(-1, 3)
        yaw = 2 * np.arctan2(t.rotation.z, t.rotation.w)
        c, s = np.cos(yaw), np.sin(yaw)
        now = {(round(float(x), 2), round(float(y), 2)): (c * x - s * y + t.translation.x, s * x + c * y + t.translation.y) for x, y, _ in p}
        if now.keys() != self.low.keys():
            self.low, self.changed = {k: self.low.get(k, v) for k, v in now.items()}, True

    def merged(self):
        m = self.lidar
        g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        for x, y in self.low.values():           # squares of 0.1 m
            a = int((x - 0.05 - m.info.origin.position.x) / m.info.resolution)
            b = int((y - 0.05 - m.info.origin.position.y) / m.info.resolution)
            n = round(0.1 / m.info.resolution) + 1
            if a >= 0 and b >= 0:
                g[b:b + n, a:a + n] = 100
        return g

    def publish(self):
        if self.lidar is None or not self.changed:
            return
        self.changed = False
        out = OccupancyGrid(header=self.lidar.header, info=self.lidar.info)
        out.data = self.merged().ravel().tolist()
        self.map.publish(out)

    def save(self):
        if self.lidar is None or self.saving or not self.graph.service_is_ready():
            return
        self.saving = True
        request = SerializePoseGraph.Request(filename=self.file + '.new')
        self.graph.call_async(request).add_done_callback(self.saved)

    def saved(self, _):
        self.saving = False
        for end in ('.posegraph', '.data'):       # complete files only
            if os.path.exists(self.file + '.new' + end):
                os.replace(self.file + '.new' + end, self.file + end)
        info, g = self.lidar.info, self.merged()
        picture = np.where(g < 0, 205, np.where(g > 50, 0, 254)).astype(np.uint8)[::-1]
        with open(self.file + '.new', 'wb') as f:
            f.write(b'P5\n%d %d\n255\n' % (info.width, info.height) + picture.tobytes())
        os.replace(self.file + '.new', self.file + '.pgm')
        with open(self.file + '.yaml', 'w') as f:
            f.write(f'image: {os.path.basename(self.file)}.pgm\nmode: trinary\nresolution: {info.resolution:.3f}\n'
                    f'origin: [{info.origin.position.x:.3f}, {info.origin.position.y:.3f}, 0]\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        np.savez_compressed(self.file + '.new.npz', points=np.array(list(self.low.values())).reshape(-1, 2))
        os.replace(self.file + '.new.npz', self.file + '_low.npz')


def main():
    rclpy.init()
    node = Merger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
