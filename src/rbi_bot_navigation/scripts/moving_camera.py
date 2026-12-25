#!/usr/bin/env python3
"""Moving vehicles seen by the RGB-D camera.

/camera/depth/image_raw + camera_info -> /moving_objects            (now and the next 5 s, for Nav2)
                                         /moving_objects/tracks     (outline and speed, for the controller)
                                         /camera/depth/image_static (without moving vehicles, for the map)
                                         /moving_objects/markers    (arrows for RViz)
The optional rear camera, /camera_rear/depth/..., adds to the same picture of the surroundings.
"""
import array

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Point
from moving_objects import MovingObjects, Tracker, outline, predict
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray

WIDTH = 212        # points per row after thinning out
MAX_RANGE = 11.0    # m


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cloud(points, header, names=('x', 'y', 'z')):
    msg = PointCloud2(header=header, height=1, width=len(points), is_dense=True,
                      point_step=4 * len(names), row_step=4 * len(names) * len(points),
                      fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(names)])
    msg.data = array.array('B', points.astype('<f4').tobytes())   # bytes alone would be slow
    return msg


def arrows(objects, header):
    out = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])
    for k, (v, cells) in enumerate(objects):
        m = Marker(header=header, ns='moving', id=k, type=Marker.ARROW)
        a, b = cells.mean(0), cells.mean(0) + v * 2.0
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=1.0) for p in (a, b)]
        m.scale.x, m.scale.y, m.scale.z = 0.12, 0.3, 0.3
        m.color.r, m.color.g, m.color.a = 1.0, 0.3, 1.0
        out.markers.append(m)
    return out


class MovingCamera(Node):
    def __init__(self):
        super().__init__('rbi_bot_moving_camera')
        self.finder, self.info, self.wait, self.rays = MovingObjects(), {}, {}, {}
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.objects = self.create_publisher(PointCloud2, '/moving_objects', 1)
        self.tracker = Tracker()
        self.tracks = self.create_publisher(PointCloud2, '/moving_objects/tracks', 1)
        self.static = self.create_publisher(Image, '/camera/depth/image_static', 5)
        self.markers = self.create_publisher(MarkerArray, '/moving_objects/markers', 1)
        for name, info in (('camera', 'color'), ('camera_rear', 'depth')):
            self.create_subscription(CameraInfo, f'/{name}/{info}/camera_info', lambda m, n=name: self.info.__setitem__(n, m),
                                     qos_profile_sensor_data)
            self.create_subscription(Image, f'/{name}/depth/image_raw', lambda m, n=name: self.wait.__setitem__(n, m),
                                     qos_profile_sensor_data)
        self.create_timer(0.01, self.work)

    def work(self):
        for name in list(self.wait):
            if name in self.info:
                self.look(name, self.wait[name])

    def look(self, name, msg):
        """Uses the newest image as soon as the robot's position at that moment is known."""
        try:
            tf = self.tf.lookup_transform('odom', msg.header.frame_id, Time.from_msg(msg.header.stamp), Duration()).transform
        except tf2_ros.TransformException:
            return
        del self.wait[name]
        skip = msg.width // WIDTH
        depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
        if name not in self.rays:
            v, u = np.mgrid[0:msg.height:skip, 0:msg.width:skip]
            k = self.info[name].k
            self.rays[name] = np.stack([(u - k[2]) / k[0], (v - k[5]) / k[4], np.ones_like(u)], -1).astype(np.float32)
        z = depth[::skip, ::skip] * 0.001
        good = z > 0.3
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        points = (self.rays[name][good] * z[good][:, None]) @ rotation(tf.rotation).T + origin
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        moving, objects = self.finder.update(stamp, points, origin, MAX_RANGE, self.tracker.known(), name)

        if name == 'camera':       # the map is made with the front camera
            if moving.any():
                mask = np.zeros(z.shape, bool)
                mask[good] = moving
                depth = np.where(np.kron(mask, np.ones((skip, skip), bool)), 0, depth).astype('<u2')
                msg.data = array.array('B', depth.tobytes())
            self.static.publish(msg)
        objects = self.tracker.update(stamp, objects)
        header = msg.header
        header.frame_id = 'odom'
        header.stamp = Time(nanoseconds=round(self.tracker.time * 1e9)).to_msg()
        self.objects.publish(cloud(predict(objects), header))
        self.tracks.publish(cloud(outline(objects), header, ('x', 'y', 'vx', 'vy')))
        self.markers.publish(arrows(objects, header))


def main():
    rclpy.init()
    node = MovingCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
