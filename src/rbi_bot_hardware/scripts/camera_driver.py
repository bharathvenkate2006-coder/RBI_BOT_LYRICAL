#!/usr/bin/env python3
"""UNTESTED ON HARDWARE. USB camera on the Raspberry Pi: passes the camera's own JPEG pictures on without unpacking them.

-> /camera/color/image_raw/compressed, /camera/color/camera_info
Needs a camera with MJPEG and a short, fixed exposure; global shutter is best while driving.
"""
import array

import cv2
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage


def main():
    rclpy.init()
    node = Node('rbi_bot_camera')
    device = node.declare_parameter('device', '/dev/video0').value
    width, height = node.declare_parameter('width', 640).value, node.declare_parameter('height', 480).value
    rate = node.declare_parameter('rate', 15.0).value
    path = node.declare_parameter('calibration', '').value
    info = None
    if path:
        with open(path) as f:
            c = yaml.safe_load(f)
        if (c['image_width'], c['image_height']) != (width, height):
            raise SystemExit(f'{path} is for another picture size')
        info = CameraInfo(width=width, height=height, distortion_model=c['distortion_model'], d=c['distortion_coefficients']['data'],
                          k=c['camera_matrix']['data'], r=c['rectification_matrix']['data'], p=c['projection_matrix']['data'])
    else:
        node.get_logger().error('No camera calibration: low obstacles will not be seen')
    pictures = node.create_publisher(CompressedImage, '/camera/color/image_raw/compressed', qos_profile_sensor_data)
    infos = node.create_publisher(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    for key, value in ((cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')), (cv2.CAP_PROP_FRAME_WIDTH, width),
                       (cv2.CAP_PROP_FRAME_HEIGHT, height), (cv2.CAP_PROP_FPS, rate), (cv2.CAP_PROP_BUFFERSIZE, 1), (cv2.CAP_PROP_CONVERT_RGB, 0)):
        camera.set(key, value)
    try:
        while rclpy.ok():
            good, data = camera.read()
            stamp = node.get_clock().now().to_msg()
            if not good:
                raise SystemExit('Camera gives no pictures')      # the launch file starts this node again
            data = data.tobytes()
            if data[:2] != b'\xff\xd8':
                raise SystemExit('Camera does not send MJPEG')
            m = CompressedImage(format='jpeg')
            m.header.stamp, m.header.frame_id = stamp, 'camera_optical_frame'
            m.data = array.array('B', data)
            pictures.publish(m)
            if info:
                info.header = m.header
                infos.publish(info)
            rclpy.spin_once(node, timeout_sec=0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        camera.release()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
