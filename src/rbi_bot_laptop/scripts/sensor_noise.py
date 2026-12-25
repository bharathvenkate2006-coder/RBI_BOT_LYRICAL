#!/usr/bin/env python3
"""Simulation only: makes Gazebo's perfect depth image and wheel speeds as imperfect as real ones.

/sim/camera/depth_image -> /camera/depth/image_raw (16-bit millimetres, like a RealSense), also for camera_rear
/sim/wheel_odom         -> /wheel_odom (small scale error and slowly changing slip)
"""
import array
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

DEPTH_NOISE = 0.0015            # standard deviation = this x distance squared: 2.4 cm at 4 m, 38 cm at 16 m
DEPTH_RANGE = (0.40, 16.0)      # m, like a RealSense D455
SPEED_SCALE, TURN_SCALE = 1.005, 1.01   # what remains after a careful calibration
SLIP, SLIP_TIME = 0.01, 5.0     # standard deviation as part of the speed, and how fast it changes in s


class Noise(Node):
    def __init__(self):
        super().__init__('rbi_bot_sensor_noise')
        self.rng = np.random.default_rng()
        self.bank = self.rng.normal(0, 1, (1024, 1024)).astype(np.float32)
        # neighbouring pixels share their error, as in stereo cameras
        self.bank = (self.bank + np.roll(self.bank, 1, 0) + np.roll(self.bank, 1, 1) + np.roll(self.bank, (1, 1), (0, 1))) / 2
        self.slip = np.zeros(2)
        self.wheels = self.create_publisher(Odometry, '/wheel_odom', 10)
        for name in ('camera', 'camera_rear'):
            pub = self.create_publisher(Image, f'/{name}/depth/image_raw', 5)
            self.create_subscription(Image, f'/sim/{name}/depth_image', lambda m, p=pub: self.on_depth(m, p), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sim/wheel_odom', self.on_wheels, 10)

    def on_depth(self, msg, pub):
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        i, j = self.rng.integers(0, 1024 - msg.height), self.rng.integers(0, 1024 - msg.width)
        with np.errstate(invalid='ignore', over='ignore'):
            noisy = d + DEPTH_NOISE * d * d * self.bank[i:i + msg.height, j:j + msg.width]
            good = (noisy > DEPTH_RANGE[0]) & (noisy < DEPTH_RANGE[1])
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding='16UC1', step=msg.width * 2)
        out.data = array.array('B', np.where(good, noisy * 1000, 0).astype('<u2').tobytes())   # bytes alone would be slow
        pub.publish(out)

    def on_wheels(self, msg):
        k = 0.02 / SLIP_TIME
        self.slip += -k * self.slip + SLIP * math.sqrt(2 * k) * self.rng.normal(size=2)
        t = msg.twist.twist
        t.linear.x *= SPEED_SCALE + self.slip[0]
        t.angular.z *= TURN_SCALE + self.slip[1]
        msg.twist.covariance = [0.0] * 36
        for i, c in ((0, 4e-4), (7, 1e-4), (14, 1e-3), (21, 1e-3), (28, 1e-3), (35, 2.5e-3)):
            msg.twist.covariance[i] = c
        msg.pose.pose = Odometry().pose.pose    # only the speeds are used
        self.wheels.publish(msg)


def main():
    rclpy.init()
    node = Noise()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
