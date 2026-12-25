#!/usr/bin/env python3
"""Removes the gyro's offset. It is measured whenever the wheels stand still, so keep rbi_bot still at the start.

/imu/raw, /wheel_odom -> /imu/data_raw. Nothing is published until the first calibration, about one second.
"""
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

SETTLE = 0.5      # s of standing still before measuring
SAMPLES = 50      # needed for the first value
MEMORY = 1000     # samples in the running average


class Gyro(Node):
    def __init__(self):
        super().__init__('rbi_bot_gyro_calibration')
        self.offset, self.count, self.still_since = np.zeros(3), 0, None
        self.pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.create_subscription(Imu, '/imu/raw', self.on_imu, 20)
        self.create_subscription(Odometry, '/wheel_odom', self.on_wheels, 10)

    def on_wheels(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        still = abs(msg.twist.twist.linear.x) < 0.002 and abs(msg.twist.twist.angular.z) < 0.004
        self.still_since = (t if self.still_since is None else self.still_since) if still else None

    def on_imu(self, msg):
        g = msg.angular_velocity
        rate = np.array([g.x, g.y, g.z])
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # a rate far from the known offset means that the robot is being turned by hand or pushed
        moved = self.count >= SAMPLES and np.abs(rate - self.offset).max() > 0.02
        if self.still_since is not None and t - self.still_since > SETTLE and not moved:
            self.count = min(self.count + 1, MEMORY)
            self.offset += (rate - self.offset) / self.count
            if self.count == SAMPLES:
                self.get_logger().info(f'Gyro calibrated, offset {np.round(self.offset, 4)} rad/s')
        if self.count < SAMPLES:
            return
        g.x, g.y, g.z = (float(v) for v in rate - self.offset)
        msg.orientation_covariance[0] = -1.0     # raw data has no orientation; the filter adds it
        msg.angular_velocity_covariance = [4e-6, 0.0, 0.0, 0.0, 4e-6, 0.0, 0.0, 0.0, 4e-6]
        msg.linear_acceleration_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Gyro()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
