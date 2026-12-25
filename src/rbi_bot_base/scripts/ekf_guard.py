#!/usr/bin/env python3
"""Starts the position filter (robot_localization) and starts it again if it stays silent.

When many programs start together, ekf_node sometimes never sends anything; then there is no position and no map.
This is only done until the first /odom: a restart later would throw the position back to zero while driving.
All ROS arguments are passed on to ekf_node.
"""
import os
import signal
import subprocess
import sys

import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

WHEELS = 150      # wheel messages (3 s) without any /odom: the filter hangs


class Guard(Node):
    def __init__(self):
        super().__init__('rbi_bot_ekf_guard')
        self.wheels, self.works, self.child = 0, False, None
        self.start()
        self.create_subscription(Odometry, '/wheel_odom', self.on_wheels, qos_profile_sensor_data)
        self.odom = self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.5, self.look)

    def start(self):
        path = os.path.join(get_package_prefix('robot_localization'), 'lib', 'robot_localization', 'ekf_node')
        self.child, self.wheels = subprocess.Popen([path, *sys.argv[1:]]), 0

    def stop(self, how):
        if self.child.poll() is None:
            self.child.send_signal(how)
            try:
                self.child.wait(2)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()

    def on_wheels(self, _):
        self.wheels += 1

    def on_odom(self, _):
        self.works = True

    def look(self):
        if self.child.poll() is not None:
            if self.works:       # do not go on with a position that jumped to zero
                raise SystemExit('ekf_node ended while running')
            self.start()
        elif not self.works and self.wheels > WHEELS:
            self.get_logger().warning('The position filter is silent, starting it again')
            self.stop(signal.SIGKILL)
            self.start()


def main():
    rclpy.init(args=[])
    node = Guard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop(signal.SIGINT)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
