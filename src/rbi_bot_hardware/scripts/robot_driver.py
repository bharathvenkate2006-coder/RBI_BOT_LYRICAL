#!/usr/bin/env python3
"""UNTESTED ON HARDWARE. Runs on the Raspberry Pi: connects ROS with the wheel board and the arm board (ESP32).

/cmd_vel_out, /<joint>/cmd_pos (only from the safety node) -> boards
boards -> /wheel_odom, /imu/raw, /joint_states, /hardware/state (String, only when it changes)
Service /arm/home (std_srvs/Trigger): call it when the arm lies in its driving pose, after every start and e-stop button.
"""
import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from link import Port
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

ARM = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4', 'finger_front_joint', 'finger_rear_joint']
WHEELS = ['left_wheel_joint', 'right_wheel_joint']
WHEEL_STATE = {1: 'no wheel commands', 2: 'e-stop button', 4: 'wheel or encoder fault', 8: 'no IMU'}
ARM_STATE = {1: 'no arm commands', 2: 'e-stop button', 4: 'arm motor fault', 8: 'arm place not known: call /arm/home', 16: 'gripper does not answer'}
SILENT = 0.5        # s without lines from a board


def words(state, table):
    return [t for bit, t in table.items() if int(state) & bit]


class Driver(Node):
    def __init__(self):
        super().__init__('rbi_bot_driver')
        with open(os.path.join(get_package_share_directory('rbi_bot_description'), 'config', 'calibration.yaml')) as f:
            wheels = yaml.safe_load(f)['wheels']
        self.radius, self.track = wheels['radius'], wheels['separation']
        self.timeout = self.declare_parameter('command_timeout', 0.3).value
        self.wheel_port = Port(self.declare_parameter('wheel_port', '/dev/rbi_wheels').value)
        arm = self.declare_parameter('arm_port', '/dev/rbi_arm').value
        self.arm_port = Port(arm) if arm else None
        self.command, self.command_time = (0.0, 0.0), -math.inf
        self.targets = None                          # nothing is sent to the arm before its place is known
        self.wheel_heard = self.arm_heard = -math.inf
        self.wheel_state = self.arm_state = 0
        self.joints = {}
        self.told = None
        self.odom = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.imu = self.create_publisher(Imu, '/imu/raw', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.state = self.create_publisher(String, '/hardware/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, '/cmd_vel_out', self.on_drive, 1)
        for i, n in enumerate(ARM):
            self.create_subscription(Float64, f'/{n}/cmd_pos', lambda m, i=i: self.on_joint(i, m.data), 1)
        self.create_service(Trigger, '/arm/home', self.on_home)
        self.create_timer(0.01, self.read)
        self.create_timer(0.02, self.write)

    def on_drive(self, m):
        v, w = m.linear.x, m.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.command = (v - w * self.track / 2) / self.radius, (v + w * self.track / 2) / self.radius
            self.command_time = time.monotonic()

    def on_joint(self, i, value):
        if self.targets is not None and math.isfinite(value):
            self.targets[i] = value

    def on_home(self, _, answer):
        now = time.monotonic()
        if self.arm_port is None or now - self.arm_heard > SILENT:
            answer.success, answer.message = False, 'the arm board does not answer'
        elif int(self.arm_state) & 6:
            answer.success, answer.message = False, ', '.join(words(self.arm_state, ARM_STATE))
        else:
            self.targets = None
            self.arm_port.write('H', [1.0])
            answer.success, answer.message = True, 'the present place is now the driving pose'
        return answer

    def read(self):
        now, stamp = time.monotonic(), self.get_clock().now().to_msg()
        lines = self.wheel_port.read()
        for kind, v in lines[-3:]:                   # after a pause the old ones are worthless
            if kind != 'S' or len(v) != 12:
                continue
            self.wheel_heard, self.wheel_state = now, v[11]
            for i, n in enumerate(WHEELS):
                self.joints[n] = v[1 + i], v[3 + i]
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
            o.twist.twist.linear.x = (v[3] + v[4]) / 2 * self.radius
            o.twist.twist.angular.z = (v[4] - v[3]) / self.track * self.radius
            for i, c in ((0, 4e-4), (7, 1e-4), (14, 1e-3), (21, 1e-3), (28, 1e-3), (35, 2.5e-3)):
                o.twist.covariance[i] = c
            self.odom.publish(o)
            if not int(v[11]) & 8:
                m = Imu()
                m.header.stamp, m.header.frame_id = stamp, 'imu_link'
                m.orientation_covariance[0] = -1.0
                a, g = m.linear_acceleration, m.angular_velocity
                g.x, g.y, g.z, a.x, a.y, a.z = v[5:11]
                for i in (0, 4, 8):
                    m.angular_velocity_covariance[i], m.linear_acceleration_covariance[i] = 1e-5, 4e-3
                self.imu.publish(m)
        if self.arm_port:
            for kind, v in self.arm_port.read()[-1:]:
                if kind != 'J' or len(v) != 8:
                    continue
                self.arm_heard, self.arm_state = now, v[7]
                if int(v[7]) & 8:                    # place not known: say nothing about the arm, so nothing can plan with it
                    self.targets = None
                    for n in ARM:
                        self.joints.pop(n, None)
                else:
                    if self.targets is None:
                        self.targets = list(v[1:7])
                    self.joints.update({n: (p, 0.0) for n, p in zip(ARM, v[1:7])})

    def write(self):
        now = time.monotonic()
        lost = self.arm_port and (now - self.arm_heard > SILENT or int(self.arm_state) & 8)     # nobody knows where the arm is: do not drive
        self.wheel_port.write('W', (0.0, 0.0) if lost or now - self.command_time > self.timeout else self.command)
        if self.arm_port and self.targets is not None:
            self.arm_port.write('A', self.targets)
        if self.joints and now - self.wheel_heard < SILENT:
            m = JointState(name=list(self.joints))
            m.header.stamp = self.get_clock().now().to_msg()
            m.position = [p for p, _ in self.joints.values()]
            m.velocity = [v for _, v in self.joints.values()]
            self.joint_pub.publish(m)
        text = words(self.wheel_state, WHEEL_STATE) if now - self.wheel_heard < SILENT else ['wheel board does not answer']
        if self.arm_port:
            text += words(self.arm_state, ARM_STATE) if now - self.arm_heard < SILENT else ['arm board does not answer']
        text = ', '.join(dict.fromkeys(t for t in text if t not in ('no wheel commands', 'no arm commands'))) or 'good'
        if text != self.told:
            self.told = text
            self.state.publish(String(data=text))
            if text == 'good':          # two lines: rclpy does not allow one line to log at two levels
                self.get_logger().info('Hardware: good')
            else:
                self.get_logger().error(f'Hardware: {text}')


def main():
    rclpy.init()
    node = Driver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.wheel_port.write('W', (0.0, 0.0))
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
