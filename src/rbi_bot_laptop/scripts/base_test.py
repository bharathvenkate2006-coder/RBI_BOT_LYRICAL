#!/usr/bin/env python3
"""Base test, about one minute. Start sim.launch.py first and do not run teleop at the same time."""
import math
import sys
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

ARM = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4']
FINGERS = ['finger_front_joint', 'finger_rear_joint']
STOW, REACH = [0.0, -1.1, 0.4, -0.1], [0.8, 0.3, 0.3, -0.3]
INTO_DECK = [2.6, 1.1, 0.9, 0.0]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Test(Node):
    def __init__(self):
        super().__init__('rbi_bot_base_test')
        self.drive = self.create_publisher(Twist, '/cmd_vel', 1)
        self.arm = self.create_publisher(JointState, '/arm_cmd', 10)
        self.stop = self.create_publisher(Bool, '/e_stop', 10)
        self.odom = self.truth = None
        self.count, self.joints = 0, {}
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/ground_truth', lambda m: setattr(self, 'truth', m), 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self)
        self.failed = 0

    def on_odom(self, msg):
        self.odom, self.count = msg, self.count + 1

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def check(self, ok, text):
        self.failed += not ok
        print(('PASS  ' if ok else 'FAIL  ') + text, flush=True)

    def run(self, seconds, v=None, w=0.0, until=None):
        """Spin; send a drive command at 20 Hz if v is given. Returns the time used."""
        start = time.monotonic()
        next_send = start
        while time.monotonic() - start < seconds:
            if v is not None and time.monotonic() >= next_send:
                msg = Twist()
                msg.linear.x, msg.angular.z = v, w
                self.drive.publish(msg)
                next_send += 0.05
            rclpy.spin_once(self, timeout_sec=0.01)
            if until and until():
                break
        return time.monotonic() - start

    def standing(self):
        t = self.truth.twist.twist
        return abs(t.linear.x) < 0.01 and abs(t.angular.z) < 0.01

    def move(self, names, target, seconds):
        self.arm.publish(JointState(name=names, position=target))
        used = self.run(seconds, until=lambda: self.error(names, target) < 0.02)
        return used

    def arm_speed(self):
        a = [self.joints[n] for n in ARM]
        used = self.run(0.1)
        return max(abs(self.joints[n] - p) for n, p in zip(ARM, a)) / used

    def error(self, names, target):
        return max(abs(self.joints[n] - t) for n, t in zip(names, target))

    def main(self):
        self.run(20, until=lambda: self.odom and self.truth and self.joints and self.drive.get_subscription_count())
        if not (self.odom and self.truth and self.joints):
            self.check(False, 'no data: is sim.launch.py running, in a sourced terminal?')
            return
        self.stop.publish(Bool(data=False))
        self.move(ARM, STOW, 8)

        n, s = self.count, time.monotonic()
        self.run(3)
        rate = (self.count - n) / (time.monotonic() - s)
        self.check(rate > 35, f'/odom rate {rate:.0f} Hz (at least 35)')
        frames = ['left_wheel', 'arm_link3', 'finger_front', 'finger_rear']
        missing = [f for f in frames if not self.tf.can_transform('odom', f, Time())]
        self.check(not missing, f'TF from odom to wheels and gripper {"missing " + str(missing) if missing else "complete"}')

        a, b = self.truth.pose.pose, self.odom.pose.pose
        self.run(4, v=0.4)
        used = self.run(3, until=self.standing)
        self.check(used < 1.5, f'command timeout: standing {used:.2f} s after the last command (under 1.5)')
        c, d = self.truth.pose.pose, self.odom.pose.pose
        real = math.dist((a.position.x, a.position.y), (c.position.x, c.position.y))
        odom = math.dist((b.position.x, b.position.y), (d.position.x, d.position.y))
        self.check(real > 1.0 and abs(real - odom) < 0.03 * real,
                   f'forward: true {real:.3f} m, odometry {odom:.3f} m (within 3%: wheel slip is simulated)')

        a, b = yaw(c.orientation), yaw(d.orientation)
        self.run(3, v=0.0, w=0.6)
        self.run(3, until=self.standing)

        def wrap(x):
            return math.degrees(math.atan2(math.sin(x), math.cos(x)))
        real = wrap(yaw(self.truth.pose.pose.orientation) - a)
        odom = wrap(yaw(self.odom.pose.pose.orientation) - b)
        self.check(real > 45 and abs(real - odom) < 5,
                   f'left turn: true {real:.1f} deg, odometry {odom:.1f} deg (within 5)')

        self.run(2.5, v=-3.0)
        speed = abs(self.truth.twist.twist.linear.x)
        self.check(0.65 < speed < 0.84, f'speed limit: asked 3.0 m/s, drove {speed:.2f} m/s (limit 0.8)')

        a = self.truth.pose.pose.position
        self.stop.publish(Bool(data=True))
        used = self.run(4, v=-0.8, until=self.standing)  # commands keep coming during the e-stop
        b = self.truth.pose.pose.position
        self.check(used < 1.0, f'e-stop: standing after {used:.2f} s and '
                   f'{math.dist((a.x, a.y), (b.x, b.y)):.2f} m (under 1 s)')
        self.run(1.5, v=-0.8)
        self.check(self.standing(), 'e-stop: still standing while commands keep coming')
        self.stop.publish(Bool(data=False))
        self.run(1.0)

        used = self.move(ARM, REACH, 12)
        self.check(self.error(ARM, REACH) < 0.02, f'arm reached a test pose in {used:.1f} s')
        self.arm.publish(JointState(name=ARM, position=STOW))
        self.run(0.6)
        before = self.arm_speed()
        self.stop.publish(Bool(data=True))
        start = time.monotonic()
        while self.arm_speed() > 0.02 and time.monotonic() - start < 3:
            pass
        used = time.monotonic() - start
        held = [self.joints[n] for n in ARM]
        self.run(1.0)
        self.check(before > 0.1 and used < 1.0 and self.error(ARM, held) < 0.02 and self.error(ARM, STOW) > 0.1,
                   f'e-stop: arm moving at {before:.2f} rad/s stopped after {used:.2f} s and held its place')
        self.stop.publish(Bool(data=False))
        self.run(0.3)
        self.move(ARM, STOW, 12)
        self.check(self.error(ARM, STOW) < 0.02, 'arm is back in the stow pose')
        self.move(ARM, INTO_DECK, 6)
        a = [self.joints[n] for n in ARM]
        self.run(1.0)
        self.check(self.error(ARM, STOW) > 0.3 and self.error(ARM, INTO_DECK) > 0.1 and self.error(ARM, a) < 0.01,
                   'arm moved, then refused to go into the deck')
        self.move(ARM, STOW, 10)
        self.check(self.error(ARM, STOW) < 0.02, 'arm returned to stow after the refusal')
        self.arm.publish(JointState(name=FINGERS, position=[-0.048, 0.048]))
        self.run(3)
        closed = self.error(FINGERS, [-0.048, 0.048])
        self.arm.publish(JointState(name=FINGERS, position=[0.0, 0.0]))
        self.run(3)
        self.check(closed < 0.005 and self.error(FINGERS, [0.0, 0.0]) < 0.005, 'gripper closed and opened')


def main():
    rclpy.init()
    test = Test()
    try:
        test.main()
    except KeyboardInterrupt:
        test.failed += 1
    print(f'\nBASE TEST {"PASSED" if not test.failed else f"FAILED: {test.failed} check(s)"}')
    code = 1 if test.failed else 0
    test.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
