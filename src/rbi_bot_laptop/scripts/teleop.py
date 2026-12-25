#!/usr/bin/env python3
"""Keyboard teleop for rbi_bot: base, arm, gripper and e-stop. All commands pass the safety node."""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

HELP = """
rbi_bot teleop (keep this terminal focused)
  Drive : w forward   s back   a turn left   d turn right   space stop
  Arm   : 1/2 base    3/4 shoulder    5/6 elbow    7/8 wrist
  Grip  : o open      c close
  Pose  : p stow (use this before driving)   h home, arm out
  Safety: e emergency stop    r release
  x quit
"""
ARM = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4']
FINGERS = ['finger_front_joint', 'finger_rear_joint']
LIMITS = [(-3.1, 3.1), (-1.2, 1.2), (-1.5, 1.5), (-1.8, 1.8)]
STOW, HOME = [0.0, -1.1, 0.4, -0.1], [0.0] * 4
DRIVE = {'w': (0.4, 0.0), 's': (-0.4, 0.0), 'a': (0.0, 0.6), 'd': (0.0, -0.6)}
STEP = 0.05


def main():
    rclpy.init()
    node = rclpy.create_node('rbi_bot_teleop')
    drive = node.create_publisher(Twist, '/cmd_vel', 1)
    arm = node.create_publisher(JointState, '/arm_cmd', 10)
    stop = node.create_publisher(Bool, '/e_stop', 10)
    real = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: real.update(zip(m.name, m.position)), 10)
    target, last_arm = None, 0.0
    speed, last_drive, driving = (0.0, 0.0), 0.0, False

    def send(names, positions):
        arm.publish(JointState(name=names, position=[float(p) for p in positions]))

    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print(HELP)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            if select.select([sys.stdin], [], [], 0.05)[0]:
                key = os.read(sys.stdin.fileno(), 1).decode(errors='ignore').lower()  # unbuffered
                if not key:
                    continue
                if key == 'x':
                    break
                if key in DRIVE:
                    speed, last_drive, driving = DRIVE[key], time.monotonic(), True
                elif key == ' ':
                    last_drive = 0.0
                elif key in '12345678' and all(n in real for n in ARM):
                    if target is None or time.monotonic() - last_arm > 1.0:
                        target = [real[n] for n in ARM]  # start from where the arm really is
                    joint, sign = (int(key) - 1) // 2, 1 if int(key) % 2 else -1
                    low, high = LIMITS[joint]
                    target[joint] = min(high, max(low, target[joint] + sign * STEP))
                    last_arm = time.monotonic()
                    send(ARM, target)
                elif key in 'ph':
                    target = list(STOW if key == 'p' else HOME)
                    last_arm = time.monotonic()
                    send(ARM, target)
                elif key in 'oc':
                    send(FINGERS, [0.0, 0.0] if key == 'o' else [-0.048, 0.048])
                elif key in 'er':
                    stop.publish(Bool(data=key == 'e'))
                    print('EMERGENCY STOP, r to release' if key == 'e' else 'released')
            if driving:  # publish only while a drive key is used, then one stop
                msg = Twist()
                if time.monotonic() - last_drive < 0.6:
                    msg.linear.x, msg.angular.z = speed
                else:
                    driving = False
                drive.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        if rclpy.ok():
            drive.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
