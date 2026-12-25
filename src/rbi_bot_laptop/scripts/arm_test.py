#!/usr/bin/env python3
"""Arm test: arm and gripper. Start  ros2 launch rbi_bot_arm arm.launch.py sim:=true  first.

A box of 6 x 6 x 8 cm is put on the floor in front of rbi_bot, picked up and put down 30 cm away. Then e-stop, driving
with the arm out, impossible places and a dead controller are tried. The true place of the box is used for judging only.
"""
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

ARM = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4']
STOW = [0.0, -1.1, 0.4, -0.1]
FROM, TO, HEIGHT = (0.82, 0.06), (0.80, -0.24), 0.08
BOX = """<?xml version="1.0"?><sdf version="1.8"><model name="pick_box"><link name="link">
<inertial><mass>0.25</mass><inertia><ixx>0.00021</ixx><iyy>0.00021</iyy><izz>0.00015</izz></inertia></inertial>
<collision name="c"><geometry><box><size>0.06 0.06 0.08</size></box></geometry>
<surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>
<visual name="v"><geometry><box><size>0.06 0.06 0.08</size></box></geometry>
<material><ambient>0.8 0.5 0.2 1</ambient><diffuse>0.8 0.5 0.2 1</diffuse></material></visual></link></model></sdf>"""


class Test(Node):
    def __init__(self):
        super().__init__('rbi_bot_arm_test')
        self.joints, self.speed, self.fastest, self.truth, self.safety, self.failed = {}, {}, 0.0, None, '', 0
        self.stamp, self.before = 0.0, None
        self.stop = self.create_publisher(Bool, '/e_stop', 10)
        self.drive = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Odometry, '/ground_truth', lambda m: setattr(self, 'truth', m), 10)
        self.create_subscription(String, '/safety/state', lambda m: setattr(self, 'safety', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_joints(self, m):
        self.joints.update(zip(m.name, m.position))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        now = [self.joints.get(n, 0.0) for n in ARM]
        if self.before is None:
            self.before = t, now
        elif t - self.before[0] >= 0.1:
            self.now_speed = max(abs(a - b) for a, b in zip(now, self.before[1])) / (t - self.before[0])
            self.fastest = max(self.fastest, self.now_speed)
            self.before = t, now
    now_speed = 0.0

    def check(self, ok, text):
        self.failed += not ok
        print(('PASS  ' if ok else 'FAIL  ') + text, flush=True)

    def run(self, seconds, until=None):
        start = time.monotonic()
        while time.monotonic() - start < seconds and not (until and until()):
            rclpy.spin_once(self, timeout_sec=0.02)
        return time.monotonic() - start

    @staticmethod
    def box():
        """True place of the box (x, y, z) and how far it leans (rad)."""
        text = subprocess.run(['gz', 'model', '-m', 'pick_box', '-p'], capture_output=True, text=True, timeout=20).stdout
        v = [[float(n) for n in r.split()] for r in re.findall(r'\[([-0-9.e ]+)\]', text)]
        v = [r for r in v if len(r) == 3][-2:]
        return v[0], max(abs(v[1][0]), abs(v[1][1]))

    def pick(self, *args):
        self.log = tempfile.TemporaryFile('w+')
        return subprocess.Popen(['ros2', 'run', 'rbi_bot_arm', 'pick.py', *map(str, args)], stdout=self.log, stderr=subprocess.STDOUT)

    def says(self):
        self.log.seek(0)
        return re.findall(r'\[rbi_bot_picker\]: (.*)', self.log.read())

    def off(self, target):
        return max(abs(self.joints[n] - t) for n, t in zip(ARM, target))

    def main(self):
        self.run(90, until=lambda: self.truth and len(self.joints) >= 6 and self.safety)
        if not (self.truth and self.joints):
            self.check(False, 'no data: is arm.launch.py sim:=true running?')
            return
        self.stop.publish(Bool(data=False))
        with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
            f.write(BOX)
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'pick_box', '-file', f.name, '-x', str(FROM[0]), '-y', str(FROM[1]), '-z', '0.041'],
                       capture_output=True, timeout=60)
        os.unlink(f.name)
        self.run(2)

        # 1. pick and place
        job, highest = self.pick(*FROM, HEIGHT, *TO), 0.0
        start = time.monotonic()
        while job.poll() is None and time.monotonic() - start < 400:
            self.run(0.5)
            highest = max(highest, self.box()[0][2])
        if job.poll() is None:
            job.kill()
        (x, y, z), lean = self.box()
        self.check(job.poll() == 0, f'pick and place ended well: {self.says()[-1:]} after {time.monotonic() - start:.0f} s')
        self.check(highest > 0.12, f'box was lifted {100 * (highest - 0.04):.0f} cm (over 8)')
        self.check(math.dist((x, y), TO) < 0.03 and lean < 0.1 and z < 0.05,
                   f'box stands {1000 * math.dist((x, y), TO):.0f} mm from the wanted place (under 30), leaning {math.degrees(lean):.0f} deg')
        self.check(self.off(STOW) < 0.04, 'arm is back in the driving pose')
        self.check(self.fastest < 0.65, f'fastest joint {self.fastest:.2f} rad/s (limit 0.6, measured to 0.05)')
        if job.poll() != 0:
            print('      ' + '\n      '.join(self.says()))
            return

        # 2. e-stop while the arm moves; afterwards it must not go on by itself
        job = self.pick(*TO, HEIGHT, *FROM)
        self.run(90, until=lambda: self.now_speed > 0.25 and self.off(STOW) > 0.3)
        moving = self.now_speed
        self.stop.publish(Bool(data=True))
        self.now_speed, used = 9.0, 0.0
        used = self.run(5, until=lambda: self.now_speed < 0.02)
        held = [self.joints[n] for n in ARM]
        self.check(moving > 0.2 and used < 1.0, f'e-stop: arm moving at {moving:.2f} rad/s stopped after {used:.2f} s (under 1)')
        self.run(3)
        drift = self.off(held)
        self.stop.publish(Bool(data=False))
        self.run(4)
        self.check(drift < 0.02 and self.off(held) < 0.02, f'after the release it stays where it is ({self.off(held):.3f} rad)')
        self.run(20, until=lambda: job.poll() is not None)
        self.check(job.poll() == 1, f'the job was given up: {self.says()[-1:]}')

        # 3. no driving with the arm out
        a = self.truth.pose.pose.position
        end = time.monotonic() + 3
        while time.monotonic() < end:
            self.drive.publish(Twist(linear=type(Twist().linear)(x=0.3)))
            self.run(0.1)
        b = self.truth.pose.pose.position
        self.check(math.dist((a.x, a.y), (b.x, b.y)) < 0.01, f'drive command with the arm out: rbi_bot stands ("{self.safety}")')
        job = self.pick('stow')
        self.run(120, until=lambda: job.poll() is not None)
        self.check(job.poll() == 0 and self.off(STOW) < 0.04, f'arm back in the driving pose on request: {self.says()[-1:]}')
        a, end = self.truth.pose.pose.position, time.monotonic() + 3
        while time.monotonic() < end:
            self.drive.publish(Twist(linear=type(Twist().linear)(x=-0.3)))
            self.run(0.1)
        b = self.truth.pose.pose.position
        self.check(math.dist((a.x, a.y), (b.x, b.y)) > 0.1, 'then it drives again')
        self.run(2)

        # 4. places it cannot or must not reach
        for place, name in (((1.4, 0.0), 'too far away'), ((0.45, 0.0), 'on its own deck')):
            job = self.pick(*place, HEIGHT)
            self.run(120, until=lambda: job.poll() is not None)
            self.check(job.poll() == 1 and self.off(STOW) < 0.04, f'box {name}: refused, arm did not move: {self.says()[-1:]}')

        # 5. the controller dies in the middle of a movement, as when the Wi-Fi breaks
        job = self.pick(*FROM, HEIGHT)         # no box is there now; the arm only has to be on its way
        self.run(90, until=lambda: self.now_speed > 0.25 and self.off(STOW) > 0.3)
        moving = self.now_speed
        me = os.environ.get('ROS_DOMAIN_ID', '0')
        for pid in subprocess.run(['pgrep', '-f', 'ros2_control_node'], capture_output=True, text=True).stdout.split():
            try:
                env = open(f'/proc/{pid}/environ').read().split('\0')
            except OSError:
                continue
            if (f'ROS_DOMAIN_ID={me}' in env) or (me == '0' and not any(e.startswith('ROS_DOMAIN_ID=') for e in env)):
                os.kill(int(pid), signal.SIGKILL)
        self.now_speed = 9.0
        used = self.run(5, until=lambda: self.now_speed < 0.02)
        self.check(moving > 0.2 and used < 1.0, f'controller killed: arm moving at {moving:.2f} rad/s stopped after {used:.2f} s (under 1)')
        job.send_signal(signal.SIGINT)


def main():
    rclpy.init()
    test = Test()
    test.main()
    print(f'\nARM TEST {"FAILED" if test.failed else "PASSED"}')
    sys.exit(1 if test.failed else 0)


if __name__ == '__main__':
    main()
