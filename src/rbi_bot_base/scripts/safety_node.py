#!/usr/bin/env python3
"""rbi_bot safety node: the only node allowed to command the wheels and the arm.

/cmd_vel  (Twist)      -> speed limit, timeout, e-stop -> /cmd_vel_out
/arm_cmd  (JointState) -> joint limits, slow ramp, refuses to hit the robot or floor, e-stop
                                                       -> /<joint>/cmd_pos
/e_stop   (Bool)       true stops the base and holds the arm where it is; false releases
/safety/state (String) stopped by e-stop | waiting for commands | driving | arm is not in the driving pose
/arm/state    (String) holding | moving | refused: too close to the robot or floor
Timing uses the system's steady clock, so it also works when simulation time stands still.
"""
import math
import signal
import time

import rclpy
from arm_guard import MARGIN, clearance
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

# lower, upper: the same limits as in rbi_bot.urdf
ARM = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4']
JOINTS = {'arm_joint1': (-3.1, 3.1), 'arm_joint2': (-1.2, 1.2), 'arm_joint3': (-1.5, 1.5),
          'arm_joint4': (-1.8, 1.8), 'finger_front_joint': (-0.0504, 0.0),
          'finger_rear_joint': (0.0, 0.0504)}


STOW, NEAR = (0.0, -1.1, 0.4, -0.1), 0.15      # rad: with the arm farther from its driving pose rbi_bot does not drive


def clamp(value, low, high):
    return min(high, max(low, value))


class Safety(Node):
    def __init__(self):
        super().__init__('rbi_bot_safety')
        self.max_v = self.declare_parameter('max_linear', 0.5).value
        self.max_w = self.declare_parameter('max_angular', 0.8).value
        self.timeout = self.declare_parameter('command_timeout', 0.5).value
        self.arm_speed = self.declare_parameter('arm_speed', 0.6).value
        self.only_stowed = self.declare_parameter('drive_only_stowed', True).value
        rate = self.declare_parameter('rate', 50.0).value
        self.stopped = False
        self.command, self.command_time = Twist(), -math.inf
        self.period = 1.0 / rate
        self.positions = {}
        self.arm_now = self.arm_target = None  # setpoint sent to the arm, and where it is going
        self.state = self.arm_state = None

        self.drive = self.create_publisher(Twist, '/cmd_vel_out', 1)
        self.joints = {n: self.create_publisher(Float64, f'/{n}/cmd_pos', 1) for n in JOINTS}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/safety/state', latched)
        self.arm_state_pub = self.create_publisher(String, '/arm/state', latched)
        self.create_subscription(Twist, '/cmd_vel', self.on_drive, 1)
        self.create_subscription(JointState, '/arm_cmd', self.on_arm, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Bool, '/e_stop', self.on_stop, 10)
        self.create_timer(self.period, self.tick)

    def on_drive(self, msg):
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.get_logger().warn('Ignored a drive command that is not a number')
            return
        self.command, self.command_time = msg, time.monotonic()

    def on_joints(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def on_arm(self, msg):
        if self.stopped:
            return
        wanted = {n: clamp(p, *JOINTS[n]) for n, p in zip(msg.name, msg.position)
                  if n in JOINTS and math.isfinite(p)}
        for name in wanted.keys() - set(ARM):  # fingers go straight to their target
            self.joints[name].publish(Float64(data=float(wanted[name])))
        if wanted.keys() & set(ARM) and all(n in self.positions for n in ARM):
            if self.arm_target is None:  # start from where the arm really is
                self.arm_now = [self.positions[n] for n in ARM]
            old = self.arm_target or self.arm_now
            self.arm_target = [wanted.get(n, old[i]) for i, n in enumerate(ARM)]

    def move_arm(self):
        """One small step towards the target, all joints arriving together."""
        if self.arm_target is None:
            return
        delta = [t - n for t, n in zip(self.arm_target, self.arm_now)]
        steps = max(abs(d) for d in delta) / (self.arm_speed * self.period)
        step = self.arm_target if steps <= 1 else [n + d / steps for n, d in zip(self.arm_now, delta)]
        space = clearance(step)
        if space < MARGIN and space < clearance(self.arm_now):  # moving away is always allowed
            self.arm_target = None
            self.set_arm_state('refused: too close to the robot or floor')
            self.get_logger().warn('Arm move stopped: it would hit the robot itself or the floor')
            return
        self.arm_now = list(step)
        for name, value in zip(ARM, self.arm_now):
            self.joints[name].publish(Float64(data=float(value)))
        if steps <= 1:
            self.arm_target = None
        self.set_arm_state('holding' if steps <= 1 else 'moving')

    def set_arm_state(self, state):
        if state != self.arm_state:
            self.arm_state = state
            self.arm_state_pub.publish(String(data=state))

    def on_stop(self, msg):
        if msg.data and not self.stopped:
            self.arm_target = None
            self.set_arm_state('holding')
            for name in ARM:  # the gripper keeps its grip
                if name in self.positions:
                    self.joints[name].publish(Float64(data=float(self.positions[name])))
        if msg.data != self.stopped:
            self.get_logger().warn('E-STOP' if msg.data else 'E-stop released')
        self.stopped = msg.data
        self.command_time = -math.inf  # an old command must not restart the robot
        self.tick()

    def tick(self):
        out = Twist()
        if self.stopped:
            state = 'stopped by e-stop'
        elif time.monotonic() - self.command_time > self.timeout:
            state = 'waiting for commands'
        elif self.only_stowed and any(abs(self.positions.get(n, s) - s) > NEAR for n, s in zip(ARM, STOW)):
            state = 'arm is not in the driving pose'
        else:
            state = 'driving'
            out.linear.x = float(clamp(self.command.linear.x, -self.max_v, self.max_v))
            out.angular.z = float(clamp(self.command.angular.z, -self.max_w, self.max_w))
        self.drive.publish(out)
        self.move_arm()
        if state != self.state:
            self.state = state
            self.state_pub.publish(String(data=state))


def main():
    rclpy.init()
    node = Safety()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():  # during shutdown a last publish may fail; anything else is a real error
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C arrives twice under ros2 launch
        try:
            node.drive.publish(Twist())
        except RCLError:
            pass  # ROS has already shut down
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
