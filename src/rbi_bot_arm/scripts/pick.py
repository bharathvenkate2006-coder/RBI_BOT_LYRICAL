#!/usr/bin/env python3
"""rbi_bot picks up a small box and puts it down at another place. MoveIt plans, the safety node checks every command.

  ros2 run rbi_bot_arm pick.py X Y HEIGHT [TO_X TO_Y]
  ros2 run rbi_bot_arm pick.py stow                      only brings the arm back to its driving pose
X, Y: middle of the box on the floor in base_footprint (m, x forward); HEIGHT of the box. Between 2 and 9 cm wide (along x).
Without TO_X, TO_Y the box stays in the gripper, held up in front.
The place of the box must be known: there is no box detection yet.
Ends with exit code 0 only if the box was held and everything went well. After any problem the arm stops where it is.
"""
import json
import math
import sys
import time

import rclpy
from arm_kinematics import straight_down
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene,
                             RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4']
FINGERS = ['finger_front_joint', 'finger_rear_joint']
STOW, OPEN, CLOSED = [0.0, -1.1, 0.4, -0.1], [0.0, 0.0], [-0.048, 0.048]
GAP = 0.102            # m between the open finger pads
ABOVE = 0.15           # m, height over the box from which the gripper goes straight down
FLOOR = 0.055          # m, lowest height of the middle of the pads: their ends are 4.5 cm lower
SLOW = 0.25            # rad/s, straight up and down
WAIT = 60.0            # s of real time for anything to answer
TOUCH = ['arm_link3', 'finger_front', 'finger_rear']


class Problem(Exception):
    pass


class Picker(Node):
    def __init__(self):
        super().__init__('rbi_bot_picker')
        self.joints, self.safety = {}, ''
        self.odom = self.first = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.create_subscription(String, '/safety/state', lambda m: setattr(self, 'safety', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.state = self.create_publisher(String, '/pick/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.group = ActionClient(self, MoveGroup, '/move_action')
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.valid = self.create_client(GetStateValidity, '/check_state_validity')
        self.running = None

    def on_odom(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.odom = p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def now(self, x, y):
        """The heavy arm turns the whole robot a little when it swings. Where is a place of the start seen from the robot now?"""
        if self.first is None or self.odom is None:
            return x, y
        (x0, y0, a0), (x1, y1, a1) = self.first, self.odom
        wx, wy = x0 + math.cos(a0) * x - math.sin(a0) * y - x1, y0 + math.sin(a0) * x + math.cos(a0) * y - y1
        return math.cos(a1) * wx + math.sin(a1) * wy, -math.sin(a1) * wx + math.cos(a1) * wy

    def tell(self, text):
        self.get_logger().info(text)
        self.state.publish(String(data=json.dumps({'state': text})))

    # ---- waiting, always with a time limit
    def wait(self, done, seconds, what):
        end = time.monotonic() + seconds
        while not done():
            if self.safety == 'stopped by e-stop':
                raise Problem('e-stop')
            if time.monotonic() > end:
                raise Problem(f'{what}: no answer in {seconds:.0f} s')
            rclpy.spin_once(self, timeout_sec=0.05)

    def start(self):
        for a, n in ((self.group, 'MoveIt'), (self.arm, 'arm controller'), (self.gripper, 'gripper controller')):
            self.wait(a.server_is_ready, WAIT, n)
        self.wait(lambda: self.scene.service_is_ready() and self.valid.service_is_ready(), WAIT, 'planning scene')
        self.wait(lambda: all(n in self.joints for n in ARM + FINGERS) and self.safety, WAIT, 'joint positions')
        # The first answer of a server can get lost while the connection is still being made. So first ask for things that
        # change nothing and can be asked again: stay where you are, and a plan that is not driven.
        for client, names, what in ((self.arm, ARM, 'arm controller'), (self.gripper, FINGERS, 'gripper controller')):
            point = JointTrajectoryPoint(positions=[self.joints[n] for n in names], time_from_start=self.length(0.2))
            self.act(client, FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=names, points=[point])), 20.0, what, tries=4)
        goal = self.group_goal([self.joints[n] for n in ARM])
        goal.planning_options.plan_only = True
        self.act(self.group, goal, 60.0, 'MoveIt', tries=4)

    def act(self, client, goal, seconds, what, tries=1):
        for left in reversed(range(tries)):
            sent = client.send_goal_async(goal)
            try:
                self.wait(sent.done, 20.0 if tries == 1 else 5.0, what)
                break
            except Problem:
                if not left or self.safety == 'stopped by e-stop':
                    raise
                self.get_logger().warn(f'{what}: no answer, asking again')
        self.running = sent.result()
        if not self.running.accepted:
            raise Problem(f'{what}: refused')
        result = self.running.get_result_async()
        self.wait(result.done, seconds, what)
        self.running = None
        return result.result().result

    def ask(self, client, request, what):
        answer = client.call_async(request)
        self.wait(answer.done, 20.0, what)
        return answer.result()

    # ---- movements
    def plan_to(self, target, what):
        """MoveIt finds a way around everything it knows and drives it."""
        self.tell(what)
        result = self.act(self.group, self.group_goal(target), 180.0, what)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise Problem(f'{what}: MoveIt error {result.error_code.val}')
        self.arrived(target, what)

    @staticmethod
    def group_goal(target):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name, r.num_planning_attempts, r.allowed_planning_time = 'arm', 5, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 1.0
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(p), tolerance_above=0.005, tolerance_below=0.005, weight=1.0) for n, p in zip(ARM, target)])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    def arrived(self, target, what):
        off = max(abs(self.joints[n] - t) for n, t in zip(ARM, target))
        if off > 0.04:
            raise Problem(f'{what}: arm is {off:.2f} rad beside the target')

    def above(self, x, y, z):
        q = straight_down(*self.now(x, y), z)
        if q is None:
            raise Problem(f'({x:.2f}, {y:.2f}) is out of reach')
        return q

    def straight(self, x, y, z0, z1, what):
        """Straight up or down, checked by MoveIt before it starts."""
        self.tell(what)
        n = max(2, math.ceil(abs(z1 - z0) / 0.02) + 1)
        x, y = self.now(x, y)
        places = [straight_down(x, y, z0 + (z1 - z0) * i / (n - 1)) for i in range(n)]
        if None in places:
            raise Problem(f'{what}: out of reach')
        places.insert(0, [self.joints[n] for n in ARM])
        for q in places[1:]:
            request = GetStateValidity.Request(group_name='arm', robot_state=RobotState(is_diff=True))
            request.robot_state.joint_state = JointState(name=ARM, position=q)
            answer = self.ask(self.valid, request, what)
            if not answer.valid:
                raise Problem(f'{what}: would touch {sorted({c.contact_body_1 for c in answer.contacts} | {c.contact_body_2 for c in answer.contacts})}')
        t, points = 0.0, []
        for a, b in zip(places, places[1:]):
            t += max(max(abs(i - j) for i, j in zip(a, b)) / SLOW, 0.05)
            points.append(JointTrajectoryPoint(positions=b, time_from_start=self.length(t)))
        goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=ARM, points=points))
        result = self.act(self.arm, goal, 30.0 + 10 * t, what)
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise Problem(f'{what}: controller error {result.error_code} {result.error_string}')
        self.arrived(places[-1], what)

    @staticmethod
    def length(t):
        return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))

    def fingers(self, target, what):
        self.tell(what)
        point = JointTrajectoryPoint(positions=target, time_from_start=self.length(1.5))
        self.act(self.gripper, FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=FINGERS, points=[point])), 60.0, what)
        end = time.monotonic() + 1.0
        self.wait(lambda: time.monotonic() > end, 5.0, what)

    def width(self):
        """Present gap between the pads."""
        return GAP + self.joints[FINGERS[0]] - self.joints[FINGERS[1]]

    # ---- what MoveIt knows
    @staticmethod
    def block(name, frame, size, x, y, z, operation=CollisionObject.ADD):
        o = CollisionObject(id=name, operation=operation)
        o.header.frame_id = frame
        o.pose = Pose()
        o.pose.position.x, o.pose.position.y, o.pose.position.z, o.pose.orientation.w = float(x), float(y), float(z), 1.0
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) for s in size])]
        o.primitive_poses = [Pose()]
        o.primitive_poses[0].orientation.w = 1.0
        return o

    def world(self, *objects, attached=()):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(objects)
        scene.robot_state.attached_collision_objects = list(attached)
        if not self.ask(self.scene, ApplyPlanningScene.Request(scene=scene), 'planning scene').success:
            raise Problem('MoveIt did not take over the scene')

    def hold(self, on, x, y, z, size):
        a = AttachedCollisionObject(link_name='arm_link3', touch_links=TOUCH)
        a.object = self.block('box', 'base_footprint', size, x, y, z, CollisionObject.ADD if on else CollisionObject.REMOVE)
        self.world(attached=[a])

    # ---- the job
    def job(self, x, y, height, to=None):
        grip = max(FLOOR, height - 0.03)                  # pads 3 cm below the top of the box, if the floor allows it
        up = grip + ABOVE
        for p in ((x, y), to or (x, y)):
            if straight_down(*p, grip) is None or straight_down(*p, up) is None:
                raise Problem(f'({p[0]:.2f}, {p[1]:.2f}) is out of reach: about 0.70 to 0.95 m in front')
        self.start()
        self.first = self.odom
        if self.first is None:
            self.get_logger().warn('No /odom: cannot correct when the robot turns under the moving arm')
        self.world(self.block('floor', 'base_footprint', (4, 4, 0.02), 0, 0, -0.012),
                   self.block('box', 'base_footprint', (0.06, 0.06, height), x, y, height / 2))
        self.fingers(OPEN, 'open the gripper')
        self.plan_to(self.above(x, y, up), 'move over the box')
        self.world(self.block('box', 'base_footprint', (0.06, 0.06, height), x, y, height / 2, CollisionObject.REMOVE))   # it will be touched now
        self.straight(x, y, up, grip, 'go down')
        self.fingers(CLOSED, 'close the gripper')
        held = self.width()
        if held < 0.015:
            raise Problem(f'nothing in the gripper (gap {1000 * held:.0f} mm)')
        self.tell(f'box held, {1000 * held:.0f} mm wide')
        self.straight(x, y, grip, up, 'lift')
        if self.width() < 0.015:
            raise Problem('the box was lost while lifting')
        self.hold(True, x, y, up - grip + height / 2, (held, 0.06, height))
        if to is None:
            return
        self.plan_to(self.above(*to, up), 'carry the box')
        if self.width() < 0.015:
            raise Problem('the box was lost on the way')
        self.hold(False, 0, 0, 0, (held, 0.06, height))
        self.world(self.block('box', 'base_footprint', (0.06, 0.06, height), *to, height / 2, CollisionObject.REMOVE))
        self.straight(*to, up, grip + 0.004, 'put it down')
        self.fingers(OPEN, 'let go')
        self.straight(*to, grip + 0.004, up, 'go up')
        self.world(self.block('box', 'base_footprint', (0.06, 0.06, height), *to, height / 2))
        self.plan_to(STOW, 'back to the driving pose')


def main():
    v = [float(a) for a in sys.argv[1:] if a.replace('.', '').replace('-', '').isdigit()]
    stow = sys.argv[1:] == ['stow']
    if len(v) not in (3, 5) and not stow:
        sys.exit(__doc__)
    rclpy.init()
    node, code = Picker(), 0
    try:
        if stow:
            node.start()
            node.plan_to(STOW, 'back to the driving pose')
        else:
            node.job(*v[:3], to=tuple(v[3:]) or None)
        node.tell('done')
    except Problem as e:
        code = 1
        if node.running is not None:
            node.running.cancel_goal_async()
            rclpy.spin_once(node, timeout_sec=0.5)
        node.tell(f'stopped: {e}')
    except KeyboardInterrupt:
        code = 1
        if node.running is not None:
            node.running.cancel_goal_async()
    sys.exit(code)


if __name__ == '__main__':
    main()
