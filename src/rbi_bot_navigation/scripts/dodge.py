#!/usr/bin/env python3
"""Vehicle guard: lets drive commands through as long as rbi_bot can still get out of the way of every vehicle afterwards.

The controller only tries small changes of its present movement, so it does not think of braking hard or driving back.
Here some very different movements are tried. If none of them would be safe any more after following the command a
moment longer, the best one is driven right now.

/cmd_vel_nav (Nav2) -> /cmd_vel_safe (to the velocity smoother)
Input: /moving_objects/tracks (vehicles), /local_costmap/costmap (everything solid), /odom (speed), TF.
It never moves rbi_bot by itself: without commands from Nav2 it sends nothing.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt

FRONT, SIDE = 0.51, 0.36                        # m, half length and width of rbi_bot with a small border
V, W = (-0.35, 0.8), (-0.8, 0.8)                # m/s, rad/s
ACCEL, BRAKE, TURN = 0.8, 1.5, 2.0              # m/s2, m/s2, rad/s2, as in the velocity smoother
PART = 0.1                                      # s, step of the driving calculation
SURE = 4.0                                      # s, up to here the way out must also be free of walls
FOLLOW = 0.35                                   # s the command is followed before the way out begins
SPARE, GROW, MOST = 0.25, 0.10, 0.45            # m kept to vehicles; more later, because predictions get worse; at most
MAYBE, UNSURE = 0.10, 0.5                       # m kept to where a vehicle could turn; weight of that in the choice
SOLID = 0.05                                    # m kept to walls, racks and pallets
MAX_ANGLE = 1.57                                # rad, vehicles do not turn further than this
# ways out: speed and turning for how long, twice, and after that. Mostly a turn, then straight on.
TRIES = np.array([(v, 0.0, 99.0, v, 0.0, 99.0, v, 0.0) for v in (-0.35, 0.0, 0.4, 0.8)]
                 + [(v, w, t, v, 0.0, 99.0, v, 0.0) for v in (-0.35, 0.4, 0.8) for w in (-0.8, -0.4, 0.4, 0.8) for t in (0.7, 1.4, 2.1, 4.0)]
                 + [(0.0, w, t, v, 0.0, 99.0, v, 0.0) for v in (-0.35, 0.8) for w in (-0.8, 0.8) for t in (0.6, 1.2, 1.8, 2.4)]
                 + [(0.8, 0.0, t, 0.8, w, 2.0, 0.8, 0.0) for t in (1.0, 2.0, 3.0) for w in (-0.8, 0.8)]
                 # a step to the side: turn and turn back
                 + [(v, w, t, v, -w, t, v, 0.0) for v in (0.4, 0.8) for w in (-0.8, 0.8) for t in (0.7, 1.0, 1.4)])
# looked ahead 7 s, because a faster vehicle from behind comes slowly; closely spaced at first
T = np.round(np.concatenate([np.arange(1, 9) * 0.2, 1.6 + np.arange(1, 9) * 0.3, 4.0 + np.arange(1, 5) * 0.75]) / PART).astype(int) * PART
SHARE = np.diff(T, prepend=0.0) / 0.2


def ahead(points, t):
    """Vehicle points (x, y, vx, vy, turning) after the times t: times x points x 2."""
    x, y, vx, vy, w = points.T
    t = np.asarray(t)[:, None]
    w = np.where(np.abs(w) < 0.02, 0.02, w)
    a = np.clip(w * t, -MAX_ANGLE, MAX_ANGLE)
    s, c, rest = np.sin(a), np.cos(a), t - a / w
    return np.stack([x + (vx * s - vy * (1 - c)) / w + (c * vx - s * vy) * rest,
                     y + (vy * s + vx * (1 - c)) / w + (s * vx + c * vy) * rest], -1)


def drive(state, tries, first=None):
    """Poses (tries x times x 3) from state (x, y, yaw, v, w); 'first' is followed for FOLLOW seconds."""
    n, wait, looks = len(tries), 0.0 if first is None else FOLLOW, np.round(T / PART).astype(int)
    x, y, yaw, v, w = (np.full(n, float(k)) for k in state)
    out, q = np.empty((n, len(T), 3)), 0
    one, two = tries[:, 2], tries[:, 2] + tries[:, 5]
    for k in range(looks[-1]):
        t = k * PART - wait
        if t < 0:
            gv, gw = first
        else:
            part = np.where(t < one, 0, np.where(t < two, 3, 6))
            gv, gw = tries[np.arange(n), part], tries[np.arange(n), part + 1]
        slow = np.where(np.abs(v) > np.abs(gv), BRAKE, ACCEL) * PART
        v = v + np.clip(gv - v, -slow, slow)
        w = w + np.clip(gw - w, -TURN * PART, TURN * PART)
        yaw = yaw + w * PART
        x, y = x + v * np.cos(yaw) * PART, y + v * np.sin(yaw) * PART
        if k + 1 == looks[q]:
            out[:, q] = np.stack([x, y, yaw], -1)
            q += 1
    return out


def gaps(poses, points):
    """Smallest distance from the rectangle to the points (tries x times). points: P x 2, or times x P x 2."""
    if points.shape[-2] == 0:
        return np.full(poses.shape[:2], 9.0)
    d = (points[None] if points.ndim == 3 else points[None, None]) - poses[:, :, None, :2]
    c, s = np.cos(poses[..., 2])[..., None], np.sin(poses[..., 2])[..., None]
    a = np.maximum(np.abs(c * d[..., 0] + s * d[..., 1]) - FRONT, 0)
    b = np.maximum(np.abs(-s * d[..., 0] + c * d[..., 1]) - SIDE, 0)
    return np.sqrt((a * a + b * b).min(-1))


EDGE = np.array([(x, y) for x in np.linspace(-FRONT, FRONT, 8) for y in np.linspace(-SIDE, SIDE, 6) if abs(x) == FRONT or abs(y) == SIDE])


def walls(poses, solid, middle, half=6.5, cell=0.1):
    """Distance of the rectangle's edge to the solid points (tries x times), looked up in a small distance map."""
    n = int(2 * half / cell)
    free = np.ones((n, n), bool)
    ij = np.floor((solid - middle + half) / cell).astype(int)
    ij = ij[((ij >= 0) & (ij < n)).all(1)]
    if not len(ij):
        return np.full(poses.shape[:2], 9.0)
    free[ij[:, 0], ij[:, 1]] = False
    away = distance_transform_edt(free) * cell
    c, s = np.cos(poses[..., 2])[..., None], np.sin(poses[..., 2])[..., None]
    x = poses[..., 0][..., None] + c * EDGE[:, 0] - s * EDGE[:, 1] - middle[0] + half
    y = poses[..., 1][..., None] + s * EDGE[:, 0] + c * EDGE[:, 1] - middle[1] + half
    return away[np.clip((x / cell).astype(int), 0, n - 1), np.clip((y / cell).astype(int), 0, n - 1)].min(-1)


def choose(state, command, tracks, solid, last=None):
    """(speed, turning) to drive now, and the way out it belongs to; None if the command is all right.
    tracks: N x 6 (x, y, vx, vy, turning, sure); solid: M x 2; last: way out chosen in the previous step, time taken off."""
    command = np.clip(command, (V[0], W[0]), (V[1], W[1]))
    if len(tracks):
        tracks = tracks[np.hypot(tracks[:, 0] - state[0], tracks[:, 1] - state[1]) < 13.0]
    sure = tracks[tracks[:, 5] > 0.5]
    if not len(sure):
        return command, None
    if len(solid):
        solid = solid[np.hypot(solid[:, 0] - state[0], solid[:, 1] - state[1]) < 4.5]
    if len(solid):       # the vehicles themselves are solid as well, but they will not stay there
        d = np.hypot(solid[:, None, 0] - sure[None, :, 0], solid[:, None, 1] - sure[None, :, 1]).min(1)
        solid = solid[d > 0.45]
    # what the vehicles may do: go on as now, begin to turn left or right, or get faster
    maybe = tracks[tracks[:, 5] <= 0.5]
    ideas = [ahead(k[:, :5], T) for k in (sure, maybe[maybe[:, 4] < 0], maybe[maybe[:, 4] > 0], maybe[maybe[:, 4] == 0]) if len(k)]
    spare = np.minimum(SPARE + GROW * T, MOST)

    def judge(poses):
        wall = walls(poses, solid, np.array(state[:2]))
        # standing close to a wall is no reason to stop; coming closer to it is
        blocked = wall < np.minimum(SOLID + 0.05, wall[:, :1] - 0.01)
        blocked[:, T > SURE] = False
        return [gaps(poses, k) for k in ideas], blocked

    tries = TRIES if last is None else np.vstack([TRIES, last])
    cars, blocked = judge(drive(state, tries, command))
    free = ~blocked.any(1)
    # one way out has to be good for all ideas: which one is true is only seen when it is too late to change
    for k, car in enumerate(cars):
        free &= (car > (spare if k == 0 else MAYBE)).all(1)
    if free.any():
        return command, None
    cars, blocked = judge(drive(state, tries))
    early = (1.0 - 0.6 * T / T[-1]) * SHARE
    cost = 5.0 * (np.maximum.accumulate(blocked, 1) * early).sum(1)
    for k, car in enumerate(cars):
        hit = np.maximum.accumulate(car < 0.03, 1)
        cost += (1.0 if k == 0 else UNSURE) * ((early * np.maximum(0, 1 - car / spare)).sum(1)
                                                     # a late contact is hardly better: driving back only puts it off
                                                     + 40.0 * hit[:, -1] + (early * hit).sum(1))
    cost += 0.15 * np.abs(tries[:, 0] - command[0]) + 0.05 * np.abs(tries[:, 1] - command[1])
    cost += 0.4 * np.where(tries[:, 4] != 0, tries[:, 2], 0)       # a turn put off is easily put off again and again
    if last is not None:
        cost[-1] -= 0.5          # changing between equal ways out would lead nowhere
    best = tries[int(np.argmin(cost))]
    return best[:2] if best[2] > 0 else best[3:5] if best[2] + best[5] > 0 else best[6:], best


def main():
    import rclpy
    import tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2

    class Guard(Node):
        def __init__(self):
            super().__init__('rbi_bot_vehicle_guard')
            self.speed, self.solid, self.tracks, self.stamp, self.last = (0.0, 0.0), np.zeros((0, 2)), np.zeros((0, 6)), None, None
            self.said, self.before = 0.0, self.get_clock().now()
            self.tf = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.tf, self)
            self.pub = self.create_publisher(Twist, '/cmd_vel_safe', 1)
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
            self.create_subscription(PointCloud2, '/moving_objects/tracks', self.on_tracks, 1)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.on_costmap, latched)
            self.create_subscription(Twist, '/cmd_vel_nav', self.on_command, 1)

        def on_odom(self, msg):
            self.speed = msg.twist.twist.linear.x, msg.twist.twist.angular.z

        def on_costmap(self, msg):
            grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
            j, i = np.nonzero(grid == 100)
            p = np.column_stack([i, j]) * msg.info.resolution + (msg.info.origin.position.x, msg.info.origin.position.y)
            self.solid = np.unique(np.round((p + msg.info.resolution / 2) / 0.1), axis=0) * 0.1

        def on_tracks(self, msg):
            p = np.frombuffer(msg.data, np.float32).reshape(-1, msg.point_step // 4).astype(float)
            if p.shape[1] == 4:          # a system that does not send turning
                p = np.column_stack([p, np.zeros(len(p)), np.ones(len(p))])
            self.tracks, self.stamp = p, Time.from_msg(msg.header.stamp)

        def on_command(self, msg):
            command, now = np.array([msg.linear.x, msg.angular.z]), self.get_clock().now()
            age = 9.0 if self.stamp is None else (now - self.stamp).nanoseconds * 1e-9
            tracks = self.tracks.copy()
            if age < 1.0 and len(tracks) and np.isfinite(command).all():
                try:
                    t = self.tf.lookup_transform('odom', 'base_footprint', Time()).transform
                except tf2_ros.TransformException:
                    t = None
                if t is not None:
                    yaw = 2 * np.arctan2(t.rotation.z, t.rotation.w)
                    tracks[:, :2] = ahead(tracks[:, :5], [max(age, 0.02)])[0]
                    if self.last is not None:
                        self.last[2] -= min((now - self.before).nanoseconds * 1e-9, 0.2)
                    best, self.last = choose((t.translation.x, t.translation.y, yaw, *self.speed), command, tracks, self.solid, self.last)
                    if self.last is not None:
                        self.last = self.last.copy()
                        msg.linear.x, msg.angular.z = float(best[0]), float(best[1])
                        if now.nanoseconds * 1e-9 - self.said > 2.0:
                            self.said = now.nanoseconds * 1e-9
                            self.get_logger().info(f'Avoiding a vehicle: {best[0]:+.2f} m/s, {best[1]:+.2f} rad/s')
            else:
                self.last = None
            self.before = now
            self.pub.publish(msg)

    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
