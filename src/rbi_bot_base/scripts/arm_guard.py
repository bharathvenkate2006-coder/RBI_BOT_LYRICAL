"""Geometry check for the rbi_bot arm: distance from the arm to the robot itself and to the floor.

Sizes are those of the original model times SCALE, as in rbi_bot.urdf; change both together. The arm is checked with sample points on its
boxes. It knows nothing about racks or other objects: MoveIt plans around those it is told about.
"""
import itertools
import math

import numpy as np

SCALE = 1.2
MARGIN = 0.03         # m, smallest distance to the robot's own body
FLOOR_MARGIN = 0.005  # m, smaller so the gripper can pick from the floor
BASE = np.array([[-0.40, 0.40], [-0.29, 0.29], [0.0, 0.322]])
# sensors on the deck, real metres: 2D lidar, 3D lidar with its holder, mast, cameras
SENSORS = np.array([[[-0.46, -0.38], [0.24, 0.32], [0.36, 0.46]], [[-0.48, -0.31], [-0.04, 0.04], [1.21, 1.31]],
                    [[-0.48, -0.44], [-0.02, 0.02], [0.38, 1.31]], [[0.47, 0.51], [-0.07, 0.07], [0.27, 0.31]],
                    [[-0.51, -0.47], [-0.07, 0.07], [0.27, 0.31]]]) / SCALE
TURRET_X, TURRET_R, TURRET_TOP = 0.23, 0.06, 0.48


def box(center, size, pitch=0.0):
    c, s = math.cos(pitch), math.sin(pitch)
    grid = np.array(list(itertools.product(np.linspace(-0.5, 0.5, 9), (-0.5, 0.5), (-0.5, 0, 0.5))))
    return (grid * size) @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]).T + center


LINK1 = box((-0.055, 0.09, 0.2053), (0.425, 0.05, 0.078), -1.8326)
LINK2 = box((0.193, 0.03, 0.034), (0.392, 0.05, 0.065), -0.1745)
LINK3 = np.vstack([box((0.0222, 0.085, -0.0611), (0.13, 0.05, 0.052), 1.2217),
                   box((0.0445, 0.085, -0.2497), (0.13, 0.06, 0.145))])  # palm and both fingers


def to_box(points, limits):
    outside = np.maximum(limits[:, 0] - points, points - limits[:, 1])
    return np.where((outside < 0).all(axis=1), outside.max(axis=1),
                    np.linalg.norm(np.maximum(outside, 0), axis=1)).min()


def pitch(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def clearance(q):
    """Smallest distance in metres for [arm_joint1..4]; below MARGIN is too close."""
    r1, r2, r3 = pitch(q[1]), pitch(q[1] + q[2]), pitch(q[1] + q[2] + q[3])
    shoulder = np.array([0.0, 0.0, 0.42])
    elbow = shoulder + r1 @ np.array([-0.11, 0.0, 0.4105])
    wrist = elbow + r2 @ np.array([0.386, 0.0, 0.0681])
    p1, p2, p3 = LINK1 @ r1.T + shoulder, LINK2 @ r2.T + elbow, LINK3 @ r3.T + wrist

    # gripper against link 1: distance to its centre line in the arm's plane, minus half thickness
    a, d = shoulder[[0, 2]], (elbow - shoulder)[[0, 2]]
    v = p3[:, [0, 2]] - a
    t = np.clip(v @ d / (d @ d), 0, 1)[:, None]
    link1 = np.linalg.norm(v - t * d, axis=1).min() - 0.039

    # links 2 and 3 against the turret, still in the arm's own frame
    outer = np.vstack([p2, p3])
    turret = np.hypot(np.maximum(np.hypot(outer[:, 0], outer[:, 1]) - TURRET_R, 0),
                      np.maximum(outer[:, 2] - TURRET_TOP, 0)).min()

    # everything against the base box and the floor
    points = np.vstack([p1, outer])
    c, s = math.cos(q[0]), math.sin(q[0])
    x, y = c * points[:, 0] - s * points[:, 1] + TURRET_X, s * points[:, 0] + c * points[:, 1]
    xyz = np.column_stack([x, y, points[:, 2]])
    base = min(to_box(xyz, b) for b in (BASE, *SENSORS))
    floor = points[:, 2].min() + (MARGIN - FLOOR_MARGIN) / SCALE
    return SCALE * float(min(link1, turret, base, floor))
