"""Joint angles of the rbi_bot arm for a gripper that points straight down. Measures from rbi_bot.urdf.xacro, in metres."""
import math

TURRET, SHOULDER = 0.276, 0.504          # x of the turret, height of the shoulder in base_link
UPPER, LOWER = (-0.132, 0.4926), (0.4632, 0.08172)      # shoulder to elbow and elbow to wrist (x, z) with all joints at 0
TOOL, SIDE, DOWN = 0.0534, 0.102, 0.34164               # wrist to the middle between the finger pads
LIMITS = ((-3.1, 3.1), (-1.2, 1.2), (-1.5, 1.5), (-1.8, 1.8))


def straight_down(x, y, z):
    """[arm_joint1..4] that bring the middle of the finger pads to x, y, z in base_link, or None if out of reach."""
    x, r2 = x - TURRET, (x - TURRET) ** 2 + y ** 2
    if r2 <= SIDE ** 2:
        return None
    r = math.sqrt(r2 - SIDE ** 2)
    q1 = math.atan2(y, x) - math.atan2(SIDE, r)
    wx, wz = r - TOOL, z + DOWN - SHOULDER
    a, b = math.hypot(*UPPER), math.hypot(*LOWER)
    c = (wx * wx + wz * wz - a * a - b * b) / (2 * a * b)
    if abs(c) > 1:
        return None
    bend = -math.acos(c)                 # elbow up
    first = math.atan2(wz, wx) - math.atan2(b * math.sin(bend), a + b * math.cos(bend))
    q2 = math.atan2(UPPER[1], UPPER[0]) - first
    q3 = math.atan2(LOWER[1], LOWER[0]) - (first + bend) - q2
    q = [q1, q2, q3, -q2 - q3]
    q = [math.atan2(math.sin(v), math.cos(v)) for v in q]
    return q if all(low < v < high for v, (low, high) in zip(q, LIMITS)) else None
