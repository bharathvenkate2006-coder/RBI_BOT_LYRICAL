"""Speed AND turning of vehicles seen by a lidar, so that a turning forklift is predicted on its curve.

The shared tracker follows vehicles as if they only slid straight on. Here the points of a vehicle from TIME seconds
ago are shifted and rotated onto those of now.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

TIME = 0.6            # s between the two looks
MAX_TURN = 0.8        # rad/s, no vehicle turns faster
MAX_ANGLE = 1.57      # rad, corners are not longer than this
SMOOTH = 0.25         # s
SEEN = 0.85           # part of the points that should be seen in both looks
FORKLIFT, SMALL = (3.6, 1.2), (2.5, 0.8)      # m, length and width of vehicles, see box()
LENGTH = 2.5          # m, assumed length of vehicles that are not completely visible
KEEP = 1.5            # s, a vehicle is carried on without being seen
FULL = 1.3            # m/s, usual speed of vehicles in the warehouse
FAN = 0.5             # rad/s, a vehicle that drives straight on can begin to turn like this at any moment


def turned(p, a):
    c, s = np.cos(a), np.sin(a)
    return np.stack([c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]], -1)


def axis(p):
    """Direction (0 to 90 degrees) of the sides of a box-shaped vehicle whose outline points are p, or None."""
    a = np.radians(np.arange(0.0, 90.0, 3.0))
    for fine in (np.radians(np.arange(-3.0, 3.1, 1.0)), None):
        c, s = np.cos(a)[:, None], np.sin(a)[:, None]
        q = np.stack([c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]])
        off = np.minimum(q - q.min(2, keepdims=True), q.max(2, keepdims=True) - q).min(0)   # to the nearest side
        off = np.minimum(off, 0.2).mean(1)
        best = int(np.argmin(off))
        if fine is not None:
            a = a[best] + fine
    return a[best] if off[best] < 0.05 else None


def quarter(a):
    """The angle to the nearest side of a box."""
    return a - np.round(a / (np.pi / 2)) * np.pi / 2


def body(k, stamp, p):
    """Uses the direction of the vehicle's sides: how fast it changes is the turning, known sooner than from fit().
    A wheeled vehicle that does not turn drives along its own body, so the sideways part of its speed is an error."""
    a = axis(p) if len(p) >= 12 else None
    if a is None or np.hypot(*k['v']) < 0.3:
        k['sides'] = []
        return
    k['sides'] = [h for h in k.get('sides', []) if stamp - h[0] < 0.45] + [(stamp, a)]
    if stamp - k['sides'][0][0] > 0.25:
        t, b = np.array(k['sides']).T
        w = np.clip(np.polyfit(t - t[-1], quarter(b - b[-1]), 1)[0], -MAX_TURN, MAX_TURN)
        k['w'] += 0.5 * (w - k['w'])
    off = quarter(np.arctan2(k['v'][1], k['v'][0]) - a)
    if abs(k['w']) < 0.2 and abs(off) < 0.6:
        k['v'] = turned(k['v'], -0.5 * off)


def at(v, w, step):
    """Speed of a point of the vehicle that is 'step' away from the one with speed v."""
    return v + w * np.array([-step[1], step[0]])


def fit(old, new, dt, v, w):
    """Movement of the old points onto the new ones: (speed of the middle now, turning, middle now) or None."""
    middle, tree, before, best = old.mean(0), cKDTree(new), cKDTree(old), None
    v = turned(v, -w * dt / 2)                  # mean speed over the time
    for w0 in np.unique(np.clip([0.0, w, w - 0.25, w + 0.25, -0.5, 0.5], -MAX_TURN, MAX_TURN)):
        a, move = w0 * dt, v * dt
        for limit in (0.6, 0.4, 0.25, 0.15, 0.15, 0.15):
            d, i = tree.query(turned(old - middle, a) + middle + move)
            good = d < limit
            if good.sum() < 10:
                break
            p, t = old[good] - middle, new[i[good]]
            pm, tm = p.mean(0), t.mean(0)
            p, t = p - pm, t - tm
            a = np.arctan2((p[:, 0] * t[:, 1] - p[:, 1] * t[:, 0]).sum(), (p * t).sum())
            a = np.clip(a, -MAX_TURN * dt, MAX_TURN * dt)
            move = tm - turned(pm, a) - middle
        else:
            d, _ = tree.query(turned(old - middle, a) + middle + move)
            # where several movements fit, as along a plain side wall, the one closest to the last idea wins
            back, _ = before.query(turned(new - middle - move, -a) + middle)
            # some points may have been hidden before or be hidden now
            score = sum(np.sort(np.minimum(e, 0.3))[:max(8, int(len(e) * SEEN))].mean() for e in (d, back)) / 2 + 0.03 * np.hypot(*(move / dt - v)) + 0.02 * abs(a / dt - w)
            if best is None or score < best[0]:
                best = score, move / dt, a / dt
    if best is None or best[0] > 0.08:
        return None
    _, chord, turn = best
    return turned(chord, turn * dt / 2), turn, middle + chord * dt


class Vehicles:
    """Follows whole vehicles. New ones come from the shared detector, which finds them by their movement."""

    def __init__(self):
        self.all, self.time = [], None      # each: v, w, cells (points now), middle, past, seen

    def update(self, stamp, points, found, fresh=None):
        """points: x, y; found: (speed, cells) from the shared tracker, or (speed, cells, True) from Starters.
        fresh: mask of the points in places that were free some seconds ago; the others can belong to walls.
        Returns the places in 'points' that belong to vehicles (mask)."""
        dt = 0.0 if self.time is None else min(max(stamp - self.time, 0.0), 0.5)
        self.time = stamp
        mine = np.zeros(len(points), bool)
        for k in self.all:
            k['cells'], k['middle'] = curve(k['cells'], k['v'], k['w'], dt, k['middle']), k['middle'] + turned(k['v'], k['w'] * dt / 2) * dt
            k['v'] = turned(k['v'], k['w'] * dt)
            if stamp - k['fitted'] > 0.25:
                k['w'] *= 0.85          # not confirmed any more: taken to drive straight on
            if not len(points):
                continue
            d = cKDTree(k['cells']).query(points)[0]
            own = d < 0.4 if fresh is None else (d < 0.4) & fresh | (d < 0.2) & (stamp < k['parked'])
            take = ~mine & own & (np.hypot(*(points - k['middle']).T) < 2.6)
            new = np.unique(np.round(points[take] / 0.05), axis=0) * 0.05
            if len(new) < 6:
                continue
            mine |= take
            self.follow(k, stamp, new)
            body(k, stamp, new)
        self.all = [k for k in self.all if stamp - k['seen'] < KEEP]
        for v, cells, *parked in found:
            near = min((cKDTree(k['cells']).query(cells)[0].min() for k in self.all), default=9.0)
            if near > 0.6 and np.hypot(*v) > 0.25:
                self.all.append({'v': np.array(v), 'w': 0.0, 'cells': cells, 'middle': cells.mean(0), 'past': [], 'seen': stamp, 'fitted': stamp,
                                 'parked': stamp + 8.0 if parked else 0.0})
        return mine

    @staticmethod
    def follow(k, stamp, new):
        middle = new.mean(0)
        k['v'], k['middle'] = at(k['v'], k['w'], middle - k['middle']), middle
        k['cells'], k['seen'] = new, stamp
        k['past'] = [h for h in k['past'] if stamp - h[0] < TIME + 0.2] + [(stamp, new)]
        # when the speed is wrong, the search over the full time gets stuck; over half of it, it still finds the way back
        for back in (TIME, TIME / 2):
            old = min(k['past'], key=lambda h: abs(stamp - h[0] - back))
            time, was = stamp - old[0], old[1]
            if time < 0.25 or min(len(new), len(was)) < 10:
                continue
            guess = at(k['v'], k['w'], was.mean(0) + turned(k['v'], -k['w'] * time / 2) * time - middle)
            result = fit(was[::max(1, len(was) // 150)], new, time, guess, k['w'])
            if result is not None and np.hypot(*(result[0] - guess)) < 1.2:
                break
        else:
            return
        part = min(1.0, (stamp - k['fitted']) / SMOOTH)
        k['fitted'] = stamp
        k['v'] = k['v'] + part * (at(result[0], result[1], middle - result[2]) - k['v'])
        k['w'] = k['w'] + part * (result[1] - k['w'])


class Starters:
    """Finds parked vehicles that begin to drive. Their places were never seen free, so the shared detector needs a
    metre of movement; here a separate thing of the size of a vehicle is compared with itself half a second ago."""
    CELL, HALF, BACK = 0.1, 9.0, 0.5       # m, m around the robot, s
    SMALL, LARGE, FAST = 0.5, 4.3, 0.18    # m, m, m/s

    def __init__(self):
        self.past, self.moved = [], []     # (time, things); (time, place, speed) of the last look

    def things(self, p, robot):
        q = p[(np.abs(p - robot) < self.HALF).all(1)]
        if not len(q):
            return []
        ij = ((q - robot + self.HALF) / self.CELL).astype(int)
        grid = np.zeros((int(2 * self.HALF / self.CELL) + 1,) * 2, bool)
        grid[ij[:, 0], ij[:, 1]] = True
        name = ndimage.label(ndimage.binary_dilation(grid, np.ones((3, 3))), np.ones((3, 3)))[0][ij[:, 0], ij[:, 1]]
        out = [q[name == n] for n in np.unique(name)]
        return [c for c in out if len(c) >= 14 and self.SMALL < np.hypot(*np.ptp(c, 0)) < self.LARGE]

    def update(self, stamp, points, robot, vehicles):
        """points: all x, y of the scan; vehicles: those already followed. Returns [(speed, cells, True)]."""
        now = self.things(points, robot)
        old = min(self.past, key=lambda h: abs(stamp - h[0] - self.BACK), default=None)
        self.past = [h for h in self.past if stamp - h[0] < self.BACK + 0.2] + [(stamp, now)]
        if old is None or stamp - old[0] < 0.35:
            return []
        dt, moved, found = stamp - old[0], [], []
        for c in now:
            if any(np.hypot(*(k['middle'] - c.mean(0))) < 2.5 for k in vehicles):
                continue
            was = min(old[1], key=lambda o: np.hypot(*(o.mean(0) - c.mean(0))), default=None)
            if was is None or np.hypot(*(was.mean(0) - c.mean(0))) > 1.0:
                continue
            # cheap look first: most things stand still
            if np.sort(cKDTree(was).query(c)[0])[int(len(c) * 0.9)] < 0.04 or np.sort(cKDTree(c).query(was)[0])[int(len(was) * 0.9)] < 0.04:
                continue
            r = fit(was, c, dt, np.zeros(2), 0.0)
            if r is None or not self.FAST < np.hypot(*r[0]) < 2.5:
                continue
            moved.append((stamp, c.mean(0), r[0]))
            before = [m for m in self.moved if np.hypot(*(m[1] - c.mean(0))) < 0.5 and m[2] @ r[0] > 0.7 * np.hypot(*m[2]) * np.hypot(*r[0])]
            if before and np.hypot(*r[0]) > np.hypot(*before[-1][2]) - 0.05:       # twice the same way
                found.append((r[0] * 1.3, c, True))      # it is getting faster, and this is the mean of the last half second
        self.moved = moved
        return found


def curve(cells, v, w, t, middle=None):
    """Places of the points after t seconds, on the vehicle's curve. v: speed of its middle."""
    if abs(w) < 0.05:
        return cells + v * t
    bend = np.clip(w * t, -MAX_ANGLE, MAX_ANGLE)
    turn = bend / w                            # time spent turning; straight on afterwards
    side = np.array([-v[1], v[0]])
    move = v * np.sin(bend) / w + side * (1 - np.cos(bend)) / w
    middle = cells.mean(0) if middle is None else middle
    return turned(cells - middle, bend) + middle + move + turned(v, bend) * (t - turn)


def solid(points, vehicles):
    """The points that do not belong to a vehicle: racks, walls, goods."""
    for k in vehicles:
        points = points[cKDTree(k['cells']).query(points)[0] > 0.35] if len(points) else points
    return points


def possible(k, w, tree):
    """False if the vehicle would drive into racks or walls when it began to turn like this now."""
    return all((tree.query(curve(k['cells'], k['v'], w, t, k['middle']))[0] < 0.1).sum() < 3 for t in (0.8, 1.6, 2.4, 3.2))


def box(k, sensor, gap):
    """The whole outline of a vehicle, points 'gap' apart. The lidar sees only the sides that face it; the hidden ones
    are added behind them: a wide vehicle is taken to be as long as a forklift."""
    p, v = k['cells'], k['v']
    a, heading = axis(p) if len(p) >= 12 else None, np.arctan2(v[1], v[0])
    a = heading if a is None else a + np.round((heading - a) / (np.pi / 2)) * np.pi / 2
    x, y = turned(p - k['middle'], -a).T
    sx, sy = turned(np.asarray(sensor) - k['middle'], -a)
    x0, x1, y0, y1 = x.min(), x.max(), y.min(), y.max()
    side = x1 - x0 > 1.6                          # a long side is visible
    length, width = (FORKLIFT if y1 - y0 > 1.0 or side else SMALL)
    length, width = max(length, x1 - x0), max(width, y1 - y0)
    if sx > x1:
        x0 = x1 - length
    elif sx < x0:
        x1 = x0 + length
    if sy > (y0 + y1) / 2:
        y0 = y1 - width
    else:
        y1 = y0 + width
    n, m = int(np.ceil((x1 - x0) / gap)) + 1, int(np.ceil((y1 - y0) / gap)) + 1
    u, w = np.linspace(x0, x1, n), np.linspace(y0, y1, m)
    q = np.concatenate([np.column_stack([u, np.full(n, y0)]), np.column_stack([u, np.full(n, y1)]),
                        np.column_stack([np.full(m, x0), w]), np.column_stack([np.full(m, x1), w])])
    return turned(q, a) + k['middle']


def boxes(vehicles, sensor):
    """N x 4: x, y, vx, vy of points all over the vehicles, also of those that stand for a moment."""
    parts = [np.zeros((0, 4), np.float32)]
    for k in vehicles:
        p = box(k, sensor, 0.25)
        middle = (p.min(0) + p.max(0)) / 2
        p = np.concatenate([p, middle + (p - middle) * 0.5, middle[None]])
        parts.append(np.column_stack([p, k['v'] + k['w'] * np.column_stack([-(p - middle)[:, 1], (p - middle)[:, 0]])]).astype(np.float32))
    return np.concatenate(parts)


def lines(vehicles, still=(), sensor=None):
    """N x 6: x, y, vx, vy, turning, sure on a coarse grid, for the controller and the vehicle guard. Each point has its
    own speed, which turns at the given rate (rad/s). The hidden rear of a vehicle is added.

    sure = 1: the vehicle goes on as now. While it turns, also that it stops turning: the end of a turn is seen only
              about half a second later, and then rbi_bot must not stand on the straight line.
    sure = 0: it gets faster (turning 0), or begins to turn left or right, if racks and walls allow it. still: points of those, from solid()."""
    parts, tree = [], cKDTree(still) if len(still) else None
    for k in vehicles:
        speed = np.hypot(*k['v'])
        if speed < 0.1:
            continue
        if sensor is not None:
            p = box(k, sensor, 0.25)
        else:
            back = -k['v'] / speed
            hidden = max(LENGTH - np.ptp(k['cells'] @ back), 0.0)
            p = np.concatenate([k['cells'] + back * d for d in np.arange(0.0, hidden + 0.01, 0.25)])
            p = np.unique(np.round(p / 0.25), axis=0) * 0.25
        ways = [(k['w'], 1.0, 1.0)]
        if abs(k['w']) > 0.1:
            ways.append((0.0, 1.0, 1.0))
        elif speed > 0.4:
            ways += [(w, 0.0, 1.0) for w in (-FAN, FAN) if tree is None or possible(k, w, tree)]
        if speed < FULL - 0.2:         # it has just started or left a corner, and will be faster soon
            ways.append((0.0, 0.0, min(FULL, speed + 0.7) / speed))
        for w, sure, faster in ways:
            q = p if sure else p[::2]
            step = q - k['middle']
            v = k['v'] + w * np.column_stack([-step[:, 1], step[:, 0]])
            parts.append(np.column_stack([q, v * faster, np.full(len(q), w), np.full(len(q), sure)]))
    return np.concatenate(parts).astype(np.float32) if parts else np.zeros((0, 6), np.float32)


def places(vehicles, sensor=None, horizon=5.0, step=0.2, cell=0.1):
    """N x 3: x, y, seconds from now, with the earliest time for each cell, for the planner."""
    parts = []
    for k in vehicles:
        p = np.unique(np.round((k['cells'] if sensor is None else box(k, sensor, cell)) / cell), axis=0) * cell
        parts += [np.column_stack([curve(p, k['v'], k['w'], t, k['middle']), np.full(len(p), t)])
                  for t in np.arange(0.0, horizon + 1e-6, step)]
    if not parts:
        return np.zeros((0, 3), np.float32)
    p = np.concatenate(parts)
    p = p[np.argsort(p[:, 2], kind='stable')]
    _, first = np.unique(np.round(p[:, :2] / cell).astype(int), axis=0, return_index=True)
    return p[first].astype(np.float32)
