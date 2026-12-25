#!/usr/bin/env python3
"""Finds moving vehicles in sensor points: space that was seen free and is being filled now.

The time at which each grid cell was filled shows speed and direction, also when only a part of the vehicle is
visible. No matching of shapes is needed, and new views of walls or racks are not mistaken for movement.
Used by the nodes moving_camera.py (camera) and, later, those of the two lidars.
"""
import numpy as np
from scipy import ndimage

CELL = 0.1            # m
SIZE = 1400           # cells; 140 m around the start
WINDOW = 115          # cells to each side of the robot that are looked at
BINS = 720            # directions for the free space
LOW, HIGH = 0.10, 1.6  # m above the floor
FREE_NEEDED = 4       # looks that must have shown a cell free
FREE_MEMORY = 12.0    # s; older free space is not trusted
TRAIL = 1.6           # s of filling used to measure the speed
MIN_SPEED, MAX_SPEED = 0.25, 2.5
SMOOTH, KEEP = 0.5, 1.5       # s: smoothing of the speed, how long a vehicle is carried on without being seen
KEEP_CUT = 3.0                # s: the same for one that left the picture sideways
LENGTH, LONGEST = 2.5, 4.0    # m, assumed length of vehicles that are not completely visible
MATCH = 0.7                   # s between the two looks that are laid over each other
HORIZON, STEP = 5.0, 0.2   # s, prediction


class MovingObjects:
    def __init__(self):
        self.free = np.zeros((SIZE, SIZE), np.uint8)          # number of looks showing it free
        self.free_time = np.full((SIZE, SIZE), -1e9, np.float32)
        self.filled = np.full((SIZE, SIZE), -1e9, np.float32)  # when free space became filled
        self.since = np.full((SIZE, SIZE), np.inf, np.float32)     # filled without a break since then
        self.past = {}             # for each sensor: (time, moving points) of the last second
        self.t0 = None

    def match(self, past, t, points, guess, visible):
        """Exact speed, by laying the vehicle's points of MATCH seconds ago over those of now.
        None if that is not possible."""
        old = min(past, key=lambda h: abs(t - h[0] - MATCH), default=None)
        if old is None or t - old[0] < 0.35 or len(points) < 15:
            return None
        dt, new = t - old[0], points[:, :2]
        o = old[1]
        middle = new.mean(0) - guess * dt
        o = o[np.hypot(*(o - middle).T) < np.hypot(*(new - new.mean(0)).T).max() + 0.8]
        if len(o) < 15:
            return None
        velocity, score = overlay(o[::max(1, len(o) // 120)], new, dt, guess, visible)
        return velocity if score > 0.3 else None

    def update(self, stamp, points, origin, max_range, known=(), source=''):
        """points: N x 3 in the odom frame (x, y, height), origin: sensor position there,
        known: vehicles already followed, (velocity, cells) each,
        source: name of the sensor; only pictures of the same sensor are compared.

        Returns (mask of moving points, list of objects: velocity (2,), cells now N x 2 in m,
        True if a part of the known vehicle is outside the picture)."""
        if self.t0 is None:
            self.t0 = stamp
        t = stamp - self.t0
        moving = np.zeros(len(points), bool)
        d = points[:, :2] - origin[:2]
        r = np.hypot(d[:, 0], d[:, 1])
        body = (points[:, 2] > LOW) & (points[:, 2] < HIGH) & (r < max_range)
        angle = ((np.arctan2(d[:, 1], d[:, 0]) + np.pi) / (2 * np.pi) * BINS).astype(int) % BINS
        # free up to the nearest thing in each direction; directions without any point stay unknown
        reach = np.zeros(BINS, np.float32)
        np.maximum.at(reach, angle, np.minimum(r, max_range))
        np.minimum.at(reach, angle[body], r[body])

        # directions next to the edge of the view; what is cut off there seems to stand still
        edge = ndimage.binary_dilation(ndimage.binary_opening(np.tile(reach == 0, 3), np.ones(9)), iterations=6)[BINS:2 * BINS]
        ci, cj = (int(v / CELL) + SIZE // 2 for v in origin[:2])
        i0, j0 = max(ci - WINDOW, 0), max(cj - WINDOW, 0)
        i1, j1 = min(ci + WINDOW, SIZE), min(cj + WINDOW, SIZE)
        if i0 >= i1 or j0 >= j1:
            return moving, []
        win = np.s_[i0:i1, j0:j1]
        free, free_time, filled, since = self.free[win], self.free_time[win], self.filled[win], self.since[win]
        ix = np.floor(points[:, 0] / CELL).astype(int) + SIZE // 2 - i0
        iy = np.floor(points[:, 1] / CELL).astype(int) + SIZE // 2 - j0
        inside = body & (ix >= 0) & (ix < free.shape[0]) & (iy >= 0) & (iy < free.shape[1])
        count = np.zeros(free.shape, np.int32)
        np.add.at(count, (ix[inside], iy[inside]), 1)
        busy = count >= 2

        x = (np.arange(i0, i1) - SIZE // 2 + 0.5) * CELL - origin[0]
        y = (np.arange(j0, j1) - SIZE // 2 + 0.5) * CELL - origin[1]
        gx, gy = np.meshgrid(x, y, indexing='ij')
        rng = np.hypot(gx, gy)
        seen_free = (rng < reach[((np.arctan2(gy, gx) + np.pi) / (2 * np.pi) * BINS).astype(int) % BINS] - 0.25) & (rng > 0.4) & ~busy

        # a cell counts as known free only if its neighbours are too: noise at the edge of a wall is not movement
        clear = (free >= FREE_NEEDED) & (t - free_time < FREE_MEMORY)
        clear = ndimage.minimum_filter(clear, 3) | (t - filled < 0.5)
        new = busy & clear & (t - filled > TRAIL + 1.0)
        filled[new] = t
        since[busy] = np.minimum(since[busy], t)
        since[seen_free] = np.inf
        settled = busy & (t - since > TRAIL)
        free[settled] = 0                                  # stands still now: an ordinary obstacle
        free[seen_free] = np.minimum(free[seen_free] + 1, 50)
        free_time[seen_free] = t

        recent = t - filled < TRAIL
        label, n = ndimage.label(ndimage.binary_dilation(recent), np.ones((3, 3)))
        objects = []
        active = np.zeros(free.shape, bool)
        for k, box in enumerate(ndimage.find_objects(label), 1):
            cells = np.argwhere((label[box] == k) & recent[box]) + [box[0].start, box[1].start]
            if len(cells) < 8:
                continue
            when = filled[cells[:, 0], cells[:, 1]] - t
            place = (cells + [i0 - SIZE // 2 + 0.5, j0 - SIZE // 2 + 0.5]) * CELL
            old = guess = next((v for v, c in known if np.hypot(*(c[::4, None] - place[None, ::4]).transpose(2, 0, 1)).min() < 0.6), None)
            if guess is None:                              # new: a first idea from the times at which its cells were filled
                if np.ptp(when) < 0.3:
                    continue
                m = np.column_stack([place - place.mean(0), np.ones(len(place))])
                fit = np.linalg.lstsq(m, when, rcond=None)[0]
                slow = float(np.hypot(fit[0], fit[1]))     # s per m
                quality = 1 - (when - m @ fit).var() / max(when.var(), 1e-9)
                if slow < 1 / MAX_SPEED / 2 or slow > 1.5 / MIN_SPEED or quality < 0.3:
                    continue
                guess = fit[:2] / slow ** 2 * min(1.0, MAX_SPEED * slow)
            near = ndimage.binary_dilation(label == k, iterations=3)
            velocity = self.match(self.past.get(source, []), t, points[inside][near[ix[inside], iy[inside]] & (t - filled[ix[inside], iy[inside]] < TRAIL + 1.0)], guess,
                                  lambda x, y: ~edge[((np.arctan2(y - origin[1], x - origin[0]) + np.pi) / (2 * np.pi) * BINS).astype(int) % BINS])
            now = np.argwhere(near & busy)
            if len(now) < 3:                                # hidden or gone: the tracker carries it on
                continue
            now = (now + [i0 - SIZE // 2 + 0.5, j0 - SIZE // 2 + 0.5]) * CELL
            to, cut = now - origin[:2], False
            if old is not None and edge[((np.arctan2(to[:, 1], to[:, 0]) + np.pi) / (2 * np.pi) * BINS).astype(int) % BINS].any():
                velocity, cut = old if velocity is None else velocity, True
            if velocity is None or (old is None and np.hypot(*velocity) < MIN_SPEED):
                continue
            active |= near
            objects.append((velocity, now, cut))
        moving[inside] = active[ix[inside], iy[inside]]
        fresh = np.zeros(len(points), bool)
        fresh[inside] = t - filled[ix[inside], iy[inside]] < TRAIL + 1.0
        self.past[source] = [h for h in self.past.get(source, []) if t - h[0] < MATCH + 0.4] + [(t, points[fresh][:, :2])]
        return moving, objects


def overlay(old, new, dt, guess, visible):
    """Velocity that moves the old points onto the new ones best. Where several fit, as along a plain side wall
    of a vehicle, the one closest to the guess wins.
    visible(x, y): inside the picture; points moved out of it do not count, otherwise cut-off vehicles seem slow."""
    res, pad = 0.05, 20
    low = new.min(0) - pad * res
    size = np.ceil((new.max(0) - low) / res).astype(int) + pad
    image = np.zeros(size)
    ij = ((new - low) / res).astype(int)
    image[ij[:, 0], ij[:, 1]] = 1.0
    image = np.minimum(ndimage.gaussian_filter(image, 1.6) * 8, 1.0)
    gx, gy = np.meshgrid(*[low[i] + (np.arange(size[i]) + 0.5) * res for i in (0, 1)], indexing='ij')
    view = visible(gx, gy)
    n = int(MAX_SPEED * dt / res)
    a = np.arange(-n, n + 1) * res
    shift = np.stack(np.meshgrid(a, a, indexing='ij'), -1).reshape(-1, 2)
    shift = shift[np.hypot(*(shift - guess * dt).T) < 1.2 * dt]
    q = ((old[None] + shift[:, None] - low) / res).astype(int)
    ok = ((q >= 0) & (q < size)).all(-1)
    q = np.where(ok[..., None], q, 0)
    count = view[q[..., 0], q[..., 1]] | ~ok
    part = count.mean(1)
    score = (image[q[..., 0], q[..., 1]] * (ok & count)).sum(1) / np.maximum(count.sum(1), 1) - (part < 0.4) - 0.10 * np.hypot(*(shift - guess * dt).T)
    best = score > score.max() - 0.02
    return shift[best].mean(0) / dt, score.max()


class Tracker:
    """Smooths speed and direction of the vehicles found, and carries them on through short gaps in the detection."""

    def __init__(self):
        self.tracks, self.time = [], None      # each: velocity, cells, times: last seen, first seen, last seen completely and cut off

    def known(self):
        return [(k['v'], k['cells']) for k in self.tracks]

    def update(self, stamp, objects):
        dt = 0.0 if self.time is None else min(max(stamp - self.time, 0.0), 0.5)
        self.time = stamp if self.time is None else max(self.time, stamp)     # pictures of two cameras may swap
        for k in self.tracks:
            k['cells'] = k['cells'] + k['v'] * dt
        for v, cells, cut in objects:
            cells = cells + v * (self.time - stamp)
            near = [(np.hypot(*(k['cells'][:, None] - cells[None, ::3]).transpose(2, 0, 1)).min(), i) for i, k in enumerate(self.tracks)]
            gap, i = min(near, default=(9.0, -1))
            if gap > 0.8:
                self.tracks.append({'v': v, 'cells': cells, 'seen': stamp, 'first': stamp, 'whole': stamp, 'cut': -1e9})
                continue
            k = self.tracks[i]
            step = max(stamp - k['seen'], 0.0)
            k['v'] = k['v'] + min(1.0, step / SMOOTH) * (v - k['v'])
            if cut:
                k['cut'] = stamp
            elif stamp - k['cut'] > 1.0:       # just after the edge the visible rear must not replace the hidden front
                k['whole'] = stamp
            if stamp - k['whole'] > 0 and stamp - k['whole'] < KEEP_CUT:
                both = np.unique(np.round(np.concatenate([k['cells'], cells]) / CELL), axis=0) * CELL
                along = both @ k['v'] / max(np.hypot(*k['v']), 1e-6)
                k['cells'] = both[along > along.max() - LONGEST]
            elif step > 0:
                k['cells'] = cells
            else:                              # a second part of the same vehicle in this picture
                k['cells'] = np.concatenate([k['cells'], cells])
            k['seen'] = max(k['seen'], stamp)
        self.tracks = [k for k in self.tracks if self.time - k['seen'] < (KEEP_CUT if k['seen'] - k['cut'] < 0.3 else KEEP)]
        return [(k['v'], k['cells']) for k in self.tracks if k['seen'] - k['first'] > 0.15]


def outline(objects):
    """N x 4 float32: x, y, vx, vy on a coarse grid. The hidden rear of a vehicle is added: at least LENGTH long."""
    parts = []
    for v, cells in objects:
        speed = np.hypot(*v)
        if speed < 0.1:
            continue
        back = -v / speed
        along = cells @ back
        behind = [cells + back * d for d in np.arange(0.0, max(LENGTH - np.ptp(along), 0.0) + 0.01, 0.25)]
        p = np.unique(np.round(np.concatenate(behind) / 0.25), axis=0) * 0.25
        parts.append(np.column_stack([p, np.tile(v, (len(p), 1))]))
    return np.concatenate(parts).astype(np.float32) if parts else np.zeros((0, 4), np.float32)


def predict(objects, horizon=HORIZON):
    """N x 3 float32: x, y, seconds from now, on a CELL grid with the earliest time for each cell."""
    parts = []
    for velocity, cells in objects:
        for dt in np.arange(0.0, horizon + 1e-6, STEP):
            parts.append(np.column_stack([cells + velocity * dt, np.full(len(cells), dt)]))
    if not parts:
        return np.zeros((0, 3), np.float32)
    p = np.concatenate(parts)
    p = p[np.argsort(p[:, 2], kind='stable')]
    _, first = np.unique(np.round(p[:, :2] / CELL).astype(int), axis=0, return_index=True)
    return p[first].astype(np.float32)
