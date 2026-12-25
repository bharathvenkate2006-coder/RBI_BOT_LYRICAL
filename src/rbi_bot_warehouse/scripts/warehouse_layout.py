"""Warehouse layout in metres: x east, y north, origin in the middle. Used by the generator and the traffic node.

Traffic keeps left. Vehicles drive closed routes; 'zones' are crossings that only one vehicle may use at a time.
"""
import math

import numpy as np

HALF_X, HALF_Y, WALL_HEIGHT = 30.0, 20.0, 10.0
BAY, DEPTH, RACK_HEIGHT = 2.7, 1.1, 8.2
LEVELS = (2.0, 4.0, 6.0)        # beam heights; pallets also stand on the floor below them
START = (-26.0, -17.6, math.pi / 2)   # rbi_bot start pose in front of charger 3: x, y, yaw

# name: first upright x, number of bays, y of the rack centre
RACKS = {
    'A': (-12.0, 8, 15.45), 'B': (-12.0, 8, 14.35),
    'C': (-12.0, 7, 9.25), 'D': (-12.0, 7, 8.15),
    'E': (-9.3, 7, 5.05), 'F': (-9.3, 7, 3.95),
    'G': (-12.0, 8, -1.15), 'H': (-12.0, 8, -2.25),
    'J': (-12.0, 6, -5.35), 'K': (-12.0, 6, -6.45),
    'L': (-9.3, 7, -11.55), 'M': (-9.3, 7, -12.65),
}
DOCKS = (-10.0, -5.0, 0.0, 5.0, 10.0)   # y of the dock doors in the west wall
FENCE = (23.5, -7.25, 6.0, 4.5)         # robot cell: centre x, y and size

# solid things standing on the floor: name -> (x, y, size x, size y, height)
OBJECTS = {
    'office': (-26.5, 17.25, 7.0, 5.5, 6.4),
    'cube': (22.5, 13.5, 11.0, 9.0, 5.4),          # automated storage cube
    'conveyor_main': (22.5, 3.6, 11.0, 0.8, 0.8),
    'conveyor_feed_1': (19.0, 6.5, 0.8, 5.0, 0.8),
    'conveyor_feed_2': (26.0, 6.5, 0.8, 5.0, 0.8),
    'conveyor_chute_1': (18.5, 2.2, 0.7, 2.0, 0.8),
    'conveyor_chute_2': (22.5, 2.2, 0.7, 2.0, 0.8),
    'conveyor_chute_3': (26.5, 2.2, 0.7, 2.0, 0.8),
    'table_1': (18.5, 0.4, 1.8, 0.8, 0.75),
    'table_2': (22.5, 0.4, 1.8, 0.8, 0.75),
    'table_3': (26.5, 0.4, 1.8, 0.8, 0.75),
    'robot_cell': (*FENCE, 2.0),
    'pillar_1': (-19.6, 6.4, 0.4, 0.4, 10.0),
    'pillar_2': (-19.6, -4.4, 0.4, 0.4, 10.0),
    'pillar_3': (15.9, 6.4, 0.4, 0.4, 10.0),
    'pillar_4': (15.9, -4.4, 0.4, 0.4, 10.0),
    'wrapper': (-14.6, 6.6, 1.5, 1.5, 2.4),        # pallet wrapping machine
    'shelf_unit_1': (8.6, 9.0, 1.6, 0.6, 2.2),
    'shelf_unit_2': (6.4, -5.9, 1.6, 0.6, 2.2),
    'bin_1': (-4.0, -19.5, 1.2, 0.7, 0.9),
    'bin_2': (-2.6, -19.5, 1.2, 0.7, 0.9),
    'empty_pallets_1': (4.0, -19.3, 1.2, 1.0, 1.65),
    'empty_pallets_2': (5.6, -19.3, 1.2, 1.0, 1.05),
    'dock_pallet_1': (-28.0, -7.5, 1.0, 1.2, 0.95),
    'dock_pallet_2': (-28.0, -2.5, 1.0, 1.2, 1.35),
    'dock_pallet_3': (-28.0, 2.5, 1.0, 1.2, 0.15),    # empty pallet, low
    'dock_pallet_4': (-28.0, 7.5, 1.0, 1.2, 1.75),
    'dock_pallet_5': (-26.6, 7.5, 1.0, 1.2, 0.95),
}
OBJECTS.update({f'charger_{i + 1}': (-29.0 + 1.5 * i, -19.8, 0.6, 0.3, 1.2) for i in range(6)})
# mobile shelves that small robots carry to the packers
OBJECTS.update({f'pod_{i}_{j}': (19.0 + 1.1 * i + (2.4 if i > 2 else 0), -13.6 - 1.1 * j - (2.4 if j > 1 else 0), 0.95, 0.95, 2.2)
                for i in range(6) for j in range(4)})

FORKLIFT = {'model': 'forklift', 'size': (3.6, 1.2), 'speed': 1.3, 'accel': 0.5, 'brake': 1.0, 'turn_rate': 0.45, 'radius': 2.2}
AMR = {'model': 'transport_amr', 'size': (1.0, 0.8), 'speed': 1.0, 'accel': 0.5, 'brake': 1.0, 'turn_rate': 0.6, 'radius': 1.0}
SOUTH_LOOP = [(-16.0, -7.9), (12.0, -7.9), (12.0, -16.5), (-16.0, -16.5)]
# boxes are centred on the reference point; start is the distance along the route
VEHICLES = {
    'forklift_1': {**FORKLIFT, 'color': 'lift_yellow', 'start': 30.0,
                   'route': [(-22.0, 12.7), (14.0, 12.7), (14.0, 0.5), (-22.0, 0.5)],
                   'stops': [(-3.0, 12.7, 6.0), (4.0, 0.5, 6.0), (-22.0, 5.0, 8.0)]},
    'forklift_2': {**FORKLIFT, 'color': 'red', 'start': 18.0,
                   'route': [(-17.5, 2.3), (14.0, 2.3), (14.0, -9.9), (-17.5, -9.9)],
                   'stops': [(-1.0, 2.3, 6.0), (2.0, -9.9, 6.0)]},
    'transport_amr_1': {**AMR, 'color': 'teal', 'start': 6.0, 'route': SOUTH_LOOP, 'stops': [(1.5, -16.5, 5.0)]},
    'transport_amr_2': {**AMR, 'color': 'violet', 'start': 45.0, 'route': SOUTH_LOOP, 'stops': [(1.5, -16.5, 5.0)]},
    'transport_amr_3': {**AMR, 'color': 'drum', 'start': 10.0,
                        'route': [(17.8, -2.6), (28.4, -2.6), (28.4, -11.2), (17.8, -11.2)],
                        'stops': [(22.5, -2.6, 8.0), (23.0, -11.2, 6.0)]},
    'tugger': {'model': 'tugger', 'color': 'violet', 'size': (1.5, 0.8), 'speed': 1.2, 'accel': 0.5, 'brake': 1.0,
               'turn_rate': 0.6, 'radius': 1.5, 'start': 12.0, 'trailer': (2.0, 1.5, 0.8),   # distance behind, length, width
               'route': [(-16.0, 18.4), (12.0, 18.4), (12.0, 10.7), (-16.0, 10.7)],
               'stops': [(3.0, 18.4, 6.0), (-6.0, 10.7, 6.0)]},
}
ZONES = {'north_east': (9.8, 16.4, 9.8, 14.6), 'north_west': (-18.2, -13.0, 9.8, 14.6),
         'east': (10.6, 16.4, -0.4, 4.8), 'west': (-20.5, -13.0, -0.4, 4.8),
         'south_east': (10.0, 16.4, -11.9, -7.0), 'south_west': (-19.5, -13.0, -11.9, -7.0)}


class Route:
    """Closed route with round corners, addressed by distance s along it."""

    def __init__(self, corners, radius, step=0.02):
        pts, curv = [], []
        n = len(corners)
        for i in range(n):
            a, b, c, d = (np.array(corners[(i + k) % n], float) for k in (-1, 0, 1, 2))
            u, v, w = ((q - p) / np.linalg.norm(q - p) for p, q in ((a, b), (b, c), (c, d)))
            # arc at corner b, then the straight line towards c
            turn = math.atan2(u[0] * v[1] - u[1] * v[0], u @ v)
            cut = radius * math.tan(abs(turn) / 2)
            normal = np.array([-u[1], u[0]]) * np.sign(turn)
            centre = b - u * cut + normal * radius
            for t in np.arange(0, abs(turn), step / radius):
                r = math.copysign(t, turn)
                k = -normal * radius
                pts.append(centre + [math.cos(r) * k[0] - math.sin(r) * k[1], math.sin(r) * k[0] + math.cos(r) * k[1]])
                curv.append(1 / radius)
            turn2 = math.atan2(v[0] * w[1] - v[1] * w[0], v @ w)
            p, q = b + v * cut, c - v * radius * math.tan(abs(turn2) / 2)
            m = max(1, int(np.linalg.norm(q - p) / step))
            pts += [p + (q - p) * j / m for j in range(m)]
            curv += [0.0] * m
        self.p = np.array(pts)
        seg = np.roll(self.p, -1, axis=0) - self.p
        length = np.linalg.norm(seg, axis=1)
        self.s = np.concatenate([[0], np.cumsum(length)[:-1]])
        self.length = float(length.sum())
        self.yaw = np.arctan2(seg[:, 1], seg[:, 0])
        self.curvature = np.array(curv)

    def index(self, s):
        return int(np.searchsorted(self.s, s % self.length, side='right') - 1)

    def pose(self, s):
        i = self.index(s)
        d = s % self.length - self.s[i]
        return self.p[i][0] + d * math.cos(self.yaw[i]), self.p[i][1] + d * math.sin(self.yaw[i]), float(self.yaw[i])

    def nearest(self, x, y):
        return float(self.s[np.argmin(np.hypot(self.p[:, 0] - x, self.p[:, 1] - y))])


def gap(a, b):
    """Distance between two rectangles (x, y, yaw, length, width); 0 when they touch or overlap."""
    def corners(r):
        c, s = math.cos(r[2]), math.sin(r[2])
        return [(r[0] + c * i * r[3] / 2 - s * j * r[4] / 2, r[1] + s * i * r[3] / 2 + c * j * r[4] / 2)
                for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))]

    def point_to(p, r):
        c, s = math.cos(r[2]), math.sin(r[2])
        dx, dy = p[0] - r[0], p[1] - r[1]
        return math.hypot(max(abs(c * dx + s * dy) - r[3] / 2, 0), max(abs(-s * dx + c * dy) - r[4] / 2, 0))
    ca, cb = corners(a), corners(b)
    for yaw in (a[2], a[2] + math.pi / 2, b[2], b[2] + math.pi / 2):
        ax = (math.cos(yaw), math.sin(yaw))
        pa, pb = ([p[0] * ax[0] + p[1] * ax[1] for p in q] for q in (ca, cb))
        if max(pa) < min(pb) or max(pb) < min(pa):
            return min([point_to(p, b) for p in ca] + [point_to(p, a) for p in cb])
    return 0.0


def static_boxes():
    """Everything solid on the floor as (x, y, yaw, length, width)."""
    boxes = {f'rack_{k}': (x + n * BAY / 2, y, 0.0, n * BAY + 0.3, DEPTH) for k, (x, n, y) in RACKS.items()}
    boxes.update({k: (o[0], o[1], 0.0, o[2], o[3]) for k, o in OBJECTS.items()})
    for k, x, y, a, b in (('wall_e', HALF_X + .1, 0, .2, 2 * HALF_Y), ('wall_w', -HALF_X - .1, 0, .2, 2 * HALF_Y),
                          ('wall_n', 0, HALF_Y + .1, 2 * HALF_X, .2), ('wall_s', 0, -HALF_Y - .1, 2 * HALF_X, .2)):
        boxes[k] = (x, y, 0.0, a, b)
    return boxes
