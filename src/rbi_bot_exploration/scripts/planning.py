"""Where to look next: the calculations of the exploration, without ROS.

A frontier is known free floor beside unknown floor. rbi_bot does not drive to it, only to a place from which it can be
seen. Narrow aisles in which vehicles were seen driving are avoided as long as there is another way.
"""
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

CELL = 0.2             # m, grid used here; the map itself is finer
FREE, UNKNOWN, SOLID = 0, 1, 2
PASS, STAND = 0.50, 0.80       # m, distance to solid things while driving and at a place to stop
LOOK = 9.0             # m, from here a frontier is seen well
STEP = 5.0             # m, places nearer than this only when there is nothing else: many short drives take long
SMALL = 1.0            # m, shorter frontiers are gaps between goods
WIDE = 2.4             # m, distance to solid things from which there is room to go around a forklift
TRAFFIC, NARROW = 1.5, 12.0    # how many times longer a way counts where vehicles drive, and in narrow aisles with vehicles
CLOSE = 2.0            # a way close to solid things counts longer


def coarse(data, step):
    """Map (rows y, columns x; -1 unknown, 0 to 100) -> grid of larger cells."""
    h, w = (n // step * step for n in data.shape)
    b = data[:h, :w].reshape(h // step, step, w // step, step)
    solid, free = (b > 50).sum((1, 3)) >= 1, (b == 0).mean((1, 3)) >= 0.4
    return np.where(solid, SOLID, np.where(free, FREE, UNKNOWN)).astype(np.uint8)


def sees(solid, start, ends):
    """Mask: which of the cells 'ends' (N x 2) are visible from the cell 'start'."""
    if not len(ends):
        return np.zeros(0, bool)
    d = ends - start
    n = max(int(np.abs(d).max()), 1)
    t = np.linspace(0, 1, n + 1)[None, :, None]
    p = np.round(start + d[:, None] * t).astype(int)
    hit = solid[p[..., 0], p[..., 1]]
    return ~(hit & (np.abs(p - ends[:, None]).max(2) > 1)).any(1)       # the frontier itself may touch something solid


class Planner:
    def __init__(self, grid, traffic=None, done=None):
        """grid: coarse(); traffic: mask, vehicles were seen driving here; done: mask, looked at already without success."""
        self.grid = grid
        self.solid = grid == SOLID
        self.room = ndimage.distance_transform_edt(~self.solid) * CELL
        self.traffic = np.zeros(grid.shape, bool) if traffic is None else traffic
        self.done = np.zeros(grid.shape, bool) if done is None else done
        self.open = (grid == FREE) & (self.room > PASS)

    def ways(self, here):
        """Cheapest way from the cell 'here' to every other cell."""
        shape, start = self.grid.shape, here[0] * self.grid.shape[1] + here[1]
        usable = self.open.copy()
        y, x = np.ogrid[:shape[0], :shape[1]]
        usable |= (np.hypot(y - here[0], x - here[1]) * CELL < 1.0) & ~self.solid        # it stands here already
        weight = 1.0 + CLOSE * np.clip(1.2 - self.room, 0, None)
        weight = np.where(self.traffic, weight * np.where(self.room < WIDE, NARROW, TRAFFIC), weight)
        number = np.arange(usable.size).reshape(shape)
        a, b, c = [], [], []
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            s = (slice(0, shape[0] - dy), slice(max(-dx, 0), shape[1] - max(dx, 0)))
            e = (slice(dy, shape[0]), slice(max(dx, 0), shape[1] - max(-dx, 0)))
            ok = usable[s] & usable[e]
            a.append(number[s][ok])
            b.append(number[e][ok])
            c.append(((weight[s] + weight[e])[ok] / 2) * np.hypot(dy, dx) * CELL)
        a, b, c = map(np.concatenate, (a, b, c))
        graph = coo_matrix((c, (a, b)), shape=(usable.size,) * 2).tocsr()
        cost, self.before = dijkstra(graph, directed=False, indices=start, return_predecessors=True)
        self.cost, self.start = cost.reshape(shape), start
        return self.cost

    def way(self, there):
        """Cells of the way to 'there', from ways()."""
        k, out = there[0] * self.grid.shape[1] + there[1], []
        while k >= 0:
            out.append(divmod(int(k), self.grid.shape[1]))
            k = self.before[k] if k != self.start else -1
        return np.array(out[::-1])

    def frontiers(self):
        """List of N x 2 cells, one entry for each open edge of the map."""
        beside = ndimage.binary_dilation(self.grid == UNKNOWN, np.ones((3, 3))) & (self.grid == FREE) & ~self.done & (self.room > 0.3)
        names, n = ndimage.label(beside, np.ones((3, 3)))
        size = ndimage.sum(beside, names, np.arange(1, n + 1)) * CELL if n else []
        cells = np.argwhere(names > 0)
        name = names[cells[:, 0], cells[:, 1]]
        return [cells[name == k + 1] for k in np.flatnonzero(np.asarray(size) >= SMALL)]

    def choose(self, here, heading, avoid=()):
        """Best next place to look from: (cell, middle of what is seen there, metres of frontier) or None.
        avoid: cells that could not be reached."""
        edges = self.frontiers()
        if not edges:
            return None
        self.ways(here)
        edge = np.concatenate(edges)
        near = ndimage.distance_transform_edt(~np.isin(np.arange(self.grid.size), edge[:, 0] * self.grid.shape[1] + edge[:, 1]).reshape(self.grid.shape)) * CELL
        good = np.isfinite(self.cost) & (self.room > STAND) & (near < LOOK) & (self.grid == FREE)
        good &= ~(self.traffic & (self.room < WIDE))
        for c in avoid:
            y, x = np.ogrid[:good.shape[0], :good.shape[1]]
            good &= np.hypot(y - c[0], x - c[1]) * CELL > 1.2
        places = np.argwhere(good)
        places = places[(places % 4 == 0).all(1)] if (places % 4 == 0).all(1).sum() > 5 else places
        if not len(places):
            return None
        places = places[np.argsort(self.cost[places[:, 0], places[:, 1]])]
        far = self.cost[places[:, 0], places[:, 1]] >= STEP
        best = None
        for p, near in [*zip(places[far], np.zeros(far.sum(), bool)), *zip(places[~far], np.ones((~far).sum(), bool))]:
            cost = self.cost[p[0], p[1]]
            if near and best is not None and best[0] > 0.1:
                break
            if best is not None and 12.0 / (cost + 4.0) < best[0]:
                continue              # even the most that counts could not be better from here
            e = edge[np.hypot(*(edge - p).T) * CELL < LOOK]
            e = e[sees(self.solid, p, e)]
            gain = len(e) * CELL
            if gain < max(SMALL / 2, 0.1 * (cost - 5.0)):        # not worth such a long drive
                continue
            a = np.arctan2(*(p - here).astype(float)) - heading if cost > 1.0 else 0.0
            value = min(gain, 12.0) / (cost + 4.0 + 1.5 * abs(np.arctan2(np.sin(a), np.cos(a))))
            if best is None or value > best[0]:
                best = value, tuple(p), e.mean(0), gain
        return best and best[1:]

    def seen_from(self, here, distance):
        """Frontier cells that are visible from here within this distance."""
        edges = self.frontiers()
        if not edges:
            return np.zeros((0, 2), int)
        e = np.concatenate(edges)
        e = e[np.hypot(*(e - here).T) * CELL < distance]
        return e[sees(self.solid, np.array(here), e)]
