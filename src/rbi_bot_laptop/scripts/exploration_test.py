#!/usr/bin/env python3
"""Exploration test: rbi_bot explores by itself, comes back and saves the map. The truth is used for judging only.

  ros2 launch rbi_bot_exploration explore.launch.py sim:=true [traffic:=false]
  ros2 run rbi_bot_laptop exploration_test.py <map folder>/<map> [picture.png] [seconds]      (at the same time)
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from PIL import Image
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy import ndimage
from std_msgs.msg import String
from navigation_test import Test, static_boxes

CELL = 0.1      # m


def reachable(start):
    """True floor that rbi_bot can reach from its start: mask, x and y of the cells."""
    y, x = np.mgrid[-20:20:CELL, -30:30:CELL] + CELL / 2
    solid = np.zeros(x.shape, bool)
    for a, b, _, w, h in static_boxes().values():
        solid |= (np.abs(x - a) < w / 2) & (np.abs(y - b) < h / 2)
    room = ndimage.distance_transform_edt(~solid) * CELL
    names = ndimage.label(room > 0.5)[0]
    return names == names[int((start[1] + 20) / CELL), int((start[0] + 30) / CELL)], x, y


def main():
    file = os.path.expanduser(sys.argv[1])
    picture, limit = sys.argv[2] if len(sys.argv) > 2 else None, float(sys.argv[3]) if len(sys.argv) > 3 else 1500.0
    rclpy.init()
    t, news = Test(), {}
    t.create_subscription(String, '/exploration/state', lambda m: news.update(json.loads(m.data)),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    t.spin(1)
    begin, wall, shown, aisle, traffic = t.t, time.monotonic(), 0.0, 0.0, False
    while news.get('state') not in ('finished', 'stopped') and t.t - begin < limit and not t.hits and not t.touched:
        rclpy.spin_once(t, timeout_sec=0.05)
        if t.t - shown > 30 and t.truth is not None:
            traffic = traffic or t.count_publishers('/traffic/state') > 0
            x, y, _ = t.pose()
            shown = t.t
            print(f'      {t.t - begin:4.0f} s at ({x:.1f}, {y:.1f}), {t.path:.0f} m, {news.get("state")}: goal {news.get("goals")}, {news.get("text")}', flush=True)
    if t.hits or t.touched:
        t.check(False, f'collision {t.touched} {t.hits[:1]}')
        print('      the 13 seconds before it:\n        ' + '\n        '.join(t.history[-130::5]))
    else:
        t.spin(3)
        x, y, _ = t.pose()
        off, e = math.dist((x, y), t.home[:2]), np.array(t.errors)
        aisle = sum(-7 < p[0] < 9 and -0.5 < p[1] < 3.3 for p in t.track) / 10
        print(f'      drove {t.path:.0f} m in {t.t - begin:.0f} s, {news.get("goals")} goals, {aisle:.0f} s in the forklift aisle, '
              f'simulation speed {(t.t - begin) / (time.monotonic() - wall):.2f} x')
        t.check(news.get('state') == 'finished', f'exploration ended by itself: {news.get("state")}, {news.get("text")}')
        t.check(True, 'collisions: 0')
        t.check(t.min_static > 0.05, f'smallest gap to walls, racks and machines {t.min_static:.2f} m (over 0.05) {t.min_place}')
        if traffic:
            t.judge_traffic()
        t.check(e.max() < 1.0, f'position error: median {np.median(e):.2f}, largest {e.max():.2f} (under 1.0), end {e[-1]:.2f} m')
        t.check(off < 0.25, f'back at the start: {off:.2f} m away (under 0.25)')
        t.judge_map(picture)
        floor, wx, wy = reachable(t.home)
        files = [file + s for s in ('.pgm', '.yaml', '.posegraph', '.data')]
        t.check(all(os.path.exists(f) and os.path.getsize(f) > 50 for f in files), f'map saved: {file}.pgm, .yaml, .posegraph, .data')
        if os.path.exists(files[0]) and os.path.exists(files[1]):
            text = dict(row.split(': ', 1) for row in open(files[1]).read().splitlines())
            r, o = float(text['resolution']), json.loads(text['origin'])
            g = np.array(Image.open(files[0]))[::-1]
            mx, my = t.to_map(wx[floor], wy[floor])
            i, j = ((my - o[1]) / r).astype(int), ((mx - o[0]) / r).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < g.shape[0]) & (j < g.shape[1])
            known = np.zeros(len(i), bool)
            known[ok] = g[i[ok], j[ok]] != 205
            t.check(known.mean() > 0.95, f'saved map: {100 * known.mean():.1f}% of the floor rbi_bot can reach is known (over 95%)')
    print(f'\nEXPLORATION TEST {"FAILED" if t.failed else "PASSED"}')
    sys.exit(1 if t.failed else 0)


if __name__ == '__main__':
    main()
