#!/usr/bin/env python3
"""Traffic test: watches the traffic and rbi_bot. Start sim.launch.py first.

  traffic_test.py loops [seconds]      every vehicle finishes a round without touching anything (default 160 s)
  traffic_test.py hit NAME [seconds]   rbi_bot was started on NAME's route: NAME must not stop for it,
                                      and the collision monitor must report the hit (default 25 s)
"""
import json
import math
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_warehouse'), 'lib', 'rbi_bot_warehouse'))
from warehouse_layout import VEHICLES, gap, static_boxes  # noqa: E402

SIZES = {n: c['size'] for n, c in VEHICLES.items()}
SIZES['tugger_cart'] = VEHICLES['tugger']['trailer'][1:]
SIZES['rbi_bot'] = (0.96, 0.70)


class Test(Node):
    def __init__(self):
        super().__init__('rbi_bot_traffic_test')
        self.pose, self.stamp, self.state, self.collisions = {}, 0.0, {}, None
        self.create_subscription(Odometry, '/ground_truth', lambda m: self.on_pose('rbi_bot', m), 1)
        for n in SIZES:
            if n != 'rbi_bot':
                self.create_subscription(Odometry, f'/traffic/{n}/pose', lambda m, n=n: self.on_pose(n, m), 1)
        self.create_subscription(String, '/traffic/state', lambda m: setattr(self, 'state', json.loads(m.data)), 1)
        self.create_subscription(String, '/collisions', lambda m: setattr(self, 'collisions', json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_pose(self, name, msg):
        p = msg.pose.pose
        self.pose[name] = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w), *SIZES[name])
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'loops'
    name = sys.argv[2] if mode == 'hit' else None
    rest = sys.argv[3:] if mode == 'hit' else sys.argv[2:]
    seconds = float(rest[0]) if rest else (25.0 if mode == 'hit' else 160.0)
    rclpy.init()
    test, failed = Test(), 0

    def check(ok, text):
        nonlocal failed
        failed += not ok
        print(('PASS  ' if ok else 'FAIL  ') + text, flush=True)
    start = time.monotonic()
    while (len(test.pose) < len(SIZES) or not test.state) and time.monotonic() - start < 25:
        rclpy.spin_once(test, timeout_sec=0.1)
    check(len(test.pose) == len(SIZES), f'all vehicles and rbi_bot report their position {sorted(test.pose)}')
    if failed:
        sys.exit(1)
    walls, closest, begin, wall_start, next_look = static_boxes(), {}, test.stamp, time.monotonic(), 0
    waits, rounds_done = set(), {}
    while test.stamp - begin < seconds and time.monotonic() - wall_start < 3 * seconds:
        rclpy.spin_once(test, timeout_sec=0.1)
        for n, s in test.state.items():
            if s['state'].startswith('waiting'):
                waits.add(f'{n} {s["state"]}')
            if s['driven'] >= s['route']:
                rounds_done.setdefault(n, round(test.stamp - begin))
        if mode == 'loops' and len(rounds_done) == len(VEHICLES):
            break
        if time.monotonic() < next_look:
            continue
        next_look = time.monotonic() + 0.05
        names = list(test.pose)
        for i, a in enumerate(names):
            others = [(b, test.pose[b]) for b in names[i + 1:]]
            others += [(k, b) for k, b in walls.items()] if a != 'rbi_bot' else []
            for b, box in others:
                d = gap(test.pose[a], box)
                key = 'rbi_bot' if 'rbi_bot' in (a, b) else 'vehicle' if b in SIZES else 'static'
                if d < closest.get(key, (99,))[0] and {a, b} != {'tugger', 'tugger_cart'}:
                    closest[key] = (d, a, b)
    speed = (test.stamp - begin) / (time.monotonic() - wall_start)
    print(f'      simulation speed {speed:.2f} x real time; waits: {sorted(waits) or "none"}')
    for key, limit in (('static', 0.15), ('vehicle', 0.25)) + ((('rbi_bot', 0.25),) if mode == 'loops' else ()):
        d, a, b = closest[key]
        check(d > limit, f'smallest gap to {key}: {d:.2f} m, {a} and {b} (over {limit})')
    hits = test.collisions or {'count': -1, 'hits': []}
    if mode == 'hit':
        check(not any('rbi_bot' in w for w in waits), 'no vehicle waited for rbi_bot')
        check(any(name in h for h in hits['hits']), f'collision monitor reported {name}: {hits}')
    else:
        check(len(rounds_done) == len(VEHICLES), f'full rounds finished after {rounds_done} s of {seconds:.0f}')
        check(hits['count'] == 0, f'collisions: {hits}')
    print(f'\nTRAFFIC TEST {mode.upper()} {"PASSED" if not failed else "FAILED"}')
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
