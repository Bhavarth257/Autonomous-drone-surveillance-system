#!/usr/bin/env python3
"""
Phase 5 acceptance check: follow quality under harder motion.

Requires: ros2 launch follow_sim sim.launch.py teleop:=false   (perception on)

In the open area east of the city, with the camera doing the tracking:
  walk       1.4 m/s straight
  run        3.0 m/s straight
  zigzag     1.5 m/s with a 90 degree turn every 5 s
  stop-go    three cycles of walking 4 s, standing 5 s

Each segment reports follow distance, how much of it the camera stayed
locked, and how much of it the person stayed in frame.
Exit code = number of failed checks.
"""
import math
import os
import sys
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase4 import FOLLOW_DIST, Phase4Check, stats  # noqa: E402

IMG_W, IMG_H = 1280, 720
SOUTH, EAST, NORTH = -math.pi / 2, 0.0, math.pi / 2


class Segment:
    def __init__(self, node):
        self.n = node
        self.range_err, self.locked, self.in_frame = [], [], []
        self.states = set()

    def sample(self):
        n = self.n
        self.states.add(n.state)
        self.range_err.append(n.range_xy() - FOLLOW_DIST)
        self.locked.append(n.locked())
        box = None
        if n.tracks is not None:
            box = next((t.bbox for t in n.tracks.tracks if t.is_target), None)
        self.in_frame.append(box is not None and 0 < box[0] < IMG_W and 0 < box[1] < IMG_H)

    def summary(self):
        mean, worst = stats(self.range_err)
        locked = 100.0 * sum(self.locked) / max(1, len(self.locked))
        framed = 100.0 * sum(self.in_frame) / max(1, len(self.in_frame))
        return mean, worst, locked, framed


def main():
    rclpy.init()
    n = Phase4Check()
    log = n.get_logger().info
    fails = 0

    def check(name, ok, detail):
        nonlocal fails
        fails += 0 if ok else 1
        log(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

    def report(name, seg, max_mean, max_worst):
        mean, worst, locked, framed = seg.summary()
        check(name, abs(mean) < max_mean and worst < max_worst and locked > 97.0 and framed > 95.0,
              f'range err mean {mean:+.2f} m, worst {worst:.2f} m | locked {locked:.1f} % | '
              f'in frame {framed:.1f} % | {sorted(seg.states)}')

    n.spin_for(4.0)
    if n.count_publishers('/target_human/cmd_vel') > 1:
        log('FAIL: another publisher on /target_human/cmd_vel (human_teleop open?) - close it')
        return 98
    if None in (n.state, n.est, n.veh, n.human):
        log('FAIL: missing /mission/state, /target/estimate, odom or local position')
        return 99
    if n.state != 'IDLE':
        log(f'FAIL: mission not idle ({n.state}); land first')
        return 97

    n.place_human(30.0, 185.0, SOUTH)
    n.spin_for(1.5)
    ok, msg = n.call(n.start_cli)
    check('start', ok, msg)
    if not n.wait_state(('FOLLOW', 'ORBIT'), 240):
        log(f'FAIL: never reached the human (state {n.state})')
        return fails + 1
    n.spin_for(6.0)

    def run_segment(speed, secs, seg, skip=4.0):
        t0 = time.time()
        n.walk(speed, secs, lambda: seg.sample() if time.time() - t0 > skip else None)

    # Walk
    seg = Segment(n)
    run_segment(1.4, 20.0, seg)
    report('walk 1.4 m/s', seg, 1.5, 3.0)
    n.spin_for(6.0)

    # Run
    hn, he = n.human
    n.place_human(hn, he, SOUTH)
    seg = Segment(n)
    run_segment(3.0, 14.0, seg, skip=5.0)
    report('run 3.0 m/s', seg, 2.0, 4.0)
    n.spin_for(6.0)

    # Zigzag
    seg = Segment(n)
    for heading in (EAST, NORTH, EAST, SOUTH, EAST, NORTH):
        hn, he = n.human
        n.place_human(hn, he, heading)
        n.spin_for(0.2)
        run_segment(1.5, 5.0, seg, skip=0.0)
    report('zigzag, 90 degree turns', seg, 2.0, 4.5)
    n.spin_for(6.0)

    # Stop-go
    seg = Segment(n)
    orbits_before = n.states_seen.count('ORBIT')
    for _ in range(3):
        run_segment(1.4, 4.0, seg, skip=0.0)
        end = time.time() + 5.0
        while time.time() < end:
            n.spin_for(0.1)
            seg.sample()
    report('stop-go x3', seg, 2.0, 4.5)
    orbits = n.states_seen.count('ORBIT') - orbits_before
    check('circles at each stop', orbits >= 2, f'{orbits} ORBIT entries in 3 stops')

    wrong = n.wrong_samples / max(1, n.visual_samples)
    check('stayed on the target', wrong < 0.01, f'{100 * wrong:.2f} % of {n.visual_samples} locked samples off-target')

    ok, msg = n.call(n.return_cli)
    check('return accepted', ok, msg)
    home = n.wait_state(('IDLE',), 300.0)
    check('landed on pad', home and math.hypot(n.veh[0], n.veh[1]) < 1.5,
          f'{math.hypot(n.veh[0], n.veh[1]):.2f} m from pad centre')

    log(f'states: {" > ".join(n.states_seen)}')
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
