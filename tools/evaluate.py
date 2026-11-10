#!/usr/bin/env python3
"""
Scored evaluation of the whole system, repeated over several missions.

  ros2 launch follow_sim sim.launch.py teleop:=false
  python3 tools/evaluate.py --runs 3

Each run flies pad -> target, then: straight walk, stop-and-go, round a
building corner, head-on crossing with the look-alike, a target that vanishes
and comes back, then home. Metrics come from simulator ground truth, which the
drone itself never sees. Writes docs/evaluation/results.md and results.json.
"""
import argparse
import json
import math
import os
import statistics
import sys
import time

import rclpy
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase1 import gz_set_pose  # noqa: E402
from check_phase3 import clearance, load_geometry  # noqa: E402
from check_phase4 import FOLLOW_DIST, WRONG_M, Phase4Check  # noqa: E402
from follow_msgs.msg import TargetState  # noqa: E402

CANYON_SPEED = 6.0
OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'evaluation')
SPAWN = (5.0, 150.0)
SOUTH, NORTH, WEST = -math.pi / 2, math.pi / 2, math.pi


class Scenario:
    """Metrics for one stretch of flight."""

    def __init__(self, name, score_lock=True):
        self.name = name
        self.score_lock = score_lock   # False where the drone isn't meant to be locked
        self.range_err, self.locked = [], []
        self.visual = self.wrong = self.id_switches = 0
        self.min_clear = float('inf')
        self.min_clear_name = None
        self.min_clear_at = None

    def result(self):
        err = [abs(e) for e in self.range_err]
        return {
            'range_err_mean_m': round(statistics.fmean(err), 2) if err else None,
            'range_err_max_m': round(max(err), 2) if err else None,
            'locked_pct': round(100 * statistics.fmean(self.locked), 1) if self.locked else None,
            'wrong_person_pct': round(100 * self.wrong / self.visual, 2) if self.visual else None,
            'id_switches': self.id_switches,
            'min_clearance_m': round(self.min_clear, 2) if self.min_clear < 1e9 else None,
            'min_clearance_obstacle': self.min_clear_name,
            'min_clearance_at_ned': self.min_clear_at,
        }


class Evaluator(Phase4Check):
    def __init__(self):
        super().__init__()
        self.boxes, self.cyl = load_geometry()
        self.scenario = None
        self.first_path_len = None
        self.last_track = -1
        self.last_track_t = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/mission/path', self.on_path, latched)

    def on_path(self, m):
        if self.first_path_len is None and len(m.poses) > 1:
            pts = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in m.poses]
            self.first_path_len = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

    def on_pos(self, m):
        super().on_pos(m)
        if self.scenario is not None and -m.z > 1.0:
            c, name = clearance(self.veh, self.boxes, self.cyl)
            if c < self.scenario.min_clear:
                self.scenario.min_clear, self.scenario.min_clear_name = c, name
                self.scenario.min_clear_at = [round(float(v), 1) for v in self.veh]

    def on_est(self, m):
        super().on_est(m)
        sc, now = self.scenario, time.time()
        if sc is None or self.human is None or now < self.blackout_until:
            return
        if sc.score_lock:
            sc.locked.append(m.source == TargetState.SOURCE_VISUAL)
        if m.source != TargetState.SOURCE_VISUAL:
            return
        sc.visual += 1
        sc.wrong += 1 if self.est_error() > WRONG_M else 0
        # A direct change of track, without an intervening loss, is an ID switch.
        if self.last_track >= 0 and m.track_id != self.last_track and now - self.last_track_t < 0.5:
            sc.id_switches += 1
        self.last_track, self.last_track_t = m.track_id, now
        if self.state in ('FOLLOW', 'ORBIT'):
            sc.range_err.append(self.range_xy() - FOLLOW_DIST)

    # ---------------------------------------------------------------- moves
    def set_heading(self, yaw):
        hn, he = self.human
        self.place_human(hn, he, yaw)
        self.spin_for(0.2)

    def wait_locked(self, timeout=70.0):
        return self.wait_for(lambda: self.locked() and self.state in ('FOLLOW', 'ORBIT') and self.est_error() < 2.0,
                             timeout)


def run_mission(n, log):
    res = {}

    def scenario(name, fn, score_lock=True):
        n.scenario = Scenario(name, score_lock)
        fn()
        res[name] = n.scenario.result()
        n.scenario = None
        log(f'  {name}: {res[name]}')

    n.place_human(*SPAWN, WEST)
    n.spin_for(1.5)
    n.first_path_len = None
    ok, msg = n.call(n.start_cli)
    if not ok:
        raise RuntimeError(f'start failed: {msg}')

    transit = {}

    def fly_out():
        n.wait_state(('TRANSIT',), 30.0)
        t0 = time.time()
        if not n.wait_state(('ACQUIRE', 'FOLLOW', 'ORBIT'), 180.0):
            raise RuntimeError(f'never reached the target (state {n.state})')
        transit['flight_s'] = round(time.time() - t0, 1)
        n.wait_state(('FOLLOW', 'ORBIT'), 60.0)
        transit['lock_s'] = round(time.time() - t0, 1)
    scenario('transit', fly_out, score_lock=False)
    if n.first_path_len:
        transit['planned_path_m'] = round(n.first_path_len, 1)
        transit['optimum_s'] = round(n.first_path_len / CANYON_SPEED, 1)
        transit['time_vs_optimum'] = round(transit['flight_s'] / transit['optimum_s'], 2)
    res['transit'].update(transit)
    n.spin_for(4.0)

    def straight():
        n.set_heading(SOUTH)
        n.walk(1.4, 20.0)
    scenario('straight walk', straight)
    n.spin_for(6.0)

    def stop_go():
        for _ in range(3):
            n.walk(1.4, 4.0)
            n.spin_for(5.0)
    scenario('stop and go', stop_go)

    # Moving the human into position is test setup, not flight: unscored,
    # except for how long the drone takes to get a lock back.
    relock = []

    def reposition(north, east, yaw):
        n.place_human(north, east, yaw)
        t0 = time.time()
        # Let the new position arrive, or the old lock still looks correct.
        n.wait_for(lambda: math.dist(n.human, (north, east)) < 1.0, 5.0)
        n.spin_for(1.0)
        relock.append(round(time.time() - t0, 1) if n.wait_locked() else None)
        log(f'  re-lock after being moved: {relock[-1]} s')
        n.spin_for(3.0)

    reposition(6.0, 133.0, NORTH)

    def corner():
        n.walk(1.2, 16.0)
        n.set_heading(WEST)
        n.walk(1.2, 18.0)
    scenario('round a corner', corner)

    reposition(24.0, 166.0, SOUTH)
    n.wait_for(lambda: n.lookalike and abs(n.lookalike[1] - 165.0) < 1.5 and n.lookalike[0] < 5.0 and
                   abs(math.remainder(n.lookalike_yaw - NORTH, 2 * math.pi)) < 0.3, 200.0)
    n.wait_for(lambda: math.dist(n.lookalike, n.human) < 12.0, 40.0)

    def crossing():
        n.walk(1.3, 9.0)
        n.spin_for(4.0)
    scenario('look-alike crossing', crossing)

    vanish = {}

    def disappear():
        n.wait_locked(30.0)
        hn, he = n.human
        gz_set_pose('target_human', he, hn, -30.0, WEST)  # GPS keeps reporting
        n.blackout_until = time.time() + 4.0
        n.wait_state(('LOST',), 8.0)
        n.spin_for(5.0)
        gz_set_pose('target_human', he, hn, 0.05, WEST)
        t0 = time.time()
        vanish['refind_s'] = round(time.time() - t0, 1) if n.wait_for(n.locked, 60.0) else None
    scenario('vanishes and returns', disappear, score_lock=False)
    res['vanishes and returns'].update(vanish)

    def go_home():
        ok, msg = n.call(n.return_cli)
        if not ok:
            raise RuntimeError(f'return failed: {msg}')
        if not n.wait_state(('IDLE',), 240.0):
            raise RuntimeError(f'never landed (state {n.state})')
    scenario('return home', go_home, score_lock=False)
    res['return home']['pad_error_m'] = round(math.hypot(n.veh[0], n.veh[1]), 2)
    res['relock_after_move_s'] = relock
    return res


COLUMNS = [('range_err_mean_m', 'Distance error, mean (m)'), ('range_err_max_m', 'Distance error, worst (m)'),
           ('locked_pct', 'Camera locked (%)'), ('wrong_person_pct', 'Wrong person (%)'),
           ('id_switches', 'ID switches'), ('min_clearance_m', 'Min clearance (m)')]
EXTRAS = [('transit', 'time_vs_optimum', 'Flight time vs planned optimum (ratio)'),
          ('transit', 'lock_s', 'Time from take-off complete to camera lock (s)'),
          ('vanishes and returns', 'refind_s', 'Time to re-find a target that reappears (s)'),
          ('return home', 'pad_error_m', 'Landing error from pad centre (m)')]


def spread(values):
    vals = [v for v in values if v is not None]
    if not vals:
        return '–'
    if len(vals) == 1:
        return f'{vals[0]:g}'
    return f'{statistics.fmean(vals):.2f} ({min(vals):g}–{max(vals):g})'


def write_report(runs, failures):
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, 'results.json'), 'w') as f:
        json.dump(runs, f, indent=2)
    names = [k for k in runs[0] if k != 'relock_after_move_s'] if runs else []
    lines = ['# Evaluation results', '',
             f'{len(runs)} complete mission(s), {failures} that did not finish. '
             'Generated by `tools/evaluate.py`. Each cell is mean (min–max) across runs.', '',
             '| Scenario | ' + ' | '.join(title for _, title in COLUMNS) + ' |',
             '|---|' + '---|' * len(COLUMNS)]
    for name in names:
        cells = [spread([r[name].get(key) for r in runs]) for key, _ in COLUMNS]
        lines.append(f'| {name} | ' + ' | '.join(cells) + ' |')
    lines += ['', '| Other measures | Value |', '|---|---|']
    for scen, key, title in EXTRAS:
        lines.append(f'| {title} | {spread([r[scen].get(key) for r in runs])} |')
    closest = min(((r[name]['min_clearance_m'], r[name]['min_clearance_obstacle'], name, i + 1)
                   for i, r in enumerate(runs) for name in names if r[name].get('min_clearance_m') is not None),
                  default=None)
    if closest:
        lines.append(f'| Closest pass in any run (m) | {closest[0]:g} to `{closest[1]}`, {closest[2]}, run {closest[3]} |')
    moved = [v for r in runs for v in r['relock_after_move_s']]
    lines.append(f"| Re-lock after the person is moved 30+ m (s), {sum(v is None for v in moved)} of "
                 f"{len(moved)} timed out at 70 s | {spread(moved)} |")
    with open(os.path.join(OUT_DIR, 'results.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('Add interpretation and any open issues to results.md by hand; '
          'the numbers alone do not explain them.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=3)
    args = ap.parse_args()
    rclpy.init()
    n = Evaluator()
    log = n.get_logger().info
    n.spin_for(4.0)
    if n.count_publishers('/target_human/cmd_vel') > 1:
        log('another publisher on /target_human/cmd_vel (human_teleop open?) - close it')
        return 98
    runs, failures = [], 0
    for i in range(args.runs):
        log(f'=== run {i + 1} of {args.runs}')
        try:
            if not n.wait_state(('IDLE',), 120.0):
                raise RuntimeError(f'not idle (state {n.state})')
            n.spin_for(3.0)
            runs.append(run_mission(n, log))
        except RuntimeError as e:
            failures += 1
            n.scenario = None
            log(f'run {i + 1} did not finish: {e}')
            if n.state not in ('IDLE', 'RETURN', 'LANDING'):
                n.call(n.return_cli)
            n.wait_state(('IDLE',), 240.0)
    write_report(runs, failures)
    log(f'{len(runs)} run(s) complete, {failures} failed; report in docs/evaluation/results.md')
    n.destroy_node()
    rclpy.shutdown()
    return failures


if __name__ == '__main__':
    raise SystemExit(main())
