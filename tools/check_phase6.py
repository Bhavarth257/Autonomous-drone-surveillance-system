#!/usr/bin/env python3
"""
Phase 6 acceptance check: lost target, search, safe landing, low battery.

Requires: ros2 launch follow_sim sim.launch.py teleop:=false   (perception on)

  1. Target disappears (moved underground; its GPS keeps reporting): LOST,
     then SEARCH after 15 s. It reappears: the drone must find it again.
  2. Return with someone standing on the pad: the drone must hold off, and
     land only once they have moved away.
  3. Low battery in flight (simulated drain): the mission flies home by itself.

Exit code = number of failed checks.
"""
import math
import os
import subprocess
import sys
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase1 import gz_set_pose  # noqa: E402
from check_phase4 import Phase4Check  # noqa: E402

PX4_PARAM = os.path.expanduser('~/PX4-Autopilot/build/px4_sitl_default/bin/px4-param')
PX4_CWD = os.path.expanduser('~/PX4-Autopilot/build/px4_sitl_default')
SPAWN = (5.0, 150.0)


def px4_set(name, value):
    subprocess.run([PX4_PARAM, 'set', name, str(value)], cwd=PX4_CWD, check=True, capture_output=True)


def main():
    rclpy.init()
    n = Phase4Check()
    log = n.get_logger().info
    fails = 0

    def check(name, ok, detail):
        nonlocal fails
        fails += 0 if ok else 1
        log(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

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

    # 1. Lost target -> search -> found again
    n.place_human(*SPAWN, math.pi)
    n.spin_for(1.5)
    check('start', *n.call(n.start_cli))
    if not n.wait_state(('FOLLOW', 'ORBIT'), 240):
        log(f'FAIL: never reached the human (state {n.state})')
        return fails + 1
    n.spin_for(5.0)

    hidden_at = n.human
    gz_set_pose('target_human', hidden_at[1], hidden_at[0], -30.0, math.pi)  # same x/y, under the ground
    t0 = time.time()
    lost = n.wait_state(('LOST',), 8.0)
    check('LOST when the camera loses the target', lost, f'{time.time() - t0:.1f} s, state {n.state}')
    search = n.wait_state(('SEARCH',), 20.0)
    check('SEARCH after 15 s', search and 14.0 < time.time() - t0 < 21.0,
          f'{time.time() - t0:.1f} s after vanishing')
    n.spin_for(25.0)
    alt = -n.veh[2]
    check('searching above the rooftops', alt > 42.0, f'altitude {alt:.1f} m')
    gz_set_pose('target_human', hidden_at[1], hidden_at[0], 0.05, math.pi)
    t_back = time.time()
    found = n.wait_for(n.locked, 90.0)
    check('finds the target again from search altitude', found,
          f'camera lock {time.time() - t_back:.0f} s after reappearing, altitude {-n.veh[2]:.1f} m')
    back = n.wait_state(('FOLLOW', 'ORBIT'), 90.0)
    err = n.est_error() if n.est else float('nan')
    check('back to following the right person', back and n.locked() and err < 2.0,
          f'{time.time() - t_back:.0f} s after reappearing, estimate {err:.2f} m off, state {n.state}')

    # 2. Someone on the pad
    check('return accepted', *n.call(n.return_cli))
    n.spin_for(2.0)
    n.place_human(0.0, 1.0, math.pi)  # standing on the pad
    held = n.wait_for(lambda: n.state == 'RETURN' and math.hypot(n.veh[0], n.veh[1]) < 12.0, 120.0)
    n.spin_for(15.0)
    pad_dist = math.hypot(n.veh[0], n.veh[1])
    check('holds off while someone is on the pad', held and n.state == 'RETURN' and pad_dist > 5.0 and -n.veh[2] > 3.5,
          f'state {n.state}, {pad_dist:.1f} m from the pad, altitude {-n.veh[2]:.1f} m')
    n.place_human(40.0, -30.0, 0.0)  # walks off, well clear
    t_clear = time.time()
    landed = n.wait_state(('IDLE',), 120.0)
    d_pad = math.hypot(n.veh[0], n.veh[1])
    check('lands once the pad is clear', landed and d_pad < 1.5,
          f'{time.time() - t_clear:.0f} s after clearing, {d_pad:.2f} m from pad centre')

    # 3. Low battery
    n.spin_for(3.0)
    n.place_human(*SPAWN, math.pi)
    n.spin_for(1.5)
    try:
        px4_set('SIM_BAT_MIN_PCT', 20)
        px4_set('SIM_BAT_DRAIN', 120)
        check('start (draining battery)', *n.call(n.start_cli))
        t_batt = time.time()
        returned = n.wait_state(('RETURN',), 240.0)
        check('flies home by itself on low battery', returned,
              f'{time.time() - t_batt:.0f} s into the flight, state {n.state}')
        landed = n.wait_state(('IDLE',), 180.0)
        d_pad = math.hypot(n.veh[0], n.veh[1])
        check('landed on pad', landed and d_pad < 1.5, f'{d_pad:.2f} m from pad centre')
    finally:
        px4_set('SIM_BAT_DRAIN', 60)
        px4_set('SIM_BAT_MIN_PCT', 50)

    log(f'states: {" > ".join(n.states_seen)}')
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
