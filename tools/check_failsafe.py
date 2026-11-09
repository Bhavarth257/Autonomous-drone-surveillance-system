#!/usr/bin/env python3
"""
Failure drill: kill the software in flight. Ends the session: restart the
simulation afterwards.

Requires: ros2 launch follow_sim sim.launch.py teleop:=false

  1. mission_manager dies: control_node must hold the drone in place.
  2. control_node dies too: PX4 must fly home above every building and land.

Exit code = number of failed checks.
"""
import math
import os
import subprocess
import sys
import time

import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase3 import clearance, load_geometry  # noqa: E402
from check_phase4 import Phase4Check  # noqa: E402


def kill_node(executable):
    # Bracket the first letter so pkill cannot match this script's own command line.
    subprocess.run(['pkill', '-9', '-f', f'lib/[{executable[0]}]{executable[1:]}'], check=False)


def main():
    rclpy.init()
    n = Phase4Check()
    log = n.get_logger().info
    boxes, cyl = load_geometry()
    fails = 0

    def check(name, ok, detail):
        nonlocal fails
        fails += 0 if ok else 1
        log(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

    status = {}
    n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                          lambda m: status.update(nav=m.nav_state, armed=m.arming_state),
                          qos_profile_sensor_data)
    n.spin_for(4.0)
    if n.state != 'IDLE':
        log(f'FAIL: mission not idle ({n.state}); land first')
        return 97

    n.place_human(5.0, 150.0, math.pi)
    n.spin_for(1.5)
    check('start', *n.call(n.start_cli))
    if not n.wait_state(('FOLLOW', 'ORBIT'), 240):
        log(f'FAIL: never reached the human (state {n.state})')
        return fails + 1
    n.spin_for(5.0)

    # 1. Mission node gone: hover
    kill_node('follow_mission/mission_manager')
    n.spin_for(2.0)
    p0 = n.veh
    drift = 0.0
    end = time.time() + 10.0
    while time.time() < end:
        n.spin_for(0.1)
        drift = max(drift, math.dist(p0, n.veh))
    check('holds position when the mission node dies', drift < 1.0 and status.get('nav') == 14,
          f'max drift {drift:.2f} m in 10 s, nav_state {status.get("nav")}')

    # 2. Control node gone too: PX4 takes the drone home
    kill_node('control_node/control_node')
    min_clear, max_alt = float('inf'), 0.0
    armed_after = None
    landed_at = None
    t0 = time.time()
    while time.time() - t0 < 240.0:
        n.spin_for(0.1)
        if -n.veh[2] > 1.0:
            min_clear = min(min_clear, clearance(n.veh, boxes, cyl)[0])
        max_alt = max(max_alt, -n.veh[2])
        armed_after = status.get('armed')
        if armed_after == VehicleStatus.ARMING_STATE_DISARMED:
            landed_at = time.time() - t0
            break
    d_pad = math.hypot(n.veh[0], n.veh[1])
    check('PX4 flies home and lands when the link dies', landed_at is not None and d_pad < 3.0,
          f'landed after {landed_at} s, {d_pad:.2f} m from pad centre, peak altitude {max_alt:.1f} m')
    check('cleared every building on the way', min_clear > 3.0, f'closest approach {min_clear:.2f} m')
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
