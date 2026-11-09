#!/usr/bin/env python3
"""
Phase 3 acceptance check: map-aware flight in the city.

Requires: ros2 launch follow_sim sim.launch.py teleop:=false perception:=false
          (drone landed on the pad, no human_teleop running)

  1. Pad -> human at spawn: the planned street holds the unmapped tower, so
     the depth camera must find it and the drone must route around it.
  2. Human pressed against building b_e2's east wall: the follow point must
     swing clear (it used to sit inside the building).
  3. Human stays put at the wall -> ORBIT must not enter the building.
  4. Human walks north along the wall, then west into the side street: the
     drone follows round the corner.
  5. /mission/return -> planned path home, lands on the pad.

Throughout, clearance = distance from the vehicle to the TRUE building /
tower geometry (not the inflated map) is logged; it must stay > 1.5 m, and
the camera sight line to the person must be clear while following.
Exit code = number of failed checks.
"""
import argparse
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_srvs.srv import Trigger

from follow_msgs.msg import MissionState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase1 import gz_set_pose  # noqa: E402

MIN_CLEARANCE = 1.5


def load_geometry():
    with open(os.path.join(get_package_share_directory('follow_sim'), 'config', 'city_map.yaml')) as f:
        m = yaml.safe_load(f)
    px, py = m['pad']['x'], m['pad']['y']
    boxes = []  # NED (n_min, n_max, e_min, e_max, h)
    for b in m['buildings']:
        n, e = b['y'] - py, b['x'] - px
        boxes.append((b['name'], n - b['sy'] / 2, n + b['sy'] / 2, e - b['sx'] / 2, e + b['sx'] / 2, b['h']))
    cyl = [(o['name'], o['y'] - py, o['x'] - px, o['radius'], o['h']) for o in m.get('unmapped_obstacles', [])]
    return boxes, cyl


def clearance(p, boxes, cyl):
    """Distance from NED point p to the nearest obstacle surface, and its name."""
    n, e, alt = p[0], p[1], -p[2]
    best, name = float('inf'), ''
    for nm, n0, n1, e0, e1, h in boxes:
        dn = max(n0 - n, 0, n - n1)
        de = max(e0 - e, 0, e - e1)
        dz = max(alt - h, 0)
        d = math.sqrt(dn * dn + de * de + dz * dz)
        if d < best:
            best, name = d, nm
    for nm, cn, ce, r, h in cyl:
        dxy = max(math.hypot(n - cn, e - ce) - r, 0)
        dz = max(alt - h, 0)
        d = math.hypot(dxy, dz)
        if d < best:
            best, name = d, nm
    return best, name


def sight_clear(a, b, boxes):
    """Segment a->b (NED) misses every true building box."""
    steps = max(1, int(math.dist(a, b) / 0.25))
    for s in range(steps + 1):
        t = s / steps
        p = [a[i] + (b[i] - a[i]) * t for i in range(3)]
        for _, n0, n1, e0, e1, h in boxes:
            if n0 < p[0] < n1 and e0 < p[1] < e1 and -p[2] < h:
                return False
    return True


class Phase3Check(Node):
    def __init__(self, boxes, cyl):
        super().__init__('check_phase3')
        self.boxes, self.cyl = boxes, cyl
        self.create_subscription(MissionState, '/mission/state', self.on_state, 10)
        self.create_subscription(Odometry, '/target_human/odom', self.on_odom, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/mission/path', self.on_path, latched)
        self.cmd_pub = self.create_publisher(Twist, '/target_human/cmd_vel', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start')
        self.return_cli = self.create_client(Trigger, '/mission/return')
        self.state, self.states_seen = None, []
        self.human = None  # ENU (x, y)
        self.veh = None    # NED
        self.paths = 0
        self.min_clear = {}  # segment name -> (clearance, obstacle, vehicle pos)
        self.segment = 'idle'
        self.sight_blocked = 0
        self.sight_samples = 0

    def on_state(self, m):
        if m.state_name != self.state:
            self.states_seen.append(m.state_name)
            self.get_logger().info(f'state -> {m.state_name}: {m.message}')
        self.state = m.state_name

    def on_odom(self, m):
        self.human = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_path(self, m):
        if m.poses:
            self.paths += 1

    def on_pos(self, m):
        self.veh = (m.x, m.y, m.z)
        if -m.z < 1.0:
            return  # on/near the pad
        c, nm = clearance(self.veh, self.boxes, self.cyl)
        if c < self.min_clear.get(self.segment, (float('inf'),))[0]:
            self.min_clear[self.segment] = (c, nm, self.veh)
        if self.state in ('FOLLOW', 'ORBIT') and self.human is not None:
            eye = (self.human[1], self.human[0], -1.5)  # ENU -> NED (pad at origin)
            self.sight_samples += 1
            self.sight_blocked += 0 if sight_clear(self.veh, eye, self.boxes) else 1

    def spin_for(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_state(self, names, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.state in names:
                return True
        return False

    def call(self, cli):
        if not cli.wait_for_service(timeout_sec=5.0):
            return False, 'service unavailable'
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        r = fut.result()
        return (r.success, r.message) if r else (False, 'no response')

    def walk(self, speed, secs):
        t = Twist()
        t.linear.x = speed
        end = time.time() + secs
        while time.time() < end:
            self.cmd_pub.publish(t)
            self.spin_for(0.1)
        self.cmd_pub.publish(Twist())
        self.spin_for(0.3)

    def range_xy(self):
        return math.hypot(self.veh[0] - self.human[1], self.veh[1] - self.human[0])


def main():
    ap = argparse.ArgumentParser()
    ap.parse_args()
    boxes, cyl = load_geometry()
    rclpy.init()
    n = Phase3Check(boxes, cyl)
    log = n.get_logger().info
    fails = 0

    def check(name, ok, detail):
        nonlocal fails
        fails += 0 if ok else 1
        log(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

    def clear_check(seg):
        c, nm, p = n.min_clear.get(seg, (float('inf'), '-', (0, 0, 0)))
        check(f'clearance {seg}', c > MIN_CLEARANCE,
              f'min {c:.2f} m to {nm} at N {p[0]:.1f} E {p[1]:.1f} alt {-p[2]:.1f}')

    n.spin_for(3.0)
    if n.count_publishers('/target_human/cmd_vel') > 1:
        log('FAIL: another publisher on /target_human/cmd_vel (human_teleop open?) - close it')
        return 98
    if None in (n.state, n.veh, n.human):
        log('FAIL: missing /mission/state, odom or local position')
        return 99
    if n.state != 'IDLE':
        log(f'FAIL: mission not idle ({n.state}); land first')
        return 97

    # 1. Pad -> human, past the unmapped tower
    gz_set_pose('target_human', 150.0, 5.0, 0.05, math.pi)
    n.spin_for(1.0)
    n.segment = 'transit'
    ok, msg = n.call(n.start_cli)
    check('start', ok, msg)
    t0 = time.time()
    reached = n.wait_state(('FOLLOW', 'ORBIT'), 180)
    check('reach human', reached, f'{time.time() - t0:.0f} s, {n.paths} path(s) planned')
    clear_check('transit')
    if not reached:
        return fails
    n.spin_for(5.0)

    # 2. Human against b_e2's east wall (x = 130 in ENU); drone must swing clear
    n.segment = 'wall'
    gz_set_pose('target_human', 130.6, 6.0, 0.05, 0.0)
    n.spin_for(15.0)
    r = n.range_xy()
    check('wall standoff', 4.5 < r < 7.5 and n.state in ('FOLLOW', 'ORBIT'),
          f'range {r:.1f} m, state {n.state}')

    # 3. Human stays at the wall -> orbit must not enter the building
    n.segment = 'wall_orbit'
    orbiting = n.wait_state(('ORBIT',), 10.0)
    n.spin_for(25.0)
    check('orbit at wall', orbiting, f'state {n.state}')
    clear_check('wall')
    clear_check('wall_orbit')

    # 4. North along the wall, then west into the side street
    n.segment = 'corner'
    hx, hy = n.human
    gz_set_pose('target_human', hx, hy, 0.05, math.pi / 2)  # face north
    n.walk(1.2, 16.0)
    hx, hy = n.human
    gz_set_pose('target_human', hx, hy, 0.05, math.pi)       # face west
    n.walk(1.2, 20.0)
    n.spin_for(8.0)
    r = n.range_xy()
    check('round the corner', r < 9.0 and n.state in ('FOLLOW', 'ORBIT'),
          f'human at ENU ({n.human[0]:.0f}, {n.human[1]:.0f}), range {r:.1f} m, state {n.state}')
    clear_check('corner')
    blocked = n.sight_blocked / max(1, n.sight_samples)
    check('camera sight line', blocked < 0.05,
          f'blocked {100 * blocked:.1f} % of {n.sight_samples} follow/orbit samples')

    # 5. Home
    n.segment = 'return'
    ok, msg = n.call(n.return_cli)
    check('return accepted', ok, msg)
    t_ret = time.time()
    home = n.wait_state(('IDLE',), 240.0)
    d_pad = math.hypot(n.veh[0], n.veh[1])
    check('landed on pad', home and d_pad < 1.5, f'{time.time() - t_ret:.0f} s, {d_pad:.2f} m from pad centre')
    clear_check('return')

    log(f'states: {" > ".join(n.states_seen)}')
    log(f'{n.paths} planned path(s) in total')
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
