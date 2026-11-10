#!/usr/bin/env python3
"""
Live check: random obstacles added from the dashboard, avoided by depth camera.

  ros2 launch follow_sim sim.launch.py teleop:=false
  python3 tools/check_obstacles.py [--count 8]

Uses the dashboard's own HTTP API, exactly what the buttons do. Obstacles are
added just after take-off, once a route exists, so they land in the drone's
way. It is judged on simulator ground truth, which it never sees:
  - at least one obstacle landed on the planned route (else the run proves nothing)
  - the depth camera really saw the added obstacles
  - it reached the person and landed on the pad
  - clearance to every added obstacle and building stays above 1.5 m
  - it never drops out of the air between take-off and landing
Exit code = number of failed checks.
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.request

import rclpy
from geometry_msgs.msg import PoseArray
from std_msgs.msg import String
from rclpy.qos import DurabilityPolicy, QoSProfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase1 import gz_set_pose  # noqa: E402
from check_phase3 import MIN_CLEARANCE, Phase3Check, load_geometry  # noqa: E402

DASHBOARD = 'http://127.0.0.1:8080'
SEEN_WITHIN_M = 4.0
ON_ROUTE_M = 4.0     # the drone's own avoidance margin
FLYING = ('TRANSIT', 'ACQUIRE', 'FOLLOW', 'ORBIT', 'LOST', 'SEARCH', 'RETURN')
MIN_FLIGHT_ALT = 2.5


def post(path):
    req = urllib.request.Request(DASHBOARD + path, method='POST', data=b'')
    with urllib.request.urlopen(req, timeout=60) as r:
        return json.load(r)


def distance_to_route(n, e, route):
    best = math.inf
    for (an, ae), (bn, be) in zip(route, route[1:]):
        dn, de = bn - an, be - ae
        length2 = dn * dn + de * de
        t = 0.0 if length2 < 1e-9 else max(0.0, min(1.0, ((n - an) * dn + (e - ae) * de) / length2))
        best = min(best, math.hypot(n - an - dn * t, e - ae - de * t))
    return best


def get_events_once():
    with urllib.request.urlopen(DASHBOARD + '/api/events', timeout=10) as r:
        return json.loads(r.readline().decode().removeprefix('data: '))


class ObstacleCheck(Phase3Check):
    def __init__(self, boxes, cyl):
        super().__init__(boxes, cyl)
        self.added = []
        self.route = []
        self.sensed_near = {}   # obstacle name -> sensed point count
        self.closest = {}       # obstacle name -> (clearance, drone position)
        self.lowest_in_flight = math.inf
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/sim/obstacles', self.on_list, latched)
        self.create_subscription(PoseArray, '/mission/sensed_obstacles', self.on_sensed, 10)

    def on_path(self, m):
        super().on_path(m)
        if m.poses:
            self.route = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_list(self, m):
        self.added = json.loads(m.data)

    def on_sensed(self, m):
        for o in self.added:
            near = sum(math.hypot(p.position.x - o['n'], p.position.y - o['e']) < o['radius'] + SEEN_WITHIN_M
                       for p in m.poses)
            self.sensed_near[o['name']] = max(self.sensed_near.get(o['name'], 0), near)

    def wait_for_route(self, timeout):
        end = time.time() + timeout
        while time.time() < end and len(self.route) < 2:
            rclpy.spin_once(self, timeout_sec=0.05)
        return len(self.route) >= 2

    def on_pos(self, m):
        super().on_pos(m)
        if -m.z < 1.0:
            if self.state in FLYING:
                self.lowest_in_flight = min(self.lowest_in_flight, -m.z)
            return
        if self.state in FLYING:
            self.lowest_in_flight = min(self.lowest_in_flight, -m.z)
        for o in self.added:
            if o['shape'] == 'box':
                half = o['radius'] / math.sqrt(2.0)
                dxy = math.hypot(max(abs(m.x - o['n']) - half, 0.0), max(abs(m.y - o['e']) - half, 0.0))
            else:
                dxy = max(math.hypot(m.x - o['n'], m.y - o['e']) - o['radius'], 0.0)
            c = math.hypot(dxy, max(-m.z - o['h'], 0.0))
            if c < self.closest.get(o['name'], (math.inf,))[0]:
                self.closest[o['name']] = (c, (float(m.x), float(m.y), float(-m.z)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--count', type=int, default=8)
    args = ap.parse_args()
    boxes, cyl = load_geometry()
    rclpy.init()
    n = ObstacleCheck(boxes, cyl)
    log = n.get_logger().info
    fails = 0

    def check(name, ok, detail):
        nonlocal fails
        fails += 0 if ok else 1
        log(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

    n.spin_for(3.0)
    if n.count_publishers('/target_human/cmd_vel') > 1:
        log('FAIL: another publisher on /target_human/cmd_vel (human_teleop open?) - close it')
        return 98
    if n.state != 'IDLE':
        log(f'FAIL: mission not idle ({n.state})')
        return 97

    snapshot = get_events_once()
    check('person GPS on dashboard before Go', 'gps' in snapshot and snapshot['age']['gps'] < 2.0,
          f"lat {snapshot.get('gps', {}).get('lat')}, lon {snapshot.get('gps', {}).get('lon')}")

    gz_set_pose('target_human', 150.0, 5.0, 0.05, math.pi)
    n.spin_for(2.0)
    post('/api/obstacles/clear')
    n.spin_for(1.0)

    n.segment = 'transit'
    r = post('/api/start')
    check('start', r['ok'], r['message'])
    t0 = time.time()
    if not n.wait_state(('TRANSIT',), 60.0) or not n.wait_for_route(30.0):
        check('route planned', False, f'state {n.state}, no route to place obstacles on')
        return fails
    route = list(n.route)
    t_add = time.time()
    r = post(f'/api/obstacles/add?count={min(args.count, 10)}')
    n.spin_for(0.5)
    check('obstacles added', r['ok'] and len(n.added) == min(args.count, 10),
          f"{r['message']}, {len(n.added)} listed, took {time.time() - t_add:.1f} s")
    for o in n.added:
        o['off_route'] = distance_to_route(o['n'], o['e'], route) - o['radius']
    log('obstacles at ' + ', '.join(f"N {o['n']:.0f} E {o['e']:.0f} ({o['shape']} r{o['radius']} h{o['h']}, "
                                     f"{o['off_route']:.1f} m off route)" for o in n.added))
    blocking = [o['name'] for o in n.added if o['off_route'] < ON_ROUTE_M]
    check('an obstacle is in the way', bool(blocking), f'{len(blocking)} within {ON_ROUTE_M} m of the route: {blocking}')
    reached = n.wait_state(('FOLLOW', 'ORBIT'), 240.0)
    check('reached the person', reached, f'{time.time() - t0:.0f} s, state {n.state}, {n.paths} path(s) planned')
    n.spin_for(5.0)

    n.segment = 'return'
    r = post('/api/return')
    check('return', r['ok'], r['message'])
    t0 = time.time()
    home = n.wait_state(('IDLE',), 300.0)
    d_pad = math.hypot(n.veh[0], n.veh[1])
    check('landed on the pad', home and d_pad < 1.5, f'{time.time() - t0:.0f} s, {d_pad:.2f} m from centre')

    check('stayed in the air', n.lowest_in_flight > MIN_FLIGHT_ALT, f'lowest {n.lowest_in_flight:.1f} m before landing')
    seen = {k: v for k, v in n.sensed_near.items() if v > 0}
    check('depth camera saw added obstacles', len(seen) > 0, f'{len(seen)} of {len(n.added)}: {sorted(seen)}')
    check('saw one that was in the way', any(b in seen for b in blocking), f'in the way {blocking}, seen {sorted(seen)}')
    for seg in ('transit', 'return'):
        c, nm, p = n.min_clear.get(seg, (math.inf, '-', (0, 0, 0)))
        check(f'building clearance, {seg}', c > MIN_CLEARANCE, f'min {c:.2f} m to {nm} at N {p[0]:.1f} E {p[1]:.1f} alt {-p[2]:.1f}')
    for name, (c, p) in sorted(n.closest.items(), key=lambda kv: kv[1][0]):
        check(f'clearance to {name}', c > MIN_CLEARANCE,
              f'min {c:.2f} m at N {p[0]:.1f} E {p[1]:.1f} alt {p[2]:.1f} (seen: {name in seen})')
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
