#!/usr/bin/env python3
"""
Phase 4 acceptance check: find and keep the right person with the camera.

Requires: ros2 launch follow_sim sim.launch.py teleop:=false   (perception on)

  1. Pad -> human with GPS + camera only: lock on the right person.
  2. Human walks: follow range, and camera position error vs ground truth.
  3. Human stops -> ORBIT.
  4. Head-on crossing with the look-alike (same mesh, 1 m apart).
  5. Human vanishes from view (moved 28 m): LOST, then re-lock via GPS.
  6. Return home.

Whole-flight metric: fraction of camera-locked samples whose estimate is more
than 3 m from the real target (locked on someone else).
Exit code = number of failed checks.
"""
import argparse
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from follow_msgs.msg import MissionState, TargetState, TrackArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase1 import gz_set_pose  # noqa: E402

FOLLOW_DIST = 6.0
WRONG_M = 3.0
VISUAL = TargetState.SOURCE_VISUAL
TRUTH_SOURCE = TargetState.SOURCE_TRUTH


class Phase4Check(Node):
    def __init__(self):
        super().__init__('check_phase4')
        self.create_subscription(MissionState, '/mission/state', self.on_state, 10)
        self.create_subscription(TargetState, '/target/estimate', self.on_est, 10)
        self.create_subscription(TrackArray, '/perception/tracks', self.on_tracks, 10)
        self.create_subscription(Odometry, '/target_human/odom', self.on_human, 10)
        self.create_subscription(Odometry, '/model/lookalike/odometry', self.on_lookalike, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/target_human/cmd_vel', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start')
        self.return_cli = self.create_client(Trigger, '/mission/return')
        self.state = None
        self.states_seen = []
        self.est = None
        self.tracks = None
        self.human = None       # NED (north, east)
        self.lookalike = None   # NED
        self.lookalike_yaw = 0.0  # ENU yaw
        self.veh = None
        self.visual_samples = 0
        self.wrong_samples = 0
        self.closer_to_lookalike = 0
        self.blackout_until = 0.0

    def on_state(self, m):
        if m.state_name != self.state:
            self.states_seen.append(m.state_name)
            self.get_logger().info(f'state -> {m.state_name}: {m.message}')
        self.state = m.state_name

    def on_tracks(self, m):
        self.tracks = m

    def on_human(self, m):
        p = m.pose.pose.position
        self.human = (p.y, p.x)  # ENU -> NED (pad at the origin)

    def on_lookalike(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.lookalike = (p.y, p.x)
        self.lookalike_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_pos(self, m):
        self.veh = (m.x, m.y, m.z)

    def on_est(self, m):
        self.est = m
        # Right after this script teleports the human, the track is briefly
        # (correctly) still at the old spot: not a wrong-person lock.
        if m.source != VISUAL or self.human is None or time.time() < self.blackout_until:
            return
        self.visual_samples += 1
        err = self.est_error()
        if err > WRONG_M:
            self.wrong_samples += 1
            if self.lookalike and math.dist(self.est.position[:2], self.lookalike) < err:
                self.closer_to_lookalike += 1

    def est_error(self):
        return math.dist(self.est.position[:2], self.human)

    def locked(self):
        return self.est is not None and self.est.source == VISUAL

    def range_xy(self):
        return math.dist(self.veh[:2], self.human)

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

    def wait_for(self, pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if pred():
                return True
        return False

    def call(self, cli):
        if not cli.wait_for_service(timeout_sec=5.0):
            return False, 'service unavailable'
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        r = fut.result()
        return (r.success, r.message) if r else (False, 'no response')

    def walk(self, speed, secs, sample=None):
        t = Twist()
        t.linear.x = speed
        end = time.time() + secs
        while time.time() < end:
            self.cmd_pub.publish(t)
            self.spin_for(0.1)
            if sample:
                sample()
        self.cmd_pub.publish(Twist())
        self.spin_for(0.3)

    def place_human(self, north, east, yaw_enu):
        if math.dist((north, east), self.human) > 3.0:
            self.blackout_until = time.time() + 4.0
        gz_set_pose('target_human', east, north, 0.05, yaw_enu)


def stats(xs):
    return (sum(xs) / len(xs), max(abs(x) for x in xs)) if xs else (float('nan'), float('nan'))


def main():
    argparse.ArgumentParser().parse_args()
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

    # 1. Pad -> human, GPS and camera only
    n.place_human(5.0, 150.0, math.pi)
    n.spin_for(1.5)
    ok, msg = n.call(n.start_cli)
    check('start', ok, msg)
    t0 = time.time()
    reached = n.wait_state(('FOLLOW', 'ORBIT'), 240)
    err = n.est_error() if n.est else float('nan')
    check('lock on the right person', reached and n.locked() and err < 2.0,
          f'{time.time() - t0:.0f} s, estimate {err:.2f} m from the real target, '
          f'states {" > ".join(n.states_seen)}')
    if not reached:
        return fails
    n.spin_for(5.0)

    # 2. Walk south along the open strip east of the city
    n.place_human(n.human[0], n.human[1], -math.pi / 2)
    n.spin_for(0.5)
    errs, ranges, along, cross = [], [], [], []
    t_walk = time.time()

    def sample():
        if time.time() - t_walk > 5.0 and n.locked():
            errs.append(n.est_error())
            ranges.append(n.range_xy() - FOLLOW_DIST)
            along.append(n.human[0] - n.est.position[0])  # walking south: + = estimate ahead
            cross.append(n.est.position[1] - n.human[1])   # + = estimate east of the person
    n.walk(1.4, 20.0, sample)
    me, xe = stats(errs)
    mr, xr = stats(ranges)
    check('camera position error (walking)', len(errs) > 100 and me < 1.0 and xe < 2.5,
          f'mean {me:.2f} m, max {xe:.2f} m over {len(errs)} samples, '
          f'along-track bias {stats(along)[0]:+.2f} m (- = lagging), '
          f'sideways bias {stats(cross)[0]:+.2f} m')
    check('follow range (walking)', abs(mr) < 1.5 and xr < 3.5, f'mean err {mr:+.2f} m, max |err| {xr:.2f} m')

    # 3. Stop -> orbit, on the camera's speed estimate
    t_stop = time.time()
    orbiting = n.wait_state(('ORBIT',), 10.0)
    check('orbit on stop', orbiting, f'{time.time() - t_stop:.1f} s after stopping')
    n.spin_for(5.0)

    # 4. Head-on crossing with the look-alike on its long northbound leg (ENU x = 165)
    # Stand beside its path first, so the lock is settled before it arrives.
    n.place_human(24.0, 166.0, -math.pi / 2)  # 1 m beside its path, facing it
    relocked = n.wait_for(lambda: n.locked() and n.state in ('FOLLOW', 'ORBIT') and n.est_error() < 2.0, 60.0)
    check('re-lock before crossing', relocked, f'state {n.state}')
    log('waiting for the look-alike to start its northbound leg ...')
    def northbound():
        return n.lookalike and abs(n.lookalike[1] - 165.0) < 1.5 and n.lookalike[0] < 5.0 and \
            abs(math.remainder(n.lookalike_yaw - math.pi / 2, 2 * math.pi)) < 0.3
    at_leg = n.wait_for(northbound, 200.0)
    check('look-alike in position', at_leg, f'at N {n.lookalike[0]:.1f} E {n.lookalike[1]:.1f}')
    meet = n.wait_for(lambda: math.dist(n.lookalike, n.human) < 12.0, 40.0)
    d0 = math.dist(n.lookalike, n.human)
    min_gap = [d0]
    def cross_sample():
        min_gap[0] = min(min_gap[0], math.dist(n.lookalike, n.human))
    n.walk(1.3, 9.0, cross_sample)
    n.spin_for(4.0)
    err = n.est_error()
    check('crossing look-alike: lock kept on the target',
          meet and n.locked() and err < 2.0 and min_gap[0] < 3.0,
          f'closest pass {min_gap[0]:.1f} m, estimate {err:.2f} m from the real target '
          f'({math.dist(n.est.position[:2], n.lookalike):.1f} m from the look-alike), state {n.state}')

    # 5. Vanish from view; GPS leads the drone back
    hn, he = n.human
    n.place_human(hn + 28.0, he, math.pi / 2)
    t_gone = time.time()
    lost = n.wait_state(('LOST',), 8.0)
    check('camera lost -> LOST', lost, f'{time.time() - t_gone:.1f} s after vanishing, state {n.state}')
    back = n.wait_state(('FOLLOW', 'ORBIT'), 60.0)
    err = n.est_error()
    check('re-lock after losing the target', back and n.locked() and err < 2.0,
          f'{time.time() - t_gone:.0f} s, estimate {err:.2f} m from the real target, state {n.state}')

    # Whole-flight identity score
    wrong = n.wrong_samples / max(1, n.visual_samples)
    check('never locked on someone else', wrong < 0.01,
          f'{100 * wrong:.2f} % of {n.visual_samples} locked samples off-target '
          f'({n.closer_to_lookalike} nearer the look-alike)')

    # 6. Home
    ok, msg = n.call(n.return_cli)
    check('return accepted', ok, msg)
    home = n.wait_state(('IDLE',), 240.0)
    d_pad = math.hypot(n.veh[0], n.veh[1])
    check('landed on pad', home and d_pad < 1.5, f'{d_pad:.2f} m from pad centre')

    log(f'states: {" > ".join(n.states_seen)}')
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
