#!/usr/bin/env python3
"""
Phase 2 acceptance check: full mission on ground-truth target.

Requires: ros2 launch follow_sim sim.launch.py perception:=false   (drone landed on the pad,
human at its spawn, mission_manager running)

  1. /mission/start -> TAKEOFF, TRANSIT, DESCEND, FOLLOW (or ORBIT: human idle)
  2. Human walks south 1.5 m/s for 25 s -> FOLLOW; range/altitude error
  3. Human stops -> ORBIT; radius error, orbit progress
  4. Target feed killed -> LOST -> SEARCH (15 s); feed restored -> re-acquire
  5. /mission/return -> RETURN, LANDING, IDLE on the pad

Saves tracking-camera frames during follow and orbit to --frames-dir.
Exit code = number of failed checks.
"""
import argparse
import math
import os
import subprocess
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from follow_msgs.msg import MissionState, TargetState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_phase1 import gz_set_pose  # noqa: E402

FOLLOW_DIST, FOLLOW_ALT = 6.0, 5.0


class Phase2Check(Node):
    def __init__(self):
        super().__init__('check_phase2')
        self.create_subscription(MissionState, '/mission/state', self.on_state, 10)
        self.create_subscription(TargetState, '/target/ground_truth', self.on_target, 10)
        self.create_subscription(Odometry, '/target_human/odom', self.on_odom, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos_profile_sensor_data)
        self.create_subscription(Image, '/follow/tracking_cam/image', self.on_image,
                                 qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/target_human/cmd_vel', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start')
        self.return_cli = self.create_client(Trigger, '/mission/return')
        self.state = None
        self.states_seen = []
        self.target = None
        self.human = None
        self.veh = None
        self.image = None
        self.bridge = CvBridge()

    def on_state(self, m):
        if m.state_name != self.state:
            self.states_seen.append(m.state_name)
            self.get_logger().info(f'state -> {m.state_name}: {m.message}')
        self.state = m.state_name

    def on_target(self, m):
        self.target = tuple(m.position)

    def on_odom(self, m):
        p = m.pose.pose.position
        self.human = (p.x, p.y)

    def on_pos(self, m):
        self.veh = (m.x, m.y, m.z)

    def on_image(self, m):
        self.image = m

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

    def range_alt(self):
        dn = self.veh[0] - self.target[0]
        de = self.veh[1] - self.target[1]
        return math.hypot(dn, de), -self.veh[2], math.atan2(de, dn)

    def walk(self, speed, secs, sample):
        t = Twist()
        t.linear.x = speed
        end = time.time() + secs
        while time.time() < end:
            self.cmd_pub.publish(t)
            self.spin_for(0.1)
            sample()
        self.cmd_pub.publish(Twist())

    def snap(self, path):
        if self.image is not None:
            cv2.imwrite(path, self.bridge.imgmsg_to_cv2(self.image, 'bgr8'))


def stats(xs):
    if not xs:
        return float('nan'), float('nan')
    mean = sum(xs) / len(xs)
    return mean, max(abs(x) for x in xs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--frames-dir', default='.')
    args = ap.parse_args()

    rclpy.init()
    n = Phase2Check()
    log = n.get_logger().info
    fails = 0

    def check(name, ok, detail):
        nonlocal fails
        fails += 0 if ok else 1
        log(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

    n.spin_for(3.0)
    others = n.count_publishers('/target_human/cmd_vel') - 1
    if others > 0:
        log(f'FAIL: {others} other publisher(s) on /target_human/cmd_vel (human_teleop open?) '
            '- close it; this check drives the human itself')
        return 98
    if None in (n.state, n.target, n.veh, n.human):
        log('FAIL: missing /mission/state, /target/ground_truth, odom or local position')
        return 99
    gz_set_pose('target_human', 150.0, 5.0, 0.05, math.pi)  # spawn pose (city_map.yaml)
    n.spin_for(1.0)

    # 1. Start -> reach the target
    ok, msg = n.call(n.start_cli)
    check('start', ok, msg)
    t0 = time.time()
    reached = n.wait_state(('FOLLOW', 'ORBIT'), 240)
    check('reach target', reached,
          f'{time.time() - t0:.0f} s, states {" > ".join(n.states_seen)}')
    if not reached:
        return fails
    n.spin_for(8.0)

    # 2. Walk south along the open strip east of the city
    hx, hy = n.human
    gz_set_pose('target_human', hx, hy, 0.05, -math.pi / 2)
    errs_r, errs_a, states = [], [], set()
    t_walk = time.time()

    def sample_follow():
        if time.time() - t_walk > 6.0:  # let it settle behind the walker
            r, a, _ = n.range_alt()
            errs_r.append(r - FOLLOW_DIST)
            errs_a.append(a - FOLLOW_ALT)
            states.add(n.state)
    n.walk(1.5, 25.0, sample_follow)
    n.snap(os.path.join(args.frames_dir, 'phase2_follow.png'))
    mr, xr = stats(errs_r)
    ma, xa = stats(errs_a)
    check('follow range', abs(mr) < 1.0 and xr < 2.5,
          f'mean err {mr:+.2f} m, max |err| {xr:.2f} m over {len(errs_r)} samples, states {sorted(states)}')
    check('follow altitude', abs(ma) < 0.5 and xa < 1.0, f'mean err {ma:+.2f} m, max |err| {xa:.2f} m')

    # 3. Stop -> orbit
    t_stop = time.time()
    orbiting = n.wait_state(('ORBIT',), 8.0)
    check('orbit on stop', orbiting, f'{time.time() - t_stop:.1f} s after stopping')
    n.spin_for(4.0)
    errs_o, bearings = [], []
    end = time.time() + 20.0
    while time.time() < end:
        n.spin_for(0.1)
        r, _, b = n.range_alt()
        errs_o.append(r - FOLLOW_DIST)
        bearings.append(b)
    n.snap(os.path.join(args.frames_dir, 'phase2_orbit.png'))
    swept = sum(abs(math.remainder(b1 - b0, 2 * math.pi)) for b0, b1 in zip(bearings, bearings[1:]))
    mo, xo = stats(errs_o)
    check('orbit radius', abs(mo) < 1.0 and xo < 2.0, f'mean err {mo:+.2f} m, max |err| {xo:.2f} m')
    check('orbit progress', swept > math.radians(150),
          f'swept {math.degrees(swept):.0f} deg in 20 s (expect ~286 at 1.5 m/s, r 6 m)')

    # 4. Lost / search / reacquire
    subprocess.run(['pkill', '-f', '[t]arget_gps_sim'])
    check('lost', n.wait_state(('LOST',), 5.0), 'target feed stopped')
    t_lost = time.time()
    searching = n.wait_state(('SEARCH',), 20.0)
    check('search after 15 s', searching and 14.0 < time.time() - t_lost < 17.5,
          f'SEARCH after {time.time() - t_lost:.1f} s')
    n.spin_for(15.0)
    gps = subprocess.Popen(['ros2', 'run', 'follow_sim', 'target_gps_sim'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t_back = time.time()
    reacq = n.wait_state(('FOLLOW', 'ORBIT'), 150.0)
    check('reacquire', reacq, f'{time.time() - t_back:.0f} s after feed restored')

    # 5. Return home
    ok, msg = n.call(n.return_cli)
    check('return accepted', ok, msg)
    t_ret = time.time()
    home = n.wait_state(('IDLE',), 300.0)
    d_pad = math.hypot(n.veh[0], n.veh[1])
    check('landed on pad', home and d_pad < 1.5,
          f'IDLE after {time.time() - t_ret:.0f} s, {d_pad:.2f} m from pad centre')

    log(f'states: {" > ".join(n.states_seen)}')
    log(f'{fails} failure(s)')
    log('note: target_gps_sim was restarted by this check (detached from the launch)')
    del gps
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
