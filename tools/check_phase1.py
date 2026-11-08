#!/usr/bin/env python3
"""
Phase 1 acceptance check for the city_block scenario.

Requires: ros2 launch follow_sim sim.launch.py   (drone landed on the pad)

  1. Teleports the target human 7 m north of the pad, hovers at 5 m facing
     north and saves a tracking-camera frame (person must be in view).
  2. Drives the human with cmd_vel: forward 1.5 m/s x 4 s, then turn.
  3. Compares /target/gps against ground truth for --gps-secs seconds.
  4. Lands.

Scripted pedestrians (actors) are not in Gazebo's pose topics; verify them
visually in the GUI or camera.

Prints PASS/FAIL per check; exit code = number of failures.
"""
import argparse
import math
import subprocess
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import Bool, Empty

from follow_sim.geo import geodetic_to_enu

WORLD = 'city_block'
LAT0, LON0, ALT0 = 47.397971057728974, 8.546163739800146, 0.0
HOVER_ALT = 5.0


def gz_set_pose(name, x, y, z, yaw):
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000', '--req', req], check=True, capture_output=True)


class Phase1Check(Node):
    def __init__(self):
        super().__init__('check_phase1')
        self.sp_pub = self.create_publisher(TrajectorySetpoint, '/control/position', qos_profile_sensor_data)
        self.offboard_pub = self.create_publisher(Bool, '/command/offboard', 10)
        self.arm_pub = self.create_publisher(Bool, '/command/arm', 10)
        self.land_pub = self.create_publisher(Empty, '/command/land', 10)
        self.cmd_pub = self.create_publisher(Twist, '/target_human/cmd_vel', 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/target_human/odom', self.on_odom, 10)
        self.create_subscription(NavSatFix, '/target/gps', self.on_gps, 10)
        self.create_subscription(Image, '/follow/tracking_cam/image', self.on_image, qos_profile_sensor_data)
        self.z = None
        self.human = None      # (x, y, yaw) ENU
        self.gps_errors = []
        self.image = None
        self.bridge = CvBridge()
        self.hover = False
        self.create_timer(0.05, self.heartbeat)

    def on_pos(self, m):
        self.z = m.z

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.human = (p.x, p.y, yaw)

    def on_gps(self, m):
        if self.human is None:
            return
        e, n, _ = geodetic_to_enu(m.latitude, m.longitude, m.altitude, LAT0, LON0, ALT0)
        self.gps_errors.append(math.hypot(e - self.human[0], n - self.human[1]))

    def on_image(self, m):
        self.image = m

    def heartbeat(self):
        if not self.hover:
            return
        sp = TrajectorySetpoint()
        sp.position = [0.0, 0.0, -HOVER_ALT]
        sp.yaw = 0.0  # NED yaw 0 = north
        sp.timestamp = self.get_clock().now().nanoseconds // 1000
        self.sp_pub.publish(sp)

    def spin_for(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, vx, wz, secs):
        t = Twist()
        t.linear.x, t.angular.z = vx, wz
        end = time.time() + secs
        while time.time() < end:
            self.cmd_pub.publish(t)
            self.spin_for(0.05)
        self.cmd_pub.publish(Twist())
        self.spin_for(0.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gps-secs', type=float, default=40.0)
    ap.add_argument('--frame-out', default='phase1_tracking_cam.png')
    args = ap.parse_args()

    rclpy.init()
    n = Phase1Check()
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
    if n.z is None or n.human is None:
        log('FAIL: missing /fmu/out/vehicle_local_position_v1 or /target_human/odom')
        return 99

    # 1. Camera view of a person from the follow geometry
    gz_set_pose('target_human', 0.0, 7.0, 0.05, -math.pi / 2)  # 7 m north, facing the pad
    n.hover = True
    n.spin_for(2.0)
    n.offboard_pub.publish(Bool(data=True))
    n.spin_for(0.5)
    n.arm_pub.publish(Bool(data=True))
    deadline = time.time() + 30
    while time.time() < deadline and abs(-n.z - HOVER_ALT) > 0.3:
        n.spin_for(0.5)
    n.spin_for(3.0)  # settle
    alt = -n.z
    check('hover', abs(alt - HOVER_ALT) < 0.3, f'{alt:.2f} m')
    if n.image is not None:
        frame = n.bridge.imgmsg_to_cv2(n.image, 'bgr8')
        cv2.imwrite(args.frame_out, frame)
        check('tracking frame', frame.shape[:2] == (720, 1280),
              f'{frame.shape[1]}x{frame.shape[0]} saved to {args.frame_out}')
    else:
        check('tracking frame', False, 'no image on /follow/tracking_cam/image')

    # 2. Keyboard-equivalent drive: human faces south (-y), walks 1.5 m/s x 4 s
    x0, y0, yaw0 = n.human
    n.drive(1.5, 0.0, 4.0)
    x1, y1, yaw1 = n.human
    d = math.hypot(x1 - x0, y1 - y0)
    heading = math.atan2(y1 - y0, x1 - x0)
    check('human walk', 5.0 < d < 7.0 and abs(math.remainder(heading - yaw0, 2 * math.pi)) < 0.2,
          f'moved {d:.2f} m (expect 6.0) heading {math.degrees(heading):.0f} deg '
          f'(facing {math.degrees(yaw0):.0f})')
    n.drive(0.0, 0.8, 2.0)
    dyaw = math.remainder(n.human[2] - yaw1, 2 * math.pi)
    check('human turn', 1.3 < dyaw < 1.9, f'turned {dyaw:.2f} rad (expect 1.6)')

    # 3. GPS error vs truth
    n.gps_errors.clear()
    n.spin_for(args.gps_secs)
    errs = n.gps_errors
    if errs:
        rms = math.sqrt(sum(e * e for e in errs) / len(errs))
        check('target gps', len(errs) >= 0.8 * args.gps_secs and 0.5 < rms < 8.0,
              f'{len(errs)} fixes, horizontal RMS {rms:.2f} m, max {max(errs):.2f} m')
    else:
        check('target gps', False, 'no /target/gps fixes')

    # 4. Land
    n.hover = False
    n.land_pub.publish(Empty())
    n.spin_for(1.0)
    log(f'{fails} failure(s)')
    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
