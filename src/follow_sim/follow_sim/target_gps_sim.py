#!/usr/bin/env python3
"""
target_gps_sim.py — simulated phone GPS on the target human.

Subscriptions:
  /target_human/odom        nav_msgs/Odometry   ground truth, Gazebo ENU world

Publications:
  /target/gps               sensor_msgs/NavSatFix     noisy fix @ gps_rate_hz
  /target/ground_truth      follow_msgs/TargetState   NED relative to the pad
                                                      (= PX4 local origin), 20 Hz

Noise model (horizontal, per axis):
  bias    first-order Gauss-Markov, sigma = bias_sigma_m, tau = bias_tau_s
  white   N(0, white_sigma_m)
  jumps   Poisson(rate = 1 / jump_mean_interval_s); random direction,
          magnitude U(jump_min_m, jump_max_m), held for U(2, 5) s
Defaults give ~3 m horizontal RMS with occasional multipath-style jumps.
"""
import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus

from follow_msgs.msg import TargetState
from follow_sim.geo import enu_to_geodetic


class TargetGpsSim(Node):
    def __init__(self):
        super().__init__('target_gps_sim')
        p = self.declare_parameter
        self.lat0 = p('origin_lat_deg', 47.397971057728974).value
        self.lon0 = p('origin_lon_deg', 8.546163739800146).value
        self.alt0 = p('origin_alt_m', 0.0).value
        self.home = (p('home_x', 0.0).value, p('home_y', 0.0).value)
        rate = p('gps_rate_hz', 1.0).value
        self.bias_sigma = p('bias_sigma_m', 2.1).value
        self.bias_tau = p('bias_tau_s', 20.0).value
        self.white_sigma = p('white_sigma_m', 0.5).value
        self.vert_sigma = p('vertical_sigma_m', 4.0).value
        self.jump_interval = p('jump_mean_interval_s', 120.0).value
        self.jump_min = p('jump_min_m', 6.0).value
        self.jump_max = p('jump_max_m', 12.0).value
        seed = p('seed', 0).value
        self.rng = random.Random(seed if seed else None)

        self.dt = 1.0 / rate
        self.bias = [self.rng.gauss(0, self.bias_sigma) for _ in range(2)]
        self.jump = (0.0, 0.0)
        self.jump_left_s = 0.0
        self.truth = None  # (e, n, u)

        self.create_subscription(Odometry, '/target_human/odom', self.on_odom, 10)
        self.gps_pub = self.create_publisher(NavSatFix, '/target/gps', 10)
        self.gt_pub = self.create_publisher(TargetState, '/target/ground_truth', 10)
        self.create_timer(self.dt, self.publish_fix)
        self.get_logger().info(
            f'GPS sim: {rate:.1f} Hz, bias sigma {self.bias_sigma} m, '
            f'jumps every ~{self.jump_interval:.0f} s')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.truth = (p.x, p.y, p.z)

        # Twist is in the body (child) frame; rotate by yaw into ENU.
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        vx_b, vy_b = msg.twist.twist.linear.x, msg.twist.twist.linear.y
        ve = vx_b * math.cos(yaw) - vy_b * math.sin(yaw)
        vn = vx_b * math.sin(yaw) + vy_b * math.cos(yaw)

        gt = TargetState()
        gt.header.stamp = msg.header.stamp
        gt.header.frame_id = 'ned_home'
        # ENU (x=E, y=N, z=U) -> NED relative to pad
        gt.position = [p.y - self.home[1], p.x - self.home[0], -p.z]
        gt.velocity = [vn, ve, -msg.twist.twist.linear.z]
        gt.acceleration = [0.0, 0.0, 0.0]
        gt.source = TargetState.SOURCE_TRUTH
        gt.track_id = -1
        self.gt_pub.publish(gt)

    def step_noise(self):
        a = math.exp(-self.dt / self.bias_tau)
        s = self.bias_sigma * math.sqrt(1 - a * a)
        self.bias = [b * a + s * self.rng.gauss(0, 1) for b in self.bias]

        if self.jump_left_s > 0:
            self.jump_left_s -= self.dt
            if self.jump_left_s <= 0:
                self.jump = (0.0, 0.0)
        elif self.rng.random() < self.dt / self.jump_interval:
            ang = self.rng.uniform(-math.pi, math.pi)
            mag = self.rng.uniform(self.jump_min, self.jump_max)
            self.jump = (mag * math.cos(ang), mag * math.sin(ang))
            self.jump_left_s = self.rng.uniform(2.0, 5.0)
            self.get_logger().info(f'GPS jump {mag:.1f} m for {self.jump_left_s:.1f} s')

        return [self.bias[i] + self.jump[i] + self.rng.gauss(0, self.white_sigma)
                for i in range(2)]

    def publish_fix(self):
        if self.truth is None:
            return
        de, dn = self.step_noise()
        e, n, u = self.truth
        lat, lon, alt = enu_to_geodetic(e + de, n + dn, u + self.rng.gauss(0, self.vert_sigma),
                                        self.lat0, self.lon0, self.alt0)
        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = 'target_gps'
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude, fix.longitude, fix.altitude = lat, lon, alt
        h = (self.bias_sigma ** 2 + self.white_sigma ** 2)
        fix.position_covariance = [h, 0.0, 0.0, 0.0, h, 0.0, 0.0, 0.0, self.vert_sigma ** 2]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.gps_pub.publish(fix)


def main():
    rclpy.init()
    node = TargetGpsSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
