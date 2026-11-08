#!/usr/bin/env python3
"""
pedestrian_driver.py — walk the kinematic distractors ('walkers' in
city_map.yaml) around their waypoint loops.

Per walker <n>:
  sub  /model/<n>/odometry   nav_msgs/Odometry   (Gazebo ENU, bridged)
  pub  /model/<n>/cmd_vel    geometry_msgs/Twist (body frame, bridged)

Steering: turn toward the active waypoint (P on heading error), walk at the
configured speed scaled by cos(heading error), advance within 0.5 m.
"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

REACHED_M = 0.5
K_HEADING = 2.0
MAX_TURN = 1.5  # rad/s


class Walker:
    def __init__(self, node, cfg):
        self.name = cfg['name']
        self.speed = cfg['speed']
        self.waypoints = cfg['waypoints']
        self.idx = 1 % len(self.waypoints)
        self.pose = None  # (x, y, yaw)
        self.pub = node.create_publisher(Twist, f'/model/{self.name}/cmd_vel', 10)
        node.create_subscription(Odometry, f'/model/{self.name}/odometry', self.on_odom, 10)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def step(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        tx, ty = self.waypoints[self.idx]
        if math.hypot(tx - x, ty - y) < REACHED_M:
            self.idx = (self.idx + 1) % len(self.waypoints)
            tx, ty = self.waypoints[self.idx]
        err = math.remainder(math.atan2(ty - y, tx - x) - yaw, 2 * math.pi)
        cmd = Twist()
        cmd.angular.z = max(-MAX_TURN, min(MAX_TURN, K_HEADING * err))
        cmd.linear.x = self.speed * max(0.0, math.cos(err))
        self.pub.publish(cmd)


class PedestrianDriver(Node):
    def __init__(self):
        super().__init__('pedestrian_driver')
        default_map = os.path.join(get_package_share_directory('follow_sim'), 'config', 'city_map.yaml')
        map_path = self.declare_parameter('city_map', default_map).value
        with open(map_path) as f:
            cfg = yaml.safe_load(f)
        self.walkers = [Walker(self, w) for w in cfg.get('walkers', [])]
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'driving {len(self.walkers)} walkers: '
                               + ', '.join(w.name for w in self.walkers))

    def step(self):
        for w in self.walkers:
            w.step()


def main():
    rclpy.init()
    node = PedestrianDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
