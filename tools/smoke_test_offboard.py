#!/usr/bin/env python3
"""
Phase 0 smoke test: offboard takeoff to 5 m through control_node/command_node.

Requires single_vehicle_launch.py (PX4 SITL + uXRCE agent + control/command nodes).
Exits 0 if the vehicle reaches and holds 5 m, then lands.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Empty
from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition

TARGET_ALT = 5.0
TOL = 0.5


class SmokeTest(Node):
    def __init__(self):
        super().__init__('smoke_test_offboard')
        self.pos_pub = self.create_publisher(TrajectorySetpoint, '/control/position', qos_profile_sensor_data)
        self.offboard_pub = self.create_publisher(Bool, '/command/offboard', 10)
        self.arm_pub = self.create_publisher(Bool, '/command/arm', 10)
        self.land_pub = self.create_publisher(Empty, '/command/land', 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, qos_profile_sensor_data)
        self.z = None
        self.create_timer(0.05, self.stream_setpoint)  # 20 Hz heartbeat

    def on_pos(self, msg):
        self.z = msg.z

    def stream_setpoint(self):
        sp = TrajectorySetpoint()
        sp.position = [0.0, 0.0, -TARGET_ALT]
        sp.yaw = 0.0
        sp.timestamp = self.get_clock().now().nanoseconds // 1000
        self.pos_pub.publish(sp)

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    node = SmokeTest()
    log = node.get_logger()

    log.info('Waiting for local position...')
    deadline = time.time() + 60
    while node.z is None and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.z is None:
        log.error('FAIL: no /fmu/out/vehicle_local_position_v1 (uXRCE bridge down?)')
        return 1

    node.spin_for(2.0)  # PX4 needs setpoints before accepting offboard
    node.offboard_pub.publish(Bool(data=True))
    node.spin_for(0.5)
    node.arm_pub.publish(Bool(data=True))
    log.info('Offboard + arm sent, climbing...')

    deadline = time.time() + 30
    while time.time() < deadline:
        node.spin_for(0.5)
        if abs(-node.z - TARGET_ALT) < TOL:
            break
    alt = -node.z
    if abs(alt - TARGET_ALT) >= TOL:
        log.error(f'FAIL: altitude {alt:.2f} m, expected {TARGET_ALT} m')
        return 1

    log.info(f'Reached {alt:.2f} m, holding 5 s...')
    samples = []
    end = time.time() + 5
    while time.time() < end:
        node.spin_for(0.1)
        samples.append(-node.z)
    drift = max(abs(a - TARGET_ALT) for a in samples)
    log.info(f'Max hold error {drift:.2f} m')

    node.land_pub.publish(Empty())
    node.spin_for(1.0)
    ok = drift < TOL
    log.info('PASS' if ok else 'FAIL: hold drift too large')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
