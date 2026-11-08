#!/usr/bin/env python3
"""
record_mission.py — log mission telemetry to CSV at 10 Hz until Ctrl-C.

  python3 tools/record_mission.py out.csv

Columns (NED, PX4 local frame):
  t, state, veh_n, veh_e, veh_d, sp_n, sp_e, sp_d, sp_yaw, heading,
  tgt_n, tgt_e, tgt_vn, tgt_ve, range_xy, alt
"""
import csv
import math
import sys
import time

import rclpy
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from follow_msgs.msg import MissionState, TargetState


class Recorder(Node):
    def __init__(self, path):
        super().__init__('record_mission')
        self.state = self.veh = self.tgt = None
        self.create_subscription(MissionState, '/mission/state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(TargetState, '/target/ground_truth', lambda m: setattr(self, 'tgt', m), 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 lambda m: setattr(self, 'veh', m), qos_profile_sensor_data)
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'state', 'veh_n', 'veh_e', 'veh_d', 'sp_n', 'sp_e', 'sp_d', 'sp_yaw',
                         'heading', 'tgt_n', 'tgt_e', 'tgt_vn', 'tgt_ve', 'range_xy', 'alt'])
        self.t0 = time.time()
        self.create_timer(0.1, self.row)

    def row(self):
        s, v, g = self.state, self.veh, self.tgt
        if None in (s, v, g):
            return
        rng = math.hypot(v.x - g.position[0], v.y - g.position[1])
        self.w.writerow([f'{time.time() - self.t0:.2f}', s.state_name,
                         f'{v.x:.3f}', f'{v.y:.3f}', f'{v.z:.3f}',
                         *(f'{x:.3f}' for x in s.setpoint_position), f'{s.setpoint_yaw:.3f}',
                         f'{v.heading:.3f}', f'{g.position[0]:.3f}', f'{g.position[1]:.3f}',
                         f'{g.velocity[0]:.3f}', f'{g.velocity[1]:.3f}', f'{rng:.3f}', f'{-v.z:.3f}'])
        self.f.flush()


def main():
    rclpy.init()
    node = Recorder(sys.argv[1] if len(sys.argv) > 1 else 'mission.csv')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.f.close()


if __name__ == '__main__':
    main()
