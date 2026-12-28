#!/usr/bin/env python3
"""
check_bench.py — props-off acceptance check of the drone on the bench:
Jetson + Pixhawk + RealSense + gimbal, or the same stack against PX4 SITL.

Requires the stack running:
  on the drone   ros2 launch follow_bringup hw.launch.py
  against SITL   ros2 launch follow_sim sim.launch.py core:=false
                 ros2 launch follow_bringup hw.launch.py fcu:=none camera:=none params_file:=<.../sim.yaml>

  python3 tools/check_bench.py [--params <yaml>] [--secs 10] [--indoor] [--gimbal]

Passive (default), only listens:
  PX4 link   rates, time sync, position, arming checks, battery, home
  camera     colour, depth and camera_info: rates, encodings, sizes, alignment,
             depth coverage, camera latency
  gimbal     attitude reports
  stack      nodes up, mission state, perception rate and latency

--gimbal, active: moves the gimbal only. Refuses if armed or a mission runs.
  - steps the pitch and checks the reported attitude behaves like a real,
    measuring gimbal (closed loop), not one echoing its command
  - works out gimbal_yaw_in_vehicle_frame and compares it with the params
  - checks the camera pose chain on a flat surface seen within 4 m at pitches
    0, -20, -40 and -65 deg: it must stay put, and level or plumb, at every
    pitch. Face the drone to a flat wall 1-3 m away, or stand it 0.6-1 m up
    over a flat floor. Standing on the floor, the camera is too low: the floor
    is either closer than the depth camera's minimum range or seen grazing.

--indoor: no GPS on the bench; position checks warn instead of failing.

Never arms and never calls /mission/start. Exit code = number of FAILs.
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from follow_msgs.msg import MissionState, TrackArray
from px4_msgs.msg import (BatteryStatus, GimbalDeviceAttitudeStatus, HomePosition, VehicleAttitude, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image

from follow_perception.projection import camera_attitude, quat_nlerp, rotate
from follow_perception.timing import StampMapper, TimedBuffer, lerp_vec

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench_lib import (camera_points, classify_yaw_frame, decode_depth, depth_stats, looks_commanded,  # noqa: E402
                       pose_chain, quat_euler_deg, rate_hz, step_response)

CMD_GIMBAL_PITCHYAW = VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW
CMD_GIMBAL_CONFIGURE = VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE
SRC_COMPONENT = 191  # MAVLink onboard computer, as mission_manager
SWEEP = [(0.0, 3.0), (-20.0, 3.0), (-40.0, 3.0), (-65.0, 3.0)]  # (pitch deg, hold s)
POSE_RANGE_M = 4.0   # pose-chain check: RealSense depth is accurate to about here
PARK_PITCH = -15.0
MIN_RATE = {'position': 20.0, 'attitude': 20.0, 'camera': 10.0, 'image': 5.0, 'gimbal': 3.0}

failures = 0


def report(level, name, detail=''):
    global failures
    failures += level == 'FAIL'
    print(f'{level:<5} {name:<30} {detail}', flush=True)


def check(ok, name, detail, bad='FAIL'):
    report('PASS' if ok else bad, name, detail)
    return ok


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def load_params(path):
    with open(path) as f:
        y = yaml.safe_load(f) or {}
    mm = (y.get('mission_manager') or {}).get('ros__parameters', {})
    pn = (y.get('perception_node') or {}).get('ros__parameters', {})
    return {
        'image': pn.get('image_topic', '/follow/tracking_cam/image'),
        'image_info': pn.get('camera_info_topic', '/follow/tracking_cam/camera_info'),
        'depth': mm.get('depth_topic', '/follow/tracking_cam/depth_image'),
        'depth_info': mm.get('depth_info_topic', '/follow/tracking_cam/camera_info'),
        'scale_16u': float(mm.get('depth_scale_16u', 0.001)),
        'min_range': float(mm.get('depth_min_range_m', 0.3)),
        'max_range': float(mm.get('depth_max_range_m', 10.0)),
        'on_gimbal': mm.get('depth_mount', 'gimbal') == 'gimbal',
        'yaw_in_vehicle_frame': bool(mm.get('gimbal_yaw_in_vehicle_frame', False)),
        'offset': [float(v) for v in mm.get('camera_offset_frd', [0.0, 0.0, 0.14])],
        'detect_rate': float(pn.get('detect_rate_hz', 12.0)),
        'pipeline_latency': float(pn.get('pipeline_latency_s', 0.06)),
    }


class Bench(Node):
    def __init__(self, cfg):
        super().__init__('check_bench')
        self.cfg = cfg
        qos = qos_profile_sensor_data
        self.lpos, self.att, self.gimbal, self.status_t = [], [], [], []
        self.lpos_msg = self.status = self.battery = self.home = self.gimbal_msg = None
        self.color_info_t, self.color_offsets, self.color_info = [], [], None
        self.info_arrival = {}           # colour camera_info stamp -> arrival, for perception latency
        self.color_t, self.color_raw = [], None
        self.depth_t, self.depth_raw, self.depth_info_t, self.depth_info = [], None, [], None
        self.tracks = []                 # (arrival, stamp)
        self.mission = None
        # Pose at any instant, exactly as the stack does it.
        self.clocks = {k: StampMapper(same_clock_s=0.1) for k in ('pos', 'att', 'gimbal')}
        self.depth_clock = StampMapper()
        self.pos_buf, self.att_buf, self.gimbal_buf = TimedBuffer(5.0), TimedBuffer(5.0), TimedBuffer(5.0)
        self.gimbal_series = []          # (arrival, pitch deg) while sweeping
        self.collect = None              # list of world point arrays while collecting depth

        sub = self.create_subscription
        sub(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos, qos)
        sub(VehicleAttitude, '/fmu/out/vehicle_attitude', self.on_att, qos)
        sub(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos)
        sub(BatteryStatus, '/fmu/out/battery_status_v1', lambda m: setattr(self, 'battery', m), qos)
        sub(HomePosition, '/fmu/out/home_position_v1', lambda m: setattr(self, 'home', m), qos)
        sub(GimbalDeviceAttitudeStatus, '/fmu/out/gimbal_device_attitude_status', self.on_gimbal, qos)
        sub(CameraInfo, cfg['image_info'], self.on_color_info, qos)
        sub(CameraInfo, cfg['depth_info'], self.on_depth_info, qos)
        # Images raw: counting 2-4 MB frames does not need them decoded in Python.
        sub(Image, cfg['image'], self.on_color_raw, qos, raw=True)
        sub(Image, cfg['depth'], self.on_depth_raw, qos, raw=True)
        sub(TrackArray, '/perception/tracks', lambda m: self.tracks.append((self.now_s(), stamp_s(m.header))), 10)
        sub(MissionState, '/mission/state', lambda m: setattr(self, 'mission', m), 10)
        self.vcmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ callbacks
    def on_lpos(self, m):
        now = self.now_s()
        self.lpos.append((now, m.timestamp_sample * 1e-6))
        self.lpos_msg = m
        if m.xy_valid and m.z_valid:
            self.pos_buf.add(self.clocks['pos'].to_ros(m.timestamp_sample * 1e-6, now), (m.x, m.y, m.z))

    def on_att(self, m):
        now = self.now_s()
        self.att.append((now, m.timestamp_sample * 1e-6))
        self.att_buf.add(self.clocks['att'].to_ros(m.timestamp_sample * 1e-6, now), [float(v) for v in m.q])

    def on_status(self, m):
        self.status_t.append(self.now_s())
        self.status = m

    def on_gimbal(self, m):
        now = self.now_s()
        self.gimbal.append((now, m.timestamp * 1e-6))
        self.gimbal_msg = m
        q = [float(v) for v in m.q]
        self.gimbal_buf.add(self.clocks['gimbal'].to_ros(m.timestamp * 1e-6, now), q)
        self.gimbal_series.append((now, quat_euler_deg(q)[1]))

    def on_color_info(self, m):
        now = self.now_s()
        self.color_info_t.append(now)
        self.color_offsets.append(now - stamp_s(m.header))
        self.color_info = m
        self.info_arrival[stamp_s(m.header)] = now
        if len(self.info_arrival) > 300:
            self.info_arrival.pop(next(iter(self.info_arrival)))

    def on_depth_info(self, m):
        self.depth_info_t.append(self.now_s())
        self.depth_info = m

    def on_color_raw(self, data):
        self.color_t.append(self.now_s())
        if self.color_raw is None:
            self.color_raw = data

    def on_depth_raw(self, data):
        now = self.now_s()
        self.depth_t.append(now)
        self.depth_raw = data
        if self.collect is not None:
            self.collect_depth(deserialize_message(data, Image), now)

    # ------------------------------------------------------------ helpers
    def depth_of(self, m):
        return decode_depth(m.data, m.height, m.width, m.step, m.encoding, bool(m.is_bigendian),
                            self.cfg['scale_16u'])

    def collect_depth(self, m, arrival):
        """Place one depth frame in the world with the stack's own pose logic."""
        t = self.depth_clock.to_ros(stamp_s(m.header), arrival)
        info = self.depth_info
        if info is None or self.pos_buf.empty() or self.att_buf.empty() or self.gimbal_buf.empty():
            return
        newest = min(self.pos_buf.newest_time(), self.att_buf.newest_time(), self.gimbal_buf.newest_time())
        if t - newest > 0.5:
            return
        depth = self.depth_of(m)
        if depth is None or depth.shape != (info.height, info.width):
            return
        pos = self.pos_buf.at(t, lerp_vec)
        qv = self.att_buf.at(t, quat_nlerp)
        qc = camera_attitude(self.gimbal_buf.at(t, quat_nlerp), qv, self.cfg['yaw_in_vehicle_frame']) \
            if self.cfg['on_gimbal'] else qv
        cam_pos = np.asarray(pos) + rotate(qv, self.cfg['offset'])
        k = info.k
        pts = camera_points(depth, (k[0], k[4], k[2], k[5]), qc, cam_pos, self.cfg['min_range'],
                            min(self.cfg['max_range'], POSE_RANGE_M))
        self.collect.append((pts, cam_pos))

    def spin_for(self, secs, every=None, period=0.1):
        end = time.monotonic() + secs
        next_call = 0.0
        while time.monotonic() < end:
            if every is not None and time.monotonic() >= next_call:
                every()
                next_call = time.monotonic() + period
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, cmd, p1, p2, p3=math.nan, p4=math.nan, p5=0.0):
        c = VehicleCommand()
        c.timestamp = int(self.now_s() * 1e6)
        c.command = cmd
        c.param1, c.param2, c.param3, c.param4, c.param5, c.param7 = \
            float(p1), float(p2), float(p3), float(p4), float(p5), 0.0
        c.target_system, c.target_component = 1, 1
        c.source_system, c.source_component = 1, SRC_COMPONENT
        c.from_external = True
        self.vcmd.publish(c)

    def aim(self, pitch, yaw=0.0):
        # flags 0: yaw relative to the vehicle, as the stack flies it
        self.send(CMD_GIMBAL_PITCHYAW, pitch, yaw, math.nan, math.nan, 0.0)


# -------------------------------------------------------------- passive
def passive_checks(b, args):
    cfg = b.cfg
    pos_level = 'WARN' if args.indoor else 'FAIL'

    print('\n== PX4 link')
    r = rate_hz([a for a, _ in b.lpos])
    if not check(r >= MIN_RATE['position'], 'local position rate', f'{r:.1f} Hz'
                 + ('' if b.lpos else ': nothing from PX4 (agent running? UXRCE_DDS_CFG, SER_TEL2_BAUD, wiring)')):
        pass
    r = rate_hz([a for a, _ in b.att])
    check(r >= MIN_RATE['attitude'], 'attitude rate', f'{r:.1f} Hz')
    check(b.status is not None, 'vehicle status', 'received' if b.status else 'none')
    if b.lpos:
        lag = np.array([a - s for a, s in b.lpos])
        med, p95 = float(np.median(lag)), float(np.percentile(lag, 95))
        check(-0.02 <= med <= 0.05 and p95 < 0.1, 'time sync (arrival - stamp)',
              f'median {med * 1000:.0f} ms, 95% {p95 * 1000:.0f} ms'
              + ('' if -0.02 <= med <= 0.05 else ': PX4 not on the Jetson clock (UXRCE_DDS_SYNCT=1? clock jumped?)'))
    m = b.lpos_msg
    if m is not None:
        check(m.xy_valid and m.z_valid and m.v_xy_valid, 'local position valid',
              f'xy {m.xy_valid} z {m.z_valid} v_xy {m.v_xy_valid}' + ('' if m.xy_valid else ': no GPS fix / EKF?'),
              pos_level)
        check(m.xy_global, 'global reference', f'ref {m.ref_lat:.6f}, {m.ref_lon:.6f}' if m.xy_global else
              'none: target GPS cannot be placed', pos_level)
    s = b.status
    if s is not None:
        armed = s.arming_state == VehicleStatus.ARMING_STATE_ARMED
        check(not armed, 'disarmed', 'ARMED on the bench' if armed else 'yes')
        check(s.pre_flight_checks_pass, 'PX4 pre-flight checks', 'pass' if s.pre_flight_checks_pass else
              'failing (see QGroundControl; on the bench often battery, GPS or RC)', 'WARN')
    if b.battery is not None and b.battery.connected:
        report('INFO', 'battery', f'{b.battery.voltage_v:.1f} V, {b.battery.remaining * 100:.0f} %')
    else:
        report('INFO', 'battery', 'not connected')
    if b.home is not None:
        report('INFO', 'home', f'N {b.home.x:.1f} E {b.home.y:.1f} (valid_lpos {b.home.valid_lpos})')
    else:
        report('INFO', 'home', 'not heard (PX4 sends it on change; the mission then uses the take-off point)')

    print('\n== camera')
    ci = b.color_info
    r = rate_hz(b.color_info_t)
    check(r >= MIN_RATE['camera'], 'colour camera_info rate', f'{r:.1f} Hz on {cfg["image_info"]}')
    # Images are 2-4 MB: a Python subscriber may not receive every one. The
    # camera's own rate shows in camera_info; here they only need to flow.
    r = rate_hz(b.color_t)
    check(r >= MIN_RATE['image'], 'colour images arriving', f'{r:.1f} Hz received here on {cfg["image"]}')
    if b.color_raw is not None:
        img = deserialize_message(b.color_raw, Image)
        check(img.encoding in ('rgb8', 'bgr8'), 'colour encoding', img.encoding)
        if ci is not None:
            check((img.width, img.height) == (ci.width, ci.height), 'colour size matches camera_info',
                  f'{img.width}x{img.height} vs {ci.width}x{ci.height}')
    if ci is not None:
        check(ci.k[0] > 0 and ci.k[4] > 0, 'colour intrinsics', f'fx {ci.k[0]:.1f} fy {ci.k[4]:.1f} '
              f'cx {ci.k[2]:.1f} cy {ci.k[5]:.1f}')
    r = rate_hz(b.depth_info_t)
    check(r >= MIN_RATE['camera'], 'depth camera_info rate', f'{r:.1f} Hz on {cfg["depth_info"]}')
    r = rate_hz(b.depth_t)
    check(r >= MIN_RATE['image'], 'depth images arriving', f'{r:.1f} Hz received here on {cfg["depth"]}')
    di = b.depth_info
    if di is not None and ci is not None:
        aligned = (di.width, di.height) == (ci.width, ci.height) and np.allclose(di.k, ci.k, atol=0.5)
        check(aligned, 'depth aligned to colour', 'same size and intrinsics' if aligned else
              'different camera_info: is align_depth enabled?', 'WARN')
    if b.depth_raw is not None:
        dm = deserialize_message(b.depth_raw, Image)
        if check(dm.encoding in ('16UC1', '32FC1', 'mono16'), 'depth encoding', dm.encoding):
            if di is not None:
                check((dm.width, dm.height) == (di.width, di.height), 'depth size matches camera_info',
                      f'{dm.width}x{dm.height} vs {di.width}x{di.height}')
            depth = b.depth_of(dm)
            if depth is not None:
                frac, med = depth_stats(depth, cfg['min_range'], cfg['max_range'])
                check(frac >= 0.2, 'depth coverage', f'{frac * 100:.0f} % of pixels in '
                      f'{cfg["min_range"]}-{cfg["max_range"]} m' + (f', median {med:.2f} m' if med else '')
                      + ('' if frac >= 0.2 else ': lens covered, emitter off, or too close?'))
    if b.color_offsets:
        off = min(b.color_offsets)
        if abs(off) < 0.5:
            lat = float(np.median(b.color_offsets))
            ok = abs(lat - cfg['pipeline_latency']) <= 0.04
            check(ok, 'camera latency', f'{lat * 1000:.0f} ms (perception pipeline_latency_s '
                  f'{cfg["pipeline_latency"]:.2f})' + ('' if ok else f': set pipeline_latency_s to {lat:.2f}'),
                  'WARN')
        else:
            report('INFO', 'camera clock', f'stamps on another clock ({off:+.0f} s, simulation time?): '
                   'the stack maps them by arrival')

    print('\n== gimbal')
    r = rate_hz([a for a, _ in b.gimbal])
    if check(r >= MIN_RATE['gimbal'], 'gimbal attitude rate', f'{r:.1f} Hz'
             + ('' if b.gimbal else ': nothing (MNT_MODE_OUT, gimbal link?)')) and b.gimbal_msg is not None:
        q = [float(v) for v in b.gimbal_msg.q]
        check(abs(np.linalg.norm(q) - 1.0) < 0.01, 'gimbal quaternion', f'|q| {np.linalg.norm(q):.3f}')
        roll, pitch, yaw = quat_euler_deg(q)
        flags = b.gimbal_msg.device_flags
        frame = ('vehicle' if flags & GimbalDeviceAttitudeStatus.DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME else
                 'earth' if flags & GimbalDeviceAttitudeStatus.DEVICE_FLAGS_YAW_IN_EARTH_FRAME else 'unstated')
        report('INFO', 'gimbal attitude', f'roll {roll:.1f} pitch {pitch:.1f} yaw {yaw:.1f} deg, flags say '
               f'{frame} frame (--gimbal tests it)')

    print('\n== stack')
    names = set(b.get_node_names())
    for n in ('mission_manager', 'flight_control_node', 'command_node'):
        check(n in names, f'node {n}', 'up' if n in names else 'missing')
    for n in ('perception_node', 'dashboard_node'):
        check(n in names, f'node {n}', 'up' if n in names else 'missing', 'WARN')
    if b.mission is not None:
        report('INFO', 'mission state', f'{b.mission.state_name}: {b.mission.message}')
    else:
        check(False, 'mission state', 'no /mission/state')
    if 'perception_node' in names:
        r = rate_hz([a for a, _ in b.tracks])
        want = 0.8 * cfg['detect_rate']
        lat = [a - b.info_arrival[s] for a, s in b.tracks if s in b.info_arrival]
        proc = float(np.median(lat)) if lat else None
        if r >= want:
            why = ''
        elif proc is not None and proc > 0.8 / cfg['detect_rate']:
            why = (f': the detector takes {proc * 1000:.0f} ms a frame, too slow for {cfg["detect_rate"]:.0f} Hz '
                   '(GPU in use? TensorRT, or a smaller imgsz)')
        elif not b.tracks:
            why = ': no frames processed, see its log (camera, pose, time sync)'
        else:
            why = ': frames are not reaching it fast enough, or are skipped: see its log'
        check(r >= want, 'perception frame rate', f'{r:.1f} Hz (detect_rate_hz {cfg["detect_rate"]:.0f})' + why)
        if proc is not None:
            report('INFO', 'perception processing', f'{proc * 1000:.0f} ms median from frame to tracks')


# --------------------------------------------------------------- gimbal
def gimbal_checks(b):
    cfg = b.cfg
    print('\n== gimbal, active (moves the gimbal)')
    if b.status is None or b.status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
        check(False, 'gimbal test', 'refused: vehicle armed or status unknown')
        return
    if b.mission is not None and b.mission.state_name != 'IDLE':
        check(False, 'gimbal test', f'refused: mission is {b.mission.state_name}')
        return
    if not b.gimbal:
        check(False, 'gimbal test', 'refused: no gimbal attitude reports')
        return

    b.send(CMD_GIMBAL_CONFIGURE, 1, SRC_COMPONENT, -1, -1)
    frames_by_step = []
    prev = None
    for i, (pitch, hold) in enumerate(SWEEP):
        t_cmd = b.now_s()
        b.gimbal_series = []
        b.spin_for(hold - 1.0, every=lambda p=pitch: b.aim(p))
        b.collect = []                                   # depth in the settled last second
        b.spin_for(1.0, every=lambda p=pitch: b.aim(p))
        frames_by_step.append(b.collect)
        b.collect = None
        if prev is not None:
            t, v = zip(*b.gimbal_series) if b.gimbal_series else ((), ())
            resp = step_response(t, v, t_cmd, prev, pitch)
            ok = resp['t90'] is not None and abs(resp['error']) < 3.0
            t90 = f'{resp["t90"]:.2f} s' if resp['t90'] is not None else 'never'
            err = f'{resp["error"]:+.1f}' if resp['error'] is not None else '?'
            check(ok, f'pitch {prev:.0f} -> {pitch:.0f} deg', f'90 % in {t90}, settled error {err} deg, '
                  f'overshoot {resp["overshoot"] or 0:.1f} deg')
            if ok and looks_commanded(resp):
                report('WARN', '  reported attitude', 'reaches the command at once and exactly: looks like the '
                       'commanded angle, not a measured one (PWM gimbal?)')
        prev = pitch

    # Yaw frame: the gimbal now holds yaw 0 relative to the vehicle.
    if b.lpos_msg is not None and b.gimbal_msg is not None:
        heading = math.degrees(b.lpos_msg.heading)
        gyaw = quat_euler_deg([float(v) for v in b.gimbal_msg.q])[2]
        kind = classify_yaw_frame(heading, gyaw)
        detail = f'heading {heading:.0f}, gimbal yaw {gyaw:.0f} deg: reports in the {kind} frame'
        if kind in ('earth', 'vehicle'):
            want = kind == 'vehicle'
            check(want == cfg['yaw_in_vehicle_frame'], 'gimbal_yaw_in_vehicle_frame', detail + (
                '' if want == cfg['yaw_in_vehicle_frame'] else f': set gimbal_yaw_in_vehicle_frame: '
                f'{str(want).lower()} in the params'))
        elif kind == 'inconclusive':
            report('WARN', 'gimbal_yaw_in_vehicle_frame', detail + ': the drone faces north, turn it ~90 deg '
                   'and rerun')
        else:
            check(False, 'gimbal_yaw_in_vehicle_frame', detail + ': the gimbal is not where it was told')

    # Camera pose chain on a flat surface seen from several pitches.
    if sum(len(f) for f in frames_by_step) < 4:
        check(False, 'pose chain', 'too few depth frames placed (depth topic, camera_info, PX4 time sync?)')
    else:
        r = pose_chain(frames_by_step)
        meds = r['medians'] if r else []
        if r is None or r['kind'] == 'other' or len(meds) < 2:
            seen = f'{r["kind"]}, seen well at {len(meds)} of {len(SWEEP)} pitches' if r else 'no flat surface'
            check(False, 'pose chain', f'{seen}: needs a wall 1-3 m ahead, or the drone 0.6-1 m up over a '
                  'floor, seen within 4 m at two pitches or more', 'WARN')
        else:
            n, d, kind = r['normal'], r['d'], r['kind']
            report('INFO', 'flat surface', f'{kind}, {r["inliers"] * 100:.0f} % of points, seen well at '
                   f'{len(meds)} of {len(SWEEP)} pitches')
            spread = max(meds) - min(meds)
            check(spread <= 0.05, 'pose chain: surface stays put', f'moves {spread * 100:.1f} cm between pitches'
                  + ('' if spread <= 0.05 else ': intrinsics, depth scale or gimbal report wrong'))
            check(r['tilt'] <= 3.0, f'pose chain: {kind} {"level" if kind == "floor" else "plumb"}',
                  f'tilted {r["tilt"]:.1f} deg' + ('' if r['tilt'] <= 3.0 else
                                                   ': gimbal or IMU attitude, or the mount, off'))
            if b.lpos_msg is not None:
                body = np.array([b.lpos_msg.x, b.lpos_msg.y, b.lpos_msg.z])
                report('INFO', f'{kind} from the Pixhawk', f'{abs(float(body @ n + d)):.2f} m: compare with a '
                       'tape measure (depth scale, camera_offset_frd)')

    b.spin_for(1.0, every=lambda: b.aim(PARK_PITCH))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--params', default=None, help='params file (default: follow_bringup config/hw.yaml)')
    ap.add_argument('--secs', type=float, default=10.0, help='listening time for the passive checks')
    ap.add_argument('--indoor', action='store_true', help='no GPS: position checks warn instead of failing')
    ap.add_argument('--gimbal', action='store_true', help='also move the gimbal: response, yaw frame, pose chain')
    args = ap.parse_args()
    if args.params is None:
        from ament_index_python.packages import get_package_share_directory
        args.params = os.path.join(get_package_share_directory('follow_bringup'), 'config', 'hw.yaml')
    cfg = load_params(args.params)
    print(f'params: {args.params}')

    rclpy.init()
    b = Bench(cfg)
    print(f'listening {args.secs:.0f} s ...', flush=True)
    b.spin_for(args.secs)
    passive_checks(b, args)
    if args.gimbal:
        gimbal_checks(b)
    print(f'\n{failures} failure(s)')
    b.destroy_node()
    rclpy.try_shutdown()
    sys.exit(failures)


if __name__ == '__main__':
    main()
