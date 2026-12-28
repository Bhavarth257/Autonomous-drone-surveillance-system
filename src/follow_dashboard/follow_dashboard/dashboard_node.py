#!/usr/bin/env python3
"""
dashboard_node.py — localhost command center for the human-follow drone.

  ros2 run follow_dashboard dashboard_node    # then open http://localhost:8080

Python standard library only (no web framework), so it runs unchanged on the
Jetson. Binds to 127.0.0.1 by default: the page flies a drone, and there is
no login.

  GET  /              the page
  GET  /api/map       pad size (and, in simulation, the city_map buildings, not drawn)
  GET  /tiles/z/x/y.jpg   satellite map tile, from the disk cache or downloaded once (tiles.py)
  GET  /api/events    live state, health and the event log, Server-Sent Events, 5 Hz
  GET  /camera.mjpg   camera feed (only encoded while someone is watching)
  POST /api/start     /mission/start
  POST /api/return    /mission/return
  POST /api/land      /mission/land: land where it is
  POST /api/hold?on=1|0               /mission/hold: hold position / carry on
  POST /api/target?id=N               /perception/select_target: follow track N, -1 = by GPS
  POST /api/settings?follow_distance=M&follow_alt=M   mission_manager parameters
  POST /api/obstacles/add?count=N     add random obstacles (simulation only)
  POST /api/obstacles/clear           remove them
  POST /api/tiles/save?radius=M[&lat=..&lon=..]   keep the map around a place (default:
                                      the drone) on disk, for the field without internet
  POST /api/voice     a spoken command: body is 16 kHz mono 16-bit PCM (push-to-talk)
  POST /api/say?text=...              the same, typed
  POST /api/voice/confirm, /api/voice/cancel   answer a command waiting for "confirm"

Voice commands (voice_commands.py) are recognised offline (speech.py, Vosk).
Take off, land and start wait for "confirm"; the rest run at once.
"""
import collections
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Path
from px4_msgs.msg import BatteryStatus, GimbalDeviceAttitudeStatus, VehicleLocalPosition, VehicleStatus
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, NavSatFix
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from follow_msgs.msg import MissionState, TrackArray
from follow_dashboard.speech import SAMPLE_RATE, SpeechRecognizer
from follow_dashboard.tiles import TileCache, parse_tile_path
from follow_dashboard.voice_commands import VOCABULARY, parse
from follow_msgs.srv import ManualCommand, SelectTarget

EVENT_PERIOD_S = 0.2
CAMERA_MAX_FPS = 10.0
JPEG_QUALITY = 70
SERVICE_TIMEOUT_S = 5.0
PX4_ARMED = VehicleStatus.ARMING_STATE_ARMED
MAX_OBSTACLES_PER_CLICK = 10
MAX_BODY_BYTES = 30 * SAMPLE_RATE * 2   # 30 s of speech
CONFIRM_WINDOW_S = 10.0
MANUAL = ManualCommand.Request
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3
RATE_WINDOW_S = 2.0
LOG_SIZE = 300
LOG_NODES = ('mission_manager', 'perception_node', 'control_node', 'command_node')
LOG_REPEAT_S = 10.0          # the same warning again within this is not logged twice
ROS_WARN, ROS_ERROR = 30, 40  # rcl_interfaces/Log levels (bytes constants in Humble)

# Links watched for loss: state key -> (name in the log, seconds of silence that count as lost)
LINKS = {
    'vehicle': ('PX4 link', 1.0),
    'mission': ('mission controller', 1.5),
    'camera': ('camera', 1.5),
    'tracks': ('perception', 2.0),
    'gps': ("person's GPS", 5.0),
}

NAV_STATES = {
    0: 'Manual', 1: 'Altitude', 2: 'Position', 3: 'Mission', 4: 'Hold', 5: 'Return (RTL)',
    6: 'Position slow', 8: 'Altitude cruise', 10: 'Acro', 12: 'Descend', 13: 'Termination',
    14: 'Offboard', 15: 'Stabilized', 17: 'Takeoff', 18: 'Land', 19: 'Follow target',
    20: 'Precision land', 21: 'Orbit',
}

NO_MAP = {'buildings': [], 'pad': {'n': 0.0, 'e': 0.0, 'size': 3.0}, 'origin': None}


def load_map(path):
    """
    Buildings and pad from city_map.yaml, converted from Gazebo ENU to NED.
    An empty path (a real flight with no map) gives just the pad at home.
    """
    if not path:
        return NO_MAP
    with open(path) as f:
        m = yaml.safe_load(f)
    px, py = m['pad']['x'], m['pad']['y']
    buildings = [{'name': b['name'],
                  'n0': b['y'] - py - b['sy'] / 2, 'n1': b['y'] - py + b['sy'] / 2,
                  'e0': b['x'] - px - b['sx'] / 2, 'e1': b['x'] - px + b['sx'] / 2,
                  'h': b['h']} for b in m['buildings']]
    return {'buildings': buildings, 'pad': {'n': 0.0, 'e': 0.0, 'size': m['pad']['size']},
            'origin': {'lat': m['origin']['lat_deg'], 'lon': m['origin']['lon_deg'], 'x': px, 'y': py}}


def gps_to_ned(lat, lon, origin):
    """Flat-earth (north, east) from the pad, in metres; the world is under 1 km."""
    lat0 = math.radians(origin['lat'])
    w = math.sqrt(1.0 - WGS84_E2 * math.sin(lat0) ** 2)
    north = math.radians(lat - origin['lat']) * WGS84_A * (1.0 - WGS84_E2) / w ** 3
    east = math.radians(lon - origin['lon']) * WGS84_A / w * math.cos(lat0)
    return north - origin['y'], east - origin['x']


def ned_to_gps(north, east, origin):
    """Inverse of gps_to_ned: (lat, lon) of a point in the map frame."""
    lat0 = math.radians(origin['lat'])
    w = math.sqrt(1.0 - WGS84_E2 * math.sin(lat0) ** 2)
    north, east = north + origin['y'], east + origin['x']
    lat = origin['lat'] + math.degrees(north * w ** 3 / (WGS84_A * (1.0 - WGS84_E2)))
    lon = origin['lon'] + math.degrees(east * w / (WGS84_A * math.cos(lat0)))
    return lat, lon


def obstacle_count(query):
    """How many obstacles a request asks for: 1 unless told otherwise, and capped."""
    try:
        n = int(parse_qs(query).get('count', ['1'])[0])
    except ValueError:
        return 1
    return min(max(n, 1), MAX_OBSTACLES_PER_CLICK)


def query_number(query, key, kind=float):
    """A finite number from the query string, or None."""
    try:
        v = kind(parse_qs(query)[key][0])
    except (KeyError, IndexError, ValueError):
        return None
    return v if math.isfinite(v) else None


def is_same_origin(origin, host_header):
    """Browsers send Origin on cross-site POSTs: refuse those from other sites."""
    if not origin:
        return True  # curl and friends: not a browser, no ambient access to borrow
    parts = urlsplit(origin)
    return parts.netloc == host_header and parts.hostname in ('localhost', '127.0.0.1', '::1')


def finite(v, digits=None):
    """JSON has no NaN: None instead (the page shows a dash)."""
    if v is None or not math.isfinite(v):
        return None
    return round(float(v), digits) if digits is not None else float(v)


def nav_state_name(n):
    return NAV_STATES.get(n, f'mode {n}')


def quat_pitch_yaw_deg(q):
    """Pitch (down negative) and yaw (from north) of a w, x, y, z quaternion, in degrees."""
    w, x, y, z = q
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    return pitch, yaw


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class RateMeter:
    """Messages per second over the last RATE_WINDOW_S."""

    def __init__(self, window=RATE_WINDOW_S):
        self.window = window
        self.times = collections.deque()

    def tick(self, now):
        self.times.append(now)
        self._trim(now)

    def rate(self, now):
        self._trim(now)
        return len(self.times) / self.window

    def _trim(self, now):
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()


class EventLog:
    """What happened, newest last, numbered so each page fetches only what is new."""

    def __init__(self, size=LOG_SIZE):
        self.entries = collections.deque(maxlen=size)
        self.seq = 0
        self.last_text = {}   # text -> wall time it was last logged
        self.lock = threading.Lock()

    def add(self, level, source, text, now=None, dedupe=False):
        now = time.time() if now is None else now
        with self.lock:
            if dedupe:
                key = (source, re.sub(r'\d+(\.\d+)?', '#', text))  # '1.2 s' and '1.4 s' are the same warning
                if now - self.last_text.get(key, -1e9) < LOG_REPEAT_S:
                    return
                self.last_text[key] = now
            self.seq += 1
            self.entries.append({'seq': self.seq, 't': now, 'level': level, 'source': source, 'text': text})

    def since(self, seq):
        with self.lock:
            return [e for e in self.entries if e['seq'] > seq]


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        p = self.declare_parameter
        self.host = p('host', '127.0.0.1').value
        self.port = p('port', 8080).value
        share = get_package_share_directory('follow_dashboard')
        self.web_dir = os.path.join(share, 'web')
        self.map = load_map(p('city_map', '').value)
        # GPS -> map frame: PX4's local-frame origin once it has one, else the map's.
        self.px4_origin = None
        # Satellite map tiles, kept on disk so the map also works without internet.
        self.tiles = TileCache(p('tile_cache_dir', '~/.cache/follow_dashboard/tiles').value)
        image_topic = p('image_topic', '/perception/debug_image').value
        camera_info_topic = p('camera_info_topic', '/follow/tracking_cam/camera_info').value
        self.gimbal_yaw_in_vehicle_frame = p('gimbal_yaw_in_vehicle_frame', False).value

        self.lock = threading.Lock()
        self.state = {}
        self.times = {}             # state key -> monotonic time last heard
        self.rates = collections.defaultdict(RateMeter)
        self.log = EventLog()
        self.jpeg = None
        self.jpeg_seq = 0
        self.jpeg_cond = threading.Condition()
        self.camera_clients = 0
        self.last_encode = 0.0
        self.heading = 0.0
        self.armed_since = None     # monotonic, while armed
        self.last_flight_s = 0.0
        self.link_up = {}           # LINKS key -> bool, once heard
        self.last_mission = None    # (state, message, paused) last logged
        self.last_lock = None       # (target_id, status) last logged
        self.last_px4 = None        # (armed, nav_state, failsafe) last logged

        qos = qos_profile_sensor_data
        self.create_subscription(MissionState, '/mission/state', self.on_mission, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos, qos)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.on_battery, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos)
        self.create_subscription(GimbalDeviceAttitudeStatus, '/fmu/out/gimbal_device_attitude_status',
                                 self.on_gimbal, qos)
        self.create_subscription(TrackArray, '/perception/tracks', self.on_tracks, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/mission/path', self.on_path, latched)
        self.create_subscription(Image, image_topic, self.on_image, qos)
        self.create_subscription(CameraInfo, camera_info_topic, self.on_camera_info, qos)
        self.create_subscription(NavSatFix, '/target/gps', self.on_gps, 10)
        self.create_subscription(String, '/sim/obstacles', self.on_obstacles, latched)
        self.create_subscription(PoseArray, '/mission/sensed_obstacles', self.on_sensed, 10)
        self.create_subscription(Log, '/rosout', self.on_rosout, 50)

        self.start_cli = self.create_client(Trigger, '/mission/start')
        self.return_cli = self.create_client(Trigger, '/mission/return')
        self.land_cli = self.create_client(Trigger, '/mission/land')
        self.hold_cli = self.create_client(SetBool, '/mission/hold')
        self.target_cli = self.create_client(SelectTarget, '/perception/select_target')
        self.params_cli = self.create_client(SetParametersAtomically, '/mission_manager/set_parameters_atomically')
        self.add_obstacle_cli = self.create_client(Trigger, '/sim/obstacles/add')
        self.clear_obstacles_cli = self.create_client(Trigger, '/sim/obstacles/clear')
        self.manual_cli = self.create_client(ManualCommand, '/mission/manual')

        self.speech = SpeechRecognizer(
            p('voice_model_path', '~/.local/share/vosk/vosk-model-small-en-us-0.15').value, VOCABULARY)
        threading.Thread(target=self.speech.load, daemon=True).start()  # ready before the first word
        self.voice_lock = threading.Lock()
        self.voice_pending = None   # (Command, monotonic expiry) waiting for "confirm"

        self.create_timer(1.0, self.watch_links)
        self.log.add('info', 'dashboard', 'Command center started')

    def _update(self, key, value):
        now = time.monotonic()
        with self.lock:
            self.state[key] = value
            self.times[key] = now
            self.rates[key].tick(now)

    # ------------------------------------------------------------- telemetry
    def on_mission(self, m):
        self._update('mission', {
            'state': m.state_name,
            'message': m.message,
            'target_valid': m.target_valid,
            'target_visual': m.target_visual,
            'target_distance': float(m.target_distance_m),
            'target': [float(m.target_position[0]), float(m.target_position[1])],
            'path_remaining': float(m.path_remaining_m),
            'paused': m.paused,
            'follow_distance': finite(m.follow_distance_m, 1),
            'follow_alt': finite(m.follow_alt_m, 1),
            'depth_ok': m.depth_ok,
            'home': [float(m.home_position[0]), float(m.home_position[1])],
        })
        key = (m.state_name, m.message, m.paused)
        if key != self.last_mission:
            if self.last_mission is None or self.last_mission[0] != m.state_name:
                self.log.add('state', 'mission', f'{m.state_name}: {m.message}')
            elif self.last_mission[1] != m.message:
                self.log.add('info', 'mission', m.message)
            self.last_mission = key

    def on_pos(self, m):
        if m.xy_global:
            self.px4_origin = {'lat': float(m.ref_lat), 'lon': float(m.ref_lon), 'x': 0.0, 'y': 0.0}
        self.heading = float(m.heading)
        self._update('vehicle', {
            'n': float(m.x), 'e': float(m.y), 'alt': float(-m.z),
            'speed': float(np.hypot(m.vx, m.vy)), 'climb': float(-m.vz), 'heading': finite(m.heading),
        })

    def on_battery(self, m):
        if not m.connected:
            return
        self._update('battery', {
            'remaining': finite(m.remaining) if m.remaining >= 0.0 else None,
            'voltage': finite(m.voltage_v, 2) if m.voltage_v > 0.0 else None,
            'current': finite(m.current_a, 1) if m.current_a >= 0.0 else None,
            'time_left': finite(m.time_remaining_s, 0),
            'warning': int(m.warning),
        })

    def on_status(self, m):
        armed = m.arming_state == PX4_ARMED
        now = time.monotonic()
        if armed and self.armed_since is None:
            self.armed_since = now
        elif not armed and self.armed_since is not None:
            self.last_flight_s = now - self.armed_since
            self.armed_since = None
        self._update('px4', {'armed': armed, 'nav_state': int(m.nav_state), 'mode': nav_state_name(m.nav_state),
                             'failsafe': bool(m.failsafe), 'preflight_ok': bool(m.pre_flight_checks_pass)})
        key = (armed, int(m.nav_state), bool(m.failsafe))
        if key != self.last_px4:
            old = self.last_px4
            if old is None or old[0] != armed:
                self.log.add('info', 'PX4', 'Armed' if armed else 'Disarmed')
            if old is None or old[1] != key[1]:
                self.log.add('info', 'PX4', f'Flight mode: {nav_state_name(m.nav_state)}')
            if key[2] and (old is None or not old[2]):
                self.log.add('error', 'PX4', 'Failsafe active')
            self.last_px4 = key

    def on_gimbal(self, m):
        pitch, yaw = quat_pitch_yaw_deg(m.q)
        if not (math.isfinite(pitch) and math.isfinite(yaw)):
            return
        rel = yaw if self.gimbal_yaw_in_vehicle_frame else wrap_deg(yaw - math.degrees(self.heading))
        self._update('gimbal', {'pitch': round(pitch, 1), 'yaw': round(rel, 1)})

    def on_camera_info(self, m):
        self._update('camera', {'width': int(m.width), 'height': int(m.height)})

    def on_tracks(self, m):
        self._update('tracks', {
            'target_id': int(m.target_id),
            'status': m.status,
            'manual': m.status.startswith('operator locked'),
            'people': [{'id': int(t.id), 'n': float(t.position[0]), 'e': float(t.position[1]),
                        'speed': float(np.hypot(t.velocity[0], t.velocity[1])),
                        'gps_score': float(t.gps_score), 'target': bool(t.is_target),
                        'bbox': [float(v) for v in t.bbox]} for t in m.tracks],
        })
        key = (int(m.target_id), m.status)
        if self.last_lock is None or key[0] != self.last_lock[0]:
            if key[0] >= 0:
                self.log.add('good', 'perception', f'Camera lock: {m.status}')
            elif self.last_lock is not None:
                self.log.add('warn', 'perception', f'Camera lock lost: {m.status}')
        self.last_lock = key

    def on_gps(self, m):
        origin = self.px4_origin or self.map['origin']
        if origin is None:
            return  # nowhere to place it until PX4 has a global position
        n, e = gps_to_ned(m.latitude, m.longitude, origin)
        self._update('gps', {'lat': m.latitude, 'lon': m.longitude, 'n': n, 'e': e,
                             'accuracy': math.sqrt(max(m.position_covariance[0], 0.0))})

    def on_obstacles(self, m):
        self._update('obstacles', json.loads(m.data))

    def on_sensed(self, m):
        self._update('sensed', [[p.position.x, p.position.y] for p in m.poses])

    def on_path(self, m):
        self._update('path', [[p.pose.position.x, p.pose.position.y] for p in m.poses])

    def on_rosout(self, m):
        level = m.level if isinstance(m.level, int) else ord(m.level)
        if level < ROS_WARN or m.name not in LOG_NODES:
            return
        self.log.add('error' if level >= ROS_ERROR else 'warn', m.name.replace('_', ' '), m.msg, dedupe=True)

    def on_image(self, m):
        if self.camera_clients <= 0:
            return
        now = time.monotonic()
        if now - self.last_encode < 1.0 / CAMERA_MAX_FPS:
            return
        self.last_encode = now
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
        img = img.reshape(m.height, m.width, 3)
        if m.encoding == 'rgb8':
            img = img[:, :, ::-1]
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            with self.jpeg_cond:
                self.jpeg = buf.tobytes()
                self.jpeg_seq += 1
                self.jpeg_cond.notify_all()

    def watch_links(self):
        """Log each link going quiet and coming back (only once it has been heard)."""
        now = time.monotonic()
        with self.lock:
            ages = {k: now - t for k, t in self.times.items()}
        for key, (name, limit) in LINKS.items():
            name = name[0].upper() + name[1:]
            if key not in ages:
                continue
            up = ages[key] < limit
            was = self.link_up.get(key)
            if was is None:
                self.log.add('good', 'link', f'{name} connected')
            elif was and not up:
                self.log.add('error' if key in ('vehicle', 'mission') else 'warn', 'link', f'{name} lost')
            elif up and not was:
                self.log.add('good', 'link', f'{name} restored')
            self.link_up[key] = up

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            out = dict(self.state)
            out['age'] = {k: round(now - t, 2) for k, t in self.times.items()}
            out['rate'] = {k: round(self.rates[k].rate(now), 1) for k in ('vehicle', 'camera', 'tracks', 'gimbal')}
        flying = self.armed_since is not None
        out['origin'] = ({'lat': self.px4_origin['lat'], 'lon': self.px4_origin['lon']}
                         if self.px4_origin else None)
        out['tiles'] = self.tiles.status()
        out['flight'] = {'armed': flying, 'seconds': round(now - self.armed_since if flying else self.last_flight_s)}
        pending = self.voice_pending
        out['voice'] = {
            'status': self.speech.status,
            'pending': pending[0].describe() if pending and pending[1] > now else None,
            'expires_in': round(pending[1] - now, 1) if pending and pending[1] > now else None,
        }
        return out

    # ----------------------------------------------------------------- voice
    def mission_now(self):
        with self.lock:
            fresh = 'mission' in self.times and time.monotonic() - self.times['mission'] < 1.5
            return self.state.get('mission') if fresh else None

    def manual(self, command, value=0.0, direction=0.0):
        req = ManualCommand.Request(command=command, value=float(value), direction_deg=float(direction))
        res, err = self.call(self.manual_cli, req)
        return (res.success, res.message) if res else (False, err)

    def run_voice(self, cmd):
        """Carry out a parsed command. Returns (ok, message)."""
        a = cmd.action
        m = self.mission_now()
        if a == 'takeoff':
            return self.manual(MANUAL.TAKEOFF, cmd.value)
        if a == 'land':
            return self.trigger(self.land_cli)
        if a == 'start':
            return self.trigger(self.start_cli)
        if a == 'return':
            return self.trigger(self.return_cli)
        if a == 'hold':
            return self.hold(True)
        if a == 'altitude':
            return self.manual(MANUAL.ALTITUDE, cmd.value)
        if a == 'climb':
            return self.manual(MANUAL.CLIMB, cmd.value)
        if a == 'turn':
            return self.manual(MANUAL.TURN, cmd.value)
        if a == 'move':
            return self.manual(MANUAL.MOVE, cmd.value, cmd.direction)
        if a in ('resume', 'follow'):
            if m and m['paused']:
                ok, msg = self.hold(False)
                if not ok or m['state'] != 'MANUAL' or a == 'resume':
                    return ok, msg
            if m and m['state'] == 'MANUAL':
                return self.manual(MANUAL.FOLLOW)
            return False, 'nothing to resume' if a == 'resume' else 'already following, or not flying'
        return False, f'cannot do {a}'

    def voice(self, heard):
        """One utterance, spoken or typed. Returns (ok, message)."""
        if not heard.strip():
            return False, "Didn't catch that: hold the talk key while you speak"
        cmd = parse(heard)
        if cmd is None:
            self.log.add('warn', 'voice', f'"{heard}": not a command')
            return False, f'"{heard}" is not a command'
        now = time.monotonic()
        with self.voice_lock:
            pending = self.voice_pending if self.voice_pending and self.voice_pending[1] > now else None
            self.voice_pending = None
            if cmd.action == 'cancel':
                msg = f'Cancelled: {pending[0].describe()}' if pending else 'Nothing to cancel'
                self.log.add('info', 'voice', msg)
                return True, msg
            if cmd.action == 'confirm':
                if not pending:
                    return False, 'Nothing to confirm'
                cmd = pending[0]
            elif cmd.confirm:
                self.voice_pending = (cmd, now + CONFIRM_WINDOW_S)
                msg = f'Say "confirm" to {cmd.describe()}'
                self.log.add('info', 'voice', f'"{heard}": {msg}')
                return True, msg
        ok, msg = self.run_voice(cmd)
        self.log.add('cmd' if ok else 'error', 'voice', f'"{heard}" → {cmd.describe()}: {msg}')
        return ok, msg

    def voice_route(self, path, query, body):
        """POST /api/voice, /api/say, /api/voice/confirm|cancel. Returns (ok, message, heard)."""
        if path == '/api/voice':
            if len(body) < SAMPLE_RATE // 5:
                return False, 'Too short: hold the talk key while you speak', ''
            try:
                heard = self.speech.recognize(body)
            except RuntimeError as e:
                return False, f'Voice is not available: {e}', ''
            return (*self.voice(heard), heard)
        if path == '/api/say':
            text = (parse_qs(query).get('text') or [''])[0][:200]
            return (*self.voice(text), text)
        if path == '/api/voice/confirm':
            return (*self.voice('confirm'), 'confirm')
        if path == '/api/voice/cancel':
            return (*self.voice('cancel'), 'cancel')
        return None

    # -------------------------------------------------------------- commands
    def call(self, client, request=None, what='Mission controller'):
        """Call a service from an HTTP thread (the main thread spins). Returns the response or an error."""
        if not client.wait_for_service(timeout_sec=1.0):
            return None, f'{what} is not running'
        done = threading.Event()
        future = client.call_async(request if request is not None else client.srv_type.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(SERVICE_TIMEOUT_S):
            return None, f'{what} did not respond'
        return future.result(), ''

    def trigger(self, client, what='Mission controller'):
        res, err = self.call(client, what=what)
        return (res.success, res.message) if res else (False, err)

    def hold(self, on):
        res, err = self.call(self.hold_cli, SetBool.Request(data=on))
        return (res.success, res.message) if res else (False, err)

    def select_target(self, track_id):
        res, err = self.call(self.target_cli, SelectTarget.Request(track_id=track_id), what='Perception')
        return (res.success, res.message) if res else (False, err)

    def set_follow(self, distance, alt):
        params = []
        if distance is not None:
            params.append(Parameter('follow_distance_m', Parameter.Type.DOUBLE, float(distance)).to_parameter_msg())
        if alt is not None:
            params.append(Parameter('follow_alt_m', Parameter.Type.DOUBLE, float(alt)).to_parameter_msg())
        if not params:
            return False, 'Nothing to change'
        res, err = self.call(self.params_cli, SetParametersAtomically.Request(parameters=params))
        if res is None:
            return False, err
        if not res.result.successful:
            return False, res.result.reason or 'Refused'
        parts = ([f'distance {distance:.1f} m'] if distance is not None else []) + \
                ([f'altitude {alt:.1f} m'] if alt is not None else [])
        return True, 'Follow ' + ', '.join(parts)

    def add_obstacles(self, count):
        if not self.add_obstacle_cli.wait_for_service(timeout_sec=1.0):
            return False, 'Obstacles can only be added in simulation'
        added, message = 0, ''
        for _ in range(count):
            ok, message = self.trigger(self.add_obstacle_cli, what='Obstacle service')
            if not ok:
                break
            added += 1
        if added == count:
            return True, message if count == 1 else f'Added {added} obstacles'
        return False, f'Added {added} of {count}: {message}'

    def save_tiles(self, query):
        """Keep the map around lat/lon (or the drone, or home) on disk. Returns (ok, message)."""
        lat, lon = query_number(query, 'lat'), query_number(query, 'lon')
        if lat is None or lon is None:
            if self.px4_origin is None:
                return False, 'No drone position yet: give a latitude and longitude'
            with self.lock:
                v = self.state.get('vehicle')
            lat, lon = ned_to_gps(v['n'], v['e'], self.px4_origin) if v else (
                self.px4_origin['lat'], self.px4_origin['lon'])
        return self.tiles.prefetch(lat, lon, query_number(query, 'radius') or 1000)

    def command(self, path, query):
        """Run one POST command. Returns (ok, message, label for the log or None)."""
        if path == '/api/start':
            return (*self.trigger(self.start_cli), 'Go')
        if path == '/api/return':
            return (*self.trigger(self.return_cli), 'Return home')
        if path == '/api/land':
            return (*self.trigger(self.land_cli), 'Land here')
        if path == '/api/hold':
            on = query_number(query, 'on', int)
            if on not in (0, 1):
                return False, 'on must be 1 or 0', None
            return (*self.hold(bool(on)), 'Hold' if on else 'Resume')
        if path == '/api/target':
            track_id = query_number(query, 'id', int)
            if track_id is None:
                return False, 'id must be a track number, or -1', None
            return (*self.select_target(max(track_id, -1)),
                    'Follow by GPS' if track_id < 0 else f'Follow person #{track_id}')
        if path == '/api/settings':
            return (*self.set_follow(query_number(query, 'follow_distance'), query_number(query, 'follow_alt')),
                    'Follow settings')
        if path == '/api/obstacles/add':
            return (*self.add_obstacles(obstacle_count(query)), None)
        if path == '/api/obstacles/clear':
            return (*self.trigger(self.clear_obstacles_cli, what='Obstacle service'), None)
        if path == '/api/tiles/save':
            return (*self.save_tiles(query), 'Save map')
        return None


class Handler(BaseHTTPRequestHandler):
    node = None
    protocol_version = 'HTTP/1.1'

    def log_message(self, *_):
        pass  # the page polls constantly; keep the ROS log readable

    def _send(self, code, body, ctype, cache='no-store'):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', cache)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj).encode(), 'application/json')

    def do_GET(self):
        path = urlsplit(self.path).path
        if path in ('/', '/index.html'):
            with open(os.path.join(self.node.web_dir, 'index.html'), 'rb') as f:
                self._send(200, f.read(), 'text/html; charset=utf-8')
        elif path == '/api/map':
            self._json(200, self.node.map)
        elif path.startswith('/tiles/'):
            tile = parse_tile_path(path)
            data = self.node.tiles.get(*tile) if tile else None
            if data:
                self._send(200, data, 'image/jpeg', cache='max-age=86400')
            else:
                self._json(404, {'error': 'no tile'})
        elif path == '/api/events':
            self._events()
        elif path == '/camera.mjpg':
            self._camera()
        else:
            self._json(404, {'error': 'not found'})

    def do_POST(self):
        try:
            length = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            length = -1
        if length < 0 or length > MAX_BODY_BYTES:
            self.close_connection = True
            self._json(413, {'ok': False, 'message': 'Request too large'})
            return
        body = self.rfile.read(length) if length else b''
        if not is_same_origin(self.headers.get('Origin'), self.headers.get('Host', '')):
            self._json(403, {'ok': False, 'message': 'Requests from other sites are not allowed'})
            return
        url = urlsplit(self.path)
        voice = self.node.voice_route(url.path, url.query, body)
        if voice is not None:
            ok, msg, heard = voice
            self._json(200, {'ok': ok, 'message': msg, 'heard': heard})
            return
        result = self.node.command(url.path, url.query)
        if result is None:
            self._json(404, {'ok': False, 'message': 'not found'})
            return
        ok, msg, label = result
        if label:
            self.node.log.add('cmd' if ok else 'error', 'operator', f'{label}: {msg}')
        self._json(200, {'ok': ok, 'message': msg})

    def _events(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        seq = 0  # this page has seen no log entries yet
        try:
            while True:
                snap = self.node.snapshot()
                snap['log'] = self.node.log.since(seq)
                if snap['log']:
                    seq = snap['log'][-1]['seq']
                self.wfile.write(b'data: ' + json.dumps(snap).encode() + b'\n\n')
                self.wfile.flush()
                time.sleep(EVENT_PERIOD_S)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _camera(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        node = self.node
        node.camera_clients += 1
        seq = 0  # jpeg_seq starts at 0 with no frame yet
        try:
            while True:
                with node.jpeg_cond:
                    node.jpeg_cond.wait_for(lambda: node.jpeg_seq != seq, timeout=2.0)
                    if node.jpeg_seq == seq:
                        continue  # nothing new; keep waiting
                    seq, jpeg = node.jpeg_seq, node.jpeg
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                 + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            node.camera_clients -= 1


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    rclpy.init()
    node = DashboardNode()
    Handler.node = node
    server = Server((node.host, node.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'dashboard at http://localhost:{node.port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    server.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
