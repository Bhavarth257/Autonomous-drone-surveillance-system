#!/usr/bin/env python3
"""
dashboard_node.py — localhost web dashboard for the human-follow drone.

  ros2 run follow_dashboard dashboard_node    # then open http://localhost:8080

Python standard library only (no web framework), so it runs unchanged on the
Jetson. Binds to 127.0.0.1 by default: Go / Return control a drone, and there
is no login.

  GET  /              the page
  GET  /api/map       building footprints (city_map, if given) and pad (NED)
  GET  /api/events    live state, Server-Sent Events, 5 Hz
  GET  /camera.mjpg   camera feed (only encoded while someone is watching)
  POST /api/start     /mission/start
  POST /api/return    /mission/return
  POST /api/obstacles/add?count=N   add random obstacles (simulation only)
  POST /api/obstacles/clear         remove them
"""
import json
import math
import os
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
from px4_msgs.msg import BatteryStatus, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from follow_msgs.msg import MissionState, TrackArray

EVENT_PERIOD_S = 0.2
CAMERA_MAX_FPS = 10.0
JPEG_QUALITY = 70
SERVICE_TIMEOUT_S = 5.0
PX4_ARMED = VehicleStatus.ARMING_STATE_ARMED
LOCAL_HOSTS = ('localhost', '127.0.0.1', '[::1]')
MAX_OBSTACLES_PER_CLICK = 10
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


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


def obstacle_count(query):
    """How many obstacles a request asks for: 1 unless told otherwise, and capped."""
    try:
        n = int(parse_qs(query).get('count', ['1'])[0])
    except ValueError:
        return 1
    return min(max(n, 1), MAX_OBSTACLES_PER_CLICK)


def is_same_origin(origin, host_header):
    """Browsers send Origin on cross-site POSTs: refuse those from other sites."""
    if not origin:
        return True  # curl and friends: not a browser, no ambient access to borrow
    parts = urlsplit(origin)
    return parts.netloc == host_header and parts.hostname in ('localhost', '127.0.0.1', '::1')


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
        image_topic = p('image_topic', '/perception/debug_image').value

        self.lock = threading.Lock()
        self.state = {}
        self.times = {}             # topic name -> monotonic time last heard
        self.jpeg = None
        self.jpeg_seq = 0
        self.jpeg_cond = threading.Condition()
        self.camera_clients = 0
        self.last_encode = 0.0

        qos = qos_profile_sensor_data
        self.create_subscription(MissionState, '/mission/state', self.on_mission, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos, qos)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.on_battery, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos)
        self.create_subscription(TrackArray, '/perception/tracks', self.on_tracks, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/mission/path', self.on_path, latched)
        self.create_subscription(Image, image_topic, self.on_image, qos)
        self.create_subscription(NavSatFix, '/target/gps', self.on_gps, 10)
        self.create_subscription(String, '/sim/obstacles', self.on_obstacles, latched)
        self.create_subscription(PoseArray, '/mission/sensed_obstacles', self.on_sensed, 10)

        self.start_cli = self.create_client(Trigger, '/mission/start')
        self.return_cli = self.create_client(Trigger, '/mission/return')
        self.add_obstacle_cli = self.create_client(Trigger, '/sim/obstacles/add')
        self.clear_obstacles_cli = self.create_client(Trigger, '/sim/obstacles/clear')

    def _update(self, key, value):
        with self.lock:
            self.state[key] = value
            self.times[key] = time.monotonic()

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
        })

    def on_pos(self, m):
        if m.xy_global:
            self.px4_origin = {'lat': float(m.ref_lat), 'lon': float(m.ref_lon), 'x': 0.0, 'y': 0.0}
        self._update('vehicle', {
            'n': float(m.x), 'e': float(m.y), 'alt': float(-m.z),
            'speed': float(np.hypot(m.vx, m.vy)), 'heading': float(m.heading),
        })

    def on_battery(self, m):
        if m.connected and m.remaining >= 0.0:
            self._update('battery', float(m.remaining))

    def on_status(self, m):
        self._update('px4', {'armed': m.arming_state == PX4_ARMED, 'nav_state': int(m.nav_state)})

    def on_tracks(self, m):
        self._update('tracks', {
            'target_id': int(m.target_id),
            'status': m.status,
            'people': [{'id': int(t.id), 'n': float(t.position[0]), 'e': float(t.position[1]),
                        'speed': float(np.hypot(t.velocity[0], t.velocity[1])),
                        'gps_score': float(t.gps_score), 'target': bool(t.is_target)} for t in m.tracks],
        })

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

    def on_image(self, m):
        if self.camera_clients <= 0:
            return
        now = time.monotonic()
        if now - self.last_encode < 1.0 / CAMERA_MAX_FPS:
            return
        self.last_encode = now
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3)
        if m.encoding == 'rgb8':
            img = img[:, :, ::-1]
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            with self.jpeg_cond:
                self.jpeg = buf.tobytes()
                self.jpeg_seq += 1
                self.jpeg_cond.notify_all()

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            out = dict(self.state)
            out['age'] = {k: round(now - t, 2) for k, t in self.times.items()}
        return out

    # -------------------------------------------------------------- commands
    def call(self, client):
        if not client.wait_for_service(timeout_sec=1.0):
            return False, 'Mission controller is not running'
        done = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(SERVICE_TIMEOUT_S):
            return False, 'Mission controller did not respond'
        result = future.result()
        return result.success, result.message

    def add_obstacles(self, count):
        if not self.add_obstacle_cli.wait_for_service(timeout_sec=1.0):
            return False, 'Obstacles can only be added in simulation'
        added, message = 0, ''
        for _ in range(count):
            ok, message = self.call(self.add_obstacle_cli)
            if not ok:
                break
            added += 1
        if added == count:
            return True, message if count == 1 else f'Added {added} obstacles'
        return False, f'Added {added} of {count}: {message}'


class Handler(BaseHTTPRequestHandler):
    node = None
    protocol_version = 'HTTP/1.1'

    def log_message(self, *_):
        pass  # the page polls constantly; keep the ROS log readable

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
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
        elif path == '/api/events':
            self._events()
        elif path == '/camera.mjpg':
            self._camera()
        else:
            self._json(404, {'error': 'not found'})

    def do_POST(self):
        length = int(self.headers.get('Content-Length') or 0)
        if length:
            self.rfile.read(length)
        if not is_same_origin(self.headers.get('Origin'), self.headers.get('Host', '')):
            self._json(403, {'ok': False, 'message': 'Requests from other sites are not allowed'})
            return
        url = urlsplit(self.path)
        path = url.path
        if path == '/api/start':
            ok, msg = self.node.call(self.node.start_cli)
        elif path == '/api/return':
            ok, msg = self.node.call(self.node.return_cli)
        elif path == '/api/obstacles/add':
            ok, msg = self.node.add_obstacles(obstacle_count(url.query))
        elif path == '/api/obstacles/clear':
            ok, msg = self.node.call(self.node.clear_obstacles_cli)
        else:
            self._json(404, {'ok': False, 'message': 'not found'})
            return
        self._json(200, {'ok': ok, 'message': msg})

    def _events(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        try:
            while True:
                self.wfile.write(b'data: ' + json.dumps(self.node.snapshot()).encode() + b'\n\n')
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
