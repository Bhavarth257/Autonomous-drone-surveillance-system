#!/usr/bin/env python3
"""
perception_node.py — find the target person with the gimbal camera.

  image -> YOLO people -> ground positions -> multi-person tracker
        -> GPS-matched target lock -> /target/estimate

Until the camera has locked on, /target/estimate carries the phone GPS fix
(source GPS); once locked it carries the camera track (source VISUAL).

Runs inside the follow_perception Python environment (tools/setup_perception.sh).

Subscriptions:
  /follow/tracking_cam/image              sensor_msgs/Image
  /target/gps                             sensor_msgs/NavSatFix
  /fmu/out/vehicle_local_position_v1      px4_msgs/VehicleLocalPosition
  /fmu/out/gimbal_device_attitude_status  px4_msgs/GimbalDeviceAttitudeStatus
Publications:
  /target/estimate                        follow_msgs/TargetState (NED, 20 Hz)
  /perception/tracks                      follow_msgs/TrackArray
  /perception/debug_image                 sensor_msgs/Image (annotated)
"""
import math
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from px4_msgs.msg import GimbalDeviceAttitudeStatus, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, NavSatFix

from follow_msgs.msg import TargetState, Track as TrackMsg, TrackArray
from follow_perception.detector import PersonDetector, appearance
from follow_perception.projection import box_to_ground, intrinsics
from follow_perception.selector import TargetSelector
from follow_perception.tracker import Detection, MultiPersonTracker

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3
CAMERA_BELOW_BODY_M = 0.14   # gimbal camera below the vehicle origin
SYNC_TOLERANCE_S = 0.15
MAX_PREDICT_S = 0.8


def geodetic_to_ned(lat, lon, lat0, lon0):
    """Local tangent plane; error < 1 cm over a 1 km scenario."""
    s = math.sin(math.radians(lat0))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    r_n = WGS84_A / w
    r_m = WGS84_A * (1.0 - WGS84_E2) / w**3
    return (math.radians(lat - lat0) * r_m,
            math.radians(lon - lon0) * r_n * math.cos(math.radians(lat0)))


class TimedBuffer:
    """Recent (time, value) samples; lookup of the sample nearest a time."""

    def __init__(self, maxlen=200):
        self.samples = deque(maxlen=maxlen)

    def add(self, t, value):
        self.samples.append((t, value))

    def nearest(self, t):
        if not self.samples:
            return None
        best = min(self.samples, key=lambda s: abs(s[0] - t))
        # Clocks disagree or data is old: the latest sample is the best guess.
        return best[1] if abs(best[0] - t) <= SYNC_TOLERANCE_S else self.samples[-1][1]


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        p = self.declare_parameter
        model = os.path.expanduser(p('model_path', '~/.venvs/follow_perception/models/yolov8n.pt').value)
        self.detector = PersonDetector(model, p('imgsz', 960).value, p('confidence', 0.35).value)
        self.width = p('image_width', 1280).value
        self.height = p('image_height', 720).value
        self.cam = intrinsics(self.width, self.height, p('hfov_rad', 1.204).value)
        self.publish_debug = p('publish_debug', True).value
        # Image age when it reaches us (render + bridge), for forward prediction
        self.pipeline_latency = p('pipeline_latency_s', 0.06).value

        self.tracker = MultiPersonTracker()
        self.selector = TargetSelector()
        self.latest_image = None
        self.frame_t = None          # image clock (simulation time)
        self.frame_wall = None       # when that frame arrived (monotonic)
        self.pos_buf = TimedBuffer()
        self.gimbal_buf = TimedBuffer()
        self.ref = None              # (lat, lon) of the PX4 local origin
        self.frames = 0
        self.logged_target = -1

        qos = qos_profile_sensor_data
        self.create_subscription(Image, '/follow/tracking_cam/image', self.on_image, qos)
        self.create_subscription(NavSatFix, '/target/gps', self.on_gps, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos, qos)
        self.create_subscription(GimbalDeviceAttitudeStatus, '/fmu/out/gimbal_device_attitude_status',
                                 self.on_gimbal, qos)
        self.est_pub = self.create_publisher(TargetState, '/target/estimate', 10)
        self.tracks_pub = self.create_publisher(TrackArray, '/perception/tracks', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 1)

        self.create_timer(1.0 / p('detect_rate_hz', 12.0).value, self.process_frame)
        self.create_timer(0.05, self.publish_estimate)
        self.get_logger().info(f'perception ready: {model}, imgsz {self.detector.imgsz}, '
                               f'device {self.detector.device}')

    # ---------------------------------------------------------------- inputs
    def on_image(self, m):
        self.latest_image = (m, time.monotonic())

    def on_pos(self, m):
        self.pos_buf.add(m.timestamp_sample * 1e-6, (m.x, m.y, m.z))
        if m.xy_global:
            self.ref = (m.ref_lat, m.ref_lon)

    def on_gimbal(self, m):
        self.gimbal_buf.add(m.timestamp * 1e-6, list(m.q))

    def on_gps(self, m):
        if self.ref is None or self.frame_t is None:
            return
        # Stamped on arrival in the image clock: a real phone shares no clock.
        pos = geodetic_to_ned(m.latitude, m.longitude, *self.ref)
        self.selector.on_gps(self.frame_t, pos, self.tracker)

    # --------------------------------------------------------------- pipeline
    def process_frame(self):
        if self.latest_image is None:
            return
        (m, arrived), self.latest_image = self.latest_image, None
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pos = self.pos_buf.nearest(t)
        q = self.gimbal_buf.nearest(t)
        if pos is None or q is None:
            return

        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3)
        bgr = img[:, :, ::-1].copy() if m.encoding == 'rgb8' else img.copy()
        cam_pos = (pos[0], pos[1], pos[2] + CAMERA_BELOW_BODY_M)

        detections = []
        for box, conf in self.detector.detect(bgr):
            ground = box_to_ground(box, self.height, self.cam, q, cam_pos)
            if ground is None:
                continue
            rng = math.hypot(ground[0] - cam_pos[0], ground[1] - cam_pos[1])
            detections.append(Detection(ground, rng, conf, box, appearance(bgr, box)))

        self.frame_t = t
        self.frame_wall = arrived
        self.tracker.update(detections, t)
        self.selector.after_tracking(self.tracker)
        self.publish_tracks(m.header.stamp)
        self.frames += 1
        if self.publish_debug:
            self.publish_debug_image(bgr, m.header)

    # ---------------------------------------------------------------- outputs
    def publish_estimate(self):
        msg = TargetState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ned_home'
        msg.acceleration = [0.0, 0.0, 0.0]
        msg.track_id = -1

        tr = self.tracker.get(self.selector.target_id) if self.selector.target_id >= 0 else None
        if tr is not None:
            # The track is as old as its last frame: project it to now.
            age = min(time.monotonic() - self.frame_wall + self.pipeline_latency, MAX_PREDICT_S)
            pos = tr.pos + tr.vel * age
            msg.position = [float(pos[0]), float(pos[1]), 0.0]
            msg.velocity = [float(tr.vel[0]), float(tr.vel[1]), 0.0]
            msg.source = TargetState.SOURCE_VISUAL
            msg.track_id = tr.id
        else:
            est = self.selector.gps_estimate(self.frame_t) if self.frame_t is not None else None
            if est is None:
                return  # nothing current: the mission sees the target as stale
            pos, vel = est
            msg.position = [float(pos[0]), float(pos[1]), 0.0]
            msg.velocity = [float(vel[0]), float(vel[1]), 0.0]
            msg.source = TargetState.SOURCE_GPS
        self.est_pub.publish(msg)

    def publish_tracks(self, stamp):
        if self.selector.target_id != self.logged_target:  # every lock change, with its reason
            self.logged_target = self.selector.target_id
            self.get_logger().info(f'target lock: {self.selector.status}')
        msg = TrackArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'ned_home'
        msg.target_id = self.selector.target_id
        msg.status = self.selector.status
        for tr in self.tracker.confirmed():
            t = TrackMsg()
            t.id = tr.id
            t.position = [float(tr.pos[0]), float(tr.pos[1])]
            t.velocity = [float(tr.vel[0]), float(tr.vel[1])]
            t.confidence = float(tr.confidence)
            t.gps_score = float(tr.gps_score) if tr.gps_score is not None else -1.0
            t.bbox = [float(v) for v in tr.box]
            t.is_target = tr.id == self.selector.target_id
            msg.tracks.append(t)
        self.tracks_pub.publish(msg)

    def publish_debug_image(self, bgr, header):
        for tr in self.tracker.confirmed():
            if self.frame_t - tr.last_hit > 0.3:
                continue
            x, y, w, h = tr.box
            is_target = tr.id == self.selector.target_id
            color = (0, 255, 0) if is_target else (0, 165, 255)
            cv2.rectangle(bgr, (int(x - w / 2), int(y - h / 2)), (int(x + w / 2), int(y + h / 2)), color, 2)
            score = f'{tr.gps_score:.1f}' if tr.gps_score is not None else '-'
            label = f'TARGET #{tr.id}' if is_target else f'#{tr.id} gps {score}'
            cv2.putText(bgr, label, (int(x - w / 2), max(int(y - h / 2) - 6, 14)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        cv2.putText(bgr, self.selector.status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        out = Image()
        out.header = header
        out.height, out.width = bgr.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = bgr.tobytes()
        self.debug_pub.publish(out)


def main():
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
