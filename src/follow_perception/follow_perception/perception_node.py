#!/usr/bin/env python3
"""
perception_node.py — find the target person with the gimbal camera.

  image -> YOLO people -> ground positions -> multi-person tracker
        -> GPS-matched target lock -> /target/estimate

Until the camera has locked on, /target/estimate carries the phone GPS fix
(source GPS); once locked it carries the camera track (source VISUAL).

Runs inside the follow_perception Python environment (tools/setup_perception.sh).

The camera is placed where it was when each frame was taken: frame stamps
are mapped onto the ROS clock (simulated cameras stamp in simulation time) and
the drone's position, attitude and gimbal attitude are interpolated to them.

Subscriptions:
  <image_topic>, <camera_info_topic>      sensor_msgs/Image (rgb8/bgr8), CameraInfo
  /target/gps                             sensor_msgs/NavSatFix
  /fmu/out/vehicle_local_position_v1      px4_msgs/VehicleLocalPosition
  /fmu/out/vehicle_attitude               px4_msgs/VehicleAttitude
  /fmu/out/gimbal_device_attitude_status  px4_msgs/GimbalDeviceAttitudeStatus
Publications:
  /target/estimate                        follow_msgs/TargetState (NED, 20 Hz)
  /perception/tracks                      follow_msgs/TrackArray
  /perception/debug_image                 sensor_msgs/Image (annotated)
Services:
  /perception/select_target               follow_msgs/SelectTarget: the operator picks a track
                                          (overrides the GPS match), -1 hands back to the GPS
"""
import array
import math
import os
import time

import cv2
import numpy as np
import rclpy
from px4_msgs.msg import GimbalDeviceAttitudeStatus, VehicleAttitude, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, NavSatFix

from follow_msgs.msg import TargetState, Track as TrackMsg, TrackArray
from follow_msgs.srv import SelectTarget
from follow_perception.detector import PersonDetector, appearance
from follow_perception.projection import (box_to_ground, camera_attitude, intrinsics,
                                          intrinsics_from_camera_info, quat_nlerp, rotate)
from follow_perception.selector import TargetSelector
from follow_perception.timing import StampMapper, TimedBuffer, lerp_vec
from follow_perception.tracker import Detection, MultiPersonTracker

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3
MAX_PREDICT_S = 0.8


def geodetic_to_ned(lat, lon, lat0, lon0):
    """Local tangent plane; error < 1 cm over a 1 km scenario."""
    s = math.sin(math.radians(lat0))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    r_n = WGS84_A / w
    r_m = WGS84_A * (1.0 - WGS84_E2) / w**3
    return (math.radians(lat - lat0) * r_m,
            math.radians(lon - lon0) * r_n * math.cos(math.radians(lat0)))


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        p = self.declare_parameter
        model = os.path.expanduser(p('model_path', '~/.venvs/follow_perception/models/yolov8n.pt').value)
        self.detector = PersonDetector(model, p('imgsz', 960).value, p('confidence', 0.35).value)
        # Intrinsics come from camera_info; these are only used until it arrives.
        self.fallback_hfov = p('hfov_rad', 1.204).value
        self.cam = None
        self.cam_from_info = False
        # Camera origin in the body FRD frame (m), and how the gimbal reports yaw.
        self.camera_offset = list(p('camera_offset_frd', [0.0, 0.0, 0.14]).value)
        self.yaw_in_vehicle_frame = p('gimbal_yaw_in_vehicle_frame', False).value
        self.max_pose_age = p('max_pose_age_s', 0.5).value
        image_topic = p('image_topic', '/follow/tracking_cam/image').value
        info_topic = p('camera_info_topic', '/follow/tracking_cam/camera_info').value
        self.publish_debug = p('publish_debug', True).value
        # Image age when it reaches us (render + bridge), for forward prediction
        self.pipeline_latency = p('pipeline_latency_s', 0.06).value

        self.tracker = MultiPersonTracker()
        self.selector = TargetSelector()
        self.latest_image = None
        self.frame_t = None          # time of the last processed frame (ROS clock)
        self.frame_wall = None       # when that frame arrived (monotonic)
        self.stamps = StampMapper()
        # PX4 stamps: as they are unless they lag their arrival (PX4 re-syncing its clock).
        self.pos_clock, self.att_clock, self.gimbal_clock = (StampMapper(same_clock_s=0.1) for _ in range(3))
        self.pos_buf = TimedBuffer()
        self.att_buf = TimedBuffer()
        self.gimbal_buf = TimedBuffer()
        self.ref = None              # (lat, lon) of the PX4 local origin
        self.frames = 0
        self.logged_target = -1

        qos = qos_profile_sensor_data
        self.create_subscription(Image, image_topic, self.on_image, qos)
        self.create_subscription(CameraInfo, info_topic, self.on_camera_info, qos)
        self.create_subscription(NavSatFix, '/target/gps', self.on_gps, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos, qos)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.on_att, qos)
        self.create_subscription(GimbalDeviceAttitudeStatus, '/fmu/out/gimbal_device_attitude_status',
                                 self.on_gimbal, qos)
        self.est_pub = self.create_publisher(TargetState, '/target/estimate', 10)
        self.tracks_pub = self.create_publisher(TrackArray, '/perception/tracks', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 1)
        self.create_service(SelectTarget, '/perception/select_target', self.on_select_target)

        self.create_timer(1.0 / p('detect_rate_hz', 12.0).value, self.process_frame)
        self.create_timer(0.05, self.publish_estimate)
        self.get_logger().info(f'perception ready: {model}, imgsz {self.detector.imgsz}, '
                               f'device {self.detector.device}')

    # ---------------------------------------------------------------- inputs
    def on_image(self, m):
        self.latest_image = (m, time.monotonic(), self.get_clock().now().nanoseconds * 1e-9)

    def on_camera_info(self, m):
        if m.k[0] <= 0 or m.k[4] <= 0:
            return
        cam = intrinsics_from_camera_info(m.k)
        if not self.cam_from_info:
            self.get_logger().info(f'camera intrinsics from camera_info: {m.width}x{m.height} '
                                   f'fx {cam[0]:.1f} fy {cam[1]:.1f} cx {cam[2]:.1f} cy {cam[3]:.1f}')
        self.cam, self.cam_from_info = cam, True

    def on_select_target(self, req, res):
        """Operator's choice: a track id to follow, or -1 to go back to the GPS match."""
        if req.track_id < 0:
            res.success, res.message = self.selector.release()
        else:
            res.success, res.message = self.selector.select(req.track_id, self.tracker)
        self.get_logger().info(f'select target {req.track_id}: {res.message}')
        return res

    # PX4 stamps are on the ROS clock while UXRCE_DDS_SYNCT=1 (the PX4 default).
    def ros_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pos(self, m):
        if m.xy_valid and m.z_valid:
            self.pos_buf.add(self.pos_clock.to_ros(m.timestamp_sample * 1e-6, self.ros_now()), (m.x, m.y, m.z))
        if m.xy_global:
            self.ref = (m.ref_lat, m.ref_lon)

    def on_att(self, m):
        self.att_buf.add(self.att_clock.to_ros(m.timestamp_sample * 1e-6, self.ros_now()), [float(v) for v in m.q])

    def on_gimbal(self, m):
        self.gimbal_buf.add(self.gimbal_clock.to_ros(m.timestamp * 1e-6, self.ros_now()), [float(v) for v in m.q])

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
        (m, arrived, arrived_ros), self.latest_image = self.latest_image, None
        t = self.stamps.to_ros(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, arrived_ros)
        if self.pos_buf.empty() or self.att_buf.empty() or self.gimbal_buf.empty():
            return
        newest = min(self.pos_buf.newest_time(), self.att_buf.newest_time(), self.gimbal_buf.newest_time())
        if t - newest > self.max_pose_age:
            self.get_logger().warn(f'frame {t - newest:.2f} s newer than the latest pose: skipped '
                                   '(check PX4 time sync)', throttle_duration_sec=5.0)
            return
        pos = self.pos_buf.at(t, lerp_vec)
        q_vehicle = self.att_buf.at(t, quat_nlerp)
        q = camera_attitude(self.gimbal_buf.at(t, quat_nlerp), q_vehicle, self.yaw_in_vehicle_frame)
        offset = rotate(q_vehicle, self.camera_offset)
        cam_pos = (pos[0] + offset[0], pos[1] + offset[1], pos[2] + offset[2])
        if m.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'image encoding {m.encoding}: need rgb8 or bgr8', throttle_duration_sec=5.0)
            return
        if self.cam is None:
            self.cam = intrinsics(m.width, m.height, self.fallback_hfov)
            self.get_logger().warn(f'no camera_info yet: assuming {math.degrees(self.fallback_hfov):.0f} deg '
                                   'horizontal field of view')

        # Rows may be padded beyond width * 3 bytes (m.step).
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
        img = img.reshape(m.height, m.width, 3)
        bgr = img[:, :, ::-1].copy() if m.encoding == 'rgb8' else img.copy()

        detections = []
        for box, conf in self.detector.detect(bgr):
            ground = box_to_ground(box, m.height, self.cam, q, cam_pos)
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
        # array.array, not bytes: ROS 2 Humble's message setter checks a bytes
        # value element by element in Python (~180 ms for this image).
        out.data = array.array('B', bgr.tobytes())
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
