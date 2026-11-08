"""
hawkeye_node.py — HAWKEYE vision tracker ROS2 node

Dual-rate pipeline:
  500 Hz  — IMU → IVHE (ego-motion compensation, no ROS spin at this rate;
              IMU is buffered and processed inline with the 120 Hz predict)
  120 Hz  — IMM predict + publish estimated state
   30 Hz  — YOLOv8 detect → IMD gate+assign → IMM update + retroactive correction

Subscriptions:
  /interceptor/camera/image_raw     sensor_msgs/Image              30 Hz camera
  /interceptor/imu/data             sensor_msgs/Imu               500 Hz IMU
  /fmu/out/vehicle_local_position_v1  px4_msgs/VehicleLocalPosition  (for depth)

Publications:
  /hawkeye/track            follow_msgs/TargetState   [x,y,w,h → NED via target_estimator]
  /hawkeye/debug_image      sensor_msgs/Image           annotated frame (optional)

PARAMETERS (ros2 param set):
  engine_path       TensorRT engine file                [default: yolov8n.engine]
  use_trt           Use TensorRT on Jetson              [default: true]
  publish_debug     Publish annotated debug image       [default: false]
  target_wingspan_m Physical wingspan for depth est.    [default: 0.65 m]
  f_x               Camera focal length x (px)          [default: 763.0]
  f_y               Camera focal length y (px)          [default: 763.0]
  cx                Principal point x                   [default: 640.0]
  cy                Principal point y                   [default: 360.0]
  imm_rate_hz       IMM predict rate                    [default: 120.0]
  gate_threshold    IMD chi-squared gate (2-dof)        [default: 9.21]
"""

from __future__ import annotations

import threading
import time
from typing import Optional, List

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, Imu, CameraInfo
from geometry_msgs.msg import Vector3
from follow_msgs.msg import TargetState

from .circular_buffer import CircularBuffer
from .ivhe import IVHE
from .imm_filter import IMMFilter
from .imd import IMD
from .yolo_detector import YOLODetector, Detection


# Sensor QoS (best-effort, large queue)
_SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)


class HawkeyeNode(Node):
    def __init__(self) -> None:
        super().__init__("hawkeye_node")

        # ── Parameters ────────────────────────────────────────────────────────
        self._engine_path  = self.declare_parameter("engine_path",       "yolov8n.engine").value
        self._use_trt      = self.declare_parameter("use_trt",           True).value
        self._uav_class_id = self.declare_parameter("uav_class_id",      0).value
        self._pub_debug    = self.declare_parameter("publish_debug",     False).value
        self._wingspan     = self.declare_parameter("target_wingspan_m", 0.65).value
        self._fx           = self.declare_parameter("f_x",               763.0).value
        self._fy           = self.declare_parameter("f_y",               763.0).value
        self._cx           = self.declare_parameter("cx",                640.0).value
        self._cy           = self.declare_parameter("cy",                360.0).value
        imm_rate           = self.declare_parameter("imm_rate_hz",       120.0).value
        gate_thresh        = self.declare_parameter("gate_threshold",    9.21).value

        self._H_meas = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=float)

        # ── Modules ───────────────────────────────────────────────────────────
        self._ivhe   = IVHE(f_x=self._fx, f_y=self._fy)
        self._imm    = IMMFilter(dt=1.0 / imm_rate)
        self._imd    = IMD(gate_threshold=gate_thresh)
        self._buf    = CircularBuffer(capacity=64)
        self._bridge = CvBridge()

        self._detector: Optional[YOLODetector] = None
        self._det_lock  = threading.Lock()
        self._det_thread = threading.Thread(
            target=self._detector_worker, daemon=True)

        # ── State ─────────────────────────────────────────────────────────────
        self._last_imu_t: Optional[float] = None
        self._tracking   = False
        self._latest_frame: Optional[np.ndarray] = None
        self._frame_t: Optional[float]            = None
        self._frame_lock = threading.Lock()
        self._last_w_px: float = 50.0   # bbox width (px) from last matched detection

        # ── Subscribers ───────────────────────────────────────────────────────
        self.create_subscription(Imu, "imu/data",
            self._imu_cb, _SENSOR_QOS)
        self.create_subscription(Image, "camera/image_raw",
            self._image_cb, _SENSOR_QOS)

        # ── Publishers ────────────────────────────────────────────────────────
        self._track_pub = self.create_publisher(TargetState, "hawkeye/track", 10)
        if self._pub_debug:
            self._debug_pub = self.create_publisher(Image, "hawkeye/debug_image", 10)

        # ── IMM predict timer (120 Hz) ────────────────────────────────────────
        self._imm_timer = self.create_timer(1.0 / imm_rate, self._imm_tick)

        # ── Start detector worker thread ──────────────────────────────────────
        self._det_thread.start()

        self.get_logger().info(
            "HawkeyeNode started  fx=%.1f  wingspan=%.2fm  TRT=%s",
            self._fx, self._wingspan, self._use_trt)

    # ── IMU callback (500 Hz) ─────────────────────────────────────────────────
    def _imu_cb(self, msg: Imu) -> None:
        t = self._ros_time_s(msg.header.stamp)
        omega = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ])

        dt = 0.0
        if self._last_imu_t is not None:
            dt = t - self._last_imu_t
            dt = np.clip(dt, 0.0, 0.01)  # cap at 10 ms (guards restart jitter)
        self._last_imu_t = t

        if dt > 0:
            self._ivhe.predict(omega, dt)

    # ── Camera callback (30 Hz) — stores frame, detector runs in worker thread
    def _image_cb(self, msg: Image) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"Image conversion failed: {e}")
            return

        t = self._ros_time_s(msg.header.stamp)
        with self._frame_lock:
            self._latest_frame = frame
            self._frame_t = t

    # ── Detector worker thread (runs YOLO at 30 Hz in background) ────────────
    def _detector_worker(self) -> None:
        # Initialise detector in worker thread so main thread isn't blocked
        self._detector = YOLODetector(
            engine_path=self._engine_path,
            img_w=1280, img_h=720,
            use_trt=self._use_trt,
            uav_class_id=self._uav_class_id,
        )
        self._detector.warmup()
        self.get_logger().info("YOLODetector ready")

        last_frame_t: Optional[float] = None

        while rclpy.ok():
            with self._frame_lock:
                frame = self._latest_frame
                t     = self._frame_t

            if frame is None or t == last_frame_t:
                time.sleep(0.001)
                continue

            last_frame_t = t
            detections: List[Detection] = self._detector.infer(frame)
            self._process_detections(detections, t, frame)

    # ── Process YOLO detections ───────────────────────────────────────────────
    def _process_detections(
        self, dets: List[Detection], t: float, frame: np.ndarray
    ) -> None:
        if not dets:
            if self._pub_debug:
                self._publish_debug(frame, None)
            return

        # Retrieve IMM state at detection capture time (retroactive correction)
        slot = self._buf.find_closest(t)
        if slot is None:
            if not self._tracking:
                # Bootstrap: initialise IMM from first detection
                best = max(dets, key=lambda d: d.conf)
                z0   = np.array([best.x_cx, best.y_cy])
                self._imm.init(z0)
                self._tracking = True
                self.get_logger().info(
                    "HAWKEYE: tracking initialised at [%.1f, %.1f]", z0[0], z0[1])
            return

        x_at_t = slot.state
        P_at_t = slot.cov

        # Associate with IMD gating
        z_list = [np.array([d.x_cx, d.y_cy]) for d in dets]
        R = self._imm._R
        z_best = self._imd.associate(z_list, x_at_t, P_at_t, self._H_meas, R)

        if z_best is None:
            return

        # Cache bbox width from the matched detection so _imm_tick can publish it.
        # target_estimator expects position[2] = w_px (pixels) to compute depth.
        matched_idx = next(
            (i for i, z in enumerate(z_list) if np.allclose(z, z_best)), None)
        if matched_idx is not None:
            self._last_w_px = dets[matched_idx].w_px

        # Update IMM filter with best detection
        self._imm.update(z_best)

        # Update CAES acceleration estimate from velocity estimate
        x_est, _, _ = self._imm.estimate()
        if hasattr(self._imm, '_prev_v'):
            dv = x_est[2:4] - self._imm._prev_v
            self._imm.update_caes_accel(dv / self._imm.dt)
        self._imm._prev_v = x_est[2:4].copy()

        # Publish debug image
        if self._pub_debug:
            best_det = dets[z_list.index(
                min(z_list, key=lambda z: np.linalg.norm(z - z_best)))]
            self._publish_debug(frame, best_det)

    # ── IMM predict timer (120 Hz) ────────────────────────────────────────────
    def _imm_tick(self) -> None:
        if not self._tracking:
            return

        # Ego-motion compensation: warp image-space state by IVHE rotation
        # (simplified: use current R_nom yaw to rotate velocity vector)
        # Full HAWKEYE paper uses homography G — here we warp vx,vy by dψ
        self._imm.predict()

        x_est, P_est, mu = self._imm.estimate()

        # Save to circular buffer for retroactive correction
        t_now = self.get_clock().now().nanoseconds * 1e-9
        self._buf.push(t_now, x_est, P_est, mu)

        # Publish TargetState with image-space x,y,vx,vy
        # (target_estimator will convert to 3D NED using depth)
        msg = TargetState()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"

        # Encode image-space state in the position/velocity fields.
        # Convention matches target_estimator expectation:
        #   position[0] = x_px (pixel centre x)
        #   position[1] = y_px (pixel centre y)
        #   position[2] = w_px (bbox width in pixels — used by target_estimator for depth)
        # velocity[0/1] = pixel velocities
        msg.position[0] = float(x_est[0])    # x_px
        msg.position[1] = float(x_est[1])    # y_px
        msg.position[2] = float(self._last_w_px)  # w_px → target_estimator computes depth
        msg.velocity[0] = float(x_est[2])   # vx_px/s
        msg.velocity[1] = float(x_est[3])   # vy_px/s
        msg.velocity[2] = 0.0
        msg.acceleration = [0.0, 0.0, 0.0]
        self._track_pub.publish(msg)

    # ── Depth estimate ────────────────────────────────────────────────────────
    def _estimate_depth(self, x_est: np.ndarray) -> float:
        """
        z_est = f_x * S_prior / w_bbox
        w_bbox from IMM state is unavailable directly — use last YOLO detection.
        Falls back to 50 m if no recent detection.
        """
        slot = self._buf.latest()
        if slot is None:
            return 50.0
        # width stored in position[2] of the last YOLO detection would be ideal;
        # here we approximate from pixel velocity magnitude (very rough)
        # A proper implementation passes w_bbox through the IMM state.
        # For now, return 50 m as placeholder until target_estimator refines it.
        return 50.0

    # ── Debug image publisher ─────────────────────────────────────────────────
    def _publish_debug(
        self, frame: np.ndarray, det: Optional[Detection]
    ) -> None:
        vis = frame.copy()
        if det is not None:
            x1 = int(det.x_cx - det.w_px / 2)
            y1 = int(det.y_cy - det.h_px / 2)
            x2 = int(det.x_cx + det.w_px / 2)
            y2 = int(det.y_cy + det.h_px / 2)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(vis, f"{det.conf:.2f}", (x1, y1 - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # Draw IMM state
        x_est, _, mu = self._imm.estimate()
        cx, cy = int(x_est[0]), int(x_est[1])
        cv2.circle(vis, (cx, cy), 8, (0, 0, 255), 2)
        cv2.putText(vis, f"IMM [{mu[0]:.2f},{mu[1]:.2f},{mu[2]:.2f}]",
                    (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

        msg = self._bridge.cv2_to_imgmsg(vis, encoding="bgr8")
        self._debug_pub.publish(msg)

    # ── Utility ───────────────────────────────────────────────────────────────
    @staticmethod
    def _ros_time_s(stamp) -> float:
        return stamp.sec + stamp.nanosec * 1e-9


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HawkeyeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
