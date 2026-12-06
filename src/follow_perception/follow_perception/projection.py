"""
projection.py — image detections to ground-plane positions.

Frames: camera FRD (x along the optical axis, y right, z down), world NED.
Quaternions are PX4 order [w, x, y, z], body -> NED.
"""
import math

import numpy as np


def rotate(q, v):
    """Rotate vector v by unit quaternion q = [w, x, y, z]."""
    w, x, y, z = q
    u = np.array([x, y, z], dtype=float)
    v = np.asarray(v, dtype=float)
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def quat_mul(a, b):
    """Hamilton product a * b of [w, x, y, z] quaternions: rotate by b, then by a."""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


def quat_yaw(q):
    """NED heading of the x axis of a body with attitude q = [w, x, y, z]."""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw):
    return [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]


def quat_nlerp(a, b, s):
    """Normalised linear interpolation, taking the short way round."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if np.dot(a, b) < 0:
        b = -b
    q = (1.0 - s) * a + s * b
    return list(q / np.linalg.norm(q))


def camera_attitude(gimbal_q, vehicle_q, yaw_in_vehicle_frame=False):
    """
    Camera FRD -> NED attitude from the gimbal's reported attitude. Roll and
    pitch are earth-referenced; yaw is too unless the gimbal reports it
    relative to the vehicle heading (MAVLink YAW_IN_VEHICLE_FRAME).
    """
    if not yaw_in_vehicle_frame:
        return list(gimbal_q)
    return quat_mul(quat_from_yaw(quat_yaw(vehicle_q)), gimbal_q)


def intrinsics(width, height, hfov_rad):
    """(fx, fy, cx, cy) in pixels for a square-pixel pinhole camera."""
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return fx, fx, width / 2.0, height / 2.0


def intrinsics_from_camera_info(k):
    """(fx, fy, cx, cy) from a sensor_msgs/CameraInfo K matrix (row-major 3x3)."""
    return float(k[0]), float(k[4]), float(k[2]), float(k[5])


def pixel_to_ground(u, v, cam, q_cam, cam_pos, ground_z=0.0, max_range=80.0):
    """
    Intersect the ray through pixel (u, v) with the plane z = ground_z.

    cam: (fx, fy, cx, cy); q_cam: camera FRD -> NED; cam_pos: camera position NED.
    Returns (north, east), or None when the ray does not reach the ground
    within max_range (horizontal).
    """
    fx, fy, cx, cy = cam
    d = rotate(q_cam, [1.0, (u - cx) / fx, (v - cy) / fy])
    # Looking at or above the horizon never reaches the ground.
    if d[2] < 0.02:
        return None
    t = (ground_z - cam_pos[2]) / d[2]
    if t <= 0:
        return None
    n, e = cam_pos[0] + t * d[0], cam_pos[1] + t * d[1]
    if math.hypot(n - cam_pos[0], e - cam_pos[1]) > max_range:
        return None
    return n, e


def box_to_ground(box, img_h, cam, q_cam, cam_pos, ground_z=0.0, border_px=4):
    """
    Ground position of a person from their box (x_c, y_c, w, h): the feet are
    the bottom-centre. Boxes cut off by the bottom of the image are rejected,
    since their feet are out of frame.
    """
    x_c, y_c, _, h = box
    bottom = y_c + h / 2.0
    if bottom >= img_h - border_px:
        return None
    return pixel_to_ground(x_c, bottom, cam, q_cam, cam_pos, ground_z)
