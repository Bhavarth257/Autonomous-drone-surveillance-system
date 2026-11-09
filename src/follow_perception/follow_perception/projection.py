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


def intrinsics(width, height, hfov_rad):
    """Focal length (px) and principal point for a square-pixel pinhole camera."""
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return fx, width / 2.0, height / 2.0


def pixel_to_ground(u, v, cam, q_cam, cam_pos, ground_z=0.0, max_range=80.0):
    """
    Intersect the ray through pixel (u, v) with the plane z = ground_z.

    cam: (fx, cx, cy); q_cam: camera FRD -> NED; cam_pos: camera position NED.
    Returns (north, east), or None when the ray does not reach the ground
    within max_range (horizontal).
    """
    fx, cx, cy = cam
    d = rotate(q_cam, [1.0, (u - cx) / fx, (v - cy) / fx])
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
