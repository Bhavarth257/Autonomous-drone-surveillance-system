"""
bench_lib.py — the analysis behind tools/check_bench.py, free of ROS so it
can be tested on its own (tools/test/test_bench_lib.py).

Frames as in the stack: world NED, camera FRD (x along the optical axis, y
right, z down), quaternions [w, x, y, z].
"""
import math

import numpy as np


# ------------------------------------------------------------------ basics
def rate_hz(times):
    """Messages per second from arrival times; 0 with fewer than two."""
    if len(times) < 2 or times[-1] <= times[0]:
        return 0.0
    return (len(times) - 1) / (times[-1] - times[0])


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def quat_matrix(q):
    """Rotation matrix of a unit quaternion [w, x, y, z]."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_euler_deg(q):
    """(roll, pitch, yaw) in degrees, ZYX order, of [w, x, y, z]."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


# ------------------------------------------------------------------- depth
def decode_depth(data, height, width, step, encoding, big_endian=False, scale_16u=0.001):
    """Depth in metres (float32, NaN = no return), or None for an unknown encoding."""
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    if buf.size < height * step:
        return None
    rows = buf[:height * step].reshape(height, step)
    if encoding == '32FC1':
        d = rows[:, :width * 4].copy().view('>f4' if big_endian else '<f4').reshape(height, width)
        return d.astype(np.float32)
    if encoding in ('16UC1', 'mono16'):
        raw = rows[:, :width * 2].copy().view('>u2' if big_endian else '<u2').reshape(height, width)
        d = raw.astype(np.float32) * scale_16u
        d[raw == 0] = np.nan
        return d
    return None


def depth_stats(depth, min_range, max_range):
    """(fraction of pixels with a usable return, median of those in metres or None)."""
    ok = np.isfinite(depth) & (depth >= min_range) & (depth <= max_range)
    frac = float(ok.mean()) if depth.size else 0.0
    return frac, (float(np.median(depth[ok])) if ok.any() else None)


def camera_points(depth, cam, q_cam, cam_pos, min_range, max_range, stride=16):
    """World points (N x 3, NED) of a depth image; cam = (fx, fy, cx, cy), q_cam camera FRD -> NED."""
    fx, fy, cx, cy = cam
    h, w = depth.shape
    vs, us = np.mgrid[stride // 2:h:stride, stride // 2:w:stride]
    d = depth[vs, us]
    ok = np.isfinite(d) & (d >= min_range) & (d <= max_range)
    d, us, vs = d[ok], us[ok], vs[ok]
    frd = np.stack([d, (us - cx) * d / fx, (vs - cy) * d / fy], axis=1)
    return frd @ quat_matrix(q_cam).T + np.asarray(cam_pos, dtype=float)


# ----------------------------------------------------------------- planes
def fit_plane(points):
    """Least-squares plane: (unit normal, d) with normal . p + d = 0."""
    c = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - c)
    n = vt[-1]
    return n, -float(n @ c)


def fit_plane_ransac(points, tol=0.05, iters=300, seed=0):
    """Dominant plane of a point set: (normal, d, inlier mask), or None with too few points."""
    if len(points) < 3:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        inl = np.abs(points @ n - n @ a) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 3:
        return None
    n, d = fit_plane(points[best])
    return n, d, np.abs(points @ n + d) < tol


def plane_kind(normal, max_tilt=30.0):
    """
    ('floor', tilt) for a plane within max_tilt of level, ('wall', tilt) within
    max_tilt of plumb, else ('other', tilt from level); tilt in degrees. A real
    floor is level and a real wall plumb, so the tilt is the attitude error of
    the camera pose chain (gimbal calibration, mounting, IMU).
    """
    from_level = math.degrees(math.acos(min(1.0, abs(float(normal[2])))))
    if from_level <= max_tilt:
        return 'floor', from_level
    if 90.0 - from_level <= max_tilt:
        return 'wall', 90.0 - from_level
    return 'other', from_level


def plane_drift(frames, normal, d, near=0.3, min_points=50):
    """
    How far each frame's view of one plane sits from it: the median signed
    distance of that frame's points within `near` of the plane. A correct
    camera pose chain keeps it the same in every frame, whatever the camera
    attitude. Returns the per-frame medians (frames with too few points left out).
    """
    medians = []
    for pts in frames:
        if len(pts) == 0:
            continue
        s = pts @ normal + d
        s = s[np.abs(s) < near]
        if len(s) >= min_points:
            medians.append(float(np.median(s)))
    return medians


def pose_chain(steps, tol=0.04, min_incidence_deg=20.0, min_points=100, max_points=30000):
    """
    Check the camera pose chain on one flat surface seen from several gimbal
    pitches. `steps` holds, per pitch, a list of (world points, camera
    position) frames. Points that hit the surface at a grazing angle (under
    `min_incidence_deg`) are left out: there a tenth of a degree is
    centimetres. Returns None without a surface, else {'kind', 'tilt',
    'medians' (per usable pitch), 'normal', 'd', 'inliers' (fraction)}.
    """
    all_pts = [p for frames in steps for p, _ in frames if len(p)]
    if not all_pts:
        return None
    pts = np.vstack(all_pts)
    if len(pts) > max_points:
        pts = pts[np.random.default_rng(0).choice(len(pts), max_points, replace=False)]
    fit = fit_plane_ransac(pts, tol=tol)
    if fit is None:
        return None
    n, d, inl = fit
    sin_min = math.sin(math.radians(min_incidence_deg))
    per_step = []
    for frames in steps:
        good = []
        for p, c in frames:
            if not len(p):
                continue
            rays = p - np.asarray(c, dtype=float)
            sin_inc = np.abs(rays @ n) / np.maximum(np.linalg.norm(rays, axis=1), 1e-9)
            good.append(p[sin_inc >= sin_min])
        per_step.append(np.vstack(good) if good else np.empty((0, 3)))
    kind, tilt = plane_kind(n)
    return {'kind': kind, 'tilt': tilt, 'medians': plane_drift(per_step, n, d, near=0.3, min_points=min_points),
            'normal': n, 'd': d, 'inliers': float(inl.mean())}


# ------------------------------------------------------------------ gimbal
def step_response(times, values, t_cmd, start, target):
    """
    Response of a measured angle to a step command at t_cmd from `start` to
    `target` (degrees): {'t90': s to 90 % of the step or None, 'error': final
    error (mean of the last 0.3 s), 'overshoot': degrees beyond the target}.
    """
    t = np.asarray(times, dtype=float)
    v = np.asarray(values, dtype=float)
    after = t >= t_cmd
    t, v = t[after], v[after]
    if len(t) == 0:
        return {'t90': None, 'error': None, 'overshoot': None}
    step = target - start
    progress = (v - start) / step if abs(step) > 1e-6 else np.ones_like(v)
    reached = np.nonzero(progress >= 0.9)[0]
    t90 = float(t[reached[0]] - t_cmd) if len(reached) else None
    tail = v[t >= t[-1] - 0.3]
    overshoot = max(0.0, float(np.max((v - target) * np.sign(step)))) if abs(step) > 1e-6 else 0.0
    return {'t90': t90, 'error': float(np.mean(tail) - target), 'overshoot': overshoot}


def looks_commanded(resp, t90_max=0.05, error_max=0.05):
    """
    A gimbal that reports its commanded angle instead of measuring it reaches
    the target at once and exactly. A real gimbal takes time and settles with
    some error.
    """
    return resp['t90'] is not None and resp['t90'] <= t90_max and abs(resp['error']) <= error_max


def classify_yaw_frame(vehicle_heading_deg, gimbal_yaw_deg, commanded_rel_yaw_deg=0.0, tol=15.0):
    """
    Which frame the gimbal reports its yaw in, from one reading taken while it
    holds `commanded_rel_yaw_deg` relative to the vehicle (follow mode).
    Earth frame: reported = heading + commanded. Vehicle frame: reported =
    commanded. Returns 'earth', 'vehicle', 'inconclusive' (heading too close to
    north to tell them apart) or 'unexpected' (neither: the gimbal is not where
    it was told).
    """
    earth = abs(wrap_deg(gimbal_yaw_deg - vehicle_heading_deg - commanded_rel_yaw_deg)) < tol
    vehicle = abs(wrap_deg(gimbal_yaw_deg - commanded_rel_yaw_deg)) < tol
    if earth and vehicle:
        return 'inconclusive'
    if earth:
        return 'earth'
    if vehicle:
        return 'vehicle'
    return 'unexpected'


def suggest_latency(arrival_minus_stamp):
    """Camera-to-ROS latency (median of arrival - stamp) for stamps already on the ROS clock."""
    vals = [v for v in arrival_minus_stamp if math.isfinite(v)]
    return float(np.median(vals)) if vals else None
