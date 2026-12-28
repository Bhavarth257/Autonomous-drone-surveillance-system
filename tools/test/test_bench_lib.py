import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from bench_lib import (camera_points, classify_yaw_frame, decode_depth, depth_stats, fit_plane_ransac,  # noqa: E402
                       looks_commanded, plane_drift, plane_kind, pose_chain, quat_euler_deg, rate_hz, step_response, wrap_deg)

CAM = (931.2, 931.2, 640.0, 360.0)


def yaw_pitch_q(yaw_deg, pitch_deg):
    """Earth-frame attitude: yaw about down, then pitch about the new right axis."""
    y, p = math.radians(yaw_deg) / 2, math.radians(pitch_deg) / 2
    qy = [math.cos(y), 0.0, 0.0, math.sin(y)]
    qp = [math.cos(p), 0.0, math.sin(p), 0.0]
    w1, x1, y1, z1 = qy
    w2, x2, y2, z2 = qp
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


def floor_depth(q_cam, cam_height, shape=(720, 1280), scale=1.0):
    """Depth image of a flat floor `cam_height` below the camera (NaN where it is not seen)."""
    h, w = shape
    vs, us = np.mgrid[0:h, 0:w]
    fx, fy, cx, cy = CAM
    rays = np.stack([np.ones_like(us, float), (us - cx) / fx, (vs - cy) / fy], axis=-1)
    from bench_lib import quat_matrix
    down = rays @ quat_matrix(q_cam).T
    with np.errstate(divide='ignore', invalid='ignore'):
        d = np.where(down[..., 2] > 1e-3, cam_height / down[..., 2], np.nan)
    return (d * scale).astype(np.float32)


# ------------------------------------------------------------------ basics
def test_rate_and_angles():
    assert rate_hz([0.0, 0.1, 0.2, 0.3]) == pytest.approx(10.0)
    assert rate_hz([1.0]) == 0.0
    assert wrap_deg(190.0) == pytest.approx(-170.0)
    r, p, y = quat_euler_deg(yaw_pitch_q(90.0, -30.0))
    assert (r, p, y) == pytest.approx((0.0, -30.0, 90.0), abs=1e-6)


def test_depth_decodes_realsense_millimetres_and_reports_coverage():
    raw = np.array([[1500, 0], [0, 9000]], dtype=np.uint16)
    d = decode_depth(raw.tobytes(), 2, 2, 4, '16UC1')
    assert d[0, 0] == pytest.approx(1.5) and np.isnan(d[0, 1])
    frac, med = depth_stats(d, 0.3, 8.0)
    assert frac == 0.25 and med == pytest.approx(1.5)
    assert decode_depth(raw.tobytes(), 2, 2, 4, 'rgb8') is None
    assert decode_depth(b'\x00', 2, 2, 4, '16UC1') is None  # truncated


# ------------------------------------------------------------- pose chain
def floor_frames(pitches, reported_offset_deg=0.0, scale=1.0, cam=CAM):
    """World points of a floor seen at several gimbal pitches; the reported pitch, depth scale or intrinsics may be off."""
    frames = []
    for p in pitches:
        true_q = yaw_pitch_q(30.0, p)
        depth = floor_depth(true_q, 0.4, scale=scale)
        reported_q = yaw_pitch_q(30.0, p + reported_offset_deg)
        frames.append(camera_points(depth, cam, reported_q, (0.0, 0.0, -0.4), 0.3, 8.0))
    return frames


def test_correct_pose_chain_sees_one_floor_at_every_pitch():
    frames = floor_frames([-30.0, -50.0, -75.0])
    n, d, _ = fit_plane_ransac(np.vstack(frames))
    kind, tilt = plane_kind(n)
    assert kind == 'floor' and tilt < 0.1
    med = plane_drift(frames, n, d)
    assert len(med) == 3 and max(med) - min(med) < 0.01
    # The floor is at z = 0: 0.4 m below a camera at z = -0.4.
    assert abs(d / n[2]) == pytest.approx(0.0, abs=0.01)


def test_constant_gimbal_attitude_error_tilts_the_floor():
    frames = floor_frames([-30.0, -50.0, -75.0], reported_offset_deg=8.0)
    n, _, _ = fit_plane_ransac(np.vstack(frames))
    kind, tilt = plane_kind(n)
    assert kind == 'floor' and tilt == pytest.approx(8.0, abs=0.2)


def test_wrong_intrinsics_make_the_floor_move_between_pitches():
    wrong = (CAM[0], CAM[1] * 0.8, CAM[2], CAM[3])  # fy 20 % off
    frames = floor_frames([-30.0, -50.0, -75.0], cam=wrong)
    n, d, _ = fit_plane_ransac(np.vstack(frames))
    med = plane_drift(frames, n, d)
    kind, tilt = plane_kind(n)
    assert len(med) < 3 or max(med) - min(med) > 0.03 or tilt > 2.0


def test_wall_is_recognised():
    kind, tilt = plane_kind(np.array([0.999, 0.0, 0.0436]))
    assert kind == 'wall' and tilt == pytest.approx(2.5, abs=0.05)


def test_wrong_depth_scale_keeps_a_plane_but_at_the_wrong_height():
    frames = floor_frames([-30.0, -50.0, -75.0], scale=1.25)
    n, d, _ = fit_plane_ransac(np.vstack(frames))
    assert abs(d / n[2]) == pytest.approx(0.1, abs=0.01)  # 0.5 m below the camera, not 0.4


# ------------------------------------------------------------------ gimbal
def test_step_response_of_a_real_gimbal():
    t = np.arange(0.0, 2.0, 0.02)
    v = -10.0 - 35.0 * (1 - np.exp(-t / 0.25)) + 0.3  # first order, 0.3 deg steady error
    r = step_response(t, v, 0.0, -10.0, -45.0)
    assert 0.4 < r['t90'] < 0.7
    assert r['error'] == pytest.approx(0.3, abs=0.05)
    assert not looks_commanded(r)


def test_a_gimbal_that_reports_its_command_is_flagged():
    t = np.arange(0.0, 1.0, 0.02)
    v = np.full_like(t, -45.0)
    assert looks_commanded(step_response(t, v, 0.0, -10.0, -45.0))


def test_step_never_reached():
    t = np.arange(0.0, 1.0, 0.02)
    r = step_response(t, np.full_like(t, -10.0), 0.0, -10.0, -45.0)
    assert r['t90'] is None and r['error'] == pytest.approx(35.0)


@pytest.mark.parametrize('heading, reported, expected', [
    (90.0, 90.0, 'earth'),        # facing east, gimbal straight ahead, reported in earth frame
    (90.0, 0.0, 'vehicle'),       # same, reported relative to the vehicle
    (5.0, 3.0, 'inconclusive'),   # facing north: both readings agree
    (90.0, -60.0, 'unexpected'),  # gimbal not where it was told
    (-170.0, 178.0, 'earth'),     # across +-180
])
def test_yaw_frame(heading, reported, expected):
    assert classify_yaw_frame(heading, reported) == expected


def test_pose_chain_ignores_grazing_floor_far_away():
    # Camera 9 cm above the floor, as on a drone standing on it: only grazing
    # views of the floor are in range. They must not count as a surface seen.
    steps = []
    for p in (-5.0, -20.0):
        q = yaw_pitch_q(0.0, p)
        depth = floor_depth(q, 0.09)
        pts = camera_points(depth, CAM, q, (0.0, 0.0, -0.09), 0.3, 4.0)
        steps.append([(pts, (0.0, 0.0, -0.09))])
    r = pose_chain(steps)
    assert r is None or len(r['medians']) == 0


def test_pose_chain_on_a_raised_drone_over_a_floor():
    steps = []
    for p in (-20.0, -40.0, -65.0):
        q = yaw_pitch_q(30.0, p)
        depth = floor_depth(q, 1.0)
        steps.append([(camera_points(depth, CAM, q, (0.0, 0.0, -1.0), 0.3, 4.0), (0.0, 0.0, -1.0))])
    r = pose_chain(steps)
    assert r['kind'] == 'floor' and r['tilt'] < 0.1
    assert len(r['medians']) == 3 and max(r['medians']) - min(r['medians']) < 0.01
