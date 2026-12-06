import math

import pytest

from follow_perception.projection import (camera_attitude, intrinsics_from_camera_info, pixel_to_ground,
                                          quat_from_yaw, quat_mul, quat_nlerp, quat_yaw, rotate)
from follow_perception.timing import StampMapper, TimedBuffer, lerp_vec


def yaw_pitch(yaw_deg, pitch_deg):
    p = math.radians(pitch_deg) / 2
    return quat_mul(quat_from_yaw(math.radians(yaw_deg)), [math.cos(p), 0.0, math.sin(p), 0.0])


# ---------------------------------------------------------------- clocks
def test_simulation_stamps_are_moved_onto_the_ros_clock():
    m = StampMapper()
    base = 1.8e9
    m.to_ros(30.0, base + 30.0 + 0.06)
    m.to_ros(30.1, base + 30.1 + 0.02)
    assert m.to_ros(30.2, base + 30.2 + 0.05) == pytest.approx(base + 30.2 + 0.02, abs=1e-6)


def test_px4_clock_lagging_after_a_stall_is_corrected_within_the_window():
    m = StampMapper(window_s=1.0, same_clock_s=0.1)
    t0 = 1.8e9
    for i in range(50):
        assert m.to_ros(t0 + i * 0.02, t0 + i * 0.02 + 0.005) == t0 + i * 0.02
    for i in range(100):  # 0.58 s stall: stamps lag arrival until PX4 re-syncs
        last = m.to_ros(t0 + 1.0 + i * 0.02, t0 + 1.58 + i * 0.02 + 0.005)
    assert last == pytest.approx(t0 + 1.58 + 99 * 0.02, abs=0.01)
    assert m.to_ros(t0 + 3.6, t0 + 3.605) == t0 + 3.6  # re-synced: used at once


def test_ros_clock_stamps_pass_through():
    m = StampMapper()
    t = 1.8e9 + 5.0
    assert m.to_ros(t, t + 0.03) == t


def test_buffer_interpolates_and_holds_at_the_ends():
    b = TimedBuffer()
    b.add(10.0, (0.0, 0.0, 0.0))
    b.add(10.1, (1.0, 2.0, 0.0))
    b.add(10.05, (9.0, 9.0, 9.0))  # out of order: dropped
    assert b.at(10.05, lerp_vec) == pytest.approx([0.5, 1.0, 0.0])
    assert b.at(9.0, lerp_vec) == (0.0, 0.0, 0.0)
    assert b.at(11.0, lerp_vec) == (1.0, 2.0, 0.0)


def test_nlerp_takes_the_short_way_round():
    mid = quat_nlerp(quat_from_yaw(3.0), quat_from_yaw(-3.0), 0.5)
    assert abs(quat_yaw(mid)) == pytest.approx(math.pi, abs=1e-3)


# ---------------------------------------------------------------- gimbal frame
def test_earth_frame_gimbal_ignores_vehicle_heading():
    q = camera_attitude(yaw_pitch(0, -45), quat_from_yaw(math.pi / 2))
    axis = rotate(q, [1, 0, 0])
    assert axis == pytest.approx([math.sqrt(0.5), 0.0, math.sqrt(0.5)], abs=1e-6)


def test_vehicle_frame_gimbal_yaw_adds_the_heading():
    q = camera_attitude(yaw_pitch(0, -45), quat_from_yaw(math.pi / 2), yaw_in_vehicle_frame=True)
    axis = rotate(q, [1, 0, 0])
    assert axis == pytest.approx([0.0, math.sqrt(0.5), math.sqrt(0.5)], abs=1e-6)


# ---------------------------------------------------------------- intrinsics
def test_intrinsics_from_camera_info_k():
    k = [900.0, 0, 640.5, 0, 910.0, 360.5, 0, 0, 1]
    assert intrinsics_from_camera_info(k) == (900.0, 910.0, 640.5, 360.5)


def test_fy_scales_the_vertical_ray():
    # Same pixel, larger fy: the ray is less steep, so it lands further away.
    q = yaw_pitch(0, -30)
    n1, _ = pixel_to_ground(640, 500, (900.0, 900.0, 640.0, 360.0), q, [0, 0, -5])
    n2, _ = pixel_to_ground(640, 500, (900.0, 1100.0, 640.0, 360.0), q, [0, 0, -5])
    assert n2 > n1
