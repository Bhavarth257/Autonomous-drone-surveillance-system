import math

import numpy as np
import pytest

from follow_sim.depth_cloud import (FRD_TO_FLU, NED_TO_ENU, camera_pose, decode_depth, depth_to_world,
                                    quaternion_from_matrix, rotation_matrix)

LEVEL_NORTH = [1.0, 0.0, 0.0, 0.0]
LEVEL_EAST = [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]
WALL = np.full((480, 640), 10.0, dtype=np.float32)
CAM = (251.0, 251.0, 320.0, 240.0)  # 640x480, ~104 deg HFOV


def test_wall_ahead_of_a_north_facing_camera_is_to_the_north():
    pts = depth_to_world(WALL, LEVEL_NORTH, (0.0, 0.0, -5.0), CAM)
    assert len(pts) > 1000
    assert np.allclose(pts[:, 1], 10.0, atol=1e-3)  # ENU y = north


def test_wall_ahead_of_an_east_facing_camera_is_to_the_east():
    pts = depth_to_world(WALL, LEVEL_EAST, (0.0, 0.0, -5.0), CAM)
    assert np.allclose(pts[:, 0], 10.0, atol=1e-3)


def test_points_are_placed_relative_to_the_camera():
    pts = depth_to_world(WALL, LEVEL_NORTH, (100.0, 20.0, -5.0), CAM)
    assert np.allclose(pts[:, 1], 110.0, atol=1e-3)
    assert 20.0 - 8.0 < pts[:, 0].mean() < 20.0 + 8.0


def test_pixels_below_the_image_centre_are_lower():
    pts = depth_to_world(WALL, LEVEL_NORTH, (0.0, 0.0, -20.0), CAM)
    assert pts[:, 2].min() < 20.0 < pts[:, 2].max()


def test_invalid_and_out_of_range_depth_is_dropped():
    depth = np.full((480, 640), np.inf, dtype=np.float32)
    assert len(depth_to_world(depth, LEVEL_NORTH, (0.0, 0.0, -5.0), CAM)) == 0
    depth[:] = 12.0
    assert len(depth_to_world(depth, LEVEL_NORTH, (0.0, 0.0, -5.0), CAM, max_range=10.0)) == 0


def test_ground_returns_are_dropped():
    pts = depth_to_world(WALL, LEVEL_NORTH, (0.0, 0.0, -1.0), CAM)
    assert pts[:, 2].min() > 0.1


def test_gimbal_camera_uses_gimbal_attitude_and_body_offset():
    gimbal_east = LEVEL_EAST
    pos, q = camera_pose((10.0, 20.0, -5.0), LEVEL_NORTH, gimbal_east, True, False, (0.0, 0.0, 0.14))
    assert np.allclose(pos, (10.0, 20.0, -4.86))
    assert np.allclose(rotation_matrix(q) @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-6)  # looks east


def test_gimbal_yaw_in_vehicle_frame_adds_the_heading():
    _, q = camera_pose((0.0, 0.0, -5.0), LEVEL_EAST, LEVEL_NORTH, True, True, (0.0, 0.0, 0.0))
    assert np.allclose(rotation_matrix(q) @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-6)


def test_realsense_millimetres_decode_with_zero_as_no_return():
    raw = np.array([[1500, 0], [250, 10000]], dtype=np.uint16)
    depth = decode_depth(raw.tobytes(), 2, 2, 4, '16UC1')
    assert depth[0, 0] == pytest.approx(1.5)
    assert np.isnan(depth[0, 1])
    assert depth[1, 1] == pytest.approx(10.0)
    assert decode_depth(raw.tobytes(), 2, 2, 4, 'rgb8') is None


@pytest.mark.parametrize('q', [LEVEL_NORTH, LEVEL_EAST, [0.9238795, 0.0, 0.3826834, 0.0]])
def test_quaternion_round_trip(q):
    r = NED_TO_ENU @ rotation_matrix(q) @ FRD_TO_FLU
    x, y, z, w = quaternion_from_matrix(r)
    assert np.allclose(rotation_matrix([w, x, y, z]), r, atol=1e-6)


def test_north_facing_drone_points_north_in_the_map_frame():
    r = NED_TO_ENU @ rotation_matrix(LEVEL_NORTH) @ FRD_TO_FLU
    assert np.allclose(r @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])  # body forward -> ENU north
    assert np.allclose(r @ [0.0, 0.0, 1.0], [0.0, 0.0, 1.0])  # body up -> ENU up
