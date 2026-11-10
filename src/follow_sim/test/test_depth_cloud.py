import math

import numpy as np
import pytest

from follow_sim.depth_cloud import FRD_TO_FLU, NED_TO_ENU, depth_to_world, quaternion_from_matrix, rotation_matrix

LEVEL_NORTH = [1.0, 0.0, 0.0, 0.0]
LEVEL_EAST = [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]
WALL = np.full((480, 640), 10.0, dtype=np.float32)


def test_wall_ahead_of_a_north_facing_drone_is_to_the_north():
    pts = depth_to_world(WALL, LEVEL_NORTH, (0.0, 0.0, -5.0))
    assert len(pts) > 1000
    assert np.allclose(pts[:, 1], 10.12, atol=1e-3)  # ENU y = north, plus the camera offset


def test_wall_ahead_of_an_east_facing_drone_is_to_the_east():
    pts = depth_to_world(WALL, LEVEL_EAST, (0.0, 0.0, -5.0))
    assert np.allclose(pts[:, 0], 10.12, atol=1e-3)


def test_points_are_placed_relative_to_the_drone():
    pts = depth_to_world(WALL, LEVEL_NORTH, (100.0, 20.0, -5.0))
    assert np.allclose(pts[:, 1], 110.12, atol=1e-3)
    assert 20.0 - 8.0 < pts[:, 0].mean() < 20.0 + 8.0


def test_pixels_below_the_image_centre_are_lower():
    pts = depth_to_world(WALL, LEVEL_NORTH, (0.0, 0.0, -20.0))
    assert pts[:, 2].min() < 20.0 < pts[:, 2].max()


def test_invalid_and_out_of_range_depth_is_dropped():
    depth = np.full((480, 640), np.inf, dtype=np.float32)
    assert len(depth_to_world(depth, LEVEL_NORTH, (0.0, 0.0, -5.0))) == 0
    depth[:] = 19.0
    assert len(depth_to_world(depth, LEVEL_NORTH, (0.0, 0.0, -5.0))) == 0


def test_ground_returns_are_dropped():
    pts = depth_to_world(WALL, LEVEL_NORTH, (0.0, 0.0, -1.0))
    assert pts[:, 2].min() > 0.1


@pytest.mark.parametrize('q', [LEVEL_NORTH, LEVEL_EAST, [0.9238795, 0.0, 0.3826834, 0.0]])
def test_quaternion_round_trip(q):
    r = NED_TO_ENU @ rotation_matrix(q) @ FRD_TO_FLU
    x, y, z, w = quaternion_from_matrix(r)
    assert np.allclose(rotation_matrix([w, x, y, z]), r, atol=1e-6)


def test_north_facing_drone_points_north_in_the_map_frame():
    r = NED_TO_ENU @ rotation_matrix(LEVEL_NORTH) @ FRD_TO_FLU
    assert np.allclose(r @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])  # body forward -> ENU north
    assert np.allclose(r @ [0.0, 0.0, 1.0], [0.0, 0.0, 1.0])  # body up -> ENU up
