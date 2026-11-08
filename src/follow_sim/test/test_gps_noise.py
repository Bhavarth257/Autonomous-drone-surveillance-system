import math

import pytest
import rclpy
from rclpy.parameter import Parameter

from follow_sim.target_gps_sim import TargetGpsSim


@pytest.fixture
def node():
    rclpy.init()
    n = TargetGpsSim()
    n.set_parameters([Parameter('seed', value=1)])
    n.rng.seed(1)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_noise_statistics(node):
    steps = 36_000  # 10 h at 1 Hz
    sq = []
    jumps = 0
    in_jump = False
    for _ in range(steps):
        de, dn = node.step_noise()
        sq.append(de * de + dn * dn)
        if node.jump_left_s > 0 and not in_jump:
            jumps += 1
        in_jump = node.jump_left_s > 0
    rms = math.sqrt(sum(sq) / steps)
    # ~3 m from bias+white, plus ~3 % of time inside 6-12 m jumps
    assert 2.7 < rms < 4.0, rms
    expected = steps * node.dt / node.jump_interval
    assert 0.7 * expected < jumps < 1.3 * expected, (jumps, expected)


def test_without_jumps_matches_spec(node):
    node.jump_interval = float('inf')
    sq = [sum(c * c for c in node.step_noise()) for _ in range(36_000)]
    rms = math.sqrt(sum(sq) / len(sq))
    target = math.sqrt(2 * (node.bias_sigma ** 2 + node.white_sigma ** 2))  # 3.05 m
    assert abs(rms - target) / target < 0.15, (rms, target)
