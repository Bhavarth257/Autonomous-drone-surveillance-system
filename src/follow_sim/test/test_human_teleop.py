import time

import pytest
import rclpy

from follow_sim import human_teleop as ht


@pytest.fixture
def node():
    rclpy.init()
    n = ht.HumanTeleop()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_speed_is_sticky_and_clamped(node):
    for _ in range(10):
        node.on_key('w')
    assert node.speed == ht.SPEED_MAX
    for _ in range(20):
        node.on_key('s')
    assert node.speed == ht.SPEED_MIN
    node.on_key(' ')
    assert node.speed == 0.0


def test_turn_released_after_hold(node):
    node.on_key('a')
    assert node.turn == ht.TURN_RATE
    node.publish()
    assert node.turn == ht.TURN_RATE  # still within hold window
    node.turn_until = time.monotonic() - 0.01
    node.publish()
    assert node.turn == 0.0


def test_strafe_direction(node):
    node.on_key('e')
    assert node.strafe == -ht.STRAFE_SPEED
