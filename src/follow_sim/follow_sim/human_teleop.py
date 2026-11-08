#!/usr/bin/env python3
"""
human_teleop.py — drive the target human from this terminal.

  ros2 run follow_sim human_teleop

Keys
  w / s     faster / slower forward walk (sticky, 0.5 m/s steps, -1..3 m/s)
  a / d     turn left / right while held
  q / e     side-step left / right while held
  space, x  stop
  Ctrl-C    quit

Publishes geometry_msgs/Twist on /target_human/cmd_vel at 20 Hz
(bridged to Gazebo VelocityControl; body frame, x forward).
"""
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

SPEED_STEP = 0.5
SPEED_MIN, SPEED_MAX = -1.0, 3.0
TURN_RATE = 0.8      # rad/s while a/d held
STRAFE_SPEED = 0.8   # m/s while q/e held
# Held keys arrive as terminal auto-repeat, whose first repeat comes after
# ~250-500 ms; hold the action that long so a press does not stutter.
HOLD_S = 0.55


class HumanTeleop(Node):
    def __init__(self):
        super().__init__('human_teleop')
        self.pub = self.create_publisher(Twist, '/target_human/cmd_vel', 10)
        self.speed = 0.0
        self.turn = 0.0
        self.strafe = 0.0
        self.turn_until = 0.0
        self.strafe_until = 0.0

    def on_key(self, key):
        now = time.monotonic()
        if key == 'w':
            self.speed = min(SPEED_MAX, self.speed + SPEED_STEP)
        elif key == 's':
            self.speed = max(SPEED_MIN, self.speed - SPEED_STEP)
        elif key in ('a', 'd'):
            self.turn = TURN_RATE if key == 'a' else -TURN_RATE
            self.turn_until = now + HOLD_S
        elif key in ('q', 'e'):
            self.strafe = STRAFE_SPEED if key == 'q' else -STRAFE_SPEED
            self.strafe_until = now + HOLD_S
        elif key in (' ', 'x'):
            self.speed = self.turn = self.strafe = 0.0

    def publish(self):
        now = time.monotonic()
        if now > self.turn_until:
            self.turn = 0.0
        if now > self.strafe_until:
            self.strafe = 0.0
        t = Twist()
        t.linear.x = self.speed
        t.linear.y = self.strafe
        t.angular.z = self.turn
        self.pub.publish(t)
        sys.stdout.write(f'\r  speed {self.speed:+.1f} m/s  turn {self.turn:+.1f} rad/s  '
                         f'strafe {self.strafe:+.1f} m/s   ')
        sys.stdout.flush()


def main():
    if not sys.stdin.isatty():
        sys.exit('human_teleop needs an interactive terminal')
    rclpy.init()
    node = HumanTeleop()
    print(__doc__.split('Keys')[1].split('Publishes')[0])
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        next_pub = time.monotonic()
        while rclpy.ok():
            timeout = max(0.0, next_pub - time.monotonic())
            r, _, _ = select.select([sys.stdin], [], [], timeout)
            if r:
                node.on_key(sys.stdin.read(1).lower())
            if time.monotonic() >= next_pub:
                node.publish()
                next_pub += 0.05
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
