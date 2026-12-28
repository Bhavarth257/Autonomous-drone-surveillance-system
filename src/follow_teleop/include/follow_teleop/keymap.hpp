/**
 * @file keymap.hpp
 * @brief Key state to stick command for key_flight (no ROS, no X11).
 */
#pragma once

namespace follow_teleop {

/** Which flying keys are down. */
struct Held {
  bool forward{false}, back{false}, left{false}, right{false};
  bool up{false}, down{false}, turn_left{false}, turn_right{false};
};

/** Body-frame command, ROS convention: x forward, y left, z up (m/s), yaw left (rad/s). */
struct StickCmd {
  double forward{0}, left{0}, up{0}, yaw_left{0};
};

/** Opposite keys cancel; each axis is full speed or nothing, like a stick at its end. */
inline StickCmd stick_from_held(const Held &h, double speed, double climb, double yaw_rate) {
  auto axis = [](bool plus, bool minus) { return double(plus) - double(minus); };
  return {axis(h.forward, h.back) * speed, axis(h.left, h.right) * speed, axis(h.up, h.down) * climb,
          axis(h.turn_left, h.turn_right) * yaw_rate};
}

/** A command that needs the same key twice within `window` seconds (take off, land). */
class DoublePress {
 public:
  explicit DoublePress(double window) : window_(window) {}

  /** True on the second press in time; the first press arms it. */
  bool press(char key, double t) {
    if (key == key_ && t - at_ <= window_) {
      key_ = 0;
      return true;
    }
    key_ = key;
    at_ = t;
    return false;
  }
  /** The key waiting for its second press, or 0. */
  char pending(double t) const { return key_ != 0 && t - at_ <= window_ ? key_ : 0; }
  void clear() { key_ = 0; }

 private:
  double window_;
  char key_{0};
  double at_{0};
};

}  // namespace follow_teleop
