/**
 * @file motion.hpp
 * @brief Pure geometry/motion helpers for the mission manager (no ROS).
 *
 * All vectors are PX4 local NED: x = North, y = East, z = Down, metres.
 * Yaw is NED heading: 0 = North, +pi/2 = East.
 */
#pragma once

#include <algorithm>
#include <cmath>

namespace follow_mission {

struct Vec3 {
  double x{0}, y{0}, z{0};
  Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
  double norm() const { return std::sqrt(x * x + y * y + z * z); }
  double norm_xy() const { return std::hypot(x, y); }
};

inline Vec3 clamp_norm(const Vec3 &v, double max_norm) {
  const double n = v.norm();
  return (n > max_norm && n > 1e-9) ? v * (max_norm / n) : v;
}

inline double wrap_pi(double a) { return std::remainder(a, 2.0 * M_PI); }

/** NED heading from `from` to `to` (horizontal). */
inline double bearing(const Vec3 &from, const Vec3 &to) {
  return std::atan2(to.y - from.y, to.x - from.x);
}

/**
 * Speed- and acceleration-limited reference that chases a goal.
 *
 * Each step the desired velocity is a P-term toward the goal plus the goal's
 * own velocity (feed-forward); its horizontal part is clamped to v_max and
 * its vertical part to v_up (climb) / v_down (descent), matching PX4's
 * MPC_Z_VEL_MAX_UP/DN. The reference velocity moves toward it at most
 * a_max * dt. A leash keeps the reference within `max_lead` of the vehicle so
 * it never runs away while the vehicle lags.
 */
class Reference {
 public:
  Reference(double v_max, double a_max, double kp, double max_lead, double v_up = 3.0,
            double v_down = 1.5)
      : v_max_(v_max), a_max_(a_max), kp_(kp), max_lead_(max_lead), v_up_(v_up), v_down_(v_down) {}

  void reset(const Vec3 &pos, const Vec3 &vel = {}) {
    pos_ = pos;
    vel_ = vel;
  }

  void step(const Vec3 &goal, const Vec3 &goal_vel, const Vec3 &vehicle, double dt) {
    Vec3 v_des = (goal - pos_) * kp_ + goal_vel;
    const double vxy = std::hypot(v_des.x, v_des.y);
    if (vxy > v_max_) {
      v_des.x *= v_max_ / vxy;
      v_des.y *= v_max_ / vxy;
    }
    v_des.z = std::clamp(v_des.z, -v_up_, v_down_);  // NED: climbing is -z
    vel_ = vel_ + clamp_norm(v_des - vel_, a_max_ * dt);
    pos_ = pos_ + vel_ * dt;
    const Vec3 lead = pos_ - vehicle;
    if (lead.norm() > max_lead_) {
      pos_ = vehicle + lead * (max_lead_ / lead.norm());
    }
  }

  void set_v_max(double v) { v_max_ = v; }
  const Vec3 &pos() const { return pos_; }
  const Vec3 &vel() const { return vel_; }

 private:
  double v_max_, a_max_, kp_, max_lead_, v_up_, v_down_;
  Vec3 pos_{}, vel_{};
};

/** Yaw that turns toward `target` at no more than `rate * dt`. */
inline double step_yaw(double current, double target, double rate, double dt) {
  const double err = wrap_pi(target - current);
  const double step = std::clamp(err, -rate * dt, rate * dt);
  return wrap_pi(current + step);
}

/**
 * Leash follow point: `distance` from the target along the current
 * target->vehicle bearing (falls back to `fallback_bearing` when the vehicle is
 * directly overhead), at altitude `alt` (positive up).
 */
inline Vec3 follow_point(const Vec3 &target, const Vec3 &vehicle, double distance, double alt,
                         double fallback_bearing) {
  const Vec3 d = vehicle - target;
  const double b = d.norm_xy() > 0.5 ? std::atan2(d.y, d.x) : fallback_bearing;
  return {target.x + distance * std::cos(b), target.y + distance * std::sin(b), target.z - alt};
}

/**
 * Operator stick (keyboard) input, body frame: forward and right in m/s, up in
 * m/s, yaw_rate in rad/s, positive to the right (clockwise seen from above).
 */
struct Stick {
  double forward{0}, right{0}, up{0}, yaw_rate{0};
  bool active() const { return forward != 0.0 || right != 0.0 || up != 0.0 || yaw_rate != 0.0; }
};

/**
 * NED velocity for a stick input while facing `yaw`. Backward and sideways
 * parts, which a forward-looking camera cannot check, are capped at
 * `blind_speed`; the horizontal total at `max_speed`. Up is NED -z.
 */
inline Vec3 stick_velocity(const Stick &s, double yaw, double max_speed, double blind_speed) {
  double f = std::max(s.forward, -blind_speed);
  double r = std::clamp(s.right, -blind_speed, blind_speed);
  const double n = std::hypot(f, r);
  if (n > max_speed && n > 1e-9) {
    f *= max_speed / n;
    r *= max_speed / n;
  }
  const double c = std::cos(yaw), sn = std::sin(yaw);
  return {f * c - r * sn, f * sn + r * c, -s.up};
}

/** Point on a circle around `center` at `angle` (NED heading from center). */
inline Vec3 orbit_point(const Vec3 &center, double radius, double angle, double alt) {
  return {center.x + radius * std::cos(angle), center.y + radius * std::sin(angle), center.z - alt};
}

/**
 * Archimedean search spiral around `center`: radius grows by `spacing` per
 * turn, angle advances so the along-track speed stays ~`speed`.
 * Returns the new angle for elapsed step dt.
 */
inline double spiral_step(double angle, double r0, double spacing, double speed, double dt) {
  const double r = r0 + spacing * angle / (2.0 * M_PI);
  return angle + speed * dt / std::max(r, 1.0);
}

inline Vec3 spiral_point(const Vec3 &center, double angle, double r0, double spacing, double alt) {
  const double r = r0 + spacing * angle / (2.0 * M_PI);
  return orbit_point(center, r, angle, alt);
}

/**
 * Gimbal pitch (deg, negative down) and body-relative yaw (deg, clamped to
 * +-yaw_limit) that point the camera from `vehicle` with `heading` at `target`.
 */
struct GimbalAngles {
  double pitch_deg;
  double yaw_deg;
};

inline GimbalAngles gimbal_to(const Vec3 &vehicle, double heading, const Vec3 &target,
                              double yaw_limit_deg) {
  const Vec3 d = target - vehicle;
  const double pitch = -std::atan2(d.z, d.norm_xy());  // NED: target below => d.z > 0
  const double rel_yaw = wrap_pi(std::atan2(d.y, d.x) - heading);
  const double lim = yaw_limit_deg * M_PI / 180.0;
  return {pitch * 180.0 / M_PI, std::clamp(rel_yaw, -lim, lim) * 180.0 / M_PI};
}

}  // namespace follow_mission
