/**
 * @file camera_model.hpp
 * @brief Camera intrinsics, camera pose from a body or gimbal mount, and the
 *        time alignment needed to place a camera frame in the world (no ROS).
 *
 * Camera frame ("camera FRD"): x along the optical axis, y right in the image,
 * z down in the image. Quaternions are PX4 order [w, x, y, z]; a camera
 * quaternion rotates camera FRD into NED. A level, forward-facing camera on a
 * level vehicle has the vehicle's attitude as its camera quaternion.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <utility>

#include "follow_mission/motion.hpp"

namespace follow_mission {

using Quat = std::array<float, 4>;  // w, x, y, z

/** Pinhole intrinsics in pixels, as in sensor_msgs/CameraInfo K. */
struct Intrinsics {
  int width{0}, height{0};
  double fx{0}, fy{0}, cx{0}, cy{0};

  bool valid() const { return width > 0 && height > 0 && fx > 0 && fy > 0; }

  /** Square pixels, principal point at the image centre. */
  static Intrinsics from_hfov(int width, int height, double hfov_rad) {
    const double f = (width / 2.0) / std::tan(hfov_rad / 2.0);
    return {width, height, f, f, width / 2.0, height / 2.0};
  }
};

/** Rotate v by unit quaternion q. */
inline Vec3 rotate(const Quat &q, const Vec3 &v) {
  const double w = q[0];
  const Vec3 u{q[1], q[2], q[3]};
  const auto cross = [](const Vec3 &a, const Vec3 &b) {
    return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
  };
  // v' = v + 2w(u x v) + 2 u x (u x v)
  const Vec3 t = cross(u, v) * 2.0;
  return v + t * w + cross(u, t);
}

/** Hamilton product a * b: rotate by b first, then by a. */
inline Quat quat_mul(const Quat &a, const Quat &b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

/** Heading (rad, NED) of the x axis of a body with attitude q. */
inline double quat_yaw(const Quat &q) {
  return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
}

inline Quat quat_from_yaw(double yaw) {
  return {float(std::cos(yaw / 2)), 0.f, 0.f, float(std::sin(yaw / 2))};
}

/** Normalised linear interpolation, taking the short way round. */
inline Quat quat_nlerp(const Quat &a, const Quat &b, double s) {
  const double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const double sign = dot < 0 ? -1.0 : 1.0;
  Quat r;
  double n = 0;
  for (int i = 0; i < 4; ++i) {
    r[i] = float((1 - s) * a[i] + s * sign * b[i]);
    n += double(r[i]) * r[i];
  }
  n = std::sqrt(n);
  for (auto &c : r) c = float(c / n);
  return r;
}

/** Where the camera is mounted, and how its attitude is known. */
struct CameraMount {
  /** Body: rigidly fixed, looking along the body x axis (attitude = vehicle).
   *  Gimbal: attitude reported by the gimbal (PX4 gimbal_device_attitude_status). */
  bool on_gimbal{true};
  /** The gimbal reports yaw relative to the vehicle heading instead of in NED
   *  (MAVLink GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME). Roll and pitch are
   *  earth-referenced either way. PX4's simulated gimbal reports NED yaw. */
  bool gimbal_yaw_in_vehicle_frame{false};
  /** Camera origin in the body FRD frame (m). */
  Vec3 offset_frd{0, 0, 0};
};

struct CameraPose {
  Vec3 position;  // NED
  Quat q;         // camera FRD -> NED
};

/** Camera pose from the vehicle state and, on a gimbal, the gimbal attitude. */
inline CameraPose camera_pose(const CameraMount &mount, const Vec3 &vehicle_pos, const Quat &vehicle_q,
                              const Quat &gimbal_q) {
  CameraPose p;
  p.position = vehicle_pos + rotate(vehicle_q, mount.offset_frd);
  if (!mount.on_gimbal) {
    p.q = vehicle_q;
  } else if (mount.gimbal_yaw_in_vehicle_frame) {
    p.q = quat_mul(quat_from_yaw(quat_yaw(vehicle_q)), gimbal_q);
  } else {
    p.q = gimbal_q;
  }
  return p;
}

/**
 * Maps a sensor's header stamps onto the ROS clock.
 *
 * Simulated cameras stamp frames in simulation time, while PX4 data (with
 * UXRCE_DDS_SYNCT=1, the default) and real drivers such as RealSense use the
 * ROS clock. The offset is estimated as the smallest (arrival - stamp) seen
 * over the last `window_s` seconds of arrivals, i.e. the stamp plus the
 * fastest delivery. When that is under `same_clock_s` the stamps are taken as
 * already on the ROS clock and returned unchanged.
 *
 * The window is in time, not samples, so that streams at different rates
 * recover together when a clock jumps: after a simulator stall, or while PX4
 * re-synchronises its clock (which takes PX4 about 10 s), stamps fall behind
 * their arrival; within `window_s` every stream is back on the arrival clock.
 * Stamps that move forward are followed at once.
 */
class StampMapper {
 public:
  explicit StampMapper(double window_s = 1.0, double same_clock_s = 0.5)
      : window_s_(window_s), same_clock_s_(same_clock_s) {}

  /** Stamp of a sample that arrived at `arrival` (ROS clock), on the ROS clock. */
  double to_ros(double stamp, double arrival) {
    offsets_.emplace_back(arrival, arrival - stamp);
    while (offsets_.size() > 1 && offsets_.front().first < arrival - window_s_) offsets_.pop_front();
    double offset = offsets_.front().second;
    for (const auto &o : offsets_) offset = std::min(offset, o.second);
    return std::abs(offset) < same_clock_s_ ? stamp : stamp + offset;
  }

 private:
  double window_s_;
  double same_clock_s_;
  std::deque<std::pair<double, double>> offsets_;  // (arrival, arrival - stamp)
};

/**
 * Recent timestamped samples with interpolation. Outside the stored span the
 * nearest sample is returned (held), never extrapolated.
 */
template <typename T>
class TimedBuffer {
 public:
  explicit TimedBuffer(double span_s = 2.0) : span_s_(span_s) {}

  void add(double t, const T &v) {
    if (!samples_.empty() && t <= samples_.back().first) {
      if (t == samples_.back().first) samples_.back().second = v;
      return;  // out of order: drop
    }
    samples_.emplace_back(t, v);
    while (samples_.size() > 2 && samples_.back().first - samples_.front().first > span_s_) samples_.pop_front();
  }

  bool empty() const { return samples_.empty(); }
  double newest_time() const { return samples_.empty() ? -std::numeric_limits<double>::infinity() : samples_.back().first; }

  /** Value at time t; `lerp(a, b, s)` blends two samples. */
  template <typename Lerp>
  T at(double t, Lerp &&lerp) const {
    if (t <= samples_.front().first) return samples_.front().second;
    if (t >= samples_.back().first) return samples_.back().second;
    const auto hi = std::upper_bound(samples_.begin(), samples_.end(), t,
                                     [](double x, const std::pair<double, T> &s) { return x < s.first; });
    const auto lo = std::prev(hi);
    const double s = (t - lo->first) / (hi->first - lo->first);
    return lerp(lo->second, hi->second, s);
  }

 private:
  double span_s_;
  std::deque<std::pair<double, T>> samples_;
};

inline Vec3 lerp_vec(const Vec3 &a, const Vec3 &b, double s) { return a + (b - a) * s; }

/**
 * Highest speed at which an obstacle first seen at `range` can still be
 * avoided: reaction during `latency`, braking at `accel`, and stopping
 * `margin` short of it (the obstacle's safety inflation).
 * Solves v * latency + v^2 / (2 accel) + margin = range for v.
 */
inline double max_safe_speed(double range, double accel, double margin, double latency) {
  const double room = range - margin;
  if (room <= 0) return 0.0;
  // v^2 / (2a) + latency * v - room = 0
  const double a = 1.0 / (2.0 * accel);
  return (-latency + std::sqrt(latency * latency + 4.0 * a * room)) / (2.0 * a);
}

}  // namespace follow_mission
