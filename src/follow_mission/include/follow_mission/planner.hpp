/**
 * @file planner.hpp
 * @brief Minimum-time 3D A* on the occupancy grid, plus path pruning and
 *        a carrot-on-path follower.
 *
 * Edge cost is flight time: max(horizontal / v_xy, climb / v_up or
 * descent / v_down), i.e. the vehicle moves on both axes at once. With PX4's
 * asymmetric limits (up 3, down 1.5 m/s) this decides by itself whether
 * hopping a low building beats going around a tall one.
 */
#pragma once

#include <cstdint>
#include <vector>

#include "follow_mission/occupancy_map.hpp"

namespace follow_mission {

struct PlannerLimits {
  double v_xy{8.0}, v_up{3.0}, v_down{1.5};
};

struct PlanResult {
  bool ok{false};
  std::vector<Vec3> path;  // start ... goal, pruned to line-of-sight legs
  double time_s{0};        // planned flight time along the grid path
  size_t expansions{0};
};

class TimeAStar {
 public:
  TimeAStar(const OccupancyMap &map, PlannerLimits lim, size_t max_expansions = 4'000'000,
            double escape_radius = 4.0);

  /** Plan start -> goal. If the start is itself in occupied space (a margin or
   *  a fresh detection), the path may cross occupied cells within
   *  `escape_radius` of it to get out, and takes the nearest way out. After its
   *  first free cell it never enters occupied cells again. The goal must be
   *  free. Both must be inside the grid. */
  PlanResult plan(const Vec3 &start, const Vec3 &goal, double now);

  /** Flight time of a straight move under the limits. */
  double move_time(const Vec3 &a, const Vec3 &b) const;

 private:
  bool blocked(const GridIndex &g, const Vec3 &start, double now, bool from_occupied) const;
  std::vector<Vec3> prune(const std::vector<Vec3> &cells, double now) const;

  const OccupancyMap &map_;
  PlannerLimits lim_;
  size_t max_expansions_;
  double escape_radius_;
  std::vector<float> g_;
  std::vector<int32_t> parent_;
  std::vector<uint32_t> stamp_;
  std::vector<uint8_t> closed_;
  uint32_t run_{0};
};

/** Pure-pursuit carrot along a polyline. */
class PathFollower {
 public:
  void set(const std::vector<Vec3> &path) {
    path_ = path;
    seg_ = 0;
  }
  bool empty() const { return path_.size() < 2; }
  const std::vector<Vec3> &path() const { return path_; }

  /**
   * Advance along the path from `pos` and return the carrot `lookahead` m
   * ahead, with a feed-forward velocity along the path that tapers to stop
   * at the end (v = min(v_max, sqrt(2 a d_remaining))) and slows for each
   * corner ahead, so that overshoot past it stays near `corner_tol` metres.
   */
  void carrot(const Vec3 &pos, double lookahead, double v_max, double a_brake, Vec3 &goal,
              Vec3 &goal_vel, double corner_tol = 1.0);

  /** Path length from the projection of `pos` to the end. */
  double remaining(const Vec3 &pos) const;

  /** Path from the projection of `pos` onward is free for `horizon` metres
   *  (occupied space within `escape` m of `pos` is allowed, see segment_free). */
  bool ahead_free(const Vec3 &pos, double horizon, const OccupancyMap &map, double now,
                  double escape = 0.0) const;

 private:
  double project(const Vec3 &pos, size_t seg) const;  // 0..1 along segment
  double corner_speed_limit(const Vec3 &pos, double a_brake, double corner_tol) const;
  std::vector<Vec3> path_;
  size_t seg_{0};
};

}  // namespace follow_mission
