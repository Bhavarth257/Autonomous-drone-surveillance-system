/**
 * @file standoff.hpp
 * @brief Map-aware follow / orbit positions.
 */
#pragma once

#include <cmath>

#include "follow_mission/occupancy_map.hpp"

namespace follow_mission {

constexpr double kTargetEyeHeight = 1.5;  // aim point on the person (m above ground)

/**
 * Standoff point `distance` from the target at altitude `alt`, starting at
 * `preferred_bearing` (target -> drone, NED heading) and swinging out in
 * alternating `step` increments until the point is free and the camera has a
 * clear (static-map) line of sight to the person. Returns false if no bearing
 * works; `out` is then the point directly above the target.
 */
inline bool safe_standoff(const OccupancyMap &map, const Vec3 &target, double distance, double alt,
                          double preferred_bearing, double now, Vec3 &out,
                          double step = M_PI / 12) {
  const Vec3 eye{target.x, target.y, target.z - kTargetEyeHeight};
  const int n = int(std::round(M_PI / step));
  for (int k = 0; k <= 2 * n; ++k) {
    const double off = (k % 2 ? 1 : -1) * ((k + 1) / 2) * step;  // 0, +s, -s, +2s, ...
    const double b = preferred_bearing + off;
    const Vec3 p{target.x + distance * std::cos(b), target.y + distance * std::sin(b), target.z - alt};
    if (map.is_free(p, now) && map.line_of_sight(p, eye)) {
      out = p;
      return true;
    }
  }
  out = {target.x, target.y, target.z - alt};
  return false;
}

}  // namespace follow_mission
