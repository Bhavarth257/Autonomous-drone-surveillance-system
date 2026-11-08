#include "follow_mission/depth_mapper.hpp"

#include <cmath>
#include <unordered_set>

namespace follow_mission {

Vec3 rotate(const std::array<float, 4> &q, const Vec3 &v) {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  // v' = v + 2w(u x v) + 2 u x (u x v), u = (x, y, z)
  const Vec3 u{x, y, z};
  const auto cross = [](const Vec3 &a, const Vec3 &b) {
    return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
  };
  const Vec3 t = cross(u, v) * 2.0;
  return v + t * w + cross(u, t);
}

std::vector<Vec3> depth_points(const OccupancyMap &map, const float *depth, const DepthCamera &cam,
                               const std::array<float, 4> &q, const Vec3 &pos, const DepthMapperConfig &cfg) {
  const double fx = (cam.width / 2.0) / std::tan(cam.hfov / 2.0);  // square pixels
  const double cx = cam.width / 2.0, cy = cam.height / 2.0;
  const Vec3 cam_ned = pos + rotate(q, cam.offset_frd);

  std::unordered_set<size_t> seen;  // one hit per cell per frame
  std::vector<Vec3> hits;
  for (int v = cfg.stride / 2; v < cam.height; v += cfg.stride) {
    for (int u = cfg.stride / 2; u < cam.width; u += cfg.stride) {
      const float d = depth[size_t(v) * cam.width + u];
      if (!std::isfinite(d) || d < cfg.min_range || d > cfg.max_range) continue;
      // Gazebo camera (x fwd, y left, z up) -> body FRD (x fwd, y right, z down)
      const Vec3 p_frd{d, (u - cx) * d / fx, (v - cy) * d / fx};
      const Vec3 p = cam_ned + rotate(q, p_frd);
      if (-p.z < cfg.min_alt) continue;
      const GridIndex g = map.index(p);
      // Known buildings are already mapped with their margin; re-inflating
      // their walls would only narrow the streets planned along them.
      if (!map.in_bounds(g) || map.known(g) || !seen.insert(map.flat(g)).second) continue;
      hits.push_back(p);
    }
  }
  return hits;
}

size_t integrate_depth(OccupancyMap &map, const float *depth, const DepthCamera &cam,
                       const std::array<float, 4> &q, const Vec3 &pos, double now,
                       const DepthMapperConfig &cfg) {
  const auto pts = depth_points(map, depth, cam, q, pos, cfg);
  for (const auto &p : pts) map.add_dynamic(p, cfg.inflate, now + cfg.lifetime);
  return pts.size();
}

}  // namespace follow_mission
