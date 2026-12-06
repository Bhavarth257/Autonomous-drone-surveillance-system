#include "follow_mission/depth_mapper.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_set>
#include <utility>

namespace follow_mission {

std::vector<Vec3> depth_points(const OccupancyMap &map, const float *depth, const Intrinsics &K,
                               const CameraPose &cam, const DepthMapperConfig &cfg) {
  std::unordered_set<size_t> seen;  // one hit per cell per frame
  std::vector<Vec3> hits;
  for (int v = cfg.stride / 2; v < K.height; v += cfg.stride) {
    for (int u = cfg.stride / 2; u < K.width; u += cfg.stride) {
      const float d = depth[size_t(v) * K.width + u];
      if (!std::isfinite(d) || d < cfg.min_range || d > cfg.max_range) continue;
      // Pixel ray in camera FRD (x optical axis, y right, z down), scaled to depth d
      const Vec3 p_cam{d, (u - K.cx) * d / K.fx, (v - K.cy) * d / K.fy};
      const Vec3 p = cam.position + rotate(cam.q, p_cam);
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

bool decode_depth(const uint8_t *data, size_t size, size_t step, int width, int height,
                  const std::string &encoding, bool big_endian, double scale_16u, std::vector<float> &out,
                  std::string &error) {
  const bool f32 = encoding == "32FC1";
  const bool u16 = encoding == "16UC1" || encoding == "mono16";
  if (!f32 && !u16) {
    error = "unsupported depth encoding '" + encoding + "' (need 32FC1 or 16UC1)";
    return false;
  }
  const size_t px = f32 ? 4 : 2;
  if (width <= 0 || height <= 0 || step < size_t(width) * px || size < step * size_t(height)) {
    error = "depth buffer too small for its size";
    return false;
  }
  // Every ROS 2 target here is little-endian; a big-endian image needs a byte swap.
  const bool swap = big_endian;
  out.resize(size_t(width) * height);
  for (int v = 0; v < height; ++v) {
    const uint8_t *row = data + size_t(v) * step;
    float *dst = out.data() + size_t(v) * width;
    for (int u = 0; u < width; ++u) {
      const uint8_t *b = row + size_t(u) * px;
      if (f32) {
        uint8_t raw[4] = {b[0], b[1], b[2], b[3]};
        if (swap) std::swap(raw[0], raw[3]), std::swap(raw[1], raw[2]);
        float d;
        std::memcpy(&d, raw, 4);
        dst[u] = d;
      } else {
        const uint16_t r = swap ? uint16_t(b[0] << 8 | b[1]) : uint16_t(b[1] << 8 | b[0]);
        dst[u] = r == 0 ? std::numeric_limits<float>::quiet_NaN() : float(r * scale_16u);
      }
    }
  }
  return true;
}

size_t integrate_depth(OccupancyMap &map, const float *depth, const Intrinsics &K, const CameraPose &cam,
                       double now, const DepthMapperConfig &cfg) {
  const auto pts = depth_points(map, depth, K, cam, cfg);
  for (const auto &p : pts) map.add_dynamic(p, cfg.inflate, now + cfg.lifetime);
  return pts.size();
}

}  // namespace follow_mission
