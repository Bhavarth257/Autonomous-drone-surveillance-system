/**
 * @file depth_mapper.hpp
 * @brief Project a depth image into the occupancy map's dynamic layer.
 */
#pragma once

#include <array>
#include <vector>

#include "follow_mission/occupancy_map.hpp"

namespace follow_mission {

struct DepthCamera {
  int width{640}, height{480};
  double hfov{1.274};              // rad
  Vec3 offset_frd{0.12, 0, 0.06};  // camera origin in the body FRD frame (m)
};

struct DepthMapperConfig {
  int stride{8};             // use every Nth pixel in u and v
  double min_range{0.3};     // m
  double max_range{18.0};    // m (sensor far clip is 19.1)
  double min_alt{2.2};       // ignore ground and people (heads ~1.8 m) below this altitude (m);
                             // the planning floor is 3 m, so lower things never matter
  double inflate{4.0};       // m around each hit (same as the building margin)
  double lifetime{30.0};     // s a hit stays in the map (no ray-cast clearing)
};

/**
 * Obstacle points (NED) from a depth image: one per occupied grid cell,
 * skipping cells of known buildings (only unmapped obstacles are returned).
 *
 * @param depth  row-major float32 depth along the optical axis (m), NaN/inf = no return
 * @param q      vehicle attitude, PX4 order [w, x, y, z], body FRD -> NED
 * @param pos    vehicle position NED
 *
 * Camera axes (Gazebo): x forward, y left, z up; image u right, v down.
 * Level, forward-facing, rigidly mounted.
 */
std::vector<Vec3> depth_points(const OccupancyMap &map, const float *depth, const DepthCamera &cam,
                               const std::array<float, 4> &q, const Vec3 &pos, const DepthMapperConfig &cfg);

/** depth_points() written into the map's dynamic layer; returns the count. */
size_t integrate_depth(OccupancyMap &map, const float *depth, const DepthCamera &cam,
                       const std::array<float, 4> &q, const Vec3 &pos, double now,
                       const DepthMapperConfig &cfg);

/** Rotate v by unit quaternion [w, x, y, z]. */
Vec3 rotate(const std::array<float, 4> &q, const Vec3 &v);

}  // namespace follow_mission
