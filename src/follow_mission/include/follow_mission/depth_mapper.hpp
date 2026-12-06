/**
 * @file depth_mapper.hpp
 * @brief Project a depth image into the occupancy map's dynamic layer.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "follow_mission/camera_model.hpp"
#include "follow_mission/occupancy_map.hpp"

namespace follow_mission {

struct DepthMapperConfig {
  int stride{8};             // use every Nth pixel in u and v
  double min_range{0.3};     // m
  double max_range{10.0};    // m: trust no return beyond this (RealSense D435: ~10 m)
  double min_alt{2.2};       // ignore ground and people (heads ~1.8 m) below this altitude (m);
                             // the planning floor is 3 m, so lower things never matter
  double inflate{4.0};       // m around each hit (same as the building margin)
  double lifetime{30.0};     // s a hit stays in the map (no ray-cast clearing)
};

/**
 * Obstacle points (NED) from a depth image: one per occupied grid cell,
 * skipping cells of known buildings (only unmapped obstacles are returned).
 *
 * @param depth  row-major float32 depth along the optical axis (m), NaN/inf/0 = no return,
 *               K.width x K.height
 * @param cam    camera pose: position NED and camera FRD -> NED attitude
 */
std::vector<Vec3> depth_points(const OccupancyMap &map, const float *depth, const Intrinsics &K,
                               const CameraPose &cam, const DepthMapperConfig &cfg);

/**
 * Decode a depth image into row-major float metres, `width` x `height`.
 *   32FC1: metres (Gazebo, ZED);  16UC1 / mono16: integer units of `scale_16u`
 *   metres, 0 = no return (RealSense: millimetres, scale 0.001).
 * Rows may be padded (`step` bytes each). Returns false, with `error` set, for
 * an encoding it does not handle or a buffer that is too small.
 */
bool decode_depth(const uint8_t *data, size_t size, size_t step, int width, int height,
                  const std::string &encoding, bool big_endian, double scale_16u, std::vector<float> &out,
                  std::string &error);

/** depth_points() written into the map's dynamic layer; returns the count. */
size_t integrate_depth(OccupancyMap &map, const float *depth, const Intrinsics &K, const CameraPose &cam,
                       double now, const DepthMapperConfig &cfg);

}  // namespace follow_mission
