/**
 * @file occupancy_map.hpp
 * @brief 3D occupancy grid in PX4 local NED with a static and a dynamic layer.
 *
 * Static layer: known buildings, inflated by a safety margin. Dynamic layer:
 * depth-camera obstacles, each voxel valid until an expiry time.
 * Altitudes below `floor_alt` and above the grid top count as occupied so
 * planned paths stay in the flyable band. Horizontally outside the grid is
 * free (no map data there).
 */
#pragma once

#include <cstdint>
#include <vector>

#include "follow_mission/motion.hpp"

namespace follow_mission {

/** Axis-aligned building box in NED: north/east extents, roof altitude. */
struct Building {
  double n_min, n_max, e_min, e_max, height;
};

struct GridIndex {
  int i, j, k;  // north, east, altitude
};

class OccupancyMap {
 public:
  /**
   * @param n_min,e_min  south-west corner (NED)
   * @param size_n,size_e horizontal extent (m)
   * @param top_alt      grid top altitude (m)
   * @param res          cell size (m), same in all axes
   * @param floor_alt    lowest flyable altitude for planning (m)
   */
  OccupancyMap(double n_min, double e_min, double size_n, double size_e, double top_alt, double res,
               double floor_alt);

  /** Mark a building inflated by `margin_xy` horizontally and `margin_z` above the roof. */
  void add_building(const Building &b, double margin_xy, double margin_z);

  /** Mark the cells within `inflate` of a world point as dynamically occupied until `expiry`. */
  void add_dynamic(const Vec3 &p, double inflate, double expiry);

  bool in_bounds(const GridIndex &g) const;
  bool in_bounds_xy(const Vec3 &p) const;
  GridIndex index(const Vec3 &p) const;
  Vec3 center(const GridIndex &g) const;

  /** Occupied by a building, the floor/ceiling band, or (if `use_dynamic`) a live obstacle. */
  bool occupied(const GridIndex &g, double now, bool use_dynamic = true) const;
  bool is_free(const Vec3 &p, double now, bool use_dynamic = true) const;
  /** Part of a known building or its margin (static layer). */
  bool known(const GridIndex &g) const { return in_bounds(g) && (static_[flat(g)] & kInflated); }
  /** Inside an actual building (no margin). Never crossable, even when escaping. */
  bool solid(const GridIndex &g) const { return in_bounds(g) && (static_[flat(g)] & kSolid); }
  /** Every cell a->b passes through is free (exact traversal). With `escape` > 0,
   *  a segment that starts inside margin / live-obstacle cells may travel up
   *  to `escape` metres to get out of them; after its first free cell, any
   *  occupied cell blocks it. Building cells always block. */
  bool segment_free(const Vec3 &a, const Vec3 &b, double now, bool use_dynamic = true,
                    double escape = 0.0) const;
  /** No building (un-inflated) along a->b. Ignores margins, the flight
   *  floor/ceiling band and live obstacles: for camera sight lines, which
   *  may end below the floor or start inside a margin. */
  bool line_of_sight(const Vec3 &a, const Vec3 &b) const;

  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int nz() const { return nz_; }
  double res() const { return res_; }
  size_t flat(const GridIndex &g) const { return (size_t(g.k) * ny_ + g.j) * nx_ + g.i; }

 private:
  /** Visit every cell the segment a->b passes through, in order, with the
   *  distance from a at which it is entered; stop when `visit` returns false. */
  template <typename Fn>
  void traverse(const Vec3 &a, const Vec3 &b, Fn &&visit) const;

  static constexpr uint8_t kInflated = 1;  // building + safety margin (planning)
  static constexpr uint8_t kSolid = 2;     // the building itself (sight lines)
  double n0_, e0_, res_, floor_alt_;
  int nx_, ny_, nz_;
  std::vector<uint8_t> static_;
  std::vector<float> dyn_expiry_;
};

}  // namespace follow_mission
