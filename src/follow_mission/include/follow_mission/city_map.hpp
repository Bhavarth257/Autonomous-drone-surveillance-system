/**
 * @file city_map.hpp
 * @brief Load follow_sim's city_map.yaml into an OccupancyMap.
 *
 * The YAML is Gazebo ENU (x = East, y = North) with the pad at `pad.{x,y}`;
 * the grid is PX4 local NED relative to the pad. Only `buildings` are
 * loaded; `unmapped_obstacles` exist in the world but are deliberately
 * unknown to the planner (the depth camera must find them).
 */
#pragma once

#include <string>
#include <vector>

#include "follow_mission/occupancy_map.hpp"

namespace follow_mission {

struct MapConfig {
  double res{2.0};           // cell size (m)
  double margin_xy{4.0};     // horizontal inflation around buildings (m); >= 2 m real
                             // clearance after 2 m grid quantisation
  double margin_z{3.0};      // clearance above roofs (m)
  double floor_alt{3.0};     // lowest planned altitude (m)
  double top_alt{60.0};      // grid ceiling (m)
  double border{200.0};      // grid extends this far beyond the buildings (m)
};

struct CityMap {
  std::vector<Building> buildings;  // NED, relative to the pad
  double max_height{0};
};

/** Throws std::runtime_error on a missing/invalid file. */
CityMap load_city_map(const std::string &yaml_path);

OccupancyMap build_occupancy(const CityMap &city, const MapConfig &cfg);

}  // namespace follow_mission
