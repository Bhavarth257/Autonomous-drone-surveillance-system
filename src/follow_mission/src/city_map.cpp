#include "follow_mission/city_map.hpp"

#include <algorithm>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace follow_mission {

CityMap load_city_map(const std::string &yaml_path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception &e) {
    throw std::runtime_error("cannot read city map '" + yaml_path + "': " + e.what());
  }
  const double pad_x = root["pad"]["x"].as<double>();
  const double pad_y = root["pad"]["y"].as<double>();

  CityMap city;
  for (const auto &b : root["buildings"]) {
    const double x = b["x"].as<double>(), y = b["y"].as<double>();
    const double sx = b["sx"].as<double>(), sy = b["sy"].as<double>(), h = b["h"].as<double>();
    // ENU (x east, y north) -> NED (north, east) relative to the pad
    const double n = y - pad_y, e = x - pad_x;
    city.buildings.push_back({n - sy / 2, n + sy / 2, e - sx / 2, e + sx / 2, h});
    city.max_height = std::max(city.max_height, h);
  }
  return city;
}

OccupancyMap build_occupancy(const CityMap &city, const MapConfig &cfg) {
  double n_min = 0, n_max = 0, e_min = 0, e_max = 0;  // always include the pad
  for (const auto &b : city.buildings) {
    n_min = std::min(n_min, b.n_min);
    n_max = std::max(n_max, b.n_max);
    e_min = std::min(e_min, b.e_min);
    e_max = std::max(e_max, b.e_max);
  }
  OccupancyMap map(n_min - cfg.border, e_min - cfg.border, n_max - n_min + 2 * cfg.border,
                   e_max - e_min + 2 * cfg.border, cfg.top_alt, cfg.res, cfg.floor_alt);
  for (const auto &b : city.buildings) map.add_building(b, cfg.margin_xy, cfg.margin_z);
  return map;
}

}  // namespace follow_mission
