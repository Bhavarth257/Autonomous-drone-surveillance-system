#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "follow_mission/depth_mapper.hpp"
#include "follow_mission/planner.hpp"
#include "follow_mission/standoff.hpp"

using namespace follow_mission;

namespace {
OccupancyMap make_map() { return OccupancyMap(-100, -100, 300, 300, 60, 2.0, 3.0); }

double max_alt(const std::vector<Vec3> &path) {
  double a = 0;
  for (const auto &p : path) a = std::max(a, -p.z);
  return a;
}

bool path_free(const OccupancyMap &map, const std::vector<Vec3> &path) {
  for (size_t i = 0; i + 1 < path.size(); ++i)
    if (!map.segment_free(path[i], path[i + 1], 0.0)) return false;
  return true;
}
}  // namespace

TEST(OccupancyMap, BuildingInflationAndFloor) {
  OccupancyMap map = make_map();
  map.add_building({10, 20, 10, 20, 15}, 3.0, 3.0);
  EXPECT_FALSE(map.is_free({15, 15, -5}, 0));    // inside
  EXPECT_FALSE(map.is_free({8, 15, -5}, 0));     // within the 3 m margin
  EXPECT_TRUE(map.is_free({4, 15, -5}, 0));      // clear of it
  EXPECT_FALSE(map.is_free({15, 15, -17}, 0));   // 2 m above the roof: still margin
  EXPECT_TRUE(map.is_free({15, 15, -20}, 0));    // above roof + margin
  EXPECT_FALSE(map.is_free({0, 0, -1}, 0));      // below the 3 m floor
  EXPECT_TRUE(map.is_free({500, 500, -5}, 0));   // off-map: no data, free
}

TEST(OccupancyMap, SubSegmentOfFreeSegmentIsFree) {
  // The sampled check could pass a long leg yet fail a piece of it near a
  // corner; exact traversal must make sub-segments consistent.
  OccupancyMap map = make_map();
  map.add_building({-12, 12, 18, 42, 35}, 4.0, 3.0);  // b_w
  int legs = 0;
  for (double e0 = 0; e0 < 14; e0 += 0.37) {
    const Vec3 a{17.1, e0, -5}, b{17.1 + (e0 - 7) * 0.1, 140, -5};
    if (!map.segment_free(a, b, 0)) continue;
    ++legs;
    for (double f = 0.05; f < 1.0; f += 0.05)
      ASSERT_TRUE(map.segment_free(a, a + (b - a) * f, 0)) << "e0 " << e0 << " f " << f;
  }
  EXPECT_GT(legs, 5);
}

TEST(Planner, FindsCollisionFreePathAroundTallBuilding) {
  OccupancyMap map = make_map();
  map.add_building({-60, 60, 40, 60, 50}, 3.0, 3.0);  // 120 m wide, 50 m tall wall
  TimeAStar planner(map, {});
  const auto r = planner.plan({0, 0, -5}, {0, 100, -5}, 0.0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(path_free(map, r.path));
  EXPECT_LT(max_alt(r.path), 12.0);  // around, not over 53 m
  EXPECT_LE(r.path.size(), 6u);      // pruned to a few legs
}

TEST(Planner, HopsOverWideLowBuilding) {
  OccupancyMap map = make_map();
  map.add_building({-90, 90, 40, 60, 6}, 3.0, 3.0);  // 180 m wide, 6 m tall
  TimeAStar planner(map, {});
  const auto r = planner.plan({0, 0, -5}, {0, 100, -5}, 0.0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(path_free(map, r.path));
  EXPECT_GT(max_alt(r.path), 9.0);  // over the roof margin
  EXPECT_LT(max_alt(r.path), 14.0);
}

TEST(Planner, RejectsGoalInsideObstacle) {
  OccupancyMap map = make_map();
  map.add_building({10, 20, 10, 20, 15}, 3.0, 3.0);
  TimeAStar planner(map, {});
  EXPECT_FALSE(planner.plan({0, 0, -5}, {15, 15, -5}, 0.0).ok);
}

TEST(Planner, DynamicObstacleBlocksAndExpires) {
  OccupancyMap map = make_map();
  map.add_dynamic({0, 50, -5}, 4.0, /*expiry=*/10.0);
  TimeAStar planner(map, {});
  auto r = planner.plan({0, 0, -5}, {0, 100, -5}, /*now=*/0.0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(path_free(map, r.path));
  EXPECT_GT(r.path.size(), 2u);  // had to bend
  r = planner.plan({0, 0, -5}, {0, 100, -5}, /*now=*/11.0);
  EXPECT_EQ(r.path.size(), 2u);  // expired: straight line
}

TEST(Planner, EscapesMarginButNeverCrossesBuilding) {
  OccupancyMap map = make_map();
  map.add_building({10, 20, 10, 20, 15}, 4.0, 3.0);
  // Start inside the margin (2 m from the wall), goal on the far side.
  const Vec3 start{15, 22, -5}, goal{15, 0, -5};
  EXPECT_FALSE(map.is_free(start, 0));
  EXPECT_TRUE(map.segment_free(start, {15, 30, -5}, 0, true, 4.0));   // straight out: ok
  EXPECT_FALSE(map.segment_free(start, goal, 0, true, 4.0));          // through the building: never
  TimeAStar planner(map, {});
  const auto r = planner.plan(start, goal, 0.0);
  ASSERT_TRUE(r.ok);
  for (size_t i = 0; i + 1 < r.path.size(); ++i)
    EXPECT_TRUE(map.segment_free(r.path[i], r.path[i + 1], 0, true, i == 0 ? 4.0 : 0.0));
}

TEST(Standoff, SwingsAwayFromWall) {
  OccupancyMap map = make_map();
  map.add_building({-30, 30, 10, 30, 15}, 3.0, 3.0);  // wall face at e = 10 (7 m margin edge)
  const Vec3 target{0, 5, 0};                          // person 5 m west of the wall
  Vec3 p;
  ASSERT_TRUE(safe_standoff(map, target, 6.0, 5.0, /*preferred: east, into the wall*/ M_PI / 2, 0.0, p));
  EXPECT_TRUE(map.is_free(p, 0));
  EXPECT_NEAR((p - target).norm_xy(), 6.0, 1e-6);
  // Swings the least that works: 90 deg round, alongside the person, never
  // toward the wall.
  EXPECT_LE(p.y, 5.0 + 1e-6);
  EXPECT_TRUE(map.line_of_sight(p, {0, 5, -1.5}));
}

TEST(Standoff, PersonHuggingWallInsideMargin) {
  // b_e2-like case: person 0.6 m from the wall, i.e. inside the 4 m margin.
  OccupancyMap map = make_map();
  map.add_building({0, 12, 118, 130, 15}, 4.0, 3.0);
  const Vec3 target{6, 130.6, 0};
  Vec3 p;
  ASSERT_TRUE(safe_standoff(map, target, 6.0, 5.0, /*into the wall*/ -M_PI / 2, 0.0, p));
  EXPECT_TRUE(map.is_free(p, 0));
  EXPECT_TRUE(map.line_of_sight(p, {6, 130.6, -1.5}));
  EXPECT_GT(p.y, 134.0);  // out on the open east side
}

TEST(DepthMapper, WallAheadBecomesObstacle) {
  OccupancyMap map = make_map();
  DepthCamera cam;
  std::vector<float> depth(size_t(cam.width) * cam.height, 10.0f);  // flat wall 10 m ahead
  const std::array<float, 4> level_north{1, 0, 0, 0};
  DepthMapperConfig cfg;
  cfg.lifetime = 10.0;
  const size_t hits = integrate_depth(map, depth.data(), cam, level_north, {0, 0, -5}, 0.0, cfg);
  EXPECT_GT(hits, 10u);
  EXPECT_FALSE(map.is_free({10, 0, -5}, 1.0));  // wall
  EXPECT_FALSE(map.is_free({8, 0, -5}, 1.0));   // inside the 3 m inflation
  EXPECT_TRUE(map.is_free({4, 0, -5}, 1.0));    // space in front of it
  EXPECT_TRUE(map.is_free({10, 0, -5}, 11.0));  // expired
}

TEST(DepthMapper, SkipsKnownBuildings) {
  OccupancyMap map = make_map();
  map.add_building({10, 30, -30, 30, 20}, 4.0, 3.0);  // known wall face at n = 10
  DepthCamera cam;
  std::vector<float> depth(size_t(cam.width) * cam.height, 10.0f);
  const std::array<float, 4> level_north{1, 0, 0, 0};
  EXPECT_EQ(integrate_depth(map, depth.data(), cam, level_north, {0, 0, -5}, 0.0, {}), 0u);
  EXPECT_TRUE(map.is_free({4, 0, -5}, 1.0));  // street in front not narrowed
}

TEST(DepthMapper, YawedVehicleMapsInWorldFrame) {
  OccupancyMap map = make_map();
  DepthCamera cam;
  std::vector<float> depth(size_t(cam.width) * cam.height, 10.0f);
  const double h = M_PI / 4;  // heading east: q = [cos(h), 0, 0, sin(h)] for yaw pi/2
  const std::array<float, 4> east{float(std::cos(h)), 0, 0, float(std::sin(h))};
  integrate_depth(map, depth.data(), cam, east, {0, 0, -5}, 0.0, {});
  EXPECT_FALSE(map.is_free({0, 10, -5}, 1.0));
  EXPECT_TRUE(map.is_free({10, 0, -5}, 1.0));
}

TEST(PathFollower, CarrotLeadsAndBrakesAtEnd) {
  PathFollower f;
  f.set({{0, 0, -5}, {50, 0, -5}, {50, 50, -5}});
  Vec3 goal, vel;
  f.carrot({10, 0, -5}, 4.0, 8.0, 2.0, goal, vel);
  EXPECT_NEAR(goal.x, 14.0, 1e-6);
  EXPECT_NEAR(vel.norm(), 8.0, 1e-6);
  f.carrot({48, 0, -5}, 4.0, 8.0, 2.0, goal, vel);  // carrot rounds the corner
  EXPECT_NEAR(goal.x, 50.0, 1e-6);
  EXPECT_NEAR(goal.y, 2.0, 1e-6);
  f.carrot({50, 49, -5}, 4.0, 8.0, 2.0, goal, vel);
  EXPECT_NEAR(f.remaining({50, 49, -5}), 1.0, 1e-6);
  EXPECT_NEAR(vel.norm(), 2.0, 1e-6);  // sqrt(2 * 2 * 1)
}

#include <chrono>

#include "follow_mission/city_map.hpp"

TEST(CityMap, PadToTargetOnRealMap) {
  const CityMap city = load_city_map(CITY_MAP_PATH);
  ASSERT_EQ(city.buildings.size(), 10u);
  OccupancyMap map = build_occupancy(city, {});
  TimeAStar planner(map, {});
  // Pad (5 m up) -> 6 m west of the target spawn (ENU 150, 5 -> NED n 5, e 150)
  const auto t0 = std::chrono::steady_clock::now();
  const auto r = planner.plan({0, 0, -5}, {5, 144, -5}, 0.0);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(path_free(map, r.path));
  EXPECT_LT(ms, 1000.0);
  std::printf("  plan %.0f ms, %zu expansions, %.1f s flight, %zu legs, max alt %.1f m\n", ms,
              r.expansions, r.time_s, r.path.size() - 1, max_alt(r.path));
  for (const auto &p : r.path) std::printf("    N %7.1f  E %7.1f  alt %5.1f\n", p.x, p.y, -p.z);
}
