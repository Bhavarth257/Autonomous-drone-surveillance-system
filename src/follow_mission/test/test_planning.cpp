#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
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

TEST(OccupancyMap, EscapeOnlyAppliesWhenStartingInsideOccupiedSpace) {
  OccupancyMap map = make_map();
  map.add_building({10, 20, 10, 20, 15}, 4.0, 3.0);  // margin reaches e = 24
  // Starting in free space just outside the margin: the margin ahead is not
  // something to escape from, however close it is.
  EXPECT_TRUE(map.is_free({15, 27, -5}, 0));
  EXPECT_FALSE(map.segment_free({15, 27, -5}, {15, 22.5, -5}, 0, true, 4.0));
  // Leaving one margin and crossing free space into another is refused too.
  map.add_building({40, 50, 10, 20, 15}, 4.0, 3.0);
  EXPECT_FALSE(map.is_free({15, 23, -5}, 0));
  EXPECT_FALSE(map.segment_free({15, 23, -5}, {45, 23, -5}, 0, true, 40.0));
}

TEST(Planner, FreeStartMayNotCutMarginCorner) {
  // Cutting this margin corner is faster and lies within the old 4 m "escape"
  // radius of the start, but the drone is in free space with nothing to escape.
  OccupancyMap map = make_map();
  map.add_building({10, 20, 10, 20, 15}, 4.0, 3.0);  // margin corner at n = 24, e = 24
  const Vec3 start{22, 26, -5}, goal{30, 14, -5};
  ASSERT_TRUE(map.is_free(start, 0));
  TimeAStar planner(map, {});
  const auto r = planner.plan(start, goal, 0.0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(path_free(map, r.path));
}

TEST(Planner, LeavesFreshDetectionByNearestEdge) {
  // A newly seen obstacle can put its safety zone around the drone. The way
  // out is back through the nearest edge, not past the obstacle.
  OccupancyMap map = make_map();
  map.add_dynamic({21, 0, -5}, 2.0, /*expiry=*/1e9);  // n 18..24, e -2..4
  const Vec3 start{21, 3, -5}, goal{21, -40, -5};
  ASSERT_FALSE(map.is_free(start, 0));
  TimeAStar planner(map, {});
  const auto r = planner.plan(start, goal, 0.0);
  ASSERT_TRUE(r.ok);
  ASSERT_GE(r.path.size(), 2u);
  EXPECT_GE(r.path[1].y, 4.0);  // out to the east, away from the obstacle
  for (size_t i = 1; i + 1 < r.path.size(); ++i) EXPECT_TRUE(map.segment_free(r.path[i], r.path[i + 1], 0));
}

namespace {
/** Fly `path` with the same carrot + reference loop as navigate(); furthest north reached. */
double max_north(const std::vector<Vec3> &path, double v_cap) {
  PathFollower f;
  f.set(path);
  Reference ref(v_cap, 2.5, 0.8, 6.0);
  ref.reset(path.front());
  double north = path.front().x;
  for (int i = 0; i < 6000 && f.remaining(ref.pos()) > 0.5; ++i) {
    Vec3 goal, vel;
    f.carrot(ref.pos(), 4.0, v_cap, 2.5, goal, vel);
    ref.set_v_max(std::min(v_cap, std::max(vel.norm(), 1.5)));
    ref.step(goal, vel, ref.pos(), 0.05);
    north = std::max(north, ref.pos().x);
  }
  return north;
}
}  // namespace

TEST(PathFollower, DoesNotOvershootASharpTurn) {
  // The 0.59 m pass at b_e2: 6 m/s into a right-angle turn with a wall ahead.
  // Waypoints sit about 5 m from walls, so overshoot has to stay small.
  const std::vector<Vec3> path{{0, 0, -5}, {50, 0, -5}, {50, 40, -5}};
  EXPECT_LT(max_north(path, 6.0), 51.0);
}

TEST(PathFollower, KeepsFullSpeedThroughAGentleBend) {
  PathFollower f;
  f.set({{0, 0, -5}, {50, 0, -5}, {100, 1, -5}});
  Vec3 goal, vel;
  f.carrot({45, 0, -5}, 4.0, 6.0, 2.5, goal, vel);
  EXPECT_NEAR(vel.norm(), 6.0, 1e-6);
}

TEST(PathFollower, SlowsMoreForSharperTurns) {
  const auto speed_before = [](double turn_rad) {
    PathFollower f;
    f.set({{0, 0, -5}, {50, 0, -5}, {50 + 50 * std::cos(turn_rad), 50 * std::sin(turn_rad), -5}});
    Vec3 goal, vel;
    f.carrot({49, 0, -5}, 4.0, 6.0, 2.5, goal, vel);
    return vel.norm();
  };
  EXPECT_LT(speed_before(M_PI / 2), speed_before(M_PI / 4));
  EXPECT_LT(speed_before(M_PI / 2), 3.5);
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

namespace {
const Intrinsics kDepthK = Intrinsics::from_hfov(640, 480, 1.274);
CameraPose level_camera(const std::array<float, 4> &q, const Vec3 &pos) { return {pos, q}; }
}  // namespace

TEST(DepthMapper, WallAheadBecomesObstacle) {
  OccupancyMap map = make_map();
  std::vector<float> depth(size_t(kDepthK.width) * kDepthK.height, 10.0f);  // flat wall 10 m ahead
  const std::array<float, 4> level_north{1, 0, 0, 0};
  DepthMapperConfig cfg;
  cfg.lifetime = 10.0;
  const size_t hits = integrate_depth(map, depth.data(), kDepthK, level_camera(level_north, {0, 0, -5}), 0.0, cfg);
  EXPECT_GT(hits, 10u);
  EXPECT_FALSE(map.is_free({10, 0, -5}, 1.0));  // wall
  EXPECT_FALSE(map.is_free({8, 0, -5}, 1.0));   // inside the 3 m inflation
  EXPECT_TRUE(map.is_free({4, 0, -5}, 1.0));    // space in front of it
  EXPECT_TRUE(map.is_free({10, 0, -5}, 11.0));  // expired
}

TEST(DepthMapper, SkipsKnownBuildings) {
  OccupancyMap map = make_map();
  map.add_building({10, 30, -30, 30, 20}, 4.0, 3.0);  // known wall face at n = 10
  std::vector<float> depth(size_t(kDepthK.width) * kDepthK.height, 10.0f);
  const std::array<float, 4> level_north{1, 0, 0, 0};
  EXPECT_EQ(integrate_depth(map, depth.data(), kDepthK, level_camera(level_north, {0, 0, -5}), 0.0, {}), 0u);
  EXPECT_TRUE(map.is_free({4, 0, -5}, 1.0));  // street in front not narrowed
}

TEST(DepthMapper, YawedCameraMapsInWorldFrame) {
  OccupancyMap map = make_map();
  std::vector<float> depth(size_t(kDepthK.width) * kDepthK.height, 10.0f);
  const double h = M_PI / 4;  // heading east: q = [cos(h), 0, 0, sin(h)] for yaw pi/2
  const std::array<float, 4> east{float(std::cos(h)), 0, 0, float(std::sin(h))};
  integrate_depth(map, depth.data(), kDepthK, level_camera(east, {0, 0, -5}), 0.0, {});
  EXPECT_FALSE(map.is_free({0, 10, -5}, 1.0));
  EXPECT_TRUE(map.is_free({10, 0, -5}, 1.0));
}

TEST(DepthMapper, ReturnsBeyondMaxRangeAreIgnored) {
  OccupancyMap map = make_map();
  std::vector<float> depth(size_t(kDepthK.width) * kDepthK.height, 15.0f);
  DepthMapperConfig cfg;
  cfg.max_range = 10.0;
  EXPECT_EQ(integrate_depth(map, depth.data(), kDepthK, level_camera({1, 0, 0, 0}, {0, 0, -5}), 0.0, cfg), 0u);
}

TEST(DepthMapper, CameraLookingDownSeesOnlyGround) {
  // Gimbal pitched 40 deg down at 5 m: every return is the ground, below min_alt.
  OccupancyMap map = make_map();
  const double p = -40.0 * M_PI / 180.0 / 2.0;
  const std::array<float, 4> down{float(std::cos(p)), 0, float(std::sin(p)), 0};
  std::vector<float> depth(size_t(kDepthK.width) * kDepthK.height);
  for (int v = 0; v < kDepthK.height; ++v)
    for (int u = 0; u < kDepthK.width; ++u) {
      // depth along the optical axis to the plane z = 0 from 5 m up
      const Vec3 ray = rotate(down, {1.0, (u - kDepthK.cx) / kDepthK.fx, (v - kDepthK.cy) / kDepthK.fy});
      depth[size_t(v) * kDepthK.width + u] = ray.z > 0.01 ? float(5.0 / ray.z) : NAN;
    }
  EXPECT_EQ(integrate_depth(map, depth.data(), kDepthK, level_camera(down, {0, 0, -5}), 0.0, {}), 0u);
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
  ASSERT_EQ(city.buildings.size(), 30u);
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
