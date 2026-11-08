#include <gtest/gtest.h>

#include "follow_mission/motion.hpp"

using namespace follow_mission;

TEST(Reference, RespectsSpeedAndAccelLimits) {
  Reference ref(8.0, 2.5, 0.8, 1e9);
  ref.reset({0, 0, 0});
  const Vec3 goal{200, 0, 0};
  double prev_speed = 0, max_speed = 0;
  for (int i = 0; i < 2000; ++i) {
    ref.step(goal, {}, ref.pos(), 0.05);
    const double s = ref.vel().norm();
    EXPECT_LE(s - prev_speed, 2.5 * 0.05 + 1e-9);
    max_speed = std::max(max_speed, s);
    prev_speed = s;
  }
  EXPECT_LE(max_speed, 8.0 + 1e-9);
  EXPECT_NEAR(ref.pos().x, 200.0, 0.1);
}

TEST(Reference, TracksMovingGoalWithFeedForward) {
  Reference ref(8.0, 2.5, 0.8, 1e9);
  ref.reset({0, 0, 0});
  Vec3 goal{0, 0, 0};
  const Vec3 v{1.5, 0, 0};
  for (int i = 0; i < 1200; ++i) {
    goal = goal + v * 0.05;
    ref.step(goal, v, ref.pos(), 0.05);
  }
  // No accumulating lag: only the one-tick offset from advancing the goal
  // before each step (v * dt = 0.075 m).
  EXPECT_NEAR((ref.pos() - goal).norm(), 1.5 * 0.05, 1e-3);
}

TEST(Reference, LeashLimitsLead) {
  Reference ref(8.0, 2.5, 0.8, 6.0);
  ref.reset({0, 0, 0});
  for (int i = 0; i < 400; ++i) ref.step({100, 0, 0}, {}, {0, 0, 0}, 0.05);  // vehicle stuck
  EXPECT_LE(ref.pos().norm(), 6.0 + 1e-9);
}

TEST(Geometry, FollowPointKeepsDistanceAndAltitude) {
  const Vec3 target{10, 20, 0};
  const Vec3 vehicle{10, 40, -5};  // due east of target
  const Vec3 p = follow_point(target, vehicle, 6.0, 5.0, 0.0);
  EXPECT_NEAR(p.x, 10.0, 1e-9);
  EXPECT_NEAR(p.y, 26.0, 1e-9);
  EXPECT_NEAR(p.z, -5.0, 1e-9);
  const Vec3 above = follow_point(target, {10, 20, -40}, 6.0, 5.0, M_PI);  // overhead -> fallback
  EXPECT_NEAR(above.x, 4.0, 1e-9);
}

TEST(Geometry, GimbalPointsDownAndClampsYaw) {
  // Target 8 m north, 5 m below, vehicle heading north
  GimbalAngles a = gimbal_to({0, 0, -5}, 0.0, {8, 0, 0}, 20.0);
  EXPECT_NEAR(a.pitch_deg, -32.005, 0.01);
  EXPECT_NEAR(a.yaw_deg, 0.0, 1e-9);
  // Target due east: wants +90 deg, clamped to +20
  a = gimbal_to({0, 0, -5}, 0.0, {0, 8, 0}, 20.0);
  EXPECT_NEAR(a.yaw_deg, 20.0, 1e-9);
}

TEST(Geometry, YawRateLimitedAndWraps) {
  const double y = step_yaw(M_PI - 0.05, -M_PI + 0.05, 1.0, 0.05);  // short way across +-pi
  EXPECT_NEAR(wrap_pi(y - (M_PI - 0.05)), 0.05, 1e-9);
}

TEST(Geometry, SpiralGrowsBySpacingPerTurn) {
  double ang = 0;
  while (ang < 2 * M_PI) ang = spiral_step(ang, 5.0, 15.0, 5.0, 0.05);
  const Vec3 p = spiral_point({0, 0, 0}, ang, 5.0, 15.0, 45.0);
  EXPECT_NEAR(p.norm_xy(), 20.0, 0.2);
  EXPECT_NEAR(p.z, -45.0, 1e-9);
}
