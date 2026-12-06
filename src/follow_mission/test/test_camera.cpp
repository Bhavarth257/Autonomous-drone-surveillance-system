#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "follow_mission/camera_model.hpp"
#include "follow_mission/depth_mapper.hpp"

using namespace follow_mission;

namespace {
Quat yaw_pitch(double yaw_deg, double pitch_deg) {
  // Yaw about NED z, then pitch about the yawed y axis (negative = nose/camera down).
  return quat_mul(quat_from_yaw(yaw_deg * M_PI / 180.0),
                  {float(std::cos(pitch_deg * M_PI / 360.0)), 0.f, float(std::sin(pitch_deg * M_PI / 360.0)), 0.f});
}

void expect_vec(const Vec3 &a, const Vec3 &b, double tol = 1e-4) {
  EXPECT_NEAR(a.x, b.x, tol);
  EXPECT_NEAR(a.y, b.y, tol);
  EXPECT_NEAR(a.z, b.z, tol);
}
}  // namespace

// ------------------------------------------------------------- camera pose
TEST(CameraPose, BodyMountUsesVehicleAttitudeAndRotatedOffset) {
  CameraMount m;
  m.on_gimbal = false;
  m.offset_frd = {0.2, 0, 0.1};
  const Quat east = quat_from_yaw(M_PI / 2);
  const CameraPose p = camera_pose(m, {10, 20, -5}, east, {1, 0, 0, 0});
  expect_vec(p.position, {10, 20.2, -4.9});  // 0.2 m forward = east
  expect_vec(rotate(p.q, {1, 0, 0}), {0, 1, 0});
}

TEST(CameraPose, GimbalInEarthFrameIgnoresVehicleYaw) {
  CameraMount m;  // on_gimbal, yaw in NED
  const Quat gimbal = yaw_pitch(0, -45);  // looking north, 45 deg down
  const CameraPose p = camera_pose(m, {0, 0, -5}, quat_from_yaw(M_PI / 2), gimbal);
  const Vec3 axis = rotate(p.q, {1, 0, 0});
  EXPECT_NEAR(axis.x, std::sqrt(0.5), 1e-4);  // north
  EXPECT_NEAR(axis.y, 0.0, 1e-4);
  EXPECT_NEAR(axis.z, std::sqrt(0.5), 1e-4);  // down
}

TEST(CameraPose, GimbalYawInVehicleFrameIsAddedToHeading) {
  CameraMount m;
  m.gimbal_yaw_in_vehicle_frame = true;
  const Quat gimbal = yaw_pitch(0, -45);  // straight ahead of the vehicle, 45 deg down
  const CameraPose p = camera_pose(m, {0, 0, -5}, quat_from_yaw(M_PI / 2), gimbal);
  const Vec3 axis = rotate(p.q, {1, 0, 0});
  EXPECT_NEAR(axis.x, 0.0, 1e-4);
  EXPECT_NEAR(axis.y, std::sqrt(0.5), 1e-4);  // east: the vehicle's heading
  EXPECT_NEAR(axis.z, std::sqrt(0.5), 1e-4);
}

TEST(Quaternion, YawRoundTripAndNlerpHalfway) {
  EXPECT_NEAR(quat_yaw(quat_from_yaw(1.2)), 1.2, 1e-6);
  const Quat mid = quat_nlerp(quat_from_yaw(0.0), quat_from_yaw(M_PI / 2), 0.5);
  EXPECT_NEAR(quat_yaw(mid), M_PI / 4, 1e-6);
  // Short way round across +-pi
  const Quat wrap = quat_nlerp(quat_from_yaw(3.0), quat_from_yaw(-3.0), 0.5);
  EXPECT_NEAR(std::abs(quat_yaw(wrap)), M_PI, 1e-3);
}

// ------------------------------------------------------------ time mapping
TEST(StampMapper, SimulationClockIsShiftedOntoRosClock) {
  StampMapper m;
  // Sim stamps near 30 s, ROS clock near 1.8e9 s, delivery 20..60 ms.
  const double base = 1.8e9;
  m.to_ros(30.00, base + 30.00 + 0.060);
  m.to_ros(30.10, base + 30.10 + 0.020);
  EXPECT_NEAR(m.to_ros(30.20, base + 30.20 + 0.045), base + 30.20 + 0.020, 1e-6);
}

TEST(StampMapper, Px4ClockLaggingAfterAStallIsCorrectedWithinTheWindow) {
  StampMapper m(1.0, 0.1);  // PX4: synced to the ROS clock, normally within ms
  const double t0 = 1.8e9;
  for (int i = 0; i < 50; ++i) EXPECT_DOUBLE_EQ(m.to_ros(t0 + i * 0.02, t0 + i * 0.02 + 0.005), t0 + i * 0.02);
  // A 0.58 s stall: stamps now lag their arrival until PX4 re-syncs.
  double last = 0;
  for (int i = 0; i < 100; ++i) last = m.to_ros(t0 + 1.0 + i * 0.02, t0 + 1.58 + i * 0.02 + 0.005);
  EXPECT_NEAR(last, t0 + 1.58 + 99 * 0.02, 0.01);  // back on the arrival clock
  // PX4 re-syncs: stamps jump forward and are used as they are at once.
  EXPECT_DOUBLE_EQ(m.to_ros(t0 + 3.6, t0 + 3.605), t0 + 3.6);
}

TEST(StampMapper, RosClockStampsPassThrough) {
  StampMapper m;  // RealSense: stamped on the ROS clock already
  const double t = 1.8e9 + 12.5;
  EXPECT_DOUBLE_EQ(m.to_ros(t, t + 0.03), t);
}

TEST(TimedBuffer, InterpolatesAndHoldsAtTheEnds) {
  TimedBuffer<Vec3> b;
  b.add(10.0, {0, 0, 0});
  b.add(10.1, {1, 2, 0});
  b.add(10.05, {9, 9, 9});  // out of order: dropped
  expect_vec(b.at(10.05, lerp_vec), {0.5, 1.0, 0});
  expect_vec(b.at(9.0, lerp_vec), {0, 0, 0});
  expect_vec(b.at(11.0, lerp_vec), {1, 2, 0});
}

// ------------------------------------------------------------ depth decode
TEST(DecodeDepth, MillimetresWithZeroAsNoReturn) {
  const uint16_t raw[4] = {1500, 0, 250, 65535};  // little-endian host
  std::vector<uint8_t> data(sizeof(raw));
  std::memcpy(data.data(), raw, sizeof(raw));
  std::vector<float> out;
  std::string err;
  ASSERT_TRUE(decode_depth(data.data(), data.size(), 4, 2, 2, "16UC1", false, 0.001, out, err));
  EXPECT_FLOAT_EQ(out[0], 1.5f);
  EXPECT_TRUE(std::isnan(out[1]));
  EXPECT_FLOAT_EQ(out[2], 0.25f);
  EXPECT_NEAR(out[3], 65.535f, 1e-4);
}

TEST(DecodeDepth, MetresWithPaddedRows) {
  // 2x2 float image, rows padded to 12 bytes
  std::vector<uint8_t> data(24, 0xAB);
  const float row0[2] = {1.0f, 2.0f}, row1[2] = {3.0f, 4.0f};
  std::memcpy(data.data(), row0, 8);
  std::memcpy(data.data() + 12, row1, 8);
  std::vector<float> out;
  std::string err;
  ASSERT_TRUE(decode_depth(data.data(), data.size(), 12, 2, 2, "32FC1", false, 0.001, out, err));
  EXPECT_EQ(out, (std::vector<float>{1, 2, 3, 4}));
}

TEST(DecodeDepth, RejectsUnknownEncodingAndShortBuffers) {
  std::vector<uint8_t> data(8);
  std::vector<float> out;
  std::string err;
  EXPECT_FALSE(decode_depth(data.data(), data.size(), 6, 3, 1, "rgb8", false, 0.001, out, err));
  EXPECT_NE(err.find("rgb8"), std::string::npos);
  EXPECT_FALSE(decode_depth(data.data(), data.size(), 8, 2, 2, "32FC1", false, 0.001, out, err));
}

// ---------------------------------------------------------------- speeds
TEST(MaxSafeSpeed, StopsShortOfTheMarginInTime) {
  const double v = max_safe_speed(10.0, 2.5, 4.0, 0.5);
  EXPECT_NEAR(v * 0.5 + v * v / (2 * 2.5) + 4.0, 10.0, 1e-9);
  EXPECT_GT(max_safe_speed(18.0, 2.5, 4.0, 0.5), v);  // more range, more speed
  EXPECT_EQ(max_safe_speed(3.0, 2.5, 4.0, 0.5), 0.0);  // range inside the margin
}
