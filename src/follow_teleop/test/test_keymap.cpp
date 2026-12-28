#include <gtest/gtest.h>

#include "follow_teleop/keymap.hpp"

using namespace follow_teleop;

TEST(Keymap, NothingHeldIsZero) {
  const StickCmd c = stick_from_held({}, 4, 2, 1);
  EXPECT_EQ(c.forward, 0.0);
  EXPECT_EQ(c.left, 0.0);
  EXPECT_EQ(c.up, 0.0);
  EXPECT_EQ(c.yaw_left, 0.0);
}

TEST(Keymap, AxesAndSigns) {
  Held h;
  h.forward = true;
  h.right = true;
  h.down = true;
  h.turn_left = true;
  const StickCmd c = stick_from_held(h, 4, 2, 1);
  EXPECT_EQ(c.forward, 4.0);
  EXPECT_EQ(c.left, -4.0);
  EXPECT_EQ(c.up, -2.0);
  EXPECT_EQ(c.yaw_left, 1.0);
}

TEST(Keymap, OppositeKeysCancel) {
  Held h;
  h.forward = h.back = true;
  h.up = h.down = true;
  const StickCmd c = stick_from_held(h, 4, 2, 1);
  EXPECT_EQ(c.forward, 0.0);
  EXPECT_EQ(c.up, 0.0);
}

TEST(DoublePress, NeedsTheSameKeyTwiceInTime) {
  DoublePress d(3.0);
  EXPECT_FALSE(d.press('t', 10.0));
  EXPECT_EQ(d.pending(11.0), 't');
  EXPECT_TRUE(d.press('t', 12.0));
  EXPECT_EQ(d.pending(12.0), 0);
  // Too slow: the second press only arms it again.
  EXPECT_FALSE(d.press('l', 20.0));
  EXPECT_EQ(d.pending(24.0), 0);
  EXPECT_FALSE(d.press('l', 24.0));
  EXPECT_TRUE(d.press('l', 25.0));
  // A different key in between disarms the first.
  EXPECT_FALSE(d.press('t', 30.0));
  EXPECT_FALSE(d.press('l', 30.5));
  EXPECT_FALSE(d.press('t', 31.0));
}
