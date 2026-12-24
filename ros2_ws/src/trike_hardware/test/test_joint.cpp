#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "trike_hardware/joint.hpp"

using trike_hardware::Joint;
using trike_hardware::kNothing;
using trike_hardware::Wish;
using trike::link::Mode;

namespace {

constexpr double kKp = 150.0, kKd = 5.0;

TEST(Joint, PassesACommandOn) {
  Joint joint;
  Wish wish;
  wish.position = 0.3;
  wish.velocity = -1.0;
  wish.effort = 2.0;
  wish.kp = 60.0;
  wish.kd = 3.0;
  const auto out = joint.command(wish, 0.1, kKp, kKd);
  EXPECT_FLOAT_EQ(out.position, 0.3F);
  EXPECT_FLOAT_EQ(out.velocity, -1.0F);
  EXPECT_FLOAT_EQ(out.torque, 2.0F);
  EXPECT_FLOAT_EQ(out.kp, 60.0F);
  EXPECT_FLOAT_EQ(out.kd, 3.0F);
  EXPECT_EQ(out.mode, static_cast<uint8_t>(Mode::kImpedance));
}

TEST(Joint, FillsInWhatNobodyCommands) {
  Joint joint;
  Wish wish;
  wish.position = 0.3;
  const auto out = joint.command(wish, 0.1, kKp, kKd);
  EXPECT_FLOAT_EQ(out.velocity, 0.0F);
  EXPECT_FLOAT_EQ(out.torque, 0.0F);
  EXPECT_FLOAT_EQ(out.kp, 150.0F);
  EXPECT_FLOAT_EQ(out.kd, 5.0F);
}

// "Here" is where the joint was when the commands stopped. If it followed the joint, the leg would slowly sink.
TEST(Joint, NothingMeansStayWhereYouWere) {
  Joint joint;
  EXPECT_FLOAT_EQ(joint.command({}, 0.10, kKp, kKd).position, 0.10F);
  EXPECT_FLOAT_EQ(joint.command({}, 0.13, kKp, kKd).position, 0.10F);
  Wish wish;
  wish.position = 0.5;
  EXPECT_FLOAT_EQ(joint.command(wish, 0.48, kKp, kKd).position, 0.5F);
  EXPECT_FLOAT_EQ(joint.command({}, 0.48, kKp, kKd).position, 0.48F);
  joint.forget();
  EXPECT_FLOAT_EQ(joint.command({}, 0.20, kKp, kKd).position, 0.20F);
}

TEST(Joint, ASpeedWithoutAPositionDoesNotPull) {
  Joint joint;
  Wish wish;
  wish.velocity = 1.0;
  EXPECT_FLOAT_EQ(joint.command(wish, 0.1, kKp, kKd).velocity, 0.0F);
  wish.kp = 0.0;  // somebody who means it
  EXPECT_FLOAT_EQ(joint.command(wish, 0.1, kKp, kKd).velocity, 1.0F);
}

TEST(Joint, ADriveThatIsSilentGetsNoTorque) {
  Joint joint;
  EXPECT_EQ(joint.command({}, kNothing, kKp, kKd).mode, static_cast<uint8_t>(Mode::kIdle));
}

TEST(Joint, NothingThatIsNotANumberGetsOut) {
  Joint joint;
  Wish wish;
  wish.position = wish.velocity = wish.effort = wish.kp = wish.kd = std::numeric_limits<double>::infinity();
  const auto out = joint.command(wish, 0.1, kKp, kKd);
  for (const float v : {out.position, out.velocity, out.torque, out.kp, out.kd}) EXPECT_TRUE(std::isfinite(v));
}

}  // namespace
