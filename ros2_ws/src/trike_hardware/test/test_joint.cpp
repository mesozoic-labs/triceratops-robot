#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "trike_hardware/joint.hpp"

using trike_hardware::Joints;
using trike_hardware::kNothing;
using trike_hardware::Usual;
using trike_hardware::Wish;
using trike::link::Mode;
using trike::link::SlotCommand;

namespace {

constexpr double kKp = 150.0, kKd = 5.0, kCycle = 0.01;

Wish at(double position, double velocity = kNothing) {
  Wish wish;
  wish.position = position;
  wish.velocity = velocity;
  return wish;
}

// The joints of one leg, and a controller loop around them.
struct Leg {
  explicit Leg(double fastest = 0.0, std::size_t count = 1) : usual{kKp, kKd, fastest}, joints(count) {
    joints.begin();
  }
  std::vector<SlotCommand> all(const std::vector<Wish>& wishes, const std::vector<double>& measured,
                               double time = kCycle) {
    std::vector<SlotCommand> out(wishes.size());
    joints.command(wishes, measured, usual, time, [&](std::size_t i, const SlotCommand& slot) { out[i] = slot; });
    return out;
  }
  SlotCommand one(const Wish& wish, double measured, double time = kCycle) {
    return all({wish}, {measured}, time)[0];
  }
  // Somebody switches a controller on. It begins where the joint is.
  void take_over(double here) {
    joints.greet(0);
    one({}, here);
    one(at(here), here);
  }
  bool waits() const {
    std::size_t joint = 0;
    return joints.far(joint) > 0.0;
  }

  Usual usual;
  Joints joints;
};

TEST(Joint, PassesACommandOn) {
  Leg leg;
  leg.take_over(0.3);
  Wish wish = at(0.4, -1.0);
  wish.effort = 2.0;
  wish.kp = 60.0;
  wish.kd = 3.0;
  const auto out = leg.one(wish, 0.3);
  EXPECT_FLOAT_EQ(out.position, 0.4F);
  EXPECT_FLOAT_EQ(out.velocity, -1.0F);
  EXPECT_FLOAT_EQ(out.torque, 2.0F);
  EXPECT_FLOAT_EQ(out.kp, 60.0F);
  EXPECT_FLOAT_EQ(out.kd, 3.0F);
  EXPECT_EQ(out.mode, static_cast<uint8_t>(Mode::kImpedance));
}

TEST(Joint, FillsInWhatNobodyCommands) {
  Leg leg;
  leg.take_over(0.3);
  const auto out = leg.one(at(0.3), 0.1);
  EXPECT_FLOAT_EQ(out.velocity, 0.0F);
  EXPECT_FLOAT_EQ(out.torque, 0.0F);
  EXPECT_FLOAT_EQ(out.kp, 150.0F);
  EXPECT_FLOAT_EQ(out.kd, 5.0F);
}

// "Here" is where the joint was when the commands stopped. If it followed the joint, the leg would slowly sink.
TEST(Joint, NothingMeansStayWhereYouWere) {
  Leg leg;
  EXPECT_FLOAT_EQ(leg.one({}, 0.10).position, 0.10F);
  EXPECT_FLOAT_EQ(leg.one({}, 0.13).position, 0.10F);
  leg.take_over(0.10);
  EXPECT_FLOAT_EQ(leg.one(at(0.5), 0.48).position, 0.5F);
  EXPECT_FLOAT_EQ(leg.one({}, 0.48).position, 0.48F);
  leg.joints.begin();
  EXPECT_FLOAT_EQ(leg.one({}, 0.20).position, 0.20F);
}

TEST(Joint, ASpeedWithoutAPositionDoesNotPull) {
  Leg leg;
  leg.take_over(0.1);
  Wish wish;
  wish.velocity = 1.0;
  EXPECT_FLOAT_EQ(leg.one(wish, 0.1).velocity, 0.0F);
  wish.kp = 0.0;  // somebody who means it
  EXPECT_FLOAT_EQ(leg.one(wish, 0.1).velocity, 1.0F);
}

TEST(Joint, ADriveThatIsSilentGetsNoTorque) {
  Leg leg;
  EXPECT_EQ(leg.one({}, kNothing).mode, static_cast<uint8_t>(Mode::kIdle));
}

TEST(Joint, NothingThatIsNotANumberGetsOut) {
  for (const double bad : {std::numeric_limits<double>::infinity(), kNothing}) {
    for (const bool open : {false, true}) {
      Leg leg;
      if (open) leg.take_over(0.1);
      Wish wish;
      wish.position = wish.velocity = wish.effort = wish.kp = wish.kd = bad;
      const auto out = leg.one(wish, 0.1);
      for (const float v : {out.position, out.velocity, out.torque, out.kp, out.kd}) EXPECT_TRUE(std::isfinite(v));
      EXPECT_FLOAT_EQ(out.position, 0.1F);
    }
  }
}

// --- who may move a joint, and from when on --------------------------------------------------------------------------

// A controller that was still switched on when the drives started. Its command may be as old as it likes, or near.
TEST(Joint, NobodyFromBeforeTheStartIsHeard) {
  Leg leg;
  for (int i = 0; i < 300; ++i) EXPECT_FLOAT_EQ(leg.one(at(1.1), 0.0).position, 0.0F);
  for (int i = 0; i < 300; ++i) EXPECT_FLOAT_EQ(leg.one(at(0.05), 0.0).position, 0.0F);
  EXPECT_TRUE(leg.joints.too_early());
}

TEST(Joint, ANewControllerHasToBeginWhereTheJointIs) {
  Leg leg;
  leg.one({}, 0.0);
  leg.joints.greet(0);
  leg.one({}, 0.0);
  for (const double far : {1.1, -0.2, 0.16}) {
    EXPECT_FLOAT_EQ(leg.one(at(far), 0.0).position, 0.0F);
    EXPECT_TRUE(leg.waits());
  }
  float target = 0.0F;
  for (int i = 0; i < 20; ++i) target = leg.one(at(0.1), 0.0).position;
  EXPECT_FLOAT_EQ(target, 0.1F);
  EXPECT_FALSE(leg.waits());
}

TEST(Joint, ANewControllerHasToBeginGently) {
  Wish loud = at(0.0), fast = at(0.0), hard;
  loud.effort = 4.0;
  fast.velocity = 3.0;
  hard.effort = -10.0;  // a force and nothing else
  for (const Wish& wish : {loud, fast, hard}) {
    Leg leg;
    leg.joints.greet(0);
    leg.one({}, 0.0);
    const auto out = leg.one(wish, 0.0);
    EXPECT_FLOAT_EQ(out.torque, 0.0F);
    EXPECT_FLOAT_EQ(out.velocity, 0.0F);
  }
}

// A policy that still walks: one joint after the other comes near. None may start alone.
TEST(Joint, AllJointsOfAControllerOrNone) {
  Leg leg(0.0, 3);
  const std::vector<double> here{0.0, 0.0, 0.0};
  leg.all({{}, {}, {}}, here);
  leg.joints.greet(0);
  leg.joints.greet(1);
  leg.all({{}, {}, {}}, here);
  auto out = leg.all({at(0.01), at(0.5), {}}, here);
  EXPECT_FLOAT_EQ(out[0].position, 0.0F);
  EXPECT_FLOAT_EQ(out[1].position, 0.0F);
  out = leg.all({at(0.01), at(0.01), {}}, here);
  EXPECT_FLOAT_EQ(out[0].position, 0.01F);
  EXPECT_FLOAT_EQ(out[1].position, 0.01F);
  EXPECT_FLOAT_EQ(out[2].position, 0.0F);
}

// The interfaces keep the last word of the controller before. It lies where the joint is, but the new one has not
// spoken yet.
TEST(Joint, TheLastWordOfTheOldControllerDoesNotOpenTheDoor) {
  Leg leg;
  leg.take_over(0.0);
  EXPECT_FLOAT_EQ(leg.one(at(0.05, 0.3), 0.04).position, 0.05F);
  leg.joints.greet(0);
  // As it switches off, the old controller sets its speed to zero.
  for (int i = 0; i < 5; ++i) EXPECT_FLOAT_EQ(leg.one(at(0.05, 0.0), 0.02).position, 0.05F);  // and nothing sags
  for (int i = 0; i < 5; ++i) EXPECT_FLOAT_EQ(leg.one(at(-1.0), 0.02).position, 0.05F);
  EXPECT_TRUE(leg.waits());
}

TEST(Joint, ATargetNeverRunsFasterThanAllowed) {
  Leg leg(1.5);
  leg.take_over(0.0);
  float before = 0.0F;
  for (int i = 0; i < 50; ++i) {
    const auto out = leg.one(at(-3.0, -8.0), 0.0);
    EXPECT_LE(before - out.position, 1.5 * kCycle + 1e-5);
    EXPECT_LE(std::abs(out.velocity), 1.5F);
    before = out.position;
  }
  EXPECT_NEAR(before, -0.75F, 1e-3F);
}

// Without a limit, for a policy that walks: the first way to its target is still slow, everything after that is not.
TEST(Joint, WithoutALimitOnlyTheBeginningIsSlow) {
  Leg leg;
  leg.one({}, 0.0);
  leg.joints.greet(0);
  leg.one({}, 0.0);
  EXPECT_NEAR(leg.one(at(0.1), 0.0).position, 0.015F, 1e-5F);
  for (int i = 0; i < 10; ++i) leg.one(at(0.1), 0.0);
  EXPECT_FLOAT_EQ(leg.one(at(-0.3), 0.1).position, -0.3F);
}

}  // namespace
