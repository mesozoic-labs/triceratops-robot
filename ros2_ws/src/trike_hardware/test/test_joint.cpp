// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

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
  explicit Leg(double fastest = 0.0, std::size_t count = 1, bool started_long_ago = true)
      : usual{kKp, kKd, fastest}, joints(count) {
    joints.begin();
    if (!started_long_ago) return;
    for (std::size_t i = 0; i < count; ++i) joints.greet(i);
    const std::vector<double> silent(count, kNothing);
    for (double t = 0.0; t < Joints::kRest + kCycle; t += kCycle) all(std::vector<Wish>(count), silent);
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

// The controller manager needs a moment after the start of the drives until it switches the controller on.
struct Fresh : Leg {
  explicit Fresh(double here = 0.0) : Leg(1.5, 1, false) {
    for (int i = 0; i < 40; ++i) one({}, here);
    take_over(here);
  }
  // What the joint is told after `time` s in which somebody commands this.
  float after(double time, double wish, double here = 0.0) {
    float told = 0.0F;
    for (double t = 0.0; t < time; t += kCycle) told = one(at(wish), here).position;
    return told;
  }
  bool stirred() const {
    std::size_t joint = 9;
    return joints.stirred(joint) && joint == 0;
  }
};

TEST(Joint, ForTheFirstSecondsEveryJointHolds) {
  Fresh leg;
  EXPECT_FLOAT_EQ(leg.after(Joints::kRest - 0.1, 0.005), 0.0F);
  EXPECT_TRUE(leg.joints.rests());
  EXPECT_FLOAT_EQ(leg.after(0.2, 0.005), 0.005F);
  EXPECT_FALSE(leg.joints.rests());
  EXPECT_FLOAT_EQ(leg.after(0.5, 0.4), 0.4F);  // and now anybody may move it
  EXPECT_FALSE(leg.stirred());
}

// On a slow computer it takes long until a controller is switched on, and only then can a program move a joint.
TEST(Joint, TheSecondsBeginWithTheFirstController) {
  Leg leg(1.5, 1, false);
  for (int i = 0; i < 6000; ++i) leg.one({}, 0.0);
  EXPECT_TRUE(leg.joints.rests());
  leg.take_over(0.0);
  for (int i = 0; i < 490; ++i) EXPECT_FLOAT_EQ(leg.one(at(0.005), 0.0).position, 0.0F);
  EXPECT_TRUE(leg.joints.rests());
  leg.one(at(0.4), 0.0);
  std::size_t joint = 9;
  EXPECT_TRUE(leg.joints.stirred(joint));
}

// Under load a joint sags a little until the leg controller takes over, and that one holds it there.
TEST(Joint, ATargetThatStaysBesideTheJointIsNoMotion) {
  Fresh leg(0.1);
  leg.take_over(0.07);
  EXPECT_FLOAT_EQ(leg.after(Joints::kRest - 0.1, 0.07, 0.07), 0.1F);
  EXPECT_FLOAT_EQ(leg.after(0.2, 0.07, 0.07), 0.07F);
  EXPECT_FALSE(leg.stirred());
}

TEST(Joint, WhoeverMovesAJointMeanwhileIsNotHeardUntilTheDrivesStartAnew) {
  for (const double way : {0.011, -0.5}) {
    Fresh leg;
    leg.after(4.0, 0.0);
    EXPECT_FLOAT_EQ(leg.after(0.02, way), 0.0F);
    EXPECT_TRUE(leg.stirred());
    EXPECT_FLOAT_EQ(leg.after(9.0, way), 0.0F);
    leg.take_over(0.0);  // nor is anybody else
    EXPECT_FLOAT_EQ(leg.after(9.0, 0.005), 0.0F);
    leg.joints.begin();
    EXPECT_FALSE(leg.stirred());
    leg.take_over(0.0);
    EXPECT_FLOAT_EQ(leg.after(Joints::kRest + 0.1, 0.005), 0.005F);
  }
}

// Mostly the driver looks for the first time when the leg controller has already said where it holds. A motion that is
// too fast to be heard would then look like silence.
TEST(Joint, AMotionThatNobodyHearsIsAMotionAllTheSame) {
  for (const double way : {-0.024, 0.024, 1.0}) {  // rad for each cycle
    Leg leg(1.5, 1, false);
    for (int i = 0; i < 40; ++i) leg.one({}, 0.3);
    leg.joints.greet(0);
    std::size_t joint = 9;
    for (int i = 0; i < 300; ++i) leg.one(at(0.3, 0.0), 0.3);
    EXPECT_FALSE(leg.joints.stirred(joint));
    for (int i = 1; i < 20; ++i) EXPECT_FLOAT_EQ(leg.one(at(0.3 + i * way, 100.0 * way), 0.3).position, 0.3F);
    EXPECT_TRUE(leg.joints.stirred(joint));
  }
}

// It says nothing until a message comes, and that one lies beside the joint.
TEST(Joint, WhoeverBeginsBesideTheJointWantsToMoveIt) {
  Leg leg(1.5, 1, false);
  for (int i = 0; i < 40; ++i) leg.one({}, 0.3);
  leg.joints.greet(0);
  std::size_t joint = 9;
  for (int i = 0; i < 100; ++i) leg.one({}, 0.3);
  EXPECT_FALSE(leg.joints.stirred(joint));
  for (int i = 0; i < 1000; ++i) EXPECT_FLOAT_EQ(leg.one(at(0.32), 0.3).position, 0.3F);
  EXPECT_TRUE(leg.joints.stirred(joint));
}

// The leg still swings when the drives start. The controller reads an angle, and a moment later the joint is elsewhere.
TEST(Joint, ALegThatStillSwingsIsNoMotion) {
  Leg leg(1.5, 1, false);
  const auto swing = [](int i) { return 0.3 * std::exp(-0.02 * i) * std::cos(0.1 * i); };  // up to 3 rad/s
  for (const int late : {1, 5}) {  // cycles until the first word of the controller
    leg.joints.begin();
    int i = 0;
    while (i < 5) leg.one({}, swing(i)), ++i;
    leg.joints.greet(0);
    const double read = swing(i - 1);  // just before the change-over is through
    for (int k = 0; k < late; ++k) leg.one({}, swing(i)), ++i;
    for (int k = 0; k < 600; ++k) leg.one(at(read), swing(i)), ++i;
    std::size_t joint = 9;
    EXPECT_FALSE(leg.joints.stirred(joint)) << late;
    EXPECT_FALSE(leg.joints.rests());
  }
}

// A controller that was still switched on when the drives started. Its command may be as old as it likes, or near.
TEST(Joint, NobodyFromBeforeTheStartIsHeard) {
  Leg leg(1.5, 1, false);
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

// A force pushes a joint past its target, and without a spring a speed runs away with it.
TEST(Joint, NoOtherWayIsFasterThanAllowed) {
  Leg leg(1.5);
  leg.take_over(0.0);
  Wish wish = at(0.0, 8.0);
  wish.effort = -10.0;
  leg.one(wish, 0.0);
  EXPECT_FLOAT_EQ(leg.one(wish, 0.0).velocity, 1.5F);
  EXPECT_FLOAT_EQ(leg.one(wish, 0.0).torque, -3.0F);
  for (const double soft : {0.0, 20.0, 149.0}) {
    wish.kp = soft;
    wish.kd = 1.0;
    const auto out = leg.one(wish, 0.0);
    EXPECT_FLOAT_EQ(out.kp, static_cast<float>(soft));
    EXPECT_FLOAT_EQ(out.kd, 1.0F);
    EXPECT_FLOAT_EQ(out.velocity, 0.0F);
    EXPECT_FLOAT_EQ(out.torque, 0.0F);
  }
}

// The target of a soft spring runs far away from a joint that something holds. A stiff one there would be a whip.
TEST(Joint, ASpringThatGetsStiffDoesNotPullAtOnce) {
  Leg leg(1.5);
  leg.take_over(0.0);
  Wish wish = at(1.0);
  wish.kp = 3.0;
  float force = 0.0F;
  for (int i = 0; i < 100; ++i) force = 3.0F * leg.one(wish, 0.0).position;
  EXPECT_NEAR(force, 3.0F, 0.01F);
  wish.kp = kKp;
  for (int i = 1; i < 5; ++i) {
    const auto out = leg.one(wish, 0.0);
    EXPECT_LE(out.kp * out.position, force + i * kKp * 1.5 * kCycle + 0.01);
  }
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
