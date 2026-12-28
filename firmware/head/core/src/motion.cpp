// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/motion.hpp"

#include <cmath>

namespace head {
namespace {

constexpr std::size_t kPitch = at(Joint::kNeckPitch), kYaw = at(Joint::kNeckYaw), kRoll = at(Joint::kNeckRoll),
                      kJaw = at(Joint::kJaw);
static_assert(kPitch < kJaw && kYaw < kJaw && kRoll < kJaw, "the neck comes first in the table of the joints");
constexpr float kBraking = 1.5F;  // times the acceleration of the quickest gesture

float along(const JointConfig& c, float x, float DrivePoint::*from, float DrivePoint::*to) {
  const bool rising = c.drive[c.points - 1U].*from > c.drive[0].*from;
  std::size_t i = 1;
  while (i + 1 < c.points && (x > c.drive[i].*from) == rising) ++i;
  const DrivePoint &a = c.drive[i - 1], &b = c.drive[i];
  return a.*to + (x - a.*from) * (b.*to - a.*to) / (b.*from - a.*from);
}

}  // namespace

float servo_angle(std::size_t joint, float angle) {
  return along(kJoint[joint], angle, &DrivePoint::joint, &DrivePoint::servo);
}
float joint_angle(std::size_t joint, float servo) {
  return along(kJoint[joint], servo, &DrivePoint::servo, &DrivePoint::joint);
}

void Motion::step(const Angles& wish, const Angles& actual, const std::array<bool, kJoints>& known,
                  const Angles& fastest, float dt) {
  Angles low{}, high{}, goal{};
  for (std::size_t i = 0; i < kJoints; ++i) {
    low[i] = kJoint[i].low;
    high[i] = kJoint[i].high;
    goal[i] = std::isfinite(wish[i]) ? limit(wish[i], low[i], high[i]) : target_[i];
    out_of_range_[i] = !(wish[i] >= low[i] - 0.05F && wish[i] <= high[i] + 0.05F);
  }

  // The wishes. The turn goes where it shall, the nod takes what is left, and then jaw and tilt
  const Angles asked = goal;
  const auto down = [](float pitch) { return std::max(0.0F, pitch); };
  const auto up = [](float pitch) { return std::max(0.0F, -pitch); };
  const float turned = std::abs(goal[kYaw]);
  goal[kPitch] = limit(goal[kPitch], -room_up(0.0F, turned), room_down(0.0F, turned));
  goal[kJaw] = std::min(goal[kJaw], room_down(down(goal[kPitch]), turned));
  const float tilt_most = room_tilt(up(goal[kPitch]), turned);
  goal[kRoll] = limit(goal[kRoll], -tilt_most, tilt_most);
  guarded_ = false;
  for (std::size_t i : {kPitch, kRoll, kJaw}) guarded_ |= std::abs(goal[i] - asked[i]) > 0.05F;

  // The way there, in the same order: each waits until the others have made room. What counts is the worse of target
  // and real angle, and a joint that is moving counts as standing where it can come to rest.
  const auto rests = [&](std::size_t i) {
    return target_[i] + speed_[i] * std::abs(speed_[i]) / (2.0F * kBraking * kJoint[i].acceleration);
  };
  const auto worst_high = [&](std::size_t i) {
    return known[i] ? std::max({actual[i], target_[i], rests(i)}) : kJoint[i].stop_high;
  };
  const auto worst_low = [&](std::size_t i) {
    return known[i] ? std::min({actual[i], target_[i], rests(i)}) : kJoint[i].stop_low;
  };
  const auto worst = [&](std::size_t i) { return std::max(worst_high(i), -worst_low(i)); };
  const auto advance_inside = [&](std::size_t i, float lowest, float highest) {
    advance(i, goal[i], std::max(low[i], lowest), std::min(high[i], highest), fastest[i], dt);
  };
  slowed_ = false;
  const float open = std::max(0.0F, worst_high(kJaw)), tilt = worst(kRoll);
  const float turn_most = room_turn(down(worst_high(kPitch)), open, up(worst_low(kPitch)), tilt);
  advance_inside(kYaw, -turn_most, turn_most);
  const float turn = worst(kYaw);
  advance_inside(kPitch, -room_up(tilt, turn), room_down(open, turn));
  const float roll_most = room_tilt(up(worst_low(kPitch)), turn);
  advance_inside(kRoll, -roll_most, roll_most);
  advance_inside(kJaw, low[kJaw], std::max(low[kJaw], room_down(down(worst_high(kPitch)), turn)));
  for (std::size_t i = kJaw + 1; i < kJoints; ++i) advance_inside(i, low[i], high[i]);
}

// The sums of `guard`. The first of each kind holds always, the second one only beside front legs.
float Motion::room_down(float other, float turn) const {
  const float always = kNoseDownPlusJaw - other, legs = kNoseDownPlusJawPlusHalfTurn - other - 0.5F * turn;
  return std::max(0.0F, legs_ ? std::min(always, legs) : always);
}

float Motion::room_up(float tilt, float turn) const {
  const float always = 0.5F * (kTwiceNoseUpPlusTilt - tilt), legs = kNoseUpPlusTiltPlusHalfTurn - tilt - 0.5F * turn;
  return std::max(0.0F, legs_ ? std::min(always, legs) : always);
}

float Motion::room_tilt(float up, float turn) const {
  const float always = kTwiceNoseUpPlusTilt - 2.0F * up, legs = kNoseUpPlusTiltPlusHalfTurn - up - 0.5F * turn;
  return std::max(0.0F, legs_ ? std::min(always, legs) : always);
}

float Motion::room_turn(float down, float jaw, float up, float tilt) const {
  if (!legs_) return kJoint[kYaw].stop_high;
  const float chin = kNoseDownPlusJawPlusHalfTurn - down - jaw, frill = kNoseUpPlusTiltPlusHalfTurn - up - tilt;
  return 2.0F * std::max(0.0F, std::min(chin, frill));
}

// One joint: it starts as quickly as it may and arrives softly. That looks alive, and a servo that was late at the
// start and hurries after its goal does not shoot past the end.
void Motion::advance(std::size_t i, float goal, float low, float high, float fastest, float dt) {
  const JointConfig& c = kJoint[i];
  const float most = std::min(fastest, c.speed), share = most / c.speed;
  const float steepest = c.acceleration * std::max(share * share, 0.05F);
  const float away = limit(goal, low, high) - target_[i];
  const float brake = std::sqrt(0.8F * steepest * std::abs(away));
  float speed = std::min({most, brake, std::abs(away) / dt});
  if (away < 0.0F) speed = -speed;
  // It may always brake as hard as the joint can
  const bool braking = std::abs(speed) < std::abs(speed_[i]) || speed * speed_[i] < 0.0F;
  const float change = (braking ? kBraking * c.acceleration : steepest) * dt;
  speed = approach(speed_[i], speed, change);
  slowed_ |= std::abs(goal - target_[i]) > c.speed * 0.15F && std::abs(speed) >= 0.98F * most;
  float next = target_[i] + speed * dt;
  // It stops at its goal if it is slow enough. If the goal has jumped too near, it goes past and comes back
  const bool past = away >= 0.0F ? speed * dt > away : speed * dt < away;
  if (past && std::abs(speed) <= 2.0F * change) next = target_[i] + away;
  next = limit(next, c.low, c.high);
  const float most_change = kBraking * c.acceleration;
  acceleration_[i] = limit(((next - target_[i]) / dt - speed_[i]) / dt, -most_change, most_change);
  speed_[i] = (next - target_[i]) / dt;
  target_[i] = next;
}

// --- Hard stops ------------------------------------------------------------------------------------------------------

void StopFinder::start(std::size_t joint, float servo, bool high) {
  *this = {};
  joint_ = joint;
  high_ = high;
  aim_ = start_ = servo;
}

StopFinder::Result StopFinder::step(float servo, float speed, float dt) {
  using namespace safety::find;
  const JointConfig& c = kJoint[joint_];
  const float at_low = servo_angle(joint_, c.stop_low), at_high = servo_angle(joint_, c.stop_high);
  const float whole = std::abs(at_high - at_low);
  const float toward = (at_high > at_low) == high_ ? 1.0F : -1.0F;
  // The aim runs ahead of the joint, but not far, so that the servo never pushes with more than it needs to
  aim_ += toward * c.find_speed * whole / (c.stop_high - c.stop_low) * dt;
  aim_ = limit(aim_, servo - 1.6F * kBehind, servo + 1.6F * kBehind);

  const bool standing = std::abs(aim_ - servo) >= kBehind && std::abs(speed) < 6.0F;
  blocked_time_ = standing ? blocked_time_ + dt : 0.0F;
  if (blocked_time_ >= kTime) {
    middle_ = servo - (high_ ? at_high : at_low);
    return Result::kFound;
  }
  const float most = whole * (1.0F + kTravelError) + kTravelErrorDeg + 5.0F;
  return std::abs(servo - start_) > most ? Result::kFailed : Result::kGoing;
}

}  // namespace head
