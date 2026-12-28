// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// From wishes to safe angles: range, forbidden corners, speed and acceleration. And how a joint finds its hard stop.
#pragma once

#include <array>
#include <cstddef>

#include "head/config.hpp"
#include "head/tools.hpp"

namespace head {

using Angles = std::array<float, kJoints>;  // degrees, in the order of the joint table

// Angle of the servo for an angle of the joint, both measured from where the joint stands at zero, and back.
float servo_angle(std::size_t joint, float angle);
float joint_angle(std::size_t joint, float servo);

// Moves targets toward wishes and never lets them leave what is allowed. It is the only way to the servos.
class Motion {
 public:
  // The joint stands here, at rest.
  void set(std::size_t joint, float angle) {
    target_[joint] = angle;
    speed_[joint] = acceleration_[joint] = 0.0F;
  }

  // Front legs stand beside the head. Then the turn counts as well, see `guard` in robot/expression.yaml.
  void beside_legs(bool yes) { legs_ = yes; }

  // One step of `dt` seconds. `actual` is where the joints really are and `known` whether that can be trusted. A joint
  // that is not known counts as standing at its worst place. fastest: degrees per second, at most those of the joint.
  void step(const Angles& wish, const Angles& actual, const std::array<bool, kJoints>& known, const Angles& fastest,
            float dt);

  float target(std::size_t joint) const { return target_[joint]; }
  float speed(std::size_t joint) const { return speed_[joint]; }
  float acceleration(std::size_t joint) const { return acceleration_[joint]; }
  bool out_of_range(std::size_t joint) const { return out_of_range_[joint]; }  // the wish was
  bool guarded() const { return guarded_; }                                    // a corner held something back
  bool slowed() const { return slowed_; }                                      // the wish was too fast

 private:
  // What `guard` leaves for one angle while the others are so far from the middle (degrees, never below zero)
  float room_down(float jaw_or_down, float turn) const;  // for the jaw or for the nod down, each beside the other
  float room_up(float tilt, float turn) const;           // for the nod up
  float room_tilt(float up, float turn) const;
  float room_turn(float down, float jaw, float up, float tilt) const;
  void advance(std::size_t joint, float goal, float low, float high, float fastest, float dt);

  Angles target_{}, speed_{}, acceleration_{};
  std::array<bool, kJoints> out_of_range_{};
  bool legs_ = false, guarded_ = false, slowed_ = false;
};

// Moves one joint slowly and weakly against a hard stop. Works in servo angles.
class StopFinder {
 public:
  enum class Result { kGoing, kFound, kFailed };

  void start(std::size_t joint, float servo, bool high);  // which stop
  Result step(float servo, float speed, float dt);

  bool high() const { return high_; }
  float aim() const { return aim_; }
  float middle() const { return middle_; }  // the servo's angle at which the joint stands at zero, as this stop says

 private:
  std::size_t joint_ = 0;
  bool high_ = false;
  float aim_ = 0.0F, start_ = 0.0F, blocked_time_ = 0.0F, middle_ = 0.0F;
};

}  // namespace head
