// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Small helpers for motion: limits, easing and chance.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace head {

constexpr float limit(float value, float low, float high) { return value < low ? low : value > high ? high : value; }

constexpr float mix(float from, float to, float share) { return from + (to - from) * share; }

// 0 to 1 with a gentle start and a gentle end.
constexpr float ease(float x) {
  x = limit(x, 0.0F, 1.0F);
  return x * x * x * (x * (6.0F * x - 15.0F) + 10.0F);
}

// Moves `value` toward `goal` by at most `step`.
constexpr float approach(float value, float goal, float step) {
  return goal > value + step ? value + step : goal < value - step ? value - step : goal;
}

// Share by which a value follows its goal within `dt` when it covers 63 % of the way in `time`.
inline float follow(float dt, float time) { return time > 0.0F ? 1.0F - std::exp(-dt / time) : 1.0F; }

// Follows a goal like a living thing: it starts softly, is fast in the middle and arrives slowly. `time` is about how
// long it needs for most of the way.
class Glide {
 public:
  void set(float value) { soft_ = value_ = value, speed_ = 0.0F; }
  float value() const { return value_; }
  float speed() const { return speed_; }

  float step(float goal, float time, float dt) {
    const float rate = 5.5F / std::max(time, 0.02F);
    const float share = 1.0F - std::exp(-rate * dt);
    soft_ += (goal - soft_) * share;
    // Critically damped, solved exactly, so that any time step is stable
    const float away = value_ - soft_;
    const float push = (speed_ + rate * away) * dt;
    const float fade = std::exp(-rate * dt);
    value_ = soft_ + (away + push) * fade;
    speed_ = (speed_ - rate * push) * fade;
    return value_;
  }

 private:
  float soft_ = 0.0F, value_ = 0.0F, speed_ = 0.0F;
};

// Chance (xorshift32). The same seed gives the same life, which the tests need. Seeds that differ by one bit give
// another life from the first number on: that is what the shifts and products of stir() are for (the last steps of
// MurmurHash3).
class Chance {
 public:
  explicit Chance(uint32_t seed = 1) { stir(seed); }

  void stir(uint32_t noise) {
    state_ ^= noise;
    state_ = (state_ ^ (state_ >> 16)) * 0x85EBCA6BU;
    state_ = (state_ ^ (state_ >> 13)) * 0xC2B2AE35U;
    state_ ^= state_ >> 16;
    if (state_ == 0) state_ = 1;
  }
  float share() {  // 0 to 1
    state_ ^= state_ << 13;
    state_ ^= state_ >> 17;
    state_ ^= state_ << 5;
    return static_cast<float>(state_ >> 8) * (1.0F / 16777216.0F);
  }
  float between(float low, float high) { return mix(low, high, share()); }
  float around_zero() { return share() + share() - 1.0F; }  // -1 to 1, mostly near 0
  bool happens(float probability) { return share() < probability; }

  // A waiting time with this average: often shorter, now and then much longer, never the same twice.
  float wait(float average) { return average * (0.35F - 0.65F * std::log(std::max(share(), 0.02F))); }

 private:
  uint32_t state_ = 0;
};

}  // namespace head
