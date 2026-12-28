// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Targets stay inside what is allowed, whatever is asked.
#include "bench.hpp"

using namespace head;
using namespace head::sim;

namespace {

// The largest sums of `guard` in robot/expression.yaml that came up
struct Sums {
  float down_jaw = -100.0F, up_up_tilt = -100.0F, down_jaw_half = -100.0F, up_tilt_half = -100.0F;
  void add(const Angles& a) {
    const float down = std::max(0.0F, a[kPitch]), up = std::max(0.0F, -a[kPitch]);
    const float half = 0.5F * std::abs(a[kYaw]), tilt = std::abs(a[kRoll]);
    down_jaw = std::max(down_jaw, down + a[kJaw]);
    up_up_tilt = std::max(up_up_tilt, 2.0F * up + tilt);
    down_jaw_half = std::max(down_jaw_half, down + a[kJaw] + half);
    up_tilt_half = std::max(up_tilt_half, up + tilt + half);
  }
};

// The same angles inside the guard, worked out in another way than the firmware does: one small step after the other,
// jaw and tilt first
Angles with_room(Angles a, bool legs) {
  const auto fits = [&](bool chin) {
    Sums s;
    s.add(a);
    if (chin) return s.down_jaw <= kNoseDownPlusJaw && !(legs && s.down_jaw_half > kNoseDownPlusJawPlusHalfTurn);
    return s.up_up_tilt <= kTwiceNoseUpPlusTilt && !(legs && s.up_tilt_half > kNoseUpPlusTiltPlusHalfTurn);
  };
  constexpr float kBit = 0.01F;
  while (!fits(true)) (a[kJaw] > 0.0F ? a[kJaw] : a[kPitch]) -= kBit;
  while (!fits(false)) {
    if (std::abs(a[kRoll]) > kBit) a[kRoll] -= std::copysign(kBit, a[kRoll]);
    else a[kPitch] += kBit;
  }
  return a;
}

}  // namespace

TEST_SUITE("motion") {
  TEST_CASE("servo and joint angles are each other's inverse") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      for (float a = kJoint[i].stop_low; a <= kJoint[i].stop_high; a += 0.7F) {
        CHECK(joint_angle(i, servo_angle(i, a)) == doctest::Approx(a).epsilon(0.001));
      }
    }
  }

  TEST_CASE("wild wishes never lead out of range, into a forbidden corner, or too fast") {
    for (const bool legs : {false, true}) {
      CAPTURE(legs);
      Chance chance(11);
      Motion motion;
      motion.beside_legs(legs);
      std::array<bool, kJoints> known{};
      known.fill(true);
      Angles actual{}, wish{}, fastest{};
      for (std::size_t i = 0; i < kJoints; ++i) fastest[i] = kJoint[i].speed;
      Sums worst{};
      float faster = 0.0F, outside = 0.0F, jump = 0.0F;
      Angles speed{};
      for (int step = 0; step < 200000; ++step) {
        if (step % 13 == 0) {
          for (std::size_t i = 0; i < kJoints; ++i) {
            wish[i] = chance.happens(0.02F) ? NAN : chance.happens(0.02F) ? 1e30F : chance.between(-90.0F, 90.0F);
          }
        }
        motion.step(wish, actual, known, fastest, 0.01F);
        for (std::size_t i = 0; i < kJoints; ++i) {
          const float t = motion.target(i);
          outside = std::max({outside, kJoint[i].low - t, t - kJoint[i].high});
          faster = std::max(faster, std::abs(t - actual[i]) / 0.01F / kJoint[i].speed);
          jump = std::max(jump, std::abs(motion.speed(i) - speed[i]) / 0.01F / kJoint[i].acceleration);
          speed[i] = motion.speed(i);
          actual[i] = t;
        }
        worst.add(actual);
      }
      CHECK(outside <= 0.001F);
      CHECK(faster <= 1.001F);
      CHECK(jump <= 4.6F);  // brakes harder than it starts, and the last bit at the goal comes on top
      CHECK(worst.down_jaw <= kNoseDownPlusJaw + 0.01F);
      CHECK(worst.up_up_tilt <= kTwiceNoseUpPlusTilt + 0.01F);
      if (legs) {
        CHECK(worst.down_jaw_half <= kNoseDownPlusJawPlusHalfTurn + 0.01F);
        CHECK(worst.up_tilt_half <= kNoseUpPlusTiltPlusHalfTurn + 0.01F);
      } else {
        CHECK(worst.down_jaw_half > 40.0F);  // on the stand nobody holds it back there
      }
    }
  }

  TEST_CASE("from everywhere to everywhere: jaw and tilt give way first, then the nod, and nobody waits for ever") {
    for (const bool legs : {false, true}) {
      Chance chance(legs ? 5 : 6);
      std::array<bool, kJoints> known{};
      known.fill(true);
      Angles fastest{};
      for (std::size_t i = 0; i < kJoints; ++i) fastest[i] = kJoint[i].speed;
      float off = 0.0F, slowest = 0.0F;
      Sums worst{};
      for (int n = 0; n < 3000; ++n) {
        CAPTURE(n);
        Motion motion;
        motion.beside_legs(legs);
        Angles actual{}, wish{};
        for (std::size_t i = 0; i < kJoints; ++i) {
          actual[i] = chance.between(kJoint[i].low, kJoint[i].high);
          wish[i] = chance.between(kJoint[i].low, kJoint[i].high);
        }
        actual = with_room(actual, legs);
        const Angles goal = with_room(wish, legs);
        for (std::size_t i = 0; i < kJoints; ++i) motion.set(i, actual[i]);
        float time = 0.0F;
        for (int step = 0; step < 400; ++step) {
          motion.step(wish, actual, known, fastest, 0.01F);
          for (std::size_t i = 0; i < kJoints; ++i) {
            actual[i] = motion.target(i);
            if (std::abs(actual[i] - goal[i]) > 0.5F) time = 0.01F * static_cast<float>(step);
          }
          worst.add(actual);
        }
        slowest = std::max(slowest, time);
        for (std::size_t i = 0; i < kJoints; ++i) off = std::max(off, std::abs(actual[i] - goal[i]));
      }
      CHECK(off < 0.05F);
      CHECK(slowest < 2.0F);
      CHECK(worst.down_jaw <= kNoseDownPlusJaw + 0.02F);
      CHECK(worst.up_up_tilt <= kTwiceNoseUpPlusTilt + 0.02F);
      if (legs) CHECK(worst.down_jaw_half <= kNoseDownPlusJawPlusHalfTurn + 0.02F);
      if (legs) CHECK(worst.up_tilt_half <= kNoseUpPlusTiltPlusHalfTurn + 0.02F);
    }
  }

  TEST_CASE("a joint that nobody knows counts as standing at its worst place") {
    const auto reaches = [](std::size_t unknown, std::size_t joint, float wanted, bool legs) {
      Motion motion;
      motion.beside_legs(legs);
      std::array<bool, kJoints> known{};
      known.fill(true);
      known[unknown] = false;
      Angles actual{}, wish{}, fastest{};
      for (std::size_t i = 0; i < kJoints; ++i) fastest[i] = kJoint[i].speed;
      wish[joint] = wanted;
      for (int i = 0; i < 300; ++i) {
        motion.step(wish, actual, known, fastest, 0.01F);
        actual[joint] = motion.target(joint);
      }
      return actual[joint];
    };
    const float jaw = kJoint[kJaw].stop_high, turn = 0.5F * kJoint[kYaw].stop_high, tilt = kJoint[kRoll].stop_high;
    CHECK(reaches(kJaw, kPitch, 28.0F, false) <= kNoseDownPlusJaw - jaw + 0.01F);
    CHECK(reaches(kYaw, kPitch, 28.0F, false) == doctest::Approx(28.0F));
    CHECK(reaches(kYaw, kPitch, 28.0F, true) == doctest::Approx(kNoseDownPlusJawPlusHalfTurn - turn));
    CHECK(reaches(kRoll, kPitch, -25.0F, true) == doctest::Approx(-0.5F * (kTwiceNoseUpPlusTilt - tilt)));
    CHECK(reaches(kPitch, kYaw, 35.0F, false) == doctest::Approx(35.0F));
    CHECK(reaches(kPitch, kYaw, 35.0F, true) == doctest::Approx(0.0F));
  }

  TEST_CASE("it arrives, and as fast as it was planned") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Motion motion;
      std::array<bool, kJoints> known{};
      known.fill(true);
      Angles actual{}, wish{}, fastest{};
      for (std::size_t k = 0; k < kJoints; ++k) fastest[k] = kJoint[k].speed;
      const float way = std::min(20.0F, kJoint[i].high);
      wish[i] = way;
      float time = 0.0F;
      while (std::abs(motion.target(i) - way) > 0.2F && time < 5.0F) {
        motion.step(wish, actual, known, fastest, 0.01F);
        actual[i] = motion.target(i);
        time += 0.01F;
      }
      CHECK(time < 0.12F + 1.7F * way / kJoint[i].speed);
    }
  }
}
