// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Leg geometry, against the simulator's own way of working it out and against the signs that robot.yaml promises.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <utility>

#include "about.hpp"
#include "plant.hpp"
#include "trike/kinematics.hpp"

using namespace trike;
using test::about;

namespace {

LegAngles random_angles(std::mt19937& random, std::size_t leg) {
  LegAngles a{};
  for (const config::Slot& s : config::kRobotSlots) {
    if (static_cast<std::size_t>(s.leg) != leg) continue;
    const float angle = std::uniform_real_distribution<float>(s.hard.low, s.hard.high)(random);
    (s.kind == config::Kind::Roll ? a.roll : s.kind == config::Kind::Pitch ? a.pitch : a.flexion) = angle;
  }
  return a;
}

float reach(const config::LegGeometry& leg, const Point& p) {
  return std::sqrt((p.x - leg.hip[0]) * (p.x - leg.hip[0]) + (p.y - leg.hip[1]) * (p.y - leg.hip[1]) +
                   (p.z - leg.hip[2]) * (p.z - leg.hip[2]));
}

}  // namespace

TEST_SUITE("kinematics") {
  TEST_CASE("at zero every ankle is under its hip, at the same height") {
    for (const config::LegGeometry& leg : config::kLegs) {
      const LegPose pose = forward(leg, {0.0F, 0.0F, 0.0F});
      CHECK(pose.ankle.x == about(leg.hip[0], 1e-5));
      CHECK(pose.ankle.y == about(leg.hip[1] + leg.side * leg.plane_offset, 1e-5));
      CHECK(pose.ankle.z == about(-0.284, 1e-4));
    }
  }

  TEST_CASE("the signs of robot.yaml") {
    for (const config::LegGeometry& leg : config::kLegs) {
      const Point zero = forward(leg, {0.0F, 0.0F, 0.0F}).ankle;
      CHECK(forward(leg, {0.1F, 0.0F, 0.0F}).ankle.y * leg.side > zero.y * leg.side);  // roll: foot outward
      CHECK(forward(leg, {0.0F, 0.1F, 0.0F}).ankle.x < zero.x);                        // pitch: foot backward
      CHECK(reach(leg, forward(leg, {0.0F, 0.0F, 0.1F}).ankle) < reach(leg, zero));    // flexion: leg shorter
    }
  }

  TEST_CASE("forward agrees with the simulator, which works it out with rotations about axes") {
    std::mt19937 random(1);
    for (int i = 0; i < 4000; ++i) {
      const std::size_t leg = random() % 4;
      const LegAngles a = random_angles(random, leg);
      const LegPose pose = forward(config::kLegs[leg], a);
      const sim::LegPoints other = sim::points_of(config::kLegs[leg], static_cast<double>(a.roll),
                                                  static_cast<double>(a.pitch), static_cast<double>(a.flexion));
      for (const auto& [mine, theirs] : {std::pair{pose.ankle, other.ankle}, std::pair{pose.knee, other.knee}}) {
        CHECK(std::fabs(static_cast<double>(mine.x) - theirs[0]) < 1e-6);
        CHECK(std::fabs(static_cast<double>(mine.y) - theirs[1]) < 1e-6);
        CHECK(std::fabs(static_cast<double>(mine.z) - theirs[2]) < 1e-6);
      }
    }
  }

  TEST_CASE("inverse undoes forward over the whole range of the joints") {
    std::mt19937 random(2);
    for (int i = 0; i < 4000; ++i) {
      const std::size_t leg = random() % 4;
      const LegAngles a = random_angles(random, leg);
      LegAngles back{};
      REQUIRE(inverse(config::kLegs[leg], forward(config::kLegs[leg], a).ankle, back));
      CHECK(std::fabs(back.roll - a.roll) < 2e-4F);
      CHECK(std::fabs(back.pitch - a.pitch) < 2e-4F);
      CHECK(std::fabs(back.flexion - a.flexion) < 2e-4F);
    }
  }

  TEST_CASE("out of reach is said so, and nonsense as well") {
    LegAngles a{};
    for (const config::LegGeometry& leg : config::kLegs) {
      CHECK_FALSE(inverse(leg, {leg.hip[0], leg.hip[1] + leg.side * leg.plane_offset, -1.0F}, a));  // too far
      CHECK_FALSE(inverse(leg, {leg.hip[0], leg.hip[1], leg.hip[2]}, a));                           // inside the hip
      CHECK_FALSE(inverse(leg, {NAN, 0.0F, -0.3F}, a));
      CHECK_FALSE(inverse(leg, {leg.hip[0], INFINITY, -0.3F}, a));
    }
  }

  TEST_CASE("distance between two lower legs, against many points on both") {
    std::mt19937 random(3);
    unsigned crossed = 0;
    for (int i = 0; i < 400; ++i) {
      const std::size_t side = random() % 2;
      LegPose front = forward(config::kLegs[side], random_angles(random, side));
      const LegPose hind = forward(config::kLegs[side + 2], random_angles(random, side + 2));
      if (i % 2 == 0) {  // legs of this robot do not reach far enough to cross: push some together
        front.knee.x -= 0.45F;
        front.ankle.x -= 0.45F;
      }
      const float distance = side_view_distance(front, hind);
      float sampled = 10.0F;
      constexpr int kPoints = 200;
      for (int a = 0; a <= kPoints; ++a) {
        const float s = static_cast<float>(a) / kPoints;
        const float x = front.knee.x + s * (front.ankle.x - front.knee.x);
        const float z = front.knee.z + s * (front.ankle.z - front.knee.z);
        for (int b = 0; b <= kPoints; ++b) {
          const float t = static_cast<float>(b) / kPoints;
          sampled = std::min(sampled, std::hypot(x - hind.knee.x - t * (hind.ankle.x - hind.knee.x),
                                                 z - hind.knee.z - t * (hind.ankle.z - hind.knee.z)));
        }
      }
      CHECK(distance <= sampled + 1e-6F);
      CHECK(sampled - distance < 0.0015F);  // the points are 0.9 mm apart
      crossed += distance == 0.0F ? 1U : 0U;
    }
    CHECK(crossed > 5);
  }
}
