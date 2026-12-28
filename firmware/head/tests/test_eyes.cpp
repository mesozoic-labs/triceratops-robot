// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The painted eyes, dot by dot against plain geometry, and the words on them.
#include <cmath>
#include <cstdlib>

#include "bench.hpp"
#include "head/eyes.hpp"

using namespace head;

namespace {

constexpr float kRadians = 3.1415927F / 180.0F;
constexpr int kMiddle = static_cast<int>(kEyeSize) / 2;

struct Color {
  int red, green, blue;
};
Color color(const Picture& picture, int x, int y) {  // from the middle, y upward
  const uint16_t dot = picture[static_cast<std::size_t>((kMiddle - 1 - y) * 2 * kMiddle + kMiddle + x)];
  return {(dot >> 11) * 8, ((dot >> 5) & 63) * 4, (dot & 31) * 8};
}

}  // namespace

TEST_SUITE("eyes") {
  TEST_CASE("iris and pupil lie on a ball that turns to where the eye looks") {
    static const EyePainter painter;
    static Picture picture;
    std::srand(5);
    const auto pick = [](float low, float high) {
      return low + (high - low) * static_cast<float>(std::rand()) / static_cast<float>(RAND_MAX);
    };
    for (int round = 0; round < 60; ++round) {
      const bool left = round % 2 == 0;
      EyeLook look;
      look.ahead = pick(-32.0F, 32.0F);
      look.up = pick(-20.0F, 20.0F);
      look.pupil = pick(0.0F, 1.0F);
      painter.paint(picture, look, left);
      // Seen from outside, "ahead" is to the left in the left eye and to the right in the right eye
      const float side = (left ? -1.0F : 1.0F) * look.ahead * kRadians, up = look.up * kRadians;
      const float to_x = std::sin(side) * std::cos(up), to_y = std::sin(up), to_z = std::cos(side) * std::cos(up);
      const float pupil = eyes::kPupil[0] + look.pupil * (eyes::kPupil[1] - eyes::kPupil[0]);
      const auto ball = static_cast<float>(EyePainter::kBall);
      int wrong = 0, compared = 0, white = 0;
      for (int y = -kMiddle; y < kMiddle; ++y) {
        for (int x = -kMiddle; x < kMiddle; ++x) {
          const float px = (static_cast<float>(x) + 0.5F) / ball, py = (static_cast<float>(y) + 0.5F) / ball;
          const float out = px * px + py * py;
          if (out > 0.97F) continue;  // where one looks along the ball
          const float angle = std::acos(px * to_x + py * to_y + std::sqrt(1.0F - out) * to_z) / kRadians;
          const Color c = color(picture, x, y);
          if (c.blue > 150) {  // the two highlights
            ++white;
            continue;
          }
          const bool near_light = c.blue > 60;
          if (angle < pupil - 1.2F) {
            wrong += c.red > 40 && !near_light;
          } else if (angle > pupil + 1.2F && angle < eyes::kIris - 1.2F) {
            wrong += c.red < 90 || c.red < c.green;
          } else if (angle > eyes::kIris + 8.0F) {
            wrong += c.red > 70 && !near_light;
          } else {
            continue;
          }
          ++compared;
        }
      }
      CAPTURE(look.ahead);
      CAPTURE(look.up);
      CAPTURE(pupil);
      CHECK(compared > 20000);
      CHECK(white > 200);
      CHECK(wrong < compared / 200);
    }
  }

  TEST_CASE("the two eyes are mirror images of each other") {
    static const EyePainter painter;
    static Picture left, right;
    EyeLook look;
    look.ahead = 17.0F;
    look.up = -6.0F;
    look.pupil = 0.4F;
    painter.paint(left, look, true);
    painter.paint(right, look, false);
    int far = 0;
    for (int y = -kMiddle; y < kMiddle; ++y) {
      for (int x = -kMiddle; x < kMiddle; ++x) {
        const bool black_left = color(left, x, y).red < 40, black_right = color(right, -1 - x, y).red < 40;
        far += black_left != black_right;
      }
    }
    CHECK(far < 400);
  }

  TEST_CASE("nothing is drawn outside the round display") {
    static const EyePainter painter;
    static Picture picture;
    picture.fill(0xFFFF);
    painter.paint(picture, EyeLook{}, true);
    for (int y = -kMiddle; y < kMiddle; ++y) {
      for (int x = -kMiddle; x < kMiddle; ++x) {
        if (std::hypot(static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F) < 121.0F) continue;
        const Color c = color(picture, x, y);
        REQUIRE(c.red + c.green + c.blue == 0);
      }
    }
  }

  TEST_CASE("every message fits into the circle that the lens shows") {
    static Picture picture;
    for (const JointConfig& joint : kJoint) {
      for (const char* what : {"MORE THAN", "THEN START", "PRESS STOP", "WRONG TYPE", "NO ANSWER"}) {
        for (const std::array<const char*, 4>& words :
             {std::array<const char*, 4>{joint.label, "SERVO 18", what, "THEN START"},
              std::array<const char*, 4>{joint.label, what, "SERVO 18", ""},
              std::array<const char*, 4>{"FAULT", what, "", ""}}) {
          EyePainter::write(picture, words, 0xFFFF);
          int dots = 0;
          float widest = 0.0F;
          for (int y = -kMiddle; y < kMiddle; ++y) {
            for (int x = -kMiddle; x < kMiddle; ++x) {
              if (color(picture, x, y).red == 0) continue;
              ++dots;
              widest = std::max(widest, std::hypot(static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F));
            }
          }
          CAPTURE(joint.label);
          CAPTURE(what);
          CHECK(dots > 700);
          CHECK(widest < 0.93F * static_cast<float>(EyePainter::kSeen));
        }
      }
    }
  }
}
