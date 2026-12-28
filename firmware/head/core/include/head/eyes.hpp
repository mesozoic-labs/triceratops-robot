// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Draws an eye: iris, pupil and two highlights on a ball that turns, or a few words when something is wrong.
// Everything slow is done once, at the start. A picture then takes a few table look-ups for each dot.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "head/config.hpp"
#include "head/life.hpp"

// On the controller this code runs from the fast memory. The build for it says how.
#ifndef HEAD_FAST
#define HEAD_FAST(name) name
#endif

namespace head {

inline constexpr std::size_t kEyeSize = eyes::kSize;
inline constexpr std::size_t kEyeDots = kEyeSize * kEyeSize;
using Picture = std::array<uint16_t, kEyeDots>;  // red 5 bits, green 6, blue 5, rows from the top

constexpr uint16_t color565(unsigned red, unsigned green, unsigned blue) {
  return static_cast<uint16_t>(((red & 0xF8U) << 8) | ((green & 0xFCU) << 3) | (blue >> 3));
}

class EyePainter {
 public:
  EyePainter();

  // The left eye is seen from the head's left side: there the nose is on the left.
  void paint(Picture& picture, const EyeLook& look, bool left) const;

  // Up to four short lines in capital letters, digits and - . / : ? on a dark ground.
  static void write(Picture& picture, const std::array<const char*, 4>& lines, uint16_t color);

  static constexpr int kBall = static_cast<int>(eyes::kBall * eyes::kDotsPerMm + 0.5F);  // radius in dots
  static constexpr int kSeen =
      static_cast<int>(eyes::kSeen * eyes::kDotsPerMm / 2.0F + 0.5F);  // of what the lens shows

 private:
  static constexpr std::size_t kSide = std::max(static_cast<std::size_t>(kBall), kEyeSize / 2) + 2, kStride = 256;
  static constexpr std::size_t kRows = 64, kSpokes = 256;  // the texture: from the pupil outward, and around
  static_assert(kSide <= kStride);

  using Rows = std::array<const uint16_t*, 256>;  // for every ring around the pupil: its row in the texture
  void draw_ball(Picture& picture, const std::array<int32_t, 9>& turn, const Rows& rows) const;
  void highlight(Picture& picture, int x, int y, int radius) const;

  std::array<uint16_t, kSide * kStride> polar_{};  // angle from the middle of the pupil (high byte), and around it
  std::array<uint8_t, kEyeSize * kEyeSize / 4> height_{};  // of the ball above the display, for one quarter
  std::array<uint16_t, kRows * kSpokes> texture_{};
  std::array<uint8_t, kEyeSize / 2> width_{};  // half the length of each row inside the round picture
};

}  // namespace head
