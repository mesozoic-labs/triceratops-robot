// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/eyes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "head/font.hpp"
#include "head/tools.hpp"

namespace head {
namespace {

constexpr float kPi = 3.1415927F;
constexpr float kRadians = kPi / 180.0F;
constexpr int kMiddle = static_cast<int>(kEyeSize / 2);
constexpr int kOne = 1 << 14;  // fixed point for the turn of the ball
constexpr float kAnglePerRing = 90.0F / 255.0F;

// Rows of the texture
constexpr std::size_t kInk = 0;       // the pupil
constexpr std::size_t kInkEdge = 3;   // rows 1 to 3: from the pupil's black into the iris
constexpr std::size_t kIrisEnd = 56;  // rows 4 to 56: the iris
constexpr std::size_t kRimEnd = 60;   // rows 57 to 60: the dark rim
constexpr std::size_t kAround = 63;   // what lies around it

using Color = std::array<float, 3>;
Color blend(const Color& a, const Color& b, float share) {
  return {mix(a[0], b[0], share), mix(a[1], b[1], share), mix(a[2], b[2], share)};
}
uint16_t pack(const Color& c, float bright) {
  const auto part = [&](std::size_t i) { return static_cast<unsigned>(limit(c[i] * bright, 0.0F, 255.0F)); };
  return color565(part(0), part(1), part(2));
}

// Smooth noise around a circle: a few waves with fixed odd phases.
float fibre(float around, float seed) {
  float sum = 0.0F;
  for (int wave : {7, 13, 23, 41, 67}) {
    const auto w = static_cast<float>(wave);
    sum += std::sin(around * w + seed * w * 1.7F + std::sin(around * 3.0F + seed)) / std::sqrt(w);
  }
  return sum;
}

}  // namespace

EyePainter::EyePainter() {
  for (std::size_t y = 0; y < kSide; ++y) {
    for (std::size_t x = 0; x < kSide; ++x) {
      const float fx = static_cast<float>(x) + 0.5F, fy = static_cast<float>(y) + 0.5F;
      const float out = std::min(1.0F, std::sqrt(fx * fx + fy * fy) / static_cast<float>(kBall));
      const float ring = std::asin(out) / kRadians / kAnglePerRing;
      const float around = std::atan2(fy, fx) / (0.5F * kPi) * 64.0F;
      polar_[y * kStride + x] = static_cast<uint16_t>(static_cast<unsigned>(limit(ring + 0.5F, 0.0F, 255.0F)) << 8 |
                                                      static_cast<unsigned>(limit(around, 0.0F, 63.0F)));
    }
  }
  constexpr std::size_t kHalf = kEyeSize / 2;
  for (std::size_t y = 0; y < kHalf; ++y) {
    const float fy = static_cast<float>(y) + 0.5F;
    const float half = static_cast<float>(kHalf);
    width_[y] = static_cast<uint8_t>(std::sqrt(half * half - fy * fy));
    for (std::size_t x = 0; x < kHalf; ++x) {
      const float fx = static_cast<float>(x) + 0.5F;
      const float rest = static_cast<float>(kBall * kBall) - fx * fx - fy * fy;
      height_[y * kHalf + x] = static_cast<uint8_t>(std::lround(std::sqrt(std::max(0.0F, rest))));
    }
  }

  const Color iris = eyes::kIrisColor, edge = eyes::kIrisEdgeColor, rim = eyes::kRimColor, around = eyes::kAroundColor;
  const Color ink{4.0F, 3.0F, 3.0F}, glow{255.0F, 196.0F, 84.0F};
  for (std::size_t row = 0; row < kRows; ++row) {
    for (std::size_t spoke = 0; spoke < kSpokes; ++spoke) {
      const float turn = (static_cast<float>(spoke) + 0.5F) / static_cast<float>(kSpokes) * 2.0F * kPi;
      const float x =
          limit((static_cast<float>(row) - static_cast<float>(kInkEdge)) / static_cast<float>(kIrisEnd - kInkEdge),
                0.0F, 1.0F);
      // Fibres that run outward, a brighter wreath near the pupil, darker toward the rim
      const float strand = fibre(turn + 0.05F * std::sin(9.0F * x), 1.0F) * (0.35F + 0.65F * x);
      const float wreath = std::exp(-(x - 0.22F - 0.03F * fibre(turn, 2.0F)) * (x - 0.22F) * 60.0F);
      Color c = blend(iris, edge, limit(x * x * 1.05F, 0.0F, 1.0F));
      c = blend(c, glow, limit(0.42F * wreath + 0.10F * strand, 0.0F, 0.6F));
      float bright = 1.0F + 0.20F * strand;
      if (row <= kInkEdge) {
        c = blend(ink, c, static_cast<float>(row) / static_cast<float>(kInkEdge + 1));
        if (row == kInk) bright = 1.0F;
      } else if (row > kRimEnd) {
        c = around;
        bright = 1.0F + 0.10F * strand;
      } else if (row > kIrisEnd) {
        c = blend(edge, rim, static_cast<float>(row - kIrisEnd) / static_cast<float>(kRimEnd - kIrisEnd));
      }
      texture_[row * kSpokes + spoke] = pack(c, bright);
    }
  }
}

// 45,000 dots in a picture, 30 pictures a second, two eyes: each step in the loop costs 2 % of a processor.
void HEAD_FAST(EyePainter::draw_ball)(Picture& picture, const std::array<int32_t, 9>& turn, const Rows& rows) const {
  constexpr int kHalf = kMiddle;
  const uint16_t* const polar = polar_.data();
  const uint16_t* const* const row = rows.data();
  const int32_t across_x = turn[0], across_z = turn[2], up_x = turn[3], up_z = turn[5];
  for (int line = 0; line < 2 * kHalf; ++line) {
    // Everything is counted from the middle, y upward. Dots sit at halves, so their places are doubled
    const int y = kHalf - 1 - line;
    const std::size_t quarter = static_cast<std::size_t>(y >= 0 ? y : -1 - y);
    const int width = width_[quarter];
    uint16_t* dot = &picture[static_cast<std::size_t>(line) * kEyeSize];
    std::memset(dot, 0, static_cast<std::size_t>(kHalf - width) * 2);
    std::memset(dot + kHalf + width, 0, static_cast<std::size_t>(kHalf - width) * 2);
    dot += kHalf - width;
    int32_t a = turn[1] * (2 * y + 1) / 2 - across_x * (2 * width - 1) / 2;
    int32_t b = turn[4] * (2 * y + 1) / 2 - up_x * (2 * width - 1) / 2;
    const uint8_t* const middle = &height_[quarter * static_cast<std::size_t>(kHalf)];
    const auto draw = [&](const uint8_t* height, std::ptrdiff_t step) __attribute__((always_inline)) {
      for (int count = width; count > 0; --count, height += step) {
        const int32_t z = *height;
        int32_t across = (a + across_z * z) >> 14, up = (b + up_z * z) >> 14;
        a += across_x;
        b += up_x;
        const int32_t west = across >> 31, south = up >> 31;  // 0 or all bits
        across ^= west;
        up ^= south;
        const auto place = static_cast<uint32_t>(polar[static_cast<uint32_t>(up << 8 | across)]);
        const uint32_t spoke =
            (place ^ (static_cast<uint32_t>(west) >> 25) ^ (static_cast<uint32_t>(south) >> 24)) & 0xFFU;
        *dot++ = row[place >> 8][spoke];
      }
    };
    draw(middle + width - 1, -1);
    draw(middle, 1);
  }
}

void EyePainter::highlight(Picture& picture, int x, int y, int radius) const {
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      const float out = std::sqrt(static_cast<float>(dx * dx + dy * dy)) / static_cast<float>(radius);
      const auto share = static_cast<unsigned>(32.0F * limit(2.4F * (1.0F - out), 0.0F, 0.95F));
      if (share == 0) continue;
      uint16_t& dot =
          picture[static_cast<std::size_t>(kMiddle - y - dy) * kEyeSize + static_cast<std::size_t>(kMiddle + x + dx)];
      const unsigned red = dot >> 11, green = (dot >> 5) & 63U, blue = dot & 31U;
      dot = static_cast<uint16_t>((red + (31U - red) * share / 32U) << 11 | (green + (63U - green) * share / 32U) << 5 |
                                  (blue + (31U - blue) * share / 32U));
    }
  }
}

void EyePainter::paint(Picture& picture, const EyeLook& look, bool left) const {
  // The ball turns about the upright axis (ahead) and about the axis from left to right (up)
  const float side = look.ahead * kRadians * (left ? -1.0F : 1.0F), up = look.up * kRadians;
  const float ca = std::cos(side), sa = std::sin(side), cb = std::cos(up), sb = std::sin(up);
  const std::array<float, 9> back{ca, 0.0F, -sa, -sa * sb, cb, -ca * sb, sa * cb, sb, ca * cb};
  std::array<int32_t, 9> turn{};
  for (std::size_t i = 0; i < 9; ++i) turn[i] = static_cast<int32_t>(std::lround(back[i] * static_cast<float>(kOne)));

  const float pupil = mix(eyes::kPupil[0], eyes::kPupil[1], limit(look.pupil, 0.0F, 1.0F)) / kAnglePerRing;
  const float edge = eyes::kIris / kAnglePerRing;
  Rows rows{};
  for (std::size_t ring = 0; ring < rows.size(); ++ring) {
    const auto r = static_cast<float>(ring);
    float row = static_cast<float>(kAround);
    if (r <= pupil - 1.0F) {
      row = static_cast<float>(kInk);
    } else if (r < pupil + 1.0F) {  // the edge of the pupil is a little soft
      row = 1.0F + (r - pupil + 1.0F) * 0.5F * static_cast<float>(kInkEdge - 1);
    } else if (r < edge) {
      row = static_cast<float>(kInkEdge + 1) +
            (r - pupil - 1.0F) / (edge - pupil - 1.0F) * static_cast<float>(kIrisEnd - kInkEdge - 1);
    } else if (r < edge + 14.0F) {
      row = static_cast<float>(kIrisEnd + 1) + (r - edge) / 14.0F * static_cast<float>(kRimEnd - kIrisEnd);
    }
    rows[ring] = &texture_[static_cast<std::size_t>(limit(row + 0.5F, 0.0F, static_cast<float>(kAround))) * kSpokes];
  }
  draw_ball(picture, turn, rows);

  // Window light on a wet eye. It stays where it is when the eye turns.
  const auto ball = static_cast<float>(kBall);
  const int toward_nose = left ? -1 : 1;
  highlight(picture, toward_nose * static_cast<int>(ball * 0.276F), static_cast<int>(ball * 0.407F), kBall / 8);
  highlight(picture, toward_nose * static_cast<int>(ball * -0.242F), static_cast<int>(ball * -0.276F), kBall / 18);
}

void EyePainter::write(Picture& picture, const std::array<const char*, 4>& lines, uint16_t color) {
  picture.fill(0);
  constexpr int kHigh = 7, kWide = 5, kGap = 8, kRoom = kSeen * 9 / 10;  // the lens distorts its edge
  std::array<int, 4> length{}, scale{};  // dots of the font, and how large each of them gets
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (lines[i] && lines[i][0]) length[i] = static_cast<int>(std::strlen(lines[i])) * (kWide + 1) - 1;
  }
  // As large as fits into the circle that the lens shows
  int top = 0;
  for (int wide = 2 * kRoom; wide > 0; wide -= 4) {
    int height = -kGap;
    for (std::size_t i = 0; i < lines.size(); ++i) {
      scale[i] = length[i] == 0 ? 0 : std::clamp(wide / length[i], 1, 5);
      if (scale[i] != 0) height += scale[i] * kHigh + kGap;
    }
    top = kMiddle - height / 2;
    bool fits = true;
    int above = -height / 2;
    for (std::size_t i = 0; i < lines.size(); ++i) {
      if (scale[i] == 0) continue;
      const int half = length[i] * scale[i] / 2, below = above + scale[i] * kHigh;
      const int far = std::max(std::abs(above), std::abs(below));
      fits = fits && half * half + far * far <= kRoom * kRoom;
      above = below + kGap;
    }
    if (fits) break;
  }
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (scale[i] == 0) continue;
    int from = kMiddle - length[i] * scale[i] / 2;
    for (const char* c = lines[i]; *c; ++c, from += (kWide + 1) * scale[i]) {
      const auto& glyph = letter(*c);
      for (int x = 0; x < kWide * scale[i]; ++x) {
        for (int y = 0; y < kHigh * scale[i]; ++y) {
          if (!((glyph[static_cast<std::size_t>(x / scale[i])] >> (y / scale[i])) & 1U)) continue;
          const int px = from + x, py = top + y;
          if (px >= 0 && px < 2 * kMiddle && py >= 0 && py < 2 * kMiddle) {
            picture[static_cast<std::size_t>(py) * kEyeSize + static_cast<std::size_t>(px)] = color;
          }
        }
      }
    }
    top += scale[i] * kHigh + kGap;
  }
}

}  // namespace head
