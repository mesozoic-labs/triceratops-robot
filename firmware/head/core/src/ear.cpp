// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/ear.hpp"

#include <algorithm>
#include <cmath>

namespace head {
namespace {

constexpr float kHighPass = 1.0F - 6.2832F * 180.0F / static_cast<float>(Ear::kRate);
constexpr float kQuietest = -62.0F;              // dB. Below this the converter hears only itself (estimated)
constexpr float kRises = 8.0F, kFalls = 0.7F;    // seconds in which the ear gets used to more and to less noise
constexpr float kLow = 500.0F, kHigh = 3600.0F;  // the middle of the amplifier's output lies between them

}  // namespace

void Ear::hear(uint16_t sample) {
  const auto now = static_cast<float>(sample);
  high_ = kHighPass * (high_ + now - before_);
  before_ = now;
  energy_ += high_ * high_;
  sum_ += now;
  ++count_;
}

void Ear::step(float dt) {
  if (count_ == 0) {  // no samples at all
    works_ = false;
    first_ = true;
    return;
  }
  const float scale = 1.0F / static_cast<float>(count_);
  const float middle = sum_ * scale, energy = energy_ * scale;
  energy_ = sum_ = 0.0F;
  count_ = 0;

  // Without its amplifier the input hangs at one end
  wrong_ = middle > kLow && middle < kHigh ? 0.0F : wrong_ + dt;
  works_ = wrong_ < 0.3F;

  loudness_ = std::max(kQuietest, 10.0F * std::log10(std::max(energy, 1e-3F) / (0.5F * 2048.0F * 2048.0F)));
  if (first_) usual_ = loudness_;
  first_ = false;
  usual_ += (loudness_ - usual_) * dt / (loudness_ > usual_ ? kRises : kFalls);
  noise_ = std::max(0.0F, loudness_ - usual_);
}

}  // namespace head
