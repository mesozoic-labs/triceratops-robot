// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// How loud it is, compared with what this room usually sounds like. Nothing is recorded and nothing leaves this class
// but two numbers.
#pragma once

#include <cstdint>

namespace head {

class Ear {
 public:
  static constexpr uint32_t kRate = 32000;  // samples per second

  // One sample of the microphone's amplifier, 12 bits, silence is in the middle.
  void hear(uint16_t sample);
  // Once per step of the main loop, after the samples of that time.
  void step(float dt);

  float noise() const { return works_ ? noise_ : 0.0F; }  // dB above the usual level
  float loudness() const { return loudness_; }            // dB, 0: the loudest sine that the converter can take
  bool works() const { return works_; }

 private:
  float before_ = 2048.0F, high_ = 0.0F;  // high pass: no rumble, no hum of 50 or 60 Hz
  float energy_ = 0.0F, sum_ = 0.0F;
  uint32_t count_ = 0;
  float loudness_ = -90.0F, usual_ = 0.0F, noise_ = 0.0F, wrong_ = 0.0F;
  bool works_ = false, first_ = true;
};

}  // namespace head
