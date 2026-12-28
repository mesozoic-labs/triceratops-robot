// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What the head board feels: voltages, microphone, touch, the button, and where the head sits.
#pragma once

#include <array>
#include <cstdint>

#include "head/ear.hpp"
#include "head/head.hpp"

namespace head {

class SenseBoard {
 public:
  void begin();
  // Once per step of `dt` seconds.
  const Senses& read(float dt);

 private:
  void read_analog();
  void read_touch(float dt);
  void read_where();
  bool set_up_touch();

  Senses senses_;
  Ear ear_;
  unsigned channel_ = 0;
  uint32_t taken_ = 0;
  uint32_t steps_ = 0;
  float retry_ = 0.0F;
  bool touch_ready_ = false, weak_low_ = false, strong_ = false;
};

}  // namespace head
