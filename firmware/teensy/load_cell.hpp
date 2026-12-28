// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The load-cell amplifier of the motor rig and of the leg's stand: a Texas Instruments ADS1220 on SPI. It measures on
// its own, about 2000 times a second, and an interrupt fetches each value.
#pragma once

#include <cstdint>

#include "trike/board.hpp"

namespace trike::teensy {

class LoadCell {
 public:
  void begin();

  // Once per control cycle: hands over what has come since the last one. While no amplifier answers, it looks for one
  // once a second, which takes about 0.2 ms.
  void read(Inputs& inputs, uint32_t now_us);

 private:
  bool configure();

  bool present_ = false;
  uint32_t heard_us_ = 0;
  uint32_t tried_us_ = 0;
  uint32_t newest_us_ = 0;
  float period_us_ = 0.0F;
};

}  // namespace trike::teensy
