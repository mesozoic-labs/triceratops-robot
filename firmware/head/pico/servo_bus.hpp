// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The two data wires to the servos, one bit in a millionth of a second, on the controller's PIO.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "head/config.hpp"

namespace head {

class ServoBus {
 public:
  void begin();
  void speed(Chain chain, uint32_t bits_per_second);
  void send(Chain chain, const uint8_t* data, std::size_t size);
  int receive(Chain chain, uint32_t microseconds);

 private:
  struct Line {
    unsigned sender = 0, listener = 0;  // state machines
    int channel = 0;                    // DMA from the listener into the ring
    uint32_t taken = 0;
  };
  uint32_t arrived(std::size_t chain) const;

  std::array<Line, 2> lines_{};
};

}  // namespace head
