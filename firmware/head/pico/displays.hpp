// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The two round displays. The second processor paints and sends the pictures, so nothing here can hold up the servos.
#pragma once

#include <cstdint>

#include "head/head.hpp"

namespace head {

class Displays {
 public:
  // Starts the second processor.
  void begin();
  // What the eyes shall look like from now on. May be called at any time.
  void show(const Show& show);

  uint32_t pictures() const;  // sent since the start, both eyes together
};

}  // namespace head
