// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The row of lights along the edge of the frill.
#pragma once

#include "head/life.hpp"

namespace head {

class Lights {
 public:
  void begin();
  void show(const Strip& strip);

 private:
  unsigned machine_ = 0, channel_ = 0;
};

}  // namespace head
