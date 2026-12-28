// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The end of the controller's flash memory, for settings and hard stops.
#pragma once

#include "head/store.hpp"

namespace head {

class PicoFlash final : public Flash {
 public:
  const uint8_t* data() const override;
  void erase(std::size_t sector) override;
  void write(std::size_t page, const uint8_t* bytes) override;
};

}  // namespace head
