// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The chip's three CAN controllers, as buses 0, 1 and 2 of robot.yaml.
#pragma once

#include <array>
#include <cstdint>

#include "can_port.hpp"

namespace trike::teensy {

struct Arrival {
  uint32_t time_us;
  uint8_t bus;
  CanFrame frame;
};

void start_can();
bool next_arrival(Arrival& arrival);  // what has come in, the oldest first. False if there is nothing
extern std::array<CanPort, kBuses> can_ports;

}  // namespace trike::teensy
