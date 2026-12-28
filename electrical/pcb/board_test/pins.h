// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: CERN-OHL-P-2.0

// Written by electrical/pcb/tables.py from electrical/boards.yaml and robot/robot.yaml. Change it there.
#pragma once

#define REVISION "A"

namespace pin {
constexpr int STOP = 2;
constexpr int FB = 3;
constexpr int HB = 4;
constexpr int PERMIT = 5;
constexpr int FAN = 6;
constexpr int LAMP_R = 7;
constexpr int LAMP_G = 8;
constexpr int CS = 10;
constexpr int VBUS = 14;
constexpr int IBUS = 15;
constexpr int LIGHT_1 = 29;
constexpr int LIGHT_2 = 35;
constexpr int SERVO_HOLD = 32;
constexpr int T[] = {24, 25, 26, 27};
constexpr int FREE[] = {20, 21, 28, 33, 34, 36, 37, 38, 39, 40, 41};
}  // namespace pin

constexpr int CAN_BITS = 1000000, LOOP_HZ = 500;
constexpr float DIVIDER = 20.6078F;  // volts of the bus for one volt at the pin
constexpr float PULL_UP = 10000.0F;  // ohm
