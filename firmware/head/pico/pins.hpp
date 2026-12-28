// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Where everything is connected on the head board TR-H-703. electrical/head/check.py compares it with the circuit.
#pragma once

namespace head::pin {

inline constexpr unsigned kSda = 0, kScl = 1;  // I2C0: the touch chip, and the socket QT
inline constexpr unsigned kLeftSck = 2, kLeftDin = 3, kLeftDc = 4, kLeftCs = 5;        // SPI0
inline constexpr unsigned kEyesReset = 6, kEyesLight = 7;                              // both displays
inline constexpr unsigned kRightDc = 8, kRightCs = 9, kRightSck = 10, kRightDin = 11;  // SPI1
inline constexpr unsigned kLights = 12;
inline constexpr unsigned kServoOn = 13;                        // high: the servos get power. A resistor holds it low
inline constexpr unsigned kWhere = 14, kWherePull = 15;         // contact 10 of the port, and a stronger pull-up for it
inline constexpr unsigned kTx12 = 16, kDir12 = 17, kRx12 = 18;  // data wire of the 12 V servo
inline constexpr unsigned kTx5 = 19, kDir5 = 20, kRx5 = 21;     // data wire of the 5 V servos
inline constexpr unsigned kSet = 22;                            // the button, to 0 V
inline constexpr unsigned kLamp = 25;                           // on the controller itself
inline constexpr unsigned kEar = 26, kVolts12 = 27, kVolts5 = 28, kVoltsIn = 29;  // analog. The last one is VSYS / 3

}  // namespace head::pin
