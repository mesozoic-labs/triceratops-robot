// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Everything the controller needs from the hardware, so that the same controller runs on a Teensy, on the virtual board
// and in the tests.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "trike/rmd.hpp"

namespace trike {

inline constexpr std::size_t kBuses = 3;

// The memory that survives a power cut has two halves of this many bytes. Whatever happens while one half is being
// written, the other one keeps what it holds.
inline constexpr std::size_t kStorageHalf = 2048;

struct CanFrame {
  uint32_t id;  // 11 bits
  rmd::Data data;
};

// Read once per control cycle. The values it starts with are the safe ones: stop requested, no power.
struct Inputs {
  bool stop_requested = true;
  bool contactor_closed = false;
  float bus_voltage = NAN;             // V
  float bus_current = NAN;             // A, NaN without a sensor
  std::array<bool, kBuses> bus_off{};  // this CAN controller has given up after too many errors

  std::array<float, 4> case_temperature{NAN, NAN, NAN, NAN};  // degrees C

  bool load_cell_present = false;
  std::size_t load_cell_count = 0;   // samples since the last cycle, oldest first
  std::array<float, 4> load_cell{};  // mV/V
  uint32_t load_cell_us = 0;         // when the newest was taken
  float load_cell_period_us = 0.0F;

  bool imu_present = false;
  std::array<float, 4> orientation{NAN, NAN, NAN, NAN};
  std::array<float, 3> angular_velocity{NAN, NAN, NAN};
  std::array<float, 3> linear_acceleration{NAN, NAN, NAN};
};

// What the controller wants on the pins. The values it starts with are the ones after a reset: everything off.
struct Outputs {
  bool heartbeat = false;  // changes its level in every cycle, unless a contactor is stuck
  bool permit = false;     // the board agrees to power
  float fan = 0.0F;        // 0 to 1
  bool red = false;
  bool green = false;
};

class Board {
 public:
  // Microseconds since the start. Wraps after 71 minutes.
  virtual uint32_t now_us() = 0;

  // Hands one frame to the CAN controller. False if it has no room: the frame is then lost, and never sent late.
  virtual bool can_send(uint8_t bus, const CanFrame& frame) = 0;

  // Hands bytes to the USB port. Must never wait: false if there is no room, and then nothing is sent.
  virtual bool host_send(const uint8_t* data, std::size_t size) = 0;

  virtual void apply(const Outputs& outputs) = 0;

  // Memory that survives a power cut. A write goes on in the background; `data` must stay valid until it is over.
  virtual void storage_read(std::size_t at, uint8_t* data, std::size_t size) = 0;
  virtual void storage_write(std::size_t at, const uint8_t* data, std::size_t size) = 0;
  virtual bool storage_busy() = 0;

 protected:
  ~Board() = default;
};

}  // namespace trike
