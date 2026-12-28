// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The Teensy 4.1 and what is wired to it, as the controller sees it. Pin numbers come from robot.yaml, the wiring is
// drawn in electrical/.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "load_cell.hpp"
#include "trike/board.hpp"

namespace trike::teensy {

class TeensyBoard final : public Board {
 public:
  void begin();  // the first thing after a reset: every output off

  // In this order in every control cycle. While the loop waits for the next one it calls wait().
  std::size_t host_receive(uint8_t* data, std::size_t size);
  void start_cycle();
  Inputs read_inputs();
  void wait();

  uint32_t now_us() override;
  bool can_send(uint8_t bus, const CanFrame& frame) override;
  bool host_send(const uint8_t* data, std::size_t size) override;
  void apply(const Outputs& outputs) override;
  void storage_read(std::size_t at, uint8_t* data, std::size_t size) override;
  void storage_write(std::size_t at, const uint8_t* data, std::size_t size) override;
  bool storage_busy() override { return write_left_ > 0; }

 private:
  LoadCell load_cell_;
  std::array<float, 4> case_temperature_{NAN, NAN, NAN, NAN};
  std::size_t next_thermistor_ = 0;
  int fan_ = 0;

  std::size_t write_at_ = 0;
  const uint8_t* write_data_ = nullptr;
  std::size_t write_left_ = 0;
};

}  // namespace trike::teensy
