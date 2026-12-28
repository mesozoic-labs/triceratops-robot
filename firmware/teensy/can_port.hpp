// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The sending side of one of the chip's CAN controllers (NXP FlexCAN).
//
// FlexCAN_T4 sets the controller up and receives. It does not send: when the bus is blocked it would queue a command
// and send it whenever the bus is free again, and an old command must never reach a drive. Here a frame that has not
// gone out by the end of its own control cycle is thrown away.
//
// Nothing in this file waits. It sees the controller as plain memory, so that firmware/tests/test_teensy.cpp can play
// the chip on a PC.
#pragma once

#include <cstddef>
#include <cstdint>

#include "trike/board.hpp"

namespace trike::teensy {

class CanPort {
 public:
  explicit CanPort(volatile uint32_t* registers) : registers_(registers) {}

  // Once, after FlexCAN_T4 has set the controller up. From then on mailboxes 0 to 7 receive and 8 to 31 send.
  void take_over(uint32_t now_us);

  void start_cycle(uint32_t now_us);
  bool send(const CanFrame& frame);  // false: no room, and the frame will not go out
  void poll(uint32_t now_us);        // again and again while the loop waits for its next cycle

  bool take_bus_off();  // whether the controller has been bus-off since the last call

 private:
  enum class State : uint8_t { kReady, kHalting, kResetting };

  volatile uint32_t& at(std::size_t byte_offset) { return registers_[byte_offset / 4]; }
  volatile uint32_t* mailbox(unsigned number);
  bool bus_is_off();
  bool waiting();
  void begin_clearing(uint32_t now_us);
  void finish_clearing();

  volatile uint32_t* registers_;
  uint32_t setup_ = 0;  // the controller's main register as it is while it runs
  State state_ = State::kReady;
  unsigned next_ = 0;  // mailbox for the next frame
  uint32_t cycle_start_ = 0;
  uint32_t asked_at_ = 0;
  bool bus_off_ = false;
};

}  // namespace trike::teensy
