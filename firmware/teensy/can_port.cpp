// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Register names and bits: i.MX RT1060 reference manual, chapter FlexCAN. Three faults of the chip matter here. NXP's
// own driver (mcux-sdk, fsl_flexcan.c and MIMXRT1062_features.h) lists them for this chip:
//   ERR005829  A mailbox filled at the wrong moment may stay unsent. After filling one, an unused one is written twice.
//   ERR006032  Taking a frame back while the bus is idle can send a broken one. So it is done only while the
//              controller is halted ("freeze mode").
//   ERR009595  Halting while bus-off may never finish, or send a broken frame. Then the controller is reset instead.
#include "can_port.hpp"

#include "trike/robot_config.hpp"

namespace trike::teensy {

namespace {

constexpr std::size_t kMain = 0x00;        // MCR
constexpr std::size_t kControl = 0x04;     // CTRL1, can be written only while halted
constexpr std::size_t kStatus = 0x20;      // ESR1
constexpr std::size_t kInterrupt2 = 0x24;  // IMASK2
constexpr std::size_t kInterrupt1 = 0x28;  // IMASK1
constexpr std::size_t kFlags1 = 0x30;      // IFLAG1, cleared by writing ones
constexpr std::size_t kMailboxes = 0x80;

// MCR
constexpr uint32_t kHalted = 1U << 24;
constexpr uint32_t kReset = 1U << 25;
constexpr uint32_t kHalt = 1U << 28;
constexpr uint32_t kMayHalt = 1U << 30;
// CTRL1
constexpr uint32_t kLowestMailboxFirst = 1U << 4;
constexpr uint32_t kErrorInterrupts = 1U << 15 | 1U << 14;
// ESR1
constexpr uint32_t kBusOff = 1U << 5;
// IMASK1
constexpr uint32_t kFrameReceived = 1U << 5;

constexpr unsigned kSpare = 8;  // never sends, for ERR005829
constexpr unsigned kFirst = 9;
constexpr unsigned kLast = 31;

constexpr uint32_t kCode = 0xFU << 24;
constexpr uint32_t kEmpty = 0x8U << 24;
constexpr uint32_t kWaiting = 0xCU << 24;
constexpr uint32_t kEightBytes = 8U << 16;

constexpr uint32_t kPeriod = 1'000'000U / config::kLoopHz;
constexpr uint32_t kLastCall = kPeriod - 300U;  // us in a cycle. What has not gone by then is taken back
constexpr uint32_t kHaltTime = 300U;            // us. NXP: up to 178 bits, which are 178 us here

uint32_t word(const rmd::Data& data, std::size_t from) {
  return static_cast<uint32_t>(data[from]) << 24 | static_cast<uint32_t>(data[from + 1]) << 16 |
         static_cast<uint32_t>(data[from + 2]) << 8 | data[from + 3];
}

}  // namespace

volatile uint32_t* CanPort::mailbox(unsigned number) { return registers_ + (kMailboxes + number * 16U) / 4U; }

void CanPort::take_over(uint32_t now_us) {
  setup_ = (at(kMain) | kMayHalt) & ~(kHalt | kHalted);
  begin_clearing(now_us);
}

void CanPort::start_cycle(uint32_t now_us) {
  poll(now_us);
  cycle_start_ = now_us;
  if (state_ != State::kReady) return;
  if (waiting()) {
    begin_clearing(now_us);
  } else {
    next_ = kFirst;
  }
}

bool CanPort::send(const CanFrame& frame) {
  if (state_ != State::kReady || next_ > kLast) return false;
  const unsigned number = next_++;
  volatile uint32_t* box = mailbox(number);
  at(kFlags1) = 1U << number;
  box[1] = (frame.id & 0x7FFU) << 18;
  box[2] = word(frame.data, 0);
  box[3] = word(frame.data, 4);
  box[0] = kWaiting | kEightBytes;
  mailbox(kSpare)[0] = kEmpty;  // ERR005829
  mailbox(kSpare)[0] = kEmpty;
  return true;
}

void CanPort::poll(uint32_t now_us) {
  bus_is_off();
  switch (state_) {
    case State::kReady:
      if (now_us - cycle_start_ >= kLastCall && waiting()) begin_clearing(now_us);
      return;
    case State::kHalting:
      if ((at(kMain) & kHalted) != 0) {
        finish_clearing();
      } else if (now_us - asked_at_ > kHaltTime) {
        at(kMain) = at(kMain) | kReset;
        state_ = State::kResetting;
      }
      return;
    case State::kResetting:
      if ((at(kMain) & kReset) != 0 || (at(kMain) & kHalted) == 0) return;  // a reset ends with the controller halted
      at(kMain) = setup_ | kHalt;                                           // and has cleared this register
      finish_clearing();
      return;
  }
}

bool CanPort::take_bus_off() {
  bus_is_off();
  const bool seen = bus_off_;
  bus_off_ = false;
  return seen;
}

bool CanPort::bus_is_off() {
  const bool off = (at(kStatus) & kBusOff) != 0;
  bus_off_ = bus_off_ || off;
  return off;
}

bool CanPort::waiting() {
  for (unsigned n = kFirst; n < next_; ++n) {
    if ((mailbox(n)[0] & kCode) == kWaiting) return true;
  }
  return false;
}

void CanPort::begin_clearing(uint32_t now_us) {
  asked_at_ = now_us;
  if (bus_is_off()) {
    at(kMain) = at(kMain) | kReset;  // ERR009595
    state_ = State::kResetting;
  } else {
    at(kMain) = setup_ | kHalt;
    state_ = State::kHalting;
  }
}

// The controller is halted here, as ERR006032 demands.
void CanPort::finish_clearing() {
  at(kControl) = (at(kControl) | kLowestMailboxFirst) & ~kErrorInterrupts;  // sent in the order of the calls of send()
  at(kInterrupt1) = kFrameReceived;
  at(kInterrupt2) = 0;
  for (unsigned n = kSpare; n <= kLast; ++n) mailbox(n)[0] = kEmpty;
  next_ = kFirst;
  at(kMain) = setup_;
  state_ = State::kReady;
}

}  // namespace trike::teensy
