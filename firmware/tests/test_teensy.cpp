// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What a PC can check of the program for the Teensy: the sending side of CAN against a model of the chip's controller,
// the queue between an interrupt and the loop, and the conversions. The rest of teensy/ needs a board.
#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <set>
#include <vector>

#include "about.hpp"
#include "can_port.hpp"
#include "conversions.hpp"
#include "ring.hpp"

using namespace trike;
using namespace trike::teensy;
using test::about;

namespace {

constexpr uint32_t kHalted = 1U << 24, kReset = 1U << 25, kHalt = 1U << 28, kMayHalt = 1U << 30;
constexpr uint32_t kBusOff = 1U << 5;
constexpr uint32_t kErrorInterrupts = 1U << 15 | 1U << 14;
constexpr uint32_t kFrame = 125;   // us for one frame at 1 Mbit/s
constexpr uint32_t kCycle = 2000;  // us

// Plays NXP's FlexCAN in steps of 1 us. It sends what waits in mailboxes 8 to 31, the lowest first, and checks that the
// port keeps the three rules in can_port.cpp, clears a mailbox's flag before it fills it, and leaves a controller alone
// that is busy with its reset.
class Chip {
 public:
  explicit Chip(uint32_t start = 5000) : now(start), port(memory_.data()) {
    main() = kMain;
    control() = kErrorInterrupts;  // as if the library had wanted them
    memory_[kInterrupts2] = 0xFFFF'FFFFU;
    port.take_over(now);
    play(20);
    port.start_cycle(now);
  }

  uint32_t now;
  bool blocked = false;  // no frame gets through: every one is sent again and again
  bool bus_off = false;  // the controller has given up. Only a reset ends it here
  bool can_halt = true;
  int resets = 0;
  std::vector<CanFrame> sent;

  uint32_t& main() { return memory_[0]; }
  uint32_t& control() { return memory_[1]; }
  uint32_t interrupts() const { return memory_[0x28 / 4]; }
  uint32_t more_interrupts() const { return memory_[kInterrupts2]; }
  static constexpr uint32_t kMain = kMayHalt | 0x2000'201FU;  // receive queue on, 32 mailboxes

  // Lets time pass, with the loop polling as it does on the board.
  void play(uint32_t microseconds, bool polling = true) {
    for (uint32_t i = 0; i < microseconds; ++i) {
      ++now;
      step();
      if (polling) checked([this] { port.poll(now); });
    }
  }
  bool send(uint32_t id, uint8_t mark = 0) {
    bool taken = false;
    checked([&] { taken = port.send({id, {mark, 1, 2, 3, 4, 5, 6, 7}}); });
    return taken;
  }
  void next_cycle() {
    checked([this] { port.start_cycle(now); });
  }
  bool was_bus_off() { return port.take_bus_off(); }

 private:
  static constexpr std::size_t kInterrupts2 = 0x24 / 4;
  static constexpr std::size_t kFlags = 0x30 / 4;
  static constexpr std::size_t kSpare = (0x80 + 8 * 16) / 4;

  uint32_t code(unsigned mailbox) const { return memory_[(0x80 + mailbox * 16) / 4] >> 24 & 0xFU; }

  template <typename Call>
  void checked(Call call) {
    memory_[kFlags] = 0;  // the port only writes it, and a one clears the flag
    memory_[kSpare] = 0;  // to see that it is written
    const auto before = memory_;
    const bool halted = (main() & kHalted) != 0;
    call();
    flags_ &= ~memory_[kFlags];
    for (unsigned n = 8; n < 32; ++n) {
      const std::size_t at = (0x80 + n * 16) / 4;
      const bool waited = (before[at] >> 24 & 0xFU) == 0xC;
      if (waited && !halted) REQUIRE(memory_[at] == before[at]);  // ERR006032
      if (waited || code(n) != 0xC) continue;
      REQUIRE((flags_ & 1U << n) == 0);
      REQUIRE(memory_[kSpare] == 0x0800'0000U);  // ERR005829
    }
    REQUIRE(code(8) != 0xC);
    if (bus_off && (before[0] & kHalt) == 0 && (main() & kHalt) != 0) REQUIRE(halted);  // ERR009595
    if ((before[0] & kReset) != 0) REQUIRE(memory_ == before);
  }

  void step() {
    if ((main() & kReset) != 0) {
      if (++resetting_ < 10) return;
      main() = 0x5900'000FU;  // the value after a reset: halted, nothing set up
      memory_[0x28 / 4] = memory_[kInterrupts2] = memory_[0x20 / 4] = 0;
      bus_off = false;
      progress_ = resetting_ = flags_ = 0;
      ++resets;
      return;
    }
    memory_[0x20 / 4] = bus_off ? kBusOff : 0;
    const bool asked = (main() & kHalt) != 0 && (main() & kMayHalt) != 0;
    if (asked && progress_ == 0) {
      if (can_halt && !bus_off) main() |= kHalted;
      return;
    }
    if (!asked) main() &= ~kHalted;
    if (bus_off) return;
    unsigned next = 8;
    while (next < 32 && code(next) != 0xC) ++next;
    if (progress_ == 0 && next == 32) return;
    if (progress_ == 0) sending_ = next;
    if (++progress_ < kFrame) return;
    progress_ = 0;
    if (blocked) return;
    const uint32_t* box = &memory_[(0x80 + sending_ * 16) / 4];
    CanFrame frame{box[1] >> 18, {}};
    for (std::size_t i = 0; i < 8; ++i) frame.data[i] = static_cast<uint8_t>(box[2 + i / 4] >> (24 - 8 * (i % 4)));
    REQUIRE((box[0] & 0x000F'0000U) == 0x0008'0000U);
    sent.push_back(frame);
    memory_[(0x80 + sending_ * 16) / 4] = 0x0800'0000U;
    flags_ |= 1U << sending_;
  }

  std::array<uint32_t, 160> memory_{};
  uint32_t flags_ = 0;  // a frame has gone out of this mailbox
  uint32_t resetting_ = 0;
  uint32_t progress_ = 0;
  unsigned sending_ = 0;

 public:
  CanPort port;
};

std::vector<uint32_t> ids(const Chip& chip) {
  std::vector<uint32_t> out;
  for (const CanFrame& f : chip.sent) out.push_back(f.id);
  return out;
}

}  // namespace

TEST_SUITE("teensy") {
  TEST_CASE("frames go out in the order in which they were handed over") {
    Chip chip;
    CHECK((chip.control() & 1U << 4) != 0);  // lowest mailbox first
    CHECK(chip.interrupts() == 1U << 5);  // interrupts for received frames only: a broken bus must not flood the chip
    CHECK(chip.more_interrupts() == 0);
    CHECK((chip.control() & kErrorInterrupts) == 0);
    CHECK((chip.main() & (kHalt | kHalted)) == 0);
    for (int cycle = 0; cycle < 3; ++cycle) {
      chip.sent.clear();
      CHECK(chip.send(0x14C, 77));
      CHECK(chip.send(0x141));
      CHECK(chip.send(0x40B));
      CHECK(chip.send(0x145));
      chip.play(kCycle);
      CHECK(ids(chip) == std::vector<uint32_t>{0x14C, 0x141, 0x40B, 0x145});
      CHECK(chip.sent[0].data == rmd::Data{77, 1, 2, 3, 4, 5, 6, 7});
      chip.next_cycle();
    }
    CHECK(chip.resets == 0);
  }

  TEST_CASE("a frame that did not go out in its cycle never goes out") {
    for (const uint32_t start : {5000U, 0xFFFF'F800U}) {  // the second one passes the end of the clock
      Chip chip(start);
      chip.blocked = true;
      CHECK(chip.send(0x141));
      CHECK(chip.send(0x142));
      chip.play(kCycle);
      chip.next_cycle();
      chip.blocked = false;
      CHECK(chip.send(0x143));
      chip.play(kCycle);
      CHECK(ids(chip) == std::vector<uint32_t>{0x143});
      CHECK(chip.resets == 0);
    }
  }

  TEST_CASE("too much for one cycle") {
    Chip chip;
    for (uint32_t i = 0; i < 23; ++i) CHECK(chip.send(0x200 + i));
    CHECK_FALSE(chip.send(0x300));
    chip.play(kCycle);
    CHECK(chip.sent.size() >= 13);  // what fits into 1.7 ms
    CHECK(chip.sent.size() <= 15);
    for (uint32_t i = 0; i < chip.sent.size(); ++i) CHECK(chip.sent[i].id == 0x200 + i);
    chip.next_cycle();
    chip.sent.clear();
    CHECK(chip.send(0x141));
    chip.play(kCycle);
    CHECK(ids(chip) == std::vector<uint32_t>{0x141});
  }

  TEST_CASE("a loop that comes late") {
    Chip chip;
    chip.blocked = true;
    CHECK(chip.send(0x141));
    chip.play(3 * kCycle, false);
    chip.next_cycle();              // finds the old frame still there
    CHECK_FALSE(chip.send(0x142));  // so this cycle sends nothing on this bus
    chip.blocked = false;
    chip.play(kCycle);
    chip.next_cycle();
    CHECK(chip.send(0x143));
    chip.play(kCycle);
    const std::vector<uint32_t> out = ids(chip);
    CHECK(out.back() == 0x143);
    CHECK(out.size() <= 2);  // the old one may just have been on the wire
  }

  TEST_CASE("bus-off") {
    Chip chip;
    chip.blocked = true;
    CHECK(chip.send(0x141));
    chip.play(500);
    CHECK_FALSE(chip.was_bus_off());
    chip.bus_off = true;
    chip.play(kCycle - 500);
    CHECK(chip.resets == 1);
    CHECK(chip.was_bus_off());
    CHECK_FALSE(chip.was_bus_off());
    CHECK((chip.main() & ~kHalted) == Chip::kMain);  // set up as before
    CHECK(chip.interrupts() == 1U << 5);
    chip.next_cycle();
    chip.blocked = false;
    CHECK(chip.send(0x142));
    chip.play(kCycle);
    CHECK(ids(chip) == std::vector<uint32_t>{0x142});
  }

  TEST_CASE("a controller that does not halt is reset") {
    Chip chip;
    chip.blocked = true;
    chip.can_halt = false;
    CHECK(chip.send(0x141));
    chip.play(kCycle + 20);
    CHECK(chip.resets == 1);
    chip.next_cycle();
    chip.blocked = false;
    CHECK(chip.send(0x142));
    chip.play(kCycle);
    CHECK(ids(chip) == std::vector<uint32_t>{0x142});
  }

  TEST_CASE("the queue keeps the order and refuses what does not fit") {
    Ring<int, 4> ring;
    int value = 0;
    CHECK_FALSE(ring.pop(value));
    for (int round = 0; round < 5; ++round) {
      for (int i = 0; i < 4; ++i) CHECK(ring.push(10 * round + i));
      CHECK_FALSE(ring.push(99));
      for (int i = 0; i < 3; ++i) {
        CHECK(ring.pop(value));
        CHECK(value == 10 * round + i);
      }
      CHECK(ring.push(5));
      CHECK(ring.pop(value));
      CHECK(value == 10 * round + 3);
      CHECK(ring.pop(value));
      CHECK(value == 5);
      CHECK_FALSE(ring.pop(value));
    }
  }

  TEST_CASE("the two halves of the storage share no sector of the flash memory") {
    std::set<std::size_t> places;
    std::set<std::size_t> sectors[2];
    for (std::size_t at = 0; at < 2 * kStorageHalf; ++at) {
      const std::size_t place = eeprom_address(at);
      CHECK(place < kEepromSize);
      CHECK(places.insert(place).second);
      sectors[at / kStorageHalf].insert(place / 4 % kFlashSectors);  // as eeprom.c of the Teensy core counts them
    }
    for (const std::size_t sector : sectors[0]) CHECK(sectors[1].count(sector) == 0);
  }

  TEST_CASE("volts, amps and degrees") {
    CHECK(bus_volts(48.0F / config::kBusDivider / 3.3F) == about(48.0));
    CHECK(bus_volts(1.0F) == about(68.0, 0.001));  // the end of the range
    CHECK(std::fabs(bus_amps(config::kCurrentZero / 3.3F)) < 1e-4F);
    CHECK(bus_amps((config::kCurrentZero + 10.0F * config::kCurrentScale) / 3.3F) == about(10.0));
    CHECK(bus_amps((config::kCurrentZero - 31.0F * config::kCurrentScale) / 3.3F) == about(-31.0));  // its range
    CHECK(bus_amps((config::kCurrentZero + 31.0F * config::kCurrentScale) / 3.3F) == about(31.0));
    CHECK(std::isnan(bus_amps(0.0F)));  // no sensor
    CHECK(std::isnan(bus_amps(0.9997F)));

    CHECK(thermistor_celsius(0.5F) == about(25.0));
    const auto share_at = [](double celsius) {
      const double ohms =
          config::kThermistorR25 * std::exp(config::kThermistorBeta * (1.0 / (celsius + 273.15) - 1.0 / 298.15));
      return static_cast<float>(ohms / (ohms + config::kThermistorPullUp));
    };
    for (const double celsius : {-20.0, 0.0, 60.0, 80.0, 110.0}) {
      CHECK(std::fabs(thermistor_celsius(share_at(celsius)) - celsius) < 0.01);
    }
    CHECK(std::isnan(thermistor_celsius(0.0F)));     // shorted
    CHECK(std::isnan(thermistor_celsius(0.9997F)));  // a broken wire, the highest number the converter can give
  }

  TEST_CASE("the load cell's numbers") {
    CHECK(cell_code(0x00, 0x00, 0x01) == 1);
    CHECK(cell_code(0xFF, 0xFF, 0xFF) == -1);
    CHECK(cell_code(0x7F, 0xFF, 0xFF) == 8'388'607);
    CHECK(cell_code(0x80, 0x00, 0x00) == -8'388'608);
    CHECK(cell_millivolts_per_volt(2'147'484) == about(2.0));  // 2 mV/V x 128 of 2^23
    CHECK(cell_millivolts_per_volt(-1'073'742) == about(-1.0));
    CHECK(std::isnan(cell_millivolts_per_volt(8'388'607)));
    CHECK(std::isnan(cell_millivolts_per_volt(-8'388'608)));
  }
}
