// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The board's memory: what is written comes back, and damage never passes for a calibration.
#include <doctest/doctest.h>

#include <cmath>
#include <cstring>
#include <random>
#include <vector>

#include "host.hpp"
#include "trike/calibration.hpp"

using namespace trike;
namespace flag = link::slot_flag;

namespace {

// Memory that takes one byte at a time and can lose power in between.
struct Memory final : Board {
  std::vector<uint8_t> bytes = std::vector<uint8_t>(2 * kStorageHalf, 0xFF);
  std::vector<uint8_t> coming;
  std::size_t at = 0;
  std::size_t left = 0;
  long writes = 0;
  long power_for = -1;  // bytes until the power is cut, -1: it is not cut
  bool works = true;

  uint32_t now_us() override { return 0; }
  bool can_send(uint8_t, const CanFrame&) override { return true; }
  bool host_send(const uint8_t*, std::size_t) override { return true; }
  void apply(const Outputs&) override {}
  void storage_read(std::size_t from, uint8_t* data, std::size_t size) override {
    std::memcpy(data, bytes.data() + from, size);
  }
  void storage_write(std::size_t to, const uint8_t* data, std::size_t size) override {
    coming.assign(data, data + size);
    at = to;
    left = size;
  }
  bool storage_busy() override {
    if (left > 0 && power_for != 0) {
      const std::size_t i = coming.size() - left--;
      if (works) bytes[at + i] = coming[i];
      ++writes;
      if (power_for > 0) --power_for;
    }
    return left > 0;
  }
};

link::Calibration sample(uint8_t node, float zero) {
  link::Calibration c = uncalibrated(node);
  c.flags = kCompleteFlags;
  c.direction = -1;
  c.drive_zero = zero;
  c.torque_per_amp = config::kDrives[0].torque_per_amp_rms;
  c.motion_position_range = 12.5F;
  c.motion_velocity_range = 45.0F;
  c.motion_torque_range = config::kDrives[0].peak_torque;
  c.motion_kp_max = 500.0F;
  c.motion_kd_max = 5.0F;
  return c;
}

CalibrationStore::Progress save(CalibrationStore& store) {
  store.save();
  CalibrationStore::Progress p = CalibrationStore::Progress::kBusy;
  for (int i = 0; p == CalibrationStore::Progress::kBusy && i < 10'000; ++i) p = store.poll();
  return p;
}

bool same(const link::Calibration& a, const link::Calibration& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

// All twelve drives were calibrated together, and the result is saved. A mix of two such sets is worth nothing.
void set_all(CalibrationStore& store, float zero) {
  for (uint8_t node = 1; node <= kStoredNodes; ++node) store.set(sample(node, zero + 0.1F * node));
}
bool holds_all(const CalibrationStore& store, float zero) {
  for (uint8_t node = 1; node <= kStoredNodes; ++node) {
    if (!same(store.of(node), sample(node, zero + 0.1F * node))) return false;
  }
  return true;
}
bool is_empty(const CalibrationStore& store) {
  for (uint8_t node = 1; node <= kStoredNodes; ++node) {
    if (!same(store.of(node), uncalibrated(node))) return false;
  }
  return true;
}

constexpr std::size_t kSetSize = 8 + kStoredNodes * sizeof(link::Calibration) + 4;  // two numbers, records, checksum

}  // namespace

TEST_SUITE("calibration") {
  TEST_CASE("a new board knows nothing and complains about nothing") {
    Memory memory;
    CalibrationStore store(memory);
    CHECK_FALSE(store.load());
    CHECK(is_empty(store));
  }

  TEST_CASE("what is saved comes back, and only what has changed is written") {
    Memory memory;
    CalibrationStore store(memory);
    store.load();
    set_all(store, 0.0F);
    CHECK(save(store) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 2 * kSetSize);
    memory.writes = 0;
    CHECK(save(store) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 0);
    CalibrationStore again(memory);
    CHECK_FALSE(again.load());
    CHECK(holds_all(again, 0.0F));

    CHECK(save(again) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 0);
    again.set(sample(5, 3.0F));
    CHECK(save(again) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 2 * 3 * 4);  // in both copies the zero, the number of the save and the checksum
    CalibrationStore third(memory);
    CHECK_FALSE(third.load());
    CHECK(same(third.of(5), sample(5, 3.0F)));
    CHECK(same(third.of(6), sample(6, 0.6F)));
  }

  // A person sees "saving", nothing happens, and pulls the plug. Then the same again.
  TEST_CASE("the power is cut at any byte of a save, and again at any byte of the next one") {
    Memory start;
    {
      CalibrationStore store(start);
      store.load();
      set_all(store, 1.0F);
      REQUIRE(save(store) == CalibrationStore::Progress::kDone);
      start.writes = 0;
      set_all(store, 2.0F);
      REQUIRE(save(store) == CalibrationStore::Progress::kDone);
    }
    const long whole_save = start.writes;
    REQUIRE(whole_save > 2 * 4 * kStoredNodes);
    unsigned old_sets = 0;
    unsigned new_sets = 0;
    unsigned told = 0;
    for (long first = 0; first <= whole_save; first += test::kSanitized ? 7 : 1) {
      Memory memory;
      CalibrationStore store(memory);
      store.load();
      set_all(store, 1.0F);
      save(store);
      memory.power_for = first;
      set_all(store, 2.0F);
      save(store);
      memory.left = 0;  // what was still to be written is gone with the power
      const std::vector<uint8_t> after_first = memory.bytes;
      for (long second = -1; second <= whole_save; second += test::kSanitized ? 5 : 1) {
        memory.bytes = after_first;
        memory.power_for = -1;
        CalibrationStore restarted(memory);
        const auto damaged = restarted.load();
        const bool had_new = holds_all(restarted, 2.0F);
        REQUIRE((had_new || holds_all(restarted, 1.0F)));
        if (second < 0) {
          ++(had_new ? new_sets : old_sets);
          if (damaged) {
            CHECK(*damaged == 1);  // the board says that one copy is broken, and goes on with the other
            ++told;
          }
          CHECK(had_new == (2 * first >= whole_save));
          continue;
        }
        memory.power_for = second;
        set_all(restarted, 3.0F);
        save(restarted);
        memory.left = 0;
        memory.power_for = -1;
        CalibrationStore last(memory);
        last.load();
        REQUIRE((holds_all(last, 3.0F) || holds_all(last, had_new ? 2.0F : 1.0F)));
        // And a save that nobody disturbs makes both copies whole again.
        set_all(last, 4.0F);
        REQUIRE(save(last) == CalibrationStore::Progress::kDone);
        CalibrationStore healthy(memory);
        REQUIRE_FALSE(healthy.load());
        REQUIRE(holds_all(healthy, 4.0F));
      }
    }
    CHECK(old_sets > 0);
    CHECK(new_sets > 0);
    CHECK(told > 0);
  }

  // The memory fails when one copy is written and the other is not. The next save must not begin with the only whole one.
  TEST_CASE("a save that fails half way, and a power cut in the next one") {
    for (long cut = 0; cut <= 2 * 3 * 4 * kStoredNodes; cut += 3) {
      Memory memory;
      CalibrationStore store(memory);
      store.load();
      set_all(store, 1.0F);
      REQUIRE(save(store) == CalibrationStore::Progress::kDone);

      set_all(store, 2.0F);
      store.save();
      memory.writes = 0;
      CalibrationStore::Progress p = CalibrationStore::Progress::kBusy;
      while (p == CalibrationStore::Progress::kBusy) {
        memory.works = memory.writes < 6 * kStoredNodes;  // 4 bytes for each drive in each copy, and a few more
        p = store.poll();
      }
      REQUIRE(p == CalibrationStore::Progress::kFailed);
      memory.works = true;
      REQUIRE(CalibrationStore(memory).load() == 1U);

      set_all(store, 3.0F);
      memory.power_for = cut;
      save(store);
      memory.left = 0;
      CalibrationStore again(memory);
      again.load();
      REQUIRE((holds_all(again, 2.0F) || holds_all(again, 3.0F)));
    }
  }

  TEST_CASE("one damaged copy is told and does not matter, two mean that nothing is known") {
    std::mt19937 random(1);
    for (int round = 0; round < 500; ++round) {
      Memory memory;
      CalibrationStore store(memory);
      store.load();
      set_all(store, 1.0F);
      save(store);
      const std::size_t copy = random() % 2 * kStorageHalf;
      memory.bytes[copy + random() % kSetSize] ^= static_cast<uint8_t>(1U << random() % 8);
      CalibrationStore again(memory);
      CHECK(again.load() == 1U);
      CHECK(holds_all(again, 1.0F));

      memory.bytes[(copy == 0 ? kStorageHalf : 0U) + random() % kSetSize] ^= static_cast<uint8_t>(1U << random() % 8);
      CalibrationStore third(memory);
      CHECK(third.load() == 0U);
      CHECK(is_empty(third));

      // The next save starts anew.
      third.set(sample(7, 2.0F));
      CHECK(save(third) == CalibrationStore::Progress::kDone);
      CalibrationStore last(memory);
      CHECK_FALSE(last.load());
      CHECK(same(last.of(7), sample(7, 2.0F)));
    }
  }

  // A copy is whole, its checksum is right, and still it must not be used.
  TEST_CASE("a set of another version of this program, and an old one") {
    Memory memory;
    CalibrationStore store(memory);
    store.load();
    set_all(store, 1.0F);
    save(store);
    const std::vector<uint8_t> good = memory.bytes;
    const auto change = [&](std::size_t copy, std::size_t at, uint8_t value) {
      uint8_t* set = &memory.bytes[copy * kStorageHalf];
      set[at] = value;
      const uint32_t sum = link::crc32(set, kSetSize - 4);
      std::memcpy(set + kSetSize - 4, &sum, 4);
    };

    for (const std::size_t copy : {0U, 1U}) change(copy, 0, 9);  // the layout
    CalibrationStore other(memory);
    CHECK(other.load() == 0U);
    CHECK(is_empty(other));

    const std::size_t direction_of_7 = 8 + 6 * sizeof(link::Calibration) + offsetof(link::Calibration, direction);
    for (const std::size_t newer : {0U, 1U}) {
      memory.bytes = good;
      change(newer, 4, 200);  // saved more often than the other one
      change(newer, direction_of_7, 1);
      CalibrationStore again(memory);
      CHECK_FALSE(again.load());
      CHECK(again.of(7).direction == 1);
      CHECK(save(again) == CalibrationStore::Progress::kDone);  // and the old copy follows
      CalibrationStore third(memory);
      CHECK_FALSE(third.load());
      CHECK(third.of(7).direction == 1);
      CHECK(std::memcmp(memory.bytes.data(), memory.bytes.data() + kStorageHalf, kSetSize) == 0);
    }
  }

  TEST_CASE("memory full of noise holds no calibration") {
    std::mt19937 random(2);
    for (int round = 0; round < 200; ++round) {
      Memory memory;
      for (uint8_t& byte : memory.bytes) byte = static_cast<uint8_t>(random());
      CalibrationStore store(memory);
      CHECK(store.load() == 0U);
      CHECK(is_empty(store));
    }
  }

  TEST_CASE("memory that cannot be written is noticed") {
    Memory memory;
    memory.works = false;
    CalibrationStore store(memory);
    store.load();
    store.set(sample(1, 1.0F));
    CHECK(save(store) == CalibrationStore::Progress::kFailed);
    CHECK(store.poll() == CalibrationStore::Progress::kIdle);
    memory.works = true;  // and it can be tried again
    CHECK(save(store) == CalibrationStore::Progress::kDone);
    CalibrationStore again(memory);
    CHECK_FALSE(again.load());
    CHECK(same(again.of(1), sample(1, 1.0F)));
  }

  TEST_CASE("numbers that cannot be true") {
    const config::DriveModel& x4 = config::kDrives[0];
    CHECK(plausible(sample(1, 1.0F), x4));
    CHECK(plausible(uncalibrated(1), x4));
    const auto with = [&](auto change) {
      link::Calibration c = sample(1, 1.0F);
      change(c);
      return plausible(c, x4);
    };
    CHECK_FALSE(with([](link::Calibration& c) { c.direction = 0; }));
    CHECK_FALSE(with([](link::Calibration& c) { c.drive_zero = NAN; }));
    CHECK_FALSE(with([](link::Calibration& c) { c.torque_per_amp = 0.0F; }));
    for (const float wrong : {0.4F, 1.4F, 10.0F}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.torque_per_amp *= wrong; }));
    }
    for (const float wrong : {11.9F, 13.1F, NAN}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.motion_position_range = wrong; }));
    }
    for (const float wrong : {29.0F, 61.0F, NAN}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.motion_velocity_range = wrong; }));
    }
    for (const float wrong : {5.0F, 399.0F, 1201.0F, INFINITY, NAN}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.motion_kp_max = wrong; }));
    }
    for (const float wrong : {3.9F, 61.0F, INFINITY, NAN}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.motion_kd_max = wrong; }));
    }
    CHECK_FALSE(with([](link::Calibration& c) { c.motion_torque_range = -30.0F; }));
    CHECK(with([](link::Calibration& c) { c.torque_per_amp *= 0.7071F; }));  // the drive counts peak amps
    CHECK(with([](link::Calibration& c) { c.motion_kp_max = 1000.0F; }));
    CHECK(with([](link::Calibration& c) { c.motion_kd_max = 50.0F; }));
    CHECK(with([](link::Calibration& c) { c.motion_torque_range = 24.0F; }));
    // A number whose flag is not set says nothing, so it may be anything.
    CHECK(with([](link::Calibration& c) {
      c.flags = flag::kZeroed;
      c.torque_per_amp = NAN;
    }));
  }
}

// The same through the whole board: messages in, memory, restart, messages out.
TEST_SUITE("memory") {
  using test::Action;
  using test::Event;
  using test::Host;
  using test::Result;
  using test::State;

  link::Calibration stored(Host & h, uint8_t slot) {
    h.calibration = {};
    h.send(link::ReadCalibration{slot, {}});
    h.run(0.01);
    return h.calibration;
  }

  TEST_CASE("what is sent, saved and read again after a restart is the same") {
    sim::World w(test::options("leg", 3, false));
    Host h(w);
    REQUIRE(h.power_up());
    for (uint8_t i = 0; i < 3; ++i) {
      link::Calibration c = w.true_calibration(i);
      c.date = 20260101U + i;
      CHECK(h.calibrate(c) == Result::kOk);
      const link::Calibration back = stored(h, i);
      CHECK(back.date == c.date);
      CHECK(back.drive_zero == c.drive_zero);
      CHECK(back.slot == i);
      CHECK((back.flags & flag::kFullLimits) != 0);
    }
    w.restart(link::ResetCause::kPower);  // not saved yet: gone
    h.run(0.5);
    REQUIRE(h.select(2) == Result::kOk);
    CHECK((stored(h, 1).flags & kCompleteFlags) == 0);

    for (uint8_t i = 0; i < 3; ++i) CHECK(h.calibrate(w.true_calibration(i)) == Result::kOk);
    CHECK(h.request(Action::kSaveCalibration) == Result::kOk);
    CHECK(h.saw(Event::kCalibrationSaved, 0.0F));
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    REQUIRE(h.select(3) == Result::kOk);  // the same CAN IDs on the robot: the calibration belongs to the drive
    const link::Calibration back = stored(h, 7);
    CHECK(back.node == 8);
    CHECK(back.drive_zero == w.true_calibration(1).drive_zero);
    CHECK((stored(h, 0).flags & kCompleteFlags) == 0);
    CHECK(h.select(2) == Result::kOk);
    CHECK(h.activate());
  }

  TEST_CASE("refusals") {
    sim::World w(test::options("leg", 3, false));
    Host h(w);
    REQUIRE(h.power_up());
    link::Calibration c = w.true_calibration(1);
    c.slot = 3;
    CHECK(h.calibrate(c) == Result::kBadArgument);
    c.slot = 0;  // another slot's CAN ID
    CHECK(h.calibrate(c) == Result::kBadArgument);
    c = w.true_calibration(1);
    c.torque_per_amp = 100.0F;
    CHECK(h.calibrate(c) == Result::kBadArgument);
    c.torque_per_amp = NAN;
    CHECK(h.calibrate(c) == Result::kBadArgument);
    CHECK((stored(h, 1).flags & kCompleteFlags) == 0);
    c = w.true_calibration(1);
    c.flags = flag::kZeroed | flag::kOnline | flag::kFullLimits;  // only the first one can be measured
    CHECK(h.calibrate(c) == Result::kOk);
    CHECK(stored(h, 1).flags == flag::kZeroed);
    CHECK(h.request(Action::kEraseCalibration, 5) == Result::kBadArgument);
    for (uint8_t i = 0; i < 3; ++i) CHECK(h.calibrate(w.true_calibration(i)) == Result::kOk);
    h.run(0.01);
    h.hold();
    REQUIRE(h.request(Action::kArm) == Result::kOk);
    CHECK(h.calibrate(w.true_calibration(1)) == Result::kWrongState);
    CHECK(h.request(Action::kSaveCalibration) == Result::kWrongState);
    CHECK(h.request(Action::kEraseCalibration, 255) == Result::kWrongState);
  }

  TEST_CASE("one thing at a time: no ARM and no change while the memory is being written") {
    sim::World w(test::options("leg", 3, false));
    Host h(w);
    REQUIRE(h.power_up());
    for (uint8_t i = 0; i < 3; ++i) CHECK(h.calibrate(w.true_calibration(i)) == Result::kOk);
    const uint16_t save = h.send(link::Request{0, static_cast<uint8_t>(Action::kSaveCalibration), {}});
    h.run(0.05);
    CHECK(h.request(Action::kArm) == Result::kWrongState);
    CHECK(h.calibrate(w.true_calibration(1)) == Result::kWrongState);
    CHECK(h.access(0, 8, {0x64}) == Result::kWrongState);
    CHECK(h.answer_to(save) == Result::kOk);
  }

  TEST_CASE("erase: one slot, then all, and it is gone after a restart") {
    sim::World w(test::options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    CHECK(h.request(Action::kEraseCalibration, 1) == Result::kOk);
    CHECK((stored(h, 0).flags & kCompleteFlags) == kCompleteFlags);
    CHECK((stored(h, 1).flags & kCompleteFlags) == 0);
    CHECK(h.request(Action::kEraseCalibration, 255) == Result::kOk);
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    REQUIRE(h.select(2) == Result::kOk);
    for (uint8_t i = 0; i < 3; ++i) CHECK((stored(h, i).flags & kCompleteFlags) == 0);
  }

  TEST_CASE("memory that fails, and memory that is damaged") {
    sim::World w(test::options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    link::Calibration c = w.true_calibration(0);
    c.drive_zero += 0.01F;
    CHECK(h.calibrate(c) == Result::kOk);
    w.storage_works = false;
    CHECK(h.request(Action::kSaveCalibration) == Result::kStorageFailed);
    w.storage_works = true;
    CHECK(h.request(Action::kSaveCalibration) == Result::kOk);

    // One bad copy, then a restart: noticed, and the other one is used.
    w.storage()[100] ^= 0x10;
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    CHECK(h.saw(Event::kCalibrationDamaged, 1.0F));
    CHECK(h.activate());
    CHECK(h.request(Action::kLimp) == Result::kOk);

    // Both: nothing is known any more, and the leg does not arm.
    w.storage()[kStorageHalf + 100] ^= 0x10;
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    CHECK(h.saw(Event::kCalibrationDamaged, 0.0F));
    REQUIRE(h.power_up());
    h.hold();
    CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
    CHECK(h.ack.detail == 7);
  }

  // On a board, a file or a robot: a save that is cut must not leave the new zero of one joint beside the old one of
  // another.
  TEST_CASE("the board loses its power in the middle of a save") {
    unsigned old_zeros = 0;
    unsigned new_zeros = 0;
    for (int cycles = 1; cycles < 180; cycles += test::kSanitized ? 13 : 3) {
      CAPTURE(cycles);
      sim::World w(test::options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      float before[3];
      for (uint8_t i = 0; i < 3; ++i) {
        link::Calibration c = stored(h, i);
        before[i] = c.drive_zero;
        c.drive_zero += 0.5F;
        REQUIRE(h.calibrate(c) == Result::kOk);
      }
      h.send(link::Request{0, static_cast<uint8_t>(Action::kSaveCalibration), {}});
      for (int i = 0; i < cycles; ++i) h.cycle();
      w.restart(link::ResetCause::kPower);
      h.run(0.5);
      REQUIRE(h.select(2) == Result::kOk);
      unsigned moved = 0;
      for (uint8_t i = 0; i < 3; ++i) {
        const float now = stored(h, i).drive_zero;
        CHECK((now == before[i] || now == before[i] + 0.5F));
        if (now != before[i]) ++moved;
      }
      CHECK((moved == 0 || moved == 3));
      ++(moved == 0 ? old_zeros : new_zeros);
    }
    CHECK(old_zeros > 0);
    CHECK(new_zeros > 0);
  }
}
