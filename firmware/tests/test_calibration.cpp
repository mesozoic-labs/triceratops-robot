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
  std::vector<uint8_t> bytes = std::vector<uint8_t>(4284, 0xFF);
  std::vector<uint8_t> coming;
  std::size_t at = 0;
  std::size_t left = 0;
  long writes = 0;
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
    if (left > 0) {
      const std::size_t i = coming.size() - left--;
      if (works) bytes[at + i] = coming[i];
      ++writes;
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

CalibrationStore::Progress save(CalibrationStore& store, long at_most = 1'000'000) {
  store.save();
  CalibrationStore::Progress p = CalibrationStore::Progress::kBusy;
  while (p == CalibrationStore::Progress::kBusy && at_most-- > 0) p = store.poll();
  return p;
}

bool same(const link::Calibration& a, const link::Calibration& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

}  // namespace

TEST_SUITE("calibration") {
  TEST_CASE("a new board knows nothing and complains about nothing") {
    Memory memory;
    CalibrationStore store(memory);
    CHECK(store.load() == 0);
    for (uint8_t node = 1; node <= kStoredNodes; ++node) CHECK(same(store.of(node), uncalibrated(node)));
  }

  TEST_CASE("what is saved comes back, and only what has changed is written") {
    Memory memory;
    CalibrationStore store(memory);
    store.load();
    for (uint8_t node = 1; node <= kStoredNodes; ++node) store.set(sample(node, 0.1F * node));
    CHECK(save(store) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 2 * 52 * kStoredNodes);
    memory.writes = 0;
    CHECK(save(store) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 0);
    CalibrationStore again(memory);
    CHECK(again.load() == 0);
    for (uint8_t node = 1; node <= kStoredNodes; ++node) CHECK(same(again.of(node), sample(node, 0.1F * node)));

    memory.writes = 0;
    CHECK(save(again) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 0);
    again.set(sample(5, 3.0F));
    CHECK(save(again) == CalibrationStore::Progress::kDone);
    CHECK(memory.writes == 2 * 52);
  }

  TEST_CASE("a power cut at any moment of a save leaves the old or the new record, never a damaged one") {
    for (long cut = 0; cut <= 2 * 2 * 52 + 8; ++cut) {
      Memory memory;
      CalibrationStore store(memory);
      store.load();
      store.set(sample(3, 1.0F));
      store.set(sample(4, 1.0F));
      save(store);
      store.set(sample(3, 2.0F));
      store.set(sample(4, 2.0F));
      save(store, cut);
      memory.left = 0;  // the power is gone, and with it what was still to be written
      CalibrationStore again(memory);
      CHECK(again.load() == 0);
      for (const uint8_t node : {uint8_t{3}, uint8_t{4}}) {
        const link::Calibration& c = again.of(node);
        CHECK((same(c, sample(node, 1.0F)) || same(c, sample(node, 2.0F))));
      }
      // And the next save makes both copies whole again.
      CHECK(save(again) == CalibrationStore::Progress::kDone);
      CHECK(std::memcmp(memory.bytes.data() + 2 * 52, memory.bytes.data() + (kStoredNodes + 2) * 52, 2 * 52) == 0);
    }
  }

  TEST_CASE("one damaged copy does not matter, two are noticed") {
    std::mt19937 random(1);
    for (int round = 0; round < 500; ++round) {
      Memory memory;
      CalibrationStore store(memory);
      store.load();
      store.set(sample(7, 1.0F));
      save(store);
      const std::size_t record = 6 * 52;
      const std::size_t copy = random() % 2 * kStoredNodes * 52;
      memory.bytes[copy + record + random() % 52] ^= static_cast<uint8_t>(1U << random() % 8);
      CalibrationStore again(memory);
      CHECK(again.load() == 0);
      CHECK(same(again.of(7), sample(7, 1.0F)));

      memory.bytes[(copy == 0 ? kStoredNodes * 52U : 0U) + record + random() % 52] ^=
          static_cast<uint8_t>(1U << random() % 8);
      CalibrationStore third(memory);
      CHECK(third.load() == 1U << 6);
      CHECK(same(third.of(7), uncalibrated(7)));
    }
  }

  // A record is whole, its checksum is right, and still it must not be used.
  TEST_CASE("a record of another version of this program, or of another drive, or an old one") {
    Memory memory;
    CalibrationStore store(memory);
    store.load();
    store.set(sample(7, 1.0F));
    save(store);
    const std::vector<uint8_t> good = memory.bytes;
    const std::size_t first = 6 * 52;
    const std::size_t second = first + kStoredNodes * 52U;
    const auto change = [&](std::size_t record, std::size_t at, uint8_t value) {
      memory.bytes[record + at] = value;
      const uint32_t sum = link::crc32(&memory.bytes[record], 48);
      std::memcpy(&memory.bytes[record + 48], &sum, 4);
    };
    const auto load = [&](uint8_t node) {
      CalibrationStore again(memory);
      return std::pair{again.load(), again.of(node)};
    };

    for (const std::size_t record : {first, second}) change(record, 0, 2);  // the version of the record
    CHECK(load(7).first == 1U << 6);
    CHECK(same(load(7).second, uncalibrated(7)));

    memory.bytes = good;
    for (const std::size_t copy : {0U, 1U}) {  // the place of drive 8 holds the record of drive 7
      std::memcpy(&memory.bytes[7 * 52 + copy * kStoredNodes * 52U], &good[first], 52);
    }
    CHECK(load(8).first == 1U << 7);
    CHECK(same(load(8).second, uncalibrated(8)));
    CHECK(same(load(7).second, sample(7, 1.0F)));

    memory.bytes = good;
    change(second, 4, 9);  // saved more often than the first
    change(second, 8 + offsetof(link::Calibration, direction), 1);
    CHECK(load(7).first == 0);
    CHECK(load(7).second.direction == 1);
    memory.bytes = good;
    change(first, 4, 9);
    change(first, 8 + offsetof(link::Calibration, direction), 1);
    CHECK(load(7).second.direction == 1);
  }

  TEST_CASE("memory full of noise holds no calibration") {
    std::mt19937 random(2);
    for (int round = 0; round < 200; ++round) {
      Memory memory;
      for (uint8_t& byte : memory.bytes) byte = static_cast<uint8_t>(random());
      CalibrationStore store(memory);
      CHECK(store.load() == 0xFFFU);
      for (uint8_t node = 1; node <= kStoredNodes; ++node) CHECK(store.of(node).flags == 0);
    }
  }

  TEST_CASE("memory that cannot be written is noticed") {
    Memory memory;
    memory.works = false;
    CalibrationStore store(memory);
    store.load();
    store.set(sample(1, 1.0F));
    CHECK(save(store) == CalibrationStore::Progress::kFailed);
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
    CHECK_FALSE(with([](link::Calibration& c) { c.torque_per_amp = 18.0F; }));
    for (const float wrong : {11.9F, 13.1F, NAN}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.motion_position_range = wrong; }));
    }
    for (const float wrong : {29.0F, 61.0F, NAN}) {
      CHECK_FALSE(with([&](link::Calibration& c) { c.motion_velocity_range = wrong; }));
    }
    CHECK_FALSE(with([](link::Calibration& c) { c.motion_kp_max = 5.0F; }));
    CHECK_FALSE(with([](link::Calibration& c) { c.motion_kd_max = INFINITY; }));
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

    // Both copies of CAN ID 8, then a restart: noticed, not used, and the leg does not arm.
    for (const std::size_t copy : {0U, 1U}) w.storage()[(copy * kStoredNodes + 7) * 52 + 20] ^= 0x10;
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    CHECK(h.saw(Event::kCalibrationDamaged, 8.0F));
    REQUIRE(h.power_up());
    h.hold();
    CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
    CHECK(h.ack.detail == 2);
  }
}
