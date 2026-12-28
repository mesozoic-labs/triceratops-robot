// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The virtual drive against the worked examples of the manual, with bytes written out here: nothing of the firmware
// takes part. A simulator that is wrong in the same way as the firmware would hide the mistake.
#include <doctest/doctest.h>

#include <cmath>

#include "about.hpp"
#include "can_bus.hpp"
#include "virtual_drive.hpp"

using sim::Bytes;
using test::about;

namespace {

constexpr double kDegree = 3.14159265358979323846 / 180.0;

struct Bench {
  sim::VirtualDrive drive;
  double now = 0.0;
  double angle = 0.0;
  double speed = 0.0;
  double volts = 48.0;
  Bytes reply{};
  uint32_t reply_id = 0;

  explicit Bench(sim::Truth t = {}) : drive(sim::x4(), t, 1) { wait(0.5); }

  void wait(double seconds) {
    for (const double end = now + seconds; now < end; now += 0.0001) {
      drive.supply(volts, 0.0001);
      drive.torque(angle, speed, now, 0.0001);
    }
  }
  bool send(uint32_t id, const Bytes& data) {
    reply = {};
    const bool answered = drive.receive(id, data, now, reply_id, reply);
    return answered;
  }
  bool send(const Bytes& data) { return send(0x141, data); }
};

}  // namespace

TEST_SUITE("simulator") {
  TEST_CASE("frame lengths") {
    // Counted once more by another program, with strings instead of shifts.
    CHECK(sim::frame_bits(0x155, {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55}) == 111);  // nothing to stuff
    CHECK(sim::frame_bits(0x000, {}) == 127);
    CHECK(sim::frame_bits(0x7FF, {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}) == 126);
    CHECK(sim::frame_bits(0x149, {0xA1, 0, 0, 0, 0x64}) == 121);
    CHECK(sim::frame_bits(0x407, {0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 0x07, 0xFF}) == 124);
    for (uint32_t id = 0x141; id < 0x14D; ++id) {
      const unsigned bits = sim::frame_bits(id, {0x92});
      CHECK(bits > 111);
      CHECK(bits <= 135);
    }
  }

  TEST_CASE("arbitration: the lowest ID goes first, and one frame takes as long as its bits") {
    sim::CanBus bus(1e6);
    bus.send({0x149, {1}});
    bus.send({0x142, {2}});
    bus.send({0x241, {3}, 0, 0.0});
    std::vector<uint32_t> order;
    double last = 0.0;
    bus.run(0.001, [&](const sim::CanBus::Frame& f, double when) {
      order.push_back(f.id);
      CHECK(when - last == about(sim::frame_bits(f.id, f.data) * 1e-6));
      last = when;
    });
    CHECK(order == std::vector<uint32_t>{0x142, 0x149, 0x241});
  }

  TEST_CASE("answers as in the manual") {
    Bench b;
    b.angle = 360.0 * kDegree;
    b.wait(0.001);
    CHECK(b.send({0x92}));
    CHECK(b.reply_id == 0x241);
    CHECK(b.reply == Bytes{0x92, 0, 0, 0, 0xA0, 0x8C, 0, 0});  // 2.11
    b.angle = 75.0 * kDegree;
    b.wait(0.001);
    CHECK(b.send({0x94}));
    CHECK(b.reply == Bytes{0x94, 0, 0, 0, 0x4C, 0x1D, 0, 0});  // 2.12
    b.angle = 285.0 * kDegree;
    b.wait(0.001);
    CHECK(b.send({0x94}));
    CHECK(b.reply == Bytes{0x94, 0, 0, 0, 0xB4, 0xE2, 0xFF, 0xFF});  // -75 degrees
    b.angle = 75.0 * kDegree;
    b.wait(0.001);
    b.drive.set_temperature(50.2);
    b.volts = 48.5;
    b.wait(0.0002);
    b.drive.set_errors(0x0004);
    CHECK(b.send({0x9A}));
    CHECK(b.reply == Bytes{0x9A, 0x32, 0, 0, 0xE5, 0x01, 0x04, 0x00});  // 2.13, with its brake still on
    CHECK(b.send({0xB5, 1, 1}));
    CHECK(b.reply == Bytes{0xB5, 1, 1, 'X', '4', '-', 'P', '3'});  // 2.34, with another name
    CHECK(b.send({0xB5, 1, 3}));
    CHECK(b.reply == Bytes{0xB5, 1, 3, 'E', '-', 'L'});
    b.drive.truth().short_name = true;
    CHECK(b.send({0xB5, 1, 3}));
    CHECK(b.reply == Bytes{0xB5, 'X', '4', '-', 'P', '3', '6', '-'});  // before V4.4
    CHECK(b.send({0x80}));
    CHECK(b.reply == Bytes{0x80});  // 2.16
    CHECK(b.send({0x20, 0x01}));
    CHECK(b.reply == Bytes{0x20, 0x01});  // 2.36
  }

  TEST_CASE("a torque command, 2.18: one amp, and the coarse angle in the answer") {
    Bench b;
    b.angle = 45.4 * kDegree;
    b.speed = 500.0 * kDegree;
    b.wait(0.001);
    for (int i = 0; i < 10; ++i) {
      CHECK(b.send({0xA1, 0, 0, 0, 0x64, 0, 0, 0}));
      b.wait(0.002);
    }
    CHECK(b.send({0xA1, 0, 0, 0, 0x64, 0, 0, 0}));
    CHECK(b.reply == Bytes{0xA1, 25, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00});  // 1.00 A, 500 degrees/s, 45 degrees
    CHECK(b.drive.last_torque() == about(b.drive.truth().torque_per_amp, 0.01));
  }

  TEST_CASE("the motion mode's worked example, 4.2") {
    sim::Truth t;
    t.motion_kd = 50.0;  // the full scales of the example
    t.motion_torque = 30.0;
    Bench b(t);
    b.angle = 9.9;
    b.wait(0.001);
    CHECK(b.send(0x401, {0xE6, 0x66, 0x82, 0xE0, 0x52, 0x33, 0x3B, 0x55}));
    CHECK(b.reply_id == 0x501);
    CHECK(b.reply[0] == 1);
    b.wait(0.01);
    // kp 10 on 0.1 rad, kd 10 on 1.02 rad/s, and 0.4168 of 30 N·m
    CHECK(b.drive.last_torque() == about(10.0 * 0.1 + 10.0 * 1.02 + 0.4168 * 30.0, 0.02));
  }

  TEST_CASE("the quirks that matter") {
    Bench b;
    b.volts = 0.0;
    b.wait(0.001);
    CHECK_FALSE(b.send({0x92}));  // no power, no answer
    b.volts = 48.0;
    b.wait(0.1);
    CHECK_FALSE(b.send({0x92}));  // it still starts
    b.wait(0.5);
    CHECK(b.send({0x92}));
    CHECK_FALSE(b.send(0x142, {0x92}));  // not for this drive

    // The communication timeout, 2.32: 50 ms, then limp. With 0 it goes on for ever.
    CHECK(b.send({0xA1, 0, 0, 0, 100}));
    b.wait(1.0);
    CHECK_FALSE(b.drive.limp());
    CHECK(b.send({0xB3, 0, 0, 0, 50}));
    CHECK(b.reply == Bytes{0xB3, 0, 0, 0, 50});
    b.wait(0.045);
    CHECK_FALSE(b.drive.limp());
    b.wait(0.01);
    CHECK(b.drive.limp());

    // A latched error survives everything but a restart, and nothing moves meanwhile.
    b.drive.set_errors(0x0002);
    b.wait(0.001);
    CHECK(b.send({0xA1, 0, 0, 0, 100}));
    b.wait(0.01);
    CHECK(b.drive.last_torque() == 0.0);
    CHECK_FALSE(b.send({0x76}));  // 2.27: no answer
    b.wait(0.5);
    CHECK(b.send({0x9A}));
    CHECK(b.reply[6] == 0);

    // After a power cut it knows its place within one turn only.
    b.angle = 7.0;
    b.wait(0.001);
    b.volts = 0.0;
    b.wait(0.001);
    b.volts = 48.0;
    b.wait(0.5);
    CHECK(b.send({0x92}));
    const int counted = b.reply[4] | b.reply[5] << 8;
    CHECK(counted == about((7.0 / kDegree - 360.0) * 100.0, 0.001));
  }

  TEST_CASE("it warms up under load and cools down again") {
    Bench b;
    b.drive.heat_speed = 100.0;
    for (int i = 0; i < 500; ++i) {
      b.send({0xA1, 0, 0, 0, 0xF4, 0x01, 0, 0});  // 5 A
      b.wait(0.002);
    }
    const double warm = b.drive.temperature();
    CHECK(warm > 40.0);
    b.send({0x80});
    b.wait(1.0);
    CHECK(b.drive.temperature() < warm - 5.0);
  }
}
