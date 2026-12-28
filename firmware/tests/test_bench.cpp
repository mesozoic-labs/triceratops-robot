// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What only the bench may do: the drive's own loops, the timeout test, the load cell, and raw commands to a drive.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <functional>

#include "host.hpp"

using namespace test;
using trike::kCompleteFlags;
namespace fault = trike::link::fault;
namespace flag = trike::link::slot_flag;
namespace warning = trike::link::warning;

namespace {

sim::Options bench(sim::Bench setup, unsigned seed = 1, const char* dut = "x4") {
  sim::Options o = options("bench", seed);
  o.bench.setup = setup;
  o.dut = dut;
  return o;
}

// N·m at the output, from what the load cell shows.
double cell_torque(const sim::World& w, double millivolts_per_volt) {
  const sim::Options& o = w.options();
  return millivolts_per_volt / o.cell_output * o.cell_capacity * o.bench.arm_length;
}

// A stream with one thing for the drive under test. The other drive stays limp.
void command(Host& h, Mode mode, float value, float limit = 0.0F) {
  h.restart_stream();
  h.stream = [=](link::Command& c, double) {
    link::SlotCommand& s = c.slots[0];
    s.mode = static_cast<uint8_t>(mode);
    if (mode == Mode::kTorque) s.torque = value;
    if (mode == Mode::kSpeed) s = {0.0F, value, limit, 0.0F, 0.0F, s.mode, {}};
    if (mode == Mode::kPosition) s = {value, 1.0F, limit, 0.0F, 0.0F, s.mode, {}};
  };
}

}  // namespace

TEST_SUITE("bench") {
  TEST_CASE("an unknown drive runs, on bring-up limits") {
    for (const char* dut : {"x4", "x6"}) {
      for (unsigned seed = 1; seed <= 6; ++seed) {
        CAPTURE(dut);
        CAPTURE(seed);
        sim::World w(bench(sim::Bench::kFree, seed, dut));
        Host h(w);
        REQUIRE(h.activate());
        h.run(0.5);
        CHECK(h.state() == State::kActive);
        CHECK(h.has_warning(warning::kLowLimits));

        // Far more torque than allowed, on an output that turns freely.
        command(h, Mode::kTorque, 30.0F);
        double fastest = 0.0;
        double strongest = 0.0;
        const double end = w.now() + 1.0;
        while (w.now() < end) {
          h.cycle();
          fastest = std::max(fastest, std::fabs(w.plant().axes[0].speed));
          strongest = std::max(strongest, std::fabs(w.drive(1).last_torque()));
        }
        CHECK(h.state() == State::kActive);
        CHECK(h.has_warning(warning::kTorqueClamped));
        const double most = w.drive(1).type().data.rig_first_torque;
        CHECK(strongest <= most * 1.06);  // the real torque per amp may be 5 % above the maker's
        CHECK(strongest > 0.6 * most);
        // The board sees the rotor 3 ms late. If this fails after a change of `first_torque` or `bringup_limits` in
        // robot.yaml, the torque is too much for so low a speed.
        CHECK(fastest < 1.3 * config::kBringupSpeed);
        CHECK(fastest > 0.5 * config::kBringupSpeed);
      }
    }
  }

  TEST_CASE("a drive with a name nobody knows never gives more than the torque asked for") {
    for (const char* dut : {"x4", "x6"}) {
      for (unsigned seed = 1; seed <= 4; ++seed) {
        CAPTURE(dut);
        CAPTURE(seed);
        sim::World w(bench(sim::Bench::kArm, seed, dut));
        w.drive(1).truth().name = "RMD-Y9-5";
        Host h(w);
        REQUIRE(h.select(1) == Result::kOk);
        REQUIRE(h.run_until([&] { return h.has_power(); }));
        h.run(3.0);
        link::Calibration c = w.true_calibration(0);
        c.flags = flag::kModelMatches;  // a person has read the label
        CHECK(h.calibrate(c) == Result::kOk);
        h.hold();
        REQUIRE(h.request(Action::kArm) == Result::kOk);
        REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 2.0));
        command(h, Mode::kTorque, 2.5F);
        h.run(0.5);
        const double torque = std::fabs(w.drive(1).last_torque());
        CHECK(torque < 2.5 * 1.06);  // the real torque per amp may be 5 % above the maker's
        CHECK(torque > 2.5 * 0.45);
        command(h, Mode::kTorque, 30.0F);
        h.run(0.5);
        CHECK(std::fabs(w.drive(1).last_torque()) < config::kBringupTorque * 1.06);  // it might be an X4
      }
    }
  }

  TEST_CASE("the rig's parts limit the torque, whatever the motor could do") {
    struct Row {
      const char* dut;
      const char* name;
    };
    for (const Row& row : {Row{"x4", "X4-P36-36-E-L"}, {"x6", "X6-P20-60-E"}, {"x6", "X6-P20-50-E-L"}}) {
      CAPTURE(row.name);
      sim::World w(bench(sim::Bench::kArm, 3, row.dut));
      w.drive(1).truth().name = row.name;
      Host h(w);
      REQUIRE(h.power_up());
      REQUIRE(h.calibrate(w.true_calibration(0)) == Result::kOk);
      h.run(0.01);
      h.hold(20.0F, 1.0F);
      REQUIRE(h.request(Action::kArm) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
      command(h, Mode::kTorque, 70.0F);
      h.run(config::kRigRiseTime + 0.05);
      const float most = w.drive(1).type().data.rig_torque;
      CHECK(most < w.drive(1).type().data.peak_torque);
      CHECK(h.status.slots[0].target_torque == about(most, 0.001));
      CHECK(h.has_warning(warning::kTorqueClamped));
    }
  }

  TEST_CASE("a drive that has lost its count of whole turns did not move") {
    sim::World w(bench(sim::Bench::kFree, 2));
    Host h(w);
    REQUIRE(h.power_up());
    w.command("hand 1 500");
    for (int i = 0; i < 8; ++i) {
      h.hello();  // a sign of life
      h.run(1.0);
    }
    const float before = h.status.slots[0].position;
    w.command("contactor open");
    h.run(0.1);
    w.command("voltage 0");
    h.run(0.5);
    w.command("voltage normal");
    w.command("contactor free");
    double fastest = 0.0;
    for (int cycle = 0; cycle < 1500; ++cycle) {
      h.cycle();
      fastest = std::max(fastest, static_cast<double>(std::fabs(h.status.slots[0].velocity)));
    }
    REQUIRE((h.status.slots[0].flags & flag::kOnline) != 0);
    CHECK(std::fabs(h.status.slots[0].position - before) > 6.0F);
    CHECK(fastest < 0.5);
  }

  TEST_CASE("until the computer takes over, an output that may be free is held softly") {
    sim::World w(bench(sim::Bench::kFree, 2));
    Host h(w);
    REQUIRE(h.power_up());
    REQUIRE(h.request(Action::kArm) == Result::kOk);
    h.run(config::kGainRampTime + 0.1);
    REQUIRE(h.state() == State::kArming);
    const double here = w.plant().axes[0].angle / kDegree;
    CHECK(w.command("hand 1 " + std::to_string(here + 10.0)).empty());
    h.run(0.3);
    CHECK(h.state() == State::kArming);
    CHECK(std::fabs(h.status.slots[0].target_torque) == about(5.0 * 10.0 * kDegree, 0.2));
  }

  TEST_CASE("the drive's own speed and position loops") {
    for (unsigned seed = 1; seed <= 6; ++seed) {
      CAPTURE(seed);
      sim::World w(bench(sim::Bench::kDisc, seed));
      Host h(w);
      REQUIRE(h.activate());
      const float turn = static_cast<float>(w.drive(1).truth().direction);  // not known to the board: it shows as is
      command(h, Mode::kSpeed, 1.5F, 2.0F);
      h.run(1.5);
      CHECK(h.status.slots[0].velocity == about(1.5, 0.03));
      CHECK(w.plant().axes[0].speed * turn == about(1.5, 0.03));
      command(h, Mode::kSpeed, 9.0F);
      h.run(1.5);
      CHECK(h.has_warning(warning::kSpeedClamped));
      CHECK(h.status.slots[0].velocity == about(config::kBringupSpeed, 0.03));
      command(h, Mode::kSpeed, 0.0F);
      h.run(1.0);
      const float goal = h.status.slots[0].position - 2.0F;
      command(h, Mode::kPosition, goal);
      h.run(4.0);
      CHECK(std::fabs(h.status.slots[0].position - goal) < 0.002F);
      CHECK(h.status.faults == 0);
    }
  }

  TEST_CASE("the drive's own loops press no harder than the command allows") {
    for (const Mode mode : {Mode::kSpeed, Mode::kPosition}) {
      CAPTURE(static_cast<int>(mode));
      sim::World w(bench(sim::Bench::kArm, 2));  // against the load cell
      Host h(w);
      REQUIRE(h.activate());
      const float goal = mode == Mode::kSpeed ? 1.0F : h.status.slots[0].position + 1.0F;
      command(h, mode, goal, 1.5F);
      h.run(1.0);
      CHECK(std::fabs(w.drive(1).last_torque()) == about(1.5, 0.05));
      CHECK(h.status.slots[0].target_torque == about(1.5F, 0.01F));
      command(h, mode, goal);  // 0 stands for the most that this drive may have
      h.run(1.0);
      CHECK(std::fabs(w.drive(1).last_torque()) ==
            about(static_cast<double>(w.drive(1).type().data.rig_first_torque), 0.05));
    }
  }

  TEST_CASE("from one kind of control to another without a kick") {
    for (const Mode before : {Mode::kSpeed, Mode::kPosition, Mode::kTorque}) {
      CAPTURE(static_cast<int>(before));
      sim::World w(bench(sim::Bench::kDisc, 3));
      Host h(w);
      REQUIRE(h.activate());
      command(h, before, before == Mode::kPosition ? h.status.slots[0].position + 0.3F : 0.5F, 3.0F);
      h.run(before == Mode::kTorque ? 0.05 : 2.0);
      h.hold(0.0F, 0.0F);  // no stiffness, no damping, no torque
      h.run(0.014);
      double most = 0.0;
      for (int i = 0; i < 50; ++i) {
        h.cycle();
        most = std::max(most, std::fabs(w.drive(1).last_torque()));
      }
      CHECK(most < 0.05);
      CHECK(h.state() == State::kActive);
    }
  }

  TEST_CASE("TORQUE means torque: the other numbers in the command change nothing") {
    sim::World w(bench(sim::Bench::kArm, 3));
    Host h(w);
    REQUIRE(h.activate());
    h.stream = [&](link::Command& c, double) {
      c.slots[0] = {99.0F, -50.0F, 1.5F, 300.0F, 5.0F, static_cast<uint8_t>(Mode::kTorque), {}};
    };
    h.run(0.5);
    CHECK(h.status.slots[0].target_torque == about(1.5, 0.001));
    CHECK(h.status.slots[0].torque == about(1.5, 0.02));
    CHECK(h.state() == State::kActive);
  }

  // What the boxes really have: electrical/rig/README.md and electrical/README.md.
  // The brake for a falling leg once made the lightest rotor race to and fro between standstill and OVERSPEED here.
  TEST_CASE("a free output runs smoothly at its speed limit") {
    for (const char* dut : {"x4", "x6"}) {
      for (unsigned seed = 1; seed <= fewer(8U); ++seed) {
        CAPTURE(dut);
        CAPTURE(seed);
        sim::World w(bench(sim::Bench::kFree, seed, dut));
        Host h(w);
        REQUIRE(h.power_up());
        REQUIRE(h.calibrate(w.true_calibration(0)) == Result::kOk);
        REQUIRE(h.activate());
        const config::DriveModel& drive = w.drive(1).type().data;
        h.stream = [&](link::Command& c, double) { c.slots[0] = spring(0.0F, 0.0F, 0.0F, 0.5F * drive.peak_torque); };
        h.restart_stream();
        h.run(1.0);
        float low = 1000.0F;
        float high = 0.0F;
        for (int i = 0; i < 300; ++i) {
          h.cycle();
          low = std::min(low, h.status.slots[0].velocity);
          high = std::max(high, h.status.slots[0].velocity);
        }
        CHECK(h.state() == State::kActive);
        CHECK(low > 0.8F * drive.speed_limit);
        CHECK(high < 1.1F * drive.speed_limit);
      }
    }
  }

  TEST_CASE("the rig has no sensor for the bus current, the leg has one") {
    for (const char* profile : {"bench", "leg"}) {
      CAPTURE(profile);
      sim::World w(options(profile, 3));
      Host h(w);
      REQUIRE(h.activate());
      h.run(1.0);
      CHECK(std::isnan(h.status.bus_current) == (profile[0] == 'b'));
      if (profile[0] == 'l') CHECK(h.status.bus_current > 0.0F);
    }
  }

  TEST_CASE("the rig's board gets its power over the USB cable, the leg's board does not") {
    for (const bool rig : {true, false}) {
      for (const bool stuck : {false, true}) {  // the permit's wire touches the Teensy's own 5 V
        CAPTURE(rig);
        CAPTURE(stuck);
        sim::World w(options(rig ? "bench" : "leg"));
        Host h(w);
        REQUIRE(h.activate());
        if (stuck) w.command("permit stuck");
        w.command("usb out");
        h.run(0.06);
        CHECK(w.contactor() == !rig);
        h.run(3.0);
        CHECK_FALSE(w.outputs().permit);
        for (const config::Slot& s : w.slots()) CHECK(w.drive(s.node).limp());
        h.stream = nullptr;
        w.command("usb in");
        h.run(0.5);
        h.identities.clear();
        h.hello();
        h.run(0.01);
        REQUIRE(h.identities.size() == 1);
        CHECK((h.identities[0].uptime_ms < 1000) == rig);
        CHECK(h.state() == (rig ? State::kSetup : State::kFault));
        CHECK(h.has_fault(link::fault::kHostTimeout) == !rig);
        CHECK_FALSE(w.outputs().permit);
      }
    }
  }

  TEST_CASE("the load cell sees the torque, four samples per cycle, and can be tared") {
    sim::World w(bench(sim::Bench::kArm, 4));
    Host h(w);
    REQUIRE(h.activate());
    CHECK((h.status.inputs & link::input::kLoadcellPresent) != 0);
    CHECK(h.request(Action::kTareLoadcell) == Result::kOk);
    command(h, Mode::kTorque, 2.5F);
    h.run(0.5);
    double sum = 0.0;
    int count = 0;
    uint32_t last = h.status.load_cell_us;
    for (int i = 0; i < 100; ++i) {
      h.cycle();
      CHECK(h.status.load_cell_us - last == about(2000, 101));  // they are taken between two cycles
      last = h.status.load_cell_us;
      for (const float sample : h.status.load_cell) {
        if (std::isnan(sample)) continue;
        sum += static_cast<double>(sample);
        ++count;
      }
    }
    CHECK(count == 400);
    CHECK(h.status.load_cell_period_us == 500.0F);
    const sim::Truth& t = w.drive(1).truth();
    const double pressed = cell_torque(w, sum / count) * t.direction;
    const double motor = 2.5 / w.drive(1).type().data.torque_per_amp_rms * t.torque_per_amp;
    CHECK(pressed <= motor + 0.05);  // friction takes its share
    CHECK(pressed >= motor - t.friction - 0.05);

    CHECK(h.request(Action::kTareLoadcell) == Result::kOk);  // under load: this is zero from now on
    h.run(0.1);
    CHECK(std::fabs(h.status.load_cell[0]) < 0.0003F);
  }

  TEST_CASE("the load cell under the foot plate of the leg's stand") {
    sim::World w(options("leg"));
    Host h(w);
    CHECK(h.request(Action::kTareLoadcell) == Result::kWrongState);  // no profile yet
    REQUIRE(h.activate());
    // Nothing touches the plate yet. A cell that somebody has screwed down too hard shows something all the same.
    CHECK((h.status.inputs & link::input::kLoadcellPresent) != 0);
    CHECK(std::fabs(h.status.load_cell[0]) < 0.0003F);
    // The foot plate comes up under the foot, and the joints give way.
    const auto ankle = [&] {
      const auto angle = [&](int i) { return w.plant().axes[static_cast<std::size_t>(i)].angle; };
      return sim::points_of(config::kLegs[2], angle(0), angle(1), angle(2)).ankle[2];
    };
    double plate = ankle() - 0.06;
    while (w.plant().load_cell_force() < 40.0 && plate < ankle()) {
      plate += 0.0005;
      w.command("plate " + std::to_string(plate));
      h.run(0.02);
    }
    h.run(1.0);
    const double force = w.plant().load_cell_force();
    CHECK(force > 30.0);
    const double per_newton = w.options().cell_output / w.options().cell_capacity;
    CHECK(h.status.load_cell[0] == about(force * per_newton, 0.02));
    CHECK(h.request(Action::kTareLoadcell) == Result::kOk);
    h.run(0.1);
    CHECK(std::fabs(h.status.load_cell[0]) < 0.0003F);
    w.command("plate none");
    h.run(1.0);
    CHECK(h.status.load_cell[0] == about(-force * per_newton, 0.02));
    CHECK(h.state() == State::kActive);

    sim::World robot(options("robot"));  // which has none
    Host other(robot);
    REQUIRE(other.power_up());
    CHECK((other.status.inputs & link::input::kLoadcellPresent) == 0);
    CHECK(std::isnan(other.status.load_cell[0]));
    CHECK(other.request(Action::kTareLoadcell) == Result::kNotReady);
    CHECK(other.ack.detail == fault::kSensorLost);
  }

  TEST_CASE("the brake loads a motor that turns, and the load cell sees how much") {
    for (const char* dut : {"x4", "x6"}) {
      CAPTURE(dut);
      sim::World w(bench(sim::Bench::kBrake, 4, dut));
      Host h(w);
      REQUIRE(h.activate());
      CHECK(h.request(Action::kTareLoadcell) == Result::kOk);
      const sim::Truth& t = w.drive(1).truth();
      const double scale = t.torque_per_amp / w.drive(1).type().data.torque_per_amp_rms;  // unknown to the board
      const auto pressed = [&] { return cell_torque(w, h.status.load_cell[0]) * t.direction; };

      const double most = w.drive(1).type().data.rig_first_torque;
      const float speed = 0.7F * config::kBringupSpeed;
      const double brake = 0.4 * most;
      command(h, Mode::kSpeed, speed);
      h.run(1.0);
      CHECK(h.status.slots[0].velocity == about(speed, 0.03));
      CHECK(std::fabs(pressed()) < 0.05);
      CHECK(w.command("brake " + std::to_string(brake)).empty());
      h.run(1.5);
      CHECK(h.status.slots[0].velocity == about(speed, 0.05));
      CHECK(pressed() == about(brake, 0.05));
      const double drag = t.friction + t.damping * speed;
      CHECK(h.status.slots[0].torque * scale == about(brake + drag, 0.1));

      CHECK(w.command("brake 20").empty());  // more than a new drive may do: it stands, and presses as hard as it can
      h.run(1.5);
      CHECK(std::fabs(h.status.slots[0].velocity) < 0.02F);
      // It takes its limit in whole percent of the rated torque, and one percent of an X6 is 0.2 N·m.
      CHECK(pressed() > most * scale - t.friction - 0.3);
      CHECK(pressed() < most * scale + t.friction + 0.1);
      CHECK(h.status.faults == 0);
    }
    sim::World arm(bench(sim::Bench::kArm));
    CHECK_FALSE(arm.command("brake 1").empty());
  }

  TEST_CASE("a calibration on the bench belongs to the drive that is there") {
    sim::Options o = bench(sim::Bench::kFree, 1);
    o.missing = {2};
    sim::World w(o);
    Host h(w);
    REQUIRE(h.select(1) == Result::kOk);
    REQUIRE(h.run_until([&] { return (h.status.slots[0].flags & flag::kModelMatches) != 0; }, 3.0));
    CHECK(h.calibrate(w.true_calibration(0)) == Result::kOk);
    CHECK(h.calibrate(w.true_calibration(1)) == Result::kNoReply);  // or the next one there would inherit it
    CHECK(h.select(1) == Result::kOk);  // a program that starts again chooses the profile again. Nothing is lost
    h.run(0.01);
    CHECK((h.status.slots[0].flags & (flag::kZeroed | flag::kOnline)) == (flag::kZeroed | flag::kOnline));
    CHECK(h.select(0) == Result::kOk);
    CHECK(h.select(1) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.has_power() && (h.status.slots[0].flags & flag::kOnline) != 0; }, 3.0));
    CHECK((h.status.slots[0].flags & flag::kZeroed) == 0);
  }

  TEST_CASE("the second drive may be missing, and takes no part if it comes late") {
    sim::Options o = bench(sim::Bench::kFree, 2);
    o.missing = {2};
    sim::World w(o);
    Host h(w);
    REQUIRE(h.select(1) == Result::kOk);
    h.run(2.5);
    CHECK((h.status.slots[0].flags & flag::kOnline) != 0);
    CHECK((h.status.slots[1].flags & flag::kOnline) == 0);
    CHECK(std::isnan(h.status.slots[1].position));
    h.hold();
    CHECK(h.request(Action::kArm) == Result::kOk);
    h.run(0.8);
    CHECK(h.state() == State::kActive);
    w.command("plug 2");
    h.run(1.0);
    CHECK((h.status.slots[1].flags & flag::kOnline) != 0);
    CHECK(h.state() == State::kActive);
    CHECK(w.drive(2).limp());
    w.command("unplug 2");  // it was no part of the run, so nothing happens
    h.run(0.5);
    CHECK(h.state() == State::kActive);
    // Nobody is left who could sit down, and the motor may still turn. So the contactor opens at once.
    w.command("unplug 1");
    h.run(config::kDriveStale + 0.01);
    CHECK(h.state() == State::kFault);
    CHECK(h.has_fault(fault::kDrivesLost));
    CHECK_FALSE(h.has_fault(fault::kDriveLost));
    CHECK(h.saw(Event::kFaultSet, 3.0F));
    CHECK_FALSE(w.outputs().permit);
  }

  TEST_CASE("does the drive switch itself off when nobody speaks to it?") {
    for (const bool works : {true, false}) {
      for (const bool by_speed : {false, true}) {
        CAPTURE(works);
        CAPTURE(by_speed);
        sim::Options o = bench(by_speed ? sim::Bench::kDisc : sim::Bench::kArm, 5);
        o.timeout_echo = false;
        sim::World w(o);
        w.drive(1).truth().timeout_works = works;
        Host h(w);
        REQUIRE(h.activate());  // on the bench it may run unproven
        CHECK((h.status.slots[0].flags & flag::kTimeoutConfirmed) == 0);
        CHECK(h.request(Action::kTestTimeout, 0) == Result::kNotReady);  // nothing to see yet
        CHECK(h.request(Action::kTestTimeout, 7) == Result::kBadArgument);
        if (by_speed) command(h, Mode::kSpeed, 1.0F);
        else command(h, Mode::kTorque, 1.5F);
        h.run(0.5);
        unsigned frames = 0;
        w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
          if (f.id == config::kCanCommand + 1) ++frames;
        };
        CHECK(h.request(Action::kTestTimeout, 0) == Result::kOk);
        frames = 0;
        const double begun = w.now();
        h.run(4.0 * config::kDriveTimeout - 0.01);
        CHECK(frames == 0);
        CHECK(w.drive(1).limp() == works);
        REQUIRE(h.run_until([&] { return h.state() == State::kSitting; }, 0.1));
        CHECK(w.now() - begun < 4.0 * config::kDriveTimeout + 0.02);
        h.run(0.01);
        CHECK(h.saw(Event::kTimeoutTested, works ? 1.0F : 0.0F));
        CHECK(((h.status.slots[0].flags & flag::kTimeoutConfirmed) != 0) == works);
        REQUIRE(h.run_until([&] { return h.state() == State::kOff; }, config::kSitTime + 0.2));
        CHECK(h.status.faults == 0);
      }
    }
  }

  TEST_CASE(
      "the timeout test is refused while a torque turns the output, also when it has something to press against") {
    sim::Options o = bench(sim::Bench::kBrake, 5);
    o.bench.brake = 1.0;
    sim::World w(o);
    Host h(w);
    REQUIRE(h.activate());
    command(h, Mode::kTorque, 3.0F);
    h.run(0.5);
    CHECK(std::fabs(h.status.slots[0].current) > 0.5F);
    CHECK(std::fabs(h.status.slots[0].velocity) > 0.2F);
    CHECK(h.request(Action::kTestTimeout, 0) == Result::kNotReady);
    CHECK(h.state() == State::kActive);
  }

  // The disc has lost half its speed when the question comes. That proves nothing: a drive that pushes on could do the
  // same against a brake.
  TEST_CASE("a motor that has only become slower has not shown that it lets go") {
    sim::World w(bench(sim::Bench::kDisc, 5));
    w.plant().axes[0].friction = 0.3;
    w.plant().axes[0].damping = 0.03;
    Host h(w);
    REQUIRE(h.activate());
    command(h, Mode::kSpeed, 2.0F);
    h.run(0.8);
    CHECK(h.request(Action::kTestTimeout, 0) == Result::kOk);
    double rest = 0.0;
    CHECK(h.run_until([&] {
      if (h.state() != State::kActive) return true;
      rest = std::fabs(w.plant().axes[0].speed) / 2.0;
      return false;
    }));
    h.run(0.01);
    CHECK(rest > 0.3);
    CHECK(rest < 0.7);
    CHECK(h.saw(Event::kTimeoutTested, 0.0F));
    CHECK((h.status.slots[0].flags & flag::kTimeoutConfirmed) == 0);
  }

  // Nobody knows this drive, but a person has read its label and vouches for it. So it gets the smallest of all limits.
  TEST_CASE("a drive with an unknown name gets the smallest limits of the table") {
    for (const char* type : {"x4", "x6"}) {
      CAPTURE(type);
      sim::World w(bench(sim::Bench::kFree, 5, type));
      w.drive(1).truth().name = "RMD-Y9-5";
      Host h(w);
      REQUIRE(h.select(1) == Result::kOk);
      h.run(3.0);
      link::Calibration c = w.true_calibration(0);
      c.flags |= flag::kModelMatches;
      REQUIRE(h.calibrate(c) == Result::kOk);
      h.hold(10.0F, 0.5F);
      REQUIRE(h.request(Action::kArm) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 2.0));
      command(h, Mode::kSpeed, 50.0F);
      double fastest = 0.0;
      double strongest = 0.0;
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
        if (f.id != config::kCanCommand + 1U || f.data[0] != 0xA2) return;
        const trike::rmd::Order order = trike::rmd::read_order(f.data);
        fastest = std::max(fastest, std::fabs(static_cast<double>(order.velocity)));
        strongest = std::max(strongest, static_cast<double>(order.torque_percent) / 100.0);
      };
      h.run(1.0);
      double least_speed = 1e9, least_torque = 1e9;
      for (const config::DriveModel& m : config::kDrives) {
        least_speed = std::min(least_speed, static_cast<double>(m.speed_limit));
        least_torque = std::min(least_torque, static_cast<double>(m.rig_torque));
      }
      CHECK(fastest == about(least_speed, 0.02));
      // The percentage is one of the rated current of the drive that it really is.
      const sim::DriveType& real = w.drive(1).type();
      CHECK(strongest * real.rated_current * w.drive(1).truth().torque_per_amp < 1.1 * least_torque);
    }
  }

  TEST_CASE("the timeout test is refused where the output could run away") {
    sim::World w(bench(sim::Bench::kFree, 5));
    Host h(w);
    CHECK(h.select(1) == Result::kOk);
    CHECK(h.request(Action::kTestTimeout, 0) == Result::kWrongState);
    REQUIRE(h.activate());
    command(h, Mode::kTorque, 2.0F);
    h.run(0.5);
    CHECK(h.request(Action::kTestTimeout, 0) == Result::kNotReady);
    CHECK(h.state() == State::kActive);
    sim::World leg(options("leg"));
    Host other(leg);
    REQUIRE(other.activate());
    CHECK(other.request(Action::kTestTimeout, 0) == Result::kWrongState);
  }

  TEST_CASE("with a measured motion mode the bench uses it, and leaves it before its scale ends") {
    sim::World w(bench(sim::Bench::kDisc, 6));
    Host h(w);
    REQUIRE(h.power_up());
    link::Calibration c = w.true_calibration(0);
    CHECK(h.calibrate(c) == Result::kOk);
    CHECK(h.request(Action::kSaveCalibration) == Result::kRefused);  // a bench drive is never stored
    unsigned motion = 0;
    unsigned torque = 0;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
      motion += f.id == config::kCanMotionCommand + 1 ? 1 : 0;
      torque += f.id == config::kCanCommand + 1 && f.data[0] == 0xA1 ? 1 : 0;
    };
    h.run(0.01);  // the angle in joint terms
    h.hold(20.0F, 1.0F);
    CHECK(h.request(Action::kArm) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
    CHECK(motion > 0.96 * config::kGainRampTime * config::kLoopHz);
    CHECK(torque == 0);
    CHECK((h.status.slots[0].flags & flag::kFullLimits) != 0);
    // 14 rad on, past the end of the scale at 12.5 rad.
    const float from = h.status.slots[0].position;
    h.restart_stream();
    h.stream = [&](link::Command& m, double t) {
      const float way = static_cast<float>(std::min(4.0 * t, 14.0));
      m.slots[0] = {from + way, t < 3.5 ? 4.0F : 0.0F, 0.0F, 20.0F, 1.0F, static_cast<uint8_t>(Mode::kImpedance), {}};
    };
    h.run(5.0);
    CHECK(h.state() == State::kActive);
    CHECK(torque > 100);
    CHECK(h.status.slots[0].position == about(from + 14.0F, 0.02));
    CHECK(h.status.faults == 0);
    // From out there it can be armed as well. Its angle in the motion mode would be nonsense, so it is not asked for.
    CHECK(h.request(Action::kLimp) == Result::kOk);
    h.run(0.1);
    h.hold(20.0F, 1.0F);
    motion = torque = 0;
    CHECK(h.request(Action::kArm) == Result::kOk);
    h.run(1.0);
    CHECK(h.state() == State::kActive);
    CHECK(motion == 0);
    CHECK(torque > 400);

    // A disc that still turns can be armed. Both ways to read its angle see it a moment apart, and that is no error.
    sim::Axis& disc = w.plant().axes[0];
    const double origin = static_cast<double>(h.status.slots[0].position) - disc.angle;
    for (int k = 0; k < 6; ++k) {
      CAPTURE(k);
      CHECK(h.request(Action::kLimp) == Result::kOk);
      disc.angle = -0.5 - origin;
      disc.speed = 12.0;
      h.run(0.04 + 0.002 * k);  // the limp drive is asked every 11 ms, so ARM comes at another age of its answer
      motion = 0;
      CHECK(h.request(Action::kArm) == Result::kOk);
      REQUIRE(h.state() == State::kArming);
      // It holds the place where it was when ARM succeeded: two cycles ago, now that the computer reads of it.
      const double was = disc.angle + origin - 0.0022 * disc.speed;
      CHECK(std::fabs(static_cast<double>(h.status.slots[0].target_position) - was) < 0.01);
      h.run(0.01);
      CHECK(motion > 3);
    }

    // Close to the end of the scale the manual's two numbers for it differ by three degrees. That must not stop ARM.
    CHECK(h.request(Action::kLimp) == Result::kOk);
    c = w.true_calibration(0);
    c.motion_position_range = c.motion_position_range > 12.53F ? 12.5F : 12.566F;
    CHECK(h.calibrate(c) == Result::kOk);
    h.run(0.1);
    disc.angle += static_cast<double>(10.5F - h.status.slots[0].position);
    disc.speed = 0.0;
    h.run(0.1);
    motion = 0;
    h.hold(20.0F, 1.0F);
    CHECK(h.request(Action::kArm) == Result::kOk);
    h.run(0.8);
    CHECK(h.state() == State::kActive);
    CHECK(motion > 300);

    // Another drive in its place knows nothing of this.
    CHECK(h.request(Action::kLimp) == Result::kOk);
    w.command("unplug 1");
    h.run(1.0);
    w.command("plug 1");
    h.run(1.0);
    CHECK((h.status.slots[0].flags & flag::kOnline) != 0);
    CHECK((h.status.slots[0].flags & (flag::kFullLimits | flag::kZeroed | flag::kMotionConfirmed)) == 0);
  }
}

TEST_SUITE("access") {
  TEST_CASE("the list of commands that may pass, and all others may not") {
    // clang-format off
    const std::vector<sim::Bytes> passes = {
        {0x30, 1}, {0x42}, {0x60}, {0x61}, {0x62}, {0x63}, {0x64}, {0x70}, {0x80}, {0x92}, {0x94}, {0x9A},
        {0x9C}, {0x9D}, {0xB1}, {0xB2}, {0xB5, 1, 1}, {0x20, 1}, {0x20, 4, 0, 0, 1}, {0x20, 5, 0, 0, 9},
        {0xB3, 0, 0, 0, 50}, {0xB3, 0, 0, 0, 0xE8, 3}, {0xB4}};
    // The rest moves the drive, switches its protection off, or makes it unreachable.
    const std::vector<sim::Bytes> refused = {
        {0xB3}, {0xB3, 1, 1, 1}, {0xB3, 0, 0, 0, 0xE9, 3}, {0xB4, 0, 0, 0, 0, 0, 0, 1}, {0x20, 5}, {0x20, 5, 0, 0, 33},
        {0x20, 2}, {0x20, 3}, {0x20, 6}, {0x20, 7}, {0x20, 8}, {0x20, 0}, {0xB6}, {0x31}, {0x32}, {0x43}, {0x44},
        {0x73}, {0x77}, {0x78}, {0x81}, {0xA1}, {0xA2}, {0xA4}, {0xA6}, {0xA8}, {0xA9}, {0}, {0xFF}, {0x79}, {0x88}};
    // clang-format on
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    const auto ask = [&](const sim::Bytes& data, Result expected) {
      CAPTURE(int{data[0]});
      CAPTURE(int{data[1]});
      const auto polled = [](uint8_t command) { return command == 0x92 || command == 0x9A || command == 0x80; };
      unsigned sent = 0;
      w.on_board_frame = [&](std::size_t bus, const trike::CanFrame& f) {
        if (polled(f.data[0])) return;  // these go out anyway
        ++sent;
        CHECK(bus == 0);
        CHECK(f.id == config::kCanCommand + 8);
        CHECK(std::equal(f.data.begin(), f.data.end(), data.begin()));
      };
      CHECK(h.access(0, 8, data) == expected);
      CHECK(h.reply.node == 8);
      CHECK(h.reply.data[0] == data[0]);
      if (!polled(data[0])) CHECK(sent == (expected == Result::kOk ? 1 : 0));
    };
    for (const sim::Bytes& data : passes) ask(data, Result::kOk);
    for (const sim::Bytes& data : refused) ask(data, Result::kRefused);
  }

  TEST_CASE("limits of the addressing, silence, and wrong moments") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    CHECK(h.access(3, 8, {0x92}) == Result::kBadArgument);
    CHECK(h.access(0, 0, {0x92}) == Result::kBadArgument);
    CHECK(h.access(0, 33, {0x92}) == Result::kBadArgument);
    CHECK(h.access(0, 20, {0x92}) == Result::kNoReply);  // nobody there
    CHECK(h.access(0, 20, {0x64}) == Result::kNoReply);  // and no calibration of it that could be forgotten
    CHECK(h.access(1, 8, {0x92}) == Result::kNoReply);   // nobody on that bus
    CHECK(h.access(0, 8, {0x76}) == Result::kOk);        // the restart is not answered
    h.run(1.0);
    CHECK(h.all_online());
    const unsigned before = h.replies;  // a second one while the first is under way
    link::DriveAccess m{0, 20, {}, {0x92}};
    h.send(m);
    h.send(m);
    h.run(0.002);
    CHECK(h.replies == before + 1);
    CHECK(h.reply.result == static_cast<uint8_t>(Result::kRefused));
    h.run(0.2);
    CHECK(h.replies == before + 2);
    CHECK(h.reply.result == static_cast<uint8_t>(Result::kNoReply));
    w.command(order("voltage", config::kBusTrip + 0.5));  // a fault while one is under way
    h.send(m);
    REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, 0.05));
    h.run(0.002);
    CHECK(h.replies == before + 3);
    CHECK(h.reply.result == static_cast<uint8_t>(Result::kWrongState));
    w.command("voltage normal");
    h.run(1.5);
    REQUIRE(h.request(Action::kClear) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }));
    CHECK(h.replies == before + 3);
    h.hold();
    REQUIRE(h.request(Action::kArm) == Result::kOk);
    CHECK(h.access(0, 8, {0x92}) == Result::kWrongState);
  }

  TEST_CASE("after a command that writes its ROM a drive may hear nothing for a while. ARM waits for it") {
    for (unsigned seed = 1; seed <= fewer(8U); ++seed) {
      CAPTURE(seed);
      sim::World w(options("leg", seed));
      Host h(w);
      REQUIRE(h.power_up());
      h.hold();
      h.run(0.5);
      CHECK(h.access(0, 8, {0x20, 4, 0, 0, 1}) == Result::kOk);
      CHECK(h.request(Action::kArm) == Result::kOk);
    }
  }

  TEST_CASE("a silent drive gets a ROM-writing command once, not again and again") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    w.drive(8).truth().unknown_command = 0x64;
    unsigned sent = 0;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) { sent += f.data[0] == 0x64 ? 1 : 0; };
    CHECK(h.access(0, 8, {0x64}) == Result::kNoReply);
    h.run(1.0);
    CHECK(sent == 1);
  }

  TEST_CASE("a drive that answers only after it has written its ROM is heard. Other answers come at once or never") {
    for (const uint8_t command : {0x64, 0x30}) {
      CAPTURE(int{command});
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      w.drive(8).truth().unknown_command = command;
      bool sent = false;
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) { sent = sent || f.data[0] == command; };
      const unsigned before = h.replies;
      h.send(link::DriveAccess{0, 8, {}, {command}});
      REQUIRE(h.run_until([&] { return sent; }, 1.0));
      h.run(0.2);
      w.controller().on_can(0, {config::kCanReply + 8, {command, 0, 0, 0, 7}}, w.now_us());
      h.run(0.004);
      CHECK(h.replies == before + 1);
      CHECK(h.reply.result == static_cast<uint8_t>(command == 0x64 ? Result::kOk : Result::kNoReply));
      if (command == 0x64) CHECK(h.reply.data[4] == 7);
    }
  }

  TEST_CASE("moving a drive's zero makes the stored one worthless") {
    for (const sim::Bytes data : {sim::Bytes{0x64}, sim::Bytes{0x63}, sim::Bytes{0x20, 1}}) {
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      CHECK((h.status.slots[1].flags & flag::kZeroed) != 0);
      CHECK(h.access(0, 8, data) == Result::kOk);
      h.run(0.01);
      CHECK((h.status.slots[1].flags & flag::kZeroed) == 0);
      CHECK((h.status.slots[0].flags & flag::kZeroed) != 0);
      CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
      CHECK(h.ack.detail == 2);
      // Nobody asked for a SAVE, and yet the old zero is not back after a restart. The rest still holds.
      w.restart(link::ResetCause::kPower);
      h.run(0.5);
      REQUIRE(h.power_up());
      CHECK((h.status.slots[1].flags & (flag::kZeroed | flag::kDirectionConfirmed)) == flag::kDirectionConfirmed);
      CHECK((h.status.slots[0].flags & flag::kZeroed) != 0);
    }
  }

  TEST_CASE("a drive on the bench has the CAN ID of one in the robot, but is another one") {
    sim::World w(options("robot", 3));
    Host h(w);
    REQUIRE(h.select(1) == Result::kOk);
    h.run(0.01);
    for (std::size_t i = 0; i < 2; ++i) CHECK((h.status.slots[i].flags & flag::kZeroed) == 0);
    CHECK(h.access(0, 1, {0x64}) == Result::kNoReply);
    REQUIRE(h.select(3) == Result::kOk);
    h.run(0.1);
    for (std::size_t i = 0; i < 12; ++i) CHECK((h.status.slots[i].flags & flag::kZeroed) != 0);
    REQUIRE(h.select(1) == Result::kOk);
    CHECK(h.access(0, 2, {0x20, 5, 0, 0, 1}) == Result::kNoReply);  // but this one may be meant for the robot
    REQUIRE(h.select(3) == Result::kOk);
    h.run(0.1);
    for (std::size_t i = 0; i < 12; ++i) {
      CHECK(((h.status.slots[i].flags & flag::kZeroed) != 0) == (w.slots()[i].node != 1));
    }
  }

  TEST_CASE("what is measured or erased on the bench never reaches the calibration stored for the robot") {
    sim::World robot(options("robot", 3));
    for (const bool erase : {false, true}) {
      CAPTURE(erase);
      sim::World w(bench(sim::Bench::kFree, 1));
      w.storage() = robot.storage();
      w.restart(link::ResetCause::kPower);
      Host h(w);
      REQUIRE(h.power_up());
      for (std::size_t i = 0; i < 2; ++i) CHECK(h.calibrate(w.true_calibration(i)) == Result::kOk);
      if (erase) CHECK(h.request(Action::kEraseCalibration, 255) == Result::kOk);
      REQUIRE(h.select(3) == Result::kOk);
      for (uint8_t i = 0; i < 12; ++i) {
        CAPTURE(i);
        h.send(link::ReadCalibration{i, {}});
        h.run(0.01);
        CHECK(h.calibration.slot == i);
        CHECK(h.calibration.drive_zero == robot.true_calibration(i).drive_zero);
        CHECK((h.calibration.flags & flag::kZeroed) != 0);
      }
    }
  }

  TEST_CASE("the stored zero is forgotten before the drive moves its own, whenever the power goes") {
    for (int cycles = 0; cycles < 260; cycles += kSanitized ? 20 : 4) {
      CAPTURE(cycles);
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      bool moved = false;
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) { moved = moved || f.data[0] == 0x64; };
      h.send(link::DriveAccess{0, 8, {}, {0x64}});
      for (int i = 0; i < cycles; ++i) h.cycle();
      w.restart(link::ResetCause::kPower);
      h.run(0.5);
      REQUIRE(h.power_up());
      if (moved) CHECK((h.status.slots[1].flags & flag::kZeroed) == 0);
      if (cycles == 256) CHECK(moved);
    }
  }

  TEST_CASE("memory that cannot be written: the drive's zero stays where it is") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    unsigned sent = 0;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) { sent += f.data[0] == 0x64 ? 1 : 0; };
    w.storage_works = false;
    CHECK(h.access(0, 8, {0x64}) == Result::kStorageFailed);
    h.run(0.5);
    CHECK(sent == 0);
    CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
    w.storage_works = true;
    CHECK(h.access(0, 8, {0x64}) == Result::kOk);
    CHECK(sent == 1);
  }

  TEST_CASE("one thing at a time: a request while an access waits is refused, and each gets its own answer") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    h.send(link::DriveAccess{0, 8, {}, {0x64}});
    CHECK(h.request(Action::kSaveCalibration) == Result::kWrongState);
    CHECK(h.request(Action::kEraseCalibration, 1) == Result::kWrongState);
    CHECK(h.request(Action::kArm) == Result::kWrongState);
    CHECK(h.calibrate(w.true_calibration(1)) == Result::kWrongState);
    REQUIRE(h.run_until([&] { return h.replies == 1; }, 1.0));
    CHECK(h.reply.result == static_cast<uint8_t>(Result::kOk));
    h.run(0.1);
    // A fault while the memory is being written ends the access. The write goes on, and nobody gets a wrong answer.
    CHECK(h.calibrate(w.true_calibration(1)) == Result::kOk);
    h.send(link::DriveAccess{0, 8, {}, {0x64}});
    h.run(0.02);
    w.command(order("voltage", config::kBusTrip + 0.5));
    REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, 0.05));
    h.run(0.01);
    CHECK(h.reply.result == static_cast<uint8_t>(Result::kWrongState));
    const unsigned replies = h.replies;
    const unsigned acks = h.acks;
    h.run(1.0);
    CHECK(h.replies == replies);
    CHECK(h.acks == acks);
    CHECK((h.status.slots[1].flags & flag::kZeroed) == 0);
  }

  TEST_CASE("a request while an answer is awaited is refused, for the answer may change what it needs") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    const std::function<Result()> requests[] = {
        [&] { return h.request(Action::kSaveCalibration); }, [&] { return h.request(Action::kEraseCalibration, 1); },
        [&] { return h.request(Action::kArm); }, [&] { return h.calibrate(w.true_calibration(1)); },
        [&] { return h.select(1); }};
    for (const auto& ask : requests) {
      const unsigned before = h.replies;
      h.send(link::DriveAccess{0, 20, {}, {0x92}});  // nobody is there, so it takes 0.1 s
      CHECK(ask() == Result::kWrongState);
      CHECK(h.replies == before);
      REQUIRE(h.run_until([&] { return h.replies > before; }, 0.2));
    }
    CHECK(h.request(Action::kSaveCalibration) == Result::kOk);
  }

  TEST_CASE("a drive that gets another drive's CAN ID does not inherit its calibration") {
    sim::World w(options("leg", 3));
    w.command("id 8 20");  // the old drive 8 has gone, a new one takes its place
    Host h(w);
    REQUIRE(h.select(2) == Result::kOk);
    h.run(3.0);
    CHECK((h.status.slots[1].flags & flag::kZeroed) != 0);  // that was the old one's
    CHECK(h.access(0, 20, {0x20, 5, 0, 0, 8}) == Result::kOk);
    CHECK(h.access(0, 20, {0x76}) == Result::kOk);
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    REQUIRE(h.power_up());
    CHECK((h.status.slots[1].flags & (kCompleteFlags | flag::kTimeoutConfirmed)) == 0);
    CHECK((h.status.slots[0].flags & kCompleteFlags) == kCompleteFlags);
    CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
    // Giving a drive the ID that it has changes nothing.
    CHECK(h.access(0, 9, {0x20, 5, 0, 0, 9}) == Result::kOk);
    CHECK((h.status.slots[2].flags & kCompleteFlags) == kCompleteFlags);
    // Where nothing is known nothing has to be forgotten, and the memory is not worn.
    h.notices.clear();
    CHECK(h.access(0, 8, {0x64}) == Result::kOk);
    CHECK(h.access(0, 9, {0x20, 5, 0, 0, 8}) == Result::kOk);
    CHECK_FALSE(h.saw(Event::kCalibrationSaved, 0.0F));
    // Half a calibration is forgotten as well.
    link::Calibration c = w.true_calibration(1);
    c.flags = flag::kDirectionConfirmed;
    CHECK(h.calibrate(c) == Result::kOk);
    CHECK(h.access(0, 9, {0x20, 5, 0, 0, 8}) == Result::kOk);
    CHECK(h.saw(Event::kCalibrationSaved, 0.0F));
    CHECK((h.status.slots[1].flags & flag::kDirectionConfirmed) == 0);
    w.restart(link::ResetCause::kPower);
    h.run(0.5);
    REQUIRE(h.select(2) == Result::kOk);
    h.run(0.1);
    CHECK((h.status.slots[1].flags & flag::kDirectionConfirmed) == 0);
  }

  TEST_CASE("a new drive gets its CAN ID") {
    sim::World w(options("leg", 3));
    w.command("id 8 1");  // as it comes from the maker
    Host h(w);
    REQUIRE(h.select(2) == Result::kOk);
    h.run(3.0);
    CHECK((h.status.slots[1].flags & flag::kOnline) == 0);
    CHECK(h.access(0, 1, {0x20, 5, 0, 0, 8}) == Result::kOk);
    h.run(0.5);
    CHECK((h.status.slots[1].flags & flag::kOnline) == 0);  // only after a restart (2.36)
    CHECK(h.access(0, 1, {0x76}) == Result::kOk);
    h.run(1.5);
    CHECK(h.all_online());
  }

  // The small capacitor of the rig once made the virtual supply shoot over to 57 V. A dead clamp left it there.
  TEST_CASE("OUTPUT off and on: the bus comes back without shooting over") {
    for (const char* capacitor : {"0.0002", "0.00083", "0.0016"}) {
      for (const char* clamp : {"0", "1"}) {
        CAPTURE(capacitor);
        CAPTURE(clamp);
        sim::World w(bench(sim::Bench::kFree, 3));
        Host h(w);
        CHECK(w.command(std::string("set capacitor ") + capacitor).empty());
        CHECK(w.command(std::string("set clamp ") + clamp).empty());
        REQUIRE(h.select(1) == Result::kOk);
        REQUIRE(h.run_until([&] { return h.has_power(); }, 3.0));
        for (const double off : {0.05, 1.0, 3.0}) {
          CAPTURE(off);
          CHECK(w.command("supply off").empty());
          h.run(off);
          CHECK(w.command("supply on").empty());
          float most = 0.0F;
          const double end = w.now() + 0.5;
          while (w.now() < end) {
            h.cycle();
            most = std::max(most, h.status.bus_voltage);
          }
          CHECK(most > 47.5F);
          CHECK(most < 48.5F);
          CHECK(h.status.faults == 0);
        }
      }
    }
  }
}
