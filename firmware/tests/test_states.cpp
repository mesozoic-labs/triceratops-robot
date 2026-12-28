// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// From SETUP to ACTIVE and back, and every reason not to.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <set>

#include "host.hpp"

using namespace test;
namespace fault = trike::link::fault;
namespace flag = trike::link::slot_flag;

namespace {

double biggest_torque(sim::World& w) {
  double most = 0.0;
  for (const config::Slot& s : w.slots()) most = std::max(most, std::fabs(w.drive(s.node).last_torque()));
  return most;
}

bool all_limp(sim::World& w) {
  return std::all_of(w.slots().begin(), w.slots().end(), [&](const config::Slot& s) { return w.drive(s.node).limp(); });
}

double degrees(double radians) { return radians / kDegree; }

}  // namespace

TEST_SUITE("states") {
  TEST_CASE("SETUP: the board says who it is, answers, and sends nothing to the drives") {
    sim::World w(options("leg"));
    Host h(w);
    unsigned frames = 0;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame&) { ++frames; };
    h.stream = [](link::Command& c, double) {
      for (link::SlotCommand& s : c.slots) s = spring(0.1F, 100.0F, 1.0F, 1.0F);
    };
    h.run(0.5);
    REQUIRE(h.identities.size() == 1);
    CHECK(h.identities[0].config_hash == config::kConfigHash);
    CHECK(h.identities[0].virtual_board == 1);
    CHECK(h.identities[0].reset_cause == static_cast<uint8_t>(link::ResetCause::kPower));
    CHECK(std::string(h.identities[0].design_revision) == config::kDesignRevision);
    CHECK(h.saw(Event::kBoot, 0.0F));
    h.hello();
    h.run(0.01);
    CHECK(h.identities.size() == 2);

    CHECK(h.state() == State::kSetup);
    CHECK(h.request(Action::kArm) == Result::kWrongState);
    CHECK(h.request(Action::kSit) == Result::kWrongState);
    CHECK(h.request(Action::kClear) == Result::kWrongState);
    CHECK(h.request(Action::kLimp) == Result::kOk);
    CHECK(h.request(Action::kSaveCalibration) == Result::kWrongState);
    CHECK(h.request(static_cast<Action>(99)) == Result::kBadArgument);
    CHECK(h.access(0, 7, {0x92}) == Result::kWrongState);
    CHECK(h.answer_to(h.send(link::ReadCalibration{0, {}})) == Result::kBadArgument);
    h.run(0.2);
    w.command("sensor 57");  // nothing is wrong here yet: there is no permit that a fault could take back
    h.run(0.1);
    CHECK(h.state() == State::kSetup);
    CHECK(h.status.faults == 0);
    CHECK(frames == 0);
    CHECK_FALSE(w.outputs().permit);  // and so there is no power
    CHECK_FALSE(w.contactor());
  }

  TEST_CASE("a profile is taken only from a computer with the same configuration") {
    sim::World w(options("leg"));
    Host h(w);
    CHECK(h.select(2, config::kConfigHash ^ 1U) == Result::kWrongConfig);
    CHECK(h.ack.detail == config::kConfigHash);
    CHECK(h.select(9) == Result::kBadArgument);
    CHECK(h.state() == State::kSetup);
    CHECK(h.select(2) == Result::kOk);
    h.cycle();
    CHECK(h.state() == State::kOff);
    CHECK(h.status.slot_count == 3);
    CHECK(h.select(0) == Result::kOk);
    h.cycle();
    CHECK(h.state() == State::kSetup);
    REQUIRE(h.activate());
    CHECK(h.select(2) == Result::kWrongState);
    CHECK(h.select(0) == Result::kWrongState);
    CHECK(h.state() == State::kActive);
  }

  TEST_CASE("OFF: questions at a modest rate, no torque, and the angles follow a hand") {
    for (const char* profile : {"bench", "leg", "robot"}) {
      CAPTURE(profile);
      sim::World w(options(profile));
      Host h(w);
      REQUIRE(h.power_up());
      h.hold();  // commands mean nothing here
      h.run(0.5);
      std::map<uint8_t, unsigned> frames;
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
        CHECK(f.id < config::kCanMotionCommand);
        ++frames[f.data[0]];
      };
      w.bus_loads();
      h.run(2.0);
      const double per_drive = 2.0 * static_cast<double>(w.slots().size());
      std::set<uint8_t> kinds;
      for (const auto& [kind, count] : frames) kinds.insert(kind);
      CHECK(kinds == std::set<uint8_t>{0x80, 0x92, 0x9A});
      CHECK(frames[0x92] / per_drive == about(93.75, 0.03));  // per second
      CHECK(frames[0x9A] / per_drive == about(15.6, 0.07));
      CHECK(w.bus_loads()[0] < 0.15);
      CHECK(biggest_torque(w) == 0.0);

      w.command(std::string("hand ") + w.slots()[0].name + " 10");
      h.run(1.0);
      // The hand gives way a little to the friction.
      CHECK(degrees(w.plant().axes[0].angle) == about(10.0, 0.15));
      if (std::string(profile) != "bench") {
        CHECK(std::fabs(h.status.slots[0].position - w.plant().axes[0].angle) < 0.002);
      } else {  // direction and zero are not known: the bare drive angle
        const sim::Truth& t = w.drive(1).truth();
        CHECK(std::fabs(h.status.slots[0].position - (t.direction * w.plant().axes[0].angle + t.zero)) < 0.002);
      }
    }
  }

  TEST_CASE("the whole way and back, calibrated") {
    for (const char* profile : {"leg", "robot"}) {
      for (unsigned seed = 1; seed <= fewer(4U); ++seed) {
        CAPTURE(profile);
        CAPTURE(seed);
        sim::World w(options(profile, seed));
        Host h(w);
        REQUIRE(h.power_up());
        const link::Status before = h.status;
        for (std::size_t i = 0; i < w.slots().size(); ++i) {
          CHECK((h.status.slots[i].flags & flag::kFullLimits) != 0);
          CHECK((h.status.slots[i].flags & flag::kModelMatches) != 0);
        }
        h.hold();
        CHECK(h.request(Action::kArm) == Result::kOk);
        const double armed = w.now();
        CHECK(h.status.state == static_cast<uint8_t>(State::kArming));
        REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
        CHECK(w.now() - armed == about(config::kGainRampTime, 0.05));
        for (std::size_t i = 0; i < w.slots().size(); ++i) {
          CAPTURE(i);
          // Nothing has moved, but for joints that lay on their stop: they are drawn back to the soft limit.
          const config::Slot& slot = w.slots()[i];
          const float rest = std::clamp(before.slots[i].position, slot.soft.low, slot.soft.high);
          CHECK(before.slots[i].position > slot.stop.low - 0.01F);  // the rubber gives way a little
          CHECK(before.slots[i].position < slot.stop.high + 0.01F);
          CHECK(std::fabs(h.status.slots[i].position - rest) < 0.02F);
        }

        // Every joint goes 12 degrees toward the middle of its range and back in two seconds.
        const auto way = [&](std::size_t i) {
          return inward(w.slots()[i], before.slots[i].position) * static_cast<float>(12.0 * kDegree);
        };
        h.restart_stream();
        h.stream = [&](link::Command& c, double t) {
          for (std::size_t i = 0; i < w.slots().size(); ++i) {
            const float wave = 0.5F * way(i) * (1.0F - std::cos(3.14159F * static_cast<float>(t)));
            c.slots[i] = spring(before.slots[i].position + wave, 150.0F, 5.0F);
          }
        };
        h.run(1.0);
        for (std::size_t i = 0; i < w.slots().size(); ++i) {
          CAPTURE(i);
          CHECK(std::fabs(h.status.slots[i].position - before.slots[i].position - way(i)) < 0.06F);
          CHECK(std::fabs(h.status.slots[i].target_position - before.slots[i].position - way(i)) < 0.005F);
        }
        h.run(1.0);
        CHECK(h.status.faults == 0);
        CHECK(h.request(Action::kSit) == Result::kOk);
        CHECK(h.state() == State::kSitting);
        REQUIRE(h.run_until([&] { return h.state() != State::kSitting; }, config::kSitTime + 0.2));
        CHECK(h.state() == State::kOff);  // no fault, so the power stays on
        CHECK(h.status.faults == 0);
        CHECK(w.outputs().permit);
        h.run(0.05);
        CHECK(all_limp(w));
        CHECK(biggest_torque(w) == 0.0);
      }
    }
  }

  TEST_CASE("while it sits, the drives brake: joints give way slowly, they do not fall") {
    for (const bool in_the_drive : {true, false}) {
      CAPTURE(in_the_drive);
      // Degrees to which a hand pulls the joint, like the weight on it. On bring-up limits the drives brake with 3 N·m.
      const int pull = in_the_drive ? 25 : 6;
      double fastest[2] = {0.0, 0.0};
      for (const bool sits : {false, true}) {
        sim::World w(options("leg", 3));
        Host h(w);
        REQUIRE(h.power_up());
        for (uint8_t i = 0; i < 3 && !in_the_drive; ++i) {
          link::Calibration c = w.true_calibration(i);
          c.flags = static_cast<uint8_t>(c.flags & ~flag::kMotionConfirmed);
          CHECK(h.calibrate(c) == Result::kOk);
        }
        REQUIRE(h.activate());
        w.command("hand rl_pitch " + std::to_string(pull));
        CHECK(h.request(sits ? Action::kSit : Action::kLimp) == Result::kOk);
        const double end = w.now() + 0.9;
        while (w.now() < end) {
          h.cycle();
          fastest[sits] = std::max(fastest[sits], std::fabs(w.plant().axes[1].speed));
        }
        CHECK(w.plant().axes[1].angle > 0.6 * pull * kDegree);
      }
      MESSAGE("fastest: limp ", fastest[false], ", sitting ", fastest[true], " rad/s");
      CHECK(fastest[true] < 0.8 * fastest[false]);
    }
  }

  // What the drives are told while they sit: no stiffness, and the damping of robot.yaml, no more and no less.
  TEST_CASE("the order for sitting is the damping of robot.yaml") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.activate());
    const link::Calibration c = w.true_calibration(1);
    const trike::rmd::MotionScale scale{c.motion_position_range, c.motion_velocity_range, c.motion_torque_range,
                                        c.motion_kp_max, c.motion_kd_max};
    unsigned frames = 0;
    CHECK(h.request(Action::kSit) == Result::kOk);
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
      if (f.id != config::kCanMotionCommand + 8U) return;
      const trike::rmd::Motion m = trike::rmd::read_motion(f.data, scale);
      CHECK(m.kp == 0.0F);
      CHECK(std::fabs(m.kd - config::kDampKd) <= scale.kd / 4095.0F);
      ++frames;
    };
    h.run(0.5 * config::kSitTime);
    CHECK(frames > 100);
  }

  // The table "what the lights mean" in chapter 7 of the guide.
  TEST_CASE("lights and fan in every state") {
    sim::Options o = options("leg", 3);
    o.stop_delay = 1.5;  // or a stop would not let it sit down
    sim::World w(o);
    Host h(w);
    const auto lights = [&](double seconds, double red, double green, float fan) {
      double reds = 0.0;
      double greens = 0.0;
      int n = 0;
      const State state = h.state();
      for (const double end = w.now() + seconds; w.now() < end; ++n) {
        h.cycle();
        reds += w.outputs().red;
        greens += w.outputs().green;
        CHECK(w.outputs().fan == fan);
      }
      CHECK(reds / n == doctest::Approx(red).epsilon(0.01));
      CHECK(greens / n == doctest::Approx(green).epsilon(0.01));
      CHECK(h.state() == state);
    };
    h.run(0.4);
    REQUIRE(h.state() == State::kSetup);
    lights(2.0, 0.0, 0.5, 0.0F);
    REQUIRE(h.power_up());
    h.run(1.0);
    lights(2.0, 0.0, 1.0, 0.4F);
    w.command(order("heat 8", config::kTemperatureWarn - 15.0));
    h.run(0.5);
    lights(0.1, 0.0, 1.0, 1.0F);
    w.command("heat 8 25");
    h.run(0.5);
    h.hold();
    REQUIRE(h.request(Action::kArm) == Result::kOk);
    h.run(0.01);
    REQUIRE(h.state() == State::kArming);
    lights(0.6 * config::kGainRampTime, 1.0, 0.0, 1.0F);
    REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
    h.run(0.01);
    lights(0.5, 1.0, 1.0, 1.0F);
    w.press_stop();
    REQUIRE(h.run_until([&] { return h.state() == State::kSitting; }, 0.1));
    h.run(0.01);
    lights(0.5 * config::kSitTime, 1.0, 0.0, 1.0F);
    REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, config::kSitTime));
    h.run(0.01);
    lights(2.0, 0.5, 0.0, 0.4F);
  }

  TEST_CASE("the board reports when it spoke to a drive, when that answered, its torque, and what got lost") {
    for (const bool in_the_drive : {false, true}) {  // who computes the torque
      CAPTURE(in_the_drive);
      sim::Options o = options("leg", 3);
      o.start_by_hand = true;
      sim::World w(o);
      Host h(w);
      REQUIRE(h.select(2) == Result::kOk);
      h.run(0.5);
      for (std::size_t i = 0; i < 3; ++i) CHECK(h.status.slots[i].missed == 0);  // nobody expects an answer yet
      CHECK(h.status.command_age_ms == 65535);                                   // there was no command yet
      w.command("start");
      REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
      for (uint8_t i = 0; i < 3; ++i) {
        link::Calibration c = w.true_calibration(i);
        if (!in_the_drive) c.flags &= static_cast<uint8_t>(~flag::kMotionConfirmed);
        REQUIRE(h.calibrate(c) == Result::kOk);
      }
      REQUIRE(h.activate());
      float push = 0.0F;
      h.stream = [&](link::Command& c, double) {
        for (std::size_t i = 0; i < 3; ++i) c.slots[i] = spring(0.0F, config::kStandKp, config::kStandKd, push);
      };
      h.run(1.0);
      w.command("pin all in");  // every joint presses against its zeroing pin
      push = 2.5F;
      h.run(0.5);

      // Orders and answers as they pass on the bus.
      const uint32_t order = (in_the_drive ? config::kCanMotionCommand : config::kCanCommand) + 7;
      const uint32_t answer = (in_the_drive ? config::kCanMotionReply : config::kCanReply) + 7;
      const auto counts = [&](const trike::CanFrame& f) { return in_the_drive || f.data[0] == 0xA1; };
      std::array<uint32_t, 3> ordered{};
      std::array<uint32_t, 3> answered{};
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
        if (f.id >= order && f.id < order + 3 && counts(f)) ordered[f.id - order] = w.now_us();
      };
      w.on_drive_frame = [&](std::size_t, const trike::CanFrame& f, double when) {
        if (f.id < answer || f.id >= answer + 3 || !counts(f)) return;
        answered[f.id - answer] = w.now_us() - static_cast<uint32_t>(std::lround((w.now() - when) * 1e6));
      };
      h.run(0.01);
      for (int cycle = 0; cycle < 100; ++cycle) {
        const link::Status before = h.status;
        const std::array<uint32_t, 3> seen = answered;
        h.cycle();
        for (std::size_t i = 0; i < 3; ++i) {
          const link::SlotState& s = h.status.slots[i];
          CHECK(s.sent_us == ordered[i]);
          CHECK(std::abs(static_cast<int32_t>(s.received_us - seen[i])) <= 1);
          // The answer is the one to the order before.
          const uint32_t delay = s.received_us - before.slots[i].sent_us;
          CHECK(delay > 200);
          CHECK(delay < 1800);
          const sim::VirtualDrive& d = w.drive(static_cast<int>(7 + i));
          const double torque = w.slots()[i].sign * d.truth().direction * d.last_torque();
          CHECK(torque > 1.8);
          CHECK(s.torque == about(torque, 0.05));
        }
      }
      const link::Status before = h.status;
      w.command("mute 8");
      h.run(0.006);
      w.command("unmute 8");
      h.run(0.1);
      CHECK(h.state() == State::kActive);
      CHECK(h.status.slots[0].missed == before.slots[0].missed);
      CHECK(h.status.slots[1].missed - before.slots[1].missed >= 3);
      CHECK(h.status.slots[1].missed - before.slots[1].missed <= 6);
      CHECK(h.status.slots[2].missed == before.slots[2].missed);
      CHECK(h.has_warning(link::warning::kReplyMissed));
    }
  }

  TEST_CASE("LIMP cuts at once") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.activate());
    CHECK(h.request(Action::kLimp) == Result::kOk);
    h.run(0.01);
    CHECK(h.state() == State::kOff);
    CHECK(all_limp(w));
    REQUIRE(h.request(Action::kArm) == Result::kOk);  // and SIT while it arms
    CHECK(h.request(Action::kSit) == Result::kOk);
    CHECK(h.state() == State::kSitting);
    CHECK(h.request(Action::kSit) == Result::kOk);  // twice does no harm
  }

  TEST_CASE("after a stop nothing moves until somebody clears, arms and commands") {
    sim::World w(options("robot"));
    Host h(w);
    REQUIRE(h.activate());
    w.press_stop();
    h.run(0.02);
    CHECK(h.state() == State::kSitting);
    CHECK(h.has_fault(fault::kStopRequest));
    CHECK(w.contactor());  // there is time to sit
    CHECK(w.outputs().permit);
    h.run(config::kSitTime + 0.02);
    CHECK(h.state() == State::kFault);
    CHECK_FALSE(w.outputs().permit);
    h.run(0.06);  // the supervisor board takes its time too
    CHECK_FALSE(w.contactor());

    // The computer goes on sending all the time. Releasing the button, and even power, change nothing.
    w.release_stop();
    h.run(1.0);
    CHECK(h.state() == State::kFault);
    CHECK_FALSE(w.contactor());
    CHECK(h.request(Action::kArm) == Result::kWrongState);
    CHECK(h.request(Action::kClear) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.all_online(); }, 3.0));
    h.run(1.0);
    CHECK(h.state() == State::kOff);
    CHECK(all_limp(w));
    CHECK(biggest_torque(w) == 0.0);
    CHECK(h.request(Action::kArm) == Result::kOk);
    CHECK(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
  }

  TEST_CASE("a stop may be cleared while it is still pressed, but not armed") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.activate());
    w.press_stop();
    REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, 2.0));
    CHECK(h.request(Action::kClear) == Result::kOk);
    h.run(3.0);
    CHECK_FALSE(w.contactor());
    CHECK(h.state() == State::kOff);
    CHECK(h.request(Action::kArm) == Result::kNotReady);
    CHECK((h.ack.detail & fault::kStopRequest) != 0);
    CHECK((h.ack.detail & fault::kContactorOpen) != 0);
  }

  TEST_CASE("a stop in OFF: the stop circuit takes its 1.5 s to open the contactor, and that is no fault") {
    sim::World w(options("robot"));
    Host h(w);
    REQUIRE(h.power_up());
    w.press_stop();
    h.run(1.4);
    CHECK(w.contactor());
    h.run(2.0);
    CHECK_FALSE(w.contactor());
    CHECK(h.state() == State::kOff);
    CHECK(h.status.faults == 0);
  }

  // One life of a robot whose computer does its part without knowing about the button. Someone presses it at `moment`:
  // no torque a moment after sit_time, then the contactor opens, and it stays like that. An armed board opens it
  // itself. In OFF it keeps its permit, because the start button works only with it, and the stop circuit opens it
  // after 1.5 s. Returns when things happened, or negative numbers.
  struct Life {
    double asked = -1.0;    // ARM was sent
    double written = -1.0;  // the first drive got 0xB3
    double active = -1.0;
  };
  Life life_with_a_stop(const char* profile, unsigned seed, double moment) {
    CAPTURE(profile);
    CAPTURE(seed);
    CAPTURE(moment);
    const uint8_t number = profile[0] == 'r' ? 3 : profile[0] == 'l' ? 2 : 1;
    sim::Options o = options(profile, seed);
    if (number == 2) o.stop_delay = 1.5;  // as on the robot, but with three motors it is faster to compute
    sim::World w(o);
    Host h(w);
    enum { kSelect, kWait, kArm, kRun, kSit } next = kSelect;
    Life life;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
      if (life.written < 0.0 && f.id < config::kCanMotionCommand && f.data[0] == 0xB3) life.written = w.now();
    };
    double dark_at = 0.0;
    while (w.now() < moment + std::max(config::kSitTime + 0.15, 1.6)) {
      const bool armed = h.state() == State::kArming || h.state() == State::kActive;
      if (w.now() < moment) dark_at = moment + (armed ? config::kSitTime + 0.08 : 1.53);
      else w.press_stop();
      if (next == kSelect && w.now() > 0.35) {
        h.send(link::SelectProfile{config::kConfigHash, number, 0, {}});
        next = kWait;
      } else if (next == kWait && h.all_online() && h.has_power()) {
        h.hold(100.0F, 2.0F);
        next = kArm;
      } else if (next == kArm) {
        h.send(link::Request{0, static_cast<uint8_t>(Action::kArm), {}});
        life.asked = w.now();
        next = kRun;
      } else if (next == kRun && w.now() > life.asked + 2.0) {
        h.send(link::Request{0, static_cast<uint8_t>(Action::kSit), {}});
        next = kSit;
      }
      h.cycle();
      if (life.active < 0.0 && h.state() == State::kActive) life.active = w.now();
      if (w.now() < moment + config::kSitTime + 0.03) continue;
      CHECK(biggest_torque(w) == 0.0);
      CHECK((h.state() == State::kFault || h.state() == State::kOff || h.state() == State::kSetup));
      if (w.now() > dark_at) CHECK_FALSE(w.contactor());
    }
    w.release_stop();  // and the button for the start gets pressed as well. Still nothing may move
    h.run(0.8);
    CHECK(biggest_torque(w) == 0.0);
    CHECK((h.state() == State::kFault || h.state() == State::kOff));
    return life;
  }

  TEST_CASE("a stop at every moment") {
    // From before the first message to after the last. ARM comes about 1.1 s after the start, SIT two seconds later.
    for (double moment = 0.31; moment < 4.2; moment += kSanitized ? 0.412 : 0.103) {
      const auto seed = static_cast<unsigned>(moment * 1000.0);
      life_with_a_stop("bench", seed, moment);
      life_with_a_stop("leg", seed, moment);
      if (seed % 4 == 0) life_with_a_stop("robot", seed, moment);
    }
    // While it arms, every single cycle is another moment: the request, then 0xB3, the answers, the look at the motion
    // mode and the first order to hold, then the first order of the computer.
    const Life quiet = life_with_a_stop("leg", 1, 3.0);
    REQUIRE(quiet.asked > 0.5);
    REQUIRE(quiet.written > quiet.asked);
    REQUIRE(quiet.active > quiet.written + 0.8 * config::kGainRampTime);
    REQUIRE(quiet.active < 2.5);
    for (const double start : {quiet.asked, quiet.written, quiet.active}) {
      for (int cycle = -2; cycle < fewer(16); ++cycle) life_with_a_stop("leg", 1, start + 0.002 * cycle);
    }
  }

  TEST_CASE("the computer falls silent") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.activate());
    const auto still = h.stream;
    const float way = inward(w.slots()[1], h.status.slots[1].position);
    float last = 0.0F;
    h.stream = [&](link::Command& c, double t) {
      still(c, t);
      c.slots[1].position += way * 0.5F * static_cast<float>(t);  // on the way somewhere
      last = c.slots[1].position;
    };
    h.restart_stream();
    h.run(0.3);
    h.stream = nullptr;
    const double silent = w.now();
    float furthest = -10.0F;
    while (w.now() < silent + 0.9 * config::kHostTimeout) {
      h.cycle();
      furthest = std::max(furthest, way * h.status.slots[1].target_position);
    }
    CHECK(h.state() == State::kActive);
    CHECK(furthest == about(way * last, 0.001F));  // it goes to the last target and waits there
    REQUIRE(h.run_until([&] { return h.state() == State::kSitting; }, 0.5));
    CHECK(w.now() - silent == about(config::kHostTimeout, 0.15));
    CHECK(h.has_fault(fault::kHostTimeout));
    CHECK(h.run_until([&] { return h.state() == State::kFault; }, config::kSitTime + 0.2));
    CHECK(std::any_of(h.notices.begin(), h.notices.end(),
                      [](const link::Notice& n) { return n.event == static_cast<uint8_t>(Event::kHostLost); }));
  }

  // A computer that hangs, or a program that was killed, must not leave the power on until somebody comes by.
  TEST_CASE("the computer falls silent while no motor works: its power goes, and it does not come back by itself") {
    for (const char* profile : {"bench", "leg", "robot"}) {
      CAPTURE(profile);
      sim::Options o = options(profile, 3, profile[0] != 'b');
      o.start_by_hand = true;
      sim::World w(o);
      Host h(w);
      const auto told = [&] {  // how long the computer was silent, as often as the board said so
        std::vector<float> all;
        for (const link::Notice& n : h.notices) {
          if (n.event == static_cast<uint8_t>(Event::kHostLost)) all.push_back(n.value);
        }
        return all;
      };
      const auto start = [&] {
        w.command("start");
        return h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0);
      };
      CHECK_FALSE(h.power_up());  // it chooses the profile. Nobody has pressed START
      REQUIRE(start());

      // Once a second it says something. That is enough, however long nobody does anything.
      for (double t = 0.0; t < 1.5 * config::kHostGone; t += 1.0) {
        h.hello();
        h.run(1.0);
      }
      CHECK(w.contactor());
      CHECK(told().empty());

      h.hello();
      const double silent = w.now();
      h.run(config::kHostGone - 0.02);
      CHECK(w.outputs().permit);
      h.run(0.04);
      CHECK_FALSE(w.outputs().permit);
      h.run(0.3);
      CHECK_FALSE(w.contactor());
      h.run(2.0 * config::kHostGone);
      CHECK(h.state() == State::kOff);  // that is all that happens
      CHECK(h.status.faults == 0);
      REQUIRE(told().size() == 1);
      CHECK(told()[0] == about(1000.0 * config::kHostGone, 0.01));

      // It is back. The board permits power again, but a person has to press START.
      h.hello();
      const double silence = w.now() - silent;
      h.run(5.0);
      CHECK(w.outputs().permit);
      CHECK_FALSE(w.contactor());
      REQUIRE(told().size() == 2);  // whoever comes back wants to know why the contactor is open
      CHECK(told()[1] == about(1000.0 * silence, 0.01));
      CHECK(h.request(Action::kArm) == Result::kNotReady);
      CHECK((h.ack.detail & fault::kContactorOpen) != 0);
      REQUIRE(start());
      CHECK(h.activate());
      h.run(0.5);
      CHECK(h.state() == State::kActive);
    }
  }

  TEST_CASE("the board's clock starts again at zero while the computer is silent") {
    for (const double before : {0.001, 0.5, 0.999}) {  // share of the time that the board waits
      CAPTURE(before);
      sim::Options o = options("leg", 3);
      o.clock = static_cast<uint32_t>(4294967296.0 - 1e6 * (3.0 + before * config::kHostGone));
      sim::World w(o);
      Host h(w);
      REQUIRE(h.power_up());
      REQUIRE(w.now() < 3.0);
      h.run(3.0 - w.now());
      h.hello();
      h.run(config::kHostGone - 0.02);
      CHECK(w.contactor());
      h.run(0.4);
      CHECK_FALSE(w.contactor());
    }
  }

  TEST_CASE("a program can ask for less patience, but not for more") {
    sim::World w(options("leg", 4));
    Host h(w);
    // The last one is another program, which does not ask: it must not inherit the wish of the one before.
    for (const int silence : {20, 1, static_cast<int>(10.0F * config::kHostGone) - 1, 255, 20, 0}) {
      CAPTURE(silence);
      const double seconds = silence == 0 ? config::kHostGone : std::min(0.1 * silence, 1.0 * config::kHostGone);
      REQUIRE(h.select(2, config::kConfigHash, static_cast<uint8_t>(silence)) == Result::kOk);
      REQUIRE(h.run_until([&] {
        if (std::lround(w.now() * 500.0) % 25 == 0) h.hello();
        return h.has_power();
      }));
      h.hello();
      const double silent = w.now();
      CHECK(h.run_until([&] { return !w.outputs().permit; }, config::kHostGone + 1.0));
      CHECK(w.now() - silent == about(seconds, 0.05));
      h.run(0.3);
      CHECK_FALSE(w.contactor());
    }
  }

  TEST_CASE("the computer falls silent at any moment after ARM: the drives go limp, and the power goes") {
    for (const double after : {0.0, 0.1, 0.3, 0.45, 0.5, 0.55, 0.6, 0.8, 1.0, 1.1, 1.5, 2.0}) {
      CAPTURE(after);
      sim::World w(options("leg", 5));
      Host h(w);
      REQUIRE(h.power_up());
      h.hold();
      h.send(link::Request{0, static_cast<uint8_t>(Action::kArm), {}});
      h.run(after);
      h.stream = nullptr;
      h.run(4.0);
      CHECK(h.state() == State::kFault);
      CHECK(h.status.faults == fault::kHostTimeout);
      CHECK(all_limp(w));
      CHECK_FALSE(w.contactor());
      h.run(config::kHostGone + 0.4);  // in this state nothing more happens
      CHECK(h.status.faults == fault::kHostTimeout);

      CHECK(h.request(Action::kClear) == Result::kOk);
      CHECK(h.activate());
    }
  }

  TEST_CASE("only a message that the board understands is a sign of life") {
    std::mt19937 random(9);
    for (int kind = 0; kind < 5; ++kind) {
      CAPTURE(kind);
      sim::World w(options("leg", 6));
      Host h(w);
      REQUIRE(h.power_up());
      const link::Command command{};
      const auto babble = [&] {
        uint8_t data[link::kMaxEncoded];
        std::size_t size = 0;
        switch (kind) {
          case 0:  // noise on the line
            size = 100;
            for (std::size_t i = 0; i < size; ++i) data[i] = static_cast<uint8_t>(random());
            break;
          case 1:  // a message that got damaged on its way
            size = link::encode(command, 1, 0, data);
            data[1 + random() % 20] ^= 0x10;
            break;
          case 2:  // the beginning of a message, again and again
            size = link::encode(command, 1, 0, data) / 2;
            break;
          case 3:  // a message of another version
            size = link::encode(static_cast<link::Type>(0x7E), 1, 0, &command, 8, data);
            break;
          default:  // the right number, but not as long as it should be
            size = link::encode(link::Type::kCommand, 1, 0, &command, sizeof command - 1, data);
        }
        w.from_host(data, size);
      };
      const double end = w.now() + config::kHostGone + 0.4;
      while (w.now() < end) {
        babble();
        h.run(0.02);
      }
      CHECK(h.state() == State::kOff);
      CHECK_FALSE(w.outputs().permit);
      CHECK_FALSE(w.contactor());

      const uint8_t zero = 0;  // as every program does when it begins
      w.from_host(&zero, 1);
      h.hello();
      h.run(0.1);
      CHECK(w.outputs().permit);
      CHECK(h.activate());
    }
  }

  TEST_CASE("the contactor does not open when the computer has gone") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.power_up());
    w.command("contactor weld");
    h.run(config::kHostGone + 0.4);
    CHECK(h.state() == State::kFault);
    CHECK(h.status.faults == fault::kContactorStuck);
  }

  TEST_CASE("without commands ARMING does not become ACTIVE") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.power_up());
    CHECK(h.request(Action::kArm) == Result::kOk);
    h.run(config::kGainRampTime + 0.4);
    CHECK(h.state() == State::kArming);
    h.run(0.2);
    CHECK(h.state() == State::kSitting);
    CHECK(h.has_fault(fault::kHostTimeout));
  }

  TEST_CASE("one command, or a stream that has ended, is not a stream") {
    for (const bool one : {true, false}) {
      CAPTURE(one);
      sim::World w(options("leg"));
      Host h(w);
      REQUIRE(h.activate());  // what came before this run does not count
      CHECK(h.request(Action::kSit) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.state() == State::kOff; }));
      h.hold();
      const auto stream = h.stream;
      h.stream = nullptr;
      CHECK(h.request(Action::kArm) == Result::kOk);
      h.run(one ? config::kGainRampTime - 0.02 : 0.02);
      h.stream = stream;
      h.run(one ? 0.002 : 0.04);
      h.stream = nullptr;
      h.run(one ? config::kHostTimeout - 0.01 : config::kGainRampTime);
      CHECK(h.state() == State::kArming);
      h.stream = stream;
      h.run(0.05);
      CHECK(h.state() == State::kActive);
    }
  }

  TEST_CASE("the first target must be near the joint") {
    for (const bool far : {false, true}) {
      sim::World w(options("leg"));
      Host h(w);
      REQUIRE(h.power_up());
      const float here = h.status.slots[1].position;
      h.hold();
      const auto still = h.stream;
      h.stream = [&](link::Command& c, double t) {
        still(c, t);
        c.slots[1].position = here + (far ? 0.2F : 0.1F);
      };
      CHECK(h.request(Action::kArm) == Result::kOk);
      h.run(config::kGainRampTime + 0.1);
      CHECK(h.state() == (far ? State::kSitting : State::kActive));
      CHECK(h.has_fault(fault::kBadCommand) == far);
      if (far) CHECK(h.saw(Event::kCommandRejected, 1.0F));
    }
  }

  TEST_CASE("the first target of POSITION must be near as well. TORQUE and SPEED have no target") {
    for (const Mode mode : {Mode::kPosition, Mode::kTorque, Mode::kSpeed}) {
      CAPTURE(static_cast<int>(mode));
      sim::World w(options("bench", 3));
      Host h(w);
      REQUIRE(h.power_up());
      const float far = h.status.slots[0].position + 0.3F;
      h.stream = [&](link::Command& c, double) {
        c.slots[0].mode = static_cast<uint8_t>(mode);
        c.slots[0].position = far;
      };
      CHECK(h.request(Action::kArm) == Result::kOk);
      h.run(config::kGainRampTime + 0.1);
      CHECK(h.state() == (mode == Mode::kPosition ? State::kSitting : State::kActive));
      CHECK(h.has_fault(fault::kBadCommand) == (mode == Mode::kPosition));
    }
  }

  // The robot goes limp at once, but what was wrong still has to be cleared.
  TEST_CASE("LIMP while the robot sits down after a fault ends in FAULT, after SIT in OFF") {
    for (const bool faulty : {false, true}) {
      CAPTURE(faulty);
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.activate());
      if (faulty) h.stream = nullptr;
      else CHECK(h.request(Action::kSit) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.state() == State::kSitting; }, 0.2));
      CHECK(h.request(Action::kLimp) == Result::kOk);
      h.run(0.004);
      CHECK(h.state() == (faulty ? State::kFault : State::kOff));
      CHECK(biggest_torque(w) == 0.0);
      CHECK(w.outputs().permit != faulty);
    }
  }

  // The board learns the rhythm from the computer's own time stamps.
  TEST_CASE("between two commands the targets move in a straight line, whatever the computer's rhythm") {
    struct Rhythm {
      unsigned sent;     // us between two commands
      unsigned stamped;  // the same by the computer's clock
      double line;       // s until the target has arrived
    };
    // A stamp that makes no sense, or a pause of more than two periods: 0.01 s, as if nothing were special.
    for (const Rhythm& r : {Rhythm{20000, 20000, 0.020},
                            {10000, 10000, 0.010},
                            {4000, 4000, 0.004},
                            {30000, 30000, 0.010},
                            {20000, 0, 0.010},
                            {20000, 4000000000U, 0.010}}) {
      CAPTURE(r.sent);
      CAPTURE(r.stamped);
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.activate());
      h.stream = nullptr;
      h.run(0.05);
      const float here = h.status.slots[1].target_position;
      const float way = 0.02F * inward(w.slots()[1], here);
      uint32_t stamp = 5;
      const auto send = [&](float position) {
        link::Command c{};
        for (uint8_t i = 0; i < 3; ++i) c.slots[i] = spring(h.status.slots[i].target_position, 150.0F, 5.0F);
        c.slots[1].position = position;
        uint8_t data[link::kMaxEncoded];
        w.from_host(data, link::encode(c, 1, stamp += r.stamped, data));
      };
      const int cycles = static_cast<int>(r.sent / 2000);
      send(here);
      for (int i = 0; i < cycles; ++i) h.cycle();
      send(here + way);
      for (int i = 1; i <= cycles; ++i) {
        h.cycle();
        const auto share = static_cast<float>(std::min(0.002 * (i - 1) / r.line, 1.0));
        CHECK(std::fabs(h.status.slots[1].target_position - here - way * share) < 0.0005F);
      }
      CHECK(h.state() == State::kActive);
    }
  }

  TEST_CASE("a command that is no number, or no sane one, is a fault and never a motion") {
    const float bad_numbers[] = {NAN, INFINITY, -INFINITY, 1e30F, -1e30F, 1e6F, -1.0F};
    for (int field = 0; field < 7; ++field) {
      for (const float bad : bad_numbers) {
        if (field >= 5 && bad != 1e6F) continue;
        if (bad == -1.0F && field != 3 && field != 4) continue;  // a spring that pushes, a damper that drives
        CAPTURE(field);
        CAPTURE(bad);
        sim::World w(options("leg", 3));
        Host h(w);
        REQUIRE(h.activate());
        const auto still = h.stream;
        double most = 0.0;
        w.on_board_frame = [&](std::size_t, const trike::CanFrame&) { most = std::max(most, biggest_torque(w)); };
        const double calm = biggest_torque(w);
        h.stream = [&](link::Command& c, double t) {
          still(c, t);
          link::SlotCommand& s = c.slots[2];
          if (field == 0) s.position = bad;
          if (field == 1) s.velocity = bad;
          if (field == 2) s.torque = bad;
          if (field == 3) s.kp = bad;
          if (field == 4) s.kd = bad;
          if (field == 5) s.mode = 200;
          if (field == 6) s.mode = static_cast<uint8_t>(Mode::kTorque);  // bench only
        };
        h.run(0.03);
        CHECK(h.state() == State::kSitting);
        CHECK(h.has_fault(fault::kBadCommand));
        CHECK(h.saw(Event::kCommandRejected, 2.0F));
        h.run(0.2);
        CHECK(most <= calm + 1.0);
      }
    }
  }

  TEST_CASE("on the bench a kind of control that does not exist is a fault too") {
    for (const uint8_t mode : {5, 6, 200, 255}) {
      CAPTURE(int{mode});
      sim::World w(options("bench", 3));
      Host h(w);
      REQUIRE(h.activate());
      const auto still = h.stream;
      h.stream = [&](link::Command& c, double t) {
        still(c, t);
        c.slots[0].mode = mode;
      };
      h.run(0.03);
      CHECK(h.state() == State::kSitting);
      CHECK(h.has_fault(fault::kBadCommand));
    }
  }

  TEST_CASE("numbers of an idle drive mean nothing") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.activate());
    const auto still = h.stream;
    h.stream = [&](link::Command& c, double t) {
      still(c, t);
      c.slots[0] = {NAN, NAN, NAN, NAN, NAN, static_cast<uint8_t>(Mode::kIdle), {}};
    };
    h.run(0.5);
    CHECK(h.state() == State::kActive);
    CHECK(std::fabs(w.drive(7).last_torque()) < 0.02);
    CHECK(std::fabs(h.status.slots[0].target_torque) < 0.02F);
  }
}

TEST_SUITE("arming") {
  // What stands in the way, and the refusal it must give.
  TEST_CASE("refused, with the reason") {
    struct Case {
      const char* what;
      std::function<void(sim::World&)> spoil;
      Result result;
      uint32_t detail;
    };
    const Case cases[] = {
        {"nothing", [](sim::World&) {}, Result::kOk, 0},
        {"stop pressed", [](sim::World& w) { w.press_stop(); }, Result::kNotReady, fault::kStopRequest},
        {"contactor open", [](sim::World& w) { w.command("contactor open"); }, Result::kNotReady,
         fault::kContactorOpen},
        {"low voltage", [](sim::World& w) { w.command(order("voltage", config::kBusMin - 0.5)); }, Result::kNotReady,
         fault::kBusUndervoltage},
        {"high voltage", [](sim::World& w) { w.command(order("voltage", config::kBusClamp + 0.5)); }, Result::kNotReady,
         fault::kBusOvervoltage},
        {"no voltage reading", [](sim::World& w) { w.command("sensor nan"); }, Result::kNotReady, fault::kSensorLost},
        {"wrong voltage reading", [](sim::World& w) { w.command("sensor 43"); }, Result::kNotReady, fault::kSensorLost},
        {"one drive gone", [](sim::World& w) { w.command("unplug 8"); }, Result::kNotReady, fault::kDriveLost},
        {"two drives gone",
         [](sim::World& w) {
           w.command("unplug 8");
           w.command("unplug 9");
         },
         Result::kNotReady, fault::kDrivesLost},
        {"one drive mute", [](sim::World& w) { w.command("mute 7"); }, Result::kNotReady, fault::kDriveLost},
        {"a drive's error", [](sim::World& w) { w.command("error 9 0x2"); }, Result::kNotReady, fault::kDriveError},
        {"a hot drive", [](sim::World& w) { w.command(order("heat 7", config::kTemperatureLimit + 1.0)); },
         Result::kNotReady, fault::kDriveHot},
        {"a drive that does not tell how warm it is", [](sim::World& w) { w.drive(8).truth().unknown_command = 0x9A; },
         Result::kNotReady, fault::kDriveLost},
        {"a drive turned on its flange", [](sim::World& w) { w.drive(8).truth().zero += 2.5; }, Result::kNotReady,
         fault::kPositionLimit},
        {"the same, the other way", [](sim::World& w) { w.drive(8).truth().zero -= 2.5; }, Result::kNotReady,
         fault::kPositionLimit},
        {"bus off", [](sim::World& w) { w.command("bus 0 off"); }, Result::kNotReady, fault::kCanError},
        {"no answer to 0xB3", [](sim::World& w) { w.drive(8).truth().unknown_command = 0xB3; }, Result::kNoReply,
         1U << 1},
        {"no answer in the motion mode", [](sim::World& w) { w.drive(9).truth().unknown_command = 0x400; },
         Result::kNoReply, 1U << 2},
        {"another scale in the motion mode", [](sim::World& w) { w.drive(9).truth().motion_position = 11.0; },
         Result::kAnglesDisagree, 1U << 2},
        {"two angles that are 3 degrees apart", [](sim::World& w) { w.drive(8).truth().motion_turns = 3.0 / 360.0; },
         Result::kAnglesDisagree, 1U << 1},
    };
    for (const Case& c : cases) {
      CAPTURE(c.what);
      sim::World w(options("leg", 5));
      Host h(w);
      REQUIRE(h.power_up());
      h.hold();
      c.spoil(w);
      h.run(1.0);
      CHECK(h.request(Action::kArm) == c.result);
      CHECK((h.ack.detail & c.detail) == c.detail);
      h.run(0.1);
      CHECK(h.state() == (c.result == Result::kOk ? State::kArming : State::kOff));
      if (c.result != Result::kOk) {
        CHECK(all_limp(w));
        CHECK(biggest_torque(w) == 0.0);
      }
    }
  }

  // The question in the motion mode switches the drives on, without torque. After a refusal they must not have to wait
  // for their turn to be told to stay limp, so ARM is tried at every moment of the round in which they are asked.
  TEST_CASE("an ARM that is refused after the question in the motion mode leaves every drive limp at once") {
    for (int turn = 0; turn < 8; ++turn) {
      CAPTURE(turn);
      sim::World w(options("leg", 5));
      w.drive(9).truth().motion_position = 11.0;
      Host h(w);
      REQUIRE(h.power_up());
      h.run(0.5 + 0.008 * turn);
      CHECK(h.request(Action::kArm) == Result::kAnglesDisagree);
      h.run(0.004);
      CHECK(all_limp(w));
    }
  }

  TEST_CASE("the contactor counts as closed when the drives have measured the new voltage, so ARM works at once") {
    for (unsigned seed = 1; seed <= 6; ++seed) {
      CAPTURE(seed);
      sim::World w(options("leg", seed));
      Host h(w);
      REQUIRE(h.power_up());
      h.run(0.6);
      w.command("contactor open");
      REQUIRE(h.run_until([&] { return w.volts() < 36.0; }));
      w.command("contactor free");
      REQUIRE(h.run_until([&] { return h.has_power(); }));
      CHECK(h.request(Action::kArm) == Result::kOk);
    }
  }

  TEST_CASE("the wrong drive in a slot") {
    sim::World w(options("leg", 5));
    w.drive(8).truth().name = sim::is_x6(w.drive(8).type().data) ? "X4-P36-36-E" : "X6-P20-60-E";
    Host h(w);
    REQUIRE(h.select(2) == Result::kOk);
    h.run(3.0);
    CHECK((h.status.slots[0].flags & flag::kModelMatches) != 0);
    CHECK((h.status.slots[1].flags & flag::kModelMatches) == 0);
    CHECK(h.request(Action::kArm) == Result::kNotReady);
    CHECK(h.ack.detail == fault::kWrongDrive);
    link::Calibration c = w.true_calibration(1);
    c.flags |= flag::kModelMatches;  // what the drive says counts more than what a person has read
    CHECK(h.calibrate(c) == Result::kOk);
    CHECK((h.status.slots[1].flags & flag::kModelMatches) == 0);
    CHECK(h.request(Action::kArm) == Result::kNotReady);
    CHECK(h.ack.detail == fault::kWrongDrive);
  }

  // The motion mode reaches two turns either way. A drive that counts from further away would run out of numbers.
  TEST_CASE("a drive whose own zero is almost two turns away from the joint's does not arm") {
    for (const double zero : {-11.4, 9.8, 11.4}) {  // rad, and the joint may be anywhere in its range
      CAPTURE(zero);
      sim::World w(options("leg", 5));
      Host h(w);
      REQUIRE(h.power_up());
      w.drive(8).truth().zero = zero;
      CHECK(h.calibrate(w.true_calibration(1)) == Result::kOk);
      h.run(0.5);
      h.hold();
      const bool room = std::fabs(zero) < 10.0;
      CHECK(h.request(Action::kArm) == (room ? Result::kOk : Result::kAnglesDisagree));
      if (!room) CHECK(h.ack.detail == 1U << 1);
    }
  }

  TEST_CASE("a drive with a name nobody knows needs a person who has read its label") {
    for (const bool read : {false, true}) {
      sim::World w(options("leg", 5));
      w.drive(8).truth().name = "RMD-Y9-5";
      Host h(w);
      REQUIRE(h.select(2) == Result::kOk);
      h.run(3.0);
      if (read) {
        link::Calibration c = w.true_calibration(1);
        c.flags |= flag::kModelMatches;
        CHECK(h.calibrate(c) == Result::kOk);
      }
      CHECK(h.request(Action::kArm) == (read ? Result::kOk : Result::kNotReady));
    }
  }

  TEST_CASE("a drive's name: in the form of V4.4, in the older one, or not at all") {
    for (const bool short_name : {false, true}) {
      CAPTURE(short_name);
      sim::World w(options("leg", 5));
      for (const int node : {7, 8, 9}) w.drive(node).truth().short_name = short_name;
      Host h(w);
      CHECK(h.power_up());
    }
    // A drive that ignores the question, and one that always answers with the first part.
    for (const bool silent : {true, false}) {
      CAPTURE(silent);
      sim::World w(options("leg", 5));
      sim::Truth& t = w.drive(8).truth();
      t.short_name = false;
      if (silent) t.unknown_command = 0xB5;
      unsigned questions = 0;
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
        questions += f.id == config::kCanCommand + 8 && f.data[0] == 0xB5 ? 1 : 0;
      };
      if (!silent) t.only_first_part = true;
      Host h(w);
      REQUIRE(h.select(2) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.has_power(); }));
      h.run(3.0);
      CHECK(((h.status.slots[1].flags & flag::kModelMatches) != 0) == !silent);
      CHECK(questions >= 20);
      questions = 0;
      h.run(1.0);
      CHECK(questions == 0);  // it does not ask for ever
      if (silent) {
        CHECK(h.request(Action::kArm) == Result::kNotReady);
        CHECK(h.ack.detail == fault::kWrongDrive);
        link::Calibration c = w.true_calibration(1);
        c.flags |= flag::kModelMatches;  // a person has read the label
        CHECK(h.calibrate(c) == Result::kOk);
      }
      CHECK(h.request(Action::kArm) == Result::kOk);
    }
  }

  TEST_CASE("without zero or direction nothing arms on the leg, and the slots are named") {
    for (const uint8_t missing : {uint8_t{flag::kZeroed}, uint8_t{flag::kDirectionConfirmed}}) {
      sim::World w(options("leg", 2, false));
      Host h(w);
      REQUIRE(h.power_up());
      h.hold();
      CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
      CHECK(h.ack.detail == 7);
      for (uint8_t i = 0; i < 3; ++i) {
        link::Calibration c = w.true_calibration(i);
        c.flags = flag::kZeroed | flag::kDirectionConfirmed | flag::kTimeoutConfirmed;
        if (i == 1) c.flags &= static_cast<uint8_t>(~missing);
        CHECK(h.calibrate(c) == Result::kOk);
      }
      h.hold();
      CHECK(h.request(Action::kArm) == Result::kNotCalibrated);
      CHECK(h.ack.detail == 2);
      CHECK(h.state() == State::kOff);
    }
  }

  TEST_CASE("a communication timeout that a drive does not confirm must have been seen to work") {
    for (const bool confirmed : {false, true}) {
      sim::Options o = options("leg", 4, false);
      o.timeout_echo = false;  // the drives answer 0xB3 as in the manual's example, with zeros
      sim::World w(o);
      Host h(w);
      REQUIRE(h.power_up());
      for (uint8_t i = 0; i < 3; ++i) {
        link::Calibration c = w.true_calibration(i);
        if (!confirmed && i == 2) c.flags &= static_cast<uint8_t>(~flag::kTimeoutConfirmed);
        CHECK(h.calibrate(c) == Result::kOk);
      }
      h.hold();
      CHECK(h.request(Action::kArm) == (confirmed ? Result::kOk : Result::kTimeoutUnproven));
      if (!confirmed) CHECK(h.ack.detail == 4);
    }
  }

  TEST_CASE("0xB3 is written once per drive and power cycle, never with 0, and only for ARM") {
    sim::World w(options("leg"));
    Host h(w);
    const auto told = static_cast<uint32_t>(std::lround(config::kDriveTimeout * 1000.0F));
    unsigned writes = 0;
    bool by_hand = false;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
      if (f.id >= config::kCanMotionCommand) return;
      if (f.data[0] == 0xB3) {
        ++writes;
        if (!by_hand) CHECK(trike::rmd::read_u32(f.data) == told);
      }
      CHECK(f.data[0] != 0x20);
      CHECK(f.data[0] != 0x63);
      CHECK(f.data[0] != 0x64);
      CHECK(f.data[0] != 0xB4);
    };
    REQUIRE(h.power_up());
    h.run(5.0);
    CHECK(writes == 0);
    h.hold();
    for (int round = 0; round < 5; ++round) {
      CHECK(h.request(Action::kArm) == Result::kOk);
      h.run(0.7);
      CHECK(h.request(Action::kSit) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.state() == State::kOff; }, 2.0));
    }
    CHECK(writes == 3);
    for (const int node : {7, 8, 9}) CHECK(w.drive(node).timeout_ms() == told);
    // A person may have written another one, whether the drive's answer arrives or not: the board writes its own again.
    for (const bool answered : {true, false}) {
      CAPTURE(answered);
      if (!answered) w.drive(8).truth().unknown_command = 0xB3;
      by_hand = true;
      CHECK(h.access(0, 8, {0xB3, 0, 0, 0, 0xE8, 3}) == (answered ? Result::kOk : Result::kNoReply));
      by_hand = false;
      if (answered) CHECK(w.drive(8).timeout_ms() == 1000);
      w.drive(8).truth().unknown_command = -1;
      writes = 0;
      CHECK(h.request(Action::kArm) == Result::kOk);
      CHECK(writes == 1);
      CHECK(w.drive(8).timeout_ms() == told);
      CHECK(h.request(Action::kLimp) == Result::kOk);
      h.run(0.1);
    }
    // A drive that lost its power is asked and told everything again, even if it is back after a moment.
    for (const double dark : {1.0, 0.02}) {
      const unsigned before = writes;
      w.command("unplug 8");
      h.run(dark);
      w.command("plug 8");
      REQUIRE(h.run_until([&] { return !h.all_online(); }, 0.1));
      REQUIRE(h.run_until([&] { return h.all_online(); }, 1.0));
      const double back = w.now();
      h.hold();
      CHECK(h.request(Action::kArm) == Result::kOk);
      CHECK(writes == before + 1);
      CHECK(w.now() - back > 0.35);  // manual 2.32: not right after a drive has started
      CHECK(h.request(Action::kLimp) == Result::kOk);
      h.run(0.1);
    }
  }

  TEST_CASE("a drive that loses its power again and again tells its name every time") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.power_up());
    const auto known = [&] { return (h.status.slots[1].flags & flag::kModelMatches) != 0; };
    for (int i = 0; i < 25; ++i) {
      CAPTURE(i);
      REQUIRE(known());
      h.hello();  // a sign of life
      w.command("unplug 8");
      h.run(0.1);
      CHECK_FALSE(known());
      w.command("plug 8");
      h.run_until(known, 2.0);
    }
  }

  TEST_CASE("an ARM that a hard fault interrupts is refused, and does not go on after CLEAR") {
    sim::World w(options("leg", 3));
    Host h(w);
    REQUIRE(h.power_up());
    h.run(1.0);
    h.hold();
    w.drive(8).truth().unknown_command = 0xB3;  // the board waits for this answer
    const uint16_t arm = h.send(link::Request{0, static_cast<uint8_t>(Action::kArm), {}});
    h.run(0.1);
    CHECK(h.state() == State::kOff);
    w.command(order("voltage", config::kBusTrip + 0.5));
    CHECK(h.answer_to(arm, 0.1) == Result::kNotReady);
    CHECK(h.ack.detail == fault::kBusOvervoltage);
    CHECK(h.state() == State::kFault);
    w.command("voltage normal");
    h.run(0.1);
    w.drive(8).truth().unknown_command = -1;
    CHECK(h.request(Action::kClear) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }));
    h.run(1.5);
    CHECK(h.state() == State::kOff);
  }

  TEST_CASE("SIT or LIMP while an ARM is still being checked: nothing gets armed") {
    for (const Action action : {Action::kSit, Action::kLimp}) {
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      h.run(1.0);
      h.hold();
      const uint16_t arm = h.send(link::Request{0, static_cast<uint8_t>(Action::kArm), {}});
      h.run(0.004);
      REQUIRE(h.state() == State::kOff);  // the drives are asked at this moment
      CHECK(h.request(action) == Result::kOk);
      CHECK(h.answer_to(arm, 0.1) == Result::kWrongState);
      h.run(1.5);
      CHECK(h.state() == State::kOff);
      CHECK(h.request(Action::kArm) == Result::kOk);
    }
  }

  TEST_CASE("only one thing at a time") {
    sim::World w(options("leg"));
    Host h(w);
    REQUIRE(h.power_up());
    h.hold();
    const uint16_t first = h.send(link::Request{0, static_cast<uint8_t>(Action::kArm), {}});
    const uint16_t second = h.send(link::Request{0, static_cast<uint8_t>(Action::kArm), {}});
    const uint16_t third = h.send(link::SelectProfile{config::kConfigHash, 0, 0, {}});
    CHECK(h.answer_to(second) == Result::kWrongState);
    CHECK(h.answer_to(third) == Result::kWrongState);
    CHECK(h.answer_to(first) == Result::kOk);
  }

  TEST_CASE("the motion mode may count other whole turns than 0x92, as after a restart") {
    for (unsigned seed = 1; seed <= fewer(4U); ++seed) {
      CAPTURE(seed);
      sim::World w(options("leg", seed));
      Host h(w);
      REQUIRE(h.power_up());
      std::array<double, 3> before{};
      for (std::size_t i = 0; i < 3; ++i) {
        sim::Truth& t = w.drive(static_cast<int>(7 + i)).truth();
        t.motion_turns = t.zero > 0.0 ? -1.0 : 1.0;
        const config::Range& soft = w.slots()[i].soft;  // a joint on its stop is drawn in
        before[i] = std::clamp(w.plant().axes[i].angle, static_cast<double>(soft.low), static_cast<double>(soft.high));
      }
      h.hold();
      REQUIRE(h.request(Action::kArm) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
      h.run(0.5);
      CHECK(h.status.faults == 0);
      for (std::size_t i = 0; i < 3; ++i) CHECK(std::fabs(w.plant().axes[i].angle - before[i]) < 0.04);
      CHECK(h.request(Action::kLimp) == Result::kOk);
      for (int cycle = 0; cycle < 50; ++cycle) {  // the angle comes from 0x92 again, and nothing seems to have jumped
        h.cycle();
        for (std::size_t i = 0; i < 3; ++i) CHECK(std::fabs(h.status.slots[i].velocity) < 5.0F);
      }
      CHECK(h.request(Action::kArm) == Result::kOk);
      h.run(1.0);
      CHECK(h.state() == State::kActive);
      // Each ARM asks again. What a drive said at the last one does not count.
      CHECK(h.request(Action::kLimp) == Result::kOk);
      w.drive(8).truth().unknown_command = 0x400;
      h.run(0.1);
      CHECK(h.request(Action::kArm) == Result::kNoReply);
      CHECK(h.ack.detail == 1U << 1);
    }
  }

  // The manual gives two numbers for the motion mode's full scale, half a percent apart. At less than half a turn that
  // is too little for the check before arming, so it has to be harmless.
  TEST_CASE("the manual's other scale for the position shifts a joint and its reading by about a degree") {
    for (unsigned seed = 1; seed <= 12; ++seed) {
      CAPTURE(seed);
      std::array<double, 3> with_the_right_one{};
      for (const bool right : {true, false}) {
        sim::World w(options("leg", seed));
        Host h(w);
        REQUIRE(h.power_up());
        for (uint8_t i = 0; i < 3 && !right; ++i) {
          link::Calibration c = w.true_calibration(i);
          c.motion_position_range = c.motion_position_range > 12.53F ? 12.5F : 12.566F;
          CHECK(h.calibrate(c) == Result::kOk);
        }
        h.hold();
        REQUIRE(h.request(Action::kArm) == Result::kOk);
        h.run(1.0);
        CHECK(h.state() == State::kActive);
        for (std::size_t i = 0; i < 3; ++i) {
          const double angle = w.plant().axes[i].angle;
          CHECK(std::fabs(h.status.slots[i].position - angle) < (right ? 0.002 : 1.1 * kDegree));
          if (right) with_the_right_one[i] = angle;
          else CHECK(std::fabs(angle - with_the_right_one[i]) < 1.5 * kDegree);  // friction adds a little
        }
      }
    }
  }
}
