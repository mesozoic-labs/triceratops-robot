// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Everything that can go wrong while the drives have torque, and what the board makes of it.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>

#include "host.hpp"

using namespace test;
namespace fault = trike::link::fault;
namespace flag = trike::link::slot_flag;
namespace warning = trike::link::warning;

namespace {

constexpr double kLost = config::kDriveStale + 0.01;  // s after which the board must have missed a silent drive

bool all_limp(sim::World& w) {
  return std::all_of(w.slots().begin(), w.slots().end(),
                     [&](const config::Slot& s) { return !w.drive(s.node).powered() || w.drive(s.node).limp(); });
}

// The same without the drives that hear nothing: they switch themselves off, a little later.
bool all_who_hear_are_limp(sim::World& w) {
  return std::all_of(w.slots().begin(), w.slots().end(), [&](const config::Slot& s) {
    return !w.drive(s.node).hears || !w.drive(s.node).powered() || w.drive(s.node).limp();
  });
}

// How often the heartbeat changes in ten cycles.
int beats(Host& h) {
  int changes = 0;
  for (int i = 0; i < 10; ++i) {
    const bool before = h.world.outputs().heartbeat;
    h.cycle();
    if (h.world.outputs().heartbeat != before) ++changes;
  }
  return changes;
}

bool warned(const Host& h, unsigned bit) { return h.saw(Event::kWarningSet, static_cast<float>(bit)); }

// Hardware that does nothing, for a controller whose inputs a test makes up.
struct Bare final : trike::Board {
  uint32_t time = 0;
  link::Status status{};  // the last one
  link::Ack ack{};
  link::Decoder decoder;

  uint32_t now_us() override { return time; }
  bool can_send(uint8_t, const trike::CanFrame&) override { return true; }
  bool host_send(const uint8_t* data, std::size_t size) override {
    for (std::size_t i = 0; i < size; ++i) {
      if (decoder.feed(data[i]) && !decoder.packet().read(status)) decoder.packet().read(ack);
    }
    return true;
  }
  void apply(const trike::Outputs&) override {}
  void storage_read(std::size_t, uint8_t* data, std::size_t size) override { std::fill_n(data, size, uint8_t{0xFF}); }
  void storage_write(std::size_t, const uint8_t*, std::size_t) override {}
  bool storage_busy() override { return false; }
};

}  // namespace

TEST_SUITE("faults") {
  struct Case {
    const char* what;
    std::function<void(sim::World&)> cause;
    uint32_t fault;
    bool sits;       // or goes limp at once
    double seconds;  // until the board must have noticed
  };

  TEST_CASE("each fault stops the robot in its own way and stays until it is cleared") {
    const Case cases[] = {
        {"stop pressed", [](sim::World& w) { w.command("stop"); }, fault::kStopRequest, true, 0.01},
        {"guard opened", [](sim::World& w) { w.command("guard open"); }, fault::kStopRequest, true, 0.01},
        {"contactor drops out", [](sim::World& w) { w.command("contactor open"); }, fault::kContactorOpen, false, 0.01},
        {"one drive unplugged", [](sim::World& w) { w.command("unplug 8"); }, fault::kDriveLost, true, kLost},
        {"one drive mute", [](sim::World& w) { w.command("mute 9"); }, fault::kDriveLost, true, kLost},
        {"two drives unplugged",
         [](sim::World& w) {
           w.command("unplug 8");
           w.command("unplug 9");
         },
         fault::kDrivesLost, false, kLost},
        {"drive reports a stall", [](sim::World& w) { w.command("error 8 0x2"); }, fault::kDriveError, true, 0.3},
        {"drive too hot", [](sim::World& w) { w.command(order("heat 7", config::kTemperatureLimit + 1.0)); },
         fault::kDriveHot, true, 0.13},
        {"bus above the trip level", [](sim::World& w) { w.command(order("voltage", config::kBusTrip + 0.5)); },
         fault::kBusOvervoltage, false, 0.01},
        {"supply sags", [](sim::World& w) { w.command(order("voltage", config::kBusMin - 1.0)); },
         fault::kBusUndervoltage, true, 0.03},
        {"voltage divider broken", [](sim::World& w) { w.command("sensor 43"); }, fault::kSensorLost, true, 0.7},
        {"voltage wire off", [](sim::World& w) { w.command("sensor nan"); }, fault::kSensorLost, true, 0.7},
        {"CAN controller gave up", [](sim::World& w) { w.command("bus 0 off"); }, fault::kCanError, false, 0.01},
        {"joint jerked", [](sim::World& w) { w.plant().axes[2].speed = 2.3 * w.drive(9).type().data.speed_limit; },
         fault::kOverspeed, false, 0.01},
        {"encoder jumps", [](sim::World& w) { w.drive(8).truth().zero += 0.4; }, fault::kSensorLost, true, 0.02},
        // 9 degrees between the angle that the motion mode reports and the one of 0x92: too little to look like a jump.
        {"the two angles of a drive drift apart", [](sim::World& w) { w.drive(8).truth().motion_turns = 9.0 / 360.0; },
         fault::kSensorLost, true, 0.5},
        {"one drive no longer tells how warm it is", [](sim::World& w) { w.drive(8).truth().unknown_command = 0x9A; },
         fault::kSensorLost, true, 1.07},
    };
    for (const Case& c : cases) {
      CAPTURE(c.what);
      sim::World w(options("leg", 7));
      Host h(w);
      REQUIRE(h.activate());
      h.run(0.3);
      REQUIRE(h.status.faults == 0);
      c.cause(w);
      const double begun = w.now();
      REQUIRE(h.run_until([&] { return h.state() != State::kActive; }, 2.0));
      CHECK(w.now() - begun <= c.seconds + 0.001);
      CHECK(h.has_fault(c.fault));
      unsigned bit = 0;
      while ((c.fault & 1U << bit) == 0) ++bit;
      CHECK(h.saw(Event::kFaultSet, static_cast<float>(bit)));
      if (c.sits) {
        CHECK(h.state() == State::kSitting);
        // Damping, not stiffness: moving by hand meets a soft brake.
        for (std::size_t i = 0; i < 3; ++i) CHECK(std::fabs(h.status.slots[i].target_torque) < 12.0F);
        REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, config::kSitTime + 0.2));
        CHECK(w.now() - begun < config::kSitTime + c.seconds + 0.01);
      } else {
        CHECK(h.state() == State::kFault);
      }
      if (c.fault != fault::kCanError) {
        h.run(0.004);
        CHECK(all_who_hear_are_limp(w));
      }
      h.run(config::kDriveTimeout + 0.01);
      CHECK(all_limp(w));
      CHECK_FALSE(w.outputs().permit);
      CHECK_FALSE(w.contactor());

      // It stays, whatever the computer sends.
      const uint32_t faults = h.status.faults;
      h.run(0.5);
      CHECK(h.state() == State::kFault);
      CHECK((h.status.faults & faults) == faults);
      CHECK(h.request(Action::kArm) == Result::kWrongState);

      // Mend it, clear, arm: it runs again.
      for (const char* mend : {"release", "guard close", "contactor free", "plug 8", "unmute 9", "plug 9",
                               "voltage normal", "sensor normal", "bus 0 on", "heat 7 30"}) {
        w.command(mend);
      }
      if (std::string(c.what) == "encoder jumps") w.drive(8).truth().zero -= 0.4;
      w.drive(8).truth().unknown_command = -1;
      w.drive(8).truth().motion_turns = 0.0;
      h.run(0.05);
      CHECK(h.request(Action::kClear) == Result::kOk);
      REQUIRE(h.run_until([&] { return w.contactor() && h.all_online(); }, 3.0));
      h.run(0.2);
      h.hold();
      CHECK(h.request(Action::kArm) == Result::kOk);
      CHECK(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
    }
  }

  TEST_CASE("every CAN bus with a drive on it counts, not only the first") {
    for (const char* bus : {"0", "1", "2"}) {
      CAPTURE(bus);
      sim::World w(options("robot"));
      Host h(w);
      REQUIRE(h.activate());
      w.command(std::string("bus ") + bus + " off");
      h.run(0.01);
      CHECK(h.state() == State::kFault);
      CHECK(h.has_fault(fault::kCanError));
    }
  }

  TEST_CASE("an angle that jumps stops the robot also while the board computes the torques") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.power_up());
    for (uint8_t i = 0; i < 3; ++i) {
      link::Calibration c = w.true_calibration(i);
      c.flags &= static_cast<uint8_t>(~flag::kMotionConfirmed);
      REQUIRE(h.calibrate(c) == Result::kOk);
    }
    REQUIRE(h.activate());
    h.run(0.3);
    REQUIRE(h.state() == State::kActive);
    w.drive(8).truth().zero += 0.25;
    REQUIRE(h.run_until([&] { return h.state() != State::kActive; }, 0.02));
    CHECK(h.status.faults == fault::kSensorLost);
  }

  TEST_CASE("a joint without stiffness, or with little, is pushed past its stop") {
    for (const float kp : {0.0F, 5.0F}) {
      CAPTURE(kp);
      sim::World w(options("leg", 7));
      Host h(w);
      REQUIRE(h.activate());
      const auto rest = h.stream;
      const float held = 0.6F * w.slots()[1].soft.high;  // far enough from the stop to gather speed
      h.stream = [&](link::Command& c, double t) {
        rest(c, t);
        c.slots[1] = t < 0.8 ? spring(held, 150.0F, 5.0F) : spring(held, kp, 0.5F);
      };
      h.restart_stream();
      h.run(0.9);
      w.command("hand rl_pitch 90");
      double fastest = 0.0;
      while (h.state() == State::kActive && w.now() < 10.0) {
        h.cycle();
        fastest = std::max(fastest, w.plant().axes[1].speed);
        // A spring that pulls back goes on pulling back, however fast the joint is.
        if (kp > 0.0F && h.state() == State::kActive) CHECK(h.status.slots[1].target_position == about(held, 0.001F));
      }
      CHECK(fastest > 1.5);
      CHECK(h.state() == State::kSitting);
      CHECK(h.has_fault(fault::kPositionLimit));
      CHECK(h.status.slots[1].position > w.slots()[1].stop.high);
    }
  }

  // It may be drawn in from there. But if it goes on outward, nobody waits until it has been inside once.
  TEST_CASE("a joint that was armed past its stop may not go farther out") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.power_up());
    const config::Slot& slot = w.slots()[1];
    link::Calibration c = w.true_calibration(1);
    c.drive_zero -= static_cast<float>(c.direction) * slot.stop.high;  // so the real stop is not in the way
    CHECK(h.calibrate(c) == Result::kOk);
    w.command(order("hand rl_pitch", 2.0));
    h.run(1.0);
    REQUIRE(h.status.slots[1].position > slot.stop.high);
    REQUIRE(h.status.slots[1].position < slot.hard.high);
    const float begun = h.status.slots[1].position;
    h.hold();
    REQUIRE(h.request(Action::kArm) == Result::kOk);
    w.command(order("hand rl_pitch", 15.0));
    REQUIRE(h.run_until([&] { return h.status.faults != 0; }, 0.5));
    CHECK(h.has_fault(fault::kPositionLimit));
    CHECK(h.status.slots[1].position < begun + 6.0F * static_cast<float>(kDegree));
  }

  TEST_CASE("a contactor that does not open is noticed after every stop, and nothing runs before it is mended") {
    struct Stop {
      const char* when;
      double alarm;  // s. Without a permit the board waits 0.3 s, after a stop 2 s
    };
    for (const char* profile : {"bench", "leg"}) {
      for (const Stop& c :
           {Stop{"ACTIVE", config::kSitTime + 0.3}, {"OFF", 2.0}, {"another fault", 0.3}, {"SETUP", 0.3}}) {
        CAPTURE(profile);
        CAPTURE(c.when);
        const std::string when = c.when;
        sim::World w(options(profile, 7));
        Host h(w);
        REQUIRE(h.activate());
        w.command("contactor weld");
        if (when != "ACTIVE") {
          CHECK(h.request(Action::kLimp) == Result::kOk);
          h.run(0.2);
        }
        double begun = w.now();
        if (when == "SETUP") {  // the board starts, and the contactor is closed already
          w.restart(link::ResetCause::kPower);
          h.stream = nullptr;
          h.run(0.31);
          begun = w.now() - 0.01;
          CHECK(h.state() == State::kSetup);
          CHECK(h.select(profile[0] == 'b' ? 1 : 2) == Result::kOk);
          h.run(0.01);
          CHECK(h.state() == State::kOff);  // maybe it only takes its time
          h.hold();
          CHECK(h.request(Action::kArm) == Result::kNotReady);
          CHECK((h.ack.detail & fault::kContactorStuck) != 0);
          CHECK_FALSE(w.outputs().permit);
        } else {
          w.command(when == "another fault" ? "sensor 57" : "stop");
        }
        while (w.now() < begun + c.alarm - 0.03) {
          h.cycle();
          CHECK_FALSE(h.has_fault(fault::kContactorStuck));
        }
        w.command("sensor normal");
        CHECK(beats(h) == 10);
        CHECK_FALSE(h.has_fault(fault::kContactorStuck));
        h.run(0.03);
        CHECK(h.state() == State::kFault);
        CHECK(h.has_fault(fault::kContactorStuck));
        CHECK(w.contactor());
        CHECK(all_limp(w));
        CHECK_FALSE(w.outputs().permit);
        CHECK(beats(h) == 0);
        CHECK((h.status.inputs & link::input::kHeartbeat) == 0);
        w.release_stop();
        h.run(0.1);  // the patience does not begin anew
        CHECK(h.request(Action::kClear) == Result::kNotReady);
        CHECK(h.ack.detail == fault::kContactorStuck);
        CHECK(h.request(Action::kArm) == Result::kWrongState);

        // Somebody has switched the supply off. The contacts are still welded.
        w.command("voltage 20");
        h.run(0.5);
        CHECK(h.request(Action::kClear) == Result::kNotReady);
        CHECK(h.ack.detail == fault::kContactorStuck);
        CHECK(beats(h) == 0);
        // A board that has just started knows nothing of all this. It gives no permit either.
        const uint8_t number = profile[0] == 'b' ? 1 : 2;
        w.restart(link::ResetCause::kPower);
        h.stream = nullptr;
        h.run(0.4);
        CHECK(h.select(number) == Result::kOk);
        h.run(3.0);
        CHECK_FALSE(w.outputs().permit);
        if (profile[0] == 'b') {  // the rig's line may read "closed" because its 24 V are off: no fault yet
          CHECK(h.state() == State::kOff);
          CHECK(h.status.faults == 0);
          CHECK(h.request(Action::kArm) == Result::kNotReady);
          CHECK((h.ack.detail & fault::kContactorStuck) != 0);
        } else {
          CHECK(h.has_fault(fault::kContactorStuck));
        }
        w.command("voltage normal");
        h.run(0.1);
        CHECK(h.has_fault(fault::kContactorStuck));

        w.command("contactor free");
        h.run(0.1);
        CHECK_FALSE(w.contactor());
        CHECK(beats(h) == 0);  // not before a person has seen it
        CHECK(h.request(Action::kClear) == Result::kOk);
        h.run(0.1);
        CHECK(beats(h) == 10);
        CHECK((h.status.inputs & link::input::kHeartbeat) != 0);
        REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
        h.run(0.5);
        h.hold();
        CHECK(h.request(Action::kArm) == Result::kOk);
      }
    }
  }

  // There the line reads "closed" only if 24 V have come through both contactors. A wire that touches 24 V must not
  // stay unnoticed only because the supply is off or the drives have used up what was left on the bus.
  TEST_CASE("on the leg a contactor that stays closed counts without voltage as well") {
    for (const bool stop : {true, false}) {
      CAPTURE(stop);
      sim::World w(options("leg", 7));
      Host h(w);
      REQUIRE(h.power_up());
      w.command("contactor weld");
      w.command("supply off");
      h.run(3.0);
      CHECK(h.status.bus_voltage < config::kBusMin);
      CHECK(h.state() == State::kOff);
      CHECK(h.status.faults == 0);  // it may be closed: nobody has asked for a stop
      const double begun = w.now();
      CHECK(w.command(stop ? "stop" : "sensor 57").empty());  // or the board itself takes its permit back
      if (!stop) h.run(0.05);
      CHECK(w.command("sensor normal").empty());
      while (w.now() < begun + (stop ? 2.0 : 0.3) - 0.01) {
        h.cycle();
        CHECK_FALSE(h.has_fault(fault::kContactorStuck));
      }
      h.run(0.03);
      CHECK(h.has_fault(fault::kContactorStuck));
      CHECK_FALSE(w.outputs().permit);
      CHECK(beats(h) == 0);
    }
  }

  // Then the contactor opens and closes as always, but no stop button cuts the power any more.
  TEST_CASE("nothing starts while a wire leads around the contactor") {
    for (const char* profile : {"bench", "leg"}) {
      for (const char* since : {"before the first start", "while the contactor is open", "while the drives work"}) {
        CAPTURE(profile);
        CAPTURE(since);
        const std::string when = since;
        sim::Options o = options(profile, 7);
        o.start_by_hand = true;
        sim::World w(o);
        Host h(w);
        const auto start = [&] {
          REQUIRE(h.run_until([&] { return w.outputs().permit; }, 0.5));
          CHECK(w.command("start").empty());
          REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
          h.run(0.5);
          h.hold();
          return h.request(Action::kArm);
        };
        const auto refused = [&](Result result) {
          CHECK(result == Result::kNotReady);
          CHECK(h.ack.detail == fault::kContactorStuck);
          CHECK(h.state() == State::kOff);
          CHECK(h.status.faults == 0);
        };
        if (when == "before the first start") CHECK(w.command("bypass on").empty());
        REQUIRE(h.select(profile[0] == 'b' ? 1 : 2) == Result::kOk);
        h.run(0.5);
        if (when == "while the drives work") {
          CHECK(start() == Result::kOk);
          CHECK(w.command("bypass on").empty());
          h.run(0.5);
        } else {
          CHECK(w.command("bypass on").empty());
          h.run(2.1);
          CHECK_FALSE(w.contactor());
          CHECK(h.status.bus_voltage > config::kBusMin);
          refused(start());
        }
        for (const double pause : {0.3, 3.0}) {
          CHECK(w.command("stop").empty());
          h.run(pause);
          CHECK_FALSE(w.contactor());
          CHECK(h.status.bus_voltage > config::kBusMin);
          CHECK(w.command("release").empty());
          CHECK(h.request(Action::kClear) == Result::kOk);
          refused(start());
        }

        // Somebody has taken the wire away. Only a bus that goes dark proves it.
        CHECK(w.command("bypass off").empty());
        h.run(3.0);
        refused(h.request(Action::kArm));
        CHECK(w.command("stop").empty());
        h.run(1.0);
        CHECK(h.status.bus_voltage < config::kBusMin);
        CHECK(w.command("release").empty());
        CHECK(start() == Result::kOk);
      }
    }
  }

  // With a dead clamp only small resistors empty the bus. That is slow, but no reason to refuse the next start.
  TEST_CASE("a bus that falls slowly does not look like a wire around the contactor") {
    for (const char* profile : {"bench", "leg"}) {
      CAPTURE(profile);
      sim::Options o = options(profile, 7);
      o.start_by_hand = true;
      sim::World w(o);
      Host h(w);
      CHECK(w.command("set clamp 0").empty());
      REQUIRE(h.select(profile[0] == 'b' ? 1 : 2) == Result::kOk);
      for (int i = 0; i < 2; ++i) {
        REQUIRE(h.run_until([&] { return w.outputs().permit; }, 0.5));
        CHECK(w.command("start").empty());
        REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
        h.run(0.5);
        h.hold();
        CHECK(h.request(Action::kArm) == Result::kOk);
        CHECK(h.request(Action::kLimp) == Result::kOk);
        CHECK(w.command("stop").empty());
        CHECK(h.run_until([&] { return h.status.bus_voltage < config::kBusMin; }, 1.5));
        h.run(0.05);
        CHECK(h.status.bus_voltage > 0.5F * config::kBusMin);
        CHECK(w.command("release").empty());
      }
    }
  }

  TEST_CASE("without a profile there is no fault, but the heartbeat stops if the power does not go") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.power_up());
    w.command("contactor weld");
    CHECK(h.select(0) == Result::kOk);
    h.run(0.25);
    CHECK(beats(h) == 10);
    h.run(0.1);
    CHECK(beats(h) == 0);
    CHECK((h.status.inputs & link::input::kHeartbeat) == 0);
    CHECK(h.state() == State::kSetup);
    CHECK(h.status.faults == 0);
    w.command("contactor free");
    h.run(0.05);
    CHECK_FALSE(w.contactor());
    CHECK(beats(h) == 10);
    CHECK(h.activate());

    w.command("contactor weld");
    CHECK(h.request(Action::kLimp) == Result::kOk);
    CHECK(h.select(0) == Result::kOk);
    h.run(1.0);
    CHECK(h.select(2) == Result::kOk);  // now there is somebody who can be told
    h.run(0.02);
    CHECK(h.state() == State::kFault);
    CHECK(h.has_fault(fault::kContactorStuck));
  }

  // The times of electrical/stop_circuit.md. If its relays were slower than the board's patience, every stop would end
  // in a false alarm.
  TEST_CASE("a stop circuit in which every relay takes as long as it may raises no alarm") {
    struct Stop {
      const char* what;
      double dark;                       // s until the power is off
      std::optional<double> delay = {};  // of the stop relay, or as on the leg's stand
    };
    for (const Stop& c : {Stop{"a stop while limp", 1.78, 1.75},
                          {"a stop while standing", config::kSitTime + 0.23, 1.75},
                          {"a stop while limp", 0.03},
                          {"a stop while standing", 0.03},
                          {"a fault", 0.23},
                          {"no profile", 0.23},
                          {"the board hangs", 0.23},
                          {"the board restarts", 0.23}}) {
      CAPTURE(c.what);
      CAPTURE(c.dark);
      const std::string what = c.what;
      sim::Options o = options("leg", 7);
      o.slow_box = true;
      o.stop_delay = c.delay;
      sim::World w(o);
      Host h(w);
      REQUIRE(h.activate());
      if (what == "a stop while limp") CHECK(h.request(Action::kLimp) == Result::kOk);
      h.run(0.1);
      const double begun = w.now();
      if (what == "a fault") w.command("sensor 57");
      else if (what == "no profile") CHECK((h.request(Action::kLimp) == Result::kOk && h.select(0) == Result::kOk));
      else if (what == "the board hangs") w.command("hang 0.5");
      else if (what == "the board restarts") w.command("reboot");
      else w.command("stop");
      REQUIRE(h.run_until([&] { return !w.contactor(); }, 3.0));
      CHECK(w.now() - begun == about(c.dark, c.dark < 0.1 ? 0.2 : 0.05));
      w.command("sensor normal");
      h.run(2.5);
      CHECK_FALSE(h.saw(Event::kFaultSet, 17.0F));
      static_assert(fault::kContactorStuck == 1U << 17);
    }
  }

  // Nobody sits down there: the power is simply gone, because a hand may be in the leg.
  TEST_CASE("on the leg's stand the stop circuit does not wait") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.activate());
    w.command("stop");
    h.run(0.03);
    CHECK_FALSE(w.contactor());
    CHECK(h.state() == State::kFault);
    CHECK(h.has_fault(fault::kStopRequest));
    CHECK(h.has_fault(fault::kContactorOpen));
    CHECK(all_limp(w));
    h.run(3.0);
    CHECK_FALSE(h.has_fault(fault::kContactorStuck));
    w.command("release");
    CHECK(h.request(Action::kClear) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
    CHECK(h.request(Action::kArm) == Result::kOk);
  }

  // The supervisor board needs the permit and the heartbeat. One of the two is enough to cut the power.
  TEST_CASE("the permit's wire touches 5 V: the board cuts the power with its heartbeat") {
    for (const bool slow : {false, true}) {
      CAPTURE(slow);
      sim::Options o = options("leg", 7);
      o.slow_box = slow;
      sim::World w(o);
      Host h(w);
      w.command("permit stuck");
      REQUIRE(h.activate());
      w.command("sensor 57");
      const double begun = w.now();
      h.run(0.29);
      CHECK(h.state() == State::kFault);
      CHECK_FALSE(w.outputs().permit);
      CHECK(w.contactor());
      CHECK_FALSE(h.has_fault(fault::kContactorStuck));
      REQUIRE(h.run_until([&] { return !w.contactor(); }, 1.0));
      CHECK(w.now() - begun == about(slow ? 0.53 : 0.36, 0.05));
      CHECK(h.has_fault(fault::kContactorStuck));
      w.command("sensor normal");
      h.run(0.1);
      CHECK_FALSE(w.contactor());
      CHECK(h.request(Action::kClear) == Result::kOk);  // the power is gone. A person has seen what it was
      REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
    }
  }

  // It has no supervisor board: a relay hangs directly on the permit.
  TEST_CASE("the permit's wire touches 5 V on the motor rig: only the button cuts the power") {
    sim::World w(options("bench", 7));
    Host h(w);
    w.command("permit stuck");
    REQUIRE(h.activate());
    w.command("sensor 57");
    h.run(1.0);
    CHECK(h.has_fault(fault::kContactorStuck));
    CHECK(all_limp(w));
    CHECK(w.contactor());
    w.command("stop");
    h.run(0.02);
    CHECK_FALSE(w.contactor());
  }

  // Two of the rig's relays turn the signals of the button and of the contactor round. Without 24 V the board reads
  // "stop" and "closed" together, although the contactor has opened.
  TEST_CASE("the motor rig loses its 24 V: that is a stop, not a welded contactor") {
    for (const bool active : {false, true}) {
      CAPTURE(active);
      sim::World w(options("bench", 1));
      Host h(w);
      REQUIRE(h.activate());
      if (!active) CHECK(h.request(Action::kLimp) == Result::kOk);
      h.run(0.1);
      CHECK(w.command("adapter off").empty());
      h.run(0.02);
      CHECK_FALSE(w.contactor());
      CHECK((h.status.inputs & link::input::kStopRequested) != 0);
      CHECK((h.status.inputs & link::input::kContactorClosed) != 0);
      h.run(5.0);
      CHECK(h.state() == (active ? State::kFault : State::kOff));
      CHECK_FALSE(h.saw(Event::kFaultSet, 17.0F));
      CHECK(h.has_fault(fault::kStopRequest) == active);
      CHECK(w.command("adapter on").empty());
      h.run(0.1);
      CHECK((h.status.inputs & link::input::kStopRequested) == 0);
      CHECK((h.status.inputs & link::input::kContactorClosed) == 0);
      CHECK(h.request(Action::kClear) == Result::kOk);
      h.run(1.0);
      CHECK(h.state() == State::kOff);
      REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
      CHECK(h.request(Action::kArm) == Result::kOk);
    }
    // The board lives on USB and may start first. It waits until it can see that the contactor is open.
    sim::World w(options("bench", 1));
    Host h(w);
    w.command("adapter off");
    h.run(1.0);
    CHECK((h.status.inputs & link::input::kContactorClosed) != 0);
    CHECK(beats(h) == 10);
    CHECK(h.select(1) == Result::kOk);
    h.run(1.0);
    CHECK_FALSE(w.outputs().permit);
    CHECK(h.status.faults == 0);
    w.command("adapter on");
    CHECK(h.activate());

    sim::World leg(options("leg"));
    CHECK(leg.command("adapter off") == "the leg's board lives on this adapter too: use reboot\n");
  }

  TEST_CASE("a contactor that opens late after a restart of the board is no fault") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.activate());
    w.command("contactor weld");
    w.restart(link::ResetCause::kWatchdog);
    h.stream = nullptr;
    h.run(0.4);
    CHECK(h.select(2) == Result::kOk);
    h.run(0.1);
    CHECK_FALSE(w.outputs().permit);
    w.command("contactor free");
    REQUIRE(h.run_until([&] { return w.outputs().permit; }, 0.2));  // 0.3 s after the board's start
    REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
    h.run(0.5);
    h.hold();
    CHECK(h.request(Action::kArm) == Result::kOk);
    CHECK(h.status.faults == 0);
  }

  // Every joint, both ways, on its own damping and on the board's. The leg's weight goes on pushing, so some of the
  // joints creep past their stop in the end.
  TEST_CASE("a torque or a speed alone does not throw a joint into its stop") {
    for (const bool speed : {false, true}) {
      double fastest = 0.0;
      for (unsigned run = 0; run < fewer(12U); ++run) {
        const std::size_t joint = run % 3;
        const float way = run % 6 < 3 ? 1.0F : -1.0F;
        const bool on_board = run >= 6;
        CAPTURE(speed);
        CAPTURE(run);
        sim::World w(options("leg", 40 + run));
        Host h(w);
        REQUIRE(h.power_up());
        if (on_board) {
          for (uint8_t i = 0; i < 3; ++i) {
            link::Calibration c = w.true_calibration(i);
            c.flags = static_cast<uint8_t>((c.flags & ~flag::kMotionConfirmed) | flag::kTimeoutConfirmed);
            CHECK(h.calibrate(c) == Result::kOk);
          }
        }
        REQUIRE(h.activate());
        const config::Range& soft = w.slots()[joint].soft;
        h.stream = [&](link::Command& c, double t) {
          for (std::size_t i = 0; i < 3; ++i) c.slots[i] = spring(0.0F, 150.0F, 5.0F);
          if (t < 0.5) {  // a run-up
            c.slots[joint] = spring(way > 0 ? 0.5F * soft.low : 0.5F * soft.high, 150.0F, 5.0F);
          } else if (speed) {
            c.slots[joint] = spring(0.0F, 0.0F, 5.0F);
            c.slots[joint].velocity = 6.0F * way;
          } else {
            c.slots[joint] = spring(0.0F, 0.0F, 0.0F, 2.0F * way);
          }
        };
        h.restart_stream();
        h.run(0.55);
        // Without stiffness there is no place to go to, however stiff the joint was before.
        CHECK(std::fabs(h.status.slots[joint].target_position - h.status.slots[joint].position) < 0.03F);
        const double end = w.now() + 2.0;
        while (w.now() < end) {
          h.cycle();
          const sim::Axis& a = w.plant().axes[joint];
          const bool outside = way > 0 ? a.angle > soft.high : a.angle < soft.low;
          if (outside) fastest = std::max(fastest, way * a.speed);
        }
      }
      MESSAGE("fastest beyond a soft limit: ", fastest, " rad/s");
      CHECK(fastest > 0.0);
      CHECK(fastest < 2.0);
    }
  }

  // The weight of the leg pulls where no torque of the board does. At 1.5 times the limit it would fall freely.
  TEST_CASE("a leg that falls faster than allowed is braked") {
    double fastest = 0.0;
    for (unsigned run = 0; run < fewer(24U); ++run) {
      CAPTURE(run);
      const std::size_t joint = run % 2;  // roll and pitch, the way their weight pulls
      const float way = joint == 0 ? -1.0F : 1.0F;
      sim::World w(options("leg", 40 + run / 2));
      Host h(w);
      REQUIRE(h.power_up());
      for (uint8_t i = 0; i < 3; ++i) {  // on bring-up limits
        link::Calibration c = w.true_calibration(i);
        c.flags = static_cast<uint8_t>((c.flags & ~flag::kMotionConfirmed) | flag::kTimeoutConfirmed);
        CHECK(h.calibrate(c) == Result::kOk);
      }
      REQUIRE(h.activate());
      const config::Range& soft = w.slots()[joint].soft;
      h.stream = [&](link::Command& c, double t) {
        for (std::size_t i = 0; i < 3; ++i) c.slots[i] = spring(0.0F, 150.0F, 5.0F);
        if (t < 1.0) {
          c.slots[joint] = spring(0.9F * (way > 0 ? soft.low : soft.high), 150.0F, 5.0F);
          return;
        }
        // Let go, and pushed on as well: by a torque, by a speed, or by both.
        const float push = run % 6 < 2 ? 0.7F : run % 6 < 4 ? 0.0F : 5.0F;
        const float kd = run % 6 < 2 ? 0.0F : 0.5F;
        c.slots[joint] = spring(0.0F, 0.0F, kd, way * push * config::kBringupTorque);
        c.slots[joint].velocity = way * 50.0F * kd;
      };
      h.restart_stream();
      const double end = w.now() + 2.0;
      while (w.now() < end) {
        h.cycle();
        fastest = std::max(fastest, way * w.plant().axes[joint].speed);
      }
      CHECK_FALSE(h.has_fault(fault::kOverspeed));
    }
    MESSAGE("fell with ", fastest, " rad/s. Allowed: ", config::kBringupSpeed);
    CHECK(fastest > config::kBringupSpeed);         // or this would prove nothing
    CHECK(fastest < 1.25 * config::kBringupSpeed);  // far from OVERSPEED
  }

  TEST_CASE("between the soft limit and the stop the torque outward fades to nothing, without swinging") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.activate());
    const config::Slot& s = w.slots()[1];
    const auto still = h.stream;
    double beyond = 0.0;
    for (const double degrees : {20.4, 20.8, 21.2, 21.6}) {  // a hand holds the joint, 40 N·m per rad of difference
      h.stream = [&](link::Command& c, double t) {
        still(c, t);
        c.slots[1] = spring(0.0F, 0.0F, 2.0F, 15.0F);  // and the drive pushes it on, past the soft limit
      };
      w.command("hand rl_pitch " + std::to_string(degrees));
      double least = 100.0;
      double most = -100.0;
      for (int cycle = 0; cycle < 400; ++cycle) {
        h.cycle();
        const double q = w.plant().axes[1].angle;
        const double room = (static_cast<double>(s.stop.high) - q) / static_cast<double>(s.stop.high - s.soft.high);
        const auto torque = static_cast<double>(h.status.slots[1].target_torque);
        CHECK(torque <= static_cast<double>(s.torque_limit) * std::clamp(room + 0.1, 0.0, 1.0));
        beyond = std::max(beyond, 1.0 - room);
        if (cycle < 300) continue;
        least = std::min(least, torque);
        most = std::max(most, torque);
      }
      CAPTURE(degrees);
      CHECK(most - least < 0.5);
      CHECK(h.state() == State::kActive);
    }
    MESSAGE("got to ", beyond, " of the way from the soft limit to the stop");
    CHECK(beyond > 0.3);
  }

  TEST_CASE("a fault while ARMING or SITTING counts as well") {
    const Case cases[] = {
        {"stop pressed", [](sim::World& w) { w.command("stop"); }, fault::kStopRequest, true, 0.01},
        {"contactor drops out", [](sim::World& w) { w.command("contactor open"); }, fault::kContactorOpen, false, 0.01},
        {"two drives unplugged",
         [](sim::World& w) {
           w.command("unplug 8");
           w.command("unplug 9");
         },
         fault::kDrivesLost, false, kLost},
        {"bus above the trip level", [](sim::World& w) { w.command(order("voltage", config::kBusTrip + 0.5)); },
         fault::kBusOvervoltage, false, 0.01},
        {"CAN controller gave up", [](sim::World& w) { w.command("bus 0 off"); }, fault::kCanError, false, 0.01},
    };
    for (const bool sitting : {false, true}) {
      for (const Case& c : cases) {
        CAPTURE(sitting);
        CAPTURE(c.what);
        sim::World w(options("leg", 7));
        Host h(w);
        REQUIRE(h.power_up());
        h.hold();
        REQUIRE(h.request(Action::kArm) == Result::kOk);
        h.run(0.2);
        if (sitting) {
          REQUIRE(h.request(Action::kSit) == Result::kOk);
          h.run(0.2);
        }
        REQUIRE(h.state() == (sitting ? State::kSitting : State::kArming));
        c.cause(w);
        h.run(c.seconds + 0.002);
        CHECK(h.has_fault(c.fault));
        CHECK(h.state() == (c.sits ? State::kSitting : State::kFault));
        if (c.sits) CHECK(h.run_until([&] { return h.state() == State::kFault; }, config::kSitTime + 0.2));
      }
    }
  }

  TEST_CASE("a drive that answers questions but takes no orders is as good as lost") {
    sim::World w(options("bench"));
    Host h(w);
    REQUIRE(h.activate());
    w.drive(1).truth().unknown_command = 0xA1;
    h.run(kLost);
    CHECK((h.status.slots[0].flags & flag::kOnline) != 0);
    CHECK(h.has_fault(fault::kDriveLost));
    CHECK(h.state() == State::kSitting);
  }

  TEST_CASE("an answer from the wrong bus or with the wrong number is nobody's") {
    sim::World w(options("leg", 4));
    Host h(w);
    REQUIRE(h.activate());
    const auto forged = [&](std::size_t bus, uint8_t number) {
      // What drive 8 says in the motion mode, but from a place where it is not: about a turn away from zero.
      const uint8_t place = w.drive(8).truth().zero > 0.0 ? 0x40 : 0xC0;
      const trike::CanFrame f{config::kCanMotionReply + 8, {number, place, 0, 0x80, 0x08, 0, 0, 0}};
      w.controller().on_can(static_cast<uint8_t>(bus), f, w.now_us());
      h.run(0.02);
      return h.status.faults;
    };
    CHECK(forged(1, 8) == 0);
    CHECK(forged(0, 9) == 0);
    CHECK((forged(0, 8) & fault::kSensorLost) != 0);  // from the right place it counts, and the jump is seen
  }

  // A computer that is late for a moment is no fault. But a speed that it asked for goes on only for three periods.
  TEST_CASE("a gap in the stream: nothing is pushed on") {
    sim::World w(options("leg", 4));
    Host h(w);
    REQUIRE(h.activate());
    const auto still = h.stream;
    h.stream = [&](link::Command& c, double t) {
      still(c, t);
      c.slots[1] = spring(0.0F, 0.0F, 5.0F);
      c.slots[1].velocity = -0.5F;  // away from the soft limit, where it hangs
    };
    const link::Calibration c = w.true_calibration(1);
    const trike::rmd::MotionScale scale{c.motion_position_range, c.motion_velocity_range, c.motion_torque_range,
                                        c.motion_kp_max, c.motion_kd_max};
    double wanted = 0.0;
    w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
      if (f.id == config::kCanMotionCommand + 8U) wanted = trike::rmd::read_motion(f.data, scale).velocity;
    };
    h.restart_stream();
    h.run(0.2);
    CHECK(std::fabs(wanted) == about(0.5, 0.05));
    h.stream = nullptr;
    h.run(0.05);
    CHECK(std::fabs(wanted) < 0.02);
    CHECK(h.state() == State::kActive);
  }

  TEST_CASE("one drive lost, then another one while it sits") {
    sim::World w(options("robot"));
    Host h(w);
    REQUIRE(h.activate());
    w.command("unplug 3");
    h.run(0.1);
    CHECK(h.state() == State::kSitting);
    w.command("unplug 11");
    h.run(kLost);
    CHECK(h.state() == State::kFault);
    CHECK(h.has_fault(fault::kDrivesLost));
  }

  TEST_CASE("CLEAR is refused while the bus voltage is too high or a CAN controller is off") {
    const double high = config::kBusTrip + 0.5;
    for (const std::string& cause : {order("voltage", high), std::string("bus 0 off")}) {
      CAPTURE(cause);
      sim::World w(options("leg"));
      Host h(w);
      REQUIRE(h.activate());
      w.command(cause);
      w.command(cause[0] == 'v' ? order("sensor", high) : "sensor normal");
      h.run(0.1);
      REQUIRE(h.state() == State::kFault);
      CHECK(h.request(Action::kClear) == Result::kNotReady);
      CHECK(h.ack.detail == (cause[0] == 'v' ? fault::kBusOvervoltage : fault::kCanError));
      w.command("voltage normal");
      w.command("sensor normal");
      w.command("bus 0 on");
      h.run(0.05);
      CHECK(h.request(Action::kClear) == Result::kOk);
      CHECK(h.status.faults == 0);
    }
  }

  TEST_CASE("short disturbances do not stop the robot") {
    sim::World w(options("leg", 9));
    Host h(w);
    REQUIRE(h.activate());
    w.command("sensor 30");  // 10 ms of a low reading
    h.run(0.01);
    w.command("sensor normal");
    h.run(0.1);
    CHECK(h.state() == State::kActive);
    w.command("mute 8");  // four answers missing
    h.run(0.008);
    w.command("unmute 8");
    h.run(0.1);
    CHECK(h.state() == State::kActive);
    for (int i = 0; i < 20; ++i) {  // three cycles too late, again and again
      w.command("hang 0.007");
      h.run(0.1);
    }
    CHECK(h.state() == State::kActive);
    w.command("loss 0.05");  // every twentieth answer gets lost
    h.run(3.0);
    w.command("loss 0");
    CHECK(h.state() == State::kActive);
    CHECK(h.status.faults == 0);
    CHECK(h.status.slots[0].missed + h.status.slots[1].missed + h.status.slots[2].missed > 100);
    CHECK(warned(h, 8));
    CHECK(h.status.inputs == (link::input::kContactorClosed | link::input::kContactorPermitted |
                              link::input::kLoadcellPresent | link::input::kHeartbeat));
  }

  // The same for the question whether a contactor has opened. Its contacts bounce as well.
  TEST_CASE("a contactor has opened only when it has stayed open for 20 ms") {
    const auto selection = [] {
      std::vector<uint8_t> data(link::kMaxEncoded);
      data.resize(link::encode(link::SelectProfile{config::kConfigHash, 2, 0, {}}, 1, 0, data.data()));
      return data;
    }();
    for (const bool started_closed : {false, true}) {  // or it gets stuck later
      CAPTURE(started_closed);
      Bare board;
      trike::Controller controller(board, {"test", link::ResetCause::kPower, true});
      trike::Inputs in;
      in.stop_requested = false;
      in.bus_voltage = 48.0F;
      const auto run = [&](int cycles) {
        for (; cycles > 0; --cycles) {
          board.time += 2000;
          controller.step(in);
        }
      };
      const auto says = [&](uint8_t bit) { return (board.status.inputs & bit) != 0; };
      const auto state = [&] { return static_cast<State>(board.status.state); };
      controller.on_host(selection.data(), selection.size());
      if (!started_closed) {
        run(149);
        CHECK_FALSE(says(link::input::kContactorPermitted));  // 0.3 s must have passed as well
        run(5);
        CHECK(says(link::input::kContactorPermitted));
        in.stop_requested = true;
        in.contactor_closed = true;
        run(1010);
        CHECK(state() == State::kFault);
      } else {
        in.contactor_closed = true;
        run(20);
        CHECK(state() == State::kOff);
      }
      for (int i = 0; i < 200; ++i) {
        in.contactor_closed = i % 10 == 0;  // 18 ms open
        run(1);
        CHECK_FALSE(says(link::input::kContactorPermitted));
        CHECK(says(link::input::kHeartbeat) == started_closed);
      }
      in.contactor_closed = true;
      run(1);
      in.contactor_closed = false;
      const auto clear = [&] {
        uint8_t data[link::kMaxEncoded];
        const link::Request request{0, static_cast<uint8_t>(Action::kClear), {}};
        controller.on_host(data, link::encode(request, 2, 0, data));
      };
      run(9);
      clear();  // too early
      CHECK_FALSE(says(link::input::kContactorPermitted));
      run(1);
      CHECK(state() == (started_closed ? State::kOff : State::kFault));
      clear();
      run(1);
      CHECK(state() == State::kOff);
      CHECK(says(link::input::kContactorPermitted));
      CHECK(says(link::input::kHeartbeat));
    }
  }

  // The precharge resistor fills the bus before the contactor closes, and after a stop it empties. Both take a moment.
  TEST_CASE("how long the bus may have power while the contactor is open") {
    struct Way {
      const char* what;
      float volts;
      int cycles;
      bool opened_before;  // the contactor was closed, and opens now
      bool fine;
    };
    for (const Way& c : {Way{"it fills in time", 48.0F, 990, false, true},
                         {"it stays", 48.0F, 1002, false, false},
                         {"the supply stands low", 39.0F, 2000, false, true},
                         {"it never goes dark", 48.0F, 500, true, false},
                         {"it goes dark too short", 39.0F, 10, true, false},
                         {"it goes dark", 39.0F, 11, true, true}}) {
      CAPTURE(c.what);
      Bare board;
      trike::Controller controller(board, {"test", link::ResetCause::kPower, true});
      trike::Inputs in;
      in.stop_requested = false;
      uint16_t sequence = 0;
      uint8_t data[link::kMaxEncoded];
      const auto run = [&](int cycles, bool closed, float volts) {
        in.contactor_closed = closed;
        in.bus_voltage = volts;
        for (; cycles > 0; --cycles) {
          board.time += 2000;
          controller.step(in);
        }
      };
      controller.on_host(data, link::encode(link::SelectProfile{config::kConfigHash, 2, 0, {}}, ++sequence, 0, data));
      run(200, false, 0.0F);
      if (c.opened_before) run(100, true, 48.0F);
      run(c.cycles, false, c.volts);
      run(100, true, 48.0F);
      controller.on_host(data,
                         link::encode(link::Request{0, static_cast<uint8_t>(Action::kArm), {}}, ++sequence, 0, data));
      run(2, true, 48.0F);
      CHECK(board.ack.sequence == sequence);
      CHECK(((board.ack.detail & fault::kContactorStuck) == 0) == c.fine);
      CHECK(board.status.faults == 0);
    }
  }

  TEST_CASE("contacts bounce: bad news counts after 4 ms, good news only after a quiet time") {
    Bare board;
    trike::Controller controller(board, {"test", link::ResetCause::kPower, true});
    trike::Inputs in;
    const auto run = [&](int cycles) {
      for (; cycles > 0; --cycles) {
        board.time += 2000;
        controller.step(in);
      }
    };
    const auto stop = [&] { return (board.status.inputs & link::input::kStopRequested) != 0; };
    const auto closed = [&] { return (board.status.inputs & link::input::kContactorClosed) != 0; };
    for (int i = 0; i <= 200; ++i) {
      in.stop_requested = i % 10 == 0;    // up to 18 ms of quiet
      in.contactor_closed = i % 50 != 0;  // up to 98 ms
      run(1);
      CHECK(stop());
      CHECK_FALSE(closed());
    }
    in = {};
    in.stop_requested = false;
    in.contactor_closed = true;
    run(9);
    CHECK(stop());
    run(1);
    CHECK_FALSE(stop());
    run(39);
    CHECK_FALSE(closed());
    run(1);
    CHECK(closed());
    in = {};
    run(1);
    CHECK_FALSE(stop());
    CHECK(closed());
    run(1);
    CHECK(stop());
    CHECK_FALSE(closed());
  }

  TEST_CASE("warnings") {
    sim::World w(options("leg", 9));
    Host h(w);
    REQUIRE(h.activate());
    const auto rest = h.stream;
    const auto still = [&](link::Command& c, double t) {
      rest(c, t);
      c.slots[1].position = 0.0F;  // off its stop, so that it has room both ways
    };
    h.stream = still;
    h.run(0.8);
    CHECK(h.status.warnings == 0);
    const auto with = [&](const std::function<void(link::SlotCommand&)>& change, double seconds) {
      h.stream = [&, change](link::Command& c, double t) {
        still(c, t);
        change(c.slots[1]);
      };
      h.run(seconds);
      const uint32_t seen = h.status.warnings;
      h.stream = still;
      h.run(0.6);
      return seen;
    };
    CHECK((with([](link::SlotCommand& s) { s.kp = 600.0F; }, 0.1) & warning::kGainsClamped) != 0);
    CHECK((with([](link::SlotCommand& s) { s.kd = 6.0F; }, 0.1) & warning::kGainsClamped) != 0);
    const float strong = w.slots()[1].torque_limit + 4.0F;
    CHECK((with([&](link::SlotCommand& s) { s.torque = strong; }, 0.02) & warning::kTorqueClamped) != 0);
    CHECK((with([](link::SlotCommand& s) { s.position += 0.3F, s.kp = 500.0F; }, 0.05) & warning::kTorqueClamped) != 0);
    CHECK((with([](link::SlotCommand& s) { s.velocity = 20.0F, s.kd = 0.0F; }, 0.05) & warning::kSpeedClamped) != 0);
    CHECK((with([](link::SlotCommand& s) { s.position += 0.4F; }, 0.05) & warning::kSpeedClamped) != 0);
    const float outside = w.slots()[1].soft.high + 0.1F;
    CHECK((with([&](link::SlotCommand& s) { s.position = outside; }, 0.5) & warning::kPositionClamped) != 0);
    CHECK(h.status.warnings == 0);  // and they go away
    w.command(order("heat 8", 0.5 * (config::kTemperatureWarn + config::kTemperatureLimit)));
    h.run(0.1);
    CHECK(h.has_warning(warning::kDriveWarm));
    w.command("heat 8 40");
    w.command(order("voltage", 0.5 * (config::kBusMin + config::kBusWarnLow)));
    h.run(0.2);
    CHECK(h.has_warning(warning::kBusLow));
    w.command(order("voltage", 0.5 * (config::kBusClamp + config::kBusTrip)));
    h.run(0.2);
    CHECK(h.has_warning(warning::kBusHigh));
    CHECK(h.state() == State::kActive);
    w.press_stop();
    REQUIRE(h.run_until([&] { return h.status.bus_voltage < 30.0F; }, 6.0));
    h.run(1.0);
    CHECK_FALSE(h.has_warning(warning::kBusLow));  // without power that is right
  }
}

// When the board itself fails. What saves the robot then is outside of it: the drives' own timeout, the watchdog in the
// stop circuit and the watchdog of the chip.
TEST_SUITE("failures") {
  TEST_CASE("the loop hangs") {
    struct Case {
      double seconds;
      bool power_stays;
      bool restarts;
    };
    // 16 ms are the shortest that count. 200 ms open the stop circuit, 2 s restart the chip.
    for (const Case& c : {Case{0.016, true, false}, Case{0.2, false, false}, Case{2.0, false, true}}) {
      CAPTURE(c.seconds);
      sim::World w(options("leg", 11));
      Host h(w);
      REQUIRE(h.activate());
      const auto away = h.stream;
      h.stream = [&](link::Command& m, double t) {  // it is on its way when the board stops
        away(m, t);
        m.slots[1].position += static_cast<float>(0.3 * std::min(t, 1.0));
      };
      h.restart_stream();
      h.run(0.5);
      w.command("hang " + std::to_string(c.seconds));
      const double begun = w.now();
      bool limp_in_time = c.seconds < 0.06;
      while (w.now() - begun < c.seconds) {
        h.cycle();
        if (w.now() - begun > config::kDriveTimeout + 0.004 && w.now() - begun < c.seconds) {
          limp_in_time = all_limp(w);
          CHECK(limp_in_time);
        }
      }
      CHECK(limp_in_time);
      CHECK(w.contactor() == c.power_stays);
      h.run(0.8);
      if (c.restarts) {
        CHECK(h.state() == State::kSetup);
        CHECK(h.saw(Event::kBoot, static_cast<float>(link::ResetCause::kWatchdog)));
        CHECK_FALSE(w.outputs().permit);
      } else {
        CHECK(h.state() == State::kFault);
        CHECK(h.has_fault(fault::kLoopLate));
      }
      CHECK(all_limp(w));
      h.run(1.0);
      CHECK(all_limp(w));
    }
  }

  // It has no supervisor board, so the contactor waits for the chip.
  TEST_CASE("the loop hangs on the motor rig: the drive lets go by itself, and the chip's watchdog cuts the power") {
    sim::World w(options("bench", 11));
    Host h(w);
    REQUIRE(h.activate());
    h.run(0.2);
    w.command("hang 2");
    h.run(config::kDriveTimeout + 0.004);
    CHECK(w.drive(1).limp());
    h.run(0.9);
    CHECK(w.contactor());
    h.run(0.1);
    CHECK_FALSE(w.outputs().permit);
    CHECK_FALSE(w.contactor());
    h.run(1.0);
    CHECK(h.state() == State::kSetup);
    CHECK(h.saw(Event::kBoot, static_cast<float>(link::ResetCause::kWatchdog)));
  }

  TEST_CASE("the motor rig's stop line shows only the button, and a stop cuts the power at once") {
    sim::World w(options("bench", 1));
    Host h(w);
    const auto stop = [&] { return (h.status.inputs & link::input::kStopRequested) != 0; };
    REQUIRE(h.activate());
    w.command("sensor 57");  // a fault that takes the permit back
    h.run(0.1);
    CHECK(h.state() == State::kFault);
    CHECK_FALSE(w.contactor());
    CHECK_FALSE(stop());
    w.command("sensor normal");
    h.run(0.1);
    CHECK(h.request(Action::kClear) == Result::kOk);
    REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
    w.command("stop");
    h.run(0.02);
    CHECK_FALSE(w.contactor());
    CHECK(stop());
    w.command("release");
    h.run(0.1);
    CHECK_FALSE(stop());
    CHECK_FALSE(w.contactor());  // until somebody presses START
    CHECK(h.run_until([&] { return h.has_power(); }, 3.0));
  }

  // As in the rig's guide: START first, then OUTPUT of the supply.
  TEST_CASE("the motor rig's order of switching on: the contactor closes without voltage") {
    sim::Options o = options("bench", 1);
    o.start_by_hand = true;
    sim::World w(o);
    Host h(w);
    w.command("supply off");
    REQUIRE(h.select(1) == Result::kOk);
    REQUIRE(h.run_until([&] { return w.outputs().permit; }, 0.4));
    w.command("start");
    h.run(1.0);
    CHECK(w.contactor());
    CHECK(h.status.bus_voltage < 1.0F);
    CHECK(h.request(Action::kArm) == Result::kNotReady);
    w.command("supply on");
    REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
    CHECK(h.request(Action::kArm) == Result::kOk);
    CHECK(h.request(Action::kLimp) == Result::kOk);
    w.command("supply off");
    CHECK(h.run_until([&] { return h.status.bus_voltage < 10.0F; }, 10.0));
    CHECK(w.contactor());
    CHECK(h.status.faults == 0);
  }

  TEST_CASE("a pause while the drives are limp does not count: it may come from erasing flash memory after a SAVE") {
    sim::World w(options("leg", 12));
    Host h(w);
    REQUIRE(h.power_up());
    w.command("hang 0.4");
    h.run(0.5);
    CHECK(h.activate());
    h.run(0.2);
    CHECK(h.state() == State::kActive);
    CHECK(h.status.faults == 0);
  }

  TEST_CASE("the board restarts in the middle of a motion") {
    sim::World w(options("leg", 12));
    Host h(w);
    REQUIRE(h.activate());
    h.run(0.5);
    w.command("reboot");
    const double begun = w.now();
    h.run(config::kDriveTimeout + 0.004);
    CHECK(all_limp(w));  // before the board is back
    CHECK_FALSE(w.outputs().permit);
    h.run(0.01);
    CHECK_FALSE(w.contactor());
    h.run(1.0);
    CHECK(w.now() - begun > 1.0);
    CHECK(h.state() == State::kSetup);  // although the computer keeps sending commands
    CHECK(all_limp(w));
    CHECK_FALSE(w.contactor());
    CHECK(h.identities.size() == 2);
    // The computer has to begin again, from the profile on. The calibration is still there.
    CHECK(h.activate());
  }

  TEST_CASE("a restart while the profile is off leaves the drives without power until the computer is back") {
    sim::World w(options("leg", 12));
    Host h(w);
    REQUIRE(h.power_up());
    w.restart(link::ResetCause::kCrash);
    h.run(1.0);
    CHECK_FALSE(w.contactor());
    CHECK(h.saw(Event::kBoot, static_cast<float>(link::ResetCause::kCrash)));
  }

  TEST_CASE("the USB cable is pulled, or the computer stops reading") {
    for (const bool pulled : {false, true}) {
      CAPTURE(pulled);
      sim::World w(options("leg", 13));
      Host h(w);
      REQUIRE(h.activate());
      const uint32_t loop = h.status.loop_count;
      w.host_room = 0;  // the board finds no room for anything it wants to send
      if (pulled) h.stream = nullptr;
      const double silence = config::kHostTimeout + config::kSitTime + 0.4;
      h.run(silence);
      // It neither waits nor forgets the drives. As long as commands arrive it obeys them.
      CHECK(w.controller().state() == (pulled ? State::kFault : State::kActive));
      CHECK(all_limp(w) == pulled);
      w.host_room = 1U << 20;
      h.run(0.1);
      CHECK(h.status.loop_count - loop == about((silence + 0.1) * config::kLoopHz, 0.01));
      CHECK(h.has_fault(fault::kHostTimeout) == pulled);
    }
  }

  TEST_CASE("a CAN controller with no free mailbox: nothing is sent late") {
    sim::World w(options("leg", 14));
    Host h(w);
    REQUIRE(h.activate());
    // All drives lose their plugs together, so nobody acknowledges and no frame leaves the board.
    for (const char* line : {"unplug 7", "unplug 8", "unplug 9"}) w.command(line);
    h.run(kLost);
    CHECK(h.state() == State::kFault);
    CHECK(h.has_fault(fault::kDrivesLost));
    for (const char* line : {"plug 7", "plug 8", "plug 9"}) w.command(line);
    h.run(2.0);
    CHECK(all_limp(w));
  }

  TEST_CASE("the board's clock starts again after 71 minutes") {
    // Once in every state: the wrap comes at a different moment of the same run, and of a control cycle.
    for (double wrap = 0.35; wrap < 5.0; wrap += 0.3107) {
      CAPTURE(wrap);
      sim::Options o = options("leg", 15);
      o.clock = static_cast<uint32_t>(4294967296.0 - wrap * 1e6);
      sim::World w(o);
      Host h(w);
      REQUIRE(h.activate());
      h.run(2.0);
      CHECK(h.state() == State::kActive);
      CHECK(h.status.faults == 0);
      CHECK(h.status.command_age_ms <= 12);
      CHECK(h.request(Action::kSit) == Result::kOk);
      const double begun = w.now();
      REQUIRE(h.run_until([&] { return h.state() == State::kOff; }, 2.0));
      CHECK(w.now() - begun == about(config::kSitTime, 0.02));
      h.run(1.0);
      CHECK(h.all_online());
      CHECK(h.status.can_load[0] < 20);
      h.hello();
      h.run(0.01);
      CHECK(h.identities.back().uptime_ms == about(o.clock * 1e-3 + w.now() * 1e3, 1e-5));  // this goes on
    }
  }

  TEST_CASE("brown-out: the supply dies slowly under load") {
    sim::World w(options("leg", 16));
    Host h(w);
    REQUIRE(h.activate());
    double volts = 48.0;
    while (volts > 5.0) {
      volts -= 0.05;  // 25 V/s
      w.command("voltage " + std::to_string(volts));
      h.cycle();
    }
    CHECK(h.has_fault(fault::kBusUndervoltage));
    CHECK(h.state() == State::kFault);
    w.command("voltage normal");  // it comes back by itself: nothing may move
    h.run(3.0);
    CHECK(h.state() == State::kFault);
    CHECK(all_limp(w));
    CHECK_FALSE(w.contactor());
  }

  TEST_CASE("a supply that drops out for a moment restarts the drives. They come back limp") {
    sim::World w(options("leg", 17));
    Host h(w);
    REQUIRE(h.activate());
    w.command("voltage 5");
    h.run(0.004);
    w.command("voltage normal");
    h.run(0.1);
    CHECK((h.state() == State::kFault || h.state() == State::kSitting));
    h.run(2.0);
    CHECK(h.state() == State::kFault);
    CHECK(all_limp(w));
  }

  TEST_CASE("the drives' own timeout works when nothing else does") {
    sim::World w(options("leg", 18));
    Host h(w);
    REQUIRE(h.activate());
    w.command("mute 8");  // this drive hears nothing any more and still has its power
    h.run(config::kDriveTimeout + 0.004);
    CHECK(w.drive(8).limp());
    CHECK(h.state() == State::kSitting);
  }
}
