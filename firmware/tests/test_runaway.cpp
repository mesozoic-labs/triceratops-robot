// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Every way we know in which a motor could go on, or start, although nobody wants it to.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#include "host.hpp"

using namespace test;
namespace fault = trike::link::fault;
namespace flag = trike::link::slot_flag;
namespace warning = trike::link::warning;

namespace {

constexpr double kTurn = 360.0 * kDegree;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

bool is_bench(const std::string& profile) { return profile == "bench"; }

// Nobody presses START but the test itself.
sim::Options by_hand(const char* profile, unsigned seed = 7) {
  sim::Options o = options(profile, seed);
  o.start_by_hand = true;
  return o;
}

bool activate_by_hand(Host& h) {
  h.power_up();
  h.world.command("start");
  if (!h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0)) return false;
  h.hold();
  if (h.request(Action::kArm) != Result::kOk) return false;
  h.hold();
  return h.run_until([&] { return h.state() == State::kActive; }, 2.0);
}

template <typename T>
void add(std::vector<uint8_t>& packet, const T& message, uint16_t sequence) {
  uint8_t data[link::kMaxEncoded];
  packet.insert(packet.end(), data, data + link::encode(message, sequence, 0, data));
}

link::Request ask(Action action) { return {0, static_cast<uint8_t>(action), {}}; }

// What the first drive of the stream is told from now on. The others hold still.
void tell(Host& h, const std::function<void(link::SlotCommand&, double)>& what, std::size_t slot = 0) {
  const auto still = h.stream;
  h.stream = [=](link::Command& c, double t) {
    still(c, t);
    what(c.slots[slot], t);
  };
  h.restart_stream();
}

double biggest_torque(sim::World& w) {
  double most = 0.0;
  for (const config::Slot& s : w.slots()) most = std::max(most, std::fabs(w.drive(s.node).last_torque()));
  return most;
}

// Until its motion mode is measured, this board computes a drive's torque. After that the drive does it.
bool power_up(Host& h, bool motion) {
  if (!h.power_up()) return false;
  for (std::size_t i = 0; i < h.world.slots().size(); ++i) {
    link::Calibration c = h.world.true_calibration(i);
    if (!motion) c.flags = static_cast<uint8_t>(c.flags & ~flag::kMotionConfirmed);
    if (h.calibrate(c) != Result::kOk) return false;
  }
  h.run(0.01);
  return true;
}

// How long a joint presses against one of its stops in the next seconds, s.
double pressed(Host& h, std::size_t slot, double seconds) {
  const config::Slot s = h.world.slots()[slot];
  double sum = 0.0;
  for (const double end = h.world.now() + seconds; h.world.now() < end; h.cycle()) {
    const double q = h.world.plant().axes[slot].angle;
    if ((q < s.stop.low || q > s.stop.high) && std::fabs(h.world.drive(s.node).last_torque()) > 2.0)
      sum += 1.0 / config::kLoopHz;
  }
  return sum;
}

// The first leg to and fro over most of its range, 1.5 rad/s at the fastest.
void swing(link::Command& c, const std::vector<config::Slot>& slots, double t, float kp) {
  for (std::size_t i = 0; i < 3; ++i) {
    const config::Range& r = slots[i].soft;
    const float middle = 0.5F * (r.low + r.high), half = 0.45F * (r.high - r.low);
    const float grown = std::min(static_cast<float>(t), 1.0F);
    c.slots[i] = spring(middle + grown * half * std::sin(1.5F / half * static_cast<float>(t)), kp, 5.0F);
  }
}

unsigned count(const Host& h, Event event) {
  return static_cast<unsigned>(std::count_if(h.notices.begin(), h.notices.end(), [&](const link::Notice& n) {
    return n.event == static_cast<uint8_t>(event);
  }));
}

}  // namespace

TEST_SUITE("runaway") {
  // --- after a fault a person has to press START ---

  // Whatever a program does, and however fast: LIMP and CLEAR at once, then ARM again and again.
  TEST_CASE("after a fault only START brings the power back") {
    struct Cause {
      const char* what;
      std::function<void(Host&)> begin;
      std::function<void(Host&)> end;
    };
    const Cause causes[] = {
        {"the stream has a gap", [](Host& h) { h.stream = nullptr; }, [](Host&) {}},
        {"an angle is no number", [](Host& h) { tell(h, [](link::SlotCommand& c, double) { c.position = kNaN; }); },
         [](Host&) {}},
        {"a drive is hot for a moment",
         [](Host& h) {
           h.world.command("heat " + std::to_string(h.world.slots()[0].node) + " " +
                           std::to_string(config::kTemperatureLimit + 2.0));
         },
         [](Host& h) { h.world.command("heat " + std::to_string(h.world.slots()[0].node) + " 30"); }},
        {"the bus is too high for a moment", [](Host& h) { h.world.command(order("sensor", config::kBusTrip + 1.0)); },
         [](Host& h) { h.world.command("sensor normal"); }},
        {"the loop hangs", [](Host& h) { h.world.command("hang 0.02"); }, [](Host&) {}},
    };
    for (const char* profile : {"bench", "leg", "robot"}) {
      for (const Cause& cause : causes) {
        for (const bool one_packet : {true, false}) {
          CAPTURE(profile);
          CAPTURE(cause.what);
          CAPTURE(one_packet);
          sim::World w(by_hand(profile));
          Host h(w);
          REQUIRE(activate_by_hand(h));
          h.run(0.1);
          h.notices.clear();
          cause.begin(h);
          REQUIRE(h.run_until([&] { return h.state() != State::kActive; }, 2.0));
          h.stream = nullptr;
          cause.end(h);
          if (one_packet) {
            std::vector<uint8_t> both;
            add(both, ask(Action::kLimp), 900);
            add(both, ask(Action::kClear), 901);
            w.from_host(both.data(), both.size());
          } else {
            h.send(ask(Action::kLimp));
            h.cycle();
            h.send(ask(Action::kClear));
          }
          bool opened = false;
          bool permit_gone = false;
          const double end = w.now() + 1.5;
          for (unsigned i = 0; w.now() < end; ++i) {
            h.cycle();
            opened = opened || !w.contactor();
            permit_gone = permit_gone || !w.outputs().permit;
            if (i % 25 == 5) h.send(ask(Action::kClear));
            if (i % 25 == 10) h.send(ask(Action::kArm));
          }
          CHECK(count(h, Event::kFaultSet) > 0);  // a fault that is cleared in the same packet has been told as well
          CHECK(permit_gone);
          CHECK(opened);
          CHECK_FALSE(w.contactor());
          CHECK(h.state() == State::kOff);
          CHECK(w.outputs().permit);  // or START could do nothing
          w.command("start");
          CHECK(h.run_until([&] { return h.has_power() && h.all_online(); }, 3.0));
          h.hold();
          CHECK(h.request(Action::kArm) == Result::kOk);
        }
      }
    }
  }

  // The relays of the stop circuit need a moment. A permit that is back too early would leave the contactor closed.
  TEST_CASE("a silence that ends at any moment does not bring the power back either") {
    for (const char* profile : {"bench", "leg"}) {
      for (const bool slow : {false, true}) {
        for (int late = 0; late < 400; late += kSanitized ? 62 : 14) {  // ms
          CAPTURE(profile);
          CAPTURE(slow);
          CAPTURE(late);
          sim::Options o = by_hand(profile);
          o.slow_box = slow;
          sim::World w(o);
          Host h(w);
          REQUIRE(h.select(is_bench(profile) ? 1 : 2, config::kConfigHash, 10) == Result::kOk);
          REQUIRE(h.run_until([&] { return w.outputs().permit; }, 1.0));
          h.run(0.05);
          w.command("start");
          REQUIRE(h.run_until([&] { return h.has_power(); }, 1.5));
          h.hello();
          REQUIRE(h.run_until([&] { return !w.outputs().permit; }, 3.0));
          h.run(0.001 * late);
          bool opened = !w.contactor();
          for (int i = 0; i < 250; ++i) {
            if (i % 100 == 0) h.hello();
            h.cycle();
            opened = opened || !w.contactor();
          }
          CHECK(opened);
          CHECK_FALSE(w.contactor());
          CHECK(w.outputs().permit);
        }
      }
    }
  }

  TEST_CASE("a program that is back at once does not hide a contactor that stayed closed") {
    for (const char* profile : {"bench", "leg"}) {
      CAPTURE(profile);
      sim::World w(options(profile, 7));
      Host h(w);
      REQUIRE(h.select(is_bench(profile) ? 1 : 2, config::kConfigHash, 10) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.has_power(); }, 3.0));
      w.command("contactor weld");
      REQUIRE(h.run_until([&] { return !w.outputs().permit; }, 3.0));  // the computer has been silent for too long
      for (int i = 0; i < 250; ++i) {
        if (i % 50 == 0) h.hello();
        h.cycle();
      }
      CHECK(h.has_fault(fault::kContactorStuck));
      CHECK_FALSE(w.outputs().permit);
    }
  }

  TEST_CASE("a second fault right after CLEAR is told as well, and takes the permit back again") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.activate());
    for (int round = 0; round < 3; ++round) {
      h.notices.clear();
      w.command(order("sensor", config::kBusTrip + 1.0));
      REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, 0.1));
      CHECK(count(h, Event::kFaultSet) == 1);
      CHECK_FALSE(w.outputs().permit);
      w.command("sensor normal");
      h.run(0.4);
      REQUIRE(h.request(Action::kClear) == Result::kOk);
      CHECK(h.run_until([&] { return w.outputs().permit; }, 0.4));
    }
  }

  // --- a drive that does not tell its angle ---

  TEST_CASE("a drive that obeys but no longer tells its angle") {
    struct Way {
      const char* profile;
      float goal;  // rad from here
      float kp;
      float kd;
    };
    for (const Way& way :
         {Way{"bench", 0.2F, 20.0F, 0.3F}, {"bench", 0.5F, 60.0F, 1.0F}, {"bench", -2.0F, 20.0F, 0.3F}}) {
      for (const char* dut : {"x4", "x6"}) {
        CAPTURE(way.goal);
        CAPTURE(way.kp);
        CAPTURE(dut);
        sim::Options o = options(way.profile, 7);
        o.bench.setup = sim::Bench::kFree;
        o.dut = dut;
        sim::World w(o);
        Host h(w);
        REQUIRE(h.activate());
        h.run(0.1);
        const float from = h.status.slots[0].position;
        tell(h, [=](link::SlotCommand& c, double) { c = spring(from + way.goal, way.kp, way.kd); });
        h.run(0.02);
        w.drive(1).truth().unknown_command = 0x92;
        const double begun = w.now();
        const double start = w.plant().axes[0].angle;
        REQUIRE(h.run_until([&] { return h.state() != State::kActive; }, 1.0));
        CHECK(h.state() == State::kSitting);  // it still obeys, so it can be braked
        CHECK(h.status.faults == fault::kSensorLost);
        CHECK(w.now() - begun < config::kDriveStale + 0.01);
        h.run(1.5);
        CHECK(h.state() == State::kFault);
        CHECK(std::fabs(w.plant().axes[0].angle - start) < 0.5);
        CHECK(std::fabs(w.plant().axes[0].speed) < 0.5);
      }
    }
  }

  // The worse half: it answers, but always with the same angle.
  TEST_CASE("an angle that stands still while the drive turns") {
    for (const bool measured : {false, true}) {
      for (const char* dut : {"x4", "x6"}) {
        for (const Mode mode : {Mode::kImpedance, Mode::kTorque, Mode::kSpeed}) {
          for (const float way : {1.0F, -1.0F}) {
            CAPTURE(measured);
            CAPTURE(dut);
            CAPTURE(static_cast<int>(mode));
            CAPTURE(way);
            sim::Options o = options("bench", 7);
            o.bench.setup = sim::Bench::kFree;
            o.dut = dut;
            sim::World w(o);
            Host h(w);
            REQUIRE(power_up(h, measured));
            REQUIRE(h.activate());
            h.run(0.1);
            w.drive(1).truth().angle_stuck = true;
            const double start = w.plant().axes[0].angle;
            const float from = h.status.slots[0].position;
            tell(h, [=](link::SlotCommand& c, double) {
              c = mode == Mode::kImpedance ? spring(from + way, 20.0F, 0.0F) : link::SlotCommand{};
              c.mode = static_cast<uint8_t>(mode);
              if (mode == Mode::kTorque) c.torque = 2.0F * way;
              if (mode == Mode::kSpeed) c.velocity = 1.0F * way;
            });
            REQUIRE(h.run_until([&] { return h.state() != State::kActive; }, 1.5));
            CHECK(h.state() == State::kSitting);
            CHECK(h.status.faults == fault::kSensorLost);
            CHECK(std::fabs(w.plant().axes[0].angle - start) < 0.6);
            h.run(1.5);
            CHECK(std::fabs(w.plant().axes[0].angle - start) < 2.0);
            CHECK(std::fabs(w.plant().axes[0].speed) < 0.5);
          }
        }
      }
    }
  }

  // The faster the shaft, the less an old speed fits a new angle.
  TEST_CASE("an honest motor is not accused, although many answers get lost") {
    for (const Mode mode : {Mode::kTorque, Mode::kImpedance}) {  // steered by this board, and by the drive itself
      for (unsigned seed = 1; seed <= 8; ++seed) {
        CAPTURE(static_cast<int>(mode));
        CAPTURE(seed);
        sim::Options o = options("bench", seed);
        o.bench.setup = sim::Bench::kFree;
        o.dut = "x6";
        sim::World w(o);
        Host h(w);
        REQUIRE(h.power_up());
        REQUIRE(h.calibrate(w.true_calibration(0)) == Result::kOk);
        REQUIRE(h.activate());
        w.command(mode == Mode::kTorque ? "loss 0.3" : "loss 0.2");  // here a cycle has two frames, there only one
        tell(h, [=](link::SlotCommand& c, double t) {
          c = {};
          c.mode = static_cast<uint8_t>(mode);
          c.torque = std::fmod(t, 0.3) < 0.15 ? 30.0F : -30.0F;
        });
        unsigned motion = 0;
        w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
          motion += f.id == config::kCanMotionCommand + 1 ? 1 : 0;
        };
        double fastest = 0.0;
        for (const double end = w.now() + 3.0; w.now() < end; h.cycle()) {
          fastest = std::max(fastest, std::fabs(w.plant().axes[0].speed));
        }
        CHECK(h.state() == State::kActive);
        CHECK(h.status.faults == 0);
        CHECK(fastest > 8.0);
        CHECK((motion > 1000) == (mode == Mode::kImpedance));
      }
    }
  }

  // Nobody has seen the scale and the sign of a real drive's speed yet.
  TEST_CASE("a speed that is read wrongly stops the first real motor soon, a few percent do not matter") {
    for (const bool measured : {false, true}) {
      for (const double told : {0.94, 1.06, 0.5, 2.0, -1.0}) {
        for (const float way : {1.0F, -1.0F}) {
          CAPTURE(measured);
          CAPTURE(told);
          CAPTURE(way);
          sim::Options o = options("bench", 7);
          o.bench.setup = sim::Bench::kFree;
          sim::World w(o);
          Host h(w);
          REQUIRE(power_up(h, measured));
          REQUIRE(h.activate());
          w.drive(1).truth().speed_told = told;
          const float speed = way * (measured ? 8.0F : 0.4F * config::kBringupSpeed);
          tell(h, [=](link::SlotCommand& c, double t) {
            c = {0.0F,
                 speed * std::min(1.0F, static_cast<float>(t)),
                 0.0F,
                 0.0F,
                 config::kStandKd,
                 static_cast<uint8_t>(Mode::kImpedance),
                 {}};
          });
          const double start = w.plant().axes[0].angle;
          const bool stopped = h.run_until([&] { return h.state() != State::kActive; }, 4.0);
          const double way_there = std::fabs(w.plant().axes[0].angle - start);
          CHECK(stopped == (std::fabs(told - 1.0) > 0.1));
          CHECK((h.status.faults != 0) == stopped);
          CHECK((h.status.faults & ~(fault::kSensorLost | fault::kOverspeed)) == 0);
          CHECK((way_there < 0.5) == stopped);
        }
      }
    }
  }

  TEST_CASE("a drive whose speed cannot be true is let go, not braked") {
    for (const bool measured : {false, true}) {
      for (const char* dut : {"x4", "x6"}) {
        for (const float way : {1.0F, -1.0F}) {
          for (const bool stopped : {false, true}) {  // it is noticed while it works, or only while it sits
            CAPTURE(dut);
            CAPTURE(way);
            CAPTURE(stopped);
            CAPTURE(measured);
            sim::Options o = options("bench", 7);
            o.bench.setup = sim::Bench::kFree;
            o.dut = dut;
            sim::World w(o);
            Host h(w);
            REQUIRE(power_up(h, measured));
            float speed = 0.0F;
            const auto turns = [&] {
              speed = way * 0.9F * config::kBringupSpeed;
              if (!h.activate()) return false;
              tell(h, [&](link::SlotCommand& c, double) {
                c = {0.0F, speed, 0.0F, 0.0F, config::kStandKd, static_cast<uint8_t>(Mode::kImpedance), {}};
              });
              h.run(0.5);
              return std::fabs(w.plant().axes[0].speed) > 0.5 * config::kBringupSpeed;
            };
            REQUIRE(turns());
            w.drive(1).truth().speed_stuck = true;
            speed = 0.0F;
            if (stopped) h.send(ask(Action::kSit));
            double fastest = 0.0;
            bool active = true;
            const double end = w.now() + 1.5;
            while (w.now() < end) {
              h.cycle();
              fastest = std::max(fastest, std::fabs(w.plant().axes[0].speed));
              active = active && h.state() == State::kActive;
            }
            CHECK_FALSE(active);
            CHECK(h.has_fault(fault::kSensorLost));
            CHECK(fastest < (measured ? 9.0 : 5.0) * config::kBringupSpeed);  // measured, it may push harder
            CHECK(std::fabs(w.plant().axes[0].speed) < 0.1);

            // The next run knows nothing of that: the drive brakes again.
            w.drive(1).truth().speed_stuck = false;
            w.plant().axes[0].friction = 0.0;  // nothing else stops it
            REQUIRE(h.request(Action::kClear) == Result::kOk);
            REQUIRE(turns());
            h.send(ask(Action::kSit));
            h.run(0.1);
            CHECK(h.state() == State::kSitting);
            CHECK(std::fabs(w.plant().axes[0].speed) < 0.1 * config::kBringupSpeed);
          }
        }
      }
    }
  }

  TEST_CASE("a joint of the leg whose drive no longer tells its angle does not press into its stop") {
    for (const std::size_t slot : {0U, 1U, 2U}) {
      for (const char* how : {"no answer", "stuck", "stuck in the motion mode"}) {
        CAPTURE(slot);
        CAPTURE(std::string(how));
        sim::World w(options("leg", 7));
        Host h(w);
        REQUIRE(power_up(h, std::string(how) == "stuck in the motion mode"));
        h.hold(100.0F, 2.0F);
        REQUIRE(h.request(Action::kArm) == Result::kOk);
        h.hold(100.0F, 2.0F);
        REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 2.0));
        h.run(0.3);
        const config::Slot& s = w.slots()[slot];
        const float goal = h.status.slots[slot].position + 0.1F * inward(s, h.status.slots[slot].position);
        tell(h, [=](link::SlotCommand& c, double) { c.position = goal; }, slot);
        sim::VirtualDrive& drive = w.drive(s.node);
        if (std::string(how) == "no answer") drive.truth().unknown_command = 0x92;
        else drive.truth().angle_stuck = true;
        CHECK(pressed(h, slot, 3.0) < 0.03);
        CHECK(h.has_fault(fault::kSensorLost));
      }
    }
  }

  // The leg swings to and fro. Then the target runs away from an angle that stands still, and the joint is thrown.
  TEST_CASE("an angle that stands still while the leg works") {
    for (const std::size_t slot : {0U, 1U, 2U}) {
      for (unsigned moment = 0; moment < 6; ++moment) {
        CAPTURE(slot);
        CAPTURE(moment);
        sim::World w(options("leg", 4 + moment));
        Host h(w);
        REQUIRE(h.activate());
        h.stream = [&](link::Command& c, double t) { swing(c, w.slots(), t, config::kWalkKp); };
        h.restart_stream();
        h.run(1.5 + 0.5 * moment);
        REQUIRE(h.state() == State::kActive);
        w.drive(w.slots()[slot].node).truth().angle_stuck = true;
        CHECK(pressed(h, slot, 3.0) < 0.3);  // it was up to 2.2 s
        CHECK(h.has_fault(fault::kSensorLost));
      }
    }
  }

  // 6.28 rad in one step looks like nothing at all if the second answer of the same cycle hides it.
  TEST_CASE("a jump of the angle by a whole turn is seen also when two answers come in one cycle") {
    for (const bool motion : {false, true}) {
      for (const bool two : {false, true}) {
        CAPTURE(motion);
        CAPTURE(two);
        sim::Options o = options("bench", 7);
        o.bench.setup = sim::Bench::kDisc;
        sim::World w(o);
        Host h(w);
        REQUIRE(h.power_up());
        link::Calibration c = w.true_calibration(0);
        if (!motion) c.flags = static_cast<uint8_t>(c.flags & ~flag::kMotionConfirmed);
        REQUIRE(h.calibrate(c) == Result::kOk);
        REQUIRE(h.activate());
        h.run(0.3);
        sim::Truth& truth = w.drive(1).truth();
        const double start = w.plant().axes[0].angle;
        truth.zero += kTurn;
        if (two) {
          const double before = truth.reply_delay;
          truth.reply_delay = 0.0021;
          h.cycle();
          truth.reply_delay = before;
        }
        REQUIRE(h.run_until([&] { return h.state() != State::kActive; }, 0.05));
        CHECK(h.has_fault(fault::kSensorLost));
        h.run(3.0);
        CHECK(std::fabs(w.plant().axes[0].angle - start) < 0.2);
      }
    }
  }

  // --- a drive that takes no more orders ---

  // It goes on with its last one, for our questions keep it awake. Without this it pushed until the others sat.
  TEST_CASE("a drive that answers questions but takes no orders is told to let go") {
    for (const char* profile : {"bench", "leg"}) {
      for (const bool motion : {false, true}) {
        for (const bool back : {false, true}) {
          CAPTURE(profile);
          CAPTURE(motion);
          CAPTURE(back);
          sim::Options o = options(profile, 7);
          o.bench.setup = sim::Bench::kDisc;
          sim::World w(o);
          Host h(w);
          REQUIRE(h.power_up());
          for (std::size_t i = 0; i < w.slots().size(); ++i) {
            link::Calibration c = w.true_calibration(i);
            if (!motion) c.flags = static_cast<uint8_t>(c.flags & ~flag::kMotionConfirmed);
            REQUIRE(h.calibrate(c) == Result::kOk);
          }
          h.run(0.01);
          REQUIRE(h.activate());
          tell(h, [](link::SlotCommand& c, double) {
            c = {};
            c.mode = static_cast<uint8_t>(Mode::kImpedance);
            c.torque = 5.0F;
          });
          sim::VirtualDrive& deaf = w.drive(w.slots()[0].node);
          REQUIRE(h.run_until([&] { return std::fabs(deaf.last_torque()) > 2.0; }, 0.1));
          deaf.truth().unknown_command = motion ? 0x400 : 0xA1;
          h.run(config::kDriveStale + 0.006);
          CHECK(deaf.limp());
          CHECK(h.state() == State::kSitting);
          if (back) deaf.truth().unknown_command = -1;  // it brakes again, like the others
          h.run(0.1);
          CHECK(deaf.limp() == !back);
          if (back) CHECK(std::fabs(w.plant().axes[0].speed) < 0.3);
          h.run(0.2);
          CHECK(deaf.limp() == !back);
          CHECK(h.state() == State::kSitting);
          CHECK(h.status.faults == fault::kDriveLost);
        }
      }
    }
  }

  // Its motor control hangs, but not the part that talks. Nothing but the contactor stops such a motor.
  TEST_CASE("a drive that takes no orders and does not let go either loses its power") {
    for (const char* profile : {"bench", "leg"}) {
      for (const bool sitting : {false, true}) {
        CAPTURE(profile);
        CAPTURE(sitting);
        sim::Options o = by_hand(profile);
        o.bench.setup = sim::Bench::kDisc;
        o.slow_box = true;
        sim::World w(o);
        Host h(w);
        REQUIRE(activate_by_hand(h));
        tell(h, [](link::SlotCommand& c, double) {
          c = {};
          c.mode = static_cast<uint8_t>(Mode::kImpedance);
          c.torque = 5.0F;
        });
        sim::VirtualDrive& deaf = w.drive(w.slots()[0].node);
        REQUIRE(h.run_until([&] { return std::fabs(deaf.last_torque()) > 2.0; }, 0.1));
        if (sitting) h.send(ask(Action::kSit));
        h.run(sitting ? 0.004 : 0.0);
        deaf.truth().deaf = true;
        const double begun = w.now();
        REQUIRE(h.run_until([&] { return h.state() == State::kFault; }, 0.5));
        CHECK(w.now() - begun < config::kDriveStale + 0.11);
        CHECK(h.has_fault(fault::kDriveNotLimp));
        CHECK(h.run_until([&] { return !w.contactor(); }, 0.25));  // the slowest relays of the leg take 0.23 s
      }
    }
  }

  // --- a drive that does not let go ---

  TEST_CASE("a drive that does not let go after 0x80") {
    for (const char* profile : {"bench", "leg"}) {
      for (const Action end : {Action::kLimp, Action::kSit}) {
        CAPTURE(profile);
        CAPTURE(static_cast<int>(end));
        sim::Options o = by_hand(profile);
        o.bench.setup = sim::Bench::kFree;
        sim::World w(o);
        Host h(w);
        REQUIRE(activate_by_hand(h));
        tell(h, [](link::SlotCommand& c, double) { c.torque = 2.0F; });
        h.run(0.05);
        w.drive(w.slots()[0].node).truth().unknown_command = 0x80;
        h.stream = nullptr;
        REQUIRE(h.request(end) == Result::kOk);
        REQUIRE(h.run_until([&] { return h.state() == State::kOff; }, 1.5));
        const double begun = w.now();
        h.hello();
        // 0.1 s to confirm, then the relays of the stop circuit. The drive goes on until the capacitors are empty.
        CHECK(h.run_until([&] { return !w.contactor(); }, 0.2));
        CHECK(w.now() - begun > 0.1);
        h.run(1.0);
        CHECK(std::fabs(w.drive(w.slots()[0].node).last_torque()) < 0.01);
        CHECK(h.state() == State::kFault);
        CHECK(h.status.faults == fault::kDriveNotLimp);
        CHECK(h.saw(Event::kFaultSet, 18.0F));
        CHECK_FALSE(w.contactor());
      }
    }
  }

  TEST_CASE("a drive that has lost its power, or comes back with it, owes no confirmation") {
    for (const char* profile : {"bench", "leg"}) {
      CAPTURE(profile);
      sim::World w(options(profile, 7));
      Host h(w);
      REQUIRE(h.activate());
      const int node = w.slots()[0].node;
      w.command("supply off");
      h.run(3.0);
      h.request(Action::kClear);
      w.command("supply on");
      REQUIRE(h.run_until([&] { return h.has_power() && h.all_online(); }, 4.0));
      h.run(0.5);
      w.command("unplug " + std::to_string(node));
      h.run(1.0);
      w.command("plug " + std::to_string(node));
      h.run(1.5);
      CHECK_FALSE(h.has_fault(fault::kDriveNotLimp));
      CHECK(h.state() == State::kOff);
    }
  }

  TEST_CASE("a drive whose power fails again right after it has started is not blamed") {
    for (const char* profile : {"bench", "leg"}) {
      for (int spoke = 2; spoke <= 90; spoke += 4) {  // ms. A loose plug, or a supply that is switched off again
        CAPTURE(profile);
        CAPTURE(spoke);
        sim::World w(options(profile, 7));
        Host h(w);
        REQUIRE(h.activate());
        REQUIRE(h.request(Action::kLimp) == Result::kOk);
        const std::string node = std::to_string(w.slots()[0].node);
        w.command("unplug " + node);
        h.run(1.0);
        w.command("plug " + node);
        REQUIRE(h.run_until([&] { return w.drive(w.slots()[0].node).powered(); }, 1.0));
        h.run(0.001 * spoke);
        w.command("unplug " + node);
        h.run(0.5);
        CHECK_FALSE(h.has_fault(fault::kDriveNotLimp));
        CHECK(h.state() == State::kOff);
      }
    }
  }

  // Whoever chooses another profile, or passes a raw command on, silences this board. A drive that still has an order
  // would go on with it until its own timeout, and for ever if that does not work.
  TEST_CASE("LIMP and something else in one packet: every drive is told to let go") {
    for (const char* profile : {"bench", "leg"}) {
      for (const int then : {0, 1, 2}) {  // no profile, another one, a raw question
        for (const bool timeout_works : {true, false}) {
          CAPTURE(profile);
          CAPTURE(then);
          CAPTURE(timeout_works);
          sim::World w(options(profile, 7));
          Host h(w);
          REQUIRE(h.activate());
          tell(h, [](link::SlotCommand& c, double) { c.torque = 2.0F; });
          h.run(0.05);
          for (const config::Slot& s : w.slots()) w.drive(s.node).truth().timeout_works = timeout_works;
          h.stream = nullptr;
          std::vector<uint8_t> both;
          add(both, ask(Action::kLimp), 900);
          const uint8_t other = then == 0 ? 0 : is_bench(profile) ? 2 : 1;
          const uint8_t node = w.slots()[0].node;
          if (then < 2) add(both, link::SelectProfile{config::kConfigHash, other, 0, {}}, 901);
          else add(both, link::DriveAccess{0, node, {}, {0x9A}}, 901);
          w.from_host(both.data(), both.size());
          h.run(0.006);
          CHECK(biggest_torque(w) < 0.01);
          for (const config::Slot& s : w.slots()) CHECK((!w.drive(s.node).powered() || w.drive(s.node).limp()));
          if (then < 2) {
            CHECK(h.answer_to(901) == Result::kWrongState);
            CHECK(h.ack.detail != 0);
            h.run(0.02);
            CHECK(h.select(other) == Result::kOk);  // ask again: they are limp now
          } else {
            CHECK(h.run_until([&] { return h.replies > 0; }, 0.2));  // this one waits by itself
            CHECK(static_cast<Result>(h.reply.result) == Result::kOk);
          }
        }
      }
    }
  }

  // --- what the computer asks for ---

  // In SPEED and POSITION the torque is a limit. A negative one once meant "no limit" to the drive.
  TEST_CASE("a torque limit below zero is nonsense, not freedom") {
    for (const Mode mode : {Mode::kSpeed, Mode::kPosition}) {
      for (const float torque : {-0.001F, -2.0F, -1000.0F}) {
        CAPTURE(static_cast<int>(mode));
        CAPTURE(torque);
        sim::Options o = options("bench", 7);
        o.bench.setup = sim::Bench::kArm;
        sim::World w(o);
        Host h(w);
        REQUIRE(h.power_up());
        REQUIRE(h.calibrate(w.true_calibration(0)) == Result::kOk);
        h.run(0.01);
        h.hold(20.0F, 0.3F);
        REQUIRE(h.request(Action::kArm) == Result::kOk);
        REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 2.0));
        const float here = h.status.slots[0].position;
        const auto order = [=](float limit) {
          return link::SlotCommand{here + 1.0F, 1.0F, limit, 0.0F, 0.0F, static_cast<uint8_t>(mode), {}};
        };
        tell(h, [=](link::SlotCommand& c, double) { c = order(2.0F); });
        h.run(1.0);
        CHECK(h.state() == State::kActive);
        CHECK(biggest_torque(w) == doctest::Approx(2.0).epsilon(0.1));
        tell(h, [=](link::SlotCommand& c, double) { c = order(torque); });
        double most = 0.0;
        for (int i = 0; i < 100; ++i) {
          h.cycle();
          most = std::max(most, biggest_torque(w));
        }
        CHECK(h.state() == State::kSitting);
        CHECK(h.has_fault(fault::kBadCommand));
        CHECK(most < 2.5);
      }
    }
  }

  // Whoever has just armed a drive may still have a hand on it, or a sign wrong.
  TEST_CASE("the first command after ARM must be quiet") {
    const float torque = config::kBringupTorque;
    const float speed = config::kBringupSpeed;
    const auto mode = [](Mode m) { return static_cast<uint8_t>(m); };
    struct Row {
      const char* what;
      link::SlotCommand command;  // its place counts from the joint
      bool good;
    };
    const Row rows[] = {
        {"nothing", {0.0F, 0.0F, 0.0F, 0.0F, 0.0F, mode(Mode::kIdle), {}}, true},
        {"torque", {0.0F, 0.0F, torque, 0.0F, 0.0F, mode(Mode::kTorque), {}}, true},
        {"torque the other way", {0.0F, 0.0F, -torque, 0.0F, 0.0F, mode(Mode::kTorque), {}}, true},
        {"too much torque", {0.0F, 0.0F, 1.05F * torque, 0.0F, 0.0F, mode(Mode::kTorque), {}}, false},
        {"too much torque the other way", {0.0F, 0.0F, -1.05F * torque, 0.0F, 0.0F, mode(Mode::kTorque), {}}, false},
        {"spring", {0.14F, speed, torque, 20.0F, 1.0F, mode(Mode::kImpedance), {}}, true},
        {"spring far away", {0.16F, 0.0F, 0.0F, 20.0F, 1.0F, mode(Mode::kImpedance), {}}, false},
        {"no spring, so the place means nothing", {3.0F, 0.0F, 0.0F, 0.0F, 1.0F, mode(Mode::kImpedance), {}}, true},
        {"spring that moves fast", {0.0F, 1.05F * speed, 0.0F, 20.0F, 1.0F, mode(Mode::kImpedance), {}}, false},
        {"spring with a push", {0.0F, 0.0F, 1.05F * torque, 20.0F, 1.0F, mode(Mode::kImpedance), {}}, false},
        {"speed", {0.0F, speed, torque, 0.0F, 0.0F, mode(Mode::kSpeed), {}}, true},
        {"too fast", {0.0F, -1.05F * speed, torque, 0.0F, 0.0F, mode(Mode::kSpeed), {}}, false},
        {"speed with too much torque", {0.0F, speed, 1.05F * torque, 0.0F, 0.0F, mode(Mode::kSpeed), {}}, false},
        {"speed with all the torque there is", {0.0F, speed, 0.0F, 0.0F, 0.0F, mode(Mode::kSpeed), {}}, false},
        {"position", {-0.14F, speed, torque, 0.0F, 0.0F, mode(Mode::kPosition), {}}, true},
        {"position far away", {-0.16F, speed, torque, 0.0F, 0.0F, mode(Mode::kPosition), {}}, false},
        {"position, too fast", {0.0F, 1.05F * speed, torque, 0.0F, 0.0F, mode(Mode::kPosition), {}}, false},
        {"position with all the torque there is", {0.0F, speed, 0.0F, 0.0F, 0.0F, mode(Mode::kPosition), {}}, false},
    };
    for (const Row& row : rows) {
      CAPTURE(row.what);
      sim::Options o = options("bench", 7);
      o.bench.setup = sim::Bench::kFree;
      sim::World w(o);
      Host h(w);
      REQUIRE(h.power_up());
      REQUIRE(h.calibrate(w.true_calibration(0)) == Result::kOk);  // else 0 stands for the bring-up torque
      h.run(0.01);
      const float here = h.status.slots[0].position;
      h.stream = [&](link::Command& c, double) {
        c.slots[0] = row.command;
        c.slots[0].position += here;
      };
      REQUIRE(h.request(Action::kArm) == Result::kOk);
      double fastest = 0.0;
      CHECK(h.run_until([&] {
        fastest = std::max(fastest, std::fabs(w.plant().axes[0].speed));
        return h.state() != State::kOff && h.state() != State::kArming;
      }));
      CHECK(h.state() == (row.good ? State::kActive : State::kSitting));
      CHECK(h.has_fault(fault::kBadCommand) == !row.good);
      CHECK(h.saw(Event::kCommandRejected, 0.0F) == !row.good);
      h.run(row.good ? 0.0 : 1.5);
      CHECK((row.good || std::fabs(w.plant().axes[0].speed) < 0.2));
      CHECK(fastest < 0.4);
    }
  }

  // A frame 0x80 can get lost, and the motor would go on until the board asks this drive the next question.
  TEST_CASE("the first orders to let go get lost: the next ones follow at once") {
    for (const Action end : {Action::kLimp, Action::kSit}) {
      for (const double lost : {0.001, 0.005, 0.017}) {  // s: one order, three, nine
        CAPTURE(static_cast<int>(end));
        CAPTURE(lost);
        sim::World w(options("leg", 7));
        Host h(w);
        REQUIRE(h.activate());
        w.drive(8).truth().unknown_command = 0x80;
        REQUIRE(h.request(end) == Result::kOk);
        REQUIRE(h.run_until([&] { return h.state() == State::kOff; }, 1.5));
        h.run(lost);
        CHECK_FALSE(w.drive(8).limp());
        w.drive(8).truth().unknown_command = -1;
        h.run(0.004);
        CHECK(w.drive(8).limp());
        h.run(0.5);
        CHECK(h.status.faults == 0);
      }
    }
  }

  // --- a joint that cannot get where it is sent ---

  // The zeroing pin holds one joint of the leg, and a program asks it to go away from there.
  TEST_CASE("a joint that does not follow makes the leg sit down") {
    struct Row {
      const char* what;
      float way;  // rad
      float kp;
      bool complete;
      bool fault;
    };
    const Row rows[] = {
        {"with all its torque", 0.30F, 150.0F, true, true},
        {"with 15 N·m, more than half of its limit", 0.25F, 60.0F, true, true},
        {"with 5 N·m: a soft spring stands far from its target", 0.25F, 20.0F, true, false},
        {"hardly away from its target", 0.8F * config::kBlockedAngle, 150.0F, true, false},
        {"under the bring-up limits, where a hand may hold it", 0.30F, 150.0F, false, false},
    };
    for (const Row& row : rows) {
      CAPTURE(row.what);
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      if (!row.complete) {
        link::Calibration c = w.true_calibration(1);
        c.flags = static_cast<uint8_t>(c.flags & ~flag::kMotionConfirmed);
        CHECK(h.calibrate(c) == Result::kOk);
      }
      w.command("pin rl_pitch in");
      h.run(0.3);
      REQUIRE(h.activate());
      tell(h, [&](link::SlotCommand& c, double) { c = spring(row.way, row.kp, 3.0F); }, 1);
      h.run(config::kBlockedTime - 0.02);
      CHECK(h.state() == State::kActive);
      h.run(0.2);
      CHECK(h.state() == (row.fault ? State::kSitting : State::kActive));
      CHECK(h.status.faults == (row.fault ? fault::kJointBlocked : 0U));
      CHECK(h.saw(Event::kFaultSet, 19.0F) == row.fault);
    }
  }

  TEST_CASE("with the zero of another drive a joint does not press into its stop for long") {
    for (const float shift : {0.4F, -0.4F}) {
      CAPTURE(shift);
      sim::World w(options("leg", 3));
      Host h(w);
      REQUIRE(h.power_up());
      link::Calibration c = w.true_calibration(1);
      c.drive_zero += static_cast<float>(c.direction) * shift;  // the board takes the joint for `shift` less than it is
      CHECK(h.calibrate(c) == Result::kOk);
      h.run(0.1);
      REQUIRE(h.activate());
      tell(
          h,
          [&](link::SlotCommand& m, double t) {
            m = spring(std::copysign(std::min(0.6F * static_cast<float>(t), 0.5F), shift), 150.0F, 5.0F);
          },
          1);
      const sim::Axis& joint = w.plant().axes[1];
      const double stop = std::copysign(w.slots()[1].stop.high, shift);
      REQUIRE(h.run_until([&] { return std::fabs(joint.angle) > std::fabs(stop); }, 3.0));
      const double met = w.now();
      REQUIRE(h.run_until([&] { return h.state() == State::kSitting; }, 1.5));
      CHECK(h.status.faults == fault::kJointBlocked);
      CHECK(w.now() - met < 1.0);
    }
  }

  // The motions of ros2_ws/src/trike_bench: paths of the leg, and a foot that presses on its plate with soft springs.
  // The motor gives all it may for a whole second, and the joint gets there.
  TEST_CASE("a joint that comes nearer slowly is not blocked") {
    sim::World w(options("leg", 7));
    Host h(w);
    REQUIRE(h.activate());
    const float from = -0.4F, to = 0.4F;
    tell(h, [=](link::SlotCommand& c, double) { c = spring(from, 150.0F, 3.0F); }, 1);
    h.run(1.0);
    REQUIRE(w.plant().axes[1].angle == about(from, 0.1));
    w.plant().axes[1].friction = 0.75 * w.slots()[1].torque_limit;
    w.plant().axes[1].damping = 8.0;
    tell(h, [=](link::SlotCommand& c, double) { c = spring(to, 300.0F, 3.0F); }, 1);
    double hard = 0.0;
    for (const double end = w.now() + 2.0; w.now() < end; h.cycle()) {
      if (std::fabs(w.drive(8).last_torque()) > config::kBlockedTorque * w.slots()[1].torque_limit) hard += 0.002;
    }
    CHECK(hard > 2.0 * config::kBlockedTime);
    CHECK(h.state() == State::kActive);
    CHECK(w.plant().axes[1].angle > to - config::kBlockedAngle);
  }

  TEST_CASE("a leg at its work is no joint that does not follow") {
    for (const float kp : {config::kStandKp, config::kWalkKp}) {
      CAPTURE(kp);
      sim::World w(options("leg", 4));
      Host h(w);
      REQUIRE(h.activate());
      h.stream = [&](link::Command& c, double t) { swing(c, w.slots(), t, kp); };
      h.restart_stream();
      h.run(8.0);
      CHECK(h.state() == State::kActive);
      CHECK(h.status.faults == 0);
    }

    sim::World w(options("leg", 5));
    Host h(w);
    REQUIRE(h.activate());
    const auto height = [&](std::size_t bent, double by) {
      double q[3];
      for (std::size_t i = 0; i < 3; ++i) q[i] = w.plant().axes[i].angle + (i == bent ? by : 0.0);
      return sim::points_of(config::kLegs[static_cast<std::size_t>(w.slots()[0].leg)], q[0], q[1], q[2]).ankle[2];
    };
    w.command("plate " + std::to_string(height(3, 0.0) - 0.04));
    float way[3];
    for (std::size_t i = 0; i < 3; ++i) way[i] = static_cast<float>((height(i, 1e-4) - height(i, -1e-4)) / 2e-4);
    const link::Status here = h.status;
    h.stream = [&](link::Command& c, double t) {
      const float push = static_cast<float>(91.0 * std::clamp(t, 0.0, 1.0));  // N, a hind foot in a trot
      for (std::size_t i = 0; i < 3; ++i) c.slots[i] = spring(here.slots[i].position, 50.0F, 5.0F, -push * way[i]);
    };
    h.restart_stream();
    h.run(3.0);
    CHECK(w.plant().load_cell_force() > 60.0);
    CHECK(h.state() == State::kActive);
    CHECK(h.status.faults == 0);
  }

  // All twelve joints in a trot, with stiff springs and with the soft ones of a trained walk.
  TEST_CASE("a walk is no joint that does not follow") {
    for (const float kp : {40.0F, config::kStandKp, config::kWalkKp}) {
      for (const float steps : {1.0F, 2.0F}) {  // per second
        CAPTURE(kp);
        CAPTURE(steps);
        sim::World w(options("robot", 6));
        Host h(w);
        REQUIRE(h.activate());
        h.stream = [&](link::Command& c, double t) {
          for (std::size_t i = 0; i < 12; ++i) {
            const std::size_t leg = i / 3;
            const float phase = 6.2832F * steps * static_cast<float>(t) + (leg == 0 || leg == 3 ? 0.0F : 3.1416F);
            const float grown = std::min(static_cast<float>(t), 1.0F);
            const float swing[] = {0.03F, 0.30F * std::sin(phase), -0.25F - 0.25F * std::cos(phase)};
            c.slots[i] = spring(grown * swing[i % 3], kp, 3.0F);
          }
        };
        h.restart_stream();
        h.run(5.0);
        CHECK(h.state() == State::kActive);
        CHECK(h.status.faults == 0);
      }
    }
  }

  // --- the wrong drive ---

  TEST_CASE("two motors with the same CAN ID") {
    for (const bool together : {true, false}) {
      CAPTURE(together);
      sim::Options o = options("bench", 5);
      if (!together) o.missing = {2};
      sim::World w(o);
      w.drive(2).set_node(1);  // as it comes out of its box
      Host h(w);
      REQUIRE(h.select(1) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.has_power() && (h.status.slots[0].flags & flag::kModelMatches) != 0; }, 4.0));
      h.run(0.5);
      CHECK(count(h, Event::kSameId) == (together ? 1 : 0));
      CHECK(h.saw(Event::kSameId, 1.0F) == together);
      h.hold(10.0F, 0.3F);
      CHECK(h.request(Action::kArm) == (together ? Result::kNotReady : Result::kOk));
      if (together) {
        CHECK((h.ack.detail & fault::kWrongDrive) != 0);
        h.run(0.1);
        CHECK(count(h, Event::kSameId) == 2);  // told again, for perhaps nobody listened the first time
      }
    }
  }

  // A disturbance at the very end of a frame makes a CAN chip send it again, although it has arrived.
  TEST_CASE("an answer that comes twice now and then is no second motor") {
    sim::World w(options("bench", 5));
    int answers = 0;
    w.on_drive_frame = [&](std::size_t bus, const trike::CanFrame& f, double) {
      if (f.id != config::kCanReply + 1 || f.data[0] != 0x9A || ++answers % 2 == 0) return;
      w.controller().on_can(static_cast<uint8_t>(bus), f, w.now_us());
    };
    Host h(w);
    REQUIRE(h.power_up());
    h.run(2.0);
    CHECK(answers > 10);
    CHECK(count(h, Event::kSameId) == 0);
    h.hold(10.0F, 0.3F);
    CHECK(h.request(Action::kArm) == Result::kOk);
  }

  // On the rig the name decides how much torque an amp is. An X6 taken for an X4 would give a sixth more than ordered.
  TEST_CASE("a name counts only as the answer to our own question") {
    for (const bool swapped : {false, true}) {
      for (int cycles = 0; cycles < 4; ++cycles) {  // which of the two the board asks first
        CAPTURE(swapped);
        CAPTURE(cycles);
        sim::Options o = options("bench", 5);
        o.bench.setup = sim::Bench::kFree;
        o.dut = swapped ? "x6" : "x4";
        o.load = swapped ? "x4" : "x6";
        sim::World w(o);
        w.drive(2).truth().torque_per_amp = w.drive(2).type().data.torque_per_amp_rms;
        w.on_drive_frame = [&](std::size_t bus, const trike::CanFrame& f, double) {
          if (f.id != config::kCanReply + 1 || f.data[0] != 0xB5) return;
          w.controller().on_can(static_cast<uint8_t>(bus), {config::kCanReply + 2, f.data}, w.now_us());
        };
        Host h(w);
        h.run(cycles * 0.002);
        REQUIRE(h.activate());
        const auto turn = [](link::SlotCommand& c, double) {
          c = {};
          c.mode = static_cast<uint8_t>(Mode::kTorque);
          c.torque = 2.5F;
        };
        tell(h, turn, 1);
        double most = 0.0;
        for (const double end = w.now() + 0.1; w.now() < end; h.cycle()) {
          most = std::max(most, std::fabs(w.drive(2).last_torque()));
        }
        CHECK(h.state() == State::kActive);
        CHECK(most == about(2.5, 0.02));
      }
    }
  }
}
