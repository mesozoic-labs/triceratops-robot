// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Servos out of the box: number 1, 57,600 bits per second.
#include <string>

#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Action;
using link::Event;
using link::Result;
using link::State;

namespace {

// All servos as they come from the maker, none plugged in.
struct Workshop : Bench {
  explicit Workshop(uint32_t seed = usual_seed()) : Bench(seed) {
    for (std::size_t i = 0; i < kJoints; ++i) {
      const float angle = servos[i].angle;
      servos[i] = Servo(kModels[kJoint[i].model].number, 1, 57600);
      servos[i].angle = angle;
      servos[i].dead = true;
    }
    live(1.0F);
  }
};

}  // namespace

TEST_SUITE("new servos") {
  TEST_CASE("eight new servos, one after the other, with the button and without a computer") {
    Workshop b;
    SUBCASE("clean wires") {}
    SUBCASE("wires that crackle") { b.crackles = true; }
    b.senses.button = true;
    b.live(2.5F);
    b.senses.button = false;
    b.live(0.5F);
    REQUIRE(b.head().state() == State::kNumbering);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(b.line(0) == kJoint[i].label);
      CHECK(b.line(2) == "PLUG IN");
      b.servos[i].dead = false;
      b.start();
      for (int k = 0; k < 100 && b.line(2) != "DONE"; ++k) b.live(0.1F);
      REQUIRE(b.line(2) == "DONE");
      CHECK(b.servos[i].id() == kJoint[i].servo);
      CHECK(b.servos[i].baud() == 1000000);
      CHECK(b.servos[i].get(65, 1) == 1);  // its lamp is lit
      b.stop();
      b.live(0.5F);
    }
    CHECK(b.torque_ever() == 0);
    CHECK(b.head().state() == State::kOff);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
  }

  TEST_CASE("a new servo never moves, wherever it is plugged in") {
    Bench b;
    b.servos.emplace_back(1200, uint8_t{1}, 1000000U);
    b.chain_of.push_back(Chain::k5V);
    b.live(1.0F);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    b.live(5.0F);
    CHECK(b.servos.back().torque_switched_on == 0);
    CHECK((b.head().warnings() & link::warning::kNewServo) != 0);
  }

  TEST_CASE("the wrong type and two at once are refused") {
    Workshop b;
    REQUIRE(b.ask(Action::kNumberServos, kJaw) == Result::kOk);
    CHECK(b.told(Event::kServoWanted, static_cast<int>(kJaw)));
    std::size_t other = kRoll;  // any that is not of the jaw's type
    while (kJoint[other].model == kJoint[kJaw].model) ++other;
    b.servos[other].dead = false;
    b.start();
    b.live(4.0F);
    CHECK(b.servos[other].id() == 1);
    CHECK(b.line(2) == "WRONG TYPE");
    b.stop();
    b.live(0.5F);
    b.servos[other].dead = true;
    b.servos[kJaw].dead = b.servos[kLeftLid].dead = false;
    b.start();
    b.live(4.0F);
    CHECK(b.servos[kJaw].id() == 1);
    CHECK(b.servos[kLeftLid].id() == 1);
    CHECK(b.line(2) == "MORE THAN");
    CHECK(b.torque_ever() == 0);
  }

  TEST_CASE("servos that have their number already may be plugged in too, and are left alone") {
    Bench b;
    b.servos[kRightLid] = Servo(kModels[kJoint[kRightLid].model].number, 1, 57600);
    b.live(1.0F);
    REQUIRE(b.ask(Action::kNumberServos, kRightLid) == Result::kOk);
    b.start();
    for (int k = 0; k < 100 && !b.told(Event::kServoNumbered); ++k) b.live(0.1F);
    CHECK(b.servos[kRightLid].id() == kJoint[kRightLid].servo);
    for (std::size_t i = 0; i < kJoints; ++i) CHECK(b.servos[i].id() == kJoint[i].servo);
    CHECK(b.torque_ever() == 0);
  }

  TEST_CASE("a used servo with another number and speed") {
    Workshop b;
    b.servos[kJaw] = Servo(1200, 40, 115200);
    REQUIRE(b.ask(Action::kNumberServos, kJaw) == Result::kOk);
    b.start();
    for (int k = 0; k < 300 && !b.told(Event::kServoNumbered); ++k) b.live(0.1F);
    CHECK(b.servos[kJaw].id() == kJoint[kJaw].servo);
  }

  TEST_CASE("servos from an old stock, with an early program inside, get their numbers and work") {
    Workshop b;
    for (Servo& s : b.servos) s.old = true;
    REQUIRE(b.ask(Action::kNumberServos, 0) == Result::kOk);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      b.servos[i].dead = false;
      b.start();
      for (int k = 0; k < 100 && b.line(2) != "DONE"; ++k) b.live(0.1F);
      REQUIRE(b.line(2) == "DONE");
      b.stop();
      b.live(0.5F);
    }
    b.start();
    CHECK(b.wait_for(State::kLiving, 25.0F));
  }

  // Numbers are given without torque. But a servo that did not let go, or a used one that turns as soon as it gets
  // power, must not get it back because a program asks for numbers
  TEST_CASE("giving numbers is no way around START") {
    link::Request limp{}, numbers{};
    limp.action = static_cast<uint8_t>(Action::kLimp);
    numbers.action = static_cast<uint8_t>(Action::kNumberServos);
    numbers.argument = kJaw;
    for (const bool stand : {true, false}) {
      CAPTURE(stand);
      Bench b;
      b.senses.on_stand = stand;
      if (stand) b.wake_on_stand();
      else b.wake_for_computer();
      const int before = b.torque_ever();
      b.say(limp);
      b.say(numbers);
      float off = 0.0F;
      for (bool on = false; !on && off < 3.0F;) {
        b.live(0.01F, [&] { on = b.servos[kPitch].powered() || b.servos[kJaw].powered(); });
        if (!on) off += 0.01F;
      }
      REQUIRE(b.head().state() == State::kNumbering);
      CHECK(b.line(0) == kJoint[kJaw].label);
      if (stand) {
        CHECK(off >= 2.99F);
        CHECK(b.line(2) == "PRESS STOP");
        b.start();  // START alone does not help
        b.live(1.0F);
        CHECK_FALSE(b.servos[kJaw].powered());
        b.stop();
        b.live(0.5F);
        CHECK(b.line(2) == "PLUG IN");
        b.start();
      } else {
        CHECK(off >= 0.29F);
        CHECK(off < 0.8F);
      }
      b.live(4.0F);
      CHECK(b.servos[kJaw].powered());
      CHECK(b.line(2) == "DONE");
      CHECK(b.line(3) == (stand ? "PRESS STOP" : "HOLD SET"));  // the robot has no such button
      CHECK(b.torque_ever() == before);
    }
  }

  TEST_CASE("two servos that were mixed up get each other's number, whatever happens on the way") {
    const std::array<std::array<std::size_t, 2>, 4> pairs{
        {{kLeftLid, kRightLid}, {kLeftBrow, kRightBrow}, {kYaw, kRoll}, {kJaw, kRightBrow}}};
    enum class Way { kPlain, kCrackles, kStop, kRestart, kUsed };
    for (const auto& [one, other] : pairs) {
      for (const Way way : {Way::kPlain, Way::kCrackles, Way::kStop, Way::kRestart, Way::kUsed}) {
        CAPTURE(kJoint[one].name);
        CAPTURE(kJoint[other].name);
        CAPTURE(static_cast<int>(way));
        if (kJoint[one].model != kJoint[other].model) continue;  // cad/head/drive.yaml may name others
        Bench b;
        b.crackles = way == Way::kCrackles;
        b.servos[one].put(7, 1, kJoint[other].servo);
        b.servos[other].put(7, 1, kJoint[one].servo);
        b.live(1.0F);
        if (way == Way::kUsed) {  // START was pressed. With mixed lids that is a fault, with mixed brows it just lives
          b.start();
          for (int k = 0; k < 400 && b.head().state() != State::kLiving && b.head().state() != State::kFault; ++k) {
            b.live(0.1F);
          }
          b.live(1.0F);
          REQUIRE(b.ask(b.head().state() == State::kFault ? Action::kClear : Action::kLimp) == Result::kOk);
        }
        const int before = b.torque_ever();
        const auto pair = static_cast<uint16_t>(1U << one | 1U << other);
        REQUIRE(b.ask(Action::kSwapServos, pair) == Result::kOk);
        CHECK(b.line(0) == kJoint[one].label);
        CHECK(b.line(1) == kJoint[other].label);
        CHECK(b.line(3) == (way == Way::kUsed ? "" : "THEN START"));
        b.stop();
        b.live(0.5F);
        b.start();
        const auto numbers = [&] { return std::array<int, 2>{b.servos[one].id(), b.servos[other].id()}; };
        const std::array<int, 2> mixed = numbers(), right{kJoint[one].servo, kJoint[other].servo};
        if (way == Way::kStop || way == Way::kRestart) {
          for (int k = 0; k < 300 && numbers() == mixed; ++k) b.live(0.01F);
          REQUIRE(numbers() != right);  // caught in the middle
          b.stop();
          b.live(0.5F);
          if (way == Way::kRestart) {
            b.boot();
            b.live(0.5F);
            b.hello();
            const std::size_t missing = numbers()[0] == right[1] || numbers()[1] == right[1] ? one : other;
            REQUIRE(b.ask(Action::kNumberServos, static_cast<uint16_t>(missing)) == Result::kOk);
          }
          b.start();
        }
        for (int k = 0; k < 300 && b.line(2) != "DONE"; ++k) b.live(0.1F);
        CHECK(b.line(2) == "DONE");
        if (way == Way::kRestart) {  // the one that stood aside has a number again, and all of them differ
          CHECK(numbers()[0] != numbers()[1]);
          for (const int number : numbers()) CHECK((number == right[0] || number == right[1]));
          continue;
        }
        CHECK(numbers() == right);
        CHECK(b.torque_ever() == before);
        b.stop();
        b.live(0.5F);
        CHECK(b.head().state() == State::kOff);
        b.start();
        REQUIRE(b.wait_for(State::kLiving, 30.0F));
        for (std::size_t i = 0; i < kJoints; ++i) CHECK(b.error(i) < 2.0F);
      }
    }
  }

  TEST_CASE(
      "the power goes while two servos swap: as soon as one has another number, both joints' old stops are gone") {
    if (kJoint[kJaw].model != kJoint[kRightBrow].model) return;
    const auto pair = static_cast<uint16_t>(1U << kJaw | 1U << kRightBrow);
    for (int steps = 1; steps <= 3; ++steps) {
      CAPTURE(steps);
      Bench b;
      b.servos[kJaw].put(7, 1, kJoint[kRightBrow].servo);
      b.servos[kRightBrow].put(7, 1, kJoint[kJaw].servo);
      b.wake_on_stand();  // so it has learned the stops of the jaw with the brow
      b.stop();
      b.live(1.0F);
      REQUIRE(b.head().joints().remembered(kJaw));
      REQUIRE(b.ask(Action::kSwapServos, pair) == Result::kOk);
      b.start();
      const auto numbers = [&] { return std::array<int, 2>{b.servos[kJaw].id(), b.servos[kRightBrow].id()}; };
      std::array<int, 2> before = numbers();
      int changed = 0;
      for (int k = 0; k < 3000 && changed < steps; ++k) {
        b.live(0.01F);
        if (numbers() != before) before = numbers(), ++changed;
      }
      REQUIRE(changed == steps);
      b.boot();  // somebody has pulled the supply
      CHECK_FALSE(b.head().joints().remembered(kJaw));
      CHECK_FALSE(b.head().joints().remembered(kRightBrow));
      CHECK(b.head().joints().remembered(kLeftBrow));
    }
  }

  TEST_CASE("only two joints with the same type of servo can swap, and only if both are there") {
    Bench b;
    b.live(1.0F);
    b.hello();
    for (const unsigned wrong : {0U, 1U << kJaw, 1U << kJaw | 1U << kLeftLid, 1U << kPitch | 1U << kYaw,
                                 1U << kLeftBrow | 1U << kRightBrow | 1U << kJaw, 1U << 8U, 1U << 9U | 1U << 10U}) {
      CAPTURE(wrong);
      CHECK(b.ask(Action::kSwapServos, static_cast<uint16_t>(wrong)) == Result::kBadArgument);
    }
    const auto lids = static_cast<uint16_t>(1U << kLeftLid | 1U << kRightLid);
    b.servos[kRightLid].dead = true;
    REQUIRE(b.ask(Action::kSwapServos, lids) == Result::kOk);
    b.start();
    b.live(2.0F);
    CHECK(b.line(2) == "NO SERVO");
    CHECK(b.servos[kLeftLid].id() == kJoint[kLeftLid].servo);
    b.servos[kRightLid].dead = false;
    b.servos.emplace_back(kModels[kJoint[kJaw].model].number, uint8_t{100}, 1000000U);  // where they would meet
    b.chain_of.push_back(Chain::k5V);
    b.live(5.0F);
    CHECK(b.line(2) == "MORE THAN");
    CHECK(b.servos[kLeftLid].id() == kJoint[kLeftLid].servo);
    CHECK(b.servos[kRightLid].id() == kJoint[kRightLid].servo);
    b.senses.button = true;  // a short press does nothing here, a long one ends it
    b.live(0.3F);
    b.senses.button = false;
    b.live(0.1F);
    CHECK(b.head().state() == State::kNumbering);
    b.senses.button = true;
    b.live(2.5F);
    b.senses.button = false;
    CHECK(b.head().state() == State::kOff);
    b.stop();
    b.live(0.5F);
    b.servos.pop_back();
    b.chain_of.pop_back();
    b.wake_on_stand();
    CHECK(b.ask(Action::kSwapServos, lids) == Result::kWrongState);
  }

  TEST_CASE("a spare part has its horn elsewhere: the head visits both stops of this joint again") {
    Bench b;
    b.wake_on_stand();
    b.live(1.0F);
    b.stop();  // now it knows where all stops are, and has written it down
    b.live(1.0F);
    REQUIRE(b.ask(Action::kNumberServos, static_cast<uint16_t>(kJaw)) == Result::kOk);
    b.servos[kJaw] = Servo(kModels[kJoint[kJaw].model].number, 1, 57600);
    b.joints[kJaw].middle += 2.0F;  // so near to the old place that nobody would notice
    b.start();
    b.live(4.0F);
    REQUIRE(b.line(2) == "DONE");
    b.boot();  // the supply is pulled at this moment
    for (std::size_t i = 0; i < kJoints; ++i) CHECK(b.head().joints().remembered(i) == (i != kJaw));
    b.stop();
    b.live(1.0F);
    b.wake_on_stand();
    CHECK(b.error(kJaw) < 1.0F);
    CHECK(b.head().joints().travel(kJaw) > 0.0F);
  }

  TEST_CASE("a short press skips, a long one ends it") {
    Workshop b;
    REQUIRE(b.ask(Action::kNumberServos, 0) == Result::kOk);
    b.senses.button = true;
    b.live(0.3F);
    b.senses.button = false;
    b.live(0.3F);
    CHECK(b.line(0) == kJoint[1].label);
    b.senses.button = true;
    b.live(2.5F);
    b.senses.button = false;
    b.live(0.3F);
    CHECK(b.head().state() == State::kOff);
  }

  TEST_CASE("a fault does not keep a builder from giving numbers, but only when the power is really off") {
    for (const bool stuck : {false, true}) {
      CAPTURE(stuck);
      Bench b;
      b.servos[kJaw] = Servo(kModels[kJoint[kJaw].model].number, 1, 57600);  // a spare part that nobody has set up
      b.live(1.0F);
      b.start();
      REQUIRE(b.wait_for(State::kFault, 6.0F));
      CHECK(b.head().faults() == link::fault::kServoMissing);
      b.switch_stuck = stuck;
      b.live(2.0F);
      b.senses.button = true;
      b.live(2.5F);
      b.senses.button = false;
      b.live(0.1F);
      if (stuck) {
        CHECK(b.head().state() == State::kFault);
        continue;
      }
      REQUIRE(b.head().state() == State::kNumbering);
      CHECK(b.head().faults() == 0);
      CHECK(b.line(2) == "PRESS STOP");
      b.stop();
      b.live(0.5F);
      for (std::size_t i = 0; i < kJaw; ++i) {
        b.senses.button = true;
        b.live(0.3F);
        b.senses.button = false;
        b.live(0.3F);
      }
      CHECK(b.line(0) == kJoint[kJaw].label);
      b.start();
      b.live(4.0F);
      CHECK(b.line(2) == "DONE");
      CHECK(b.servos[kJaw].id() == kJoint[kJaw].servo);
    }
  }

  TEST_CASE("numbers cannot be given while the head is awake") {
    Bench b;
    b.wake_on_stand();
    CHECK(b.ask(Action::kNumberServos) == Result::kWrongState);
    b.senses.button = true;
    b.live(3.0F);
    CHECK(b.head().state() != State::kNumbering);
  }
}
