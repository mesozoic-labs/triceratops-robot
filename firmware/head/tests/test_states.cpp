// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What makes the head move, and what must not.
#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Action;
using link::Event;
using link::Result;
using link::State;

namespace {

// Runs and checks all the time that no servo is driven.
void stays_limp(Bench& b, float seconds) {
  int driven = 0;
  b.live(seconds, [&] { driven = std::max(driven, b.driven()); });
  CHECK(driven == 0);
}

link::Request request(Action action) {
  link::Request r{};
  r.action = static_cast<uint8_t>(action);
  return r;
}

// So many seconds the servos have been without power when they get it again. -1: they do not within `most`
float without_power(Bench& b, float most) {
  float off = 0.0F;
  for (float t = 0.0F; t < most; t += 0.01F) {
    b.live(0.01F);
    if (b.servos[kPitch].powered() || b.servos[kYaw].powered()) return off;
    off += 0.01F;
  }
  return -1.0F;
}

}  // namespace

TEST_SUITE("states") {
  TEST_CASE("plugged in, but nobody has pressed START: nothing moves") {
    Bench b;
    stays_limp(b, 20.0F);
    CHECK(b.torque_ever() == 0);
    CHECK(b.head().state() == State::kOff);
    CHECK(b.head().place() == link::Place::kStand);
  }

  TEST_CASE("START wakes it, with any position of the horns") {
    for (uint32_t seed = 1; seed <= 12; ++seed) {
      CAPTURE(seed);
      Bench b(seed);
      b.live(1.0F);
      b.start();
      int early = 0;
      REQUIRE(b.wait_for(State::kChecking, 1.0F));
      while (b.head().state() == State::kChecking) {
        b.live(0.01F);
        if (b.head().state() == State::kChecking) early = std::max(early, b.torque_ever());
      }
      CHECK(early == 0);  // no torque before every servo has answered and is set
      REQUIRE(b.wait_for(State::kLiving, 25.0F));
      b.live(3.0F);
      for (std::size_t i = 0; i < kJoints; ++i) {
        CAPTURE(kJoint[i].name);
        CHECK(b.error(i) < 0.6F);
        CHECK(b.joints[i].slipped == 0.0F);
        CHECK(b.servo_reports[i].travel > 0.0F);
      }
      CHECK(b.head().faults() == 0);
      CHECK(b.worst_down_plus_jaw < 31.5F);  // the hard stop with a shut mouth
      CHECK(b.worst_up_plus_tilt < 65.0F);
    }
  }

  TEST_CASE("what it has learned it keeps: the second time it is quicker") {
    Bench b;
    b.wake_on_stand();
    const float first = b.time();
    b.stop();
    b.live(1.0F);
    CHECK(b.head().state() == State::kOff);
    CHECK(b.saves == 1);
    b.boot();  // the plug is pulled for a night
    b.live(1.0F);
    const float before = b.time();
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    CHECK(b.time() - before < 0.6F * first);
    b.live(2.0F);
    b.stop();
    b.live(1.0F);
    CHECK(b.saves == 1);  // nothing new, so the memory is spared
  }

  TEST_CASE("after FORGET it learns its stops again and writes them down, although they are where they were") {
    Bench b;
    b.wake_on_stand();
    b.stop();
    b.live(1.0F);
    for (const bool restart : {false, true}) {
      CAPTURE(restart);
      REQUIRE(b.ask(Action::kForget) == Result::kOk);
      if (restart) b.boot();
      for (std::size_t i = 0; i < kJoints; ++i) CHECK_FALSE(b.head().joints().remembered(i));
      b.wake_on_stand();
      b.stop();
      b.live(1.0F);
      b.boot();
      for (std::size_t i = 0; i < kJoints; ++i) CHECK(b.head().joints().remembered(i));
      b.live(1.0F);
    }
  }

  TEST_CASE("a new program with other levers forgets the old stops") {
    Bench b;
    b.wake_on_stand();
    b.stop();
    b.live(1.0F);
    REQUIRE(b.memory.size() > 60);
    for (std::size_t i = 0; i + 4 <= b.memory.size(); ++i) {
      uint32_t word = 0;
      std::copy_n(b.memory.begin() + static_cast<long>(i), 4, reinterpret_cast<uint8_t*>(&word));
      if (word == kFingerprint) b.memory[i] ^= 1;
    }
    b.boot();
    b.wake_on_stand();
    CHECK(b.servo_reports[kPitch].travel > 0.0F);  // it went to both stops again
  }

  TEST_CASE("STOP lets go at once, in every state") {
    for (float when : {0.05F, 0.3F, 0.8F, 1.5F, 3.0F, 5.0F, 8.0F, 12.0F, 20.0F}) {
      CAPTURE(when);
      Bench b;
      b.live(1.0F);
      b.start();
      b.live(when);
      b.stop();
      b.live(0.05F);
      CHECK(b.driven() == 0);
      CHECK(b.head().state() == State::kOff);
      CHECK(b.head().faults() == 0);  // STOP is no fault
      stays_limp(b, 5.0F);
      b.start();
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE("STOP and START in quick turns") {
    Bench b;
    b.live(1.0F);
    Chance chance(3);
    for (int i = 0; i < 40; ++i) {
      b.start();
      b.live(chance.between(0.01F, 2.5F));
      b.stop();
      b.live(chance.between(0.01F, 0.4F));
    }
    CHECK(b.head().faults() == 0);
    b.start();
    CHECK(b.wait_for(State::kLiving, 25.0F));
  }

  TEST_CASE("the controller starts anew while the servos have power: no motion until somebody presses START") {
    for (bool on_stand : {true, false}) {
      CAPTURE(on_stand);
      Bench b;
      b.senses.on_stand = on_stand;
      if (on_stand) b.wake_on_stand();
      else b.wake_for_computer();
      b.cause = link::ResetCause::kWatchdog;
      b.boot();
      const int before = b.torque_ever();
      stays_limp(b, 10.0F);
      CHECK(b.torque_ever() == before);
      if (!on_stand) continue;
      CHECK(b.line(0) == "PRESS STOP");
      b.start();  // START alone changes nothing: the power is there already
      stays_limp(b, 3.0F);
      b.stop();
      b.live(0.5F);
      b.start();
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE("the controller hangs while a joint moves: every servo stops by itself") {
    Bench b;
    b.wake_on_stand();
    b.hang(0.3F);  // no step, no message
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(b.servos[i].get(98, 1) == 0xFF);
      CHECK(b.servos[i].speed == doctest::Approx(0.0F));
    }
  }

  TEST_CASE("after a shorter pause the servos take goals again") {
    Bench b;
    b.wake_on_stand();
    b.hang(0.15F);
    for (std::size_t i = 0; i < kJoints; ++i) CHECK(b.servos[i].get(98, 1) == 0xFF);
    b.live(1.0F);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(b.servos[i].get(98, 1) == 5);
      CHECK(b.servos[i].refused_goals == 0);
    }
    CHECK(b.head().state() == State::kLiving);
  }

  TEST_CASE("on the robot only the computer wakes it") {
    Bench b;
    b.senses.on_stand = false;
    b.live(1.0F);
    b.start();
    stays_limp(b, 5.0F);
    CHECK(b.head().place() == link::Place::kRobot);
    CHECK(b.ask(Action::kWake) == Result::kWrongConfig);  // no Hello yet
    b.hello(kFingerprint + 1);
    CHECK(b.ask(Action::kWake) == Result::kWrongConfig);
    b.hello();
    CHECK(b.ask(Action::kWake) == Result::kOk);
    CHECK(b.wait_for(State::kFollowing, 30.0F));
  }

  TEST_CASE("without servo power there is nothing to wake") {
    Bench b;
    b.senses.on_stand = false;
    b.live(1.0F);
    b.hello();
    CHECK(b.ask(Action::kWake) == Result::kNoPower);
    b.start();
    stays_limp(b, 3.0F);
  }

  TEST_CASE("it follows, and stays gentle whatever comes") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    Angles target{};
    target[kPitch] = 8.0F;
    target[kYaw] = -18.0F;
    target[kJaw] = 11.0F;
    target[kLeftBrow] = 15.0F;
    b.follow(target, 1.5F);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(std::abs(b.real(i) - target[i]) < 1.0F);  // the turn swings over by 0.8 and comes back
    }
    b.worst_down_plus_jaw = b.worst_up_plus_tilt = -100.0F;
    Chance chance(9);
    std::array<float, kJoints> fastest{};
    float before[kJoints];
    for (std::size_t i = 0; i < kJoints; ++i) before[i] = b.real(i);
    for (int n = 0; n < 1500; ++n) {
      if (n % 9 == 0) {
        for (std::size_t i = 0; i < kJoints; ++i) {
          target[i] = chance.happens(0.03F) ? NAN : chance.happens(0.03F) ? -INFINITY : chance.between(-80.0F, 80.0F);
        }
      }
      b.move(target, static_cast<uint32_t>(16.0F * chance.share()));
      b.live(0.02F, [&] {
        for (std::size_t i = 0; i < kJoints; ++i) {
          fastest[i] = std::max(fastest[i], std::abs(b.real(i) - before[i]) / 0.01F);
          before[i] = b.real(i);
        }
      });
    }
    CHECK(b.head().state() == State::kFollowing);
    // The targets keep the guard to the last bit (test_motion.cpp). The real joints have mass and swing further
    CHECK(b.worst_down_plus_jaw < kNoseDownPlusJaw + 3.5F);
    CHECK(b.worst_up_plus_tilt < kTwiceNoseUpPlusTilt + 5.0F);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(fastest[i] < 1.6F * kJoint[i].speed);
      CHECK(b.joints[i].slipped == 0.0F);
    }
    CHECK(b.told(Event::kWarningSet));
  }

  TEST_CASE("the computer falls silent: the head settles, rests and lets go") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    Angles target{};
    target[kPitch] = -20.0F;
    target[kYaw] = 30.0F;
    b.follow(target, 1.0F);
    b.live(kWatchdog + 0.1F);
    CHECK(b.head().state() == State::kSettling);
    CHECK(b.told(Event::kComputerLost));
    float fastest = 0.0F, quick = 0.0F, before = b.real(kPitch);
    b.live(4.0F, [&] {
      const float speed = std::abs(b.real(kPitch) - before) / 0.01F;
      fastest = std::max(fastest, speed);
      if (speed > 1.3F * safety::kSettleSpeed) quick += 0.01F;
      before = b.real(kPitch);
    });
    // It breaks loose with a small jerk, because a joint sticks before it moves. After that it goes slowly
    CHECK(fastest < 0.5F * kJoint[kPitch].speed);
    CHECK(quick < 0.2F);
    CHECK(b.head().state() == State::kResting);
    CHECK(std::abs(b.real(kPitch) - kJoint[kPitch].rest) < 1.0F);
    b.live(life::kRestOff + 1.0F);
    CHECK(b.head().state() == State::kOff);
    CHECK(b.driven() == 0);
  }

  TEST_CASE("on the stand it lives again by itself after the computer has gone, unless it was told to rest") {
    Bench b;
    b.wake_on_stand();
    b.hello();
    REQUIRE(b.ask(Action::kWake) == Result::kOk);
    CHECK(b.head().state() == State::kFollowing);
    b.follow({}, 1.0F);
    b.live(10.0F + life::kLiveAgain);
    CHECK(b.head().state() == State::kLiving);
    CHECK(b.ask(Action::kRest) == Result::kOk);
    b.live(30.0F);
    CHECK(b.head().state() == State::kResting);
    CHECK(b.ask(Action::kRest, 1) == Result::kOk);
    b.live(1.0F);
    CHECK(b.head().state() == State::kOff);
    CHECK(b.driven() == 0);
  }

  TEST_CASE("LIVING on the robot ends when nobody talks any more") {
    Bench b;
    b.senses.on_stand = false;
    b.live(0.5F);
    b.start();
    b.live(0.6F);
    b.hello();
    REQUIRE(b.ask(Action::kLive) == Result::kOk);
    for (int i = 0; i < 150 && b.head().state() != State::kLiving; ++i) b.hello(), b.live(0.2F);
    REQUIRE(b.head().state() == State::kLiving);
    for (int i = 0; i < 30; ++i) b.hello(), b.live(0.2F);
    CHECK(b.head().state() == State::kLiving);
    b.live(1.0F);
    CHECK(b.head().state() == State::kSettling);
  }

  TEST_CASE("moved from the stand to the robot while the power is on") {
    Bench b;
    b.wake_on_stand();
    b.senses.on_stand = false;  // the wire has come loose
    b.live(1.0F);
    CHECK(b.head().state() != State::kLiving);
  }

  TEST_CASE("a computer that does not listen does not stop the head") {
    Bench b;
    b.computer_listens = false;
    b.wake_on_stand();
    b.live(5.0F);
    CHECK(b.head().state() == State::kLiving);
    CHECK(b.longest_step < 20000);
  }

  TEST_CASE("settings are kept, nonsense is not taken") {
    Bench b;
    b.live(0.5F);
    b.hello();
    link::Settings wanted{};
    wanted.light = 0.2F;
    wanted.screen = 5.0F;  // out of range: stays as it was
    wanted.liveliness = NAN;
    wanted.touch = 0.9F;
    wanted.ear = 0.0F;
    wanted.sleep_after = 3.0F;
    wanted.eye_turn[0] = 3;
    wanted.eye_turn[1] = 9;
    b.say(wanted);
    CHECK(b.ask(Action::kSave) == Result::kOk);
    b.boot();
    b.live(0.5F);
    CHECK(b.ask(Action::kGetSettings) == Result::kOk);
    REQUIRE(b.settings);
    CHECK(b.settings->light == 0.2F);
    CHECK(b.settings->screen == settings::kScreen);
    CHECK(b.settings->liveliness == settings::kLiveliness);
    CHECK(b.settings->touch == 0.9F);
    CHECK(b.settings->eye_turn[0] == 3);
    CHECK(b.settings->eye_turn[1] == 0);
    CHECK(b.ask(Action::kForget) == Result::kOk);
    CHECK(b.ask(Action::kGetSettings) == Result::kOk);
    CHECK(b.settings->light == settings::kLight);
  }

  TEST_CASE("spoiled memory is not believed") {
    Bench b;
    b.wake_on_stand();
    b.stop();
    b.live(0.5F);
    Chance chance(8);
    for (uint8_t& byte : b.memory) byte = static_cast<uint8_t>(256.0F * chance.share());
    b.boot();
    b.wake_on_stand();
    CHECK(b.head().faults() == 0);
  }

  TEST_CASE("the loader starts only while nothing is driven") {
    Bench b;
    b.wake_on_stand();
    b.hello();
    CHECK(b.ask(Action::kLoader) == Result::kWrongState);
    CHECK_FALSE(b.loader);
    b.stop();
    b.live(0.5F);
    CHECK(b.ask(Action::kLoader) == Result::kOk);
    CHECK(b.loader);
  }

  TEST_CASE("LIMP and LIVE in one breath: the servos lose their power before they get it again") {
    for (const Action action : {Action::kLive, Action::kWake}) {
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      // The hardest order: everything in one packet, so that the head reads it in one cycle
      b.say(request(Action::kLimp));
      b.say(link::SetMood{});
      b.move({});
      b.say(request(Action::kClear));
      b.say(request(action));
      CHECK(b.ask(action) == Result::kNotReady);
      CHECK(b.ack->detail == 0);
      CHECK(b.head().state() == State::kOff);
      CHECK(b.driven() == 0);
      // A program that asks again and again gets them back, but only after they were really off
      for (int i = 0; i < 200; ++i) b.say(request(action));
      float off = 0.0F;
      while (b.head().state() == State::kOff && off < 2.0F) {
        b.say(request(action));
        b.live(0.01F, [&] { off += b.servos[kPitch].powered() || b.servos[kLeftLid].powered() ? 0.0F : 0.01F; });
      }
      CHECK(off >= 0.29F);
      CHECK(off < 0.8F);
      b.hello();
      CHECK(b.head().state() == State::kChecking);
    }
  }

  TEST_CASE("on the stand no program brings the servos back: somebody has to press STOP and START") {
    enum class Why { kLimp, kFault, kNumbering, kLastNumber, kButton, kRestart };
    for (const Why why : {Why::kLimp, Why::kFault, Why::kNumbering, Why::kLastNumber, Why::kButton, Why::kRestart}) {
      CAPTURE(static_cast<int>(why));
      Bench b;
      b.live(0.5F);
      b.hello();
      if (why == Why::kNumbering) {
        REQUIRE(b.ask(Action::kNumberServos) == Result::kOk);
        b.start();
        b.live(0.5F);
        REQUIRE(b.ask(Action::kLimp) == Result::kOk);
      } else if (why == Why::kLastNumber || why == Why::kButton) {
        REQUIRE(b.ask(Action::kNumberServos, kJoints - 1) == Result::kOk);
        b.start();
        b.live(0.5F);
        b.senses.button = true;  // a short press passes over the last joint, a long one ends it anywhere
        b.live(why == Why::kButton ? 2.5F : 0.3F);
        b.senses.button = false;
        b.live(0.1F);
      } else {
        b.wake_on_stand();
      }
      if (why == Why::kLimp) {
        REQUIRE(b.ask(Action::kLimp) == Result::kOk);
      } else if (why == Why::kFault) {
        b.servos[kYaw].put(70, 1, 32);
        REQUIRE(b.wait_for(State::kFault, 0.5F));
        b.live(1.0F);
        b.servos[kYaw].put(70, 1, 0);
        CHECK(b.ask(Action::kLive) == Result::kNotReady);
        REQUIRE(b.ask(Action::kClear) == Result::kOk);
      } else if (why == Why::kRestart) {
        b.cause = link::ResetCause::kWatchdog;
        b.boot();
        b.live(0.5F);
        b.hello();
      }
      const int before = b.torque_ever();
      b.live(1.0F);
      for (int i = 0; i < 20; ++i) {
        CHECK(b.ask(Action::kLive) == Result::kPressStart);
        CHECK(b.ask(Action::kWake) == Result::kPressStart);
        CHECK(b.ask(Action::kRest) == Result::kWrongState);
        CHECK(b.ask(Action::kFindStops) == Result::kWrongState);
        b.move({});
        stays_limp(b, 0.1F);
      }
      CHECK(b.torque_ever() == before);
      CHECK(b.line(0) == "PRESS STOP");
      b.start();  // START alone does not help, the contactor of the stand is still in
      stays_limp(b, 1.0F);
      b.stop();
      b.live(0.05F);
      CHECK(b.ask(Action::kLive) == Result::kNoPower);
      b.start();
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE("a fault, CLEAR and WAKE in one breath: its notice arrives, and the servos were off first") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    b.events.clear();
    b.servos[kPitch].put(70, 1, 32);
    for (int i = 0; i < 4; ++i) {  // the head notices it somewhere among these
      b.say(request(Action::kClear));
      b.say(request(Action::kWake));
      b.live(0.01F);
    }
    REQUIRE(b.head().state() == State::kFault);
    b.servos[kPitch].put(70, 1, 0);
    float off = 0.0F;
    while (b.head().state() != State::kChecking && off < 2.0F) {
      b.say(request(Action::kClear));
      b.say(request(Action::kWake));
      b.live(0.01F);
      off += 0.01F;
      if (b.head().state() != State::kChecking) CHECK_FALSE(b.servos[kPitch].powered());
    }
    CHECK(off >= 0.29F);
    CHECK(off < 0.8F);
    CHECK(b.told(Event::kFaultSet, static_cast<int>(kPitch)));
  }

  TEST_CASE("START right after STOP is not lost, but the servos were off in between") {
    for (const float pause : {0.02F, 0.1F, 0.25F, 0.5F}) {
      CAPTURE(pause);
      Bench b;
      b.wake_on_stand();
      b.stop();
      b.live(pause);
      b.start();
      const float off = without_power(b, 2.0F);
      CHECK(off + pause >= 0.29F);
      CHECK(off + pause < 1.0F);
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE(
      "somebody presses START, and a moment later a program says LIMP: that counts, START has to be pressed again") {
    for (const Action what : {Action::kLimp, Action::kNumberServos}) {
      for (const float pause : {0.0F, 0.05F, 0.1F, 0.2F, 0.23F, 0.26F, 0.4F}) {  // the head trusts START after 0.25 s
        CAPTURE(static_cast<int>(what));
        CAPTURE(pause);
        Bench b;
        b.live(1.0F);
        b.start();
        b.live(pause);
        const link::Result result = b.ask(what, static_cast<uint16_t>(what == Action::kLimp ? 0 : kJaw));
        if (result == Result::kWrongState) continue;  // it was awake already, then it gives no numbers
        REQUIRE(result == Result::kOk);
        b.live(0.1F);
        const int before = b.torque_ever();
        CHECK(without_power(b, 2.0F) < 0.0F);
        CHECK(b.line(what == Action::kLimp ? 0 : 2) == "PRESS STOP");
        b.stop();
        b.live(1.0F);
        b.start();
        b.live(1.0F);
        CHECK(b.servos[kJaw].powered());
        if (what == Action::kLimp) CHECK(b.wait_for(State::kLiving, 25.0F));
        else CHECK(b.torque_ever() == before);
      }
    }
  }

  TEST_CASE("told to rest and to let go, a program may wake it again on the stand too") {
    Bench b;
    b.wake_on_stand();
    b.hello();
    REQUIRE(b.ask(Action::kRest, 1) == Result::kOk);
    REQUIRE(b.wait_for(State::kOff, 12.0F));
    b.live(1.0F);
    CHECK(b.ask(Action::kLive) == Result::kOk);
    CHECK(b.wait_for(State::kLiving, 25.0F));
  }

  TEST_CASE("negative and endless numbers are refused, and never mean: no limit") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    for (const uint16_t minus : {uint16_t{0xFFFF}, uint16_t{0x8000}}) {  // -1 and the lowest one, as they arrive
      CHECK(b.ask(Action::kRest, minus) == Result::kBadArgument);
      CHECK(b.ask(Action::kFindStops, minus) == Result::kBadArgument);
      CHECK(b.ask(static_cast<Action>(200), minus) == Result::kBadArgument);
    }
    CHECK(b.head().state() == State::kFollowing);
    const link::Settings before = [&] {
      REQUIRE(b.ask(Action::kGetSettings) == Result::kOk);
      return *b.settings;
    }();
    for (const float bad : {-0.01F, -1.0F, -1000.0F, -INFINITY, INFINITY, NAN, 1e30F}) {
      CAPTURE(bad);
      b.say(link::Settings{bad, bad, bad, bad, bad, bad, {255, 255}, {}});
      REQUIRE(b.ask(Action::kGetSettings) == Result::kOk);
      CHECK(b.settings->light == before.light);
      CHECK(b.settings->screen == before.screen);
      CHECK(b.settings->liveliness == before.liveliness);
      CHECK(b.settings->touch == before.touch);
      CHECK(b.settings->ear == before.ear);
      CHECK(b.settings->sleep_after == before.sleep_after);
      CHECK(b.settings->eye_turn[0] == before.eye_turn[0]);
      const link::Mood mood = b.head().life().mood();
      link::SetMood wild{};
      wild.mood = static_cast<uint8_t>(link::Mood::kSurprised);
      wild.strength = bad > 0.0F ? 1.0F : bad;
      wild.hold = bad > 0.0F ? -1.0F : bad;
      b.say(wild);
      b.live(0.05F);
      CHECK(b.head().life().mood() == mood);
      Angles target{};
      target.fill(bad);
      b.follow(target, 1.0F);
      for (std::size_t i = 0; i < kJoints; ++i) {
        CAPTURE(kJoint[i].name);
        CHECK(b.real(i) > kJoint[i].low - 1.5F);
        CHECK(b.real(i) < kJoint[i].high + 1.5F);
        CHECK(b.servos[i].get(100, 2) <= 885);
        if (kJoint[i].chain == Chain::k5V) CHECK(b.servos[i].get(102, 2) <= kJoint[i].milliamps);
      }
    }
    CHECK(b.head().state() == State::kFollowing);
    CHECK(b.head().faults() == 0);
    // Numbers so large that their difference is none any more: the next good wish counts all the same
    for (int i = 0; i < 20; ++i) {
      Angles target{};
      target.fill(i % 2 == 0 ? 3.4e38F : -3.4e38F);
      b.follow(target, 0.04F);
    }
    b.follow({}, 3.0F);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(std::abs(b.real(i)) < 2.0F);
    }
  }

  TEST_CASE("LIMP works from everywhere, and the head does not wake by itself afterwards") {
    Bench b;
    b.wake_on_stand();
    b.hello();
    CHECK(b.ask(Action::kLimp) == Result::kOk);
    stays_limp(b, 20.0F);
    CHECK(b.head().state() == State::kOff);
    b.stop();
    b.live(0.5F);
    b.start();
    CHECK(b.wait_for(State::kLiving, 25.0F));
  }
}
