// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Everything that can go wrong with servos, plugs and power.
#include <string>

#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Event;
using link::State;
namespace fault = link::fault;

namespace {

void expect(Bench& b, uint32_t bit, int joint, float seconds) {
  REQUIRE(b.wait_for(State::kFault, seconds));
  CHECK(b.head().faults() == bit);
  if (joint >= 0) CHECK(b.head().fault_joint() == joint);
  b.live(0.1F);
  CHECK(b.driven() == 0);
  CHECK(!b.line(0).empty());  // the eyes say what it is
}

}  // namespace

TEST_SUITE("faults") {
  TEST_CASE("one servo is not there: nothing moves, and the eyes name it") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.servos[i].dead = true;
      b.live(1.0F);
      b.start();
      expect(b, fault::kServoMissing, static_cast<int>(i), 6.0F);
      CHECK(b.torque_ever() == 0);
      CHECK(b.line(0) == kJoint[i].label);
      b.servos[i].dead = false;  // the plug is in now
      b.stop();
      b.live(0.5F);
      b.start();
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE("wrong model behind the number") {
    Bench b;
    b.servos[kJaw] = Servo(1240, kJoint[kJaw].servo, 1000000);
    b.live(1.0F);
    b.start();
    expect(b, fault::kWrongServo, static_cast<int>(kJaw), 5.0F);
    CHECK(b.torque_ever() == 0);
  }

  TEST_CASE("left and right lid mixed up are plugged in all right, but two servos with one number are found") {
    Bench b;
    b.servos[kRightLid].put(7, 1, kJoint[kLeftLid].servo);
    b.live(1.0F);
    b.start();
    REQUIRE(b.wait_for(State::kFault, 6.0F));
    CHECK((b.head().faults() & (fault::kDataDisturbed | fault::kServoMissing)) != 0);
    CHECK(b.torque_ever() == 0);
  }

  TEST_CASE("left and right lid have each other's number: they do not live with their eyes shut") {
    const auto mix_up = [](Bench& b) {
      b.servos[kLeftLid].put(7, 1, kJoint[kRightLid].servo);
      b.servos[kRightLid].put(7, 1, kJoint[kLeftLid].servo);
    };
    for (uint32_t seed = 1; seed <= 6; ++seed) {  // the lids stand anywhere, or open: the first stop tells it
      CAPTURE(seed);
      Bench b(seed);
      if (seed == 6) {  // it had been right, and somebody has taken the lids apart
        b.wake_on_stand();
        for (int k = 0; k < 500 && (b.real(kLeftLid) > 40.0F || b.real(kRightLid) > 40.0F); ++k) b.live(0.02F);
        CHECK(b.real(kLeftLid) < 45.0F);
        b.stop();
      }
      mix_up(b);
      b.live(1.0F);
      b.start();
      REQUIRE(b.wait_for(State::kFault, 15.0F));
      CHECK((b.head().faults() & (fault::kStopNotFound | fault::kBeyondStop)) != 0);
      CHECK((b.head().fault_joint() == kLeftLid || b.head().fault_joint() == kRightLid));
    }
    Bench b;  // shut, as the head leaves them: nothing even begins to move
    b.wake_on_stand();
    REQUIRE(b.ask(link::Action::kRest, 1) == link::Result::kOk);
    REQUIRE(b.wait_for(State::kOff, 12.0F));
    b.stop();
    mix_up(b);
    b.live(1.0F);
    const int before = b.torque_ever();
    b.start();
    expect(b, fault::kBeyondStop, static_cast<int>(kLeftLid), 5.0F);
    CHECK(b.torque_ever() == before);
  }

  TEST_CASE("one servo too many, with a number that is taken: nothing moves, whichever it is") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      const auto type = static_cast<uint16_t>(b.servos[i].get(0, 2));
      b.servos.emplace_back(type, kJoint[i].servo, 1000000);
      b.chain_of.push_back(kJoint[i].chain);
      b.servos.back().angle = b.servos[i].angle + 3.0F;  // both say the same as long as nobody asks where they stand
      b.live(1.0F);
      b.start();
      expect(b, fault::kDataDisturbed, static_cast<int>(i), 6.0F);
      CHECK(b.torque_ever() == 0);
    }
  }

  TEST_CASE("a servo with wild settings is brought into order before it may hold") {
    Bench b;
    Servo& s = b.servos[kLeftLid];
    s.put(60, 1, 3);  // torque by itself, gains from its last life
    s.put(10, 1, 9);  // turns the other way round, torque with every goal
    s.put(11, 1, 1);  // speed mode
    s.put(20, 4, 500);
    s.put(36, 2, 100);
    s.put(38, 2, 1750);
    s.put(31, 1, 90);
    s.put(68, 1, 1);
    b.live(1.0F);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    CHECK(s.get(60, 1) == 0);
    CHECK(s.get(10, 1) == 0);
    CHECK(s.get(11, 1) == 5);
    CHECK(s.get(20, 4) == 0);
    CHECK(s.get(38, 2) == kJoint[kLeftLid].milliamps);
    CHECK(s.get(31, 1) == 70);
    b.live(2.0F);
    CHECK(b.error(kLeftLid) < 1.0F);
    const int writes = s.permanent_writes;
    b.stop();
    b.live(0.5F);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    CHECK(s.permanent_writes == writes);  // its memory lasts only so many writes
  }

  TEST_CASE("a servo dies or its plug comes out while the head lives") {
    for (std::size_t i : {kPitch, kJaw, kRightBrow}) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.wake_on_stand();
      b.servos[i].dead = true;
      expect(b, fault::kServoLost, static_cast<int>(i), 0.5F);
    }
  }

  TEST_CASE("the data wire of the face breaks") {
    Bench b;
    b.wake_on_stand();
    b.cut[1] = true;
    expect(b, fault::kServoLost, -1, 0.5F);
  }

  TEST_CASE("an answer that is lost now and then does not matter") {
    Bench b;
    b.wake_on_stand();
    Chance chance(4);
    for (int i = 0; i < 300; ++i) {
      b.servos[static_cast<std::size_t>(8.0F * chance.share())].swallow =
          1 + static_cast<uint32_t>(2.9F * chance.share());
      b.live(0.07F);
    }
    CHECK(b.head().state() == State::kLiving);
    CHECK(b.longest_step < 20000);
  }

  TEST_CASE("a stray byte whenever a wire is turned round changes nothing") {
    Bench b;
    b.crackles = true;
    b.servos[kJaw].dead = true;
    b.live(1.0F);
    b.start();
    expect(b, fault::kServoMissing, static_cast<int>(kJaw), 6.0F);  // and not a disturbed wire
    b.servos[kJaw].dead = false;
    b.stop();
    b.live(0.5F);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    b.live(5.0F);
    CHECK((b.head().warnings() & link::warning::kReplyMissed) == 0);
    CHECK((b.head().warnings() & link::warning::kNewServo) == 0);
  }

  TEST_CASE("answers that are lost while the joints begin to hold do not stop the first ones") {
    Bench b;
    b.live(1.0F);
    b.start();
    REQUIRE(b.wait_for(State::kChecking, 2.0F));
    while (b.head().state() == State::kChecking) b.live(0.01F);
    REQUIRE(b.head().state() == State::kWaking);
    for (std::size_t i : {kYaw, kRoll, kJaw, kLeftLid, kRightLid}) b.servos[i].swallow = 4;  // two tries each
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(b.servos[i].refused_goals == 0);  // its own watchdog did not stop it
    }
  }

  TEST_CASE("disturbed bytes never lead to a wrong motion") {
    Bench b;
    b.wake_on_stand();
    b.noise_on_wire = 0.0005F;
    b.worst_down_plus_jaw = b.worst_up_plus_tilt = -100.0F;
    b.live(60.0F);
    CHECK(b.worst_down_plus_jaw < kNoseDownPlusJaw);
    CHECK(b.head().state() == State::kLiving);
    b.noise_on_wire = 0.2F;  // now the cable is really bad
    CHECK(b.wait_for(State::kFault, 3.0F));
  }

  TEST_CASE("a servo reports a fault of its own") {
    for (uint32_t bits : {1U, 4U, 16U, 32U}) {
      CAPTURE(bits);
      Bench b;
      b.wake_on_stand();
      b.servos[kYaw].put(70, 1, bits);
      expect(b, fault::kServoError, static_cast<int>(kYaw), 0.5F);
      b.live(2.0F);  // until the head has told about every servo
      CHECK(b.servo_reports[kYaw].error == bits);
      b.stop();
      b.live(0.5F);
      b.start();  // the power was off, that clears it
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE("warm: it moves less. Hot: it stops, before the servo does") {
    Bench b;
    b.wake_on_stand();
    b.servos[kJaw].temperature = 57.0F;
    b.live(0.5F);
    CHECK((b.head().warnings() & link::warning::kServoWarm) != 0);
    CHECK(b.head().state() == State::kLiving);
    b.servos[kJaw].temperature = 66.0F;
    expect(b, fault::kServoHot, static_cast<int>(kJaw), 0.5F);
    b.stop();
    b.live(0.5F);
    b.start();  // still hot: it does not start
    expect(b, fault::kServoHot, static_cast<int>(kJaw), 5.0F);
  }

  TEST_CASE("a servo sends the same numbers for ever: its joint stops within a few hundredths of a second") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      Angles there{}, back{};
      there[i] = kJoint[i].high;
      back[i] = kJoint[i].low;
      b.follow(back, 1.0F);
      b.follow(there, 0.06F);  // it is on its way
      b.servos[i].frozen = true;
      b.servos[i].put(132, 4, b.servos[i].get(132, 4));
      float time = 0.0F;
      while (b.head().state() != State::kFault && time < 1.0F) b.follow(there, 0.02F), time += 0.02F;
      CHECK(time <= 0.09F);
      expect(b, fault::kServoDisobeys, static_cast<int>(i), 0.1F);
    }
    {
      Bench b;  // the same while nothing moves: it is noticed as well
      b.wake_on_stand();
      b.servos[kRoll].frozen = true;
      expect(b, fault::kServoDisobeys, static_cast<int>(kRoll), 0.1F);
    }
  }

  TEST_CASE("a servo sends the same numbers from the beginning: it never gets torque") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.live(1.0F);
      b.servos[i].frozen = true;  // where it says that it stands is not where it stands
      b.start();
      expect(b, fault::kServoDisobeys, static_cast<int>(i), 4.0F);
      CHECK(b.torque_ever() == 0);
      b.servos[i].frozen = false;
      b.stop();
      b.live(0.5F);
      b.start();
      CHECK(b.wait_for(State::kLiving, 25.0F));
    }
  }

  TEST_CASE("the sensor inside a servo stands still while its clock goes on: the joint gives way, then it is a fault") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      Angles one{}, other{};
      one[i] = kJoint[i].high;
      other[i] = kJoint[i].low;
      if (i == kYaw || i == kRoll) one[i] = 15.0F, other[i] = -15.0F;
      b.follow({}, 1.0F);
      if (i == kJaw || i == kLeftLid || i == kRightLid) {
        Angles middle{};
        middle[i] = 0.5F * kJoint[i].high;
        b.follow(middle, 1.0F);
      }
      b.servos[i].blind = true;  // it believes that it does not move, so it pushes on
      float pushed = 0.0F, time = 0.0F;
      for (int k = 0; b.head().state() != State::kFault && time < 20.0F; ++k) {
        b.follow(k / 50 % 2 == 0 ? one : other, 0.02F);
        time += 0.02F;
        const float force = std::abs(b.servos[i].given) / kJoint[i].force;
        pushed = force > 0.3F ? pushed + 0.02F : 0.0F;
        CHECK(pushed < 0.55F);
      }
      CHECK(time < 8.0F);
      expect(b, fault::kServoDisobeys, static_cast<int>(i), 0.1F);
    }
  }

  TEST_CASE("a servo takes no orders any more, but answers as if it did") {
    for (std::size_t i : {kPitch, kYaw, kRoll, kJaw, kRightLid, kLeftBrow}) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      Angles there{}, back{};
      there[i] = i == kPitch ? 15.0F : 0.7F * kJoint[i].high;
      back[i] = 0.3F * kJoint[i].high;
      b.follow(back, 1.0F);
      b.servos[i].deaf = true;
      float time = 0.0F;
      while (b.head().state() != State::kFault && time < 3.0F) b.follow(there, 0.02F), time += 0.02F;
      CHECK(time < 0.8F);
      expect(b, fault::kServoDisobeys, static_cast<int>(i), 0.1F);
    }
  }

  TEST_CASE("a servo pushes on although it was told to be gentle") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    b.follow({}, 1.0F);
    b.hold(Joint::kNeckYaw, -1.0F, 1.0F);
    Angles there{};
    there[kYaw] = 25.0F;
    while (std::abs(b.servos[kYaw].given) < 0.85F * kJoint[kYaw].force) b.follow(there, 0.02F);
    b.servos[kYaw].deaf = true;  // from now on it keeps its force
    float time = 0.0F;
    while (b.head().state() != State::kFault && time < 2.0F) b.follow(there, 0.02F), time += 0.02F;
    CHECK(time < 0.55F);
    expect(b, fault::kServoDisobeys, static_cast<int>(kYaw), 0.1F);
    CHECK(b.joints[kYaw].pressed == doctest::Approx(0.0F));
  }

  TEST_CASE("slow servos that tell what they did some milliseconds ago are healthy") {
    // The drive that a servo tells may still belong to an earlier limit, and while a blink slows down the limit falls
    // in every cycle. Its clock may be late too. The maker does not say how often a servo renews its numbers
    for (uint32_t seed = 1; seed <= 12; ++seed) {
      CAPTURE(seed);
      Bench b(seed);
      for (std::size_t i : {kLeftLid, kRightLid}) b.servos[i].slow = 0.2F;
      for (Servo& s : b.servos) s.renews = seed > 8 ? 5 * static_cast<int>(seed) - 25 : s.renews;  // 20 to 35 ms
      b.wake_on_stand();
      for (int again = 0; again < 4; ++again) {
        b.senses.feelings.noise = 30.0F;
        b.live(0.15F);
        b.senses.feelings.noise = 0.0F;
        b.live(3.0F);
        REQUIRE(b.head().state() == State::kLiving);
      }
    }
  }

  TEST_CASE("a servo lets go by itself and says nothing") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.wake_on_stand();
      b.live(1.0F);
      b.servos[i].put(64, 1, 0);
      expect(b, fault::kServoDisobeys, static_cast<int>(i), 0.3F);
    }
  }

  TEST_CASE("a servo does not let go when it is told to: the power goes, whatever it says") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.wake_on_stand();
      b.hello();
      b.servos[i].clinging = true;
      REQUIRE(b.ask(link::Action::kLimp) == link::Result::kOk);
      b.live(0.02F);
      CHECK_FALSE(b.servos[i].powered());
      CHECK(b.head().state() == State::kOff);
    }
    Bench b;  // two things broken at the same time. Then only STOP helps, and the eyes say so
    b.wake_on_stand();
    b.hello();
    b.servos[kJaw].clinging = true;
    b.switch_stuck = true;
    REQUIRE(b.ask(link::Action::kLimp) == link::Result::kOk);
    REQUIRE(b.wait_for(State::kFault, 3.0F));
    CHECK(b.head().faults() == fault::kPowerStuck);
    CHECK(b.ask(link::Action::kClear) == link::Result::kNotReady);
    CHECK(b.ack->detail == fault::kPowerStuck);
    b.stop();
    b.live(0.02F);
    CHECK(b.driven() == 0);
  }

  TEST_CASE("two answers in one cycle: the first one counts, and it does not go on like that") {
    for (const int more : {45, -45}) {
      CAPTURE(more);
      Bench b;
      b.wake_on_stand();
      b.live(1.0F);
      b.servos[kYaw].twice = more;
      float wrong = 0.0F;
      for (int i = 0; i < 100 && b.head().state() == State::kLiving; ++i) {
        b.live(0.01F);
        wrong = std::max(wrong, b.error(kYaw));
      }
      CHECK(wrong < 2.0F);
      expect(b, fault::kDataDisturbed, static_cast<int>(kYaw), 0.1F);
    }
  }

  TEST_CASE("a place where no motor can have brought the joint is not believed") {
    Bench b;
    b.wake_on_stand();
    b.live(1.0F);
    for (const float jump : {60.0F, -60.0F, 25.0F}) {
      CAPTURE(jump);
      b.servos[kYaw].lie = jump;  // for one cycle
      b.live(0.01F);
      b.servos[kYaw].lie = 0.0F;
      b.live(0.02F);
      CHECK(b.error(kYaw) < 2.0F);
      b.live(1.0F);
      CHECK(b.head().state() == State::kLiving);
      CHECK_FALSE(b.head().joints().may_have_slipped(kYaw));
    }
    b.servos[kYaw].lie = 60.0F;  // and from now on always
    expect(b, fault::kServoDisobeys, static_cast<int>(kYaw), 0.15F);
  }

  TEST_CASE("the 5 V converter is dead or weak, a wrong supply, a fuse") {
    {
      Bench b;
      b.converter_works = false;
      b.live(1.0F);
      b.start();
      REQUIRE(b.wait_for(State::kFault, 6.0F));
      CHECK((b.head().faults() & fault::kPowerLow) != 0);
      CHECK(b.torque_ever() == 0);
    }
    {
      Bench b;
      b.wake_on_stand();
      b.rail_5v = 4.0F;
      expect(b, fault::kPowerLow, -1, 1.0F);
    }
    {
      Bench b;
      b.rail_12v = 19.0F;  // the supply of a laptop
      b.live(1.0F);
      b.start();
      expect(b, fault::kPowerHigh, -1, 1.0F);
      CHECK(b.torque_ever() == 0);
      CHECK(b.most_volts == 0.0F);
    }
    {
      Bench b;
      b.live(1.0F);
      REQUIRE(b.ask(link::Action::kNumberServos) == link::Result::kOk);
      b.rail_12v = 19.0F;  // and the same while new servos get their numbers
      b.start();
      expect(b, fault::kPowerHigh, -1, 1.0F);
      CHECK(b.most_volts == 0.0F);
    }
    {
      Bench b;
      b.wake_on_stand();
      b.rail_12v = 8.5F;  // neither on nor off
      expect(b, fault::kPowerLow, -1, 1.5F);
    }
  }

  TEST_CASE("the head's own switch does not open") {
    Bench b;
    b.live(1.0F);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 25.0F));
    b.hello();
    b.switch_stuck = true;
    REQUIRE(b.ask(link::Action::kLimp) == link::Result::kOk);
    CHECK(b.driven() == 0);  // they were told to let go as well
    expect(b, fault::kPowerStuck, -1, 5.0F);
  }

  TEST_CASE("it does not open after a fault either: the eyes name the worse of the two") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    b.switch_stuck = true;
    b.servos[kJaw].dead = true;
    REQUIRE(b.wait_for(State::kFault, 0.5F));
    CHECK(b.head().faults() == fault::kServoLost);
    b.live(2.0F);
    CHECK(b.head().faults() == (fault::kServoLost | fault::kPowerStuck));
    CHECK(b.line(0) == "FAULT");
    CHECK(b.line(1) == "POWER STUCK");
    CHECK(b.ask(link::Action::kClear) == link::Result::kNotReady);
    CHECK(b.ack->detail == fault::kPowerStuck);
  }

  TEST_CASE("CLEAR needs the cause to be gone") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    b.servos[kPitch].put(70, 1, 32);
    REQUIRE(b.wait_for(State::kFault, 0.5F));
    CHECK(b.ask(link::Action::kWake) == link::Result::kNotReady);
    CHECK(b.ack->detail == fault::kServoError);
    b.live(1.0F);
    CHECK(b.ask(link::Action::kClear) == link::Result::kOk);
    CHECK(b.head().state() == State::kOff);
    b.live(1.0F);
    CHECK(b.ask(link::Action::kWake) == link::Result::kOk);
    CHECK(b.wait_for(State::kFollowing, 25.0F));
  }

  TEST_CASE("a rod is off, or something sits in the way of a joint") {
    {
      Bench b;
      b.hold(Joint::kNeckYaw, -12.0F, 12.0F);
      b.live(1.0F);
      b.start();
      expect(b, fault::kStopNotFound, static_cast<int>(kYaw), 60.0F);
    }
    {
      Bench b;  // turns without end
      b.joints[kLeftBrow].free = true;
      b.live(1.0F);
      b.start();
      expect(b, fault::kStopNotFound, static_cast<int>(kLeftBrow), 60.0F);
    }
  }

  TEST_CASE("a finger is in the way of a joint for four seconds while the head wakes: it tries again and lives") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      const JointConfig& c = kJoint[i];
      const float whole = std::abs(servo_angle(i, c.stop_high) - servo_angle(i, c.stop_low));
      Bench b;
      b.live(1.0F);
      b.start();
      REQUIRE(b.wait_for(State::kWaking, 5.0F));
      const float middle = 0.5F * (kJoint[i].low + kJoint[i].high);
      const float low = std::min(b.real(i), middle) - 1.0F, high = std::max(b.real(i), middle) + 1.0F;
      b.hold(static_cast<Joint>(i), low, high);
      bool pushed = false;
      for (int k = 0; k < 2500 && !pushed; ++k) b.live(0.01F, [&] { pushed |= b.joints[i].pressed > 0.0F; });
      CHECK(pushed);
      b.live(4.0F);
      b.let_loose(static_cast<Joint>(i));
      CHECK(b.wait_for(State::kLiving, 40.0F));
      b.live(2.0F);
      // Close to a stop a finger may pass for it. Then both stops are nearer to each other than they should be, but not
      // more than printed parts may be off. The angle is wrong by half of that, until the head wakes the next time.
      const float off = 0.5F * (safety::find::kTravelError * whole + safety::find::kTravelErrorDeg);
      CHECK(b.error(i) < off * (c.stop_high - c.stop_low) / whole + 0.5F);
      b.stop();
      b.live(1.0F);
      b.start();
      CHECK(b.wait_for(State::kLiving, 40.0F));
      b.live(2.0F);
      for (std::size_t j = 0; j < kJoints; ++j) CHECK(b.error(j) < 2.0F);
    }
  }

  TEST_CASE("something was in front of a stop when the head woke: the next time it does not trust that") {
    for (std::size_t i = 0; i < kJoints; ++i) {
      for (const bool high : {false, true}) {
        CAPTURE(kJoint[i].name);
        CAPTURE(high);
        const JointConfig& c = kJoint[i];
        const float travel = servo_angle(i, c.stop_high) - servo_angle(i, c.stop_low);
        const float nearer = 0.8F * (safety::find::kTravelError * std::abs(travel) + safety::find::kTravelErrorDeg);
        const float inside = std::copysign(nearer, travel);  // so near that it passes for the stop
        const float low = high ? -1000.0F : joint_angle(i, servo_angle(i, c.stop_low) + inside);
        const float top = high ? joint_angle(i, servo_angle(i, c.stop_high) - inside) : 1000.0F;
        Bench b;
        // With a horn further off this stop would be where the joint cannot have one, and the head would say so
        b.joints[i].middle = limit(b.joints[i].middle, -28.0F, 28.0F);
        b.hold(static_cast<Joint>(i), low, top);
        b.joints[i].angle = limit(b.joints[i].angle, low, top);
        b.live(1.0F);
        b.start();
        REQUIRE(b.wait_for(State::kLiving, 40.0F));
        b.let_loose(static_cast<Joint>(i));
        b.stop();
        b.live(1.0F);
        b.start();
        REQUIRE(b.wait_for(State::kLiving, 40.0F));
        b.live(2.0F);
        for (std::size_t j = 0; j < kJoints; ++j) CHECK(b.error(j) < 0.6F);
      }
    }
  }
}
