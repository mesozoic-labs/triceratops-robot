// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// On the robot the head moves between its front legs: chin and frill have to keep clear of them when it turns.
#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Action;
using link::Event;
using link::Result;
using link::State;

namespace {

struct Robot : Bench {
  explicit Robot(uint32_t seed = usual_seed()) : Bench(seed) {
    senses.on_stand = false;
    put(0.0F, 0.0F, 0.0F);
  }

  // The head stands there and has no power
  void put(float pitch, float yaw, float roll) {
    joints[kPitch].angle = pitch;
    joints[kYaw].angle = yaw;
    joints[kRoll].angle = roll;
    const float room = kNoseDownPlusJawPlusHalfTurn - std::max(0.0F, pitch) - 0.5F * std::abs(yaw);
    joints[kJaw].angle = std::min(joints[kJaw].angle, std::max(0.0F, room));
  }

  // While it has no power its clutch has slipped: the joint now stands so many degrees higher than its servo says
  void slip(std::size_t joint, float degrees) {
    joints[joint].middle -= servo_angle(joint, degrees) - servo_angle(joint, 0.0F);
  }

  void night() {
    stop();
    live(1.0F);
    boot();
    live(0.5F);
    pressed_legs = 0.0F;
    events.clear();
  }

  bool wakes(const std::function<void()>& watch = {}) {
    live(0.5F);
    start();
    live(0.6F);
    hello();
    REQUIRE(ask(Action::kWake) == Result::kOk);
    for (int i = 0; i < 900 && head().state() != State::kFollowing; ++i) {
      live(0.05F, watch);
      if (head().state() == State::kFault) return false;
    }
    return head().state() == State::kFollowing;
  }

  // The same, and until mouth and lids are done the neck has to stay where a person has put it
  bool wakes_from(float pitch, float yaw, float roll) {
    put(pitch, yaw, roll);
    events.clear();
    return wakes([&] {
      if (told(Event::kStopFound, kRightLid)) return;
      REQUIRE(std::abs(joints[kPitch].angle - pitch) < 2.0F);
      REQUIRE(std::abs(joints[kYaw].angle - yaw) < 2.0F);
      REQUIRE(std::abs(joints[kRoll].angle - roll) < 2.0F);
    });
  }

  void check_angles(float most) {
    follow({}, 1.5F);
    for (std::size_t i = 0; i < kJoints; ++i) {
      CAPTURE(kJoint[i].name);
      CHECK(error(i) < most);
    }
  }
};

}  // namespace

TEST_SUITE("legs") {
  TEST_CASE("it wakes without touching a leg, wherever the head hangs and even if clutches have slipped at night") {
    struct Night {
      float pitch, yaw, roll;                   // there it hangs
      float nod_slips, turn_slips, tilt_slips;  // so far
    };
    const std::array<Night, 9> nights{{{20, 0, 0, 0, 0, 0},
                                       {12, 30, 0, 0, 0, 0},
                                       {-20, -30, 10, 0, 0, 0},
                                       {5, 38, 0, 0, 30, 0},
                                       {0, -38, 0, 0, -30, 0},
                                       {20, 10, 0, 15, 0, 0},
                                       {-10, -20, 5, -25, 0, 0},
                                       {0, 0, 28, 0, 0, 15},
                                       {10, -25, -10, 12, -20, -12}}};
    for (std::size_t n = 0; n < nights.size(); ++n) {
      CAPTURE(n);
      const Night& night = nights[n];
      Robot b(usual_seed() + static_cast<uint32_t>(n));
      REQUIRE(b.wakes());
      b.night();
      b.put(night.pitch, night.yaw, night.roll);
      b.slip(kPitch, night.nod_slips);
      b.slip(kYaw, night.turn_slips);
      b.slip(kRoll, night.tilt_slips);
      const float before = b.time();
      REQUIRE(b.wakes());
      CHECK(b.pressed_legs == 0.0F);
      CHECK(b.time() - before < 20.0F);  // 8 if nothing has slipped
      b.check_angles(0.6F);
      for (std::size_t i : {kPitch, kYaw, kRoll}) {
        CAPTURE(kJoint[i].name);
        const float slipped = i == kPitch ? night.nod_slips : i == kYaw ? night.turn_slips : night.tilt_slips;
        CHECK(b.told(Event::kSlipped, static_cast<int>(i)) == (slipped != 0.0F));
      }
    }
  }

  TEST_CASE("it has never woken before, or its nod has slipped far: it may touch a leg, but all angles are right") {
    for (int n = 0; n < 8; ++n) {
      CAPTURE(n);
      Robot b(usual_seed() + static_cast<uint32_t>(n));
      Chance chance(usual_seed() + static_cast<uint32_t>(n));
      const float turned = chance.between(-20.0F, 20.0F);
      if (n >= 4) {
        REQUIRE(b.wakes());
        b.night();
      }
      b.put(chance.between(-5.0F, 18.0F), turned, chance.between(-5.0F, 5.0F));
      if (n >= 4) b.slip(kPitch, chance.between(20.0F, 30.0F));
      REQUIRE(b.wakes());
      CHECK(b.pressed_legs < 1.05F * kJoint[kPitch].force);
      b.check_angles(1.0F);
    }
  }

  TEST_CASE("NO STOP on the robot: a person puts the head straight, presses STOP and START, and it wakes") {
    int failed = 0;
    for (uint32_t n = 0; n < 6; ++n) {
      CAPTURE(n);
      Robot b(usual_seed() + n);
      if (n % 2 == 1) {  // it remembers its stops, but all three clutches have slipped
        REQUIRE(b.wakes());
        b.night();
        b.slip(kPitch, 32.0F);
        b.slip(kRoll, -26.0F);
        b.slip(kYaw, 20.0F);
      }
      b.put(14.0F, n % 4 < 2 ? -28.0F : 28.0F, 22.0F);  // with this it cannot find out where it is
      if (b.wakes()) {
        b.check_angles(5.0F);
        continue;
      }
      ++failed;
      CHECK(b.head().faults() == link::fault::kStopNotFound);
      b.stop();
      b.live(0.5F);
      b.boot();  // it has written down that it does not know
      b.live(0.5F);
      for (std::size_t i : {kPitch, kYaw, kRoll}) CHECK_FALSE(b.head().joints().remembered(i));
      b.put(3.0F, -4.0F, 3.0F);
      REQUIRE(b.wakes());
      b.check_angles(1.0F);
    }
    CHECK(failed > 0);
  }

  TEST_CASE("after NO STOP the neck starts from where a person has put it, whatever it remembered") {
    Robot b;
    REQUIRE(b.wakes());
    b.night();
    b.slip(kRoll, 18.0F);
    b.hold(Joint::kNeckYaw, -12.0F, 12.0F);  // a cable is caught there
    REQUIRE_FALSE(b.wakes());
    CHECK(b.head().faults() == link::fault::kStopNotFound);
    CHECK(b.head().fault_joint() == kYaw);
    b.let_loose(Joint::kNeckYaw);
    b.night();
    for (std::size_t i : {kPitch, kYaw, kRoll}) CHECK_FALSE(b.head().joints().remembered(i));
    REQUIRE(b.wakes_from(2.0F, -4.0F, 3.0F));
    b.check_angles(0.6F);
  }

  TEST_CASE("by its memory the head would stand beyond a stop: there it cannot be, so it does not go by that") {
    Robot b;
    REQUIRE(b.wakes());
    b.night();
    b.slip(kYaw, -46.0F);
    REQUIRE(b.wakes_from(0.0F, 5.0F, 0.0F));  // its servo says 51
    b.check_angles(0.6F);
  }

  TEST_CASE("all three clutches of the neck have slipped far: turn and nod do not trust what they found at first") {
    struct Night {
      std::array<float, 3> at, slips;  // nod, turn, tilt
    };
    const std::array<Night, 5> nights{{{{-6, 35, 2}, {-5.5F, 11.6F, -24.7F}},
                                       {{-1, 29, 4}, {-20.4F, 22.5F, 16.7F}},
                                       {{12, 14, -8}, {-15.4F, 22.7F, -24.8F}},
                                       {{13, -3, 18}, {15.1F, -1.9F, -21.9F}},
                                       {{6, -32, 23}, {15.3F, -18.0F, -23.7F}}}};
    for (std::size_t n = 0; n < nights.size(); ++n) {
      CAPTURE(n);
      Robot b(usual_seed() + static_cast<uint32_t>(n));
      REQUIRE(b.wakes());
      b.night();
      for (std::size_t i : {kPitch, kYaw, kRoll}) b.slip(i, nights[n].slips[i]);
      b.put(nights[n].at[0], nights[n].at[1], nights[n].at[2]);
      REQUIRE(b.wakes());
      b.check_angles(1.0F);
    }
  }

  TEST_CASE("FIND_STOPS beside front legs: the head wakes once more, does not let go, and goes on") {
    for (const State state : {State::kFollowing, State::kLiving, State::kResting}) {
      for (const bool both : {false, true}) {
        CAPTURE(link::name(state));
        CAPTURE(both);
        Robot b;
        REQUIRE(b.wakes());
        const auto talk = [&](float seconds, const std::function<void()>& watch) {
          for (float t = 0.0F; t < seconds; t += 0.1F) {
            if (state == State::kFollowing) b.move({});
            else b.hello();
            b.live(0.1F, watch);
          }
        };
        if (state == State::kLiving) REQUIRE(b.ask(Action::kLive) == Result::kOk);
        if (state == State::kResting) REQUIRE(b.ask(Action::kRest) == Result::kOk);
        talk(3.0F, {});
        REQUIRE(b.head().state() == state);
        b.blow(Joint::kNeckYaw, 14.0F);
        if (both) b.blow(Joint::kNeckPitch, 12.0F);
        talk(1.0F, {});
        CHECK((b.status.warnings & link::warning::kStopsNeeded) != 0);
        CHECK((b.status.joint[kYaw] & link::joint_flag::kStopKnown) == 0);
        b.events.clear();
        b.pressed_legs = 0.0F;
        REQUIRE(b.ask(Action::kFindStops) == Result::kOk);
        int least = 8;
        bool woke = false;
        talk(16.0F, [&] {
          least = std::min(least, b.driven());
          woke |= b.head().state() == State::kWaking;
        });
        CHECK(woke);
        CHECK(least == 8);
        CHECK(b.head().state() == state);
        CHECK(b.told(Event::kStopFound, kYaw));
        CHECK(b.told(Event::kSlipped, kYaw));
        CHECK((b.head().warnings() & link::warning::kStopsNeeded) == 0);
        CHECK(b.pressed_legs == 0.0F);
        for (std::size_t i : {kPitch, kYaw, kRoll}) CHECK(b.error(i) < 1.0F);
      }
    }
  }

  TEST_CASE("only the mouth has to find its stop again: the neck does not stop for that") {
    Robot b;
    REQUIRE(b.wakes());
    b.events.clear();
    REQUIRE(b.ask(Action::kFindStops, 1U << kJaw) == Result::kOk);
    bool woke = false;
    for (int i = 0; i < 40; ++i) {
      b.move({});
      b.live(0.1F, [&] { woke |= b.head().state() == State::kWaking; });
    }
    CHECK_FALSE(woke);
    CHECK(b.told(Event::kStopFound, kJaw));
  }

  TEST_CASE("whatever a program wants, and in every mood, it touches no leg") {
    Robot b;
    REQUIRE(b.wakes());
    b.follow({}, 1.0F);
    b.worst_chin = b.worst_frill = -100.0F;
    b.pressed_legs = 0.0F;
    Chance chance(usual_seed());
    Angles target{};
    bool told = false;
    for (int n = 0; n < 1500; ++n) {
      if (n % 30 == 0) {
        for (std::size_t i = 0; i < kJoints; ++i) target[i] = chance.between(kJoint[i].low, kJoint[i].high);
      }
      b.move(target);
      b.live(0.02F);
      told |= (b.status.warnings & link::warning::kGuard) != 0;
    }
    CHECK(told);
    CHECK(b.worst_chin < kNoseDownPlusJawPlusHalfTurn + 3.0F);  // the targets keep it to the last bit
    CHECK(b.worst_frill < kNoseUpPlusTiltPlusHalfTurn + 3.0F);
    CHECK(b.pressed_legs == 0.0F);

    REQUIRE(b.ask(Action::kLive) == Result::kOk);
    b.events.clear();
    for (std::size_t m = 0; m < link::kMoodCount; ++m) {
      CAPTURE(link::name(static_cast<link::Mood>(m)));
      link::SetMood wish{};
      wish.mood = static_cast<uint8_t>(m);
      wish.strength = 1.0F;
      b.say(wish);
      b.worst_chin = b.worst_frill = -100.0F;
      for (int i = 0; i < 150; ++i) {
        b.hello();
        b.live(0.1F);
      }
      CHECK(b.head().state() == State::kLiving);
      CHECK(b.worst_chin < kNoseDownPlusJawPlusHalfTurn + 1.0F);
      CHECK(b.worst_frill < kNoseUpPlusTiltPlusHalfTurn + 1.0F);
    }
    CHECK(b.pressed_legs == 0.0F);
    CHECK_FALSE(b.told(Event::kYielded));
  }
}
