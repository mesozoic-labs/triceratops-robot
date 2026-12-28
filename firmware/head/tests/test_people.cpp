// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Hands, fingers and blows. The numbers here are what the simulated servos do, with friction and inertia as estimated
// in sim/world.cpp. They have to be measured on the first head.
#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Action;
using link::Event;
using link::Result;
using link::State;

TEST_SUITE("people") {
  TEST_CASE("a finger under a closing lid, brow or jaw feels little, and it does not last") {
    struct Case {
      std::size_t joint;
      float lever;        // meters from the axis to where a finger can be
      float most_newton;  // steady, after the first moment
    };
    // The edge of the lid's shell, the front end of the brow (electrical/head/INTERFACE.md), the middle of the jaw
    for (const Case& c : {Case{kLeftLid, 0.0205F, 5.5F}, Case{kLeftBrow, 0.053F, 3.0F}, Case{kJaw, 0.09F, 3.5F}}) {
      CAPTURE(kJoint[c.joint].name);
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      Angles open{}, shut{};
      open[c.joint] = kJoint[c.joint].low;
      shut[c.joint] = kJoint[c.joint].high;
      if (c.joint == kJaw) std::swap(open, shut);  // a mouth pinches when it shuts
      b.follow(open, 1.0F);
      const float middle = 0.5F * (kJoint[c.joint].low + kJoint[c.joint].high);
      if (c.joint == kJaw) b.hold(Joint::kJaw, middle, 1000.0F);
      else b.hold(static_cast<Joint>(c.joint), -1000.0F, middle);
      float peak = 0.0F, long_after = 0.0F, over = 0.0F;
      float time = 0.0F;
      for (int i = 0; i < 100; ++i) {
        b.move(shut);
        b.live(0.02F, [&] {
          time += 0.01F;
          const float newton = b.joints[c.joint].pressed / c.lever;
          peak = std::max(peak, newton);
          if (newton > c.most_newton) over += 0.01F;
          if (time > 0.6F && time < 1.3F) long_after = std::max(long_after, newton);
        });
      }
      CAPTURE(peak);
      CAPTURE(over);
      CAPTURE(long_after);
      CHECK(over <= 0.08F);
      CHECK(long_after < 0.35F * c.most_newton);
      CHECK(b.told(Event::kYielded, static_cast<int>(c.joint)));
      CHECK(std::abs(b.joints[c.joint].slipped) < 2.0F);  // the clutch of a brow may take the first blow
      b.let_loose(static_cast<Joint>(c.joint));
      b.follow(shut, 4.0F);                                     // the second time at the same place it waits longer
      CHECK(std::abs(b.real(c.joint) - shut[c.joint]) < 1.5F);  // and it goes on
      CHECK(b.head().state() == State::kFollowing);
    }
  }

  // A finger tip, a cable or a fold of the skin holds a joint so near to its goal that it hardly shows as a distance.
  // Friction does that too, and the head adds force against friction. So it has to notice at some point that this helps
  // nothing. Whatever stands in the way, for however long: the full force lasts half a second
  TEST_CASE("something thin is in the way: no joint presses on for long, and less and less often") {
    for (const bool on_stand : {true, false}) {
      for (std::size_t i : {kPitch, kYaw, kRoll, kJaw, kRightLid, kRightBrow}) {
        for (const float side : {-1.0F, 1.0F}) {
          for (const float thick : {0.5F, 1.0F, 2.0F, 3.9F}) {
            CAPTURE(on_stand);
            CAPTURE(kJoint[i].name);
            CAPTURE(side);
            CAPTURE(thick);
            Bench b;
            b.wake_on_stand();
            if (!on_stand) b.senses.on_stand = false;  // the neck holds stronger on the robot
            b.hello();
            REQUIRE(b.ask(Action::kWake) == Result::kOk);
            const float middle = i == kJaw || i == kLeftLid || i == kRightLid ? 0.5F * kJoint[i].high : 0.0F;
            Angles goal{};
            goal[i] = middle;
            b.follow(goal, 1.5F);
            goal[i] += side * (i == kJaw ? 9.0F : 12.0F);
            const float edge = goal[i] - side * thick;
            b.hold(static_cast<Joint>(i), side > 0.0F ? -1000.0F : edge, side > 0.0F ? edge : 1000.0F);
            const float full = (on_stand ? kJoint[i].hold_stand : kJoint[i].hold_robot) * kJoint[i].force;
            float strong = 0.0F, longest = 0.0F, late = 0.0F, time = 0.0F;
            for (int k = 0; k < 1000; ++k) {
              b.move(goal);
              b.live(0.02F, [&] {
                time += 0.01F;
                const float share = std::abs(b.servos[i].given) / full;
                strong = share > 0.9F ? strong + 0.01F : 0.0F;
                longest = std::max(longest, strong);
                if (time > 8.0F && share > 0.35F) late += 0.01F;
              });
            }
            CHECK(longest < 0.7F);
            CHECK(late < 0.3F * 12.0F);  // of the last twelve seconds
            CHECK(b.told(Event::kYielded, static_cast<int>(i)));
            CHECK(b.head().state() == State::kFollowing);
            CHECK(std::abs(b.joints[i].slipped) < 2.0F);
            b.let_loose(static_cast<Joint>(i));
            b.follow(goal, 8.0F);
            CHECK(std::abs(b.real(i) - goal[i]) < 1.0F);
          }
        }
      }
    }
  }

  // The goal never goes beyond a stop. So near to one it cannot run far enough ahead for the full force
  TEST_CASE("something thin is in the way just before the mouth, a lid or a brow has arrived: no pressing for long") {
    struct Case {
      std::size_t joint;
      float end, side;
    };
    for (const Case& c : {Case{kJaw, 0.0F, -1.0F}, Case{kLeftLid, 122.0F, 1.0F}, Case{kLeftLid, 0.0F, -1.0F},
                          Case{kRightBrow, 22.0F, 1.0F}, Case{kRightBrow, -22.0F, -1.0F}}) {
      for (const float thick : {0.7F, 1.0F, 1.6F, 2.5F}) {
        CAPTURE(kJoint[c.joint].name);
        CAPTURE(c.end);
        CAPTURE(thick);
        Bench b;
        b.senses.on_stand = false;
        b.wake_for_computer();
        Angles goal{};
        goal[c.joint] = c.end - c.side * 10.0F;
        b.follow(goal, 1.5F);
        const float edge = c.end - c.side * thick;
        b.hold(static_cast<Joint>(c.joint), c.side > 0.0F ? -1000.0F : edge, c.side > 0.0F ? edge : 1000.0F);
        goal[c.joint] = c.end;
        const float full = kJoint[c.joint].hold_robot * kJoint[c.joint].force;
        float strong = 0.0F, longest = 0.0F, late = 0.0F, time = 0.0F;
        for (int k = 0; k < 1000; ++k) {
          b.move(goal);
          b.live(0.02F, [&] {
            time += 0.01F;
            const float share = std::abs(b.servos[c.joint].given) / full;
            strong = share > 0.35F ? strong + 0.01F : 0.0F;
            longest = std::max(longest, strong);
            if (time > 8.0F && share > 0.35F) late += 0.01F;
          });
        }
        CHECK(longest < 1.0F);
        CHECK(late < 0.3F * 12.0F);  // of the last twelve seconds
        b.let_loose(static_cast<Joint>(c.joint));
        b.follow(goal, 8.0F);
        CHECK(std::abs(b.real(c.joint) - goal[c.joint]) < 0.5F);
      }
    }
  }

  TEST_CASE("the goal comes back to just behind something thin: the push that is left fades") {
    for (std::size_t i : {kPitch, kYaw, kRoll, kJaw, kLeftLid, kLeftBrow}) {
      CAPTURE(kJoint[i].name);
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      Angles goal{};
      goal[i] = i == kJaw || i == kLeftLid ? 4.0F : 0.0F;
      b.follow(goal, 1.5F);
      const float edge = goal[i] + 6.0F;
      b.hold(static_cast<Joint>(i), -1000.0F, edge);
      goal[i] = edge + 1.5F;
      b.follow(goal, 0.8F);  // it has begun to add force
      goal[i] = edge + 0.3F;
      b.follow(goal, 4.0F);
      float most = 0.0F;
      for (int k = 0; k < 100; ++k) {
        b.move(goal);
        b.live(0.02F, [&] { most = std::max(most, std::abs(b.servos[i].given)); });
      }
      CHECK(most < 0.35F * kJoint[i].force);
    }
  }

  TEST_CASE("all small servos are blocked at once: together they never ask for more than their converter gives") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    b.follow({}, 1.0F);
    for (std::size_t i = 0; i < kJoints; ++i) b.hold(static_cast<Joint>(i), b.real(i) - 0.5F, b.real(i) + 0.5F);
    float most = 0.0F;
    for (int i = 0; i < 100; ++i) {
      Angles wild{};
      for (std::size_t k = 0; k < kJoints; ++k) wild[k] = i % 20 < 10 ? kJoint[k].low : kJoint[k].high;
      b.move(wild);
      b.live(0.02F, [&] {
        float sum = 0.0F;
        for (std::size_t k = 0; k < kJoints; ++k) {
          if (kJoint[k].chain != Chain::k5V) continue;
          const auto goal = static_cast<float>(b.servos[k].get(102, 2));  // Goal Current
          CHECK(goal <= static_cast<float>(kJoint[k].milliamps));
          sum += goal;
        }
        most = std::max(most, sum);
      });
    }
    CHECK(most > 3000.0F);  // the test did reach the limit
    CHECK(most <= 1000.0F * safety::kMostAmps5v);
  }

  TEST_CASE("a child holds the horns: the neck gives way, and comes back when it is let go") {
    Bench b;
    b.wake_on_stand();
    b.live(3.0F);
    b.hold(Joint::kNeckYaw, 20.0F, 21.0F);  // pulled there and held
    b.live(4.0F);
    CHECK(b.head().state() == State::kLiving);
    float most = 0.0F;
    b.live(4.0F, [&] { most = std::max(most, b.joints[kYaw].pressed); });
    CHECK(most < 0.8F);  // N·m
    b.let_loose(Joint::kNeckYaw);
    b.live(8.0F);
    CHECK(b.head().state() == State::kLiving);
    CHECK(std::abs(b.real(kYaw)) < 20.0F);
  }

  TEST_CASE("somebody turns the head by hand while it wakes: it goes along, slowly too, and does not spring back") {
    for (const std::size_t i : {kYaw, kRoll}) {
      for (const float speed : {5.0F, 15.0F, 60.0F}) {  // degrees per second
        CAPTURE(kJoint[i].name);
        CAPTURE(speed);
        Bench b;
        b.live(1.0F);
        b.start();
        REQUIRE(b.wait_for(State::kWaking, 3.0F));
        b.live(0.3F);  // all joints hold, the face feels for its stops, and these two wait for their turn
        const float from = b.real(i), way = 3.5F;
        float pressing = 0.0F, longest = 0.0F;
        for (float gone = 0.0F; gone < way; gone += 0.01F * speed) {
          b.hold(static_cast<Joint>(i), from + gone - 0.05F, from + gone + 0.05F);
          b.live(0.01F, [&] {
            pressing = b.joints[i].pressed > 0.5F * kJoint[i].hold_stand * kJoint[i].force ? pressing + 0.01F : 0.0F;
            longest = std::max(longest, pressing);
          });
        }
        float most = 0.0F;
        b.live(0.5F);  // the hand stays there
        b.live(0.3F, [&] { most = std::max(most, b.joints[i].pressed); });
        CHECK(longest < 1.0F);
        CHECK(most < 0.4F * kJoint[i].hold_stand * kJoint[i].force);
        b.let_loose(static_cast<Joint>(i));
        b.live(0.2F);
        CHECK(std::abs(b.real(i) - from - way) < 1.0F);
        CHECK(b.wait_for(State::kLiving, 25.0F));
        CHECK(b.error(i) < 1.0F);
      }
    }
  }

  TEST_CASE("a blow makes a clutch slip: that joint stays where it is until somebody asks it to find its stop") {
    for (std::size_t joint : {kPitch, kYaw, kRoll}) {
      CAPTURE(kJoint[joint].name);
      Bench b;
      b.wake_on_stand();
      b.live(4.0F);
      b.events.clear();
      b.worst_down_plus_jaw = b.worst_up_plus_tilt = -100.0F;
      b.blow(static_cast<Joint>(joint), joint == kPitch ? -14.0F : 14.0F);
      b.live(0.5F);
      const float here = b.real(joint);
      float away = 0.0F;
      b.live(20.0F, [&] { away = std::max(away, std::abs(b.real(joint) - here)); });
      CHECK(away < 1.5F);
      CHECK((b.head().warnings() & link::warning::kStopsNeeded) != 0);
      CHECK_FALSE(b.told(Event::kStopFound));
      CHECK(b.head().state() == State::kLiving);  // the rest of it goes on
      CHECK(b.worst_down_plus_jaw < kNoseDownPlusJaw + 1.0F);
      CHECK(b.worst_up_plus_tilt < kTwiceNoseUpPlusTilt + 1.0F);
      b.hello();
      REQUIRE(b.ask(Action::kFindStops) == Result::kOk);
      b.live(12.0F);
      CHECK(b.told(Event::kSlipped, static_cast<int>(joint)));
      CHECK((b.head().warnings() & link::warning::kStopsNeeded) == 0);
      CHECK(b.error(joint) < 1.0F);
      CHECK(b.worst_down_plus_jaw < 32.0F);
    }
  }

  TEST_CASE("after a blow STOP and START put it right as well") {
    Bench b;
    b.wake_on_stand();
    b.live(4.0F);
    b.blow(Joint::kNeckYaw, -12.0F);
    b.live(3.0F);
    b.stop();
    b.live(0.5F);
    b.start();
    REQUIRE(b.wait_for(State::kLiving, 30.0F));
    b.live(2.0F);
    CHECK(b.error(kYaw) < 1.0F);
  }

  TEST_CASE("nobody pushes: no yielding, no search for stops, for a long time") {
    Bench b;
    b.wake_on_stand();
    b.events.clear();
    b.live(300.0F);
    CHECK_FALSE(b.told(Event::kYielded));
    CHECK_FALSE(b.told(Event::kStopFound));
    CHECK(b.head().state() == State::kLiving);
    for (const Mechanism& j : b.joints) CHECK(j.slipped == 0.0F);
  }

  // The body leans by 15°, every joint stands at its worst angle and the whole mass reserve is used. The weights are
  // those of docs/expression.md, "The channels". With the friction they want more than half of what a servo may give
  TEST_CASE("on a robot that leans the neck goes where it should, and takes its own weight for no hand") {
    if (kJoint[kYaw].force < 0.5F) {
      MESSAGE("not tested: the servo of the turn is for the desk only, see `desk_only` in head.yaml");
      return;
    }
    for (const float side : {-1.0F, 1.0F}) {
      CAPTURE(side);
      Bench b;
      b.senses.on_stand = false;
      b.wake_for_computer();
      b.joints[kPitch].weight = 0.23F * side;
      b.joints[kYaw].weight = 0.27F * side;
      b.joints[kRoll].weight = 0.04F * side;
      b.events.clear();
      // To the ends of what `guard` allows beside front legs: nod, turn, tilt
      const std::array<Angles, 5> goals{{{-10, 33, 20}, {11, -33, -20}, {-20, 12, 20}, {20, -14, -20}, {-10, 33, 20}}};
      for (const float slow : {0.0F, 6.0F}) {  // at once, and so slowly that it creeps
        CAPTURE(slow);
        for (std::size_t n = 0; n < goals.size(); ++n) {
          CAPTURE(n);
          const Angles &goal = goals[n], from = b.head().joints().angles();
          for (float time = 0.0F; time < slow; time += 0.02F) {
            Angles now{};
            for (std::size_t i : {kPitch, kYaw, kRoll}) now[i] = mix(from[i], goal[i], time / slow);
            b.follow(now, 0.02F);
          }
          b.follow(goal, 2.0F);
          for (std::size_t i : {kPitch, kYaw, kRoll}) {
            CAPTURE(kJoint[i].name);
            CHECK(std::abs(b.real(i) - goal[i]) < 2.0F);
          }
        }
      }
      CHECK_FALSE(b.told(Event::kYielded));
      CHECK(b.head().state() == State::kFollowing);
      CHECK(b.head().faults() == 0);
    }
  }

  TEST_CASE("it wakes on a robot that leans, and does not take its own weight for a stop") {
    if (kJoint[kYaw].force < 0.5F) return;  // a servo for the desk only
    for (const float side : {-1.0F, -0.5F, 0.5F, 1.0F}) {
      for (const bool again : {false, true}) {  // the second time it knows its stops and visits only one of them
        CAPTURE(side);
        CAPTURE(again);
        Bench b;
        b.senses.on_stand = false;
        if (again) {
          b.wake_for_computer();
          REQUIRE(b.ask(Action::kRest, 1) == Result::kOk);
          REQUIRE(b.wait_for(State::kOff, 12.0F));
          b.live(1.0F);
        } else {
          b.live(0.5F);
          b.start();
          b.live(0.6F);
          b.hello();
        }
        // Tipped by 15 degrees with the whole mass reserve (robot/expression.yaml)
        b.joints[kPitch].weight = 0.23F * side;
        b.joints[kYaw].weight = 0.27F * side;
        b.joints[kRoll].weight = 0.04F * side;
        b.events.clear();
        REQUIRE(b.ask(Action::kWake) == Result::kOk);
        CHECK(b.wait_for(State::kFollowing, again ? 12.0F : 30.0F));
        for (std::size_t i : {kPitch, kYaw, kRoll}) {
          CAPTURE(kJoint[i].name);
          CHECK(b.error(i) < 1.5F);
        }
        CHECK_FALSE(b.told(Event::kYielded));
        CHECK_FALSE(b.told(Event::kSlipped));
        CHECK(b.head().faults() == 0);
      }
    }
  }

  TEST_CASE("STOP while it looks up: the head does not drop") {
    Bench b;
    b.senses.on_stand = false;
    b.wake_for_computer();
    Angles up{};
    up[kPitch] = -24.0F;
    b.follow(up, 1.5F);
    b.stop();
    float before = b.real(kPitch), fastest = 0.0F;
    b.live(1.0F, [&] {
      fastest = std::max(fastest, std::abs(b.real(kPitch) - before) / 0.01F);
      before = b.real(kPitch);
    });
    CHECK(fastest < 45.0F);  // the friction of clutch and servo holds it (robot/expression.yaml, balance)
  }
}
