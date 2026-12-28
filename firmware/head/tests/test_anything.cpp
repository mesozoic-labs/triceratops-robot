// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// People, programs and broken parts, at any moment and in any order. What has to hold whatever they do?
#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Action;
using link::State;

namespace {

struct Crowd : Bench {
  Crowd(uint32_t seed, bool on_robot) : Bench(seed), dice(7919U * seed + 3U), robot(on_robot) {
    senses.on_stand = !robot;
  }

  Chance dice;
  const bool robot;     // there a program wakes the head, chin and frill meet the legs, and nobody presses SET
  bool program = true;  // it talks all the time, as it has to on the robot
  Angles wish{};        // of the program
  std::string last;     // what somebody did

  // --- What must hold after every step
  bool stop_was_pressed = true;  // since the last START. A second START in a row changes nothing
  // On the stand: somebody has pressed STOP and START since the head had a reason to ask for it. On the robot: a
  // program has asked for it since the head was off
  bool may_have_power = false;
  State before = State::kOff;
  bool had_power = false;
  float loose_end = 0.0F, too_long = 0.0F;  // seconds
  std::array<float, kJoints> pressing{}, pressed_at{};

  void check() {
    const State state = head().state();
    bool power = false, pulls = false;
    unsigned milliamps = 0;
    for (std::size_t i = 0; i < kJoints; ++i) {
      const bool on = servos[i].powered(), torque = on && servos[i].torque();
      power |= on;
      pulls |= torque;
      if (torque && kJoint[i].chain == Chain::k5V) milliamps += servos[i].get(102, 2);  // Goal Current
      CHECK(std::isfinite(joints[i].angle));
      CHECK(std::isfinite(head().joints().angles()[i]));
      // Nothing that stands in the way feels most of the holding force for long
      const float ratio = std::abs(servo_angle(i, joints[i].angle + 0.5F) - servo_angle(i, joints[i].angle - 0.5F));
      const bool same_place = std::abs(joints[i].angle - pressed_at[i]) < 1.5F;
      const bool hard = joints[i].pressed > 0.9F * head().joints().hold_share(i) * kJoint[i].force * ratio;
      if (!hard || !same_place) pressed_at[i] = joints[i].angle;
      pressing[i] = hard && same_place ? pressing[i] + 0.01F : 0.0F;
      too_long = std::max(too_long, pressing[i]);
    }
    // While servos get their numbers the robot needs no person: no servo has torque then
    if (power && !had_power) CHECK((may_have_power || (robot && state == State::kNumbering && !pulls)));
    had_power = power;
    if (state != before && (state == State::kFault || state == State::kNumbering || before == State::kNumbering)) {
      may_have_power = false;
    }
    if (robot && state != before && state == State::kOff) may_have_power = false;
    before = state;
    const bool awake = state >= State::kWaking && state <= State::kResting;
    loose_end = pulls && !awake ? loose_end + 0.01F : 0.0F;
    CHECK(loose_end < 0.05F);
    if (awake) CHECK(milliamps <= 1000.0F * safety::kMostAmps5v + 10.0F);
  }
  void go(float seconds) {
    for (; robot && program && seconds > 0.1F; seconds -= 0.1F) {
      if (head().state() == State::kFollowing) move(wish);
      else hello();
      live(0.1F, [&] { check(); });
    }
    live(seconds, [&] { check(); });
  }

  // --- What they do
  int one_of(int count) { return std::min(count - 1, static_cast<int>(dice.share() * static_cast<float>(count))); }
  void press_stop() {
    stop();
    stop_was_pressed = true;
  }
  void press_start() {
    start();
    if (stop_was_pressed && !robot) may_have_power = true;
    stop_was_pressed = false;
  }
  void request(Action action, int argument = 0) {
    link::Request r{};
    r.action = static_cast<uint8_t>(action);
    r.argument = static_cast<uint16_t>(argument);
    say(r);
    const bool wake = robot && (action == Action::kWake || action == Action::kLive);
    if (!wake && action != Action::kLimp) return;
    go(0.01F);  // until it has heard that. The servos feel it one step later
    may_have_power = wake;
  }
  void repair() {
    for (Servo& s : servos) s.dead = s.frozen = s.blind = s.deaf = s.clinging = false, s.temperature = 30.0F;
    cut = {};
    rail_12v = 12.0F, rail_5v = 5.05F;
    converter_works = true;
    noise_on_wire = 0.0F;
  }
  void let_everything_loose() {
    for (std::size_t i = 0; i < kJoints; ++i) let_loose(static_cast<Joint>(i));
  }
  void send_moves() {
    Angles target{};
    for (int k = one_of(120); k >= 0; --k) {
      if (k % 25 == 0) {
        for (float& a : target) a = dice.happens(0.03F) ? NAN : dice.between(-140.0F, 140.0F);
        wish = target;
      }
      move(target, static_cast<uint32_t>(one_of(16)));
      go(0.02F);
    }
  }
  void send_settings() {
    link::Settings s{};
    s.light = dice.between(-1.0F, 2.0F), s.screen = dice.between(-1.0F, 2.0F);
    s.liveliness = dice.between(-1.0F, 2.0F), s.touch = dice.between(-1.0F, 2.0F), s.ear = dice.between(-1.0F, 2.0F);
    s.sleep_after = dice.happens(0.5F) ? NAN : dice.between(-1.0F, 20.0F);
    say(s);
  }
  void break_something(std::size_t i) {
    switch (one_of(10)) {
      case 0: servos[i].dead = true; break;
      case 1: servos[i].frozen = true; break;
      case 2: servos[i].deaf = true; break;
      case 3: servos[i].clinging = true; break;
      case 4: servos[i].temperature = dice.between(40.0F, 80.0F); break;
      case 5: cut[dice.happens(0.5F) ? 1 : 0] = true; break;
      case 6: rail_12v = dice.between(8.0F, 16.0F); break;
      case 7: rail_5v = dice.between(3.0F, 6.5F); break;
      case 8: converter_works = false; break;
      default: noise_on_wire = 0.01F; break;
    }
  }
  void do_something() {
    const auto i = static_cast<std::size_t>(one_of(kJoints));
    const auto joint = static_cast<Joint>(i);
    const float place = dice.between(kJoint[i].low, kJoint[i].high);
    const int what = one_of(robot ? 40 : 36);
    last = "action " + std::to_string(what) + " at joint " + std::to_string(i) + ", " + std::to_string(time()) + " s";
    if (what < 4) press_stop();
    else if (what < 12) press_start();
    else if (what < 16) hold(joint, place - dice.between(0.2F, 8.0F), place + dice.between(0.2F, 8.0F));
    else if (what < 20) let_everything_loose();
    else if (what == 20) blow(joint, dice.between(-20.0F, 20.0F));
    else if (what == 21) break_something(i);
    else if (what < 24) repair();
    else if (what == 24 || what > 37) request(Action::kWake);
    else if (what == 25 || what == 37) request(Action::kLive);
    else if (what == 26) request(Action::kRest, one_of(2));
    else if (what == 27) request(Action::kLimp);
    else if (what == 28) request(Action::kClear);
    else if (what == 29) request(Action::kFindStops, one_of(256));
    else if (what == 30) request(dice.happens(0.5F) ? Action::kNumberServos : Action::kSave, static_cast<int>(i));
    else if (what == 31)
      say(link::SetMood{static_cast<uint8_t>(one_of(9)), {}, dice.share(), dice.between(-1.0F, 20.0F)});
    else if (what == 32) send_settings();
    else if (what == 33)
      for (float& t : senses.feelings.touch) t = dice.happens(0.3F) ? dice.share() : 0.0F;
    else if (what == 34) senses.feelings.noise = dice.happens(0.5F) ? 30.0F : 0.0F;
    else if (what == 36) program = dice.happens(0.8F);
    else send_moves();
    if (dice.happens(0.02F)) {  // the controller starts anew
      boot();
      may_have_power = false;
      hello();
    }
  }
};

}  // namespace

TEST_SUITE("anything") {
  TEST_CASE("people, programs and faults in any order: no power without START, no loose end, and it recovers") {
    for (uint32_t k = 0; k < 12; ++k) {
      const uint32_t seed = 100U * usual_seed() + k;
      CAPTURE(seed);
      Crowd c(seed, k % 2 == 1);
      CAPTURE(c.last);
      c.live(1.0F);
      c.hello();
      for (int i = 0; i < 100; ++i) {
        c.do_something();
        c.go(c.dice.happens(0.3F) ? c.dice.between(0.01F, 0.2F) : c.dice.between(0.2F, 8.0F));
      }
      CHECK(c.too_long < 1.0F);

      // Then they go home. Somebody presses STOP and START, for a slipped clutch or a finger at a stop twice
      c.repair();
      c.let_everything_loose();
      c.senses.feelings = {};
      if (c.head().state() == State::kNumbering) {  // a program has asked for it. A long press on SET ends it
        c.senses.button = true;
        c.go(2.5F);
        c.senses.button = false;
        c.go(0.1F);
      }
      CHECK(c.head().state() != State::kNumbering);
      const State wanted = c.robot ? State::kFollowing : State::kLiving;
      c.program = true;
      c.wish = {};
      for (int round = 0; round < 2; ++round) {
        c.press_stop();
        c.go(1.5F);
        if (c.robot) {  // whoever is there puts the head straight and level, as the README says
          for (std::size_t i : {kPitch, kYaw, kRoll}) c.joints[i].angle = c.dice.between(-4.0F, 4.0F);
        }
        c.press_start();
        if (c.robot) {
          c.go(0.5F);
          c.request(Action::kClear);
          c.go(0.5F);
          c.request(Action::kWake);
        }
        for (float t = 0.0F; t < 45.0F && c.head().state() != wanted; t += 0.05F) c.go(0.05F);
        CHECK(c.head().state() == wanted);
        c.go(2.0F);
      }
      for (std::size_t i = 0; i < kJoints; ++i) {
        CAPTURE(kJoint[i].name);
        CHECK(c.error(i) < 2.0F);
      }
    }
  }
}
