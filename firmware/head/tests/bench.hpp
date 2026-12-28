// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What the tests use: a simulated head on its stand or on the robot, and a computer that talks with it.
#pragma once

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

#include "world.hpp"

namespace head::sim {

inline constexpr std::size_t kPitch = at(Joint::kNeckPitch), kYaw = at(Joint::kNeckYaw), kRoll = at(Joint::kNeckRoll),
                             kJaw = at(Joint::kJaw), kLeftLid = at(Joint::kLeftLid), kRightLid = at(Joint::kRightLid),
                             kLeftBrow = at(Joint::kLeftBrow), kRightBrow = at(Joint::kRightBrow);

// Where the joints stand at first and what the head does by chance follow from this number. With HEAD_SEED=7 before the
// command every test begins differently.
inline uint32_t usual_seed() {
  const char* wish = std::getenv("HEAD_SEED");
  return wish != nullptr ? static_cast<uint32_t>(std::strtoul(wish, nullptr, 10)) : 1U;
}

struct Bench : World {
  explicit Bench(uint32_t seed = usual_seed()) : World(seed) {
    boot();
    to_head.push_back(0);  // ends whatever came before
  }

  // --- The computer
  template <typename T>
  void say(const T& message) {
    std::array<uint8_t, link::kMaxEncoded> out{};
    const std::size_t size = link::encode(link::TypeOf<T>::value, sequence_++, now(), &message, sizeof(T), out.data());
    to_head.insert(to_head.end(), out.begin(), out.begin() + static_cast<long>(size));
  }
  void hello(uint32_t fingerprint = kFingerprint) { say(link::Hello{fingerprint}); }
  link::Result ask(link::Action action, uint16_t argument = 0) {
    link::Request request{};
    request.action = static_cast<uint8_t>(action);
    request.token = ++token_;
    request.argument = argument;
    say(request);
    ack.reset();
    for (int i = 0; i < 100 && !ack; ++i) live(0.01F);
    REQUIRE_MESSAGE(ack, "no answer to a request");
    return static_cast<link::Result>(ack->result);
  }
  void move(const Angles& target, uint32_t flags = 0) {
    link::Move m{};
    m.joints = (1U << kJoints) - 1U;
    std::copy(target.begin(), target.end(), m.position);
    m.flags = flags;
    m.pupil = 0.5F;
    say(m);
  }

  // --- Time
  // Runs, and reads what the head tells. `watch` is called after every step.
  void live(float seconds, const std::function<void()>& watch = {}) {
    run(seconds, [&] {
      while (!from_head.empty()) {
        const uint8_t byte = from_head.front();
        from_head.pop_front();
        if (!reader_.feed(byte)) continue;
        if (link::Status s; reader_.read(s)) status = s;
        if (link::Ack a; reader_.read(a) && a.token == token_) ack = a;
        if (link::EventNote e; reader_.read(e)) events.push_back(e);
        if (link::Identity i; reader_.read(i)) identity = i;
        if (link::Settings s; reader_.read(s)) settings = s;
        if (link::Servo s; reader_.read(s) && s.joint < kJoints) servo_reports[s.joint] = s;
      }
      if (watch) watch();
    });
  }
  bool wait_for(link::State state, float seconds) {
    for (float t = 0.0F; t < seconds && head().state() != state; t += 0.05F) live(0.05F);
    return head().state() == state;
  }
  // Sends Moves at 50 per second
  void follow(const Angles& target, float seconds, uint32_t flags = 0) {
    for (float t = 0.0F; t < seconds; t += 0.02F) {
      move(target, flags);
      live(0.02F);
    }
  }
  void wake_on_stand() {
    live(1.0F);
    start();
    REQUIRE(wait_for(link::State::kLiving, 30.0F));
  }
  void wake_for_computer() {
    live(0.5F);
    start();
    live(0.6F);
    hello();
    REQUIRE(ask(link::Action::kWake) == link::Result::kOk);
    REQUIRE(wait_for(link::State::kFollowing, 30.0F));
  }

  // --- What is true
  std::string line(std::size_t i) { return head().show().words[i] ? head().show().words[i] : ""; }  // on the eyes
  float real(std::size_t joint) const { return joints[joint].angle; }
  // So many degrees is the head wrong about a joint. What it has read may be 15 ms old, that does not count
  float error(std::size_t joint) {
    const float turns = std::abs(servo_angle(joint, real(joint) + 0.5F) - servo_angle(joint, real(joint) - 0.5F));
    const float wrong = std::abs(head().joints().angles()[joint] - real(joint));
    return std::max(0.0F, wrong - 0.015F * std::abs(servos[joint].speed) / turns);
  }
  // 0 at the lower end of its range, 1 at the upper one
  float share(std::size_t joint) const {
    return (joints[joint].angle - kJoint[joint].low) / (kJoint[joint].high - kJoint[joint].low);
  }
  int driven() const {
    int count = 0;
    for (std::size_t i = 0; i < kJoints; ++i) count += servos[i].powered() && servos[i].torque() ? 1 : 0;
    return count;
  }
  int torque_ever() const {
    int count = 0;
    for (const Servo& s : servos) count += s.torque_switched_on;
    return count;
  }
  bool told(link::Event event, int joint = -1) const {
    return std::any_of(events.begin(), events.end(), [&](const link::EventNote& e) {
      return e.event == static_cast<uint8_t>(event) && (joint < 0 || e.joint == joint);
    });
  }

  link::Status status{};
  std::optional<link::Ack> ack;
  std::optional<link::Identity> identity;
  std::optional<link::Settings> settings;
  std::vector<link::EventNote> events;
  std::array<link::Servo, kJoints> servo_reports{};

 private:
  link::Reader reader_;
  uint16_t sequence_ = 0, token_ = 0;
};

}  // namespace head::sim
