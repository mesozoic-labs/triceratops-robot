// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The computer's end of the cable, for the tests: it sends messages and keeps what comes back.
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "about.hpp"
#include "trike/link.hpp"
#include "world.hpp"

namespace test {

namespace config = trike::config;
namespace link = trike::link;
using link::Action;
using link::Event;
using link::Mode;
using link::Result;
using link::State;

inline constexpr double kDegree = 3.14159265358979323846 / 180.0;

// Checking every memory access makes a run about four times slower. Tests with random runs then do a quarter of them.
#ifdef TRIKE_SANITIZED
inline constexpr bool kSanitized = true;
#else
inline constexpr bool kSanitized = false;
#endif
template <typename T>
constexpr T fewer(T runs) {
  return kSanitized ? (runs + 3) / 4 : runs;
}

// A line for the simulation with a number that depends on robot.yaml, such as order("voltage", config::kBusTrip + 0.5).
inline std::string order(const char* words, double number) { return words + (' ' + std::to_string(number)); }

// The way to the middle of a joint's range: 1 or -1.
inline float inward(const config::Slot& slot, float here) {
  return here > 0.5F * (slot.soft.low + slot.soft.high) ? -1.0F : 1.0F;
}

// Go to this place like a spring with a damper.
inline link::SlotCommand spring(float position, float kp, float kd, float torque = 0.0F) {
  return {position, 0.0F, torque, kp, kd, static_cast<uint8_t>(Mode::kImpedance), {}};
}

class Host {
 public:
  explicit Host(sim::World& w) : world(w) {}

  sim::World& world;
  link::Status status{};
  link::Ack ack{};  // the last one
  link::DriveReply reply{};
  link::Calibration calibration{};
  std::vector<link::Notice> notices;
  std::vector<link::Identity> identities;
  unsigned replies = 0;
  unsigned acks = 0;

  // If set, it fills a Command every 10 ms. It gets the time since the stream began.
  std::function<void(link::Command&, double)> stream;

  template <typename T>
  uint16_t send(const T& message) {
    uint8_t data[link::kMaxEncoded];
    const std::size_t size =
        link::encode(message, sequence_, static_cast<uint32_t>(std::llround(world.now() * 1e6)), data);
    world.from_host(data, size);
    return sequence_++;
  }

  void hello() {  // the one message without a payload
    uint8_t data[link::kMaxEncoded];
    world.from_host(data, link::encode(link::Type::kHello, sequence_++, 0, nullptr, 0, data));
  }

  void cycle() {
    if (stream && cycles_++ % 5 == 0) {
      link::Command command{};
      stream(command, 0.002 * (cycles_ - 1));
      send(command);
    }
    world.cycle();
    for (const uint8_t byte : world.to_host()) {
      if (decoder_.feed(byte)) take(decoder_.packet());
    }
  }

  void run(double seconds) {
    const double end = world.now() + seconds - 0.001;
    while (world.now() < end) cycle();
  }

  // Runs until `done`, at most `seconds`. False if it never came.
  bool run_until(const std::function<bool()>& done, double seconds = 5.0) {
    const double end = world.now() + seconds;
    while (!done()) {
      if (world.now() > end) return false;
      cycle();
    }
    return true;
  }

  Result answer_to(uint16_t sequence, double seconds = 8.0) {
    const bool came = run_until([&] { return acks_.count(sequence) > 0; }, seconds);
    if (!came) throw std::runtime_error("no answer to message " + std::to_string(sequence));
    ack = acks_[sequence];
    return static_cast<Result>(ack.result);
  }

  Result select(uint8_t profile, uint32_t hash = config::kConfigHash, uint8_t silence = 0) {
    return answer_to(send(link::SelectProfile{hash, profile, silence, {}}));
  }
  Result request(Action action, uint32_t argument = 0) {
    return answer_to(send(link::Request{argument, static_cast<uint8_t>(action), {}}));
  }
  Result calibrate(const link::Calibration& c) { return answer_to(send(c)); }

  Result access(uint8_t bus, uint8_t node, const sim::Bytes& data) {
    link::DriveAccess m{bus, node, {}, {}};
    std::copy(data.begin(), data.end(), m.data);
    const unsigned before = replies;
    send(m);
    if (!run_until([&] { return replies > before; }, 1.0)) throw std::runtime_error("no DriveReply");
    return static_cast<Result>(reply.result);
  }

  State state() const { return static_cast<State>(status.state); }
  bool has_fault(uint32_t bit) const { return (status.faults & bit) != 0; }
  bool has_warning(uint32_t bit) const { return (status.warnings & bit) != 0; }
  bool saw(Event event, float value) const {
    for (const link::Notice& n : notices) {
      if (n.event == static_cast<uint8_t>(event) && n.value == value) return true;
    }
    return false;
  }
  bool has_power() const {
    return (status.inputs & (link::input::kContactorClosed | link::input::kStopRequested)) ==
           link::input::kContactorClosed;
  }
  bool all_online() const {
    for (uint8_t i = 0; i < status.slot_count; ++i) {
      if ((status.slots[i].flags & (link::slot_flag::kOnline | link::slot_flag::kModelMatches)) !=
          (link::slot_flag::kOnline | link::slot_flag::kModelMatches)) {
        return false;
      }
    }
    return status.slot_count > 0;
  }

  // Chooses the profile and waits for power and for every drive.
  bool power_up() {
    uint8_t number = 0;
    for (const config::Profile& p : config::kProfiles) {
      if (world.slots()[0].name == p.slots[0].name && world.slots().size() == p.count) number = p.id;
    }
    return select(number) == Result::kOk && run_until([&] { return has_power() && all_online(); }, 3.0);
  }

  // A stream that keeps every joint where it is now, or at its soft limit if it lies on a stop beyond.
  void hold(float kp = config::kStandKp, float kd = config::kStandKd) {
    const link::Status here = status;
    cycles_ = 0;
    const std::vector<config::Slot> slots = world.slots();
    stream = [here, slots, kp, kd](link::Command& c, double) {
      for (std::size_t i = 0; i < here.slot_count; ++i) {
        c.slots[i].mode = static_cast<uint8_t>(Mode::kImpedance);
        c.slots[i].position = std::clamp(here.slots[i].position, slots[i].soft.low, slots[i].soft.high);
        c.slots[i].kp = kp;
        c.slots[i].kd = kd;
      }
    };
  }

  // From power to ACTIVE, holding still.
  bool activate() {
    if (!power_up()) return false;
    hold();
    if (request(Action::kArm) != Result::kOk) return false;
    hold();  // a leg that was still sinking lies somewhere else now
    return run_until([&] { return state() == State::kActive; }, 2.0);
  }

  void restart_stream() { cycles_ = 0; }

 private:
  void take(const link::Packet& packet) {
    link::Ack a{};
    link::Notice n{};
    link::Identity who{};
    if (packet.read(status) || packet.read(calibration)) return;
    if (packet.read(a)) {
      acks_[a.sequence] = a;
      ++acks;
    }
    if (packet.read(n)) notices.push_back(n);
    if (packet.read(who)) identities.push_back(who);
    if (packet.read(reply)) ++replies;
  }

  link::Decoder decoder_;
  std::map<uint16_t, link::Ack> acks_;
  uint16_t sequence_ = 1;
  unsigned cycles_ = 0;
};

inline sim::Options options(const char* profile, unsigned seed = 1, bool calibrated = true) {
  sim::Options o;
  o.profile = profile;
  o.seed = seed;
  o.calibrated = calibrated && std::string(profile) != "bench";
  return o;
}

}  // namespace test
