// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The eight servos on their two chains: who is there, how they are set, where they stand, where they shall go.
// Angles in this file are the servo's own: degrees from the middle of its turn, counterclockwise positive when one
// looks at the horn.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "head/config.hpp"
#include "head/dxl.hpp"
#include "head/tools.hpp"

namespace head {

// The data wires as the controller sees them: one per chain, half duplex.
class Wire {
 public:
  virtual ~Wire() = default;
  virtual void speed(Chain chain, uint32_t bits_per_second) = 0;
  // Returns when the last bit has left and the wire is free for the answer. Forgets what had arrived before.
  virtual void send(Chain chain, const uint8_t* data, std::size_t size) = 0;
  // The next byte, or -1 if none came within so many microseconds.
  virtual int receive(Chain chain, uint32_t microseconds) = 0;
};

inline constexpr float kPeriod = 0.01F;           // seconds from one step of the head to the next
inline constexpr uint32_t kSpeed = 1000000;       // bits per second on both chains
inline constexpr uint32_t kFactorySpeed = 57600;  // of a servo out of the box
inline constexpr uint8_t kFactoryNumber = 1;

enum class Check : uint8_t {
  kGood,
  kNotYet,
  kSilent,
  kGarbled,
  kWrongModel,
  kOwnError,
  kHot,
  kSettingFailed,
  kStale,       // its clock stands still
  kOutOfPlace,  // its joint cannot stand there. On the table that does not matter
};

struct ServoState {
  bool there = false;   // it answered the last time it was asked
  bool torque = false;  // it was told to hold, and confirmed it
  uint16_t model = 0;
  uint8_t firmware = 0;
  uint8_t error = 0;  // its hardware error bits
  uint8_t temperature = 0;
  float volts = 0.0F;
  float angle = 0.0F;  // degrees
  float speed = 0.0F;  // degrees per second
  float load = 0.0F;   // -1 to 1: share of the force that it is allowed at this moment
  uint8_t missed_in_a_row = 0;
  uint32_t missed = 0;
  // Cycles in a row in which it sent what cannot be true, or used more force than it may
  uint8_t odd_in_a_row = 0;
  uint8_t twice_in_a_row = 0;  // cycles in a row with two answers: two servos have this number
  bool dropped = false;        // it holds no more, although nobody told it so
};

// A servo that has not been set up yet, or that belongs to somewhere else.
struct Stranger {
  int found = 0;  // how many such servos answered. Two with the same number shout at the same time: that counts as two
  uint8_t id = 0;
  uint16_t model = 0;
  uint32_t speed = 0;
};

class Servos {
 public:
  explicit Servos(Wire& wire) : wire_(wire) {}

  // The power was off: nothing is known any more.
  void forget();

  // Asks one servo who it is and brings its settings into order, a few with each call (kNotYet). Its torque is off
  // from the first message on.
  // again: its clock stood still in the last call. Its numbers may be some milliseconds old, so it is asked once more.
  Check check(std::size_t joint, bool again = false);

  // Torque on, exactly where it stands, with a share of its force. False if it did not confirm.
  bool hold(std::size_t joint, float share);
  // Starts the servo's own watchdog, if it holds: once all of them do, and again after a pause in the talk. It hears
  // everything on its chain. False if it did not confirm.
  bool wake_watchdog(std::size_t joint);
  // Tells every servo to let go. Nobody answers, so it is sent twice.
  void let_go();

  void aim(std::size_t joint, float angle) { goal_[joint] = angle; }
  // share: of the joint's force. speed: servo degrees per second at which it is meant to turn, if nothing blocks it.
  void force(std::size_t joint, float share, float speed = 0.0F) {
    share_[joint] = limit(share, 0.05F, 1.0F);
    speed_[joint] = std::abs(speed);
  }
  float aimed(std::size_t joint) const { return goal_[joint]; }
  float force(std::size_t joint) const { return share_[joint]; }

  // Once in every cycle: sends goals and forces to all that hold, reads where all of them are, and asks one of them,
  // in turn, for voltage and temperature, or whether it still holds.
  void exchange();

  // Looks on one chain for a servo that has no place in the head yet, at all speeds that are common, a few numbers with
  // each call. True when it is through. start_looking() begins again.
  void start_looking() { asked_ = 0, stranger_ = {}; }
  bool look_for_stranger(Chain chain);
  const Stranger& stranger() const { return stranger_; }
  bool set_number(Chain chain, const Stranger& stranger, uint8_t number);
  bool answers(Chain chain, uint8_t number, uint16_t model = 0);  // is there a servo with this number? 0: of any type
  // Is there a servo out of the box, with the factory's number?
  bool newcomer();
  // Lights a servo's lamp, so that a builder sees which one it is.
  void lamp(std::size_t joint, bool on);

  const ServoState& state(std::size_t joint) const { return states_[joint]; }

 private:
  bool ask(Chain chain, dxl::Request& request, uint8_t id, dxl::Reply& reply, uint32_t microseconds = 2000);
  bool listen(Chain chain, dxl::Reply& reply, uint32_t microseconds);
  bool read(Chain chain, uint8_t id, dxl::Register at, std::size_t bytes, dxl::Reply& reply);
  bool write(Chain chain, uint8_t id, dxl::Register at, uint32_t value, std::size_t bytes,
             uint32_t microseconds = 2000);
  bool set(std::size_t joint, dxl::Register at, uint32_t value, std::size_t bytes);
  bool look(std::size_t joint);
  void send_goals(Chain chain);
  float most_current(std::size_t joint) const;
  void share_current();
  void send_forces(Chain chain);
  void read_all(Chain chain);
  void take(std::size_t joint, const dxl::Reply& reply);
  bool believable(std::size_t joint, const dxl::Reply& reply);
  uint32_t drive(std::size_t joint) const;

  Wire& wire_;
  std::array<ServoState, kJoints> states_{};
  std::array<float, kJoints> goal_{};
  std::array<float, kJoints> share_{}, speed_{};
  std::array<float, kJoints> allowed_{};  // mA
  // Its drive limits in the last cycles, in units of 1/885. What a servo tells may be some milliseconds old (the maker
  // does not say how many), so it may still belong to an earlier one
  std::array<std::array<float, kJoints>, 3> limits_{};
  std::size_t cycle_ = 0;

  // The servo's own clock, in ms: when it last spoke, and when it stood at `angle`
  struct Clock {
    uint16_t heard = 0, stood = 0;
  };
  std::array<Clock, kJoints> clock_{};
  std::size_t turn_ = 0;
  std::size_t asked_ = 0;
  bool garbled_ = false;  // bytes came, but no whole answer
  Stranger stranger_{};
};

}  // namespace head
