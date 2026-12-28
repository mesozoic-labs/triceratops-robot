// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The head as a whole: what state it is in and what may lead to the next one. It knows nothing of pins and chips: the
// board under it is real in pico/ and simulated in sim/.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "head/config.hpp"
#include "head/joints.hpp"
#include "head/life.hpp"
#include "head/link_messages.hpp"
#include "head/packets.hpp"
#include "head/servos.hpp"
#include "head/store.hpp"

namespace head {

struct Senses {
  float servo_12v = 0.0F;  // volts in front of the head's own switch: is STOP pressed?
  float servo_5v = 0.0F;   // volts behind it, on the small servos' rail
  bool on_stand = false;   // the stand joins contact 10 of the port to 0 V through 10 kΩ. Open or short: the robot
  bool button = false;     // SET on the head board
  bool touch_works = false, ear_works = false;
  Feelings feelings;  // as the chips give them, before the owner's settings
};

struct Show {
  std::array<EyeLook, 2> eyes{};       // left, right
  std::array<const char*, 4> words{};  // instead of the eyes, if the first one is set
  float screen = 1.0F;                 // brightness of the displays
  std::array<uint8_t, 2> eye_turn{};   // how they are mounted, in quarter turns
  Strip lights{};
};

class Board : public Wire {
 public:
  virtual uint32_t now() = 0;  // microseconds, wraps after 71 minutes
  // The switch in front of all servos. Off after every start, whatever happens.
  virtual void servo_power(bool on) = 0;
  virtual std::size_t from_computer(uint8_t* data, std::size_t room) = 0;
  // All or nothing: a computer that does not listen must not stop the head.
  virtual bool to_computer(const uint8_t* data, std::size_t size) = 0;
  virtual bool load(void* data, std::size_t size) = 0;
  virtual bool save(const void* data, std::size_t size) = 0;
  virtual void restart_as_drive() = 0;
  virtual std::array<uint8_t, 8> serial() = 0;
  virtual link::ResetCause reset_cause() = 0;
};

class Head {
 public:
  explicit Head(Board& board);

  // Every kPeriod seconds.
  void step(const Senses& senses);
  // The main loop reports how long the last step took and whether the next one began late.
  void took(uint32_t microseconds, bool late);
  void pictures(float per_second) { pictures_ = per_second; }

  const Show& show() const { return show_; }
  link::State state() const { return state_; }
  link::Place place() const { return place_; }
  uint32_t faults() const { return faults_; }
  uint32_t warnings() const { return warnings_; }
  uint8_t fault_joint() const { return fault_joint_; }
  const Joints& joints() const { return joints_; }
  Life& life() { return life_; }

 private:
  using State = link::State;
  enum class Wake : uint8_t { kNothing, kLive, kFollow, kRest };  // what to do once awake

  enum class Numbering : uint8_t { kPlugIn, kWait, kLook, kSetUp, kSwap, kNothing, kTwo, kWrongType, kDone };

  struct Saved {
    uint32_t magic = 0;
    link::Settings settings{};
    uint32_t fingerprint = 0;
    std::array<float, kJoints> middle{}, travel{};
    uint32_t known = 0;
  };
  static_assert(sizeof(Saved) <= Store::kMost, "the record does not fit into a page of flash memory");

  // States
  void enter(State state);
  void start(Wake wake);
  bool power_servos();
  void switch_servos(bool on);
  void check_servos();
  void wake_up();
  bool feel_for_stops();
  void wake_again();
  void wake_watchdogs();
  void live();
  void follow_computer();
  void settle();
  void rest();
  void number_servos();
  void swap_numbers();
  void forget_stop(std::size_t joint);
  void want_servo();
  void fail(uint32_t fault, std::size_t joint = 255);
  void clear_faults() { faults_ = 0, fault_joint_ = 255; }
  bool awake() const { return state_ >= State::kWaking && state_ <= State::kResting; }
  // On the stand somebody has to press STOP and START before the servos get their power again
  bool person_needed() const { return pressing_needed_ && place_ == link::Place::kStand; }
  void need_press();

  // Around them
  void read_senses(const Senses& senses);
  void look_for_trouble();
  void tell(uint32_t warning, bool on, std::size_t joint = 255);
  void move(const Angles& wish, float share, float slowest, float strength);
  void doubt();
  void paint_show();
  const char* servo_word(uint8_t number);

  // Talking
  void listen();
  void answer(const link::Request& request);
  link::Result act(const link::Request& request, uint32_t& detail);
  void take_move(const link::Move& move);
  void change_settings(const link::Settings& wanted);
  bool save();
  void report();
  template <typename T>
  bool send(const T& message) {
    std::array<uint8_t, link::kMaxEncoded> out{};
    const std::size_t size =
        link::encode(link::TypeOf<T>::value, sequence_, board_.now(), &message, sizeof(T), out.data());
    if (!board_.to_computer(out.data(), size)) return false;
    ++sequence_;
    return true;
  }

  Board& board_;
  Notes notes_;
  Joints joints_;
  Life life_;
  Show show_;
  Strip computer_lights_{};

  State state_ = State::kOff;
  link::Place place_ = link::Place::kRobot;
  Wake wake_ = Wake::kNothing;
  float in_state_ = 0.0F, clock_ = 0.0F;  // seconds
  uint32_t steps_ = 0, last_step_ = 0;    // last_step_: when it began, in microseconds
  std::size_t turn_ = 0;                  // which joint is next in kChecking, kWaking and kNumbering
  bool guessed_ = false;                  // the nod has felt for its stop before the turn knew where it is
  bool turned_twice_ = false;             // the turn has felt for its stops once more
  int tries_ = 0;
  bool let_go_after_ = false, asked_to_rest_ = false;
  uint32_t find_wanted_ = 0;  // joints that shall feel for their stop, as bits

  bool switched_on_ = false;  // the head's own switch in front of the servos
  float dead_time_ = 0.0F;    // so long the servos have been without power
  float rail_time_ = 0.0F, place_time_ = 0.0F, button_time_ = 0.0F, weak_time_ = 0.0F, calm_ = 0.0F, deaf_ = 0.0F;
  bool rail_ = false, rail_known_ = false, held_long_ = false;
  bool pressing_needed_ = false;  // the servos were switched off for a reason, and nobody has pressed STOP since
  float noise_before_ = 0.0F, shut_time_ = 0.0F;
  std::array<float, kPads> touch_time_{};

  uint32_t faults_ = 0, warnings_ = 0;
  uint8_t fault_joint_ = 255;
  int late_ = 0;
  uint32_t loop_us_ = 0, loop_us_shown_ = 0;
  float pictures_ = 0.0F;
  float gaze_side_ = 0.0F, gaze_up_ = 0.0F;

  link::Reader reader_;
  uint16_t sequence_ = 0;
  bool greeted_ = false;  // Hello with the right fingerprint
  float since_word_ = 1000.0F, since_move_ = 1000.0F;
  link::Move move_{};
  Angles from_{}, to_{}, wish_{};
  float span_ = 0.02F, along_ = 1.0F;
  Numbering numbering_ = Numbering::kPlugIn;
  std::size_t other_ = kJoints;  // the joint whose servo swaps its number with the one of joint `turn_`, if any

  link::Settings settings_{};
  Angles saved_middle_{};
  bool changed_ = false;  // something is worth saving
  Senses felt_{};
  std::array<char, 16> word_{};
};

}  // namespace head
