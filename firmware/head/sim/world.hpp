// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// A head without hardware: eight servos with their memory, their motors, clutches and hard stops, the wires to them,
// the rails, the stand, and a hand that holds or pushes. It is written from the makers' manuals and not from the
// firmware's own code, so that a mistake there does not hide here. Time stands still unless somebody waits or sends.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <vector>

#include "head/head.hpp"

namespace head::sim {

class Servo {
 public:
  Servo() = default;
  Servo(uint16_t model, uint8_t id, uint32_t baud);

  // Its memory. Addresses as in the maker's table.
  uint32_t get(unsigned at, unsigned bytes) const;
  void put(unsigned at, unsigned bytes, uint32_t value);
  uint8_t id() const { return memory_[7]; }
  uint32_t baud() const;
  bool torque() const { return memory_[64] != 0; }
  bool current_controlled() const { return get(0, 2) != 1080; }

  void power(bool on);
  bool powered() const { return powered_; }

  // Obeys one instruction and returns the answer, empty if there is none.
  std::vector<uint8_t> obey(const std::vector<uint8_t>& packet, uint64_t now);
  std::vector<uint8_t> answer(uint8_t error, const std::vector<uint8_t>& data) const;
  std::vector<uint8_t> read(unsigned at, unsigned bytes) const;
  uint8_t write(unsigned at, const std::vector<uint8_t>& data);
  void heard(uint64_t now) { last_word_ = now; }
  void jolt(float speed_now) { speed_seen_ = speed_now, jolted_ = 15; }  // so many ms lasts a blow (estimated)

  // One millisecond of its motor. load: torque that the joint puts against it, in N·m. Returns the torque it gives.
  void run(uint64_t now);
  float duty() const;        // -1 to 1: what its position control asks for, within its drive limit
  float torque_now() const;  // N·m at its present speed, within its current limit

  float angle = 0.0F;  // degrees from the middle of its turn
  float speed = 0.0F;  // degrees per second
  float given = 0.0F;  // torque in N·m at this moment
  float temperature = 30.0F;
  float volts = 5.0F;
  uint32_t busy_until_ms = 0;
  uint32_t swallow = 0;   // so many answers get lost
  bool dead = false;      // or its plug is out
  bool frozen = false;    // it goes on working, but the numbers that it sends stand still, its clock too
  bool blind = false;     // the sensor behind its horn stands still: so it believes that it stands where it stood
  bool deaf = false;      // it takes no orders any more, but it answers as if it did
  bool clinging = false;  // it does not let go when it is told to
  bool old = false;       // an early program is inside, which does not know register 60 yet
  int twice = 0;          // it answers every question twice, the second time with so many degrees more
  float lie = 0.0F;       // degrees that are added to the position that it sends
  float slow = 1.0F;      // share of the speed that the maker gives: cold grease, or a weak motor
  int renews = 1;         // its numbers every so many milliseconds. The maker does not say how often (estimated)
  int rhythm = 0;         // so many milliseconds later than another one
  int permanent_writes = 0;
  int torque_switched_on = 0;
  int refused_goals = 0;  // goals that came while its own watchdog had stopped it

 private:
  void start_up();
  uint8_t write_one(unsigned at, unsigned bytes, uint32_t value);

  std::array<uint8_t, 256> memory_{};
  bool powered_ = false;
  float seen_ = 0.0F;        // where its sensor says that it stands
  float speed_seen_ = 0.0F;  // it measures its speed over a while
  int jolted_ = 0;
  uint64_t last_word_ = 0, wakes_at_ = 0, born_ = 0, clock_ = 0;
  float profile_ = 0.0F;  // where its own ramp is
};

// A joint with its hard stops, a clutch and whatever holds it.
struct Mechanism {
  float angle = 0.0F;                                // degrees, the truth
  float middle = 0.0F;                               // servo angle at which the joint stands at zero, the truth
  float weight = 0.0F;                               // N·m that pull toward positive angles when nothing drives it
  float spring = 0.0F;                               // N·m per degree that pull it back to zero
  float friction = 0.02F, inertia = 0.0003F;         // N·m and kg·m², at the joint
  float gear_friction = 0.0F, gear_inertia = 0.0F;   // the same inside the servo, at its horn
  bool free = false;                                 // nothing stops it: a rod is off
  float clutch = 1.0F;                               // N·m at the horn
  float block_low = -1000.0F, block_high = 1000.0F;  // a hand, a finger, a rod that is too long
  float slipped = 0.0F;                              // degrees in all
  float pressed = 0.0F;                              // N·m at the joint, against a stop or a hand at this moment
};

class World : public Board {
 public:
  explicit World(uint32_t seed = 1);

  // What a person does
  void stop() { rail_ = false; }  // the red button
  void start();                   // the green one
  bool stop_pressed = false;
  void hold(Joint joint, float low, float high);  // from here to there it may move
  void let_loose(Joint joint) { hold(joint, -1000.0F, 1000.0F); }
  void blow(Joint joint, float degrees);  // a shock that makes the clutch slip

  // The head itself, step by step. run() calls `watch` after each step.
  Head& head() { return *head_; }
  void boot();
  void run(float seconds, const std::function<void()>& watch = {});
  void hang(float seconds) { pass(static_cast<uint64_t>(seconds * 1e6F)); }  // the controller does nothing for so long
  float time() const { return static_cast<float>(static_cast<double>(clock_) * 1e-6); }

  // Board
  uint32_t now() override { return static_cast<uint32_t>(clock_); }
  void servo_power(bool on) override;
  void speed(Chain chain, uint32_t bits_per_second) override;
  void send(Chain chain, const uint8_t* data, std::size_t size) override;
  int receive(Chain chain, uint32_t microseconds) override;
  std::size_t from_computer(uint8_t* data, std::size_t room) override;
  bool to_computer(const uint8_t* data, std::size_t size) override;
  bool load(void* data, std::size_t size) override;
  bool save(const void* data, std::size_t size) override;
  void restart_as_drive() override { loader = true; }
  std::array<uint8_t, 8> serial() override { return number; }
  link::ResetCause reset_cause() override { return cause; }

  Senses senses;                // touch, noise and the WHERE wire. The rails are filled in by run()
  std::vector<Servo> servos;    // the first kJoints belong to the joints
  std::vector<Chain> chain_of;  // where each is plugged in
  std::array<Mechanism, kJoints> joints;
  std::array<uint8_t, 8> number{1, 2, 3, 4, 5, 6, 7, 8};  // of the chip
  std::vector<uint8_t> memory;                            // what the controller keeps without power
  std::deque<uint8_t> to_head, from_head;
  std::array<bool, 2> cut{};   // data wire of a chain broken
  float noise_on_wire = 0.0F;  // share of bytes that get disturbed
  bool crackles = false;       // the wires give a stray FF whenever they are turned round
  float rail_12v = 12.0F, rail_5v = 5.05F;
  bool computer_listens = true, loader = false, converter_works = true, switch_stuck = false;
  link::ResetCause cause = link::ResetCause::kPower;
  int saves = 0;
  uint32_t longest_step = 0;                                          // µs of simulated time
  float most_volts = 0.0F;                                            // that ever went through the head's own switch
  float worst_down_plus_jaw = -100.0F, worst_up_plus_tilt = -100.0F;  // degrees, of the real joints
  float worst_chin = -100.0F, worst_frill = -100.0F;                  // the same with half the turn
  // On the robot chin and frill meet the front legs so many degrees outside of what `guard` allows. With the shape of
  // the living animal it is 3 at the tightest place, elsewhere up to 7 for the chin and 9 for the frill (calculated,
  // good to half a degree). How hard they pressed there at most, in N·m at the joint
  float legs_beyond = 3.0F, pressed_legs = 0.0F;

 private:
  void pass(uint64_t microseconds);
  void physics();
  std::array<float, 2> between_legs(std::size_t joint) const;
  bool powered(std::size_t servo) const;
  void switch_moved();

  uint64_t clock_ = 0, physics_at_ = 0;
  bool rail_ = false, enabled_ = false;
  std::array<uint32_t, 2> baud_{1000000, 1000000};
  struct Byte {
    uint64_t at;
    uint8_t value;
  };
  std::array<std::deque<Byte>, 2> arriving_;
  Chance chance_;
  std::unique_ptr<Head> head_;
};

}  // namespace head::sim
