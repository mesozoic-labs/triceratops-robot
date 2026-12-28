// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// A MyActuator drive as this project understands it: it speaks protocol V4.4 with its quirks, gets warm, and turns
// current into torque. It reads and writes the bytes with its own code, so that a mistake in the firmware's does not
// hide itself. What nobody has measured yet is random, and belongs to Truth.
//
// Section numbers are those of the maker's "CAN BUS Motor Motion Protocol V4.4".
#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <random>
#include <string>

#include "can_bus.hpp"
#include "real.hpp"
#include "trike/robot_config.hpp"

namespace sim {

// What a builder has to find out about a drive, and what the bench tools must find.
struct Truth {
  std::string name = "X4-P36-36-E-L";  // answer to 0xB5. The real names are not known yet
  bool short_name = false;             // tells it as before V4.4: the first seven letters at once
  bool only_first_part = false;        // takes byte 1 for the index, as a misprint in 2.34 says
  double direction = 1.0;              // +1: counts up when the output turns anticlockwise, seen from the output side
  double zero = 0.0;                   // its angle when the output, or the joint, is at zero, rad
  double torque_per_amp = 1.8;         // N·m at the output per amp as the drive counts them
  double inertia = 0.0106;             // of the rotor, seen at the output, kg·m2
  double friction = 0.4;               // N·m
  double damping = 0.03;               // N·m·s/rad
  double command_delay = 0.0008;       // from the end of a command on the bus to the first torque, s
  double reply_delay = 0.00015;        // from the end of a command to the answer, s
  double motion_turns = 0.0;           // whole turns that the motion mode counts more than 0x92
  double motion_position = 12.5;       // full scales of the motion mode (4.2 and 4.4 of the manual disagree)
  double motion_velocity = 45.0;
  double motion_torque = 30.0;
  double motion_kp = 500.0;
  double motion_kd = 5.0;
  bool timeout_echo = true;   // answer to 0xB3: the command again (text of 2.32) or zeros (its example)
  bool timeout_works = true;  // false: it goes on for ever, whatever 0xB3 says
  int unknown_command = -1;   // it ignores this one, as an older drive firmware might. 0x400: the motion mode
  bool deaf = false;          // it answers questions only. It goes on with its last order and does not let go either
  bool angle_stuck = false;   // a broken encoder: the drive steers by the angle of that moment, and tells no other
  bool speed_stuck = false;   // the same for its speed
  double speed_told = 1.0;    // times its speed is what it tells. -1: the other sign
  double rom_time = 0.0;      // s it hears nothing while it writes its ROM. Estimated: the manual does not mention it
  bool rom_first = false;     // it writes first and answers then, or the other way round
};

struct DriveType {
  const trike::config::DriveModel& data;  // robot.yaml
  double rated_current;                   // A rms, 100 % of the torque limits (maker)

  // Fitted to the maker's endurance table: estimated.
  double winding_heat;     // J/K
  double case_heat;        // J/K
  double winding_to_case;  // K/W
  double case_to_air;      // K/W
};
const DriveType& x4();
const DriveType& x6();
bool is_x6(const trike::config::DriveModel& model);

Truth random_truth(std::mt19937& random, bool x6_drive);

class VirtualDrive {
 public:
  VirtualDrive(const DriveType& type, const Truth& truth, int node) : type_(type), truth_(truth), node_(node) {}

  // Power, protection and heat. Call it once per step of the physics.
  void supply(double volts, double step);

  // The torque on the output, anticlockwise positive, for the output's true angle and speed.
  double torque(double output_angle, double output_speed, double now, double step);

  // A frame has reached it. True if it answers, at the time answers_at().
  bool receive(uint32_t id, const Bytes& data, double now, uint32_t& reply_id, Bytes& reply);
  double answers_at(double now) const;

  // --- for the person at the controls ---
  bool plugged = true;
  bool hears = true;  // false: its CAN wire is broken, but it has power
  void set_errors(uint16_t bits) { errors_ = bits; }
  void set_temperature(double degrees) { winding_ = case_ = side_ = degrees; }
  void set_node(int node) { node_ = node; }
  double heat_speed = 1.0;  // how much faster than in life it warms up
  Real real;                // what the plain model leaves out

  bool powered() const { return powered_; }
  bool limp() const { return mode_ == Mode::kLimp; }
  int node() const { return node_; }
  double temperature() const { return winding_; }
  double told_temperature() const {
    const double there = real.sensor_share * winding_ + (1.0 - real.sensor_share) * case_;
    return 25.0 + real.sensor_moves * (there - 25.0) + real.sensor;
  }
  double air() const { return air_; }
  double case_temperature() const { return case_; }
  double power_used() const { return power_used_; }  // W from the supply, negative while it brakes
  double last_torque() const { return torque_; }     // drive sign
  uint32_t timeout_ms() const { return timeout_ms_; }
  unsigned rom_writes() const { return rom_writes_; }
  const Truth& truth() const { return truth_; }
  Truth& truth() { return truth_; }
  const DriveType& type() const { return type_; }

 private:
  enum class Mode : uint8_t { kLimp, kTorque, kSpeed, kPosition, kMotion, kHold };
  struct Order {
    double when = 0.0;
    Mode mode = Mode::kLimp;
    double torque = 0.0, speed = 0.0, angle = 0.0, kp = 0.0, kd = 0.0, limit = 0.0;
  };

  void obey(const Order& order, double now);
  void go_limp();
  void write_rom(double now);
  double per_amp() const;  // N·m for each ampere that it counts, now
  Bytes status2(uint8_t command) const;
  double percent_limit(uint8_t percent) const;

  const DriveType& type_;
  Truth truth_;
  int node_;
  int next_node_ = 0;  // takes effect at the next start (2.36), 0 if there is none

  bool powered_ = false;
  double boot_left_ = 0.0;
  double volts_ = 0.0;
  double turns_ = 0.0;       // whole turns forgotten at a start, rad
  double last_angle_ = 0.0;  // before the power went
  bool forget_turns_ = false;

  Mode mode_ = Mode::kLimp;
  double hold_at_ = NAN;  // where it stood when it was told to let go, for one that holds its place instead
  Order order_;
  std::deque<Order> coming_;
  double last_frame_ = 0.0;
  uint32_t timeout_ms_ = 0;  // 0: the protection is off, as the manual says for a new drive
  unsigned rom_writes_ = 0;
  double rom_busy_until_ = 0.0;
  double rom_zero_ = 0.0;
  double next_zero_ = 0.0;  // as well (2.9, 2.10)

  double angle_ = 0.0;  // as the drive counts it
  double told_speed_ = 0.0;
  double speed_ = 0.0;
  double torque_ = 0.0;
  double ramp_ = 0.0;  // of its own speed loop
  double integral_ = 0.0;
  double power_used_ = 0.0;
  double run_time_ = 0.0;
  uint16_t errors_ = 0;
  double winding_ = 25.0;
  double case_ = 25.0;
  double side_ = 25.0;
  double air_ = 25.0;
  double heat_time_ = 0.0;                // s of the slow things, heat_speed times as fast
  mutable std::mt19937 dice_{20260101U};  // for noise and jitter alone, so that the rest stays as the seed drew it
};

}  // namespace sim
