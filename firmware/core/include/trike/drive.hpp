// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// One drive: what it last said, what it is told, and the translation between its own angle and current and the joint's.
// It decides nothing. The controller does.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "trike/board.hpp"
#include "trike/calibration.hpp"
#include "trike/link_messages.hpp"
#include "trike/rmd.hpp"
#include "trike/robot_config.hpp"

namespace trike {

// Joint units and signs, as in link::SlotCommand.
struct Target {
  link::Mode mode = link::Mode::kIdle;
  float position = 0.0F;
  float velocity = 0.0F;
  float torque = 0.0F;
  float kp = 0.0F;
  float kd = 0.0F;
};

// s that a drive may hear nothing while it writes its ROM, before or after it answers. The manual does not say how
// long: estimated.
inline constexpr float kRomTime = 0.3F;

struct Limits {
  float torque;    // N·m at the joint
  float velocity;  // rad/s
};

class Drive {
 public:
  void assign(const config::Slot& slot, const link::Calibration& calibration);

  // --- answers from the bus ---
  void on_answer(const rmd::Data& data, uint64_t when);         // from 0x240 + ID
  void on_motion_answer(const rmd::Data& data, uint64_t when);  // from 0x500 + ID

  // What a frame is for. Each kind waits for its own answer.
  enum class Purpose : uint8_t { kCommand, kAngle, kOther };

  // Notes that a frame went out, and counts the last one of its kind as missed if it is still unanswered.
  void on_sent(uint8_t first_byte, Purpose purpose, uint64_t when);

  // Forgets what a power cut may have changed. All of it is asked for again.
  void forget();

  // --- who it is ---
  bool has(uint32_t flag) const { return (calibration.flags & flag) != 0; }
  bool is_bench() const { return slot->kind == config::Kind::Bench; }
  bool name_known() const { return name_parts == 0x07; }  // or it will not say more
  uint8_t next_name_part();                               // which one to ask for, 0 if it does not answer that question
  bool model_matches() const;
  // It may hear nothing while it writes its ROM. It is back when it has answered a question after that.
  bool hears() const { return angle_time > rom_written; }
  bool has_twin() const { return doubles >= 3; }  // another drive has the same CAN ID and answers too
  bool complete() const { return (calibration.flags & kCompleteFlags) == kCompleteFlags; }
  const config::DriveModel& data() const;  // the row of robot.yaml that fits it
  Limits limits() const;
  float first_torque() const;  // N·m, until it is measured, and for the first command after ARM

  // --- translation ---
  float sign() const { return static_cast<float>(slot->sign * calibration.direction); }
  float joint_angle(float drive_angle) const;
  float drive_angle(float joint_angle) const;      // the other way
  float difference(float one, float other) const;  // of two drive angles, without whole turns for a joint
  float torque_per_amp() const;                    // N·m per amp as the drive counts them
  // Where it is now: the last angle, carried on with the last speed for the few milliseconds since.
  float angle_at(uint64_t now) const;
  float position(uint64_t now) const { return joint_angle(angle_at(now)); }
  float joint_velocity() const { return sign() * velocity; }
  float joint_torque() const { return sign() * current * torque_per_amp(); }
  rmd::MotionScale motion_scale() const;
  // On the bench a drive may turn further than the motion mode can count. Then this board has to control it.
  bool in_motion_range(float drive_angle) const;

  const config::Slot* slot = nullptr;
  link::Calibration calibration{};

  // What it said, in its own sign.
  bool online = false;
  uint64_t online_since = 0;
  uint64_t last_answer = 0;
  uint64_t sent = 0;      // the last command
  uint64_t received = 0;  // the last answer to a command
  uint64_t obeyed = 0;    // the same without the command to let go
  uint16_t missed = 0;
  float angle = 0.0F;     // rad
  float velocity = 0.0F;  // rad/s
  float current = 0.0F;   // A
  uint64_t angle_time = 0;
  uint64_t velocity_time = 0;
  float angle_jump = 0.0F;  // how far an angle was from where it should have been, rad. The worst since the last look
  float angle_mismatch = 0.0F;  // between the two ways of reading it, rad
  bool contradicts = false;     // since arming its speed has not fitted its angle, so nobody may brake by it
  float voltage = NAN;
  int8_t temperature = 0;
  uint16_t errors = 0;
  uint64_t status_time = 0;  // when it last told its errors
  uint64_t rom_written = 0;  // when it last confirmed a command that writes its ROM
  bool limp_confirmed = false;
  uint8_t limp_requests = 0;   // sent since it was last told to go limp
  uint64_t limp_wanted = 0;    // since when it has been speaking without confirming that
  uint8_t status_answers = 0;  // to the last question for its condition
  uint8_t doubles = 0;         // so many of these questions in a row got more than one answer

  std::array<char, 16> name{};
  uint8_t name_parts = 0;  // a bit for each third of the name that has arrived
  uint8_t name_tries = 0;  // questions for it since the drive has been there
  rmd::Model model = rmd::Model::kUnknown;

  enum class TimeoutAnswer : uint8_t { kNone, kEcho, kOther };
  TimeoutAnswer timeout_answer = TimeoutAnswer::kNone;

  bool motion_in_use = false;    // the angle now comes from the motion mode, and 0x92 only checks it
  bool motion_answered = false;  // since it was last cleared
  float motion_angle = 0.0F;
  uint64_t motion_time = 0;

  // What it is told.
  bool active = false;  // takes part in this run
  Target from;          // the interpolation starts here
  Target goal;          // and ends here: the computer's last command
  Target target;        // now, after every limit
  float applied_torque = 0.0F;
  float pushes = 0.0F;    // which way, by its sign
  float ramp = 0.0F;      // on the rig: follows the torque, see follow() in controller_drives.cpp
  uint64_t followed = 0;  // when the joint was last near its target, or had torque to spare

 private:
  std::array<uint8_t, 3> awaited_{};  // for each purpose the first byte of the answer still to come, 0 for none
};

// The first byte is the ID in a motion-mode answer, so on_sent gets this instead.
inline constexpr uint8_t kMotionFrame = 0xFF;

}  // namespace trike
