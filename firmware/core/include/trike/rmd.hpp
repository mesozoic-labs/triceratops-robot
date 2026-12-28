// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The language of MyActuator RMD drives on CAN, from the maker's "CAN BUS Motor Motion Protocol V4.4". The numbers in
// the comments are that manual's sections.
//
// Every frame has 8 bytes. A single command goes to 0x140 + ID and is answered from 0x240 + ID with the same first
// byte; its numbers are little-endian. The motion mode uses 0x400 + ID and 0x500 + ID, and is big-endian.
//
// This file speaks in rad, rad/s, A and N·m at the drive's output, with the drive's own sign. It knows nothing about
// joints or limits: those are the controller's business.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace trike::rmd {

inline constexpr float kPi = 3.14159265358979F;
inline constexpr float kDegree = kPi / 180.0F;

using Data = std::array<uint8_t, 8>;

enum class Command : uint8_t {
  kFunction = 0x20,          // 2.36  an index in byte 1 chooses what it does
  kReadGains = 0x30,         // 2.1
  kReadAcceleration = 0x42,  // 2.4
  kReadEncoder = 0x60,       // 2.6
  kReadEncoderRaw = 0x61,    // 2.7
  kReadEncoderZero = 0x62,   // 2.8
  kWriteZero = 0x63,         // 2.9   ROM
  kWriteZeroHere = 0x64,     // 2.10  ROM, works after a reset
  kReadMode = 0x70,          // 2.26
  kReset = 0x76,             // 2.27  the drive restarts and does not answer
  kShutDown = 0x80,          // 2.16  limp
  kStop = 0x81,              // 2.17  stops and then holds its place stiffly, so it is not a safe stop
  kReadAngle = 0x92,         // 2.11  many turns, 0.01 degree
  kReadAngleOneTurn = 0x94,  // 2.12
  kReadStatus1 = 0x9A,       // 2.13  temperature, voltage, errors
  kReadStatus2 = 0x9C,       // 2.14  temperature, current, speed, angle in whole degrees
  kReadStatus3 = 0x9D,       // 2.15  the three phase currents
  kTorque = 0xA1,            // 2.18
  kSpeed = 0xA2,             // 2.19
  kPosition = 0xA4,          // 2.20  has no torque limit in it
  kPositionForce = 0xA9,     // 2.23  the same with a torque limit, since protocol V4.3
  kReadRuntime = 0xB1,       // 2.30
  kReadVersion = 0xB2,       // 2.31
  kSetTimeout = 0xB3,        // 2.32  ROM
  kSetBaudrate = 0xB4,       // 2.33  ROM
  kReadModel = 0xB5,         // 2.34
  kSetActiveReply = 0xB6,    // 2.35  a drive that talks by itself stops answering: never used
};

// Index of command 0x20 (2.36).
enum class Function : uint8_t {
  kClearTurns = 1,
  kCanIdFilter = 2,
  kSendErrors = 3,
  kSaveTurns = 4,
  kSetCanId = 5,  // ROM, works after a reset
};

constexpr bool writes_rom(Command c) {
  return c == Command::kWriteZero || c == Command::kWriteZeroHere || c == Command::kSetTimeout ||
         c == Command::kSetBaudrate || c == Command::kFunction;
}

// --- to the drive ----------------------------------------------------------------------------------------------------
// Values are cut toward zero, not rounded, so a frame never asks for more than the number it was made from.

Data simple(Command command);                        // a command that carries nothing but its number
Data torque(float current);                          // 0xA1, A
Data speed(float velocity, uint8_t torque_percent);  // 0xA2, rad/s and % of the rated current
// 0xA4. A maximum speed of 0 would mean "no limit", so the smallest value ever sent is 1 degree per second.
Data position(float angle, float max_velocity);
// 0xA9. A torque limit of 0 would mean "no limit" here and in 0xA2, so the smallest value ever sent is 1 %. So would
// one above the stall current, but that is more than 255 % for both of our drives.
Data position_force(float angle, float max_velocity, uint8_t torque_percent);
Data function(Function index, uint32_t value);  // 0x20
// 0xB3. The drive cuts its output after this long without a frame. 0 would switch that off, so 0 becomes 1 ms.
Data set_timeout(uint32_t milliseconds);
Data set_baudrate(uint8_t index);  // 0xB4: 0 = 1 Mbit/s
// 0xB5: part 1, 2 or 3 of the name, 5 letters each. The table of 2.34 puts a flag of 1 into byte 1 and the part into
// byte 2, but beside byte 2 it writes "DATA[1] = index". The same misprint stands beside the torque limit in 2.23,
// where the worked example shows that the first column is right.
Data read_model(uint8_t part);

// --- from the drive --------------------------------------------------------------------------------------------------

inline Command command_of(const Data& data) { return static_cast<Command>(data[0]); }

// The answer to 0x9A.
struct Status1 {
  int8_t temperature;  // of the motor, degrees C
  bool brake_released;
  float voltage;
  uint16_t errors;  // link::drive_error
};

// The answer to 0x9C and to every motion command from 0xA1 to 0xA9.
struct Status2 {
  int8_t temperature;
  float current;   // A
  float velocity;  // rad/s, in steps of 1 degree per second
  float angle;     // rad, in steps of 1 degree: too coarse to control with
};

// A command read back, for the last check before it is sent. Fields its command does not have are 0.
struct Order {
  float current;           // A
  float velocity;          // rad/s: the speed itself in 0xA2, the highest speed in 0xA4 and 0xA9
  float angle;             // rad
  uint8_t torque_percent;  // of the rated current
};
Order read_order(const Data& data);  // 0xA1, 0xA2, 0xA4, 0xA9

float read_angle(const Data& data);  // 0x92, rad
Status1 read_status1(const Data& data);
Status2 read_status2(const Data& data);
uint32_t read_u32(const Data& data);  // bytes 4 to 7 of 0xB1 (ms), 0xB2 (date yyyymmdd) and 0xB3 (ms)
uint8_t read_mode(const Data& data);  // 0x70: 1 torque, 2 speed, 3 position

// The answer to 0xB5. Since V4.4 it brings five letters and tells which ones. The manuals before described an answer of
// seven letters without a number, as the open-source driver myactuator_rmd reads it. Such a drive has told its whole
// name then. A letter that cannot be printed becomes a space.
struct NamePart {
  uint8_t first;  // place of the first letter in the name
  uint8_t count;  // 0: the answer makes no sense
  bool whole;     // no more will come
  std::array<char, 7> letters;
};
NamePart read_name(const Data& data);

// --- motion mode (section 4) -----------------------------------------------------------------------------------------
// The drive computes torque = kp (p - actual) + kd (v - actual) + t by itself, far faster than the bus could.
//
// The numbers are fractions of a full scale, and the manual contradicts itself about four of the five full scales:
//
//   position  +-12.5 rad in the worked example (4.4), +-12.566 in the table (4.2) and the note for V4.4
//   kp        500 in the Chinese text and the example, 1000 in the English text
//   kd        5 in both texts, 50 in the example and in the revision note for V4.4
//   torque    +-24 N·m up to V4.3, the motor's own maximum torque since V4.4
//   velocity  +-45 rad/s everywhere
//
// So the scales are measured on the bench and come from the calibration. Until then this mode stays locked.
struct MotionScale {
  float position;  // full scale is +- this, rad
  float velocity;  // +- rad/s
  float torque;    // +- N·m
  float kp;        // 0 to this, N·m/rad
  float kd;        // 0 to this, N·m·s/rad
};

inline constexpr float kPositionScales[] = {12.5F, 12.566F};
inline constexpr float kVelocityScale = 45.0F;
inline constexpr float kKpScales[] = {500.0F, 1000.0F};
inline constexpr float kKdScales[] = {5.0F, 50.0F};
inline constexpr float kTorqueScaleBeforeV44 = 24.0F;

struct Motion {
  float position;
  float velocity;
  float torque;
  float kp;
  float kd;
};

struct MotionReply {
  uint8_t node;
  float position;
  float velocity;
  float torque;
};

// A number beyond its full scale is cut off there, so the terms no longer add up to what was meant. fit() cuts them
// first: then the torque can be worked out and brought within its limit before the frame is written.
Motion fit(const Motion& motion, const MotionScale& scale);
Data motion(const Motion& motion, const MotionScale& scale);
Motion read_motion(const Data& data, const MotionScale& scale);  // the same frame, read back
MotionReply read_motion_reply(const Data& data, const MotionScale& scale);

// --- models ----------------------------------------------------------------------------------------------------------

enum class Model : uint8_t { kUnknown, kX4, kX6P20_50, kX6P20_60, kX6 };

struct ModelFacts {
  char size;            // '4' or '6', as in RMD-X4
  float rated_current;  // A rms, the 100 % of the torque limits in 0xA2 and 0xA9. Maker's data sheets
  float peak_torque;    // N·m. Maker's data sheets
};

// What the drive's own name says. The manual does not list the names, so this looks for "X4" and "X6" and for the
// torque class. kX6 is an X6 whose class is not in the name: it gets the numbers of the weaker one.
Model identify(const char* name);
const ModelFacts& facts(Model model);

}  // namespace trike::rmd
