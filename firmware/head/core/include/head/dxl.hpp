// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The language of the servos: DYNAMIXEL Protocol 2.0. https://emanual.robotis.com/docs/en/dxl/protocol2/
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace head::dxl {

inline constexpr uint8_t kEverybody = 0xFE;  // everybody obeys, nobody answers (except to a ping)
inline constexpr float kStepsPerDegree = 4096.0F / 360.0F;
inline constexpr float kDegreesPerSecond = 0.229F * 6.0F;      // one unit of speed (0.229 turns per minute)
inline constexpr float kDegreesPerSecond2 = 214.577F / 10.0F;  // one unit of acceleration (214.577 rev/min²)
inline constexpr int kFullDrive = 885;                         // one unit of drive (PWM) is 1/885

enum class Instruction : uint8_t {
  kPing = 0x01,
  kRead = 0x02,
  kWrite = 0x03,
  kReboot = 0x08,
  kStatus = 0x55,
  kSyncRead = 0x82,
  kSyncWrite = 0x83,
};

// Places in the servo's memory. EEPROM (below 64) can be written only while the torque is off.
enum class Register : uint16_t {
  kModel = 0,                  // 2 bytes
  kFirmware = 6,               // 1
  kId = 7,                     // 1
  kBaud = 8,                   // 1
  kReturnDelay = 9,            // 1, times 2 µs
  kDriveMode = 10,             // 1
  kOperatingMode = 11,         // 1
  kShadowId = 12,              // 1
  kHomingOffset = 20,          // 4
  kTemperatureLimit = 31,      // 1
  kPwmLimit = 36,              // 2
  kCurrentLimit = 38,          // 2, not in the XC430
  kVelocityLimit = 44,         // 4
  kMaxPosition = 48,           // 4
  kMinPosition = 52,           // 4
  kStartup = 60,               // 1. Only from version 45 of the servo's own program on, the small ones from 46 on
  kShutdown = 63,              // 1
  kTorque = 64,                // 1
  kLed = 65,                   // 1
  kStatusLevel = 68,           // 1
  kHardwareError = 70,         // 1
  kPositionGain = 84,          // 2
  kBusWatchdog = 98,           // 1, times 20 ms
  kGoalPwm = 100,              // 2
  kGoalCurrent = 102,          // 2, not in the XC430
  kProfileAcceleration = 108,  // 4
  kProfileVelocity = 112,      // 4
  kGoalPosition = 116,         // 4
  kTick = 120,                 // 2, its own clock in ms, 0 to 32767. Then its motion (2), PWM (2), current or load (2),
                               // speed (4) and position (4)
  kPresentVoltage = 144,       // 2, 0.1 V. Then the temperature, 1
};

enum class Mode : uint8_t { kPosition = 3, kPositionWithCurrent = 5 };

uint16_t crc16(const uint8_t* data, std::size_t size);

// One instruction, ready to send.
class Request {
 public:
  Request(uint8_t id, Instruction instruction);
  Request& byte(uint8_t value);
  Request& number(uint32_t value, std::size_t bytes);  // low byte first
  Request& place(Register at) { return number(static_cast<uint32_t>(at), 2); }

  // Doubles what looks like the start of a packet, writes length and checksum. Call it once, at the end.
  void finish();

  const uint8_t* data() const { return bytes_.data(); }
  std::size_t size() const { return size_; }

 private:
  std::array<uint8_t, 160> bytes_{};
  std::size_t size_ = 0;
};

inline constexpr uint8_t kNoSuchPlace = 7;  // the error if nothing stands there, or if it cannot be written now

struct Reply {
  uint8_t id = 0;
  uint8_t error = 0;  // bits 0 to 6: what was wrong with the instruction. Bit 7: see kHardwareError
  std::array<uint8_t, 32> data{};
  std::size_t size = 0;

  uint32_t number(std::size_t at, std::size_t bytes) const;
  int32_t signed_number(std::size_t at, std::size_t bytes) const;
};

// Finds replies in the bytes that arrive. Anything broken is skipped.
class ReplyReader {
 public:
  bool feed(uint8_t byte);  // true: reply() is new
  const Reply& reply() const { return reply_; }

 private:
  bool finish();

  std::array<uint8_t, 64> bytes_{};
  std::size_t size_ = 0;
  std::size_t whole_ = 0;
  Reply reply_{};
};

}  // namespace head::dxl
