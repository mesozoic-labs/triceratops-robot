// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What was measured on each drive, and how it survives a power cut.
//
// A record belongs to a CAN ID, not to a slot, so the calibration of the hind leg stays valid when the leg moves from
// its stand to the robot. The records of all drives are one set with one checksum: a mix of old and new zeros would
// look sound and be wrong. The memory holds the set twice. A save first writes the copy that is not in use and reads it
// back, and only then the other one. So wherever the power is cut, also twice in a row, a whole set is left, old or
// new.
//
// Bench drives are not stored: a bench drive is changed often, and a stranger's zero or direction is worse than none.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "trike/board.hpp"
#include "trike/link_messages.hpp"
#include "trike/robot_config.hpp"

namespace trike {

inline constexpr uint8_t kStoredNodes = 12;  // CAN IDs 1 to 12

// The flags a calibration may carry. The others describe the present moment, not the drive.
inline constexpr uint8_t kCalibrationFlags = link::slot_flag::kZeroed | link::slot_flag::kDirectionConfirmed |
                                             link::slot_flag::kTorqueConfirmed | link::slot_flag::kMotionConfirmed |
                                             link::slot_flag::kModelMatches | link::slot_flag::kTimeoutConfirmed;

// What must be known before a drive may use its full limits.
inline constexpr uint8_t kCompleteFlags = link::slot_flag::kZeroed | link::slot_flag::kDirectionConfirmed |
                                          link::slot_flag::kTorqueConfirmed | link::slot_flag::kMotionConfirmed;

// A drive about which nothing is known.
link::Calibration uncalibrated(uint8_t node);

// False if a number in it cannot be true for this kind of drive. Numbers without their flag are not looked at.
bool plausible(const link::Calibration& calibration, const config::DriveModel& model);

class CalibrationStore {
 public:
  explicit CalibrationStore(Board& board) : board_(board) {}

  // Reads the memory. If a copy is damaged it returns how many are whole: 1, and that one is used, or 0.
  std::optional<unsigned> load();

  // The record of a CAN ID from 1 to kStoredNodes.
  const link::Calibration& of(uint8_t node) const { return set_.records[node - 1U]; }
  void set(const link::Calibration& calibration);  // in RAM only, until save()

  enum class Progress : uint8_t { kIdle, kBusy, kDone, kFailed };
  void save();      // starts writing what has changed. Until it is over, set() must not be called
  Progress poll();  // call once per cycle; kDone and kFailed are reported once

 private:
  struct Set {
    uint32_t layout;
    uint32_t number;  // counts the saves: the copy with the higher one is the newer
    std::array<link::Calibration, kStoredNodes> records;
    uint32_t checksum;
  };
  static_assert(sizeof(Set) == 492, "Set must have no padding");
  static_assert(sizeof(Set) <= kStorageHalf);

  static uint32_t checksum(const Set& set);

  Board& board_;
  Set set_{};
  bool changed_ = false;    // since it was loaded or saved
  std::size_t in_use_ = 1;  // the copy that holds the newest whole set
  bool saving_ = false;
  bool written_ = false;   // the word at at_, a moment ago
  std::size_t copy_ = 0;   // that is being written,
  std::size_t at_ = 0;     // and how far
  std::size_t whole_ = 0;  // copies that this save has finished
};

}  // namespace trike
