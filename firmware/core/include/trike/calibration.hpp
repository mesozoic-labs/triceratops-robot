// What was measured on each drive, and how it survives a power cut.
//
// A record belongs to a CAN ID, not to a slot, so the calibration of the hind leg stays valid when the leg moves from
// its stand to the robot. Each record is stored twice with its own checksum. Both copies are written and read back
// before a save counts as done, so a power cut in the middle leaves at least one good copy.
//
// Bench drives are not stored: a bench drive is changed often, and a stranger's zero or direction is worse than none.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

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

  // Reads the memory. Returns the CAN IDs (bit 0 = ID 1) whose record was damaged in both copies.
  uint32_t load();

  // The record of a CAN ID from 1 to kStoredNodes.
  const link::Calibration& of(uint8_t node) const { return records_[node - 1U].calibration; }
  void set(const link::Calibration& calibration);  // in RAM only, until save()

  enum class Progress : uint8_t { kIdle, kBusy, kDone, kFailed };
  void save();      // starts writing what has changed
  Progress poll();  // call once per cycle; kDone and kFailed are reported once

 private:
  struct Record {
    uint32_t layout;
    uint32_t generation;  // counts the saves of this record
    link::Calibration calibration;
    uint32_t checksum;
  };
  static_assert(sizeof(Record) == 52, "Record must have no padding");

  static uint32_t checksum(const Record& record);
  static std::size_t place(std::size_t index, std::size_t copy);

  Board& board_;
  std::array<Record, kStoredNodes> records_{};
  uint32_t changed_ = 0;  // a bit for each record that differs from the memory
  bool saving_ = false;
  bool writing_ = false;
  std::size_t index_ = 0;
  std::size_t copy_ = 0;
};

}  // namespace trike
