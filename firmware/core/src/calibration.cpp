// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "trike/calibration.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "trike/link.hpp"

namespace trike {
namespace {

constexpr uint32_t kLayout = 2;    // raise it whenever Set or link::Calibration changes
constexpr std::size_t kWord = 4;   // bytes that are written at a time
constexpr int kWordsPerCycle = 8;  // to read and compare. A Teensy needs up to 15 us for each byte

bool between(float value, float low, float high) { return value >= low && value <= high; }  // false for NaN

}  // namespace

link::Calibration uncalibrated(uint8_t node) {
  link::Calibration c{};
  c.node = node;
  c.direction = 1;
  return c;
}

bool plausible(const link::Calibration& c, const config::DriveModel& model) {
  namespace flag = link::slot_flag;
  if (c.direction != 1 && c.direction != -1) return false;
  if ((c.flags & flag::kZeroed) != 0 && !between(c.drive_zero, -1000.0F, 1000.0F)) return false;
  // Per rms amp or per peak amp: the second is 0.71 of the first. The rest is room for a real drive's spread.
  if ((c.flags & flag::kTorqueConfirmed) != 0 &&
      !between(c.torque_per_amp, 0.5F * model.torque_per_amp_rms, 1.3F * model.torque_per_amp_rms)) {
    return false;
  }
  if ((c.flags & flag::kMotionConfirmed) != 0) {
    // Every reading of the manual lies well inside these ranges.
    if (!between(c.motion_position_range, 12.0F, 13.0F) || !between(c.motion_velocity_range, 30.0F, 60.0F) ||
        !between(c.motion_torque_range, 0.3F * model.peak_torque, 2.0F * model.peak_torque) ||
        !between(c.motion_kp_max, 400.0F, 1200.0F) || !between(c.motion_kd_max, 4.0F, 60.0F)) {
      return false;
    }
  }
  return true;
}

uint32_t CalibrationStore::checksum(const Set& set) {
  return link::crc32(reinterpret_cast<const uint8_t*>(&set), offsetof(Set, checksum));
}

std::optional<unsigned> CalibrationStore::load() {
  set_ = Set{};
  set_.layout = kLayout;
  for (uint8_t i = 0; i < kStoredNodes; ++i) set_.records[i] = uncalibrated(static_cast<uint8_t>(i + 1U));
  set_.checksum = checksum(set_);
  changed_ = false;
  unsigned whole = 0;
  unsigned damaged = 0;
  for (std::size_t copy = 0; copy < 2; ++copy) {
    Set read{};
    auto* bytes = reinterpret_cast<uint8_t*>(&read);
    board_.storage_read(copy * kStorageHalf, bytes, sizeof(read));
    if (std::all_of(bytes, bytes + sizeof(read), [](uint8_t b) { return b == 0xFF; })) continue;  // never written
    if (read.layout != kLayout || read.checksum != checksum(read)) {
      ++damaged;
      continue;
    }
    if (whole++ > 0 && read.number <= set_.number) continue;
    set_ = read;
    in_use_ = copy;
  }
  if (damaged == 0) return std::nullopt;
  return whole;
}

void CalibrationStore::set(const link::Calibration& calibration) {
  set_.records[calibration.node - 1U] = calibration;
  changed_ = true;
}

void CalibrationStore::save() {
  if (changed_) {
    ++set_.number;
    set_.checksum = checksum(set_);
    changed_ = false;
  }
  saving_ = true;
  written_ = false;
  copy_ = 1 - in_use_;
  at_ = 0;
  whole_ = 0;
}

// Goes through both copies word by word. What is right already is not written again.
CalibrationStore::Progress CalibrationStore::poll() {
  if (!saving_) return Progress::kIdle;
  if (board_.storage_busy()) return Progress::kBusy;
  for (int i = 0; i < kWordsPerCycle; ++i) {
    const uint8_t* wanted = reinterpret_cast<const uint8_t*>(&set_) + at_;
    uint8_t there[kWord];
    board_.storage_read(copy_ * kStorageHalf + at_, there, kWord);
    if (std::memcmp(there, wanted, kWord) != 0) {
      if (written_) {  // it did not take what was written
        saving_ = false;
        return Progress::kFailed;
      }
      board_.storage_write(copy_ * kStorageHalf + at_, wanted, kWord);
      written_ = true;
      return Progress::kBusy;
    }
    written_ = false;
    at_ += kWord;
    if (at_ < sizeof(Set)) continue;
    in_use_ = copy_;  // whole
    copy_ = 1 - copy_;
    at_ = 0;
    if (++whole_ < 2) continue;
    saving_ = false;
    return Progress::kDone;
  }
  return Progress::kBusy;
}

}  // namespace trike
