#include "trike/calibration.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "trike/link.hpp"

namespace trike {
namespace {

constexpr uint32_t kLayout = 1;  // raise it whenever Record or link::Calibration changes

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

uint32_t CalibrationStore::checksum(const Record& record) {
  return link::crc32(reinterpret_cast<const uint8_t*>(&record), offsetof(Record, checksum));
}

std::size_t CalibrationStore::place(std::size_t index, std::size_t copy) {
  return (copy * kStoredNodes + index) * sizeof(Record);
}

uint32_t CalibrationStore::load() {
  uint32_t damaged = 0;
  changed_ = 0;
  for (std::size_t i = 0; i < kStoredNodes; ++i) {
    Record best{};
    bool found = false;
    bool blank = true;
    unsigned newest = 0;  // copies that hold the newest record
    for (std::size_t copy = 0; copy < 2; ++copy) {
      Record r{};
      auto* bytes = reinterpret_cast<uint8_t*>(&r);
      board_.storage_read(place(i, copy), bytes, sizeof(r));
      if (std::all_of(bytes, bytes + sizeof(r), [](uint8_t b) { return b == 0xFF; })) continue;  // never written
      blank = false;
      const bool good = r.checksum == checksum(r) && r.layout == kLayout && r.calibration.node == i + 1;
      if (!good) continue;
      if (!found || r.generation > best.generation) {
        best = r;
        found = true;
        newest = 0;
      }
      if (r.generation == best.generation) ++newest;
    }
    if (!found) {
      best = Record{kLayout, 0, uncalibrated(static_cast<uint8_t>(i + 1)), 0};
      if (!blank) damaged |= 1U << i;
    } else if (newest < 2) {
      changed_ |= 1U << i;  // one copy is old or damaged: the next save repairs it
    }
    records_[i] = best;
  }
  return damaged;
}

void CalibrationStore::set(const link::Calibration& calibration) {
  const std::size_t i = calibration.node - 1U;
  records_[i].calibration = calibration;
  changed_ |= 1U << i;
}

void CalibrationStore::save() {
  saving_ = true;
  writing_ = false;
  index_ = 0;
  copy_ = 0;
}

CalibrationStore::Progress CalibrationStore::poll() {
  if (!saving_) return Progress::kIdle;
  if (board_.storage_busy()) return Progress::kBusy;
  Record& record = records_[index_];
  if (writing_) {  // a write has just ended: is it really there?
    writing_ = false;
    Record back{};
    board_.storage_read(place(index_, copy_), reinterpret_cast<uint8_t*>(&back), sizeof(back));
    if (std::memcmp(&back, &record, sizeof(back)) != 0) {
      saving_ = false;
      return Progress::kFailed;
    }
    if (++copy_ == 2) {
      changed_ &= ~(1U << index_);
      copy_ = 0;
      ++index_;
    }
  }
  while (index_ < kStoredNodes && (changed_ & 1U << index_) == 0) ++index_;
  if (index_ == kStoredNodes) {
    saving_ = false;
    return Progress::kDone;
  }
  Record& next = records_[index_];
  if (copy_ == 0) {
    next.layout = kLayout;
    ++next.generation;
    next.checksum = checksum(next);
  }
  board_.storage_write(place(index_, copy_), reinterpret_cast<const uint8_t*>(&next), sizeof(next));
  writing_ = true;
  return Progress::kBusy;
}

}  // namespace trike
