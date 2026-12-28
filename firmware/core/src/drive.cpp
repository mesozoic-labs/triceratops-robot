// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "trike/drive.hpp"

#include <algorithm>
#include <cstring>

namespace trike {
namespace {

// Questions for its name, one every 32 ms, until a drive counts as one that does not tell it. Three would be enough.
constexpr uint8_t kNameTries = 20;

float seconds(uint64_t from, uint64_t to) { return to > from ? static_cast<float>(to - from) * 1e-6F : 0.0F; }

// For a drive whose model nobody knows: the weakest and slowest of the table, and the largest torque per amp, so that a
// torque asked for is never exceeded.
constexpr config::DriveModel cautious_model() {
  config::DriveModel m = config::kDrives[0];
  for (const config::DriveModel& other : config::kDrives) {
    m.peak_torque = std::min(m.peak_torque, other.peak_torque);
    m.speed_limit = std::min(m.speed_limit, other.speed_limit);
    m.torque_per_amp_rms = std::max(m.torque_per_amp_rms, other.torque_per_amp_rms);
    m.torque_range = std::min(m.torque_range, other.torque_range);
    m.rig_torque = std::min(m.rig_torque, other.rig_torque);
    m.rig_jump = std::min(m.rig_jump, other.rig_jump);
    m.rig_first_torque = std::min(m.rig_first_torque, other.rig_first_torque);
  }
  return m;
}
constexpr config::DriveModel kCautiousModel = cautious_model();

// Finds "X4" or "X6" in the table's own names.
const config::DriveModel* row_of(char size) {
  const char part[] = {'X', size, '\0'};
  for (const config::DriveModel& row : config::kDrives) {
    if (std::strstr(row.sku, part) != nullptr) return &row;
  }
  return nullptr;
}

}  // namespace

void Drive::assign(const config::Slot& new_slot, const link::Calibration& new_calibration) {
  *this = Drive{};
  slot = &new_slot;
  calibration = new_calibration;
}

void Drive::forget() {
  name = {};
  name_parts = 0;
  name_tries = 0;
  model = rmd::Model::kUnknown;
  timeout_answer = TimeoutAnswer::kNone;
  errors = 0;
  status_time = 0;
  angle_time = 0;
  velocity = 0.0F;
  current = 0.0F;
  limp_confirmed = false;
  limp_requests = 0;
  limp_wanted = 0;
  status_answers = 0;
  doubles = 0;
}

uint8_t Drive::next_name_part() {
  if (++name_tries > kNameTries) {  // make do with what has come. A name that is no name needs a person, see below
    name_parts = 0x07;
    model = rmd::identify(name.data());
    return 0;
  }
  uint8_t part = 1;
  while ((name_parts & 1U << (part - 1U)) != 0) ++part;
  return part;
}

void Drive::on_sent(uint8_t first_byte, Purpose purpose, uint64_t when) {
  uint8_t& awaited = awaited_[static_cast<std::size_t>(purpose)];
  if (awaited != 0) ++missed;
  awaited = online ? first_byte : uint8_t{0};  // nobody expects an answer from a drive without power
  if (purpose == Purpose::kCommand) sent = when;
  if (first_byte == static_cast<uint8_t>(rmd::Command::kReadStatus1)) {
    doubles = status_answers > 1 ? static_cast<uint8_t>(std::min(doubles + 1, 200)) : uint8_t{0};
    status_answers = 0;
  }
}

void Drive::on_answer(const rmd::Data& data, uint64_t when) {
  last_answer = when;
  bool asked = false;
  for (std::size_t i = 0; i < awaited_.size(); ++i) {
    if (awaited_[i] != data[0]) continue;
    asked = true;
    awaited_[i] = 0;
    if (i != static_cast<std::size_t>(Purpose::kCommand)) break;
    received = when;
    if (data[0] != static_cast<uint8_t>(rmd::Command::kShutDown)) obeyed = when;
    break;
  }
  if (rmd::writes_rom(rmd::command_of(data))) rom_written = when;
  switch (rmd::command_of(data)) {
    case rmd::Command::kReadAngle: {
      const float now = rmd::read_angle(data);
      const float elapsed = seconds(angle_time, when);
      if (motion_in_use) {
        angle_mismatch = std::fabs(difference(now, angle + velocity * elapsed));
        break;
      }
      if (angle_time != 0 && elapsed > 0.0F) {
        // Only the motion commands report a speed. While the drive is limp it comes from the angle itself.
        const float moved = difference(now, angle);
        if (seconds(velocity_time, when) > config::kDriveStale) velocity = moved / elapsed;
        angle_jump = std::max(angle_jump, std::fabs(moved - velocity * elapsed));  // two answers may come in one cycle
      }
      angle = now;
      angle_time = when;
      break;
    }
    case rmd::Command::kReadStatus1: {
      const rmd::Status1 s = rmd::read_status1(data);
      temperature = s.temperature;
      voltage = s.voltage;
      errors = s.errors;
      status_time = when;
      status_answers = static_cast<uint8_t>(std::min(status_answers + 1, 200));
      break;
    }
    case rmd::Command::kReadStatus2:
    case rmd::Command::kTorque:
    case rmd::Command::kSpeed:
    case rmd::Command::kPosition:
    case rmd::Command::kPositionForce: {
      const rmd::Status2 s = rmd::read_status2(data);
      temperature = s.temperature;
      current = s.current;
      velocity = s.velocity;
      velocity_time = when;
      break;
    }
    case rmd::Command::kShutDown:
      limp_confirmed = true;
      current = 0.0F;
      break;
    case rmd::Command::kReadModel: {
      const rmd::NamePart part = rmd::read_name(data);
      const auto arrived = static_cast<uint8_t>(part.count == 0 ? 0U : part.whole ? 7U : 1U << part.first / 5U);
      if (!asked || (arrived & ~name_parts) == 0) break;  // another motor's name, or nothing new
      std::copy_n(part.letters.begin(), part.count, name.begin() + part.first);
      name_parts |= arrived;
      if (name_known()) model = rmd::identify(name.data());
      break;
    }
    case rmd::Command::kSetTimeout:
      // The manual says that the answer repeats the command. Its worked example (2.32) shows zeros instead.
      timeout_answer = rmd::read_u32(data) == static_cast<uint32_t>(std::lround(config::kDriveTimeout * 1000.0F))
                           ? TimeoutAnswer::kEcho
                           : TimeoutAnswer::kOther;
      break;
    default: break;
  }
}

void Drive::on_motion_answer(const rmd::Data& data, uint64_t when) {
  last_answer = when;
  if (awaited_[static_cast<std::size_t>(Purpose::kCommand)] == kMotionFrame) {
    awaited_[static_cast<std::size_t>(Purpose::kCommand)] = 0;
    received = obeyed = when;
  }
  const rmd::MotionReply r = rmd::read_motion_reply(data, motion_scale());
  if (!motion_in_use) {  // an answer to the question before arming. The output may turn, so its speed counts
    motion_answered = true;
    motion_angle = r.position;
    motion_time = when;
    angle_mismatch = std::fabs(difference(r.position, angle + velocity * seconds(angle_time, when)));
    return;
  }
  if (angle_time != 0) {
    angle_jump = std::max(angle_jump, std::fabs(r.position - angle - r.velocity * seconds(angle_time, when)));
  }
  angle = r.position;
  velocity = r.velocity;
  current = r.torque / torque_per_amp();
  angle_time = when;
  velocity_time = when;
}

bool Drive::model_matches() const {
  if (!name_known()) return false;
  // A name the firmware does not know, or no name at all, counts only if a person has read the label.
  if (model == rmd::Model::kUnknown) return has(link::slot_flag::kModelMatches);
  return slot->drive == config::kAnyDrive || row_of(rmd::facts(model).size) == &config::kDrives[slot->drive];
}

const config::DriveModel& Drive::data() const {
  if (slot->drive != config::kAnyDrive) return config::kDrives[slot->drive];
  const config::DriveModel* row = model == rmd::Model::kUnknown ? nullptr : row_of(rmd::facts(model).size);
  return row != nullptr ? *row : kCautiousModel;
}

float Drive::first_torque() const { return is_bench() ? data().rig_first_torque : config::kBringupTorque; }

Limits Drive::limits() const {
  if (!complete()) return {first_torque(), config::kBringupSpeed};
  const config::DriveModel& row = data();
  const float peak = std::min(row.peak_torque, rmd::facts(model).peak_torque);
  return {std::min(is_bench() ? row.rig_torque : slot->torque_limit, peak), row.speed_limit};
}

float Drive::torque_per_amp() const {
  // Until it is measured nobody knows whether the drive counts rms or peak amps. The rms number is the larger one, so
  // the torque that arrives is then the one asked for or 0.71 of it, never more.
  return has(link::slot_flag::kTorqueConfirmed) ? calibration.torque_per_amp : data().torque_per_amp_rms;
}

float Drive::joint_angle(float drive_angle) const {
  const float zero = has(link::slot_flag::kZeroed) ? calibration.drive_zero : 0.0F;
  const float joint = sign() * (drive_angle - zero);
  // A drive may count whole turns differently after a power cut. A joint moves less than one turn, so leave them out.
  return is_bench() ? joint : std::remainder(joint, 2.0F * rmd::kPi);
}

float Drive::drive_angle(float joint_angle) const {
  const float zero = has(link::slot_flag::kZeroed) ? calibration.drive_zero : 0.0F;
  return zero + sign() * joint_angle;
}

float Drive::angle_at(uint64_t now) const {
  return angle + velocity * std::min(seconds(angle_time, now), config::kDriveStale);
}

float Drive::difference(float one, float other) const {
  return is_bench() ? one - other : std::remainder(one - other, 2.0F * rmd::kPi);
}

bool Drive::in_motion_range(float drive_angle) const {
  return !is_bench() || std::fabs(drive_angle) < motion_scale().position - 1.0F;
}

rmd::MotionScale Drive::motion_scale() const {
  if (!has(link::slot_flag::kMotionConfirmed)) {
    // Only to read a stray answer with: nothing is sent in this mode before it is confirmed.
    return {config::kMotionPositionRange, config::kMotionVelocityRange, data().torque_range, config::kMotionKpMax,
            config::kMotionKdMax};
  }
  return {calibration.motion_position_range, calibration.motion_velocity_range, calibration.motion_torque_range,
          calibration.motion_kp_max, calibration.motion_kd_max};
}

}  // namespace trike
