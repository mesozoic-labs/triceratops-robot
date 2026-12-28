// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/servos.hpp"

#include <cmath>

#include "head/tools.hpp"

namespace head {
namespace {

using dxl::Instruction;
using dxl::Mode;
using dxl::Register;
using dxl::Reply;
using dxl::Request;

constexpr uint32_t kMemoryTime = 60000;  // µs that a servo may take to write its permanent memory
constexpr int kCentre = 2048;            // position in the middle of its turn
constexpr int kWritesPerCall = 2;
constexpr std::size_t kNumbers = 16;    // bytes from its clock to its position
constexpr uint16_t kTickMask = 0x7FFF;  // its clock begins again after 32767 ms

const Model& model(std::size_t joint) { return kModels[kJoint[joint].model]; }

// The most that the servo turns for one degree of the joint.
float steepest(std::size_t joint) {
  const JointConfig& c = kJoint[joint];
  float most = 0.0F;
  for (std::size_t i = 1; i < c.points; ++i) {
    const DrivePoint &a = c.drive[i - 1], &b = c.drive[i];
    most = std::max(most, std::abs((b.servo - a.servo) / (b.joint - a.joint)));
  }
  return most;
}

int32_t to_steps(float angle) { return kCentre + static_cast<int32_t>(std::lround(angle * dxl::kStepsPerDegree)); }
float to_angle(int32_t steps) { return static_cast<float>(steps - kCentre) / dxl::kStepsPerDegree; }

}  // namespace

void Servos::forget() {
  for (std::size_t i = 0; i < kJoints; ++i) {
    const uint32_t missed = states_[i].missed;
    states_[i] = {};
    states_[i].missed = missed;
    clock_[i] = {};
    share_[i] = 0.0F;
  }
  for (Chain chain : {Chain::k12V, Chain::k5V}) wire_.speed(chain, kSpeed);
}

// --- One servo -------------------------------------------------------------------------------------------------------

bool Servos::listen(Chain chain, Reply& reply, uint32_t microseconds) {
  dxl::ReplyReader reader;
  uint32_t patience = microseconds;
  garbled_ = false;
  for (int count = 0; count < 128; ++count) {
    const int byte = wire_.receive(chain, patience);
    if (byte < 0) break;
    if (reader.feed(static_cast<uint8_t>(byte))) {
      reply = reader.reply();
      garbled_ = false;
      return true;
    }
    garbled_ |= byte != 0xFF;  // a wire that is turned round may give a stray FF
    patience = 1000;           // between two bytes there is hardly a pause
  }
  return false;
}

bool Servos::ask(Chain chain, Request& request, uint8_t id, Reply& reply, uint32_t microseconds) {
  request.finish();
  for (int attempt = 0; attempt < 2; ++attempt) {
    wire_.send(chain, request.data(), request.size());
    if (listen(chain, reply, microseconds) && reply.id == id) return true;
  }
  return false;
}

bool Servos::read(Chain chain, uint8_t id, Register at, std::size_t bytes, Reply& reply) {
  Request request(id, Instruction::kRead);
  request.place(at).number(static_cast<uint32_t>(bytes), 2);
  return ask(chain, request, id, reply) && (reply.error & 0x7F) == 0 && reply.size == bytes;
}

bool Servos::write(Chain chain, uint8_t id, Register at, uint32_t value, std::size_t bytes, uint32_t microseconds) {
  Request request(id, Instruction::kWrite);
  request.place(at).number(value, bytes);
  Reply reply;
  return ask(chain, request, id, reply, microseconds) && (reply.error & 0x7F) == 0;
}

// Writes a setting and reads it back.
bool Servos::set(std::size_t joint, Register at, uint32_t value, std::size_t bytes) {
  const JointConfig& c = kJoint[joint];
  Reply reply;
  return write(c.chain, c.servo, at, value, bytes, kMemoryTime) && read(c.chain, c.servo, at, bytes, reply) &&
         reply.number(0, bytes) == value;
}

Check Servos::check(std::size_t joint, bool again) {
  const JointConfig& c = kJoint[joint];
  const Model& m = model(joint);
  ServoState& s = states_[joint];
  Request ping(c.servo, Instruction::kPing);
  Reply reply;
  // Two servos with the same number: as long as both say the same it sounds like one. Where they stand differs
  const auto no_answer = [&] { return garbled_ ? Check::kGarbled : Check::kSilent; };
  if (!ask(c.chain, ping, c.servo, reply) || reply.size < 3) {
    s.there = false;
    return no_answer();
  }
  s.there = true;
  s.model = static_cast<uint16_t>(reply.number(0, 2));
  s.firmware = reply.data[2];
  if (s.model != m.number) return Check::kWrongModel;

  // A used servo may answer only to reads. Without its answers nothing here can be trusted.
  if (!set(joint, Register::kStatusLevel, 2, 1) || !set(joint, Register::kTorque, 0, 1)) return Check::kSettingFailed;
  s.torque = false;

  if (!read(c.chain, c.servo, Register::kTick, 2, reply)) return no_answer();
  const auto earlier = again ? clock_[joint].heard : static_cast<uint16_t>(reply.number(0, 2) & kTickMask);
  if (!read(c.chain, c.servo, Register::kHardwareError, 1, reply)) return no_answer();
  s.error = reply.data[0];
  if (s.error != 0) return Check::kOwnError;
  if (!read(c.chain, c.servo, Register::kPresentVoltage, 3, reply)) return no_answer();
  s.volts = static_cast<float>(reply.number(0, 2)) * 0.1F;
  s.temperature = reply.data[2];
  if (static_cast<float>(s.temperature) > static_cast<float>(m.hot) - safety::kWarmBelowHot) return Check::kHot;

  struct Setting {
    Register at;
    uint32_t value;
    std::size_t bytes;
  };
  const auto mode = static_cast<uint32_t>(m.current ? Mode::kPositionWithCurrent : Mode::kPosition);
  const auto pwm = static_cast<uint32_t>(std::lround(m.most_drive * dxl::kFullDrive));
  const std::array<Setting, 13> settings{{
      {Register::kStartup, 0, 1},    // never torque by itself when the power comes
      {Register::kDriveMode, 0, 1},  // turns the usual way round, and never torque only because a goal came
      {Register::kOperatingMode, mode, 1},
      {Register::kShadowId, 255, 1},  // listens to its own number only
      {Register::kHomingOffset, 0, 4},
      {Register::kReturnDelay, 10, 1},
      {Register::kTemperatureLimit, m.hot, 1},
      {Register::kPwmLimit, pwm, 2},
      {Register::kShutdown, m.shutdown, 1},
      {Register::kVelocityLimit, m.velocity, 4},
      {Register::kMaxPosition, 4095, 4},
      {Register::kMinPosition, 0, 4},
      {Register::kCurrentLimit, c.milliamps, 2},
  }};
  int writes = 0;
  for (const Setting& setting : settings) {
    if (setting.at == Register::kCurrentLimit && !m.current) continue;
    if (!read(c.chain, c.servo, setting.at, setting.bytes, reply)) {
      // A servo with an early program inside lacks this one. Then it cannot switch its torque on by itself either
      if (setting.at == Register::kStartup && (reply.error & 0x7F) == dxl::kNoSuchPlace) continue;
      return no_answer();
    }
    if (reply.number(0, setting.bytes) == setting.value) continue;
    if (!set(joint, setting.at, setting.value, setting.bytes)) return Check::kSettingFailed;
    if (setting.at == Register::kStartup) {
      // It may have brought back gains or goals from its last life. A restart clears them.
      Request reboot(c.servo, Instruction::kReboot);
      ask(c.chain, reboot, c.servo, reply);
      return Check::kNotYet;
    }
    if (++writes == kWritesPerCall) return Check::kNotYet;
  }
  const float fastest = 1.3F * c.speed * steepest(joint) / dxl::kDegreesPerSecond;
  const auto speed = static_cast<uint32_t>(std::min(std::lround(fastest), static_cast<long>(m.velocity)));
  if (!set(joint, Register::kProfileAcceleration, 0, 4) || !set(joint, Register::kProfileVelocity, speed, 4)) {
    return Check::kSettingFailed;
  }
  if (c.gain != 0 && !set(joint, Register::kPositionGain, c.gain, 2)) return Check::kSettingFailed;
  // Several milliseconds have passed. If its clock stands still, nobody knows yet how old the rest of its numbers is
  if (!look(joint)) return no_answer();
  if (clock_[joint].heard == earlier) return Check::kStale;
  goal_[joint] = s.angle;
  s.missed_in_a_row = 0;
  if (c.clutch > 0.0F) return Check::kGood;                                  // it may have slipped any way
  const float one = c.drive[0].servo, other = c.drive[c.points - 1U].servo;  // at its two stops
  const bool inside = s.angle > std::min(one, other) - safety::find::kHornOff &&
                      s.angle < std::max(one, other) + safety::find::kHornOff;
  return inside ? Check::kGood : Check::kOutOfPlace;
}

// The drive that gives its force at standstill, plus what its speed takes away.
uint32_t Servos::drive(std::size_t joint) const {
  const Model& m = model(joint);
  const ServoState& s = states_[joint];
  const bool toward_goal = (goal_[joint] - s.angle) * s.speed > 0.0F;
  const float speed = std::max(speed_[joint], toward_goal ? std::abs(s.speed) : 0.0F);
  const float share = share_[joint] * kJoint[joint].force / m.stall_nm + speed / m.free_speed;
  return static_cast<uint32_t>(std::lround(std::min(share, m.most_drive) * dxl::kFullDrive));
}

// Its numbers, as they stand one after the other in its memory: clock, motion, PWM, current, speed and position.
void Servos::take(std::size_t joint, const Reply& reply) {
  const Model& m = model(joint);
  ServoState& s = states_[joint];
  clock_[joint].stood = clock_[joint].heard = static_cast<uint16_t>(reply.number(0, 2) & kTickMask);
  const float driven = static_cast<float>(reply.signed_number(4, 2)) / dxl::kFullDrive;
  s.speed = static_cast<float>(reply.signed_number(8, 4)) * dxl::kDegreesPerSecond;
  s.angle = to_angle(reply.signed_number(12, 4));
  const float torque = m.stall_nm * (driven - s.speed / m.free_speed);
  const float allowed = std::max(0.05F, share_[joint]) * kJoint[joint].force;
  s.load = s.torque ? limit(torque / allowed, -1.0F, 1.0F) : 0.0F;
}

bool Servos::look(std::size_t joint) {
  Reply reply;
  if (!read(kJoint[joint].chain, kJoint[joint].servo, Register::kTick, kNumbers, reply)) return false;
  take(joint, reply);
  return true;
}

// If its clock stands still its numbers are old. And no joint is all of a sudden where no motor can have brought it.
bool Servos::believable(std::size_t joint, const Reply& reply) {
  Clock& clock = clock_[joint];
  const auto tick = static_cast<uint16_t>(reply.number(0, 2) & kTickMask);
  const bool runs = tick != clock.heard;
  clock.heard = tick;
  const float seconds = 0.001F * static_cast<float>((tick - clock.stood) & kTickMask);
  const float way = std::abs(to_angle(reply.signed_number(12, 4)) - states_[joint].angle);
  return runs && way < 1.5F * model(joint).free_speed * std::max(seconds, kPeriod) + 5.0F;
}

bool Servos::hold(std::size_t joint, float share) {
  const JointConfig& c = kJoint[joint];
  if (!look(joint)) return false;
  const float before = states_[joint].angle;
  goal_[joint] = before;
  force(joint, share);
  for (auto& limits : limits_) limits[joint] = static_cast<float>(drive(joint));
  const bool current = model(joint).current;  // its limit stands behind the drive
  const uint32_t limits = drive(joint) | (current ? static_cast<uint32_t>(most_current(joint)) << 16U : 0U);
  // Goal and force first, torque last. The goal is written again after it: with the torque a servo may count its turns
  // anew. A servo that its watchdog has stopped would take no goal, so that sleeps until all joints hold.
  if (!set(joint, Register::kBusWatchdog, 0, 1) || !set(joint, Register::kGoalPwm, limits, current ? 4 : 2) ||
      !set(joint, Register::kGoalPosition, static_cast<uint32_t>(to_steps(before)), 4) ||
      !set(joint, Register::kTorque, 1, 1) || !look(joint)) {
    write(c.chain, c.servo, Register::kTorque, 0, 1);
    return false;
  }
  goal_[joint] = states_[joint].angle;
  const auto now = static_cast<uint32_t>(to_steps(goal_[joint]));
  states_[joint].torque = write(c.chain, c.servo, Register::kGoalPosition, now, 4);
  if (!states_[joint].torque) write(c.chain, c.servo, Register::kTorque, 0, 1);
  return states_[joint].torque;
}

bool Servos::wake_watchdog(std::size_t joint) {
  const JointConfig& c = kJoint[joint];
  const auto time = static_cast<uint32_t>(std::lround(safety::kServoWatchdog / 0.02F));
  return !states_[joint].torque || (write(c.chain, c.servo, Register::kBusWatchdog, 0, 1) &&
                                    write(c.chain, c.servo, Register::kBusWatchdog, time, 1));
}

void Servos::let_go() {
  for (int attempt = 0; attempt < 2; ++attempt) {
    for (Chain chain : {Chain::k12V, Chain::k5V}) {
      Request request(dxl::kEverybody, Instruction::kWrite);
      request.place(Register::kTorque).byte(0);
      request.finish();
      wire_.send(chain, request.data(), request.size());
    }
  }
  for (ServoState& s : states_) s.torque = false;
}

void Servos::lamp(std::size_t joint, bool on) {
  write(kJoint[joint].chain, kJoint[joint].servo, Register::kLed, on ? 1 : 0, 1);
}

// --- All servos, in every cycle --------------------------------------------------------------------------------------

void Servos::send_goals(Chain chain) {
  Request request(dxl::kEverybody, Instruction::kSyncWrite);
  request.place(Register::kGoalPosition).number(4, 2);
  bool any = false;
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (kJoint[i].chain != chain || !states_[i].torque) continue;
    int32_t steps = to_steps(goal_[i]);
    if (!model(i).current) steps = std::clamp<int32_t>(steps, 0, 4095);  // the XC430 knows one turn only
    request.byte(kJoint[i].servo).number(static_cast<uint32_t>(steps), 4);
    any = true;
  }
  if (!any) return;
  request.finish();
  wire_.send(chain, request.data(), request.size());
}

// What a small servo may draw: its own limit times its share of the force.
float Servos::most_current(std::size_t joint) const {
  return static_cast<float>(kJoint[joint].milliamps) * std::max(share_[joint], 0.4F);
}

// All of them together never get more than the converter gives, whatever blocks them.
void Servos::share_current() {
  float sum = 0.0F;
  for (std::size_t i = 0; i < kJoints; ++i) {
    allowed_[i] = states_[i].torque ? most_current(i) : 0.0F;
    sum += allowed_[i];
  }
  const float part = std::min(1.0F, safety::kMostAmps5v * 1000.0F / std::max(1.0F, sum));
  for (float& milliamps : allowed_) milliamps *= part;
}

// The drive, and for the small servos the current that stands behind it in their memory.
void Servos::send_forces(Chain chain) {
  const bool current = chain == Chain::k5V;
  Request request(dxl::kEverybody, Instruction::kSyncWrite);
  request.place(Register::kGoalPwm).number(current ? 4 : 2, 2);
  bool any = false;
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (kJoint[i].chain != chain || !states_[i].torque) continue;
    const uint32_t most = drive(i);
    limits_[cycle_][i] = static_cast<float>(most);
    request.byte(kJoint[i].servo).number(most, 2);
    if (current) request.number(static_cast<uint32_t>(allowed_[i]), 2);
    any = true;
  }
  if (!any) return;
  request.finish();
  wire_.send(chain, request.data(), request.size());
}

void Servos::read_all(Chain chain) {
  Request request(dxl::kEverybody, Instruction::kSyncRead);
  request.place(Register::kTick).number(kNumbers, 2);
  std::size_t asked = 0;
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (kJoint[i].chain != chain || !states_[i].there) continue;
    request.byte(kJoint[i].servo);
    ++asked;
  }
  if (asked == 0) return;
  request.finish();
  wire_.send(chain, request.data(), request.size());
  std::array<uint8_t, kJoints> answers{};
  std::array<bool, kJoints> odd{}, alert{};
  Reply reply;
  for (std::size_t heard = 0; asked > 0 && heard < 2 * kJoints && listen(chain, reply, 1500); ++heard) {
    for (std::size_t i = 0; i < kJoints; ++i) {
      if (kJoint[i].chain != chain || kJoint[i].servo != reply.id || reply.size != kNumbers) continue;
      if (++answers[i] > 1) continue;  // the first one counts, so a second one hides nothing
      --asked;
      odd[i] = !believable(i, reply);
      if (!odd[i]) take(i, reply);
      const auto driven = static_cast<float>(std::abs(reply.signed_number(4, 2)));
      const float allowed = std::max({limits_[0][i], limits_[1][i], limits_[2][i]});
      odd[i] |= states_[i].torque && driven > allowed + 0.05F * dxl::kFullDrive;
      alert[i] = (reply.error & 0x80) != 0;
    }
  }
  const auto count = [](uint8_t& in_a_row, bool again) {
    in_a_row = !again ? uint8_t{0} : in_a_row < 255 ? static_cast<uint8_t>(in_a_row + 1) : in_a_row;
  };
  for (std::size_t i = 0; i < kJoints; ++i) {
    ServoState& s = states_[i];
    if (kJoint[i].chain != chain || !s.there) continue;
    s.missed += answers[i] == 0 ? 1 : 0;
    count(s.missed_in_a_row, answers[i] == 0);
    count(s.twice_in_a_row, answers[i] > 1);
    if (answers[i] > 0) count(s.odd_in_a_row, odd[i]);
    if (alert[i] && read(chain, kJoint[i].servo, Register::kHardwareError, 1, reply)) s.error = reply.data[0];
  }
}

void Servos::exchange() {
  share_current();
  cycle_ = (cycle_ + 1) % limits_.size();
  for (Chain chain : {Chain::k12V, Chain::k5V}) {
    send_forces(chain);
    send_goals(chain);
    read_all(chain);
  }
  turn_ = (turn_ + 1) % (2 * kJoints);
  const std::size_t i = turn_ % kJoints;
  const JointConfig& c = kJoint[i];
  ServoState& s = states_[i];
  Reply reply;
  if (!s.there || s.missed_in_a_row > 0) return;
  if (turn_ < kJoints) {
    if (!read(c.chain, c.servo, Register::kPresentVoltage, 3, reply)) return;
    s.volts = static_cast<float>(reply.number(0, 2)) * 0.1F;
    s.temperature = reply.data[2];
  } else if (s.torque && read(c.chain, c.servo, Register::kTorque, 1, reply)) {
    s.dropped = reply.data[0] == 0;
  }
}

// --- New servos ------------------------------------------------------------------------------------------------------

bool Servos::look_for_stranger(Chain chain) {
  constexpr std::array<uint32_t, 6> kSpeeds{kFactorySpeed, kSpeed, 115200, 2000000, 3000000, 4000000};
  constexpr std::size_t kNumbers = 253, kPerCall = 10;
  for (std::size_t end = asked_ + kPerCall; asked_ < end && asked_ < kSpeeds.size() * kNumbers; ++asked_) {
    const uint32_t speed = kSpeeds[asked_ / kNumbers];
    const auto id = static_cast<uint8_t>((asked_ % kNumbers + kFactoryNumber) % kNumbers);
    bool ours = false;
    for (const JointConfig& c : kJoint) ours |= c.servo == id && c.chain == chain && speed == kSpeed;
    if (ours) continue;
    if (asked_ % kNumbers == 0 || end == asked_ + kPerCall) wire_.speed(chain, speed);
    Request ping(id, Instruction::kPing);
    ping.finish();
    wire_.send(chain, ping.data(), ping.size());
    Reply reply;
    // Out of the box a servo waits 0.5 ms before it answers. At the slowest speed 14 bytes take 2.4 ms
    if (listen(chain, reply, 1500) && reply.id == id && reply.size >= 3) {
      ++stranger_.found;
      stranger_.id = id;
      stranger_.model = static_cast<uint16_t>(reply.number(0, 2));
      stranger_.speed = speed;
    } else if (garbled_) {
      stranger_.found += 2;
    }
  }
  const bool through = asked_ == kSpeeds.size() * kNumbers;
  if (through) wire_.speed(chain, kSpeed);
  return through;
}

bool Servos::newcomer() {
  bool found = false;
  for (Chain chain : {Chain::k12V, Chain::k5V}) {
    for (uint32_t speed : {kFactorySpeed, kSpeed}) {
      wire_.speed(chain, speed);
      Request ping(kFactoryNumber, Instruction::kPing);
      ping.finish();
      wire_.send(chain, ping.data(), ping.size());
      Reply reply;
      found |= listen(chain, reply, 1500) || garbled_;
    }
  }
  return found;
}

bool Servos::answers(Chain chain, uint8_t number, uint16_t model) {
  Request ping(number, Instruction::kPing);
  Reply reply;
  return ask(chain, ping, number, reply) && (model == 0 || reply.number(0, 2) == model);
}

bool Servos::set_number(Chain chain, const Stranger& stranger, uint8_t number) {
  wire_.speed(chain, stranger.speed);
  const bool off = write(chain, stranger.id, Register::kTorque, 0, 1);
  if (off) write(chain, stranger.id, Register::kStartup, 0, 1, kMemoryTime);  // not all have it: check() looks again
  const bool good = off && write(chain, stranger.id, Register::kId, number, 1, kMemoryTime) &&
                    write(chain, number, Register::kBaud, 3, 1, kMemoryTime);  // 3: a million bits per second
  wire_.speed(chain, kSpeed);
  return good && answers(chain, number, stranger.model);
}

}  // namespace head
