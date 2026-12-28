// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "world.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace head::sim {
namespace {

// Maker's data: torque at standstill and per ampere, speed without load, and what its memory holds when it is new.
// Friction and inertia are not from the maker. For the XL330-M288 others have measured them: about 0.015 N·m and 0.0016
// kg·m² at the horn, and gears that eat a fifth of the torque (https://github.com/Rhoban/bam, params/xl330). For the
// XC330: 0.058 and 0.0018 (https://github.com/pollen-robotics/reachy_mini, joints_properties.xml, whose authors do not
// trust these two). The M077 is the M288 with other gears, so its numbers are calculated. Those of the XC430 are
// estimated.
struct Motor {
  uint16_t model;
  float stall_nm, nm_per_a, free_speed, volts;
  float friction, inertia;
  uint16_t gain, velocity, milliamps;
  uint8_t hot, shutdown;
};
constexpr float kGearLoss = 0.2F;
constexpr std::array<Motor, 4> kMotors{{
    {1080, 1.9F, 1.357F, 420.0F, 12.0F, 0.05F, 0.004F, 700, 306, 0, 80, 52},
    {1240, 0.93F, 0.517F, 486.0F, 5.0F, 0.058F, 0.0018F, 1100, 350, 2352, 70, 52},
    {1190, 0.215F, 0.146F, 2298.0F, 5.0F, 0.005F, 0.00012F, 400, 1620, 1750, 70, 53},
    {1200, 0.52F, 0.354F, 618.0F, 5.0F, 0.015F, 0.0016F, 400, 445, 1750, 70, 53},
}};
const Motor& motor(uint32_t model) {
  for (const Motor& m : kMotors) {
    if (m.model == model) return m;
  }
  return kMotors.back();
}

uint16_t slow_crc(const std::vector<uint8_t>& data) {  // bit by bit: x^16 + x^15 + x^2 + 1
  uint16_t crc = 0;
  for (uint8_t byte : data) {
    crc = static_cast<uint16_t>(crc ^ (byte << 8));
    for (int i = 0; i < 8; ++i) crc = static_cast<uint16_t>((crc & 0x8000) ? (crc << 1) ^ 0x8005 : crc << 1);
  }
  return crc;
}

uint32_t join(const uint8_t* data, unsigned bytes) {
  uint32_t value = 0;
  for (unsigned i = 0; i < bytes; ++i) value |= static_cast<uint32_t>(data[i]) << (8 * i);
  return value;
}

constexpr std::array<uint32_t, 8> kBauds{9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000};
constexpr float kStep = 0.001F;  // seconds of physics
// Registers that are wider than one byte
constexpr std::array<std::pair<unsigned, unsigned>, 23> kWide{{
    {20, 4}, {24, 4}, {32, 2}, {34, 2}, {36, 2},  {38, 2},  {44, 4},  {48, 4},  {52, 4},  {76, 2},  {78, 2},  {80, 2},
    {82, 2}, {84, 2}, {88, 2}, {90, 2}, {100, 2}, {102, 2}, {104, 4}, {108, 4}, {112, 4}, {116, 4}, {120, 2},
}};

}  // namespace

// --- One servo -------------------------------------------------------------------------------------------------------

Servo::Servo(uint16_t model, uint8_t id, uint32_t baud) {
  const Motor& m = motor(model);
  put(0, 2, model);
  memory_[6] = 50;
  memory_[7] = id;
  memory_[8] = static_cast<uint8_t>(std::find(kBauds.begin(), kBauds.end(), baud) - kBauds.begin());
  memory_[9] = 250;
  memory_[11] = 3;
  memory_[12] = 255;
  memory_[13] = 2;
  put(24, 4, 10);
  memory_[31] = m.hot;
  put(32, 2, model == 1080 ? 160 : 70);
  put(34, 2, model == 1080 ? 60 : 35);
  put(36, 2, 885);
  if (m.milliamps > 0) put(38, 2, m.milliamps);
  put(44, 4, m.velocity);
  put(48, 4, 4095);
  memory_[63] = m.shutdown;
  volts = m.volts;
}

uint32_t Servo::get(unsigned at, unsigned bytes) const { return join(&memory_[at], bytes); }
void Servo::put(unsigned at, unsigned bytes, uint32_t value) {
  for (unsigned i = 0; i < bytes; ++i) memory_[at + i] = static_cast<uint8_t>(value >> (8 * i));
}
uint32_t Servo::baud() const { return kBauds[std::min<std::size_t>(memory_[8], 7)]; }

// What it does when its power comes or after a restart: everything above address 63 is as on the first day.
void Servo::start_up() {
  std::fill(memory_.begin() + 64, memory_.end(), uint8_t{0});
  memory_[68] = 2;
  put(84, 2, motor(get(0, 2)).gain);
  put(100, 2, get(36, 2));
  if (current_controlled()) put(102, 2, get(38, 2));
  put(116, 4, static_cast<uint32_t>(2048 + std::lround(angle * 4096.0F / 360.0F)));
  if (memory_[60] & 1) memory_[64] = 1, ++torque_switched_on;
  profile_ = seen_ = angle;
  born_ = clock_;
  wakes_at_ = clock_ + 250000;  // it needs a quarter of a second (estimated)
}

void Servo::power(bool on) {
  if (on && !powered_) start_up();
  if (!on) speed = given = 0.0F;
  powered_ = on;
}

std::vector<uint8_t> Servo::answer(uint8_t error, const std::vector<uint8_t>& data) const {
  std::vector<uint8_t> body{0x55, static_cast<uint8_t>(error | (memory_[70] ? 0x80 : 0))};
  body.insert(body.end(), data.begin(), data.end());
  std::vector<uint8_t> packet{0xFF, 0xFF, 0xFD, 0x00, id(), 0, 0};
  int run = 0;  // how much of FF FF FD has just gone by
  for (uint8_t byte : body) {
    packet.push_back(byte);
    run = byte == 0xFF ? std::min(run + 1, 2) : (byte == 0xFD && run == 2) ? 3 : 0;
    if (run == 3) packet.push_back(0xFD), run = 0;
  }
  const std::size_t length = packet.size() - 7 + 2;
  packet[5] = static_cast<uint8_t>(length);
  packet[6] = static_cast<uint8_t>(length >> 8);
  const uint16_t crc = slow_crc(packet);
  packet.push_back(static_cast<uint8_t>(crc));
  packet.push_back(static_cast<uint8_t>(crc >> 8));
  return packet;
}

std::vector<uint8_t> Servo::read(unsigned at, unsigned bytes) const {
  if (at + bytes > memory_.size()) return {};
  return {memory_.begin() + at, memory_.begin() + at + bytes};
}

// Several registers that stand one after the other may come in one message. Each is judged by itself.
uint8_t Servo::write(unsigned at, const std::vector<uint8_t>& data) {
  uint8_t worst = 0;
  for (std::size_t done = 0; done < data.size();) {
    unsigned bytes = 1;
    for (const auto& [place, size] : kWide) {
      if (place == at + done) bytes = size;
    }
    if (done + bytes > data.size()) return 5;  // half a register
    const uint8_t error = write_one(static_cast<unsigned>(at + done), bytes, join(&data[done], bytes));
    worst = std::max(worst, error);
    done += bytes;
  }
  return worst;
}

uint8_t Servo::write_one(unsigned at, unsigned bytes, uint32_t value) {
  if (at < 64 && torque()) return 7;                // permanent memory is locked
  if (at < 7 || (at >= 120 && at < 168)) return 7;  // read only
  if (old && at == 60) return 7;
  if (!current_controlled() && (at == 38 || at == 102)) return 7;
  const bool goal = at >= 100 && at < 120;
  if (goal && memory_[98] == 0xFF) {
    ++refused_goals;
    return 4;
  }
  const auto number = static_cast<int32_t>(value);
  if (at == 116 && memory_[11] == 3 &&
      (number < static_cast<int32_t>(get(52, 4)) || number > static_cast<int32_t>(get(48, 4)))) {
    return 6;
  }
  if (at == 100 && value > get(36, 2)) return 6;
  if (at == 102 && value > get(38, 2)) return 6;
  if (at == 36 && value > 885) return 6;
  if (at == 7 && value > 252) return 6;
  if (at == 11) {
    const bool known =
        value == 1 || value == 3 || value == 4 || value == 16 || (current_controlled() && (value == 0 || value == 5));
    if (!known) return 4;
  }
  if (deaf || (clinging && at == 64 && value == 0 && torque())) return 0;
  if (at == 64 && value == 1) {
    if (memory_[70] != 0) return 0;  // after a fault it stays without torque until it is restarted
    if (!torque()) ++torque_switched_on;
    if (memory_[11] == 3) angle = std::remainder(angle, 360.0F);
    if (!blind) seen_ = angle;
    profile_ = seen_;
    speed = 0.0F;
  }
  if (at == 98 && value > 127) return 4;
  if (at < 64) ++permanent_writes;
  put(at, bytes, value);
  if (at == 11) {  // a new mode brings the gains and limits of the first day
    put(100, 2, get(36, 2));
    if (current_controlled()) put(102, 2, get(38, 2));
    put(108, 4, 0);
    put(112, 4, 0);
  }
  return 0;
}

std::vector<uint8_t> Servo::obey(const std::vector<uint8_t>& p, uint64_t now) {
  // p: number, instruction, parameters
  if (!powered_ || dead || now < wakes_at_) return {};
  const uint8_t level = memory_[68];
  const std::vector<uint8_t> rest(p.begin() + 2, p.end());
  switch (p[1]) {
    case 0x01: return answer(0, {memory_[0], memory_[1], memory_[6]});
    case 0x02: {
      if (old && join(rest.data(), 2) == 60) return level >= 1 ? answer(7, {}) : std::vector<uint8_t>{};
      const std::vector<uint8_t> data = read(join(rest.data(), 2), join(&rest[2], 2));
      return level >= 1 ? answer(data.empty() ? 4 : 0, data) : std::vector<uint8_t>{};
    }
    case 0x03: {
      const uint8_t error = write(join(rest.data(), 2), {rest.begin() + 2, rest.end()});
      return level >= 2 ? answer(error, {}) : std::vector<uint8_t>{};
    }
    case 0x08: {
      const auto reply = level >= 2 ? answer(0, {}) : std::vector<uint8_t>{};
      start_up();
      return reply;
    }
    default: return answer(2, {});
  }
}

float Servo::duty() const {
  const float most = static_cast<float>(get(100, 2)) / 885.0F;
  const float steps = (profile_ - seen_) * 4096.0F / 360.0F;
  return limit(steps * static_cast<float>(get(84, 2)) / 128.0F / 885.0F, -most, most);
}

float Servo::torque_now() const {
  const Motor& m = motor(get(0, 2));
  float torque = m.stall_nm * (duty() * volts / m.volts - speed / (slow * m.free_speed));
  if (current_controlled() && memory_[11] == 5) {
    const float amps = static_cast<float>(get(102, 2)) * 0.001F;
    // The XL330 measures at its supply. That is the current of its motor times its duty
    const float inside = m.shutdown == 53 ? amps / std::max(0.05F, std::abs(duty())) : amps;
    torque = limit(torque, -inside * m.nm_per_a, inside * m.nm_per_a);
  }
  return torque;
}

void Servo::run(uint64_t now) {
  clock_ = now;
  if (!powered_ || now < wakes_at_) return;
  const uint8_t wait = memory_[98];
  if (wait != 0 && wait != 0xFF && torque() && now - last_word_ > static_cast<uint64_t>(wait) * 20000) {
    memory_[98] = 0xFF;  // nobody talks to it: it stops where it is
    put(116, 4, static_cast<uint32_t>(2048 + std::lround(seen_ * 4096.0F / 360.0F)));
  }
  if (torque() && (memory_[70] & memory_[63]) != 0) memory_[64] = 0;
  const float goal = (static_cast<float>(static_cast<int32_t>(get(116, 4))) - 2048.0F) * 360.0F / 4096.0F;
  const float fastest = static_cast<float>(get(112, 4)) * 0.229F * 6.0F;
  profile_ = !torque() ? seen_ : fastest > 0.0F ? approach(profile_, goal, fastest * kStep) : goal;

  if (!blind) seen_ = angle;
  if (frozen) return;
  const Motor& m = motor(get(0, 2));
  const float drive = torque() ? duty() : 0.0F;
  float load = m.model == 1080 ? drive * 1000.0F : given / m.nm_per_a * 1000.0F;
  if (m.shutdown == 53) load *= std::abs(drive);
  if (jolted_ > 0) --jolted_;
  else speed_seen_ += ((blind ? 0.0F : speed) - speed_seen_) * 0.1F;  // about 10 ms (estimated)
  if ((now / 1000 + static_cast<uint64_t>(rhythm)) % static_cast<uint64_t>(renews) != 0) return;
  put(120, 2, static_cast<uint32_t>((now - born_) / 1000 % 32768));
  put(124, 2, static_cast<uint16_t>(static_cast<int16_t>(std::lround(drive * 885.0F))));
  put(126, 2, static_cast<uint16_t>(static_cast<int16_t>(torque() ? std::lround(load) : 0)));
  put(128, 4, static_cast<uint32_t>(static_cast<int32_t>(std::lround(speed_seen_ / 1.374F))));
  put(132, 4, static_cast<uint32_t>(static_cast<int32_t>(2048 + std::lround((seen_ + lie) * 4096.0F / 360.0F))));
  put(144, 2, static_cast<uint32_t>(std::lround(volts * 10.0F)));
  memory_[146] = static_cast<uint8_t>(temperature);
}

// --- The head around them --------------------------------------------------------------------------------------------

namespace {

// Degrees that the servo turns for one degree of the joint at this angle. Through this lever a load reaches the horn
float lever(std::size_t joint, float angle) {
  return std::abs(servo_angle(joint, angle + 0.5F) - servo_angle(joint, angle - 0.5F));
}

}  // namespace

World::World(uint32_t seed) : chance_(seed) {
  // What comes on top of the servo's own: brake pads, the weight that the springs do not carry, and the parts that
  // turn. Neck and jaw as `balance` in robot/expression.yaml wants them on the robot, the rest estimated
  constexpr std::array<float, kJoints> kWeight{0.15F, 0.0F, 0.0F, 0.01F, 0.001F, 0.001F, -0.002F, -0.002F};
  constexpr std::array<float, kJoints> kFriction{0.2F, 0.24F, 0.05F, 0.01F, 0.003F, 0.003F, 0.005F, 0.005F};
  constexpr std::array<float, kJoints> kInertia{0.012F, 0.012F, 0.005F, 2e-4F, 3e-6F, 3e-6F, 1e-5F, 1e-5F};
  for (std::size_t i = 0; i < kJoints; ++i) {
    const JointConfig& c = kJoint[i];
    servos.emplace_back(kModels[c.model].number, c.servo, 1000000U);
    chain_of.push_back(c.chain);
    Mechanism& j = joints[i];
    j.middle = chance_.between(-30.0F, 30.0F);  // so far off may a horn sit (cad/head/ASSEMBLY.md)
    j.angle = chance_.between(0.6F * c.low, 0.6F * c.high);
    // The jaw has it at the horn, and its lever is longest at the high stop
    j.clutch = c.clutch > 0.0F ? c.clutch / std::max(1.0F, lever(i, c.stop_high)) : 100.0F;
    j.weight = kWeight[i];
    if (i == at(Joint::kJaw)) j.spring = 0.0026F;  // so a mouth that stands wide open shuts by itself
    const Motor& m = motor(kModels[c.model].number);
    // If the servo is too weak for the brake, the brake has to be loose. Then only bearings and cables rub
    const float strength = c.hold_stand * c.force;
    j.friction = kFriction[i] < 0.55F * strength ? kFriction[i] : 0.3F * strength;
    j.gear_friction = m.friction;
    j.inertia = kInertia[i];
    j.gear_inertia = m.inertia;
    servos[i].angle = j.middle + servo_angle(i, j.angle);
  }
  // Nobody's clock beats with anybody else's: what a servo tells may belong to the orders of some milliseconds ago
  physics_at_ = static_cast<uint64_t>(chance_.between(0.0F, 999.0F));
  for (Servo& s : servos) {
    s.renews = 1 + static_cast<int>(chance_.between(0.0F, 4.99F));
    s.rhythm = static_cast<int>(chance_.between(0.0F, 4.99F));
  }
  senses.on_stand = true;
  senses.touch_works = senses.ear_works = true;
}

void World::boot() {
  servo_power(false);  // the pin floats while the chip starts, and a resistor pulls it down
  pass(200000);
  head_ = std::make_unique<Head>(*this);
}

bool World::powered(std::size_t servo) const {
  if (servos[servo].dead) return false;
  const bool through = rail_ && (enabled_ || switch_stuck);
  return through && (chain_of[servo] == Chain::k12V || converter_works);
}

void World::switch_moved() {
  if (rail_ && (enabled_ || switch_stuck)) most_volts = std::max(most_volts, rail_12v);
}

void World::servo_power(bool on) {
  enabled_ = on;
  switch_moved();
}

void World::start() {
  rail_ = !stop_pressed;
  switch_moved();
}

void World::hold(Joint joint, float low, float high) {
  joints[at(joint)].block_low = low;
  joints[at(joint)].block_high = high;
}

// The joint is torn along. The servo follows for a moment, then the clutch slips by so many degrees. A servo that sits
// on its joint without a clutch is torn along itself.
void World::blow(Joint joint, float degrees) {
  const std::size_t i = at(joint);
  Mechanism& j = joints[i];
  const JointConfig& c = kJoint[i];
  const float before = j.angle;
  j.angle = limit(j.angle + degrees, c.stop_low, c.stop_high);
  if (c.clutch > 0.0F) {
    j.middle -= servo_angle(i, j.angle) - servo_angle(i, before);
    j.slipped += j.angle - before;
  } else {
    servos[i].angle = j.middle + servo_angle(i, j.angle);
  }
  servos[i].speed += (degrees > 0.0F ? 3.0F : -3.0F) * c.speed;
  servos[i].jolt(servos[i].speed);
}

// From where to where a joint may go until chin or frill meet a front leg
std::array<float, 2> World::between_legs(std::size_t i) const {
  constexpr float kFar = 1e6F;
  if (senses.on_stand || i > at(Joint::kJaw)) return {-kFar, kFar};
  const auto angle = [&](Joint joint) { return joints[at(joint)].angle; };
  const float down = std::max(0.0F, angle(Joint::kNeckPitch)), up = std::max(0.0F, -angle(Joint::kNeckPitch));
  const float open = std::max(0.0F, angle(Joint::kJaw)), tilt = std::abs(angle(Joint::kNeckRoll));
  const float half = 0.5F * std::abs(angle(Joint::kNeckYaw));
  const float chin = kNoseDownPlusJawPlusHalfTurn + legs_beyond, frill = kNoseUpPlusTiltPlusHalfTurn + legs_beyond;
  float low = -kFar, high = kFar;
  switch (static_cast<Joint>(i)) {
    case Joint::kNeckPitch: low = tilt + half - frill, high = chin - open - half; break;
    case Joint::kNeckYaw: high = 2.0F * std::min(chin - down - open, frill - up - tilt), low = -high; break;
    case Joint::kNeckRoll: high = frill - up - half, low = -high; break;
    default: high = chin - down - half; break;
  }
  return {std::min(low, joints[i].angle), std::max(high, joints[i].angle)};  // a leg stands still, it pushes nobody
}

void World::physics() {
  for (std::size_t i = 0; i < servos.size(); ++i) {
    Servo& s = servos[i];
    if (powered(i) != s.powered()) s.power(powered(i));
    s.run(physics_at_);
    if (i >= kJoints) continue;
    Mechanism& j = joints[i];
    const JointConfig& c = kJoint[i];
    const float turns = lever(i, j.angle),
                sign = servo_angle(i, c.stop_high) > servo_angle(i, c.stop_low) ? 1.0F : -1.0F;
    const Motor& m = motor(s.get(0, 2));
    // All that pulls, rubs and has to be turned, as the horn feels it
    const float weight = (j.weight - j.spring * j.angle) / turns, rubbing = j.friction / turns + j.gear_friction;
    const float inertia = j.inertia / (turns * turns) + j.gear_inertia;
    j.pressed = 0.0F;
    if (!s.powered() || !s.torque()) {
      // Limp: it sinks slowly if the weight beats the friction, and the servo turns with it
      s.given = 0.0F;
      const float pull = std::abs(weight) > rubbing ? weight : 0.0F;
      j.angle =
          limit(j.angle + pull * 20.0F * kStep, std::max(c.stop_low, j.block_low), std::min(c.stop_high, j.block_high));
      s.angle = j.middle + servo_angle(i, j.angle);
      s.speed = 0.0F;
      continue;
    }
    // A DC motor behind a gear: its torque falls with its speed
    s.given = s.torque_now();
    float drive = s.given + weight * sign;
    const float friction = rubbing + kGearLoss * std::abs(s.given);
    const float drag = friction * (s.speed > 0.5F ? 1.0F : s.speed < -0.5F ? -1.0F : 0.0F);
    if (drag == 0.0F && std::abs(drive) < friction) drive = 0.0F, s.speed = 0.0F;
    // Friction stops a joint, it does not turn it round
    if (drag != 0.0F && std::abs(drive) < friction &&
        std::abs(s.speed) < (friction - std::abs(drive)) / inertia * 57.3F * kStep) {
      s.speed = 0.0F;
      continue;
    }
    s.speed += (drive - drag) / inertia * 57.29578F * kStep;
    const float before = s.angle;
    s.angle += s.speed * kStep;
    const float wish = joint_angle(i, s.angle - j.middle);
    const std::array<float, 2> legs = between_legs(i);
    const float low = j.free ? -1e6F : std::max({c.stop_low, j.block_low, legs[0]});
    const float high = j.free ? 1e6F : std::min({c.stop_high, j.block_high, legs[1]});
    if (wish < low || wish > high) {
      j.angle = limit(wish, low, high);
      j.pressed = std::abs(s.given) * turns;
      if (!j.free && (wish < low ? low == legs[0] : high == legs[1])) pressed_legs = std::max(pressed_legs, j.pressed);
      if (std::abs(s.given) > j.clutch) {  // the servo goes on alone
        const float past = s.angle - (j.middle + servo_angle(i, j.angle));
        j.middle += past;
        j.slipped += std::abs(past) / turns;
      } else {
        s.angle = j.middle + servo_angle(i, j.angle);
        s.speed = (s.angle - before) / kStep;
        if (std::abs(s.speed) > m.free_speed) s.speed = 0.0F;
      }
    } else {
      j.angle = wish;
    }
  }
  const auto angle = [&](Joint joint) { return joints[at(joint)].angle; };
  worst_down_plus_jaw =
      std::max(worst_down_plus_jaw, std::max(0.0F, angle(Joint::kNeckPitch)) + std::max(0.0F, angle(Joint::kJaw)));
  worst_up_plus_tilt = std::max(worst_up_plus_tilt,
                                2.0F * std::max(0.0F, -angle(Joint::kNeckPitch)) + std::abs(angle(Joint::kNeckRoll)));
  const float half = 0.5F * std::abs(angle(Joint::kNeckYaw));
  worst_chin =
      std::max(worst_chin, std::max(0.0F, angle(Joint::kNeckPitch)) + std::max(0.0F, angle(Joint::kJaw)) + half);
  worst_frill =
      std::max(worst_frill, std::max(0.0F, -angle(Joint::kNeckPitch)) + std::abs(angle(Joint::kNeckRoll)) + half);
}

void World::pass(uint64_t microseconds) {
  clock_ += microseconds;
  while (physics_at_ + 1000 <= clock_) {
    physics_at_ += 1000;
    physics();
  }
}

void World::run(float seconds, const std::function<void()>& watch) {
  const auto steps = static_cast<int>(std::lround(seconds / kPeriod));
  for (int i = 0; i < steps; ++i) {
    const uint64_t begin = clock_;
    senses.servo_12v = rail_ ? rail_12v : 0.0F;
    const bool converted = rail_ && (enabled_ || switch_stuck) && converter_works;
    // Its capacitors empty quickly while the servos take current, and slowly below 3 V (calculated)
    float& five = senses.servo_5v;
    five = converted ? rail_5v : five > 3.0F ? 0.8F * five : std::max(0.0F, five - 0.8F * kPeriod);
    head_->step(senses);
    const auto took = static_cast<uint32_t>(clock_ - begin);
    longest_step = std::max(longest_step, took);
    const auto period = static_cast<uint32_t>(kPeriod * 1e6F);
    head_->took(took, took > 2 * period);
    if (watch) watch();
    if (took < period) pass(period - took);
  }
}

// --- The wires -------------------------------------------------------------------------------------------------------

void World::speed(Chain chain, uint32_t bits_per_second) { baud_[static_cast<std::size_t>(chain)] = bits_per_second; }

void World::send(Chain chain, const uint8_t* data, std::size_t size) {
  const auto c = static_cast<std::size_t>(chain);
  arriving_[c].clear();
  const auto time_for = [&](std::size_t bytes, uint32_t baud) {
    return static_cast<uint64_t>(bytes) * 10000000 / baud;
  };
  pass(time_for(size, baud_[c]));
  if (crackles) arriving_[c].push_back({clock_ + time_for(1, baud_[c]), 0xFF});
  if (cut[c]) return;
  std::vector<uint8_t> raw(data, data + size);
  if (raw.size() < 10 || raw[0] != 0xFF || raw[1] != 0xFF || raw[2] != 0xFD || raw[3] != 0) return;
  if (join(&raw[5], 2) + 7 != raw.size()) return;
  const uint16_t sum = static_cast<uint16_t>(join(&raw[raw.size() - 2], 2));
  raw.resize(raw.size() - 2);
  if (slow_crc(raw) != sum) return;
  std::vector<uint8_t> p{raw[4]};  // number, instruction, parameters without the doubled FD
  for (std::size_t i = 7; i < raw.size(); ++i) {
    p.push_back(raw[i]);
    if (i >= 9 && raw[i] == 0xFD && raw[i - 1] == 0xFF && raw[i - 2] == 0xFF && i + 1 < raw.size() &&
        raw[i + 1] == 0xFD)
      ++i;
  }

  uint64_t when = clock_;
  std::vector<std::pair<uint64_t, std::vector<uint8_t>>> replies;
  const auto say = [&](Servo& s, const std::vector<uint8_t>& reply) {
    if (reply.empty()) return;
    when += s.get(9, 1) * 2 + 15;  // its own pause, and a little for its program
    if (s.swallow > 0) {
      --s.swallow;
      when += 1000;
      return;
    }
    replies.emplace_back(when, reply);
    when += time_for(reply.size(), s.baud());
  };
  const auto each = [&](const std::function<void(Servo&)>& what) {
    for (std::size_t i = 0; i < servos.size(); ++i) {
      if (chain_of[i] != chain || !servos[i].powered() || servos[i].baud() != baud_[c]) continue;
      servos[i].heard(clock_);
      what(servos[i]);
    }
  };
  // Servos with the same number speak at the same time. Only if they say the same nobody notices
  const auto ask = [&](uint8_t id, const std::vector<uint8_t>& question) {
    Servo* first = nullptr;
    std::vector<uint8_t> reply;
    each([&](Servo& s) {
      if (s.id() != id) return;
      const std::vector<uint8_t> own = s.obey(question, clock_);
      if (own.empty()) return;
      if (first == nullptr) first = &s, reply = own;
      else if (own != reply) {
        for (std::size_t i = 4; i < reply.size(); i += 3) reply[i] = static_cast<uint8_t>(reply[i] & 0x5A);
      }
    });
    if (first != nullptr) say(*first, reply);
    return first;
  };
  if (p[1] == 0x82) {  // everybody in turn. If one is silent the others wait a little and go on
    for (std::size_t k = 6; k < p.size(); ++k) {
      const std::vector<uint8_t> one{p[k], 0x02, p[2], p[3], p[4], p[5]};
      Servo* s = ask(p[k], one);
      if (s == nullptr) when += 1000;
      if (s == nullptr || s->twice == 0) continue;
      const uint32_t position = s->get(132, 4);
      s->put(132, 4, position + static_cast<uint32_t>(s->twice * 4096 / 360));
      say(*s, s->obey(one, clock_));
      s->put(132, 4, position);
    }
  } else if (p[1] == 0x83) {
    const std::size_t bytes = join(&p[4], 2);
    for (std::size_t k = 6; k + bytes < p.size() + 0; k += bytes + 1) {
      each([&](Servo& s) {
        if (s.id() == p[k])
          s.write(join(&p[2], 2), {p.begin() + static_cast<long>(k) + 1, p.begin() + static_cast<long>(k + 1 + bytes)});
      });
    }
  } else if (p[0] == 0xFE) {
    each([&](Servo& s) { s.obey(p, clock_); });
  } else {
    ask(p[0], p);
  }
  for (const auto& [at_time, reply] : replies) {
    uint64_t t = at_time;
    for (uint8_t byte : reply) {
      t += time_for(1, baud_[c]);
      if (chance_.happens(noise_on_wire)) byte = static_cast<uint8_t>(byte ^ 0x10);
      arriving_[c].push_back({t, byte});
    }
  }
}

int World::receive(Chain chain, uint32_t microseconds) {
  auto& line = arriving_[static_cast<std::size_t>(chain)];
  if (line.empty() || line.front().at > clock_ + microseconds) {
    pass(microseconds);
    return -1;
  }
  const Byte byte = line.front();
  line.pop_front();
  if (byte.at > clock_) pass(byte.at - clock_);
  return byte.value;
}

std::size_t World::from_computer(uint8_t* data, std::size_t room) {
  std::size_t size = 0;
  for (; size < room && !to_head.empty(); ++size) {
    data[size] = to_head.front();
    to_head.pop_front();
  }
  return size;
}

bool World::to_computer(const uint8_t* data, std::size_t size) {
  if (!computer_listens) return false;
  from_head.insert(from_head.end(), data, data + size);
  return true;
}

bool World::load(void* data, std::size_t size) {
  if (memory.size() != size) return false;
  std::memcpy(data, memory.data(), size);
  return true;
}

bool World::save(const void* data, std::size_t size) {
  const auto* bytes = static_cast<const uint8_t*>(data);
  memory.assign(bytes, bytes + size);
  ++saves;
  pass(200000);  // so long the controller may do nothing else
  return true;
}

}  // namespace head::sim
