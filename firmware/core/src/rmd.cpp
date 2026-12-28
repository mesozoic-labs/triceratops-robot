// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "trike/rmd.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace trike::rmd {
namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;  // the numbers of the drive have more digits than a float

void put_u16(Data& data, std::size_t at, uint16_t value) {
  data[at] = static_cast<uint8_t>(value);
  data[at + 1] = static_cast<uint8_t>(value >> 8);
}

void put_u32(Data& data, std::size_t at, uint32_t value) {
  put_u16(data, at, static_cast<uint16_t>(value));
  put_u16(data, at + 2, static_cast<uint16_t>(value >> 16));
}

uint16_t get_u16(const Data& data, std::size_t at) {
  return static_cast<uint16_t>(data[at] | static_cast<uint16_t>(data[at + 1] << 8));
}

int16_t get_i16(const Data& data, std::size_t at) { return static_cast<int16_t>(get_u16(data, at)); }

uint32_t get_u32(const Data& data, std::size_t at) {
  return get_u16(data, at) | static_cast<uint32_t>(get_u16(data, at + 2)) << 16;
}

// Cuts toward zero and stays inside the integer. Not a number becomes 0.
int32_t cut(double value, double limit) {
  if (std::isnan(value)) return 0;
  return static_cast<int32_t>(std::clamp(value, -limit, limit));
}

int32_t hundredths_of_a_degree(float radians) { return cut(static_cast<double>(radians) / kDeg * 100.0, 2.0e9); }

uint16_t whole_degrees(float velocity) {
  return static_cast<uint16_t>(std::max<int32_t>(1, cut(std::fabs(static_cast<double>(velocity)) / kDeg, 65535.0)));
}

uint8_t at_least_one(uint8_t value) { return value == 0 ? uint8_t{1} : value; }

// Motion mode: a number as a fraction of its full scale, in `bits` bits.
uint32_t pack(float value, float low, float high, unsigned bits) {
  const float full = static_cast<float>((1U << bits) - 1U);
  if (std::isnan(value)) value = std::clamp(0.0F, low, high);
  const float fraction = (std::clamp(value, low, high) - low) / (high - low);
  return static_cast<uint32_t>(std::lround(fraction * full));
}

float unpack(uint32_t code, float low, float high, unsigned bits) {
  return low + (high - low) * static_cast<float>(code) / static_cast<float>((1U << bits) - 1U);
}

bool has(const char* text, const char* part) { return std::strstr(text, part) != nullptr; }

}  // namespace

Data simple(Command command) { return {static_cast<uint8_t>(command)}; }

Data torque(float current) {
  Data data = simple(Command::kTorque);
  put_u16(data, 4, static_cast<uint16_t>(static_cast<int16_t>(cut(static_cast<double>(current) * 100.0, 32767.0))));
  return data;
}

Data speed(float velocity, uint8_t torque_percent) {
  Data data = simple(Command::kSpeed);
  data[1] = at_least_one(torque_percent);
  put_u32(data, 4, static_cast<uint32_t>(hundredths_of_a_degree(velocity)));
  return data;
}

Data position(float angle, float max_velocity) {
  Data data = simple(Command::kPosition);
  put_u16(data, 2, whole_degrees(max_velocity));
  put_u32(data, 4, static_cast<uint32_t>(hundredths_of_a_degree(angle)));
  return data;
}

Data position_force(float angle, float max_velocity, uint8_t torque_percent) {
  Data data = position(angle, max_velocity);
  data[0] = static_cast<uint8_t>(Command::kPositionForce);
  data[1] = at_least_one(torque_percent);
  return data;
}

Data function(Function index, uint32_t value) {
  Data data = simple(Command::kFunction);
  data[1] = static_cast<uint8_t>(index);
  put_u32(data, 4, value);
  return data;
}

Data set_timeout(uint32_t milliseconds) {
  Data data = simple(Command::kSetTimeout);
  put_u32(data, 4, std::max<uint32_t>(milliseconds, 1));
  return data;
}

Data set_baudrate(uint8_t index) {
  Data data = simple(Command::kSetBaudrate);
  data[7] = index;
  return data;
}

Data read_model(uint8_t part) {
  Data data = simple(Command::kReadModel);
  data[1] = 1;
  data[2] = part;
  return data;
}

Order read_order(const Data& data) {
  Order order{};
  const auto hundredths = static_cast<float>(static_cast<double>(static_cast<int32_t>(get_u32(data, 4))) * 0.01 * kDeg);
  switch (command_of(data)) {
    case Command::kTorque: order.current = static_cast<float>(get_i16(data, 4)) * 0.01F; break;
    case Command::kSpeed:
      order.torque_percent = data[1];
      order.velocity = hundredths;
      break;
    case Command::kPositionForce: order.torque_percent = data[1]; [[fallthrough]];
    case Command::kPosition:
      order.velocity = static_cast<float>(get_u16(data, 2)) * kDegree;
      order.angle = hundredths;
      break;
    default: break;
  }
  return order;
}

float read_angle(const Data& data) {
  return static_cast<float>(static_cast<double>(static_cast<int32_t>(get_u32(data, 4))) * 0.01 * kDeg);
}

Status1 read_status1(const Data& data) {
  return {static_cast<int8_t>(data[1]), data[3] != 0, static_cast<float>(get_u16(data, 4)) * 0.1F, get_u16(data, 6)};
}

Status2 read_status2(const Data& data) {
  return {static_cast<int8_t>(data[1]), static_cast<float>(get_i16(data, 2)) * 0.01F,
          static_cast<float>(get_i16(data, 4)) * kDegree, static_cast<float>(get_i16(data, 6)) * kDegree};
}

uint32_t read_u32(const Data& data) { return get_u32(data, 4); }

uint8_t read_mode(const Data& data) { return data[7]; }

NamePart read_name(const Data& data) {
  const bool whole = data[1] >= ' ';  // a letter, where V4.4 has its flag
  if (!whole && (data[2] < 1 || data[2] > 3)) return {};
  NamePart part{};
  part.whole = whole;
  part.first = whole ? uint8_t{0} : static_cast<uint8_t>((data[2] - 1U) * 5U);
  part.count = whole ? 7 : 5;
  for (std::size_t i = 0; i < part.count; ++i) {
    const auto letter = static_cast<char>(data[8U - part.count + i]);
    part.letters[i] = letter >= ' ' && letter <= '~' ? letter : ' ';
  }
  return part;
}

Motion fit(const Motion& m, const MotionScale& scale) {
  return {std::clamp(m.position, -scale.position, scale.position),
          std::clamp(m.velocity, -scale.velocity, scale.velocity), std::clamp(m.torque, -scale.torque, scale.torque),
          std::clamp(m.kp, 0.0F, scale.kp), std::clamp(m.kd, 0.0F, scale.kd)};
}

Data motion(const Motion& m, const MotionScale& scale) {
  const uint32_t p = pack(m.position, -scale.position, scale.position, 16);
  const uint32_t v = pack(m.velocity, -scale.velocity, scale.velocity, 12);
  const uint32_t kp = pack(m.kp, 0.0F, scale.kp, 12);
  const uint32_t kd = pack(m.kd, 0.0F, scale.kd, 12);
  const uint32_t t = pack(m.torque, -scale.torque, scale.torque, 12);
  return {static_cast<uint8_t>(p >> 8),
          static_cast<uint8_t>(p),
          static_cast<uint8_t>(v >> 4),
          static_cast<uint8_t>((v & 0x0FU) << 4 | kp >> 8),
          static_cast<uint8_t>(kp),
          static_cast<uint8_t>(kd >> 4),
          static_cast<uint8_t>((kd & 0x0FU) << 4 | t >> 8),
          static_cast<uint8_t>(t)};
}

Motion read_motion(const Data& d, const MotionScale& scale) {
  const uint32_t p = static_cast<uint32_t>(d[0]) << 8 | d[1];
  const uint32_t v = static_cast<uint32_t>(d[2]) << 4 | d[3] >> 4;
  const uint32_t kp = (d[3] & 0x0FU) << 8 | d[4];
  const uint32_t kd = static_cast<uint32_t>(d[5]) << 4 | d[6] >> 4;
  const uint32_t t = (d[6] & 0x0FU) << 8 | d[7];
  return {unpack(p, -scale.position, scale.position, 16), unpack(v, -scale.velocity, scale.velocity, 12),
          unpack(t, -scale.torque, scale.torque, 12), unpack(kp, 0.0F, scale.kp, 12), unpack(kd, 0.0F, scale.kd, 12)};
}

MotionReply read_motion_reply(const Data& d, const MotionScale& scale) {
  const uint32_t p = static_cast<uint32_t>(d[1]) << 8 | d[2];
  const uint32_t v = static_cast<uint32_t>(d[3]) << 4 | d[4] >> 4;
  const uint32_t t = (d[4] & 0x0FU) << 8 | d[5];
  return {d[0], unpack(p, -scale.position, scale.position, 16), unpack(v, -scale.velocity, scale.velocity, 12),
          unpack(t, -scale.torque, scale.torque, 12)};
}

Model identify(const char* name) {
  if (has(name, "X4")) return Model::kX4;
  if (!has(name, "X6")) return Model::kUnknown;
  if (has(name, "50")) return Model::kX6P20_50;
  if (has(name, "60")) return Model::kX6P20_60;
  return Model::kX6;
}

const ModelFacts& facts(Model model) {
  // Data sheets of the RMD-X4-P36-36-E-L, RMD-X6-P20-50-E-L and RMD-X6-P20-60-E. For a drive nobody knows: the smallest
  // peak torque, and the largest rated current, because a limit is sent as a percentage of it.
  static constexpr ModelFacts kX4{'4', 6.1F, 30.0F};
  static constexpr ModelFacts kX6Weak{'6', 9.5F, 45.0F};
  static constexpr ModelFacts kX6Strong{'6', 9.5F, 60.0F};
  static constexpr ModelFacts kNobody{'?', 9.5F, 30.0F};
  switch (model) {
    case Model::kX4: return kX4;
    case Model::kX6P20_60: return kX6Strong;
    case Model::kX6P20_50:
    case Model::kX6: return kX6Weak;
    case Model::kUnknown: break;
  }
  return kNobody;
}

}  // namespace trike::rmd
