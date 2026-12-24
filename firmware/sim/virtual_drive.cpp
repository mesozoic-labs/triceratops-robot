#include "virtual_drive.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace sim {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegree = kPi / 180.0;

constexpr double kPulses = 16384.0 * 36.0 / (2.0 * kPi);  // per rad of the output. The manual's encoder, an X4's gear
constexpr double kBootTime = 0.4;                         // s from power to the first answer. Estimated
constexpr double kLowestVolts = 18.0;
constexpr double kHottest = 100.0;         // degrees C, then the drive protects itself
constexpr double kCurrentLoop = 0.0003;    // s, time constant of the current. Estimated
constexpr double kOwnAcceleration = 30.0;  // rad/s2, of its speed and position loops. Set in the real drive with 0x43

constexpr uint16_t kUndervoltage = 1U << 2;
constexpr uint16_t kOvervoltage = 1U << 3;
constexpr uint16_t kMotorHot = 1U << 12;
constexpr uint16_t kLatched = 1U << 1 | 1U << 4 | 1U << 14;  // stall, overcurrent, encoder data: until a restart

int32_t little32(const Bytes& d, int at) {
  return static_cast<int32_t>(static_cast<uint32_t>(d[at]) | static_cast<uint32_t>(d[at + 1]) << 8 |
                              static_cast<uint32_t>(d[at + 2]) << 16 | static_cast<uint32_t>(d[at + 3]) << 24);
}
int16_t little16(const Bytes& d, int at) { return static_cast<int16_t>(d[at] | d[at + 1] << 8); }

void put_little(Bytes& d, int at, int bytes, long value) {
  for (int i = 0; i < bytes; ++i) d[at + i] = static_cast<uint8_t>(value >> (8 * i));
}

long clip(double value, double low, double high) { return std::lround(std::clamp(value, low, high)); }

const trike::config::DriveModel& row(bool x6_drive) {
  for (const trike::config::DriveModel& model : trike::config::kDrives) {
    if (is_x6(model) == x6_drive) return model;
  }
  throw std::logic_error("robot.yaml has lost this drive");
}

}  // namespace

bool is_x6(const trike::config::DriveModel& model) { return std::strstr(model.sku, "X6") != nullptr; }

const DriveType& x4() {
  static const DriveType type{row(false), 6.1, 30.0, 200.0, 1.5, 4.1};
  return type;
}

const DriveType& x6() {
  static const DriveType type{row(true), 9.5, 60.0, 450.0, 1.0, 2.4};
  return type;
}

Truth random_truth(std::mt19937& random, bool x6_drive) {
  const auto between = [&](double low, double high) {
    return std::uniform_real_distribution<double>(low, high)(random);
  };
  const auto coin = [&] { return std::uniform_int_distribution<int>(0, 1)(random) == 1; };
  const trike::config::DriveModel& data = (x6_drive ? x6() : x4()).data;
  Truth t;
  t.name = x6_drive ? "X6-P20-60-E" : "X4-P36-36-E-L";
  t.direction = coin() ? 1.0 : -1.0;
  t.zero = between(-kPi, kPi);
  t.torque_per_amp = data.torque_per_amp_rms * between(0.95, 1.05) * (coin() ? 1.0 : std::sqrt(0.5));  // or peak amps
  // The maker's figure for the X4 can be read in two ways, a factor of ten apart.
  t.inertia = (x6_drive ? 0.0254 : coin() ? 0.0106 : 0.1063) * between(0.9, 1.1);
  t.friction = x6_drive ? between(0.8, 1.6) : between(0.2, 0.6);
  t.damping = between(0.02, 0.1);
  t.command_delay = between(0.0003, 0.0015);
  t.reply_delay = between(0.0001, 0.0002);
  t.motion_position = coin() ? 12.5 : 12.566;
  t.motion_torque = coin() ? 24.0 : static_cast<double>(data.torque_range);  // before V4.4 it was 24 for all
  t.motion_kp = coin() ? 500.0 : 1000.0;
  t.motion_kd = coin() ? 5.0 : 50.0;
  t.rom_time = between(0.0, 0.1);
  t.rom_first = coin();
  t.short_name = coin();
  return t;
}

void VirtualDrive::go_limp() {
  mode_ = Mode::kLimp;
  coming_.clear();
  integral_ = 0.0;
}

void VirtualDrive::write_rom(double now) {
  ++rom_writes_;
  rom_busy_until_ = now + truth_.rom_time;
}

double VirtualDrive::answers_at(double now) const {
  const double soon = now + truth_.reply_delay;
  return truth_.rom_first ? std::max(soon, rom_busy_until_) : soon;
}

void VirtualDrive::supply(double volts, double step) {
  volts_ = volts;
  const bool power = plugged && volts > kLowestVolts;
  if (!power) {
    if (powered_) forget_turns_ = true;  // it finds only its place within one turn again (2.36, index 4)
    powered_ = false;
    boot_left_ = kBootTime;
    errors_ = 0;
    torque_ = 0.0;
    power_used_ = 0.0;
    run_time_ = 0.0;
    go_limp();
  } else if (!powered_) {
    boot_left_ -= step;
    if (boot_left_ <= 0.0) {
      powered_ = true;
      if (next_node_ != 0) node_ = next_node_;
      next_node_ = 0;
      rom_zero_ = next_zero_;
    }
  }
  run_time_ += step;

  // Copper loss warms the winding, the winding warms the case, the case warms the air.
  const double current = torque_ / type_.data.torque_per_amp_rms;
  const double loss = 1.5 * current * current * type_.data.line_resistance;  // three phases of half that resistance
  const double inward = (winding_ - case_) / type_.winding_to_case;
  const double outward = (case_ - 25.0) / type_.case_to_air;
  winding_ += heat_speed * step * (loss - inward) / type_.winding_heat;
  case_ += heat_speed * step * (inward - outward) / type_.case_heat;
  if (powered_) power_used_ = 1.5 + loss + torque_ * speed_;

  const auto flag = [this](uint16_t bit, bool on) {
    errors_ = static_cast<uint16_t>(on ? errors_ | bit : errors_ & ~bit);
  };
  if (powered_) {
    flag(kUndervoltage, volts < 20.0);
    if (volts > 57.0) flag(kOvervoltage, true);  // stays until a restart
    flag(kMotorHot, winding_ > kHottest);
    if (errors_ != 0) go_limp();
  }
}

double VirtualDrive::torque(double output_angle, double output_speed, double now, double step) {
  if (forget_turns_ && !powered_) {
    turns_ = 2.0 * kPi * std::round((truth_.direction * output_angle + truth_.zero - rom_zero_) / (2.0 * kPi));
  }
  if (powered_) forget_turns_ = false;
  if (!truth_.angle_stuck) angle_ = truth_.direction * output_angle + truth_.zero - rom_zero_ - turns_;
  speed_ = truth_.direction * output_speed;
  if (!truth_.speed_stuck) told_speed_ = speed_;
  if (!powered_) return 0.0;

  while (!coming_.empty() && coming_.front().when <= now) {
    obey(coming_.front(), now);
    coming_.pop_front();
  }
  // Nobody has spoken to it for too long: it cuts its output (2.32). With 0 it goes on for ever.
  if (timeout_ms_ > 0 && truth_.timeout_works && now - last_frame_ > timeout_ms_ * 0.001) go_limp();

  double wanted = 0.0;
  double limit = type_.data.stall_torque;
  const Order& o = order_;
  switch (mode_) {
    case Mode::kLimp: break;
    case Mode::kTorque: wanted = o.torque; break;
    case Mode::kMotion: wanted = o.kp * (o.angle - angle_) + o.kd * (o.speed - told_speed_) + o.torque; break;
    case Mode::kHold:
    case Mode::kSpeed:
    case Mode::kPosition: {
      limit = std::min(limit, o.limit);
      double goal = o.speed;
      if (mode_ != Mode::kSpeed) {
        // As fast as it can still stop, and no faster than asked.
        const double error = o.angle - angle_;
        const double brake = std::sqrt(2.0 * 0.5 * kOwnAcceleration * std::fabs(error));
        goal = std::copysign(std::min({std::fabs(o.speed), brake, 6.0 * std::fabs(error)}), error);
      }
      ramp_ += std::clamp(goal - ramp_, -kOwnAcceleration * step, kOwnAcceleration * step);
      const double gain = 2.0;  // N m per rad/s. All three gains suit a free rotor as well as a heavy disc
      const double plain = gain * (ramp_ - speed_) + integral_;
      if (std::fabs(plain) < limit) integral_ += 6.0 * gain * (ramp_ - speed_) * step;
      wanted = plain;
      break;
    }
  }
  wanted = std::clamp(wanted, -limit, limit);
  // At its highest speed the voltage is used up, and no torque is left along the motion.
  const double fastest = type_.data.no_load_speed * volts_ / type_.data.rated_voltage;
  if (wanted * speed_ > 0.0) wanted *= std::clamp((fastest - std::fabs(speed_)) / (0.2 * fastest), 0.0, 1.0);
  torque_ = mode_ == Mode::kLimp ? 0.0 : torque_ + (wanted - torque_) * std::min(step / kCurrentLoop, 1.0);
  return truth_.direction * torque_;
}

void VirtualDrive::obey(const Order& order, double) {
  if (order.mode != mode_) {
    ramp_ = speed_;
    integral_ = 0.0;
  }
  mode_ = order.mode;
  order_ = order;
}

double VirtualDrive::percent_limit(uint8_t percent) const {
  if (percent == 0) return type_.data.stall_torque;  // 0 means "no limit" (2.19, 2.23)
  return percent * 0.01 * type_.rated_current * type_.data.torque_per_amp_rms;
}

// The answer to every motion command and to 0x9C (2.14). Speed and angle come in whole degrees.
Bytes VirtualDrive::status2(uint8_t command) const {
  Bytes r{command};
  put_little(r, 1, 1, clip(winding_, -128, 127));
  put_little(r, 2, 2, clip(torque_ / truth_.torque_per_amp * 100.0, -32768, 32767));
  put_little(r, 4, 2, clip(told_speed_ * truth_.speed_told / kDegree, -32768, 32767));
  put_little(r, 6, 2, static_cast<long>(std::remainder(angle_ / kDegree, 65536.0)));
  return r;
}

bool VirtualDrive::receive(uint32_t id, const Bytes& d, double now, uint32_t& reply_id, Bytes& r) {
  if (!powered_ || !hears || now < rom_busy_until_) return false;
  Order order;
  order.when = now + truth_.command_delay;

  if (id == 0x400U + static_cast<unsigned>(node_)) {  // motion mode, chapter 4
    last_frame_ = now;
    if (truth_.unknown_command == 0x400 || truth_.deaf) return false;
    const auto part = [](unsigned code, double full, unsigned bits) { return full * code / ((1U << bits) - 1.0); };
    order.mode = Mode::kMotion;
    const double turns = 2.0 * kPi * truth_.motion_turns;
    order.angle = part(d[0] << 8 | d[1], 2.0 * truth_.motion_position, 16) - truth_.motion_position - turns;
    order.speed = part(d[2] << 4 | d[3] >> 4, 2.0 * truth_.motion_velocity, 12) - truth_.motion_velocity;
    order.kp = part((d[3] & 15) << 8 | d[4], truth_.motion_kp, 12);
    order.kd = part(d[5] << 4 | d[6] >> 4, truth_.motion_kd, 12);
    order.torque = part((d[6] & 15) << 8 | d[7], 2.0 * truth_.motion_torque, 12) - truth_.motion_torque;
    if (errors_ == 0) coming_.push_back(order);
    const auto code = [](double value, double full, unsigned bits) {
      return static_cast<unsigned>(clip((value / full + 1.0) * 0.5 * ((1U << bits) - 1.0), 0.0, (1U << bits) - 1.0));
    };
    const unsigned p = code(angle_ + turns, truth_.motion_position, 16);
    const unsigned v = code(told_speed_ * truth_.speed_told, truth_.motion_velocity, 12);
    const unsigned t = code(torque_, truth_.motion_torque, 12);
    reply_id = 0x500U + static_cast<unsigned>(node_);
    const unsigned bytes[] = {static_cast<unsigned>(node_), p >> 8, p, v >> 4, (v & 15) << 4 | t >> 8, t};
    std::transform(std::begin(bytes), std::end(bytes), r.begin(), [](unsigned b) { return static_cast<uint8_t>(b); });
    return true;
  }

  if (id != 0x140U + static_cast<unsigned>(node_)) return false;
  last_frame_ = now;
  const bool moves = d[0] == 0x80 || (d[0] >= 0xA1 && d[0] <= 0xA9);
  if (d[0] == truth_.unknown_command || (truth_.deaf && moves)) return false;
  reply_id = 0x240U + static_cast<unsigned>(node_);
  r = {d[0]};
  switch (d[0]) {
    case 0xA1:  // 2.18
      order.mode = Mode::kTorque;
      order.torque = little16(d, 4) * 0.01 * truth_.torque_per_amp;
      break;
    case 0xA2:  // 2.19
      order.mode = Mode::kSpeed;
      order.speed = little32(d, 4) * 0.01 * kDegree;
      order.limit = percent_limit(d[1]);
      break;
    case 0xA4:  // 2.20
    case 0xA9:  // 2.23
      order.mode = Mode::kPosition;
      order.speed = static_cast<uint16_t>(little16(d, 2)) * kDegree;
      if (order.speed == 0.0) order.speed = 1000.0;  // 0 means "no limit"
      order.angle = little32(d, 4) * 0.01 * kDegree;
      order.limit = d[0] == 0xA9 ? percent_limit(d[1]) : type_.data.stall_torque;
      break;
    case 0x80:  // 2.16
      go_limp();
      r = d;
      return true;
    case 0x81:  // 2.17: stops and stays there, stiff
      order.mode = Mode::kHold;
      order.angle = angle_;
      order.speed = 1000.0;
      order.limit = type_.data.stall_torque;
      if (errors_ == 0) coming_.push_back(order);
      r = d;
      return true;
    case 0x92:  // 2.11, many turns, 0.01 degree
      put_little(r, 4, 4, std::lround(angle_ / kDegree * 100.0));
      return true;
    case 0x94:  // 2.12, one turn from -180 to 180 degrees since V4.4. It was 0 to 360 before
      put_little(r, 4, 4, std::lround(std::remainder(angle_, 2.0 * kPi) / kDegree * 100.0));
      return true;
    case 0x9A:  // 2.13
      put_little(r, 1, 1, clip(winding_, -128, 127));
      r[3] = mode_ == Mode::kLimp ? 0 : 1;
      put_little(r, 4, 2, std::lround(volts_ * 10.0));
      put_little(r, 6, 2, errors_);
      return true;
    case 0x9C: r = status2(0x9C); return true;  // 2.14
    case 0x9D:                                  // 2.15
      put_little(r, 1, 1, clip(winding_, -128, 127));
      return true;
    case 0x70:  // 2.26
      r[7] = mode_ == Mode::kSpeed ? 2 : mode_ == Mode::kPosition || mode_ == Mode::kHold ? 3 : 1;
      return true;
    case 0x76:  // 2.27: starts again, without an answer
      powered_ = false;
      boot_left_ = kBootTime;
      errors_ &= static_cast<uint16_t>(~kLatched);
      forget_turns_ = true;
      go_limp();
      return false;
    case 0xB1: put_little(r, 4, 4, std::lround(run_time_ * 1000.0)); return true;  // 2.30
    case 0xB2: put_little(r, 4, 4, 20250301); return true;                         // 2.31
    case 0xB3:                                                                     // 2.32
      timeout_ms_ = static_cast<uint32_t>(little32(d, 4));
      write_rom(now);
      if (truth_.timeout_echo) r = d;
      return true;
    case 0xB4:
      write_rom(now);
      r = d;
      return true;  // 2.33
    case 0xB5: {    // 2.34: byte 1 is always 1, byte 2 chooses five letters
      const std::size_t first = truth_.short_name ? 1 : 3;
      const int part = truth_.only_first_part ? d[1] : d[2];
      std::size_t at = truth_.short_name ? 0 : (part - std::size_t{1}) * 5;
      if (!truth_.short_name) r[1] = 1, r[2] = static_cast<uint8_t>(part);
      for (std::size_t i = first; i < 8; ++i, ++at) {
        r[i] = at < truth_.name.size() ? static_cast<uint8_t>(truth_.name[at]) : uint8_t{0};
      }
      return true;
    }
    // Encoder pulses: 2.6 from the drive's zero, 2.7 without it, 2.8 the zero itself.
    case 0x60: put_little(r, 4, 4, std::lround(angle_ * kPulses)); return true;
    case 0x61: put_little(r, 4, 4, std::lround((angle_ + rom_zero_) * kPulses)); return true;
    case 0x62: put_little(r, 4, 4, std::lround(rom_zero_ * kPulses)); return true;
    case 0x63:  // 2.9
    case 0x64:  // 2.10: this place becomes zero. The answer tells it in pulses
      next_zero_ = d[0] == 0x64 ? rom_zero_ + angle_ : little32(d, 4) / kPulses;
      put_little(r, 4, 4, std::lround(next_zero_ * kPulses));
      write_rom(now);
      return true;
    case 0x20:  // 2.36. Both take effect at the next start
      if (d[1] == 1) next_zero_ = rom_zero_ + angle_;
      if (d[1] == 5) next_node_ = little32(d, 4);
      write_rom(now);
      r = d;
      return true;
    case 0x30:
    case 0x42: r = d; return true;
    default: return false;  // a command it does not know
  }
  if (errors_ == 0) coming_.push_back(order);
  r = status2(d[0]);
  return true;
}

}  // namespace sim
