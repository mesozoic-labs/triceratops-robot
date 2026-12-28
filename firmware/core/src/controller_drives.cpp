// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Targets, limits, and what is sent to which drive in which cycle. When and why stands in controller.cpp.
#include <algorithm>
#include <cmath>

#include "trike/controller.hpp"
#include "trike/kinematics.hpp"

namespace trike {

using link::Mode;
using link::Result;
using link::State;

namespace {

namespace flag = link::slot_flag;
namespace warning = link::warning;

using Purpose = Drive::Purpose;

constexpr float kCycle = 1.0F / static_cast<float>(config::kLoopHz);  // s

// From this share of the speed limit on, less and less torque is allowed along the motion, down to nothing at the
// limit. The band is wide for the lightest rotor an X4 may have (0.0106 kg m2): with 3 N·m it gains 0.85 rad/s in the 3
// ms before the board can react. It can be narrower once the bench has measured the inertia.
constexpr float kTaperStart = 0.5F;

// Toward its soft limit a joint, and its target, may only be as fast as something that can still brake there with this.
// Without it a hard step of the target at kp = 500 ran past the soft limit and into the stop, and the robot sat down.
// 50 is about a third of what the torque limit can do for the heaviest joint of the model.
constexpr float kBraking = 50.0F;  // rad/s2

// s that a joint may need to stop with the damping of SITTING. If it would pass its soft limit in that time, it gets
// that damping, also when nobody asked for any: a torque of 2 N·m alone threw a light joint into its stop.
constexpr float kStopTime = 0.07F;

// In the motion mode the drive goes on by itself until the next frame takes over: one cycle, and its own delay.
constexpr float kAlone = kCycle + 0.001F;  // s

constexpr float kBenchHoldKp = 5.0F;  // a bench drive's output may be free, so it is held softly
constexpr float kBenchHoldKd = 0.3F;

// Two legs of one side come closer to each other only as fast as they can still brake with this before they reach the
// distance of leg_clash_guard. It checks targets, and a leg swings past its target if it arrives there fast.
constexpr float kLegBraking = 10.0F;  // m/s2

constexpr float kTooClose = config::kClashMinDistance - 0.015F;  // m, robot_config.hpp tells why
constexpr float kLegFade = 0.010F;  // m below that distance in which torque and speed commands fade to nothing
constexpr float kFast = 1.0F;       // rad/s. A slower joint may be carrying the robot, so its spring keeps pulling

constexpr float kLag = 0.015F;  // s. So late does the heaviest joint follow a speed (inertia over damping, and the bus)

// N·m/rad. Less stiffness counts as none: the motion mode could not express it, and after a change from stiff to loose
// a rest of the old value stays for a long time, because each command starts from where the one before it had come.
constexpr float kNoKp = 0.05F;

constexpr uint32_t kIdleCycles = 4;     // a limp drive gets a frame every 8 ms
constexpr uint32_t kStatusCycles = 10;  // each bus carries one extra question every 20 ms
constexpr uint8_t kLimpRequests = 10;   // in a row, until the drive confirms
constexpr float kLimpTime = 0.1F;       // s to confirm. By then it has been asked a dozen times
constexpr float kNoPower = 0.1F;        // s of silence after which a limp drive has no power
constexpr uint32_t kLoadWindowUs = 100'000;
constexpr uint32_t kBitsPerFrame = 125;  // 8 data bytes: 111 bits, and up to 24 more for bit stuffing
constexpr uint8_t kBusyPercent = 70;

constexpr float kAccessTime = 0.1F;  // s for a drive to answer a question

constexpr float kAcross = 0.05F;  // rad. A target so far on the other side of the joint sends the motor back

// How much more a frame may ask for than allowed, from the rounding of its own numbers.
constexpr float kRounding = 0.001F;

// What brakes a joint that must not go on.
float damping(const Drive& d) { return d.motion_in_use ? config::kStandKd : kBoardKdMax; }

// The locked arm of the motor rig swings on after each jump of the torque. So a drive there gets at most rig_jump more
// than Drive::ramp. That follows the torque towards zero at once, and away from it only so fast that zero to rig_torque
// takes rise_time (profiles.bench.limits in robot.yaml).
float follow(const Drive& d, float torque) {
  const float step = d.data().rig_torque / config::kRigRiseTime * kCycle;
  const float before = d.ramp * torque > 0.0F ? std::fabs(d.ramp) : 0.0F;
  return std::copysign(std::min(std::fabs(torque), before + step), torque);
}

// False while the joint is far from its target and comes no nearer, although the motor pushes hard toward it.
bool follows(const Drive& d, float asked, bool held_back, uint64_t now) {
  const float way = d.target.position - d.position(now);
  if (d.target.kp < kNoKp || std::fabs(way) < config::kBlockedAngle || way * asked <= 0.0F) return true;
  if (!held_back && std::fabs(asked) < config::kBlockedTorque * d.limits().torque) return true;
  const float toward = way > 0.0F ? d.joint_velocity() : -d.joint_velocity();
  return toward > config::kBlockedAngle / config::kBlockedTime;
}

uint8_t torque_percent(const Drive& d, float torque) {
  const float rated = rmd::facts(d.model).rated_current * d.data().torque_per_amp_rms;
  return static_cast<uint8_t>(std::clamp(100.0F * torque / rated, 1.0F, 255.0F));
}

// The commands a person may pass to a drive by hand. None of them can move it, silence it for good or switch off its
// protection. Everything else is refused, also what the manual adds later.
bool may_pass(const uint8_t (&data)[8]) {
  const uint32_t value = rmd::read_u32({data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]});
  switch (static_cast<rmd::Command>(data[0])) {
    case rmd::Command::kReadGains:
    case rmd::Command::kReadAcceleration:
    case rmd::Command::kReadEncoder:
    case rmd::Command::kReadEncoderRaw:
    case rmd::Command::kReadEncoderZero:
    case rmd::Command::kWriteZero:
    case rmd::Command::kWriteZeroHere:
    case rmd::Command::kReadMode:
    case rmd::Command::kReset:
    case rmd::Command::kShutDown:
    case rmd::Command::kReadAngle:
    case rmd::Command::kReadAngleOneTurn:
    case rmd::Command::kReadStatus1:
    case rmd::Command::kReadStatus2:
    case rmd::Command::kReadStatus3:
    case rmd::Command::kReadRuntime:
    case rmd::Command::kReadVersion:
    case rmd::Command::kReadModel: return true;
    case rmd::Command::kSetTimeout: return value >= 1 && value <= 1000;  // 0 would switch the protection off
    case rmd::Command::kSetBaudrate: return data[7] == 0;                // 1 Mbit/s, or the drive would be lost to us
    case rmd::Command::kFunction:
      switch (static_cast<rmd::Function>(data[1])) {
        case rmd::Function::kClearTurns:
        case rmd::Function::kSaveTurns: return true;
        case rmd::Function::kSetCanId: return value >= 1 && value <= 32;
        default: return false;
      }
    default: return false;
  }
}

}  // namespace

// --- targets ---------------------------------------------------------------------------------------------------------

void Controller::go_limp() {
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    d.active = false;
    d.motion_in_use = false;
    d.from = d.goal = d.target = Target{};
    d.applied_torque = 0.0F;
    d.limp_confirmed = false;
    d.limp_requests = 0;
    d.limp_wanted = 0;
  }
}

// Every drive that is there keeps its joint where it is.
void Controller::hold_still() {
  commands_since_arming_ = 0;
  voltage_agreed_ = now_;
  overspeed_cycles_.fill(0);
  mismatch_count_.fill(0);
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    d.active = d.online;
    d.motion_in_use = d.online && (probed_ & 1U << i) != 0;
    if (d.motion_in_use) {  // asked for a moment ago. It may count other whole turns than 0x92 does
      d.angle = d.motion_angle;
      d.angle_time = d.motion_time;
    }
    d.angle_jump = 0.0F;
    d.angle_mismatch = 0.0F;
    d.contradicts = false;
    d.ramp = 0.0F;
    d.pushes = 0.0F;
    d.followed = now_;
    const float here = d.position(now_);
    armed_at_[i] = here;
    was_inside_[i] = false;
    const float hold = std::clamp(here, d.slot->soft.low, d.slot->soft.high);
    const float kp = d.is_bench() ? kBenchHoldKp : config::kStandKp;
    const float kd = d.is_bench() ? kBenchHoldKd : config::kStandKd;
    d.goal = {Mode::kImpedance, hold, 0.0F, 0.0F, kp, kd};
    d.from = d.target = {Mode::kImpedance, hold, 0.0F, 0.0F, 0.0F, kd};
  }
}

// Works out this cycle's targets.
void Controller::move_targets() {
  std::array<Target, config::kMaxSlots> next{};
  for (uint8_t i = 0; i < count(); ++i) {
    if (drives_[i].active) next[i] = next_target(drives_[i]);
  }
  if (state_ == State::kActive) guard_legs(next);
  for (uint8_t i = 0; i < count(); ++i) drives_[i].target = next[i];
}

// The highest speed at this angle, for way = 1 upward and for way = -1 downward.
float Controller::fastest(const Drive& d, float angle, float way) const {
  const float room = way > 0.0F ? d.slot->soft.high - angle : angle - d.slot->soft.low;
  return std::min(d.limits().velocity, std::sqrt(2.0F * kBraking * std::max(room, 0.0F)));
}

Target Controller::next_target(const Drive& d) {
  const Limits limits = d.limits();
  const float here = d.position(now_);
  const float speed = d.joint_velocity();
  Target t = d.goal;

  if (state_ == State::kSitting) {
    // Braking by a wrong speed is pushing. So a drive that contradicts itself is let go, and the others brake.
    t = d.contradicts ? Target{} : Target{Mode::kImpedance, here, 0.0F, 0.0F, 0.0F, config::kDampKd};
  } else if (state_ == State::kArming) {
    t.kp *= std::min(since(entered_) / config::kGainRampTime, 1.0F);
  } else if (t.mode == Mode::kImpedance) {
    // From one command of the computer to the next in a straight line. After the last one the joint waits there.
    const float periods = since(command_time_) * 1e6F / static_cast<float>(command_period_us_);
    const float share = std::min(periods, 1.0F);
    const auto between = [share](float from, float to) { return from + share * (to - from); };
    t = {t.mode,
         between(d.from.position, d.goal.position),
         between(d.from.velocity, d.goal.velocity),
         between(d.from.torque, d.goal.torque),
         between(d.from.kp, d.goal.kp),
         between(d.from.kd, d.goal.kd)};
    if (periods > 3.0F) t.velocity = 0.0F;  // the stream has a gap: do not push on
  }
  if (t.mode == Mode::kIdle) return {Mode::kIdle, here, 0.0F, 0.0F, 0.0F, 0.0F};  // its numbers may be anything
  if (t.mode == Mode::kTorque) t = {Mode::kTorque, here, 0.0F, t.torque, 0.0F, 0.0F};

  // How stiff. The drive's own loop can do more than this board, which sees the joint 3 ms late.
  const float kp = std::min(t.kp, d.motion_in_use ? config::kWalkKp : kBoardKpMax);
  const float kd = std::min(t.kd, d.motion_in_use ? config::kWalkKd : kBoardKdMax);
  if (state_ == State::kActive && t.mode == Mode::kImpedance && (kp < t.kp || kd < t.kd)) warn(warning::kGainsClamped);
  t.kp = kp;
  t.kd = kd;
  const config::Range& soft = d.slot->soft;
  const float soon = here + kStopTime * speed;
  if (t.mode == Mode::kImpedance && (soon < soft.low || soon > soft.high)) t.kd = std::max(t.kd, damping(d));

  const float torque = std::clamp(t.torque, -limits.torque, limits.torque);
  if (torque != t.torque) warn(warning::kTorqueClamped);
  t.torque = torque;

  const float velocity = std::clamp(t.velocity, -limits.velocity, limits.velocity);
  if (velocity != t.velocity) warn(warning::kSpeedClamped);
  t.velocity = velocity;

  const bool springs = t.mode == Mode::kImpedance && t.kp > kNoKp;
  if (springs || t.mode == Mode::kPosition) {
    const float inside = std::clamp(t.position, soft.low, soft.high);
    if (inside != t.position) warn(warning::kPositionClamped);
    t.position = inside;
  } else {
    t.position = here;
  }
  if (springs) {
    const float before = d.target.position;
    const float step = fastest(d, before, t.position > before ? 1.0F : -1.0F) * kCycle;
    const float reachable = std::clamp(t.position, before - step, before + step);
    if (std::fabs(reachable - t.position) > 0.01F * step) warn(warning::kSpeedClamped);
    // Once more, so that a joint which rests outside on its stop is never given a target out there.
    t.position = std::clamp(reachable, soft.low, soft.high);
    // The joint itself may be faster than allowed, if it lags behind its target. Then it is not pulled on, only braked.
    const bool rushes = std::fabs(speed) > std::max(fastest(d, here, speed), kFast);
    if (rushes && (t.position - here) * speed > 0.0F) t.position = std::clamp(here, soft.low, soft.high);
  }
  const float way = t.velocity < 0.0F ? -1.0F : 1.0F;
  const float most = std::min(fastest(d, t.position, way), fastest(d, here + kLag * speed, way));
  t.velocity = way * std::min(std::fabs(t.velocity), most);

  // Holding back the torque does not stop a leg that falls. So a joint that is faster than allowed is not pushed on, and
  // damping pulls it back: to its limit at first, to a standstill where OVERSPEED would let the leg fall freely.
  // Nothing falls on the bench. There this would only make a light rotor swing to and fro at its limit.
  if (!is_bench() && t.mode == Mode::kImpedance && std::fabs(speed) > limits.velocity) {
    const float excess = std::min((std::fabs(speed) / limits.velocity - 1.0F) / (kOverspeedFactor - 1.0F), 1.0F);
    const float more = std::max(damping(d) - t.kd, 0.0F);
    if (t.torque * speed > 0.0F) t.torque = 0.0F;
    t.velocity = (t.kd * t.velocity + more * std::copysign(limits.velocity, speed)) / (t.kd + more);
    if (t.velocity * speed > 0.0F) t.velocity *= 1.0F - excess;
    t.kd += more;
  }
  return t;
}

// leg_clash_guard: targets that bring two legs together too fast are held back, and at the end of the way both legs
// keep the targets they had. What counts is the smaller distance, of the targets or of the legs, for one may be late.
// If the legs are about to touch all the same, because a torque throws them together, those that close in have to
// brake.
void Controller::guard_legs(std::array<Target, config::kMaxSlots>& next) {
  Joints wanted{};
  Joints before{};
  Joints here{};
  for (uint8_t i = 0; i < count(); ++i) {
    wanted[i] = next[i].position;
    before[i] = drives_[i].target.position;
    here[i] = drives_[i].position(now_);
  }
  for (std::size_t side = 0; side < 2; ++side) {
    const float measured = leg_distance(side, here);
    const float now = leg_distance(side, before);
    const float closer = now - leg_distance(side, wanted);
    const float room = std::min(now, measured) - config::kClashMinDistance;
    const float most = std::sqrt(2.0F * kLegBraking * std::max(room, 0.0F)) * kCycle;
    const float share = closer > most ? most / closer : 1.0F;

    // Torque and speed commands push past any target. They fade where no target may be, and vanish if the legs could
    // not stop in time. Damping takes their place.
    Joints change{};
    const bool brake = look_ahead(side, here, change) < kTooClose;
    const float push = brake ? 0.0F : std::clamp(1.0F + (measured - config::kClashMinDistance) / kLegFade, 0.0F, 1.0F);
    if (share == 1.0F && push == 1.0F) continue;  // also without a pair of legs: their distance is infinite
    warn(warning::kLegGuard);
    for (const std::size_t leg : {side, side + 2}) {
      for (const uint8_t i : leg_slots_[leg]) {
        const Drive& d = drives_[i];
        const config::Range& soft = d.slot->soft;
        const float speed = d.joint_velocity();
        Target& t = next[i];
        t.position = std::clamp(before[i] + share * (wanted[i] - before[i]), soft.low, soft.high);  // or on its stop
        // A joint that moves the legs apart stays free. If it were braked too, the others would close in even faster.
        const bool turns_back = t.velocity * speed < 0.0F || t.torque * speed < 0.0F;
        if (change[i] > 0.0F && !turns_back) continue;
        // A fast joint that lags behind its target would be pulled on. A slow one may be carrying the robot.
        const bool pulled = (t.position - here[i]) * speed > 0.0F;
        if (brake && pulled && std::fabs(speed) > kFast) t.position = std::clamp(here[i], soft.low, soft.high);
        t.velocity *= push;
        t.torque *= push;
        t.kd = std::max(t.kd, (1.0F - push) * damping(d));
      }
    }
  }
}

// The guard's distance on one side of the robot, or infinity if the profile has not both of its legs.
float Controller::leg_distance(std::size_t side, const Joints& joints) const {
  LegPose pose[2];
  for (std::size_t end = 0; end < 2; ++end) {
    const std::size_t leg = side + 2 * end;  // config::Leg: front left, front right, rear left, rear right
    const auto& slot = leg_slots_[leg];
    if (slot[0] >= count() || slot[1] >= count() || slot[2] >= count()) return INFINITY;
    pose[end] = forward(config::kLegs[leg], {joints[slot[0]], joints[slot[1]], joints[slot[2]]});
  }
  return side_view_distance(pose[0], pose[1]);
}

// How the motion of each joint alone changes the distance between the legs of one side in the time it needs to stop.
// Returns how close they come if all joints that close in go on like that, and all others stop at once. A light joint
// that moves away does stop at once, while the heavy roll goes on: a look straight ahead was too hopeful, and legs
// touched.
float Controller::look_ahead(std::size_t side, const Joints& here, Joints& change) const {
  const float now = leg_distance(side, here);
  if (now == INFINITY) return now;
  float least = now;
  for (const std::size_t leg : {side, side + 2}) {
    for (const uint8_t i : leg_slots_[leg]) {
      Joints soon = here;
      soon[i] += kStopTime * drives_[i].joint_velocity();
      change[i] = leg_distance(side, soon) - now;
      least += std::min(change[i], 0.0F);
    }
  }
  return least;
}

bool Controller::legs_too_close() const {
  Joints here{};
  for (uint8_t i = 0; i < count(); ++i) here[i] = drives_[i].position(now_);
  return leg_distance(0, here) < kTooClose || leg_distance(1, here) < kTooClose;
}

// --- from a target to a frame ----------------------------------------------------------------------------------------

// The torque such a command makes at this moment, joint sign. The drive works it out in the same way (manual, 4.2).
float Controller::torque_for(const Drive& d, const rmd::Motion& m) const {
  return d.sign() * (m.kp * (m.position - d.angle_at(now_)) + m.kd * (m.velocity - d.velocity) + m.torque);
}

// Brings a joint torque inside every limit, for where the joint is and how it moves. Only torque that drives the motion
// or pushes outward is held back further, so a torque that brakes keeps the full limit. Nothing here may be steep: the
// joint answers 3 ms late, and a torque that depended strongly on its speed swung to and fro at the soft limit.
float Controller::allowed_torque(const Drive& d, float asked) const {
  const float way = asked < 0.0F ? -1.0F : 1.0F;
  const float q = d.position(now_);
  const float share = way * d.joint_velocity() / d.limits().velocity;
  float most = d.limits().torque * std::clamp((1.0F - share) / (1.0F - kTaperStart), 0.0F, 1.0F);
  // Between the soft limit and the stop it falls to nothing.
  const config::Range& soft = d.slot->soft;
  const config::Range& stop = d.slot->stop;
  const float room = way > 0.0F ? stop.high - q : q - stop.low;
  const float band = way > 0.0F ? stop.high - soft.high : soft.low - stop.low;
  if (band > 0.0F) most *= std::clamp(room / band, 0.0F, 1.0F);
  if (d.is_bench()) most = std::min(most, std::max(way * d.ramp, 0.0F) + d.data().rig_jump);
  return way * std::min(std::fabs(asked), most);
}

CanFrame Controller::command_frame(Drive& d) {
  const uint32_t id = config::kCanCommand + d.slot->node;
  const Target& t = d.target;
  if (t.mode == Mode::kSpeed || t.mode == Mode::kPosition) {
    // The drive's own loops. They are told how much torque they may use, and what they do use shows how that may grow.
    const float ahead = t.position - d.position(now_);
    const float way = t.mode == Mode::kSpeed ? t.velocity : std::fabs(ahead) > kAcross ? ahead : 0.0F;
    if (way * d.pushes < 0.0F) d.ramp = 0.0F;
    if (way != 0.0F) d.pushes = way;
    const float most = std::min(d.limits().torque, std::fabs(d.ramp) + d.data().rig_jump);
    d.ramp = follow(d, d.joint_torque());
    d.applied_torque = t.torque > 0.0F ? std::min(t.torque, most) : most;
    const uint8_t percent = torque_percent(d, d.applied_torque);
    if (t.mode == Mode::kSpeed) return {id, rmd::speed(d.sign() * t.velocity, percent)};
    return {id, rmd::position_force(d.drive_angle(t.position), std::fabs(t.velocity), percent)};
  }

  // Written around the angle that the drive itself reports, so that neither whole turns nor a small error in the full
  // scale of the motion mode can turn into torque.
  const float s = d.sign();
  rmd::Motion m{d.angle_at(now_) + s * (t.position - d.position(now_)), s * t.velocity, s * t.torque, t.kp, t.kd};
  if (d.motion_in_use) m = rmd::fit(m, d.motion_scale());
  const float asked = torque_for(d, m);
  const auto share_of = [&](float torque) {
    return std::fabs(torque) > kRounding ? allowed_torque(d, torque) / torque : 1.0F;
  };
  float share = share_of(asked);
  // The joint moves on while the drive is alone, and its spring stretches: 10 N·m more at 8 rad/s with kp = 500.
  if (d.motion_in_use) share = std::min(share, share_of(asked - s * m.kp * d.velocity * kAlone));
  const bool held_back = std::fabs(asked) * (1.0F - share) > kRounding;
  if (held_back) warn(warning::kTorqueClamped);
  d.applied_torque = asked * share;
  if (follows(d, asked, held_back, now_)) d.followed = now_;
  if (d.applied_torque != 0.0F) d.pushes = d.applied_torque;
  if (d.is_bench()) d.ramp = follow(d, d.applied_torque);
  if (!d.motion_in_use) return {id, rmd::torque(s * d.applied_torque / d.torque_per_amp())};

  // In this mode the drive makes the torque by itself. It is held at the limit by making it softer.
  m.torque *= share;
  m.kp *= share;
  m.kd *= share;
  return {config::kCanMotionCommand + d.slot->node, rmd::motion(m, d.motion_scale())};
}

// The last gate before the bus. It reads the finished frame back and works out what the drive will do with it. It never
// stops anything unless this firmware has a bug, and then the drives go limp.
bool Controller::within_limits(const Drive& d, const CanFrame& frame) const {
  const Limits limits = d.limits();
  const float most_torque = limits.torque * (1.0F + kRounding);
  const float most_speed = limits.velocity * (1.0F + kRounding) + rmd::kDegree;  // 0xA9 cannot say less than 1 degree/s
  const config::Range& soft = d.slot->soft;

  if (frame.id == config::kCanMotionCommand + d.slot->node) {
    const rmd::MotionScale scale = d.motion_scale();
    const rmd::Motion m = rmd::read_motion(frame.data, scale);
    // Every number is rounded to one of 4096 or 65536 steps, so the torque may be off by half a step of each.
    const float position_step = 2.0F * scale.position / 65535.0F;
    const float rounding = (m.kp * position_step + std::fabs(m.position - d.angle_at(now_)) * scale.kp / 4095.0F +
                            m.kd * 2.0F * scale.velocity / 4095.0F +
                            std::fabs(m.velocity - d.velocity) * scale.kd / 4095.0F + 2.0F * scale.torque / 4095.0F) *
                           0.5F;
    const float q = d.position(now_) + d.sign() * (m.position - d.angle_at(now_));
    const float margin = position_step + kRounding;
    return std::fabs(torque_for(d, m)) <= most_torque + rounding && std::fabs(m.velocity) <= most_speed + 0.02F &&
           m.kp <= config::kWalkKp + scale.kp / 4095.0F && m.kd <= config::kWalkKd + scale.kd / 4095.0F &&
           (m.kp < scale.kp / 4095.0F || (q >= soft.low - margin && q <= soft.high + margin));
  }
  if (frame.id != config::kCanCommand + d.slot->node) return false;

  const rmd::Order order = rmd::read_order(frame.data);
  const bool gentle = order.torque_percent > 0 && order.torque_percent <= torque_percent(d, limits.torque);
  switch (rmd::command_of(frame.data)) {
    case rmd::Command::kShutDown: return true;
    case rmd::Command::kTorque: return std::fabs(order.current) * d.torque_per_amp() <= most_torque;
    case rmd::Command::kSpeed: return gentle && std::fabs(order.velocity) <= most_speed;
    case rmd::Command::kPositionForce: {
      const float q = d.joint_angle(order.angle);
      return gentle && order.velocity > 0.0F && order.velocity <= most_speed && q >= soft.low - kRounding &&
             q <= soft.high + kRounding;
    }
    default: return false;
  }
}

// --- the bus ---------------------------------------------------------------------------------------------------------

bool Controller::put(uint8_t bus, const CanFrame& frame) {
  if (!board_.can_send(bus, frame)) return false;
  ++bus_frames_[bus];
  return true;
}

bool Controller::send_to(Drive& d, const rmd::Data& data, Purpose purpose) {
  if (!put(d.slot->bus, {config::kCanCommand + d.slot->node, data})) return false;
  d.on_sent(data[0], purpose, full_time(board_.now_us()));
  return true;
}

void Controller::on_can(uint8_t bus, const CanFrame& frame, uint32_t received_us) {
  if (bus >= kBuses) return;
  ++bus_frames_[bus];
  const uint64_t when = full_time(received_us);
  const bool by_hand = access_.waiting && access_.sent && bus == access_.message.bus &&
                       frame.id == config::kCanReply + access_.message.node && frame.data[0] == access_.message.data[0];
  if (by_hand) {
    uint8_t data[8];
    std::copy(frame.data.begin(), frame.data.end(), data);
    answer_access(Result::kOk, data);
  }
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    if (d.slot->bus != bus) continue;
    if (frame.id == config::kCanReply + d.slot->node) {
      d.on_answer(frame.data, when);
      if (!by_hand) continue;
      d.status_answers = 0;  // one more than this board had asked for
      // It may hold another timeout now than the one this board writes before arming.
      d.timeout_answer = Drive::TimeoutAnswer::kNone;
    }
    if (frame.id == config::kCanMotionReply + d.slot->node && frame.data[0] == d.slot->node) {
      d.on_motion_answer(frame.data, when);
    }
  }
}

// ARMING, ACTIVE and SITTING: one command for every drive in every cycle.
void Controller::command_drives() {
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    if (!d.active) {  // the second drive on the bench may be missing, or appear later
      if ((loop_count_ + i) % kIdleCycles == 0) idle_turn(d, i);
      continue;
    }
    if (test_.slot == i && run_timeout_test(i)) {
      if (!armed()) return;
      continue;
    }
    if (d.is_bench()) {
      const bool same_way = d.target.mode == Mode::kImpedance || d.target.mode == Mode::kIdle;
      d.motion_in_use = d.has(flag::kMotionConfirmed) && same_way && d.in_motion_range(d.angle_at(now_)) &&
                        d.in_motion_range(d.drive_angle(d.target.position));
    }
    // A drive that takes no orders goes on with its last one, and our questions keep it awake. Perhaps it still lets go
    // when it is told to. Every other time it is told to brake: it may be back.
    const bool deaf = state_ == State::kSitting && since(d.obeyed) > config::kDriveStale;
    if (!deaf) d.limp_confirmed = false;
    if (deaf && d.online && !d.limp_confirmed && since(std::max(d.obeyed, entered_)) > kLimpTime) {
      return raise(link::fault::kDriveNotLimp, i);
    }
    const CanFrame let_go{config::kCanCommand + d.slot->node, rmd::simple(rmd::Command::kShutDown)};
    if (!give_order(i, deaf && loop_count_ % 2 == 0 ? let_go : command_frame(d))) return;
  }
  poll_drives();
}

// The last gate. Whatever went wrong before it, no order that breaks a limit leaves the board.
bool Controller::give_order(uint8_t i, const CanFrame& frame) {
  Drive& d = drives_[i];
  if (!within_limits(d, frame)) {
    raise(link::fault::kInternal, i);
    return false;
  }
  const uint16_t missed = d.missed;
  if (put(d.slot->bus, frame)) {
    const bool motion = frame.id == config::kCanMotionCommand + d.slot->node;
    d.on_sent(motion ? kMotionFrame : frame.data[0], Purpose::kCommand, full_time(board_.now_us()));
  }
  if (d.missed != missed) warn(warning::kReplyMissed);
  return true;
}

// The questions beside the commands.
void Controller::poll_drives() {
  std::array<uint8_t, kBuses> crowd{};
  for (uint8_t i = 0; i < count(); ++i) {
    if (drives_[i].active) ++crowd[drives_[i].slot->bus];
  }
  // The answer to a torque command gives the angle in whole degrees only, so it is asked for separately. With three or
  // four drives on one bus that is every second cycle, or the bus would be full. In between its last speed is used.
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    if (!d.active || d.motion_in_use || test_.slot == i) continue;
    if (crowd[d.slot->bus] > 2 && (loop_count_ + i) % 2 == 0) continue;
    send_to(d, rmd::simple(rmd::Command::kReadAngle), Purpose::kAngle);
  }
  if (loop_count_ % kStatusCycles != 0) return;
  for (uint8_t bus = 0; bus < kBuses; ++bus) {
    if (crowd[bus] == 0) continue;
    const uint8_t turn = status_turn_[bus]++;
    uint8_t skip = static_cast<uint8_t>(turn % crowd[bus]);
    for (uint8_t i = 0; i < count(); ++i) {
      Drive& d = drives_[i];
      if (!d.active || d.slot->bus != bus || skip-- != 0) continue;
      // Temperature, voltage and errors. Every fourth time round the angle, to check the one from the motion mode.
      const bool check_angle = d.motion_in_use && turn / crowd[bus] % 4 == 3;
      if (test_.slot != i) {
        send_to(d, rmd::simple(check_angle ? rmd::Command::kReadAngle : rmd::Command::kReadStatus1),
                check_angle ? Purpose::kAngle : Purpose::kOther);
      }
      break;
    }
  }
}

// One frame for a limp drive: mostly the angle, now and then its condition and another request to stay limp.
void Controller::idle_turn(Drive& d, uint8_t i) {
  const uint8_t turn = turn_[i]++ % 8;
  if (turn % 4 == 1 && d.online && !d.name_known()) {
    const uint8_t part = d.next_name_part();
    if (part != 0) send_to(d, rmd::read_model(part), Purpose::kOther);
  } else if (turn == 3) {
    send_to(d, rmd::simple(rmd::Command::kReadStatus1), Purpose::kOther);
  } else if (turn == 7) {
    send_to(d, rmd::simple(rmd::Command::kShutDown), Purpose::kOther);
  } else {
    send_to(d, rmd::simple(rmd::Command::kReadAngle), Purpose::kAngle);
  }
}

// OFF and FAULT.
void Controller::idle_drives() {
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    // Our questions keep a drive awake. If it does not let go, it goes on with its last order for as long as we ask.
    // One that has fallen silent meanwhile has lost its power again, and owes no answer.
    const float silence = since(d.last_answer);
    if (d.limp_confirmed || silence > kNoPower) {
      d.limp_wanted = 0;
    } else if (d.limp_wanted == 0) {
      d.limp_wanted = now_;
      d.limp_requests = 0;  // it may be back with its power, and is asked at once
    } else if (state_ == State::kOff && since(d.limp_wanted) > kLimpTime && silence <= config::kDriveStale) {
      return raise(link::fault::kDriveNotLimp, i);
    }
    if (!d.limp_confirmed && d.limp_requests < kLimpRequests) {
      ++d.limp_requests;
      send_to(d, rmd::simple(rmd::Command::kShutDown), Purpose::kCommand);
    } else if ((loop_count_ + i) % kIdleCycles == 0) {
      idle_turn(d, i);
    }
  }
}

void Controller::measure_load() {
  const uint64_t window = now_ - load_since_;
  if (window < kLoadWindowUs) return;
  load_since_ = now_;
  for (std::size_t bus = 0; bus < kBuses; ++bus) {
    const uint64_t bits = uint64_t{bus_frames_[bus]} * kBitsPerFrame;
    const uint64_t room = window * config::kCanBitrate / 1'000'000U;
    bus_load_[bus] = static_cast<uint8_t>(std::min<uint64_t>(100 * bits / room, 255));
    bus_frames_[bus] = 0;
    if (bus_load_[bus] > kBusyPercent) warn(warning::kCanBusy);
  }
}

// --- raw access for setting up a drive -------------------------------------------------------------------------------

void Controller::start_access(const link::DriveAccess& m) {
  const auto refuse = [&](Result result) {
    link::DriveReply reply{m.bus, m.node, static_cast<uint8_t>(result), 0, {}};
    std::copy(std::begin(m.data), std::end(m.data), reply.data);
    send(reply);
  };
  if (access_.waiting) return refuse(Result::kRefused);
  if (state_ != State::kOff || busy()) return refuse(Result::kWrongState);
  if (m.bus >= kBuses || m.node < 1 || m.node > 32) return refuse(Result::kBadArgument);
  if (!may_pass(m.data)) return refuse(Result::kRefused);
  access_ = {true, m, false, 0};
  forget_what_changes(m);
}

// A stored calibration is worthless once the drive's own zero moves or its CAN ID goes to another drive. It is
// forgotten first, in the board's memory as well, and only then the command goes out. The other way round, a restart in
// between would leave a joint that believes in a wrong zero.
void Controller::forget_what_changes(const link::DriveAccess& m) {
  const auto command = static_cast<rmd::Command>(m.data[0]);
  const bool function = command == rmd::Command::kFunction;
  const auto index = static_cast<rmd::Function>(m.data[1]);
  const bool moves_zero = command == rmd::Command::kWriteZero || command == rmd::Command::kWriteZeroHere ||
                          (function && index == rmd::Function::kClearTurns);
  const bool gives_id = function && index == rmd::Function::kSetCanId && m.data[4] != m.node;
  if (!moves_zero && !gives_id) return;

  const uint8_t node = gives_id ? m.data[4] : m.node;
  const auto without = [&](link::Calibration c) {
    c.flags = static_cast<uint8_t>(c.flags & ~flag::kZeroed);
    return gives_id ? uncalibrated(node) : c;
  };
  for (uint8_t i = 0; i < count(); ++i) {
    if (drives_[i].slot->node == node) drives_[i].calibration = without(drives_[i].calibration);
  }
  if (node > kStoredNodes || (is_bench() && moves_zero)) return;  // a drive on the bench is not the one in the robot
  const link::Calibration stored = store_.of(node);
  if ((stored.flags & (gives_id ? kCalibrationFlags : flag::kZeroed)) == 0) return;  // nothing to forget
  store_.set(without(stored));
  begin_saving(std::nullopt);
}

void Controller::run_access() {
  if (!access_.waiting) return;
  const link::DriveAccess& m = access_.message;
  if (access_.sent) {
    if (now_ > access_.deadline) answer_access(Result::kNoReply, m.data);
    return;
  }
  if (saving_) return;
  for (uint8_t i = 0; i < count(); ++i) {
    const Drive& d = drives_[i];
    if (d.online && !d.limp_confirmed) return;  // it may still be going on with its last order
    const bool same = d.slot->node == m.node && d.slot->bus == m.bus;
    if (same && d.online && !d.hears()) return;  // still busy with the last one
  }
  // Sent once, never repeated: some of these write to the drive's ROM, which wears out.
  rmd::Data data{};
  std::copy(std::begin(m.data), std::end(m.data), data.begin());
  access_.sent = true;
  const rmd::Command command = rmd::command_of(data);
  access_.deadline = now_ + static_cast<uint64_t>((rmd::writes_rom(command) ? kRomTime : kAccessTime) * 1e6F);
  if (rmd::writes_rom(command)) quiet_until_ = access_.deadline;
  if (!put(m.bus, {config::kCanCommand + m.node, data})) return answer_access(Result::kNoReply, m.data);

  // Whatever it answers, it may now hold another timeout than the one this board writes before arming.
  if (command == rmd::Command::kSetTimeout || command == rmd::Command::kReset) {
    for (Drive& d : drives_) {
      const bool same = d.slot != nullptr && d.slot->node == m.node && d.slot->bus == m.bus;
      if (same) d.timeout_answer = Drive::TimeoutAnswer::kNone;
    }
  }
  if (command == rmd::Command::kReset) answer_access(Result::kOk, m.data);  // it restarts and does not answer (2.27)
}

void Controller::answer_access(Result result, const uint8_t (&data)[8]) {
  link::DriveReply reply{access_.message.bus, access_.message.node, static_cast<uint8_t>(result), 0, {}};
  std::copy(std::begin(data), std::end(data), reply.data);
  access_ = Access{};
  send(reply);
}

// --- does a drive switch itself off when nobody speaks to it? --------------------------------------------------------

void Controller::start_timeout_test(uint32_t slot, uint16_t sequence) {
  const auto answer = [&](Result result, uint32_t detail = 0) { ack(link::Type::kRequest, sequence, result, detail); };
  if (!is_bench() || state_ != State::kActive || test_.slot != kNoSlot) return answer(Result::kWrongState);
  if (slot >= count() || !drives_[slot].active || !drives_[slot].online) return answer(Result::kBadArgument);
  const Drive& d = drives_[slot];
  // There must be something to see: a current while the output is locked, or a speed while the drive holds it. Under a
  // constant torque a free output would run away while nobody watches, so that is refused.
  const bool by_speed = d.target.mode == Mode::kSpeed;
  const float before = std::fabs(by_speed ? d.velocity : d.current);
  const bool visible = before >= (by_speed ? 0.15F : 0.5F);
  if (!visible || (!by_speed && std::fabs(d.velocity) > 0.1F)) return answer(Result::kNotReady);
  test_ = {static_cast<uint8_t>(slot), now_ + static_cast<uint64_t>(4.0F * config::kDriveTimeout * 1e6F), 0, by_speed,
           before};
  answer(Result::kOk);
}

// True while the drive under test must be left alone.
bool Controller::run_timeout_test(uint8_t i) {
  Drive& d = drives_[i];
  if (now_ < test_.speak_again) return true;
  if (test_.asked_at == 0) {
    test_.asked_at = now_;
    send_to(d, rmd::simple(rmd::Command::kReadStatus2), Purpose::kOther);  // asks, and commands nothing
    return true;
  }
  if (d.velocity_time < test_.asked_at) {
    if (since(test_.asked_at) < config::kDriveStale) return true;
    const auto works = [](const Drive& other) { return other.active; };
    const bool alone = std::count_if(drives_.begin(), drives_.end(), works) == 1;
    raise(alone ? link::fault::kDrivesLost : link::fault::kDriveLost, i);
    return false;
  }
  const bool quiet = std::fabs(test_.by_speed ? d.velocity : d.current) < 0.25F * test_.before;
  if (quiet) d.calibration.flags |= flag::kTimeoutConfirmed;
  notice(link::Event::kTimeoutTested, quiet ? 1.0F : 0.0F, i);
  enter(State::kSitting);  // this also ends the test
  return false;
}

}  // namespace trike
