// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Time, states, faults and the messages from the computer. What is sent to the drives stands in controller_drives.cpp.
#include "trike/controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace trike {

using link::Action;
using link::Event;
using link::Mode;
using link::Result;
using link::State;
using link::Type;

namespace {

namespace fault = link::fault;
namespace flag = link::slot_flag;
namespace warning = link::warning;

constexpr uint32_t cycles(float seconds) {
  const auto n = static_cast<uint32_t>(seconds * static_cast<float>(config::kLoopHz) + 0.5F);
  return n > 0 ? n : 1;
}

constexpr uint64_t kStart = uint64_t{1} << 32;  // us, the time of the start. Zero can mean "never" that way

// How long an input must stay before it counts. Bad news is believed sooner than good news.
constexpr uint32_t kBadNews = 2;
constexpr uint32_t kGoodNews = cycles(0.02F);
constexpr uint32_t kPowerSettled = cycles(0.1F);  // by then every drive has measured the new voltage and said so

constexpr float kContactorOpens = 2.0F;   // s after a stop. The slowest way of electrical/stop_circuit.md takes 1.78
constexpr float kPermitOpens = 0.3F;      // s after the board has taken its permit back. The slowest way takes 0.23
constexpr float kGoesDark = 2.0F;         // s with an open contactor. With a dead clamp the bus falls to 40 V in 1.1
constexpr float kLowVoltageTime = 0.02F;  // s, so that one hard step does not make the robot sit
constexpr float kVoltageMismatch = 4.0F;  // V between this board's reading and the drives' own
constexpr float kVoltageMismatchTime = 0.5F;  // s
constexpr float kStatusTooOld = 0.5F;         // s
constexpr float kGone = 0.5F;                 // s of silence after which another drive may be in its place
constexpr float kJustStarted = 0.5F;     // s. Manual 2.32: do not write the timeout right after a drive has started
constexpr float kProbeTime = 0.02F;      // s for the answers to the motion-mode check before arming
constexpr float kFirstTarget = 0.15F;    // rad between a joint and its first target
constexpr float kRounding = 1.001F;      // room for a computer that turns 20 rpm into rad/s in its own way
constexpr float kArmingPatience = 0.5F;  // s to wait for the computer once the gains are up
constexpr float kAngleJump = 0.2F;       // rad an angle may differ from where the joint must be
constexpr float kAnglesAgree = 0.02F;    // rad between the drive's two ways to report its angle, plus 1 %
constexpr float kAngleOff = 0.1F;        // rad between an angle and what the speed says, plus 10 % of the way
constexpr float kTurningTime = 1.0F;     // s. What is older than that fades from this comparison
constexpr float kSpeedLate = 0.01F;      // s that a drive may need to notice how fast it turns. Estimated
constexpr float kPastStop = 3.0F * rmd::kDegree;
constexpr uint32_t kLateSlots = 5;     // missed control cycles in about 0.1 s
constexpr float kWarningTime = 0.25F;  // s a warning stays visible, so that a slow reader sees it too

// Numbers no sane command contains, even before any limit.
constexpr float kNonsenseAngle = 2.0F * rmd::kPi;  // a joint; a bench drive may turn as far as its soft limit
constexpr float kNonsenseVelocity = 100.0F;
constexpr float kNonsenseTorque = 500.0F;
constexpr float kNonsenseKp = 2000.0F;
constexpr float kNonsenseKd = 100.0F;

uint8_t bit_number(uint32_t mask) {
  uint8_t n = 0;
  while (n < 31 && (mask & 1U << n) == 0) ++n;
  return n;
}

// Follows an input once it has kept its new value for long enough. True if it changed.
bool settle(bool now, bool& settled, uint32_t& count, uint32_t needed) {
  if (now == settled) {
    count = 0;
    return false;
  }
  if (++count < needed) return false;
  settled = now;
  count = 0;
  return true;
}

uint16_t to_u16(float value) { return static_cast<uint16_t>(std::clamp(value, 0.0F, 65535.0F)); }

}  // namespace

Controller::Controller(Board& board, const Start& start)
    : board_(board),
      start_(start),
      store_(board),
      now_(kStart + board.now_us()),
      permitted_(now_),
      unstopped_(now_),
      heard_(now_),
      innocent_(now_) {
  load_since_ = now_;
  notice(Event::kBoot, static_cast<float>(start.reset_cause));
  if (const auto whole = store_.load()) notice(Event::kCalibrationDamaged, static_cast<float>(*whole));
}

// --- the cycle -------------------------------------------------------------------------------------------------------

void Controller::step(const Inputs& inputs) {
  const uint32_t started = board_.now_us();
  keep_time(started);
  if (loop_count_ == 0) send_identity();
  inputs_ = inputs;

  watch_inputs();
  watch_voltage();
  watch_presence();
  if (armed()) watch_drives();
  run_state();
  if (state_ == State::kOff) {
    continue_arming();
    run_access();
  }
  if (armed()) {
    move_targets();
    command_drives();
  }
  if (!armed() && profile_ != nullptr) idle_drives();  // not "else": the lines above may have ended in a fault
  run_saving();
  measure_load();
  set_outputs();
  send_status();
  send_notices();

  ++loop_count_;
  loop_time_us_ = board_.now_us() - started;
}

uint64_t Controller::full_time(uint32_t board_us) const {
  const auto offset = static_cast<int32_t>(board_us - static_cast<uint32_t>(now_));
  return now_ + static_cast<uint64_t>(static_cast<int64_t>(offset));
}

void Controller::keep_time(uint32_t board_us) {
  now_ += board_us - static_cast<uint32_t>(now_);  // right across the clock's wrap
  if (due_ == 0 || now_ < due_) due_ = now_;
  late_us_ = static_cast<uint32_t>(std::min<uint64_t>(now_ - due_, UINT32_MAX));
  const uint32_t missed = late_us_ / kPeriodUs;
  late_score_ = armed() ? std::min<uint32_t>(late_score_ + missed, 1000) : 0;  // a late cycle in OFF harms nobody
  if (loop_count_ % 10 == 0 && late_score_ > 0) --late_score_;
  due_ = (missed > 0 ? now_ : due_) + kPeriodUs;
}

void Controller::run_state() {
  switch (state_) {
    case State::kSetup:
    case State::kFault: break;
    case State::kOff:
      // A computer that hangs, or whose program was killed, must not leave the power on until somebody comes by.
      if (!alone_ && since(heard_) > patience_) {
        alone_ = true;
        withdraw_permit();
        notice(Event::kHostLost, since(heard_) * 1000.0F);
      }
      break;
    case State::kArming: {
      const float beyond = since(entered_) - config::kGainRampTime;
      if (beyond < 0.0F) break;
      if (commands_since_arming_ >= 2 && since(command_time_) <= config::kHostTimeout) {
        if (first_command_is_quiet()) {
          enter(State::kActive);
          take_goals();
        }
      } else if (beyond > kArmingPatience) {
        raise(fault::kHostTimeout);
      }
      break;
    }
    case State::kActive:
      if (since(command_time_) > config::kHostTimeout) {
        notice(Event::kHostLost, since(command_time_) * 1000.0F);
        raise(fault::kHostTimeout);
      }
      break;
    case State::kSitting:
      if (since(entered_) >= config::kSitTime) enter(faults_ != 0 ? State::kFault : State::kOff);
      break;
  }
}

void Controller::enter(State next) {
  if (next == state_) return;
  state_ = next;
  entered_ = now_;
  notice(Event::kStateChanged, static_cast<float>(next));
  test_ = TimeoutTest{};
  turning_.fill({});
  if (next == State::kFault || next == State::kSetup) withdraw_permit();
  if (next == State::kArming) hold_still();
  if (next == State::kOff || next == State::kFault) go_limp();
  if (next != State::kOff && access_.waiting) answer_access(Result::kWrongState, access_.message.data);
}

// The permit comes back only when the contactor was seen open. Otherwise the relays might not have noticed a short
// break, and a program could go on without a person at the START button.
void Controller::withdraw_permit() {
  has_opened_ = false;
  open_cycles_ = 0;
}

void Controller::raise(uint32_t bit, uint8_t slot) {
  if ((faults_ & bit) == 0) {
    faults_ |= bit;
    notice(Event::kFaultSet, static_cast<float>(bit_number(bit)), slot);
  }
  if ((bit & kLimpFaults) != 0) {
    if (arming_ != Arming::kNo) end_arming(Result::kNotReady, faults_);
    enter(State::kFault);
  } else if (state_ == State::kArming || state_ == State::kActive) {
    enter(State::kSitting);
  }
}

void Controller::warn(uint32_t bit) {
  if ((warnings_ & bit) == 0) notice(Event::kWarningSet, static_cast<float>(bit_number(bit)));
  warnings_ |= bit;
  warned_[bit_number(bit)] = now_;
}

// --- what can go wrong -----------------------------------------------------------------------------------------------

void Controller::watch_inputs() {
  if (settle(inputs_.stop_requested, stop_requested_, stop_cycles_, inputs_.stop_requested ? kBadNews : kGoodNews) &&
      stop_requested_) {
    notice(Event::kStopRequested, 1.0F);
  }
  if (settle(inputs_.contactor_closed, contactor_closed_, contactor_cycles_,
             inputs_.contactor_closed ? kPowerSettled : kBadNews)) {
    notice(Event::kContactor, contactor_closed_ ? 1.0F : 0.0F);
    if (!contactor_closed_) went_dark_ = false;
  }
  // Without the permit, and after a stop, it has to open. The line of the motor rig also reads "closed" while its 24 V
  // are off. So there, and before a profile tells which box this is, it counts only with power behind it.
  const bool reliable = profile_ != nullptr && !is_bench();
  const bool closed = inputs_.contactor_closed && (reliable || inputs_.bus_voltage > config::kBusMin);
  if (outputs_.permit) permitted_ = now_;
  if (!stop_requested_) unstopped_ = now_;
  const bool too_late = since(permitted_) > kPermitOpens || since(unstopped_) > kContactorOpens;
  if (!contactor_stuck_) settle(closed && too_late, contactor_stuck_, stuck_cycles_, kBadNews);
  else settle(inputs_.contactor_closed, contactor_stuck_, stuck_cycles_, kGoodNews);  // even if somebody cut the supply
  if (contactor_stuck_ && state_ != State::kSetup) raise(fault::kContactorStuck);
  // A board that has just started must see the contactor open too. Otherwise contacts that were welded in the last
  // session would show only at the next stop.
  if (!has_opened_) settle(!inputs_.contactor_closed, has_opened_, open_cycles_, kGoodNews);
  // With the contactor open the bus must go dark, and stay dark. Otherwise a wire leads around the contactor, no stop
  // button can cut the power, and nothing may start. Only the precharge resistor may fill the bus while it is open.
  const bool live = inputs_.bus_voltage > config::kBusMin;
  if (inputs_.contactor_closed || !live) innocent_ = now_;
  if (since(innocent_) > kGoesDark) went_dark_ = false;
  if (!went_dark_) settle(!inputs_.contactor_closed && !live, went_dark_, dark_cycles_, kGoodNews);
  for (std::size_t i = 0; i < inputs_.load_cell_count; ++i) {
    // A running mean over about 0.1 s, for the tare.
    const float share = std::clamp(inputs_.load_cell_period_us * 1e-5F, 0.0F, 1.0F);
    if (std::isnan(cell_mean_)) cell_mean_ = inputs_.load_cell[i];
    cell_mean_ += share * (inputs_.load_cell[i] - cell_mean_);
  }
  if (!armed()) return;
  if (stop_requested_) raise(fault::kStopRequest);
  if (!contactor_closed_) raise(fault::kContactorOpen);
  if (late_score_ >= kLateSlots) raise(fault::kLoopLate);
  for (uint8_t i = 0; i < count(); ++i) {
    if (inputs_.bus_off[drives_[i].slot->bus]) raise(fault::kCanError);
  }
}

void Controller::watch_voltage() {
  const float volts = inputs_.bus_voltage;
  high_voltage_cycles_ = volts > config::kBusTrip ? high_voltage_cycles_ + 1 : 0;
  low_voltage_cycles_ = volts < config::kBusMin ? low_voltage_cycles_ + 1 : 0;
  // Watched whenever the board allows power: opening the contactor is what saves the drives.
  if (high_voltage_cycles_ >= kBadNews && state_ != State::kSetup) raise(fault::kBusOvervoltage);
  if (volts > config::kBusClamp) warn(warning::kBusHigh);
  if (contactor_closed_ && volts < config::kBusWarnLow) warn(warning::kBusLow);
  if (!armed()) return;
  if (low_voltage_cycles_ >= cycles(kLowVoltageTime)) raise(fault::kBusUndervoltage);

  // Every drive measures the same bus. If none agrees with this board, its divider is broken and the two limits above
  // protect nothing.
  for (uint8_t i = 0; i < count(); ++i) {
    if (drives_[i].active && within(drives_[i].voltage - volts, kVoltageMismatch)) voltage_agreed_ = now_;
  }
  if (since(voltage_agreed_) > kVoltageMismatchTime) raise(fault::kSensorLost);
}

void Controller::watch_presence() {
  const float stale = now_ < quiet_until_ ? kRomTime + config::kDriveStale : config::kDriveStale;
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    if (test_.slot == i || d.last_answer == 0) continue;
    const float silence = since(d.last_answer);
    if (silence <= stale) {
      if (!d.online && d.status_time == 0) continue;  // it counts once it has told its temperature, voltage and errors
      if (!d.online) {
        notice(Event::kDriveOnline, 0.0F, i);
        d.online_since = now_;
      }
      d.online = true;
      continue;
    }
    if (d.online) {
      notice(Event::kDriveLost, silence * 1000.0F, i);
      d.forget();  // it may have been without power for a moment
    }
    d.online = false;
    if (silence > kGone) {
      d.last_answer = 0;
      if (d.is_bench()) d.calibration = uncalibrated(d.slot->node);
    }
  }
  uint32_t twins = 0;
  for (uint8_t i = 0; i < count(); ++i) {
    if (!drives_[i].has_twin()) continue;
    twins |= 1U << i;
    if ((twins_ & 1U << i) == 0) notice(Event::kSameId, static_cast<float>(drives_[i].slot->node), i);
  }
  twins_ = twins;
}

void Controller::watch_drives() {
  unsigned there = 0;
  unsigned lost = 0;
  uint8_t which = kNoSlot;
  for (uint8_t i = 0; i < count(); ++i) {
    if (!drives_[i].active || test_.slot == i) continue;
    // It must answer the commands, not only the questions beside them.
    const bool obeys = since(std::max(drives_[i].obeyed, entered_)) <= config::kDriveStale;
    if (drives_[i].online && obeys) {
      ++there;
      watch_drive(i);
    } else {
      ++lost;
      which = i;
    }
  }
  // Without one drive the others can still sit down. If nobody is left who could, only the contactor stops the motor.
  if (lost == 1) raise(there > 0 ? fault::kDriveLost : fault::kDrivesLost, which);
  if (lost > 1) raise(fault::kDrivesLost);
  if (state_ != State::kSitting && legs_too_close()) raise(fault::kPositionLimit);
}

void Controller::watch_drive(uint8_t i) {
  Drive& d = drives_[i];
  if (d.errors != 0) {
    if ((faults_ & fault::kDriveError) == 0) notice(Event::kDriveError, static_cast<float>(d.errors), i);
    raise(fault::kDriveError, i);
  }
  const auto temperature = static_cast<float>(d.temperature);
  if (temperature >= config::kTemperatureLimit) raise(fault::kDriveHot, i);
  // Without an answer nobody knows how warm the drive is.
  if (since(d.status_time) > kStatusTooOld + kStatusTooOld) raise(fault::kSensorLost, i);
  if (temperature >= config::kTemperatureWarn) warn(warning::kDriveWarm);
  if (!d.complete()) warn(warning::kLowLimits);

  const bool fast = std::fabs(d.velocity) > kOverspeedFactor * d.limits().velocity;
  overspeed_cycles_[i] = fast ? static_cast<uint8_t>(std::min(overspeed_cycles_[i] + 1, 200)) : uint8_t{0};
  if (overspeed_cycles_[i] >= kBadNews) raise(fault::kOverspeed, i);

  const bool mismatch = d.motion_in_use && d.angle_mismatch > kAnglesAgree + kPastStop + 0.01F * std::fabs(d.angle);
  mismatch_count_[i] = mismatch ? static_cast<uint8_t>(std::min(mismatch_count_[i] + 1, 200)) : uint8_t{0};
  if (d.angle_jump > kAngleJump || mismatch_count_[i] >= cycles(0.2F) || !knows_angle(i)) raise(fault::kSensorLost, i);
  d.angle_jump = 0.0F;

  if (state_ == State::kSitting) return;  // it sinks onto its stops now, and that is right
  // Not on the rig, where the arm is locked on purpose, and not while a hand may hold the joint: 3 N·m break nothing.
  const bool strong = !d.is_bench() && d.complete();
  if (strong && state_ == State::kActive && since(d.followed) > config::kBlockedTime) raise(fault::kJointBlocked, i);
  const float q = d.joint_angle(d.angle);
  const config::Range& soft = d.slot->soft;
  const config::Range& stop = d.slot->stop;
  if (q >= soft.low && q <= soft.high) was_inside_[i] = true;
  // A robot that rests on its stops may be armed there. Then the limit counts from where it lay.
  const float low = was_inside_[i] ? stop.low : std::min(stop.low, armed_at_[i] - kPastStop);
  const float high = was_inside_[i] ? stop.high : std::max(stop.high, armed_at_[i] + kPastStop);
  if (q < low || q > high) raise(fault::kPositionLimit, i);
}

// This board steers by the angle, or the drive does. If it is old, or stands still while the drive turns, the joint
// never seems to get nearer to its target and is pushed on and on.
bool Controller::knows_angle(uint8_t i) {
  Drive& d = drives_[i];
  if (since(std::max(d.angle_time, entered_)) > config::kDriveStale) return false;
  Turning& t = turning_[i];
  if (t.at == 0) t = {now_, d.angle, 0.0F, 0.0F};
  const float time = since(t.at);
  const float kept = kTurningTime / (kTurningTime + time);
  t = {now_, d.angle, kept * t.moved + d.difference(d.angle, t.angle), kept * t.turned + d.velocity * time};
  const float room = kAngleOff + 0.1F * std::fabs(t.turned) + kSpeedLate * std::fabs(d.velocity);
  if (std::fabs(t.moved - t.turned) <= room) return true;
  d.contradicts = true;
  return false;
}

// --- arming ----------------------------------------------------------------------------------------------------------

// What stands in the way of arming at this moment.
Result Controller::ready(uint32_t& detail) const {
  const float volts = inputs_.bus_voltage;
  uint32_t in_the_way = 0;
  uint32_t uncalibrated_slots = 0;
  unsigned silent = 0;
  if (stop_requested_) in_the_way |= fault::kStopRequest;
  if (!contactor_closed_) in_the_way |= fault::kContactorOpen;
  if (!has_opened_ || !went_dark_) in_the_way |= fault::kContactorStuck;
  if (std::isnan(volts)) in_the_way |= fault::kSensorLost;
  if (volts < config::kBusMin) in_the_way |= fault::kBusUndervoltage;
  if (volts > config::kBusClamp) in_the_way |= fault::kBusOvervoltage;
  for (uint8_t i = 0; i < count(); ++i) {
    const Drive& d = drives_[i];
    if (inputs_.bus_off[d.slot->bus]) in_the_way |= fault::kCanError;
    if (!d.online && !d.slot->required) continue;
    if (!d.online || since(d.status_time) > kStatusTooOld) {
      ++silent;
      continue;
    }
    if (!d.model_matches() || d.has_twin()) in_the_way |= fault::kWrongDrive;
    if (d.errors != 0) in_the_way |= fault::kDriveError;
    if (static_cast<float>(d.temperature) >= config::kTemperatureLimit) in_the_way |= fault::kDriveHot;
    if (!within(d.voltage - volts, kVoltageMismatch)) in_the_way |= fault::kSensorLost;
    if (d.is_bench()) continue;
    if (!d.has(flag::kZeroed) || !d.has(flag::kDirectionConfirmed)) {
      uncalibrated_slots |= 1U << i;
      continue;
    }
    const float q = d.joint_angle(d.angle);
    if (q < d.slot->hard.low - kPastStop || q > d.slot->hard.high + kPastStop) in_the_way |= fault::kPositionLimit;
  }
  if (silent == 1) in_the_way |= fault::kDriveLost;
  if (silent > 1) in_the_way |= fault::kDrivesLost;
  if (silent == 0 && uncalibrated_slots == 0 && legs_too_close()) in_the_way |= fault::kPositionLimit;
  detail = in_the_way != 0 ? in_the_way : uncalibrated_slots;
  if (in_the_way != 0) return Result::kNotReady;
  return uncalibrated_slots != 0 ? Result::kNotCalibrated : Result::kOk;
}

void Controller::end_arming(Result result, uint32_t detail) {
  arming_ = Arming::kNo;
  ack(Type::kRequest, arming_sequence_, result, detail);
}

// One stage per cycle, or more if nothing has to be waited for. Every way out answers the computer.
void Controller::continue_arming() {
  uint32_t detail = 0;
  switch (arming_) {
    case Arming::kNo: return;

    case Arming::kAsked: {
      const Result result = ready(detail);
      if (result != Result::kOk) {
        twins_ = 0;  // tell it again: perhaps nobody listened when they were found
        return end_arming(result, detail);
      }
      for (uint8_t i = 0; i < count(); ++i) {
        const Drive& d = drives_[i];
        if (!d.online) continue;
        if (since(d.online_since) < kJustStarted || !d.hears()) return;
      }
      // A drive keeps this in its ROM (2.32), but no command reads it back. So it is written once after a drive has
      // appeared, no more, and only because someone asked to arm.
      for (uint8_t i = 0; i < count(); ++i) {
        Drive& d = drives_[i];
        if (!d.online || d.timeout_answer != Drive::TimeoutAnswer::kNone) continue;
        const auto milliseconds = static_cast<uint32_t>(std::lround(config::kDriveTimeout * 1000.0F));
        send_to(d, rmd::set_timeout(milliseconds), Drive::Purpose::kOther);
      }
      arming_ = Arming::kTimeouts;
      arming_deadline_ = now_ + static_cast<uint64_t>(kRomTime * 1e6F);
      quiet_until_ = arming_deadline_;
      return;
    }

    case Arming::kTimeouts: {
      uint32_t silent = 0;
      uint32_t unproven = 0;
      for (uint8_t i = 0; i < count(); ++i) {
        const Drive& d = drives_[i];
        if (!d.online) continue;
        if (d.timeout_answer == Drive::TimeoutAnswer::kNone || !d.hears()) silent |= 1U << i;
        if (d.timeout_answer == Drive::TimeoutAnswer::kOther && !d.has(flag::kTimeoutConfirmed)) unproven |= 1U << i;
      }
      if (silent != 0) {
        if (now_ > arming_deadline_) end_arming(Result::kNoReply, silent);
        return;
      }
      quiet_until_ = 0;
      // On the bench the drive may run with an unproven timeout: that is where it gets proved.
      if (unproven != 0 && !is_bench()) return end_arming(Result::kTimeoutUnproven, unproven);

      // The motion mode has its own way of reporting the angle. Ask for it with a command that asks for no torque.
      probed_ = 0;
      for (uint8_t i = 0; i < count(); ++i) {
        Drive& d = drives_[i];
        if (!d.online || !d.has(flag::kMotionConfirmed) || !d.in_motion_range(d.angle)) continue;
        probed_ |= 1U << i;
        d.motion_answered = false;
        const rmd::Motion nothing{d.angle, 0.0F, 0.0F, 0.0F, 0.0F};
        put(d.slot->bus, {config::kCanMotionCommand + d.slot->node, rmd::motion(nothing, d.motion_scale())});
      }
      arming_ = Arming::kAngles;
      arming_deadline_ = now_ + static_cast<uint64_t>(kProbeTime * 1e6F);
      return;
    }

    case Arming::kAngles: {
      uint32_t silent = 0;
      uint32_t differ = 0;
      for (uint8_t i = 0; i < count(); ++i) {
        const Drive& d = drives_[i];
        if ((probed_ & 1U << i) == 0) continue;
        if (!d.motion_answered) silent |= 1U << i;
        const bool in_range = within(d.motion_angle, d.motion_scale().position - 2.0F);  // room for the joint's travel
        const bool agree = d.angle_mismatch <= kAnglesAgree + 0.01F * std::fabs(d.angle);
        if (d.motion_answered && !(agree && (in_range || d.is_bench()))) differ |= 1U << i;
      }
      if (silent != 0 && now_ <= arming_deadline_) return;
      Result result = silent != 0 ? Result::kNoReply : differ != 0 ? Result::kAnglesDisagree : ready(detail);
      if (silent != 0 || differ != 0) detail = silent != 0 ? silent : differ;
      if (result == Result::kOk) {
        enter(State::kArming);
      } else {
        go_limp();
      }
      return end_arming(result, detail);
    }
  }
}

// Whoever has just armed a drive may still have a hand on it.
bool Controller::first_command_is_quiet() {
  for (uint8_t i = 0; i < count(); ++i) {
    const Drive& d = drives_[i];
    const link::SlotCommand& c = command_.slots[i];
    if (!d.active || (sensible(d, c) && is_quiet(d, c))) continue;
    notice(Event::kCommandRejected, static_cast<float>(i), i);
    raise(fault::kBadCommand, i);
    return false;
  }
  return true;
}

bool Controller::is_quiet(const Drive& d, const link::SlotCommand& c) const {
  const auto mode = static_cast<Mode>(c.mode);
  if (mode == Mode::kIdle) return true;
  const bool has_target = (mode == Mode::kImpedance && c.kp > 0.0F) || mode == Mode::kPosition;
  if (has_target && !within(c.position - d.position(now_), kFirstTarget)) return false;
  if (mode != Mode::kTorque && !within(c.velocity, config::kBringupSpeed * kRounding)) return false;
  const bool is_limit = mode == Mode::kSpeed || mode == Mode::kPosition;  // and 0 stands for the highest one
  const float torque = is_limit && c.torque <= 0.0F ? d.limits().torque : c.torque;
  return within(torque, d.first_torque() * kRounding);
}

// --- messages from the computer --------------------------------------------------------------------------------------

void Controller::on_host(const uint8_t* data, std::size_t size) {
  for (std::size_t i = 0; i < size; ++i) {
    if (decoder_.feed(data[i])) handle(decoder_.packet());
  }
}

void Controller::handle(const link::Packet& packet) {
  const uint16_t sequence = packet.header.sequence;
  link::Command command;
  link::SelectProfile select;
  link::Request req;
  link::Calibration calibration;
  link::ReadCalibration read;
  link::DriveAccess access;
  if (packet.type() == Type::kHello) {
    send_identity();
  } else if (packet.read(command)) {
    take_command(command, packet.header);
  } else if (packet.read(select)) {
    select_profile(select, sequence);
  } else if (packet.read(req)) {
    request(req, sequence);
  } else if (packet.read(calibration)) {
    set_calibration(calibration, sequence);
  } else if (packet.read(read)) {
    read_calibration(read, sequence);
  } else if (packet.read(access)) {
    start_access(access);
  } else {
    return;  // the checksum is right, but this version knows no such message
  }
  if (alone_) notice(Event::kHostLost, since(heard_) * 1000.0F);  // again, because now somebody listens
  alone_ = false;
  heard_ = now_;
}

void Controller::select_profile(const link::SelectProfile& m, uint16_t sequence) {
  if ((state_ != State::kSetup && state_ != State::kOff) || busy()) {
    return ack(Type::kSelectProfile, sequence, Result::kWrongState);
  }
  if (m.config_hash != config::kConfigHash) {
    return ack(Type::kSelectProfile, sequence, Result::kWrongConfig, config::kConfigHash);
  }
  const config::Profile* chosen = nullptr;
  for (const config::Profile& p : config::kProfiles) {
    if (p.id == m.profile) chosen = &p;
  }
  if (chosen == nullptr && m.profile != 0) return ack(Type::kSelectProfile, sequence, Result::kBadArgument);
  // Nobody would speak to these drives any more. One that is not limp yet would go on with its last order.
  uint32_t awake = 0;
  for (uint8_t i = 0; i < count(); ++i) {
    if (chosen != profile_ && drives_[i].online && !drives_[i].limp_confirmed) awake |= 1U << i;
  }
  if (awake != 0) return ack(Type::kSelectProfile, sequence, Result::kWrongState, awake);
  patience_ = m.silence == 0 ? config::kHostGone : std::min(0.1F * static_cast<float>(m.silence), config::kHostGone);
  if (chosen != profile_) {
    profile_ = chosen;
    for (auto& leg : leg_slots_) leg.fill(kNoSlot);
    for (uint8_t i = 0; i < config::kMaxSlots; ++i) {
      drives_[i] = Drive{};
      if (i >= count()) continue;
      const config::Slot& slot = profile_->slots[i];
      const bool bench = slot.kind == config::Kind::Bench;
      drives_[i].assign(slot, bench ? uncalibrated(slot.node) : store_.of(slot.node));
      if (!bench) leg_slots_[static_cast<std::size_t>(slot.leg)][static_cast<std::size_t>(slot.kind)] = i;
    }
  }
  if (profile_ == nullptr) {
    enter(State::kSetup);
  } else if (state_ == State::kSetup) {
    enter(State::kOff);
  }
  ack(Type::kSelectProfile, sequence, Result::kOk);
}

void Controller::request(const link::Request& m, uint16_t sequence) {
  const auto answer = [&](Result result, uint32_t detail = 0) { ack(Type::kRequest, sequence, result, detail); };
  switch (static_cast<Action>(m.action)) {
    case Action::kArm:
      if (state_ != State::kOff || busy()) return answer(Result::kWrongState);
      arming_ = Arming::kAsked;  // answered when it is decided
      arming_sequence_ = sequence;
      return;
    case Action::kSit:
      if (state_ == State::kSetup || state_ == State::kFault) return answer(Result::kWrongState);
      if (arming_ != Arming::kNo) end_arming(Result::kWrongState, 0);
      if (state_ == State::kArming || state_ == State::kActive) enter(State::kSitting);
      return answer(Result::kOk);
    case Action::kLimp:
      if (arming_ != Arming::kNo) end_arming(Result::kWrongState, 0);
      // With a fault the drives are limp already, or will be: it still has to be cleared.
      if (armed()) enter(faults_ != 0 ? State::kFault : State::kOff);
      return answer(Result::kOk);
    case Action::kClear: {
      if (state_ == State::kOff) return answer(Result::kOk);
      if (state_ != State::kFault) return answer(Result::kWrongState);
      uint32_t still_there = 0;
      // Not the stop: a stop relay may wait for this board's permit, and there is none before the fault is cleared. A
      // stop that is still pressed keeps the contactor open and refuses ARM.
      if (inputs_.bus_voltage > config::kBusTrip) still_there |= fault::kBusOvervoltage;
      if (contactor_stuck_) still_there |= fault::kContactorStuck;
      for (uint8_t i = 0; i < count(); ++i) {
        if (inputs_.bus_off[drives_[i].slot->bus]) still_there |= fault::kCanError;
      }
      if (still_there != 0) return answer(Result::kNotReady, still_there);
      for (uint8_t bit = 0; bit < 32; ++bit) {
        if ((faults_ & 1U << bit) != 0) notice(Event::kFaultCleared, static_cast<float>(bit));
      }
      faults_ = 0;
      enter(State::kOff);
      return answer(Result::kOk);
    }
    case Action::kSaveCalibration:
      if (state_ != State::kOff || busy()) return answer(Result::kWrongState);
      if (is_bench()) return answer(Result::kRefused);
      return begin_saving(sequence);
    case Action::kEraseCalibration: return erase_calibration(m.argument, sequence);
    case Action::kTareLoadcell:
      if (profile_ == nullptr) return answer(Result::kWrongState);
      if (!inputs_.load_cell_present || std::isnan(cell_mean_)) return answer(Result::kNotReady, fault::kSensorLost);
      cell_zero_ = cell_mean_;
      return answer(Result::kOk);
    case Action::kTestTimeout: return start_timeout_test(m.argument, sequence);
  }
  answer(Result::kBadArgument);
}

void Controller::take_command(const link::Command& m, const link::Header& header) {
  // The computer's own clock tells how far apart its commands are. The arrival over USB is much less even.
  const uint32_t nominal = 1'000'000U / config::kHostHz;
  const uint32_t period = header.time_us - command_stamp_;
  command_period_us_ = period > 0 && period <= 2 * nominal ? period : nominal;
  command_stamp_ = header.time_us;
  command_ = m;
  command_sequence_ = header.sequence;
  command_time_ = full_time(board_.now_us());
  if (state_ == State::kArming) ++commands_since_arming_;
  if (state_ == State::kActive) take_goals();
}

// The last command becomes the goal of every drive, or of none if one of them is nonsense.
void Controller::take_goals() {
  for (uint8_t i = 0; i < count(); ++i) {
    if (!drives_[i].active || sensible(drives_[i], command_.slots[i])) continue;
    notice(Event::kCommandRejected, static_cast<float>(i), i);
    return raise(fault::kBadCommand, i);
  }
  for (uint8_t i = 0; i < count(); ++i) {
    Drive& d = drives_[i];
    if (!d.active) continue;
    const link::SlotCommand& c = command_.slots[i];
    d.goal = {static_cast<Mode>(c.mode), c.position, c.velocity, c.torque, c.kp, c.kd};
    // Between two kinds of control there is no straight line: what was a limit would become a torque. Begin at rest.
    if (d.goal.mode != d.target.mode) d.target = {d.goal.mode, d.position(now_), 0.0F, 0.0F, 0.0F, 0.0F};
    d.from = d.target;
  }
}

bool Controller::sensible(const Drive& d, const link::SlotCommand& c) const {
  if (c.mode > static_cast<uint8_t>(Mode::kPosition)) return false;
  const auto mode = static_cast<Mode>(c.mode);
  if (mode == Mode::kIdle) return true;
  if (!d.is_bench() && mode != Mode::kImpedance) return false;
  if ((mode == Mode::kSpeed || mode == Mode::kPosition) && c.torque < 0.0F) return false;  // it is a limit there
  return within(c.position, d.is_bench() ? d.slot->soft.high : kNonsenseAngle) &&
         within(c.velocity, kNonsenseVelocity) && within(c.torque, kNonsenseTorque) && c.kp >= 0.0F &&
         within(c.kp, kNonsenseKp) && c.kd >= 0.0F && within(c.kd, kNonsenseKd);
}

// --- calibration -----------------------------------------------------------------------------------------------------

void Controller::set_calibration(const link::Calibration& m, uint16_t sequence) {
  const auto answer = [&](Result result) { ack(Type::kCalibration, sequence, result); };
  if (state_ != State::kOff || busy()) return answer(Result::kWrongState);
  if (m.slot >= count()) return answer(Result::kBadArgument);
  Drive& d = drives_[m.slot];
  link::Calibration c = m;
  c.flags &= kCalibrationFlags;
  if (c.node != d.slot->node || !plausible(c, d.data())) return answer(Result::kBadArgument);
  if (d.is_bench()) {
    if (!d.online) return answer(Result::kNoReply);  // it belongs to the drive that is there, not to the next one
  } else {
    store_.set(c);
  }
  d.calibration = c;
  answer(Result::kOk);
}

void Controller::read_calibration(const link::ReadCalibration& m, uint16_t sequence) {
  if (m.slot >= count()) return ack(Type::kReadCalibration, sequence, Result::kBadArgument);
  link::Calibration c = drives_[m.slot].calibration;
  c.slot = m.slot;
  if (drives_[m.slot].complete()) c.flags |= flag::kFullLimits;
  send(c);
}

void Controller::erase_calibration(uint32_t which, uint16_t sequence) {
  if (state_ != State::kOff || busy()) return ack(Type::kRequest, sequence, Result::kWrongState);
  if (which >= count() && which != kNoSlot) return ack(Type::kRequest, sequence, Result::kBadArgument);
  for (uint8_t i = 0; i < count(); ++i) {
    if (which != kNoSlot && which != i) continue;
    drives_[i].calibration = uncalibrated(drives_[i].slot->node);
    if (!is_bench()) store_.set(drives_[i].calibration);
  }
  if (is_bench()) return ack(Type::kRequest, sequence, Result::kOk);
  begin_saving(sequence);  // otherwise the old values would be back after the next start
}

void Controller::begin_saving(std::optional<uint16_t> request) {
  saving_ = true;
  saving_request_ = request;
  store_.save();
}

void Controller::run_saving() {
  if (!saving_) return;
  const CalibrationStore::Progress progress = store_.poll();
  if (progress == CalibrationStore::Progress::kBusy) return;
  saving_ = false;
  const Result result = progress == CalibrationStore::Progress::kDone ? Result::kOk : Result::kStorageFailed;
  if (result == Result::kOk) notice(Event::kCalibrationSaved, 0.0F);
  if (saving_request_) return ack(Type::kRequest, *saving_request_, result);
  if (result != Result::kOk && access_.waiting) answer_access(result, access_.message.data);  // see forget_what_changes
}

// --- to the computer -------------------------------------------------------------------------------------------------

template <typename T>
void Controller::send(const T& message) {
  const std::size_t size = link::encode(message, sequence_++, static_cast<uint32_t>(now_), buffer_.data());
  board_.host_send(buffer_.data(), size);  // if there is no room it is lost, and the gap in `sequence` shows it
}
template void Controller::send(const link::DriveReply&);  // used in controller_drives.cpp

void Controller::ack(Type type, uint16_t sequence, Result result, uint32_t detail) {
  send(link::Ack{detail, sequence, static_cast<uint8_t>(type), static_cast<uint8_t>(result)});
}

void Controller::notice(Event event, float value, uint8_t slot) {
  if (notice_count_ >= (event == Event::kFaultSet ? notices_.size() : kOrdinaryNotices)) return;
  notices_[(notice_first_ + notice_count_++) % notices_.size()] = {value, static_cast<uint8_t>(event), slot, {}};
}

void Controller::send_notices() {
  for (int i = 0; i < 4 && notice_count_ > 0; ++i, --notice_count_) {
    send(notices_[notice_first_]);
    notice_first_ = (notice_first_ + 1) % notices_.size();
  }
}

void Controller::send_identity() {
  link::Identity m{};
  m.config_hash = config::kConfigHash;
  m.uptime_ms = static_cast<uint32_t>((now_ - kStart) / 1000U);
  std::strncpy(m.design_revision, config::kDesignRevision, sizeof(m.design_revision) - 1);
  std::strncpy(m.firmware, start_.firmware, sizeof(m.firmware) - 1);
  m.profile = profile_ != nullptr ? profile_->id : uint8_t{0};
  m.slot_count = count();
  m.reset_cause = static_cast<uint8_t>(start_.reset_cause);
  m.virtual_board = start_.virtual_board ? 1 : 0;
  send(m);
}

void Controller::send_status() {
  link::Status& s = status_;
  s = link::Status{};
  s.loop_count = loop_count_;
  s.faults = faults_;
  for (uint8_t bit = 0; bit < 32; ++bit) {
    if ((warnings_ & 1U << bit) != 0 && since(warned_[bit]) > kWarningTime) warnings_ &= ~(1U << bit);
  }
  s.warnings = warnings_;
  s.state = static_cast<uint8_t>(state_);
  s.profile = profile_ != nullptr ? profile_->id : uint8_t{0};
  s.slot_count = count();
  s.inputs = static_cast<uint8_t>(
      (stop_requested_ ? link::input::kStopRequested : 0U) | (contactor_closed_ ? link::input::kContactorClosed : 0U) |
      (outputs_.permit ? link::input::kContactorPermitted : 0U) | (beats() ? link::input::kHeartbeat : 0U) |
      (inputs_.load_cell_present ? link::input::kLoadcellPresent : 0U) |
      (inputs_.imu_present ? link::input::kImuPresent : 0U));
  s.command_sequence = command_sequence_;
  s.command_age_ms = command_time_ == 0 ? uint16_t{65535} : to_u16(since(command_time_) * 1000.0F);
  s.loop_time_us = static_cast<uint16_t>(std::min<uint32_t>(loop_time_us_, 65535));
  s.loop_late_us = static_cast<uint16_t>(std::min<uint32_t>(late_us_, 65535));
  s.bus_voltage = inputs_.bus_voltage;
  s.bus_current = inputs_.bus_current;
  for (std::size_t i = 0; i < inputs_.load_cell.size(); ++i) {
    s.load_cell[i] = i < inputs_.load_cell_count ? inputs_.load_cell[i] - cell_zero_ : NAN;
  }
  s.load_cell_us = inputs_.load_cell_us;
  s.load_cell_period_us = inputs_.load_cell_period_us;
  std::copy(inputs_.case_temperature.begin(), inputs_.case_temperature.end(), s.case_temperature);
  std::copy(inputs_.orientation.begin(), inputs_.orientation.end(), s.orientation);
  std::copy(inputs_.angular_velocity.begin(), inputs_.angular_velocity.end(), s.angular_velocity);
  std::copy(inputs_.linear_acceleration.begin(), inputs_.linear_acceleration.end(), s.linear_acceleration);
  std::copy(bus_load_.begin(), bus_load_.end(), s.can_load);
  for (uint8_t i = 0; i < count(); ++i) {
    const Drive& d = drives_[i];
    link::SlotState& out = s.slots[i];
    out.position = d.angle_time == 0 ? NAN : d.joint_angle(d.angle);
    out.velocity = d.joint_velocity();
    out.torque = d.joint_torque();
    out.current = d.current;
    out.target_position = d.target.position;
    out.target_torque = d.applied_torque;
    out.sent_us = static_cast<uint32_t>(d.sent);
    out.received_us = static_cast<uint32_t>(d.received);
    out.drive_errors = d.errors;
    out.missed = d.missed;
    out.temperature = d.temperature;
    out.mode = static_cast<uint8_t>(d.target.mode);
    out.flags = static_cast<uint8_t>((d.calibration.flags & kCalibrationFlags & ~flag::kModelMatches) |
                                     (d.online ? flag::kOnline : 0U) | (d.complete() ? flag::kFullLimits : 0U) |
                                     (d.model_matches() ? flag::kModelMatches : 0U));
  }
  send(s);
}

// If the contactor did not open without the permit, the heartbeat stops as well: the other way to open it.
bool Controller::beats() const { return !contactor_stuck_ && (faults_ & fault::kContactorStuck) == 0; }

void Controller::set_outputs() {
  const auto milliseconds = static_cast<uint32_t>((now_ - entered_) / 1000U);
  const bool slow = milliseconds % 1000 < 500;
  if (beats()) outputs_.heartbeat = !outputs_.heartbeat;
  // A break that is shorter than the slowest relay needs would not open the contactor, and hide that it did not.
  const bool willing = has_opened_ && !alone_ && state_ != State::kSetup && state_ != State::kFault;
  outputs_.permit = willing && (outputs_.permit || since(permitted_) > kPermitOpens);
  outputs_.fan = state_ == State::kSetup ? 0.0F : 0.4F;
  for (uint8_t i = 0; i < count(); ++i) {
    if (drives_[i].online && static_cast<float>(drives_[i].temperature) > config::kTemperatureWarn - 20.0F)
      outputs_.fan = 1.0F;
  }
  // Red means that a joint has torque or that something is wrong. Green alone means that the drives are limp.
  switch (state_) {
    case State::kSetup:
      outputs_.red = false;
      outputs_.green = slow;
      break;
    case State::kOff:
      outputs_.red = false;
      outputs_.green = true;
      break;
    case State::kArming:
    case State::kActive:
    case State::kSitting:
      outputs_.red = true;
      outputs_.green = state_ == State::kActive;
      outputs_.fan = 1.0F;
      break;
    case State::kFault:
      outputs_.red = slow;
      outputs_.green = false;
      break;
  }
  board_.apply(outputs_);
}

}  // namespace trike
