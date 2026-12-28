// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/head.hpp"

#include <algorithm>
#include <cmath>

#include "head/tools.hpp"

#ifndef HEAD_BUILD
#define HEAD_BUILD "own build"
#endif

namespace head {
namespace {

using link::Event;
using link::Place;
using link::State;
namespace fault = link::fault;
namespace warning = link::warning;

constexpr uint32_t kMagic = 0x31485254;  // the first bytes of what is saved, "TRH1"
constexpr std::size_t kNobody = 255, kPitch = at(Joint::kNeckPitch), kYaw = at(Joint::kNeckYaw),
                      kRoll = at(Joint::kNeckRoll), kJaw = at(Joint::kJaw);
constexpr float kNowhere = 1e6F;  // the saved middle of a joint whose stops are not saved

constexpr bool is(uint32_t set, uint32_t bit) { return (set & bit) != 0; }

struct FaultText {
  uint32_t fault;
  const char* text;
};
// What the eyes say. README.md explains each of them.
constexpr std::array<FaultText, 15> kFaultTexts{{
    {fault::kServoMissing, "NO ANSWER"},
    {fault::kServoLost, "LOST"},
    {fault::kWrongServo, "WRONG TYPE"},
    {fault::kServoError, "SERVO ERROR"},
    {fault::kServoDisobeys, "DISOBEYS"},
    {fault::kServoHot, "TOO HOT"},
    {fault::kSettingFailed, "SETTINGS"},
    {fault::kStopNotFound, "NO STOP"},
    {fault::kBeyondStop, "BEYOND STOP"},
    {fault::kPowerLow, "LOW VOLTS"},
    {fault::kPowerHigh, "HIGH VOLTS"},
    {fault::kPowerStuck, "POWER STUCK"},
    {fault::kDataDisturbed, "DATA WIRE"},
    {fault::kLoopLate, "TOO SLOW"},
    {fault::kInternal, "INTERNAL"},
}};

Angles rest_pose() {
  Angles pose{};
  for (std::size_t i = 0; i < kJoints; ++i) pose[i] = kJoint[i].rest;
  return pose;
}

// While the head finds its stops: eyes shut, everything else in the middle.
Angles waking_pose() {
  Angles pose{};
  for (Joint lid : {Joint::kLeftLid, Joint::kRightLid}) pose[at(lid)] = kJoint[at(lid)].high;
  return pose;
}

link::Settings settings_from_factory() {
  link::Settings out{};
  out.light = settings::kLight;
  out.screen = settings::kScreen;
  out.liveliness = settings::kLiveliness;
  out.touch = settings::kTouch;
  out.ear = settings::kEar;
  out.sleep_after = settings::kSleepAfter;
  for (std::size_t i = 0; i < 2; ++i) out.eye_turn[i] = static_cast<uint8_t>(settings::kEyeTurn[i]);
  return out;
}

float in_range(float value, float low, float high, float otherwise) {
  return value >= low && value <= high ? value : otherwise;  // false for a number that is none, too
}

}  // namespace

Head::Head(Board& board) : board_(board), joints_(board, notes_) {
  switch_servos(false);
  settings_ = settings_from_factory();
  saved_middle_.fill(kNowhere);
  Saved saved;
  if (board_.load(&saved, sizeof(saved)) && saved.magic == kMagic) {
    change_settings(saved.settings);
    if (saved.fingerprint == kFingerprint) {  // the stops count only for the same rods and levers
      for (std::size_t i = 0; i < kJoints; ++i) {
        if (!is(saved.known, 1U << i) || !std::isfinite(saved.middle[i]) || !std::isfinite(saved.travel[i])) continue;
        joints_.remember(i, saved.middle[i], saved.travel[i]);
        saved_middle_[i] = saved.middle[i];
      }
    }
  }
  change_settings(settings_);
  changed_ = false;
  for (uint8_t byte : board_.serial()) life_.stir(static_cast<uint32_t>(byte) * 0x01010193U + byte);
  notes_.add(Event::kBoot, static_cast<int32_t>(board_.reset_cause()));
}

void Head::step(const Senses& senses) {
  ++steps_;
  in_state_ += kPeriod;
  clock_ = clock_ >= 600.0F ? 0.0F : clock_ + kPeriod;  // starts again before a float runs out of digits
  since_word_ = std::min(since_word_ + kPeriod, 1000.0F);
  since_move_ = std::min(since_move_ + kPeriod, 1000.0F);
  const uint32_t now = board_.now();
  if (steps_ == 100) life_.stir(now);
  constexpr auto kLongPause = static_cast<uint32_t>(0.8F * safety::kServoWatchdog * 1e6F);
  if (awake() && now - last_step_ > kLongPause) wake_watchdogs();  // the servos may have stopped themselves
  last_step_ = now;

  read_senses(senses);
  listen();
  const Angles still{};
  life_.step(felt_.feelings, awake() ? joints_.angles() : still, kPeriod);

  switch (state_) {
    case State::kOff: break;
    case State::kChecking: check_servos(); break;
    case State::kWaking: wake_up(); break;
    case State::kLiving: live(); break;
    case State::kFollowing: follow_computer(); break;
    case State::kSettling: settle(); break;
    case State::kResting: rest(); break;
    case State::kNumbering: number_servos(); break;
    case State::kFault: break;
  }
  look_for_trouble();
  paint_show();
  report();
}

void Head::took(uint32_t microseconds, bool late) {
  loop_us_ = std::max(loop_us_, microseconds);
  if (steps_ % 100 == 0) loop_us_shown_ = loop_us_, loop_us_ = 0, late_ = std::max(0, late_ - 1);
  // While servos are set up a step may take long. Once they are driven it may not.
  if (late && awake() && in_state_ > 0.5F && ++late_ > 5) fail(fault::kLoopLate);
}

// --- States ----------------------------------------------------------------------------------------------------------

void Head::enter(State state) {
  const bool was_awake = awake();
  if (state == State::kNumbering || state_ == State::kNumbering) need_press();
  state_ = state;
  in_state_ = 0.0F;
  turn_ = 0;
  tries_ = 0;
  guessed_ = turned_twice_ = false;
  calm_ = 0.0F;
  notes_.add(Event::kStateChanged, static_cast<int32_t>(state));
  if (state == State::kNumbering) numbering_ = Numbering::kPlugIn, other_ = kJoints;
  if (state == State::kOff || state == State::kFault) {
    if (was_awake) joints_.let_go();
    switch_servos(false);
    asked_to_rest_ = let_go_after_ = false;
    late_ = 0;
    find_wanted_ = 0;
    if (changed_ && was_awake) save();
  }
}

// Whoever pressed START before this moment did not know of it. That counts even for a press that is so fresh that the
// head has not taken it for one yet.
void Head::need_press() {
  if (felt_.servo_12v >= safety::kRail12v[0]) rail_ = true;
  pressing_needed_ = rail_;
}

void Head::switch_servos(bool on) {
  switched_on_ = on;
  board_.servo_power(on);
}

// The only place where the servos get power. A supply of the wrong kind never reaches them.
bool Head::power_servos() {
  const bool good = felt_.servo_12v <= safety::kRail12v[1];
  switch_servos(good);
  if (!good) fail(fault::kPowerHigh);
  return good;
}

void Head::start(Wake wake) {
  wake_ = wake;
  clear_faults();
  joints_.forget();
  if (power_servos()) enter(State::kChecking);
}

void Head::fail(uint32_t bit, std::size_t joint) {
  unsigned number = 0;
  while ((bit >> number) > 1) ++number;
  if (!is(faults_, bit)) notes_.about(joint, Event::kFaultSet, static_cast<int32_t>(number));
  if (faults_ == 0 || bit == fault::kPowerStuck) fault_joint_ = static_cast<uint8_t>(joint);  // this one is the worst
  faults_ |= bit;
  if (state_ != State::kFault) enter(State::kFault);
}

// Asks every servo who it is, how it is set and where it stands. Nothing moves.
void Head::check_servos() {
  if (in_state_ < 0.15F) return;
  if (turn_ < kJoints) {
    const Check result = joints_.servos().check(turn_, tries_ > 0);
    if (result == Check::kGood) {
      ++turn_;
      tries_ = 0;
      return;
    }
    // A servo needs a moment after the power came, and another one after it was restarted
    if (result == Check::kNotYet) return;
    if (result == Check::kStale && ++tries_ < safety::kMissedReplies) return;
    if ((result == Check::kSilent || result == Check::kGarbled) && in_state_ < safety::kServoBoot) return;
    switch (result) {
      case Check::kWrongModel: fail(fault::kWrongServo, turn_); break;
      case Check::kOwnError: fail(fault::kServoError, turn_); break;
      case Check::kHot: fail(fault::kServoHot, turn_); break;
      case Check::kSettingFailed: fail(fault::kSettingFailed, turn_); break;
      case Check::kGarbled: fail(fault::kDataDisturbed, turn_); break;
      case Check::kStale: fail(fault::kServoDisobeys, turn_); break;
      case Check::kOutOfPlace: fail(fault::kBeyondStop, turn_); break;
      default: fail(fault::kServoMissing, turn_); break;
    }
    return;
  }
  tell(warning::kNewServo, joints_.servos().newcomer());
  enter(State::kWaking);
}

void Head::wake_up() {
  Angles pose = waking_pose();
  if (turn_ < kJoints) {
    if (joints_.hold(turn_)) {
      tries_ = 0;
      if (++turn_ == kJoints) wake_watchdogs();
    } else if (++tries_ > 3) {
      fail(fault::kSettingFailed, turn_);
    }
    return;
  }
  // Beside front legs a turned head has to keep chin and frill clear of them. So the neck comes to the middle first, by
  // what it remembers of its stops, and the turn is the first to feel for them. For that the nose is a little up: there
  // the turn has room, even if the clutch of the nod has slipped a good way.
  const bool legs = place_ == Place::kRobot;
  if (legs && !joints_.confirmed(kYaw) && !guessed_) pose[kPitch] = -safety::find::kNoseUp;
  move(pose, 0.5F, 60.0F, 1.0F);
  for (std::size_t i = 0; legs && i < kJoints; ++i) {
    if (kJoint[i].neck && joints_.go_by_memory(i)) calm_ = 0.0F;
  }
  // The turn has met something before its stop. If that was a leg, the head nods more than it remembers
  if (legs && !guessed_ && joints_.in_vain(kYaw)) {
    joints_.give_up(kYaw);
    joints_.give_up(kPitch);
  }
  if (joints_.finding()) return;
  // Those that know their angle go to where the next ones have room. The mouth needs none: it only shuts
  bool there = true;
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (joints_.felt(kJaw) && joints_.known()[i]) there &= std::abs(joints_.angles()[i] - pose[i]) < 4.0F;
  }
  calm_ += kPeriod;
  if (!there && calm_ < 4.0F) return;
  calm_ = 0.0F;
  if (feel_for_stops()) return;
  for (std::size_t i = 0; i < kJoints; ++i) changed_ |= std::abs(joints_.middle(i) - saved_middle_[i]) > 0.5F;
  life_.start_from(joints_.angles());
  if (wake_ == Wake::kFollow) {
    from_ = to_ = wish_ = joints_.angles();
    enter(State::kFollowing);
    since_move_ = 0.0F;
  } else if (wake_ == Wake::kRest) {
    enter(State::kSettling);
  } else {
    life_.greet();
    enter(State::kLiving);
  }
}

// Lets those joints feel for a stop whose turn it is: the order is `wave` in head.yaml. False: all know both of theirs.
bool Head::feel_for_stops() {
  const bool legs = place_ == Place::kRobot;
  bool busy = false;
  const auto show_other = [&](std::size_t i) { joints_.check_travel(i), busy = true; };
  for (int wave = 1; wave <= 4; ++wave) {
    for (std::size_t i = 0; i < kJoints; ++i) {
      if ((legs ? kJoint[i].wave_robot : kJoint[i].wave_stand) != wave) continue;
      if (legs && i == kYaw && !joints_.felt(kYaw) && !joints_.known()[kPitch]) {
        // The turn needs the nod, and nothing is known of it. With the nose down it meets its stop, or a leg before
        // that. Either way the nose is no lower afterwards than the head thinks, and the turn has its room
        joints_.find_stop(kPitch);
        guessed_ = true;
        return true;
      }
      if (guessed_ && i == kPitch) {  // now that the turn is known it looks again
        guessed_ = false;
        joints_.give_up(kPitch);
      }
      if (!joints_.felt(i)) joints_.find_stop(i), busy = true;
      else if (legs && i == kYaw && !joints_.confirmed(i)) show_other(i);  // the nod relies on it
    }
    if (busy) return true;
  }
  // Nod and tilt have slipped far. So chin or frill may have met a leg, and the turn took it for its stop. Then the
  // head was turned when it bowed, and the nod may have met one as well
  if (legs && !turned_twice_ && joints_.slipped(kPitch) + joints_.slipped(kRoll) > 2.0F * safety::find::kNoseUp) {
    turned_twice_ = true;
    joints_.give_up(kPitch);
    joints_.give_up(kYaw);
    joints_.find_stop(kYaw);
    return true;
  }
  // A joint that has no stop from an earlier day, or not where it was, shows its other stop as well: one part of the
  // neck after the other, then the face. By now everything else stands in the middle.
  for (std::size_t i = 0; i < kJoints && !busy; ++i) {
    if (kJoint[i].neck && !joints_.confirmed(i)) show_other(i);
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (!busy && !kJoint[i].neck && !joints_.confirmed(i)) show_other(i);
  }
  return busy;
}

// Beside front legs a joint of the neck needs the others to find its stop, as it does after a night. So the head wakes
// once more, but without letting go, and goes on with what it did.
void Head::wake_again() {
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (is(find_wanted_, 1U << i)) joints_.distrust(i);
  }
  wake_ = state_ == State::kFollowing ? Wake::kFollow : state_ == State::kLiving ? Wake::kLive : Wake::kRest;
  enter(State::kWaking);
  turn_ = kJoints;  // they hold already
  find_wanted_ = 0;
}

// From now on a servo that hears nothing any more stops by itself.
void Head::wake_watchdogs() {
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (!joints_.servos().wake_watchdog(i)) fail(fault::kSettingFailed, i);
  }
}

void Head::live() {
  if (place_ == Place::kRobot && since_word_ > kWatchdog) {
    notes_.add(Event::kComputerLost, static_cast<int32_t>(since_word_ * 1000.0F));
    asked_to_rest_ = false;
    enter(State::kSettling);
    return;
  }
  doubt();
  move(life_.wish(), 1.0F, 0.0F, 1.0F);
}

void Head::follow_computer() {
  if (since_move_ > kWatchdog) {
    notes_.add(Event::kComputerLost, static_cast<int32_t>(since_move_ * 1000.0F));
    asked_to_rest_ = false;
    enter(State::kSettling);
    return;
  }
  doubt();
  along_ = std::min(1.0F, along_ + kPeriod / span_);
  for (std::size_t i = 0; i < kJoints; ++i) wish_[i] = mix(from_[i], to_[i], along_);
  Angles wish = wish_;
  if (is(move_.flags, link::move_flag::kBreathe)) wish[at(Joint::kNeckPitch)] -= life_.breath();
  if (is(move_.flags, link::move_flag::kBlink)) {
    for (Joint lid : {Joint::kLeftLid, Joint::kRightLid}) {
      const JointConfig& c = kJoint[at(lid)];
      wish[at(lid)] = std::max(wish[at(lid)], mix(c.low, c.high, life_.blink()));
    }
  }
  move(wish, 1.0F, 0.0F, 1.0F);
}

void Head::settle() {
  const Angles pose = rest_pose();
  move(pose, safety::kSettleShare, safety::kSettleSpeed, 1.0F);
  bool there = true;
  for (std::size_t i = 0; i < kJoints; ++i) {
    there &= !joints_.known()[i] || std::abs(joints_.angles()[i] - pose[i]) < 2.0F;
  }
  if (there || in_state_ > 10.0F) enter(State::kResting);
}

void Head::rest() {
  doubt();
  move(rest_pose(), safety::kSettleShare, safety::kSettleSpeed, 0.6F);
  if (let_go_after_ && in_state_ > 0.3F) {
    enter(State::kOff);
  } else if (place_ == Place::kRobot && in_state_ > life::kRestOff) {
    enter(State::kOff);
  } else if (place_ == Place::kStand && !asked_to_rest_ && in_state_ > life::kLiveAgain) {
    life_.start_from(joints_.angles());
    enter(State::kLiving);
  }
}

// One new servo after the other: STOP, plug it in, START. Torque stays off all the time.
void Head::number_servos() {
  Servos& servos = joints_.servos();
  if (!rail_) {
    switch_servos(false);
    if (numbering_ == Numbering::kDone) {
      if (other_ < kJoints || ++turn_ >= kJoints) return enter(State::kOff);
      want_servo();
    }
    numbering_ = Numbering::kPlugIn;
    return;
  }
  const JointConfig& c = kJoint[turn_];
  const auto next = [&](Numbering step) { numbering_ = step, in_state_ = 0.0F; };
  switch (numbering_) {
    case Numbering::kPlugIn:  // until START is pressed. No torque is ever switched on in this state
      if (person_needed() || dead_time_ < safety::dead::kTime) return;
      joints_.forget();
      if (power_servos()) next(Numbering::kWait);
      break;
    case Numbering::kWait:  // the servo needs a moment to wake up
      if (in_state_ < 0.8F) return;
      servos.start_looking();
      next(other_ < kJoints ? Numbering::kSwap : Numbering::kLook);
      break;
    case Numbering::kSwap: swap_numbers(); break;
    case Numbering::kLook: {
      const Stranger& stranger = servos.stranger();
      if (stranger.found == 0 && !servos.look_for_stranger(c.chain)) return;
      if (stranger.found > 1) return next(Numbering::kTwo);
      if (stranger.found == 1) {
        if (stranger.model != kModels[c.model].number) return next(Numbering::kWrongType);
        forget_stop(turn_);
        if (!servos.set_number(c.chain, stranger, c.servo)) return next(Numbering::kNothing);
      }
      next(Numbering::kSetUp);  // if there was nothing new it may have its number already
      break;
    }
    case Numbering::kSetUp:
      switch (servos.check(turn_)) {
        case Check::kGood:
        case Check::kOutOfPlace:
          servos.lamp(turn_, true);
          forget_stop(turn_);
          notes_.about(turn_, Event::kServoNumbered, c.servo);
          next(Numbering::kDone);
          break;
        case Check::kNotYet: break;
        case Check::kWrongModel: next(Numbering::kWrongType); break;
        default:
          if (in_state_ > 1.0F) next(Numbering::kNothing);
      }
      break;
    case Numbering::kNothing:
    case Numbering::kTwo:
    case Numbering::kWrongType:
      if (in_state_ > 2.0F) next(Numbering::kWait);  // look again
      break;
    case Numbering::kDone: break;
  }
}

// Both are plugged in. The first one steps aside, to a number that belongs to nobody, and so makes room for the other
// one. One step in each cycle. `tries_` counts the steps that are done, so STOP in the middle does no harm.
void Head::swap_numbers() {
  constexpr uint8_t kAside = 100;
  Servos& servos = joints_.servos();
  const Chain chain = kJoint[turn_].chain;
  const uint16_t model = kModels[kJoint[turn_].model].number;
  const uint8_t one = kJoint[turn_].servo, other = kJoint[other_].servo;
  const std::array<uint8_t, 3> from{one, other, kAside}, to{kAside, one, other};
  const auto next = [&](Numbering step) { numbering_ = step, in_state_ = 0.0F; };
  if (tries_ == 0) {
    if (!servos.answers(chain, one, model) || !servos.answers(chain, other, model)) return next(Numbering::kNothing);
    if (servos.answers(chain, kAside)) return next(Numbering::kTwo);
    forget_stop(turn_);
    forget_stop(other_);
    tries_ = 1;
    return;
  }
  const auto step = static_cast<std::size_t>(tries_ - 1);
  if (step < to.size() && servos.answers(chain, to[step], model)) {
    ++tries_;
  } else if (step < to.size()) {
    servos.set_number(chain, {1, from[step], model, kSpeed}, to[step]);
    if (in_state_ > 3.0F) next(Numbering::kNothing);
  } else {
    notes_.about(turn_, Event::kServoNumbered, one);
    notes_.about(other_, Event::kServoNumbered, other);
    next(Numbering::kDone);
  }
}

// What the head knows of this joint's stops belongs to the servo before. So it will visit both of them again. This is
// written down before the servo gets its number, because the power may go at any moment.
void Head::forget_stop(std::size_t joint) {
  if (!joints_.remembered(joint)) return;
  joints_.forget_stop(joint);
  changed_ = true;
  save();
}

void Head::want_servo() { notes_.about(turn_, Event::kServoWanted, kJoint[turn_].servo); }

// --- Around the states -----------------------------------------------------------------------------------------------

// Moves toward `wish`. share: of each joint's planned speed, but at least `slowest` degrees per second.
void Head::move(const Angles& wish, float share, float slowest, float strength) {
  Angles fastest{}, force{};
  const float tired = is(warnings_, warning::kServoWarm) ? 0.5F : 1.0F;
  for (std::size_t i = 0; i < kJoints; ++i) {
    fastest[i] = limit(kJoint[i].speed * share * tired, slowest, kJoint[i].speed);
    force[i] = strength * joints_.hold_share(i);
  }
  joints_.step(wish, fastest, force, kPeriod);
}

// A clutch may have slipped: that joint stays where it is. Only a command lets it feel for its stop again, one joint
// after the other, and only while nobody holds one.
void Head::doubt() {
  bool quiet = !joints_.finding();
  std::size_t next = kNobody;
  for (std::size_t i = kJoints; i-- > 0;) {
    if (joints_.may_have_slipped(i)) joints_.distrust(i);
    if (joints_.yielding(i)) quiet = false;
    if (is(find_wanted_, 1U << i)) next = i;
  }
  tell(warning::kStopsNeeded, !joints_.all_felt() && !joints_.finding());
  calm_ = quiet ? calm_ + kPeriod : 0.0F;
  if (next == kNobody || calm_ < safety::find::kCalm) return;
  if (place_ == Place::kRobot && kJoint[next].neck) return wake_again();
  joints_.distrust(next);
  if (!joints_.room_to_find(next)) return;
  joints_.find_stop(next);
  find_wanted_ &= ~(1U << next);
  calm_ = 0.0F;
}

void Head::read_senses(const Senses& raw) {
  felt_ = raw;
  const Place seen = raw.on_stand ? Place::kStand : Place::kRobot;
  place_time_ = seen != place_ ? place_time_ + kPeriod : 0.0F;
  if (place_time_ > 0.25F) place_ = seen;
  joints_.stand_on(place_);
  dead_time_ = !switched_on_ && raw.servo_5v < safety::dead::kVolts ? dead_time_ + kPeriod : 0.0F;
  // The rail of the servos. A press on START is seen as its coming back. If it is there when the program starts, that
  // was no press: then on the stand nothing moves until somebody has pressed STOP and START.
  const bool on = raw.servo_12v >= safety::kRail12v[0], off = raw.servo_12v < safety::kGone12v;
  rail_time_ = on != rail_ ? rail_time_ + kPeriod : 0.0F;
  if (!rail_known_) {
    if (steps_ < 30) return;
    rail_known_ = true;
    rail_ = pressing_needed_ = on;
  } else if (rail_ && off) {
    rail_ = false;
    pressing_needed_ = false;
    notes_.add(Event::kServoPower, 0);
    if (awake() || state_ == State::kChecking) enter(State::kOff);
  } else if (!rail_ && on && rail_time_ > 0.25F && dead_time_ >= safety::dead::kTime) {
    rail_ = true;
    notes_.add(Event::kServoPower, 1);
    if (place_ == Place::kStand && (state_ == State::kOff || state_ == State::kFault)) start(Wake::kLive);
  }

  if (raw.button) {
    button_time_ += kPeriod;
    if (button_time_ > 2.0F && !held_long_) {
      held_long_ = true;
      if (state_ == State::kOff || (state_ == State::kFault && dead_time_ >= safety::dead::kTime)) {
        clear_faults();
        enter(State::kNumbering);
      } else if (state_ == State::kNumbering) {
        enter(State::kOff);
      }
    }
  } else {
    if (button_time_ > 0.05F && !held_long_ && state_ == State::kNumbering && other_ >= kJoints) {
      if (++turn_ < kJoints) want_servo();
      else enter(State::kOff);
      numbering_ = switched_on_ ? Numbering::kWait : Numbering::kPlugIn;
    }
    button_time_ = 0.0F;
    held_long_ = false;
  }
  // What the owner has set, and what the head should not hear: its own servos
  for (float& touch : felt_.feelings.touch) {
    touch =
        raw.touch_works && settings_.touch > 0.0F ? limit(touch * (0.4F + 1.2F * settings_.touch), 0.0F, 1.0F) : 0.0F;
  }
  if (joints_.moving_fast()) deaf_ = ear::kOwnNoise;
  deaf_ = std::max(0.0F, deaf_ - kPeriod);
  felt_.feelings.deaf = deaf_ > 0.0F;
  float& noise = felt_.feelings.noise;
  noise = raw.ear_works && settings_.ear > 0.0F && deaf_ <= 0.0F ? noise + 16.0F * (settings_.ear - 0.5F) : 0.0F;
  if (noise > ear::kNoise && noise_before_ <= ear::kNoise) {
    notes_.add(Event::kNoise, static_cast<int32_t>(std::lround(noise)));
  }
  noise_before_ = noise;
  for (std::size_t i = 0; i < kPads; ++i) {
    const bool touched = felt_.feelings.touch[i] > (touch_time_[i] > 0.0F ? 0.15F : 0.25F);
    if (touched && touch_time_[i] <= 0.0F) notes_.add(Event::kTouched, static_cast<int32_t>(i));
    if (!touched && touch_time_[i] > 0.0F) {
      notes_.add(Event::kReleased, static_cast<int32_t>(i), static_cast<uint32_t>(touch_time_[i] * 1000.0F));
    }
    touch_time_[i] = touched ? touch_time_[i] + kPeriod : 0.0F;
  }
}

void Head::tell(uint32_t bit, bool on, std::size_t joint) {
  unsigned number = 0;
  while ((bit >> number) > 1) ++number;
  if (on && !is(warnings_, bit)) notes_.about(joint, Event::kWarningSet, static_cast<int32_t>(number));
  warnings_ = on ? warnings_ | bit : warnings_ & ~bit;
}

void Head::look_for_trouble() {
  tell(warning::kDriveAssumed, !kDriveKnown);
  tell(warning::kNotSaved, changed_);
  tell(warning::kNoTouch, !felt_.touch_works);
  tell(warning::kNoEar, !felt_.ear_works);
  if ((state_ == State::kOff || state_ == State::kFault) && in_state_ > safety::dead::kAtMost && dead_time_ <= 0.0F) {
    fail(fault::kPowerStuck);
  }
  if (state_ != State::kOff && state_ != State::kFault &&
      (felt_.servo_12v > safety::kRail12v[1] || felt_.servo_5v > safety::kRail5v[1])) {
    fail(fault::kPowerHigh);
  }
  if (state_ != State::kChecking && !awake()) {
    for (uint32_t bit : {warning::kTargetClamped, warning::kGuard, warning::kSpeedLimited, warning::kYielding,
                         warning::kServoWarm, warning::kReplyMissed, warning::kStopsNeeded}) {
      tell(bit, false);
    }
    return;
  }

  // If the big rail is falling, somebody has pressed STOP. That is no fault, whatever the servos say meanwhile.
  if (felt_.servo_12v < safety::kRail12v[0]) {
    weak_time_ += kPeriod;
    if (weak_time_ > 0.5F) fail(fault::kPowerLow);
    return;
  }
  weak_time_ = in_state_ > 0.5F && felt_.servo_5v < safety::kRail5v[0] ? weak_time_ + kPeriod : 0.0F;
  if (weak_time_ > 0.3F) fail(fault::kPowerLow);
  if (!awake()) return;

  bool warm = false, clamped = false, yielding = false, missed = false;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const ServoState& s = joints_.servos().state(i);
    const auto heat = static_cast<float>(s.temperature), hot = static_cast<float>(kModels[kJoint[i].model].hot);
    if (s.missed_in_a_row >= safety::kMissedReplies) fail(fault::kServoLost, i);
    if (s.twice_in_a_row >= safety::kMissedReplies) fail(fault::kDataDisturbed, i);
    if (s.error != 0) fail(fault::kServoError, i);
    else if (s.dropped || s.odd_in_a_row >= safety::kMissedReplies) fail(fault::kServoDisobeys, i);
    if (s.volts > kModels[kJoint[i].model].volts_high) fail(fault::kPowerHigh, i);
    if (s.volts > 0.0F && s.volts < kModels[kJoint[i].model].volts_low) fail(fault::kPowerLow, i);
    if (heat >= hot - safety::kStopBelowHot) fail(fault::kServoHot, i);
    warm |= heat >= hot - safety::kWarmBelowHot;
    clamped |= joints_.motion().out_of_range(i);
    yielding |= joints_.yielding(i);
    missed |= s.missed_in_a_row > 0;
  }
  if (joints_.failed() >= 0) {
    const auto joint = static_cast<std::size_t>(joints_.failed());
    // Beside front legs one joint of the neck relies on what the others remember, and that may be what was wrong. The
    // next time they start from where a person has put the head
    for (std::size_t i = 0; i < kJoints; ++i) {
      if (place_ == Place::kRobot && kJoint[joint].neck && kJoint[i].neck) joints_.forget_stop(i), changed_ = true;
    }
    fail(fault::kStopNotFound, joint);
  }
  if (joints_.beyond() >= 0) fail(fault::kBeyondStop, static_cast<std::size_t>(joints_.beyond()));
  if (joints_.idle() >= 0) fail(fault::kServoDisobeys, static_cast<std::size_t>(joints_.idle()));
  tell(warning::kServoWarm, warm);
  tell(warning::kTargetClamped, state_ == State::kFollowing && clamped);
  tell(warning::kGuard, state_ == State::kFollowing && joints_.motion().guarded());
  tell(warning::kSpeedLimited, state_ == State::kFollowing && joints_.motion().slowed());
  tell(warning::kYielding, yielding);
  tell(warning::kReplyMissed, missed);
}

void Head::paint_show() {
  const bool own_eyes = state_ != State::kFollowing || is(move_.flags, link::move_flag::kGaze);
  gaze_side_ = own_eyes ? life_.gaze_side() : move_.gaze_side;
  gaze_up_ = own_eyes ? life_.gaze_up() : move_.gaze_up;
  show_.eyes = own_eyes ? life_.eyes() : Life::eyes_for(gaze_side_, gaze_up_, life_.look().ahead, move_.pupil);
  show_.eye_turn = {settings_.eye_turn[0], settings_.eye_turn[1]};
  show_.words = {};

  // Behind closed lids the displays go dark
  bool shut = awake();
  for (Joint lid : {Joint::kLeftLid, Joint::kRightLid}) {
    const JointConfig& c = kJoint[at(lid)];
    shut &= joints_.known()[at(lid)] && joints_.angles()[at(lid)] > mix(c.low, c.high, 0.93F);
  }
  shut_time_ = shut ? shut_time_ + kPeriod : 0.0F;
  const float bright = shut_time_ > 0.4F ? 0.0F : settings_.screen * (awake() ? 1.0F : 0.8F);
  show_.screen = approach(show_.screen, bright, kPeriod / (bright > show_.screen ? 0.1F : 0.5F));

  const bool own_lights = state_ != State::kFollowing || is(move_.flags, link::move_flag::kLights);
  Strip strip = own_lights ? paint(life_.look(), life_.glow() * (awake() ? 1.0F : 0.6F), life_.comfort(), clock_)
                           : computer_lights_;
  if (state_ == State::kFault) {  // a slow red pulse says: look into my eyes, there it stands
    const auto red = static_cast<uint8_t>(70.0F + 60.0F * std::sin(clock_ * 3.1415927F));
    strip.fill({red, 0, 0});
    show_.screen = 1.0F;
    show_.words = {"FAULT", "", "", ""};
    for (const FaultText& t : kFaultTexts) {
      if (is(faults_, t.fault)) show_.words[1] = t.text;
    }
    if (fault_joint_ < kJoints) {
      show_.words[0] = kJoint[fault_joint_].label;
      show_.words[2] = servo_word(kJoint[fault_joint_].servo);
    }
  } else if (state_ == State::kNumbering && turn_ < kJoints) {
    show_.screen = 1.0F;
    const bool swap = other_ < kJoints;
    show_.words = {kJoint[turn_].label, swap ? kJoint[other_].label : servo_word(kJoint[turn_].servo), "LOOKING", ""};
    switch (numbering_) {
      case Numbering::kPlugIn:
        show_.words[2] = person_needed() ? "PRESS STOP" : swap ? "SWAP" : "PLUG IN";
        show_.words[3] = person_needed() ? "" : "THEN START";
        break;
      case Numbering::kNothing: show_.words[2] = "NO SERVO", show_.words[3] = "FOUND"; break;
      case Numbering::kTwo: show_.words[2] = "MORE THAN", show_.words[3] = "ONE NEW"; break;
      case Numbering::kWrongType: show_.words[2] = "WRONG TYPE"; break;
      case Numbering::kDone:
        show_.words[2] = "DONE";
        show_.words[3] = place_ == link::Place::kStand ? "PRESS STOP" : "HOLD SET";
        break;
      default: break;
    }
  } else if (state_ == State::kOff && person_needed()) {
    show_.words = {"PRESS STOP", "THEN START", "", ""};
  }
  show_.lights = within_current(strip, settings_.light);
}

const char* Head::servo_word(uint8_t number) {
  word_ = {'S', 'E', 'R', 'V', 'O', ' ', static_cast<char>('0' + number / 10), static_cast<char>('0' + number % 10), 0};
  return word_.data();
}

bool Head::save() {
  Saved saved;
  saved.magic = kMagic;
  saved.settings = settings_;
  saved.fingerprint = kFingerprint;
  for (std::size_t i = 0; i < kJoints; ++i) {
    saved.middle[i] = joints_.middle(i);
    saved.travel[i] = joints_.travel(i);
    if (joints_.remembered(i)) saved.known |= 1U << i;
  }
  if (!board_.save(&saved, sizeof(saved))) return false;
  for (std::size_t i = 0; i < kJoints; ++i) saved_middle_[i] = joints_.remembered(i) ? saved.middle[i] : kNowhere;
  changed_ = false;
  notes_.add(Event::kSaved, 0);
  return true;
}

// --- Talking with the computer ---------------------------------------------------------------------------------------

void Head::listen() {
  std::array<uint8_t, 256> bytes{};
  for (int round = 0; round < 4; ++round) {
    const std::size_t size = board_.from_computer(bytes.data(), bytes.size());
    for (std::size_t i = 0; i < size; ++i) {
      if (!reader_.feed(bytes[i])) continue;
      since_word_ = 0.0F;
      if (link::Hello hello; reader_.read(hello)) {
        greeted_ = hello.config == kFingerprint;
        link::Identity me{};
        me.config = kFingerprint;
        constexpr const char* kBuild = HEAD_BUILD;
        for (std::size_t k = 0; k + 1 < sizeof(me.build) && kBuild[k]; ++k) me.build[k] = kBuild[k];
        const auto serial = board_.serial();
        std::copy(serial.begin(), serial.end(), me.serial);
        me.joints = kJoints;
        me.lights = kLights;
        me.pads = kPads;
        me.reset_cause = static_cast<uint8_t>(board_.reset_cause());
        send(me);
      } else if (link::Request request; reader_.read(request)) {
        answer(request);
      } else if (link::Move move; reader_.read(move)) {
        take_move(move);
      } else if (link::Lights lights; reader_.read(lights)) {
        for (std::size_t k = 0; k < kLights; ++k) {
          computer_lights_[k] = {lights.rgb[3 * k], lights.rgb[3 * k + 1], lights.rgb[3 * k + 2]};
        }
      } else if (link::SetMood mood; reader_.read(mood)) {
        if (mood.mood < link::kMoodCount && mood.strength >= 0.0F && mood.hold >= 0.0F) {
          life_.set_mood(static_cast<link::Mood>(mood.mood), mood.strength, mood.hold);
        }
      } else if (link::Settings wanted; reader_.read(wanted)) {
        change_settings(wanted);
      }
    }
    if (size < bytes.size()) break;
  }
}

void Head::take_move(const link::Move& move) {
  if (!greeted_) return;
  // From one Move to the next the head glides, so that 20 of them in a second look as smooth as 100
  span_ = limit(since_move_, kPeriod, 0.1F);
  since_move_ = 0.0F;
  if (state_ != State::kFollowing) return;
  from_ = wish_;
  along_ = 0.0F;
  move_ = move;
  for (std::size_t i = 0; i < kJoints; ++i) {
    // No joint can turn that far. But the difference of two endless wishes would be no number any more
    if ((move.joints >> i & 1U) && std::isfinite(move.position[i])) to_[i] = limit(move.position[i], -999.0F, 999.0F);
  }
  move_.gaze_side = in_range(move.gaze_side, -60.0F, 60.0F, 0.0F);
  move_.gaze_up = in_range(move.gaze_up, -60.0F, 60.0F, 0.0F);
  move_.pupil = in_range(move.pupil, 0.0F, 1.0F, 0.5F);
}

void Head::answer(const link::Request& request) {
  link::Ack ack{};
  ack.action = request.action;
  ack.token = request.token;
  ack.result = static_cast<uint8_t>(act(request, ack.detail));
  send(ack);
}

link::Result Head::act(const link::Request& request, uint32_t& detail) {
  using link::Action;
  using link::Result;
  const bool driven = state_ >= State::kLiving && state_ <= State::kResting;
  const auto action = static_cast<Action>(request.action);
  switch (action) {
    case Action::kWake:
    case Action::kLive: {
      if (!greeted_) return Result::kWrongConfig;
      const Wake wake = action == Action::kWake ? Wake::kFollow : Wake::kLive;
      if (state_ == State::kFault) {
        detail = faults_;
        return Result::kNotReady;
      }
      if (state_ == State::kNumbering) return Result::kWrongState;
      asked_to_rest_ = let_go_after_ = false;
      if (state_ == State::kOff) {
        if (!rail_) return Result::kNoPower;
        if (person_needed()) return Result::kPressStart;
        if (dead_time_ < safety::dead::kTime) return Result::kNotReady;
        start(wake);
      } else if (!driven) {
        wake_ = wake;
      } else if (wake == Wake::kFollow && state_ != State::kFollowing) {
        for (std::size_t i = 0; i < kJoints; ++i) from_[i] = to_[i] = wish_[i] = joints_.motion().target(i);
        since_move_ = 0.0F;
        enter(State::kFollowing);
      } else if (wake == Wake::kLive && state_ != State::kLiving) {
        life_.start_from(joints_.angles());
        enter(State::kLiving);
      }
      return Result::kOk;
    }
    case Action::kRest:
      if (request.argument > 1) return Result::kBadArgument;
      if (!driven) return Result::kWrongState;
      let_go_after_ = request.argument == 1;
      asked_to_rest_ = true;
      if (state_ != State::kResting) enter(State::kSettling);
      return Result::kOk;
    case Action::kLimp:
      if (state_ != State::kOff && state_ != State::kFault) enter(State::kOff);
      need_press();
      return Result::kOk;
    case Action::kClear:
      if (state_ != State::kFault) return Result::kWrongState;
      if (dead_time_ < safety::dead::kTime) {
        detail = faults_ & fault::kPowerStuck;
        return Result::kNotReady;
      }
      clear_faults();
      enter(State::kOff);
      need_press();
      return Result::kOk;
    case Action::kFindStops:
      if (request.argument >> kJoints) return Result::kBadArgument;
      if (!driven || state_ == State::kSettling) return Result::kWrongState;
      find_wanted_ |= request.argument;
      for (std::size_t i = 0; i < kJoints; ++i) {
        if (request.argument == 0 && !joints_.felt(i)) find_wanted_ |= 1U << i;
      }
      return Result::kOk;
    case Action::kNumberServos:
      if (state_ != State::kOff) return Result::kWrongState;
      if (request.argument >= kJoints) return Result::kBadArgument;
      enter(State::kNumbering);
      turn_ = request.argument;
      want_servo();
      return Result::kOk;
    case Action::kSwapServos: {
      if (state_ != State::kOff) return Result::kWrongState;
      std::array<std::size_t, 2> joints{};
      std::size_t count = 0;
      for (std::size_t i = 0; i < kJoints; ++i) {
        if ((request.argument >> i & 1U) != 0 && count++ < 2) joints[count - 1] = i;
      }
      if (request.argument >> kJoints || count != 2) return Result::kBadArgument;
      if (kJoint[joints[0]].model != kJoint[joints[1]].model) return Result::kBadArgument;
      enter(State::kNumbering);
      turn_ = joints[0];
      other_ = joints[1];
      return Result::kOk;
    }
    case Action::kGetSettings: send(settings_); return Result::kOk;
    case Action::kSave:
      if (state_ != State::kOff && state_ != State::kResting) return Result::kWrongState;
      return save() ? Result::kOk : Result::kStorageFailed;
    case Action::kForget:
      if (state_ != State::kOff) return Result::kWrongState;
      for (std::size_t i = 0; i < kJoints; ++i) joints_.forget_stop(i);
      change_settings(settings_from_factory());
      return save() ? Result::kOk : Result::kStorageFailed;
    case Action::kLoader:
      if (state_ != State::kOff) return Result::kWrongState;
      board_.restart_as_drive();
      return Result::kOk;
  }
  return Result::kBadArgument;
}

void Head::change_settings(const link::Settings& wanted) {
  settings_.light = in_range(wanted.light, 0.0F, 1.0F, settings_.light);
  settings_.screen = in_range(wanted.screen, 0.05F, 1.0F, settings_.screen);
  settings_.liveliness = in_range(wanted.liveliness, 0.0F, 1.0F, settings_.liveliness);
  settings_.touch = in_range(wanted.touch, 0.0F, 1.0F, settings_.touch);
  settings_.ear = in_range(wanted.ear, 0.0F, 1.0F, settings_.ear);
  settings_.sleep_after = in_range(wanted.sleep_after, 0.0F, 10000.0F, settings_.sleep_after);
  for (std::size_t i = 0; i < 2; ++i) {
    if (wanted.eye_turn[i] < 4) settings_.eye_turn[i] = wanted.eye_turn[i];
  }
  life_.set_liveliness(settings_.liveliness);
  life_.set_sleep_after(settings_.sleep_after);
  changed_ = true;
}

void Head::report() {
  for (link::EventNote note; notes_.peek(note);) {
    if (!send(note)) break;
    notes_.drop();
  }
  if (steps_ % 20 == 7) {
    const std::size_t i = steps_ / 20 % kJoints;
    const ServoState& s = joints_.servos().state(i);
    link::Servo servo{};
    servo.joint = static_cast<uint8_t>(i);
    servo.id = kJoint[i].servo;
    servo.model = s.there ? s.model : uint16_t{0};
    servo.firmware = s.firmware;
    servo.error = s.error;
    servo.volts = s.volts;
    servo.temperature_limit = kModels[kJoint[i].model].hot;
    servo.middle = joints_.middle(i);
    servo.travel = joints_.travel(i);
    servo.replies_missed = s.missed;
    send(servo);
  }
  if (steps_ % 2 != 0) return;
  link::Status status{};
  status.state = static_cast<uint8_t>(state_);
  status.place = static_cast<uint8_t>(place_);
  status.mood = static_cast<uint8_t>(life_.mood());
  status.servo_power = rail_ ? 1 : 0;
  status.faults = faults_;
  status.fault_joint = fault_joint_;
  status.warnings = warnings_;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const ServoState& s = joints_.servos().state(i);
    status.position[i] = joints_.angles()[i];
    status.target[i] = joints_.motion().target(i);
    status.load[i] = s.load * joints_.servos().force(i);
    status.temperature[i] = s.temperature;
    uint8_t flags = 0;
    if (s.there) flags |= link::joint_flag::kOnline;
    if (joints_.felt(i)) flags |= link::joint_flag::kStopKnown;
    if (s.torque) flags |= link::joint_flag::kDriven;
    if (joints_.yielding(i)) flags |= link::joint_flag::kYielding;
    if (joints_.motion().out_of_range(i)) flags |= link::joint_flag::kAtLimit;
    status.joint[i] = flags;
  }
  status.servo_12v = felt_.servo_12v;
  status.servo_5v = felt_.servo_5v;
  status.gaze_side = gaze_side_;
  status.gaze_up = gaze_up_;
  status.pupil = show_.eyes[0].pupil;
  for (std::size_t side = 0; side < 2; ++side) {
    const std::size_t i = at(side == 0 ? Joint::kLeftLid : Joint::kRightLid);
    status.lid_closed[side] =
        limit((joints_.angles()[i] - kJoint[i].low) / (kJoint[i].high - kJoint[i].low), 0.0F, 1.0F);
  }
  status.noise = felt_.feelings.noise;
  std::copy(felt_.feelings.touch.begin(), felt_.feelings.touch.end(), status.touch);
  status.pictures = pictures_;
  status.loop_us = loop_us_shown_;
  send(status);
}

}  // namespace head
