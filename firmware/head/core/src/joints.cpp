// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/joints.hpp"

#include <algorithm>
#include <cmath>

#include "head/tools.hpp"

namespace head {

using link::Event;

void Notes::about(std::size_t joint, Event event, int32_t value, uint32_t detail) {
  link::EventNote note{};
  note.event = static_cast<uint8_t>(event);
  note.joint = static_cast<uint8_t>(joint);
  note.value = value;
  note.detail = detail;
  notes_[(first_ + count_) % notes_.size()] = note;
  if (count_ < notes_.size()) ++count_;
  else first_ = (first_ + 1) % notes_.size();
}

bool Notes::peek(link::EventNote& note) const {
  if (count_ > 0) note = notes_[first_];
  return count_ > 0;
}

void Notes::drop() {
  if (count_ == 0) return;
  first_ = (first_ + 1) % notes_.size();
  --count_;
}

void Joints::forget() {
  servos_.forget();
  phase_ = {};
  known_ = by_memory_ = doubt_ = confirmed_ = second_ = {};
  tries_ = {};
  held_ = thin_ = limp_ = soft_ = shy_ = pause_ = blocked_ = trim_ = missing_ = {};
  again_ = in_vain_ = {};
  slip_ = {};
  failed_ = beyond_ = idle_ = -1;
}

bool Joints::hold(std::size_t joint) {
  if (!servos_.hold(joint, hold_share(joint))) return false;
  phase_[joint] = Phase::kHeld;
  return true;
}

bool Joints::go_by_memory(std::size_t joint) {
  const JointConfig& c = kJoint[joint];
  if (phase_[joint] != Phase::kHeld || !remembered_[joint]) return false;
  const float beyond = std::max(c.stop_low - angle_[joint], angle_[joint] - c.stop_high);
  if (beyond > safety::find::kTrust) {  // there it cannot be
    remembered_[joint] = false;
    slip_[joint] = beyond;  // at least. Its stop will tell
    return false;
  }
  by_memory_[joint] = true;
  confirmed_[joint] = false;
  drive(joint);
  return true;
}

// From now on it follows the wishes, from where it is.
void Joints::drive(std::size_t joint) {
  motion_.set(joint, limit(angle_[joint], kJoint[joint].low, kJoint[joint].high));
  for (Angles& past : recent_) past[joint] = angle_[joint];
  phase_[joint] = Phase::kDriven;
  known_[joint] = true;
}

void Joints::let_go() {
  servos_.let_go();
  phase_ = {};
  known_ = {};
}

void Joints::find_stop(std::size_t joint) {
  finder_[joint].start(joint, servos_.state(joint).angle, kJoint[joint].find_high);
  phase_[joint] = Phase::kFinding;
  known_[joint] = by_memory_[joint] = doubt_[joint] = second_[joint] = false;
  soft_[joint] = held_[joint] = thin_[joint] = limp_[joint] = trim_[joint] = missing_[joint] = 0.0F;
}

void Joints::check_travel(std::size_t joint) {
  finder_[joint].start(joint, servos_.state(joint).angle, !kJoint[joint].find_high);
  phase_[joint] = Phase::kFinding;
  second_[joint] = true;  // its angle stays known, so that the others keep clear of where it really is
  trim_[joint] = missing_[joint] = 0.0F;
}

void Joints::distrust(std::size_t joint) {
  if (phase_[joint] == Phase::kDriven) stand(joint);
}

void Joints::give_up(std::size_t joint) {
  remembered_[joint] = confirmed_[joint] = false;
  pause_[joint] = 0.0F;
  if (phase_[joint] != Phase::kLoose) stand(joint);
}

void Joints::stand(std::size_t joint) {
  phase_[joint] = Phase::kHeld;
  known_[joint] = false;
  servos_.aim(joint, servos_.state(joint).angle);
  servos_.force(joint, hold_share(joint));
}

bool Joints::room_to_find(std::size_t joint) const {
  constexpr std::size_t kPitch = at(Joint::kNeckPitch), kRoll = at(Joint::kNeckRoll), kJaw = at(Joint::kJaw);
  if (joint == kPitch) return known_[kJaw] && angle_[kJaw] < 1.5F;
  if (joint == kRoll) return known_[kPitch] && 2.0F * angle_[kPitch] > kJoint[kRoll].stop_high - kTwiceNoseUpPlusTilt;
  return true;
}

bool Joints::all_felt() const {
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (!felt(i)) return false;
  }
  return true;
}

bool Joints::finding() const {
  return std::any_of(phase_.begin(), phase_.end(), [](Phase p) { return p == Phase::kFinding; });
}

bool Joints::moving_fast() const {
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (std::abs(motion_.speed(i)) > 0.2F * kJoint[i].speed) return true;
    if (std::abs(servos_.state(i).speed) > 0.3F * kJoint[i].speed) return true;
  }
  return false;
}

// One stop alone says where the middle is, both together say it better: parts give way a little at each of them. So far
// is the middle between both from what this stop says. The head remembers the travel, so it has to visit only one.
float Joints::off_middle(std::size_t joint, bool high) const {
  if (travel_[joint] <= 0.0F) return 0.0F;
  const JointConfig& c = kJoint[joint];
  const float to_high = servo_angle(joint, c.stop_high) - servo_angle(joint, c.stop_low);
  const float off = 0.5F * (travel_[joint] - std::abs(to_high));
  return (to_high > 0.0F) == high ? -off : off;
}

// It stands and waits for its turn. If something pushes it, fast or for long, it goes along and then stays there.
void Joints::wait(std::size_t joint, float dt) {
  const ServoState& s = servos_.state(joint);
  held_[joint] = std::abs(s.load) >= safety::pushed::kLoad ? held_[joint] + dt : 0.0F;
  if (std::abs(s.speed) <= safety::pushed::kSpeed && held_[joint] < safety::pushed::kTime) return;
  servos_.aim(joint, s.angle);
  held_[joint] = 0.0F;
}

void Joints::seek(std::size_t joint, float dt) {
  const ServoState& s = servos_.state(joint);
  if (pause_[joint] > 0.0F) {  // after a failure: stand still for a moment, then try again
    wait(joint, dt);
    if ((pause_[joint] -= dt) <= 0.0F) find_stop(joint);
    return;
  }
  StopFinder& finder = finder_[joint];
  const StopFinder::Result result = finder.step(s.angle, s.speed, dt);
  servos_.aim(joint, finder.aim());
  servos_.force(joint, hold_share(joint));
  if (result == StopFinder::Result::kGoing) return;

  const JointConfig& c = kJoint[joint];
  const float whole = std::abs(servo_angle(joint, c.stop_high) - servo_angle(joint, c.stop_low));
  const float per_degree = whole / (c.stop_high - c.stop_low);
  const float middle = finder.middle() + (second_[joint] ? 0.0F : off_middle(joint, finder.high()));
  const float wrong = middle - middle_[joint];
  // A stop at a place where this joint cannot have one: a finger, or the servo of another joint
  const bool possible = c.clutch > 0.0F || std::abs(finder.middle()) < safety::find::kHornOff;
  if (result != StopFinder::Result::kFound || !possible ||
      (second_[joint] && std::abs(wrong) > safety::find::kTravelError * whole + safety::find::kTravelErrorDeg)) {
    remembered_[joint] = confirmed_[joint] = known_[joint] = false;
    servos_.aim(joint, s.angle);
    pause_[joint] = safety::find::kPause * static_cast<float>(1 << tries_[joint]);
    if (++tries_[joint] >= safety::find::kTries) failed_ = static_cast<int>(joint);
    return;
  }
  if (second_[joint]) {
    const bool ahead = finder.high() == (servo_angle(joint, 1.0F) > servo_angle(joint, 0.0F));
    remember(joint, middle_[joint] + 0.5F * wrong, whole + (ahead ? wrong : -wrong));
    confirmed_[joint] = true;
    tries_[joint] = 0;
  } else {
    const auto tenths = static_cast<int32_t>(std::lround(10.0F * wrong / per_degree));
    const bool near = remembered_[joint] && std::abs(wrong) <= safety::find::kTrust * per_degree;
    // It has visited both stops one day, and they were as far apart as the drawing says. If not, a finger may have been
    // at one of them, so it looks again
    const bool same = near && std::abs(travel_[joint] - whole) <= safety::find::kTrust * per_degree;
    slip_[joint] = remembered_[joint] || slip_[joint] > 0.0F ? std::abs(wrong) / per_degree : 0.0F;
    notes_.about(joint, Event::kStopFound, remembered_[joint] ? tenths : 0);
    if (remembered_[joint] && !near) notes_.about(joint, Event::kSlipped, tenths);
    confirmed_[joint] = confirmed_[joint] || same;
    if (confirmed_[joint]) remember(joint, middle, travel_[joint]), tries_[joint] = 0;
    else remember(joint, finder.middle(), 0.0F);  // the visit of the other stop starts from what this one says
  }
  angle_[joint] = joint_angle(joint, s.angle - middle_[joint]);
  drive(joint);
}

// Adds what friction and weight eat. spread: how far the target has moved in the last moments.
void Joints::help(std::size_t joint, float spread, float dt) {
  using namespace safety;
  const JointConfig& c = kJoint[joint];
  const float missing = motion_.target(joint) - angle_[joint], speed = motion_.speed(joint) / c.speed;
  float &more = missing_[joint], &friction = friction_[joint], &weight = weight_[joint];
  if (spread < 0.02F && std::abs(missing) < 0.4F) {  // near enough: leave it in peace
    more = approach(more, 0.0F, trim::kEase * dt);
    trim_[joint] = approach(trim_[joint], more, trim::kEase * dt);
    again_[joint] = 0;
    return;
  }
  const float way = limit(speed / trim::kRound, -1.0F, 1.0F);  // -1 and 1: it moves, between them it turns round
  const float moves = std::abs(way);
  // In a quick motion it is late because it is on its way and has a mass to turn. That teaches nothing about friction
  if (spread < 1.5F && std::abs(motion_.acceleration(joint)) * c.swing < trim::kHurry) {
    const float step = trim::kRate * missing * dt;
    friction = limit(friction + trim::kFriction * way * step, 0.0F, trim::kMost);
    weight = limit(weight + (1.0F - trim::kFriction) * moves * step, -trim::kMost, trim::kMost);
    more = limit(more + (1.0F - moves) * step, -trim::kMost, trim::kMost);
  }
  more = approach(more, 0.0F, moves * trim::kFade * dt);
  if (moves >= 1.0F && std::abs(missing) < 1.0F) {  // nobody is in its way
    usual_friction_[joint] = mix(usual_friction_[joint], friction, follow(dt, 1.0F));
    usual_weight_[joint] = mix(usual_weight_[joint], weight, follow(dt, 1.0F));
  }
  trim_[joint] =
      approach(trim_[joint], limit(weight + way * friction + more, -trim::kMost, trim::kMost), trim::kSlew * dt);
}

// Notices a hand that holds a joint, a blow that may have made its clutch slip, and a joint that is where it cannot be.
void Joints::watch(std::size_t joint, float dt) {
  using namespace safety;
  const JointConfig& c = kJoint[joint];
  const ServoState& s = servos_.state(joint);
  if (angle_[joint] < c.stop_low - 8.0F || angle_[joint] > c.stop_high + 8.0F) {
    if (doubt_[joint] && confirmed_[joint]) beyond_ = static_cast<int>(joint);
    doubt_[joint] = true;
  }
  const float per_degree = std::abs(servo_angle(joint, 1.0F) - servo_angle(joint, 0.0F));
  if (std::abs(s.speed) > kBlow * c.speed * per_degree) doubt_[joint] = true;
  shy_[joint] = std::max(0.0F, shy_[joint] - dt);
  if (std::abs(s.angle - same_number_[joint]) > 1.5F / dxl::kStepsPerDegree) {
    same_number_[joint] = s.angle;
    in_vain_[joint] = 0;
  }
  if (soft_[joint] > 0.0F) {
    soft_[joint] -= dt;
    return;
  }

  float lowest = recent_[0][joint], highest = lowest;
  for (const Angles& past : recent_) {
    lowest = std::min(lowest, past[joint]);
    highest = std::max(highest, past[joint]);
  }
  const float away = std::max(angle_[joint] - highest, lowest - angle_[joint]);
  const float closer = s.speed / (servo_angle(joint, 1.0F) - servo_angle(joint, 0.0F)) *
                       (motion_.target(joint) > angle_[joint] ? 1.0F : -1.0F);
  // What it was told in the last cycle is far from where it is. A healthy servo moves there, or it pushes: the harder,
  // the further it is, up to the force that it has at this moment
  const Model& m = kModels[c.model];
  const float told = servos_.aimed(joint) - s.angle, there = told > 0.0F ? 1.0F : -1.0F;
  const float most = c.force * servos_.force(joint) * c.lag * m.free_speed / m.stall_nm;  // so far takes all of it
  const bool lazy = std::abs(told) >= held::kLag * per_degree &&
                    there * s.load < idle::kLoad * std::min(1.0F, std::abs(told) / most) &&
                    there * s.speed < held::kMoves * c.speed * per_degree;
  limp_[joint] = lazy ? limp_[joint] + dt : 0.0F;
  if (limp_[joint] >= idle::kTime) idle_ = static_cast<int>(joint);
  if (std::abs(s.load) < held::kLoad || away < held::kLag) held_[joint] = 0.0F;
  else if (closer < held::kMoves * c.speed) held_[joint] += dt;
  // What friction eats is added slowly, up to the whole force. A thin thing must not feel that for long either
  if (std::abs(angle_[joint] - stands_at_[joint]) > held::thin::kRoom) {
    stands_at_[joint] = angle_[joint];
    thin_[joint] = 0.0F;
  }
  // Near a stop the goal cannot run so far ahead that the servo gives all it has. There it counts that the goal has
  // arrived at the stop and the joint has not followed
  const float goal = joint_angle(joint, servos_.aimed(joint) - middle_[joint]);
  const bool at_stop = !c.neck && away > held::thin::kRoom && (goal < c.stop_low + 0.1F || goal > c.stop_high - 0.1F);
  const bool all = at_stop || std::abs(s.load) >= held::thin::kLoad;
  thin_[joint] = std::max(0.0F, thin_[joint] + (all ? dt : -2.0F * dt));
  if (held_[joint] >= (c.neck ? held::kTimeNeck : held::kTimeFace) || thin_[joint] >= held::thin::kTime) {
    const bool same = again_[joint] > 0 && std::abs(angle_[joint] - gave_way_at_[joint]) < held::kSame;
    if (!same) again_[joint] = 0;
    soft_[joint] = held::kGiveWay[again_[joint]];
    shy_[joint] = held::kShy + soft_[joint];
    if (again_[joint] + 1U < held::kGiveWay.size()) ++again_[joint];
    gave_way_at_[joint] = angle_[joint];
    // What a hand holds moves a little, and what stands in the way leaves the other way free. If a servo goes neither
    // forward nor back, and tells the same number all the time, it is blind or stuck
    in_vain_[joint] |= s.load > 0.0F ? 1U : 2U;
    if (in_vain_[joint] == 3U) idle_ = static_cast<int>(joint);
    held_[joint] = thin_[joint] = limp_[joint] = trim_[joint] = missing_[joint] = 0.0F;
    friction_[joint] = usual_friction_[joint];
    weight_[joint] = usual_weight_[joint];
    notes_.about(joint, Event::kYielded, static_cast<int32_t>(std::lround(10.0F * angle_[joint])));
    return;
  }
  help(joint, highest - lowest, dt);
}

void Joints::step(const Angles& wish, const Angles& fastest, const Angles& strength, float dt) {
  servos_.exchange();
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (remembered_[i]) angle_[i] = joint_angle(i, servos_.state(i).angle - middle_[i]);
    if (phase_[i] == Phase::kDriven) watch(i, dt);
    else motion_.set(i, limit(angle_[i], kJoint[i].low, kJoint[i].high));
    if (soft_[i] > 0.0F) motion_.set(i, limit(angle_[i], kJoint[i].low, kJoint[i].high));  // goes where it is pushed
  }
  motion_.step(wish, angle_, known_, fastest, dt);
  now_ = (now_ + 1) % recent_.size();
  for (std::size_t i = 0; i < kJoints; ++i) {
    recent_[now_][i] = motion_.target(i);
    if (phase_[i] == Phase::kFinding) seek(i, dt);
    if (phase_[i] == Phase::kHeld) wait(i, dt);
    if (phase_[i] != Phase::kDriven) continue;
    if (soft_[i] > 0.0F) {
      servos_.aim(i, servos_.state(i).angle);
      servos_.force(i, safety::held::kSoft);
      continue;
    }
    const JointConfig& c = kJoint[i];
    // The goal runs ahead by what the servo stays behind: because of its speed, of the mass, of friction
    const float ahead = motion_.target(i) + trim_[i] + motion_.speed(i) * c.lag + motion_.acceleration(i) * c.swing;
    servos_.aim(i, middle_[i] + servo_angle(i, limit(ahead, c.stop_low, c.stop_high)));
    const float speed = motion_.speed(i) * (servo_angle(i, 1.0F) - servo_angle(i, 0.0F));
    const bool stands = std::abs(speed) > 40.0F && servos_.state(i).speed * speed < 0.3F * speed * speed;
    blocked_[i] = stands ? blocked_[i] + dt : 0.0F;
    const float hurry = shy_[i] > 0.0F ? 0.0F : 1.6F * std::abs(motion_.speed(i)) / c.speed + 0.3F;
    const float share = std::max(strength[i], hurry);
    servos_.force(i, share, blocked_[i] < safety::kBlockedAfter ? speed : 0.0F);
  }
}

}  // namespace head
