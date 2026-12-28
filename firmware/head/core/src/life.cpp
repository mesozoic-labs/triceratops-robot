// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/life.hpp"

#include <algorithm>
#include <cmath>

namespace head {
namespace {

using link::Mood;

constexpr float kTurn = 6.2831853F;
constexpr float kDriftEnds = 37865.1F;  // seconds: whole numbers of the waves of 7.3, 5.7 and 9.1 s. See Life::step
constexpr std::size_t kSnout = 0, kBrow = 1, kLeftCheek = 2, kRightCheek = 3;

const MoodConfig& of(Mood mood) { return kMoods[static_cast<std::size_t>(mood)]; }

// Every number of a mood goes its way to the next one. The colors go with them.
void blend(MoodConfig& now, const MoodConfig& to, float share) {
  for (float MoodConfig::*part :
       {&MoodConfig::pitch, &MoodConfig::roll, &MoodConfig::jaw, &MoodConfig::lids, &MoodConfig::brow_left,
        &MoodConfig::brow_right, &MoodConfig::ahead, &MoodConfig::up, &MoodConfig::pupil, &MoodConfig::breath_time,
        &MoodConfig::breath_deg, &MoodConfig::blink, &MoodConfig::glance, &MoodConfig::reach_side,
        &MoodConfig::reach_up, &MoodConfig::pace, &MoodConfig::glow}) {
    now.*part = mix(now.*part, to.*part, share);
  }
  for (uint8_t MoodConfig::*part : {&MoodConfig::red, &MoodConfig::green, &MoodConfig::blue}) {
    const float from = now.*part, goal = to.*part;
    // At least one step, or the last few would never come
    const float next =
        std::abs(goal - from) < 1.0F ? goal : approach(from, goal, std::max(1.0F, std::abs(goal - from) * share));
    now.*part = static_cast<uint8_t>(std::lround(next));
  }
}

// Goes up to 1 between a and b, stays, and is back at 0 at d. For yawns and other single motions.
float swell(float time, float a, float b, float c, float d) {
  return time < b ? ease((time - a) / (b - a)) : 1.0F - ease((time - c) / (d - c));
}

}  // namespace

// --- Blinking and breathing ------------------------------------------------------------------------------------------

void Blinker::now(bool twice) {
  if (time_ >= 1.0F) time_ = 0.0F;
  again_ = twice;
}

float Blinker::step(float average, float dt, Chance& chance) {
  using namespace life::blink;
  if (time_ >= 1.0F) {
    next_ -= dt;
    if (average <= 0.0F) next_ = std::max(next_, 0.5F);
    if (next_ > 0.0F) return 0.0F;
    next_ = std::max(0.6F, chance.wait(average));
    now(chance.happens(kTwice));
  }
  time_ += dt;
  if (time_ < kClose) return ease(time_ / kClose);
  if (time_ < kClose + kShut) return 1.0F;
  const float opening = (time_ - kClose - kShut) / kOpen;
  if (opening < 1.0F) return 1.0F - ease(opening);
  time_ = 1.0F;
  if (again_) next_ = 0.08F, again_ = false;
  return 0.0F;
}

float Breath::step(float period, float dt, Chance& chance) {
  phase_ += dt / std::max(0.5F, period * stretch_);
  if (phase_ >= 1.0F) {
    phase_ -= 1.0F;
    stretch_ = chance.between(0.86F, 1.18F);
    depth_ = chance.happens(0.05F) ? 1.9F : chance.between(0.8F, 1.15F);  // a sigh now and then
  }
  // In for 38 % of the time, out for 47 %, then a pause
  return depth_ * (phase_ < 0.38F ? ease(phase_ / 0.38F) : 1.0F - ease((phase_ - 0.38F) / 0.47F));
}

// --- Life ------------------------------------------------------------------------------------------------------------

void Life::set_mood(Mood mood, float strength, float hold) {
  wanted_ = mood;
  strength_ = limit(strength, 0.0F, 1.0F);
  hold_ = hold;
  if (mood != Mood::kSleepy && mood != Mood::kAsleep) bored_ = 0.0F;
  if (mood == Mood::kCurious) tilt_ = chance_.happens(0.5F) ? 1.0F : -1.0F;
}

void Life::greet() {
  greeting_ = life::kGreet;
  bored_ = 0.0F;
  blinker_.now(true);
}

void Life::start_from(const Angles& actual) {
  pitch_.set(actual[at(Joint::kNeckPitch)]);
  yaw_.set(actual[at(Joint::kNeckYaw)]);
  roll_.set(actual[at(Joint::kNeckRoll)]);
  jaw_.set(actual[at(Joint::kJaw)]);
  const JointConfig& lid = kJoint[at(Joint::kLeftLid)];
  lids_.set((actual[at(Joint::kLeftLid)] - lid.low) / (lid.high - lid.low));
  brow_left_.set(actual[at(Joint::kLeftBrow)]);
  brow_right_.set(actual[at(Joint::kRightBrow)]);
  side_ = up_ = 0.0F;
}

void Life::choose_mood(const Feelings& feel, float dt) {
  if (hold_ > 0.0F && (hold_ -= dt) <= 0.0F) wanted_ = Mood::kCalm, strength_ = 1.0F;
  const bool something =
      std::any_of(feel.touch.begin(), feel.touch.end(), [](float t) { return t > 0.15F; }) || feel.noise > ear::kNoise;
  bored_ = something ? 0.0F : bored_ + dt;

  shown_ = wanted_;
  if (wanted_ == Mood::kCalm) {
    const float tired = sleep_after_ > 0.0F ? bored_ / (60.0F * sleep_after_) : 0.0F;
    if (startled_ > 0.0F) {
      shown_ = Mood::kSurprised;
    } else if (curious_ > 0.0F) {
      shown_ = Mood::kCurious;
    } else if (comfort_ > 0.3F || greeting_ > 0.0F) {
      shown_ = Mood::kHappy;
    } else if (tired > 1.0F) {
      shown_ = Mood::kAsleep;
    } else if (tired > 0.85F) {
      if (yawn_ <= 0.0F && tired < 0.88F) yawn_ = 3.2F;
      shown_ = Mood::kSleepy;
    }
  }
  startled_ = std::max(0.0F, startled_ - dt);
  curious_ = std::max(0.0F, curious_ - dt);
  greeting_ = std::max(0.0F, greeting_ - dt);
  yawn_ = std::max(0.0F, yawn_ - dt);

  MoodConfig goal = of(shown_);
  if (strength_ < 1.0F && shown_ == wanted_) {
    const MoodConfig full = goal;
    goal = of(Mood::kCalm);
    blend(goal, full, strength_);
  }
  // A fright comes at once, sleep comes slowly
  const float time = shown_ == Mood::kSurprised ? 0.05F
                     : shown_ == Mood::kAsleep  ? 2.5F
                                                : 0.35F / std::max(0.3F, goal.pace);
  blend(now_, goal, follow(dt, time));
}

void Life::feel_touch(const Feelings& feel, float dt) {
  float strongest = 0.0F, side = 0.0F;
  for (std::size_t i = 0; i < kPads; ++i) strongest = std::max(strongest, feel.touch[i]);
  side = feel.touch[kLeftCheek] - feel.touch[kRightCheek];
  const bool touched = strongest > 0.25F;
  if (touched && touched_ <= 0.0F) {  // the first moment: it looks who it is
    if (std::abs(side) > 0.2F) side_ = side > 0.0F ? 24.0F : -24.0F;
    if (feel.touch[kSnout] > 0.25F) up_ = 6.0F, side_ *= 0.3F;
    if (feel.touch[kBrow] > 0.25F) up_ = 12.0F;
    since_glance_ = 0.0F;
    next_glance_ = 1.6F;
    dodge_ = shown_ == Mood::kAsleep ? 0.4F : 1.0F;
    blinker_.now();
  }
  touched_ = touched ? touched_ + dt : 0.0F;
  // Being stroked is pleasant after a moment, and stays so for a while
  comfort_ = mix(comfort_, touched_ > 0.25F ? 1.0F : 0.0F, follow(dt, touched_ > 0.25F ? 0.8F : 2.5F));
  lean_ = mix(lean_, touched_ > 0.25F ? limit(side, -1.0F, 1.0F) : 0.0F, follow(dt, 0.5F));
  dodge_ = std::max(0.0F, dodge_ - dt / 0.35F);
}

void Life::hear(const Feelings& feel, float dt) {
  // After a fright the next noise frightens less, until it has heard nothing for a while. Claps in a row are no silence
  const bool noise = feel.noise >= ear::kNoise;
  if (noise) silence_ = 0.0F;
  else if (!feel.deaf) silence_ += dt;
  if (silence_ > life::startle::kPause && !feel.deaf)
    calmness_ = std::min(1.0F, calmness_ + dt / life::startle::kQuiet);
  if (!noise || startled_ > 0.0F) return;
  const bool asleep = now_.lids > 0.8F;
  if (calmness_ > 0.7F && !asleep) {
    startled_ = life::startle::kHold;
    curious_ = startled_ + chance_.between(2.0F, 4.5F);
    blinker_.now();
  } else if (asleep) {
    curious_ = chance_.between(3.0F, 5.0F);
  }
  if (calmness_ > 0.35F) {
    side_ = chance_.happens(0.5F) ? chance_.between(14.0F, 28.0F) : -chance_.between(14.0F, 28.0F);
    up_ = chance_.between(-2.0F, 8.0F);
    tilt_ = side_ > 0.0F ? 1.0F : -1.0F;
    since_glance_ = 0.0F;
    next_glance_ = chance_.between(1.0F, 2.0F);
  }
  calmness_ = std::max(0.0F, calmness_ - 0.6F);
}

void Life::look_around(float dt) {
  since_glance_ += dt;
  next_glance_ -= dt * (0.25F + 0.75F * liveliness_);
  if (now_.glance > 0.0F && next_glance_ <= 0.0F && greeting_ <= 0.0F) {
    const float side_before = side_, up_before = up_;
    // Mostly not far, now and then back to the middle, sometimes all the way. But always somewhere else
    for (int attempt = 0; attempt < 4; ++attempt) {
      const bool home = chance_.happens(0.25F);
      side_ = home ? 0.0F : limit(1.35F * now_.reach_side * chance_.around_zero(), -now_.reach_side, now_.reach_side);
      up_ = home ? 0.0F : now_.reach_up * chance_.around_zero();
      if (std::abs(side_ - side_before) > 0.35F * now_.reach_side) break;
      if (std::abs(up_ - up_before) > 0.9F * now_.reach_up) break;
    }
    since_glance_ = 0.0F;
    next_glance_ = std::max(0.5F, chance_.wait(now_.glance));
    if (std::abs(side_ - side_before) > 15.0F && chance_.happens(0.6F)) blinker_.now();
  }
  if (now_.glance <= 0.0F && shown_ == Mood::kAsleep) side_ = up_ = 0.0F;
}

std::array<EyeLook, 2> Life::eyes_for(float side, float up, float ahead, float pupil) {
  // Both eyes turn the same way round: looking to the left, the left eye turns back and the right one toward the nose
  EyeLook left{limit(ahead - side, -24.0F, 30.0F), limit(up, -18.0F, 20.0F), limit(pupil, 0.0F, 1.0F)};
  EyeLook right = left;
  right.ahead = limit(ahead + side, -24.0F, 30.0F);
  return {left, right};
}

void Life::step(const Feelings& feel, const Angles& actual, float dt) {
  feel_touch(feel, dt);
  hear(feel, dt);
  choose_mood(feel, dt);
  look_around(dt);

  breath_ = breather_.step(now_.breath_time, dt, chance_);
  const bool eyes_open = now_.lids < 0.9F;
  blink_ = blinker_.step(eyes_open ? now_.blink : 0.0F, dt, chance_);

  // The head follows the eyes a moment later and does the larger part of the way. Slow drift keeps it from ever
  // standing dead still.
  drift_ = drift_ < kDriftEnds ? drift_ + dt : 0.0F;
  const float lively = 0.4F + 0.6F * liveliness_;
  const float sway = eyes_open ? lively : 0.0F;
  const float time = limit(0.42F / now_.pace, 0.22F, 2.5F);
  const bool follow_eyes = since_glance_ > life::kEyesFirst;
  const float head_side = follow_eyes ? side_ * life::kHeadShare * lively : yaw_.value();
  const float head_up = up_ * 0.5F;
  const float yaw = yaw_.step(head_side + sway * 0.8F * std::sin(kTurn * drift_ / 7.3F), time, dt);
  const float nod = greeting_ > 0.0F ? life::kGreetPitch : now_.pitch - head_up;
  const float pitch = pitch_.step(nod + 5.0F * comfort_ * (feel.touch[kBrow] > 0.2F ? 1.0F : 0.3F) - 7.0F * dodge_ +
                                      sway * 0.6F * std::sin(kTurn * drift_ / 5.7F + 1.0F),
                                  time, dt);
  const float roll = roll_.step(
      now_.roll * tilt_ - 9.0F * lean_ + sway * 0.7F * std::sin(kTurn * drift_ / 9.1F + 2.0F) - 0.03F * yaw_.speed(),
      time, dt);
  const float yawn = yawn_ > 0.0F ? swell(3.2F - yawn_, 0.2F, 1.2F, 1.9F, 3.0F) : 0.0F;
  const float jaw = jaw_.step(now_.jaw + 20.0F * yawn, std::min(time, 0.3F), dt);
  // An eye that is looked into narrows with pleasure. In a yawn both shut.
  const float shut = std::max({now_.lids, 0.55F * comfort_, 0.95F * yawn});
  const float lids = lids_.step(shut - 0.010F * look_up_, 0.25F, dt);
  const float lift = 0.35F * look_up_ + 6.0F * comfort_ + 10.0F * yawn;
  const float brow_left = brow_left_.step((tilt_ > 0.0F ? now_.brow_left : now_.brow_right) + lift, 0.25F, dt);
  const float brow_right = brow_right_.step((tilt_ > 0.0F ? now_.brow_right : now_.brow_left) + lift, 0.25F, dt);

  wish_[at(Joint::kNeckPitch)] = pitch - breath() - 12.0F * yawn;
  wish_[at(Joint::kNeckYaw)] = yaw;
  wish_[at(Joint::kNeckRoll)] = roll;
  wish_[at(Joint::kJaw)] = jaw;
  const float closed = std::max(limit(lids, 0.0F, 1.0F), blink_);
  for (Joint lid : {Joint::kLeftLid, Joint::kRightLid}) {
    const JointConfig& c = kJoint[at(lid)];
    wish_[at(lid)] = mix(c.low, c.high, closed);
  }
  wish_[at(Joint::kLeftBrow)] = brow_left;
  wish_[at(Joint::kRightBrow)] = brow_right;

  // The eyes keep their direction in the room while the head turns beneath them
  const float turned = limit(actual[at(Joint::kNeckYaw)], -40.0F, 40.0F);
  const float quick = follow(dt, 0.022F);
  look_side_ = mix(look_side_, limit(side_ - turned, -26.0F, 26.0F), quick);
  look_up_ = mix(look_up_, greeting_ > 0.0F ? 9.0F : up_ * 0.6F, quick);
  const float flutter = 0.35F * std::sin(kTurn * drift_ * 0.83F) * std::sin(kTurn * drift_ * 0.31F);
  eyes_ =
      eyes_for(look_side_ + flutter, look_up_ + now_.up, now_.ahead, now_.pupil + 0.12F * comfort_ + 0.03F * flutter);
  screen_ = mix(screen_, closed > 0.93F && !eyes_open ? 0.0F : 1.0F, follow(dt, eyes_open ? 0.15F : 1.5F));
}

// --- Lights ----------------------------------------------------------------------------------------------------------

Strip paint(const MoodConfig& look, float glow, float comfort, float time) {
  Strip strip;
  const float whole = static_cast<float>(kLights - 1);
  for (std::size_t i = 0; i < kLights; ++i) {
    const float place = static_cast<float>(i) / whole;          // 0 lower left, 1 lower right
    const float middle = 1.0F - 2.0F * std::abs(place - 0.5F);  // 1 at the top
    const float wave = 0.5F + 0.5F * std::sin(kTurn * (middle * 0.6F - time / 6.0F));
    const float spark =
        comfort * (0.5F + 0.5F * std::sin(kTurn * (time * 1.7F + 0.37F * static_cast<float>(i * i % 7))));
    const float bright = limit(glow * (0.55F + 0.9F * wave) + 0.25F * spark, 0.0F, 1.0F);
    // The eye sees the root of the light: square it, or the dim end is all the same
    const auto channel = [&](uint8_t c) {
      return static_cast<uint8_t>(std::lround(static_cast<float>(c) * bright * bright));
    };
    strip[i] = {channel(look.red), channel(look.green), channel(look.blue)};
  }
  return strip;
}

float milliamps(const Strip& strip) {
  unsigned sum = 0;
  for (const Rgb& c : strip) sum += static_cast<unsigned>(c.red) + c.green + c.blue;
  return static_cast<float>(sum) * lights::kMilliampsEach / (3.0F * 255.0F);
}

Strip within_current(const Strip& strip, float brightness) {
  Strip out = strip;
  float share = limit(brightness, 0.0F, 1.0F);
  const float wanted = milliamps(strip) * share;
  if (wanted > lights::kMostMilliamps) share *= lights::kMostMilliamps / wanted;
  for (Rgb& c : out) {
    for (uint8_t Rgb::*part : {&Rgb::red, &Rgb::green, &Rgb::blue}) {
      c.*part = static_cast<uint8_t>(static_cast<float>(c.*part) * share);
    }
  }
  return out;
}

}  // namespace head
