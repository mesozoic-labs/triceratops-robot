// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What the head does when nobody tells it what to do: it breathes, blinks, looks around, answers to touch and noise,
// gets tired and falls asleep. Its wishes go through Motion like those of the computer.
#pragma once

#include <array>
#include <cstdint>

#include "head/config.hpp"
#include "head/link_messages.hpp"
#include "head/motion.hpp"
#include "head/tools.hpp"

namespace head {

struct Rgb {
  uint8_t red = 0, green = 0, blue = 0;
};

// Where one eye looks, in degrees from the middle of its display. ahead: toward the nose.
struct EyeLook {
  float ahead = 0.0F, up = 0.0F;
  float pupil = 0.5F;  // 0 smallest, 1 widest
};

// What the head feels.
struct Feelings {
  std::array<float, kPads> touch{};  // 0 nobody, 1 a firm hand
  float noise = 0.0F;                // dB above the usual level of the room
  bool deaf = false;                 // its own servos are too loud to hear anything else
};

// Eyelids that shut at uneven intervals, now and then twice.
class Blinker {
 public:
  void now(bool twice = false);
  float step(float average, float dt, Chance& chance);  // 0 open, 1 shut

 private:
  float next_ = 1.0F, time_ = 1.0F;  // time_ runs from 0 through one blink
  bool again_ = false;
};

// One breath after the other, no two alike. 0: all air out, 1: full.
class Breath {
 public:
  float step(float period, float dt, Chance& chance);
  float depth() const { return depth_; }

 private:
  float phase_ = 0.0F, stretch_ = 1.0F, depth_ = 1.0F;
};

class Life {
 public:
  explicit Life(uint32_t seed = 1) : chance_(seed) {}

  void stir(uint32_t noise) { chance_.stir(noise); }
  void set_mood(link::Mood mood, float strength, float hold);
  void set_liveliness(float share) { liveliness_ = share; }
  void set_sleep_after(float minutes) { sleep_after_ = minutes; }
  // It has just woken up: a stretch, and a look at whoever stands there.
  void greet();
  // Something happened: it is not tired any more.
  void rouse() { bored_ = 0.0F; }
  // Goes on from where the joints stand, without a jump.
  void start_from(const Angles& actual);

  // One step of `dt` seconds. `actual` is where the joints are.
  void step(const Feelings& feel, const Angles& actual, float dt);

  const Angles& wish() const { return wish_; }
  const std::array<EyeLook, 2>& eyes() const { return eyes_; }  // left, right
  float gaze_side() const { return look_side_; }                // as seen from the head
  float gaze_up() const { return look_up_; }
  float blink() const { return blink_; }                               // 0 open, 1 shut
  float breath() const { return (breath_ - 0.5F) * now_.breath_deg; }  // degrees to lift the nose
  link::Mood mood() const { return shown_; }
  const MoodConfig& look() const { return now_; }  // the mood as it is at this moment, between two moods too
  float glow() const { return now_.glow * (0.6F + 0.8F * breath_); }
  float comfort() const { return comfort_; }
  float screen() const { return screen_; }  // 0 to 1: the eyes grow dark in its sleep

  // Eyes for a gaze that the computer chose.
  static std::array<EyeLook, 2> eyes_for(float side, float up, float ahead, float pupil);

 private:
  void choose_mood(const Feelings& feel, float dt);
  void feel_touch(const Feelings& feel, float dt);
  void hear(const Feelings& feel, float dt);
  void look_around(float dt);

  Chance chance_;
  Blinker blinker_;
  Breath breather_;
  Glide pitch_, yaw_, roll_, jaw_, lids_, brow_left_, brow_right_;
  MoodConfig now_ = kMoods[0];
  link::Mood wanted_ = link::Mood::kCalm, shown_ = link::Mood::kCalm;
  float strength_ = 1.0F, hold_ = 0.0F;
  float liveliness_ = 1.0F, sleep_after_ = settings::kSleepAfter;

  // Attention: a direction in front of the chest, in degrees. The eyes go there first, the head follows.
  float side_ = 0.0F, up_ = 0.0F, next_glance_ = 2.0F, since_glance_ = 0.0F;
  float look_side_ = 0.0F, look_up_ = 0.0F;
  float tilt_ = 1.0F;  // to which side it tilts

  float bored_ = 0.0F, greeting_ = 0.0F;
  float startled_ = 0.0F, curious_ = 0.0F, calmness_ = 1.0F, silence_ = 0.0F;
  float comfort_ = 0.0F, lean_ = 0.0F, touched_ = 0.0F, dodge_ = 0.0F;
  float breath_ = 0.0F, blink_ = 0.0F, screen_ = 1.0F, yawn_ = 0.0F, drift_ = 0.0F;

  Angles wish_{};
  std::array<EyeLook, 2> eyes_{};
};

// Colors along the edge of the frill.
using Strip = std::array<Rgb, kLights>;
// glow: brightness on average. time: seconds, for the slow wave that runs through them.
Strip paint(const MoodConfig& look, float glow, float comfort, float time);
// Dims the strip until all lights together stay below lights::kMostMilliamps, and applies the owner's brightness.
Strip within_current(const Strip& strip, float brightness);
float milliamps(const Strip& strip);

}  // namespace head
