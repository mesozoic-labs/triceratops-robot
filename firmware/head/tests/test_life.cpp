// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Idle life: does it look alive, and does it stay within what is allowed?
#include <set>

#include "bench.hpp"

using namespace head;
using namespace head::sim;
using link::Mood;
using link::State;

namespace {

struct Blinks {
  bool shut = false;
  float last = 0.0F;
  std::vector<float> gaps;
  void look(float closed, float time) {
    if (!shut && closed > 0.8F) {
      if (last > 0.0F) gaps.push_back(time - last);
      last = time;
    }
    shut = closed > (shut ? 0.5F : 0.8F);
  }
};

}  // namespace

TEST_SUITE("life") {
  TEST_CASE("every number to begin with gives another life, from the first moment on") {
    float lowest = 1.0F, highest = 0.0F, sum = 0.0F;
    for (uint32_t seed = 1; seed <= 100; ++seed) {
      const float first = Chance(seed).share();
      lowest = std::min(lowest, first);
      highest = std::max(highest, first);
      sum += first;
    }
    CHECK(lowest < 0.05F);
    CHECK(highest > 0.95F);
    CHECK(sum == doctest::Approx(50.0F).epsilon(0.2F));
  }

  TEST_CASE("after two weeks without a pause it still sways") {
    Life life;
    life.set_sleep_after(0.0F);
    life.set_mood(Mood::kSurprised, 1.0F, 0.0F);  // no glances in this mood
    const Feelings nothing{};
    const Angles actual{};
    for (int i = 0; i < 14 * 24 * 3600; ++i) life.step(nothing, actual, 1.0F);
    std::array<float, 2> lowest{100.0F, 100.0F}, highest{-100.0F, -100.0F};
    for (int i = 0; i < 2000; ++i) {
      life.step(nothing, actual, kPeriod);
      if (i < 1000) continue;  // it has to find back from the large steps
      for (std::size_t k = 0; k < 2; ++k) {
        const float now = life.wish()[k == 0 ? kYaw : kRoll];
        lowest[k] = std::min(lowest[k], now);
        highest[k] = std::max(highest[k], now);
      }
    }
    CHECK(highest[0] - lowest[0] > 0.8F);
    CHECK(highest[1] - lowest[1] > 0.7F);
  }

  TEST_CASE("ten minutes alone: it blinks unevenly, looks around, breathes, and gets tired") {
    Bench b;
    b.wake_on_stand();
    b.live(3.0F);
    b.worst_down_plus_jaw = b.worst_up_plus_tilt = -100.0F;
    Blinks blinks;
    int glances = 0, steps = 0;
    float direction = 0.0F, eyes = 0.0F, still = 0.0F, longest_still = 0.0F;
    Angles before{};
    std::set<int> places;
    b.live(540.0F, [&] {
      blinks.look(b.share(kLeftLid), b.time());
      const float side = b.head().life().gaze_side() + b.real(kYaw);  // where in the room it looks
      if (std::abs(side - direction) > 5.0F) ++glances, direction = side;
      places.insert(static_cast<int>(std::lround(side / 4.0F)));
      if (++steps % 50 != 0) return;
      bool moves = std::abs(b.head().life().gaze_side() - eyes) > 1.0F;
      eyes = b.head().life().gaze_side();
      for (std::size_t i = 0; i < kJoints; ++i) {
        moves |= std::abs(b.real(i) - before[i]) > 0.1F;
        before[i] = b.real(i);
      }
      still = moves ? 0.0F : still + 0.5F;
      longest_still = std::max(longest_still, still);
    });
    REQUIRE(blinks.gaps.size() > 60);
    CHECK(blinks.gaps.size() < 260);
    std::sort(blinks.gaps.begin(), blinks.gaps.end());
    const std::size_t n = blinks.gaps.size();
    CHECK(blinks.gaps[n * 9 / 10] > 3.0F * blinks.gaps[n / 10]);  // short and long gaps, not a clock
    CHECK(blinks.gaps.back() < 25.0F);
    CHECK(glances > 90);
    CHECK(places.size() > 8);
    CHECK(longest_still <= 3.5F);  // it never stands like a machine that is off
    CHECK(b.worst_down_plus_jaw < kNoseDownPlusJaw);
    CHECK(b.worst_up_plus_tilt < kTwiceNoseUpPlusTilt);
    CHECK(b.head().life().mood() == Mood::kCalm);
    b.live(240.0F);
    CHECK(b.head().life().mood() == Mood::kAsleep);
    CHECK(b.share(kLeftLid) > 0.94F);
    CHECK(b.head().show().screen < 0.05F);  // behind the lids the displays are dark
    b.senses.feelings.noise = 30.0F;        // somebody claps
    b.live(0.2F);
    b.senses.feelings.noise = 0.0F;
    b.live(1.0F);
    float open = 1.0F;  // it may just be blinking
    b.live(0.6F, [&] { open = std::min(open, b.share(kLeftLid)); });
    CHECK(b.head().life().mood() == Mood::kCurious);
    CHECK(open < 0.35F);
    CHECK(b.head().show().screen > 0.9F);
  }

  TEST_CASE("two heads do not blink together") {
    Bench a(1), b(1);
    b.number = {9, 9, 9, 9, 1, 2, 3, 4};
    b.boot();
    a.wake_on_stand();
    b.wake_on_stand();
    std::vector<float> at_a, at_b;
    Blinks blink_a, blink_b;
    a.live(60.0F, [&] { blink_a.look(a.share(kLeftLid), a.time()); });
    b.live(60.0F, [&] { blink_b.look(b.share(kLeftLid), b.time()); });
    CHECK(blink_a.gaps != blink_b.gaps);
  }

  TEST_CASE("a touch: it looks toward the hand, dodges a little, then enjoys it") {
    Bench b;
    b.wake_on_stand();
    b.live(6.0F);
    b.senses.feelings.touch[2] = 0.9F;  // its left cheek
    b.live(0.6F);
    CHECK(b.head().life().gaze_side() + b.real(kYaw) > 10.0F);  // left is positive
    b.live(2.0F);
    CHECK(b.head().life().mood() == Mood::kHappy);
    b.senses.feelings.touch[2] = 0.0F;
    b.live(20.0F);
    CHECK(b.head().life().mood() == Mood::kCalm);
    CHECK(b.told(link::Event::kTouched));
    CHECK(b.told(link::Event::kReleased));
  }

  TEST_CASE("a clap startles it, the fifth in a row does not") {
    for (uint32_t seed = 1; seed < 6; ++seed) {
      CAPTURE(seed);
      Bench b(seed);
      b.wake_on_stand();
      b.live(8.0F);
      const auto claps = [&](int count) {
        int starts = 0;
        for (int i = 0; i < count; ++i) {
          bool surprised = false;
          b.senses.feelings.noise = 25.0F;
          b.live(0.1F);
          b.senses.feelings.noise = 0.0F;
          b.live(0.5F, [&] { surprised |= b.head().life().mood() == Mood::kSurprised; });
          starts += surprised ? 1 : 0;
          b.live(0.9F);
        }
        return starts;
      };
      CHECK(claps(6) == 1);
      b.live(45.0F);
      CHECK(claps(4) == 1);  // it has calmed down. It does not hear a clap while it moves fast, but one of four
    }
  }

  TEST_CASE("it does not hear its own servos") {
    Bench b;
    b.wake_on_stand();
    b.events.clear();
    int startled = 0;
    b.live(120.0F, [&] {  // a servo at full speed is as loud as a clap
      b.senses.feelings.noise = b.servos[kLeftLid].speed > 150.0F || b.servos[kLeftLid].speed < -150.0F ? 30.0F : 0.0F;
      startled += b.head().life().mood() == Mood::kSurprised ? 1 : 0;
    });
    CHECK(startled == 0);
  }

  TEST_CASE("every mood is shown, reached softly, and stays inside the guard") {
    Bench b;
    b.wake_on_stand();
    for (std::size_t m = 0; m < link::kMoodCount; ++m) {
      const MoodConfig& look = kMoods[m];
      CAPTURE(link::name(static_cast<Mood>(m)));
      b.hello();
      link::SetMood wish{};
      wish.mood = static_cast<uint8_t>(m);
      wish.strength = 1.0F;
      b.say(wish);
      b.worst_down_plus_jaw = b.worst_up_plus_tilt = -100.0F;
      b.live(6.0F);
      CHECK(b.worst_down_plus_jaw < kNoseDownPlusJaw + 0.5F);
      CHECK(b.worst_up_plus_tilt < kTwiceNoseUpPlusTilt + 0.5F);
      CHECK(b.status.mood == m);
      const float left = b.real(kLeftBrow), right = b.real(kRightBrow);
      const float one = look.brow_left, other = look.brow_right;
      const bool as_told = std::abs(left - one) < 5.0F && std::abs(right - other) < 5.0F;
      const bool mirrored = std::abs(left - other) < 5.0F && std::abs(right - one) < 5.0F;
      CHECK((as_told || mirrored));
    }
  }

  TEST_CASE("worried and grumpy differ where one sees it: brows, pupils") {
    const MoodConfig& worried = kMoods[static_cast<std::size_t>(Mood::kWorried)];
    const MoodConfig& grumpy = kMoods[static_cast<std::size_t>(Mood::kGrumpy)];
    CHECK(worried.brow_left - grumpy.brow_left > 40.0F);
    CHECK(worried.brow_right - grumpy.brow_right > 40.0F);
    CHECK(worried.pupil - grumpy.pupil > 0.6F);
  }

  TEST_CASE("the lights never take more than their share") {
    MoodConfig look = kMoods[0];
    look.red = look.green = look.blue = 255;
    for (float brightness : {0.1F, 0.7F, 1.0F}) {
      for (float time = 0.0F; time < 10.0F; time += 0.21F) {
        CHECK(milliamps(within_current(paint(look, 1.0F, 1.0F, time), brightness)) <= lights::kMostMilliamps);
      }
    }
    Strip white;
    white.fill({255, 255, 255});
    CHECK(milliamps(within_current(white, 1.0F)) <= lights::kMostMilliamps);
    CHECK(milliamps(within_current(white, 1.0F)) > 0.9F * lights::kMostMilliamps);
  }

  TEST_CASE("the owner can calm it down, and switch ear and touch off") {
    Bench b;
    b.live(0.3F);
    link::Settings calm{};
    calm.light = 0.3F, calm.screen = 0.5F, calm.liveliness = 0.0F, calm.touch = 0.0F, calm.ear = 0.0F;
    calm.sleep_after = 0.0F;
    b.say(calm);
    b.wake_on_stand();
    b.live(4.0F);
    b.senses.feelings.noise = 40.0F;
    b.senses.feelings.touch.fill(1.0F);
    b.live(3.0F);
    CHECK(b.head().life().mood() == Mood::kCalm);
    b.live(1000.0F);
    CHECK(b.head().life().mood() == Mood::kCalm);  // 0 minutes: it never falls asleep
  }
}
