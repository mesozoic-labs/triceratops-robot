// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// A front and a hind leg on one side can meet. leg_clash_guard has to keep them apart, whatever the computer wants.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "host.hpp"
#include "trike/kinematics.hpp"

using namespace test;
namespace fault = trike::link::fault;
namespace warning = trike::link::warning;

namespace {

// Seen from the side, the smallest distance of many points on both lower legs of the side where it is smaller.
double leg_distance(sim::World& w) {
  const auto points = [&](std::size_t leg) {
    const auto q = [&](std::size_t k) { return w.plant().axes[3 * leg + k].angle; };
    const sim::LegPoints p = sim::points_of(config::kLegs[leg], q(0), q(1), q(2));
    std::vector<std::array<double, 2>> line;
    for (int i = 0; i <= 30; ++i) {
      const double s = i / 30.0;
      line.push_back({p.knee[0] + s * (p.ankle[0] - p.knee[0]), p.knee[2] + s * (p.ankle[2] - p.knee[2])});
    }
    return line;
  };
  double least = 10.0;
  for (const std::size_t side : {0U, 1U}) {
    REQUIRE(static_cast<std::size_t>(w.slots()[3 * side].leg) == side);  // front left, front right, then the hind legs
    for (const auto& a : points(side)) {
      for (const auto& b : points(side + 2)) least = std::min(least, std::hypot(a[0] - b[0], a[1] - b[1]));
    }
  }
  return least;
}

// Everything on a lower leg stays within 47.3 mm of its line (robot.yaml), so below twice that they touch.
constexpr double kTouching = 2.0 * 0.0473;

}  // namespace

TEST_SUITE("legs") {
  TEST_CASE("front and hind legs cannot be driven into each other") {
    struct Row {
      float kp;
      double period;   // s, between hard steps of all targets
      float velocity;  // rad/s that the computer adds, always toward the other leg
      double seconds;
      unsigned first;  // robot
      unsigned robots;
    };
    double closest = 10.0;
    const Row rows[] = {{300.0F, 0.5, 0.0F, 4.0, 0, fewer(5U)},
                        {500.0F, 0.5, 0.0F, 4.0, 0, fewer(5U)},
                        {500.0F, 0.1, 0.0F, 4.0, 0, fewer(5U)},
                        {300.0F, 0.5, 3.0F, 4.0, 0, fewer(5U)},
                        // In these the stiff springs once pulled the legs together.
                        {500.0F, 0.25, 0.0F, 4.0, 13, fewer(5U)},
                        // In these the guard once held back the leg that made way.
                        {500.0F, 0.5, 0.0F, 6.0, 298, 1},
                        {500.0F, 0.15, 0.0F, 6.0, 229, 1}};
    for (const Row& row : rows) {
      for (unsigned run = row.first; run < row.first + row.robots; ++run) {
        CAPTURE(row.kp);
        CAPTURE(row.period);
        CAPTURE(run);
        std::mt19937 random(1000 + run);
        sim::World w(options("robot", 20 + run));
        Host h(w);
        REQUIRE(h.activate());
        std::array<float, 12> goal{};
        double next = 0.0;
        h.stream = [&](link::Command& c, double t) {
          if (t >= next) {  // all legs somewhere else, front legs backward and hind legs forward more often than not
            next = t + row.period;
            for (std::size_t i = 0; i < 12; ++i) {
              const config::Slot& s = w.slots()[i];
              goal[i] = std::uniform_real_distribution<float>(s.soft.low, s.soft.high)(random);
              if (s.kind == config::Kind::Pitch && random() % 4 != 0) goal[i] = i < 6 ? s.soft.high : s.soft.low;
            }
          }
          for (std::size_t i = 0; i < 12; ++i) {
            c.slots[i] = spring(goal[i], row.kp, 5.0F);
            if (w.slots()[i].kind == config::Kind::Pitch) c.slots[i].velocity = i < 6 ? row.velocity : -row.velocity;
          }
        };
        h.restart_stream();
        bool guarded = false;
        const double end = w.now() + row.seconds;
        while (w.now() < end) {
          h.cycle();
          guarded = guarded || h.has_warning(warning::kLegGuard);
          if (h.status.loop_count % 2 == 0) closest = std::min(closest, leg_distance(w));
        }
        CHECK(h.state() == State::kActive);
        CHECK(h.status.faults == 0);
        CHECK(guarded);
      }
    }
    CHECK(closest > kTouching + 0.008);
    MESSAGE("closest: ", closest * 1000.0, " mm, allowed for targets: ", config::kClashMinDistance * 1000.0F, " mm");
  }

  TEST_CASE("two legs that are told to pass through each other come to rest where the guard says") {
    for (unsigned seed = 1; seed <= fewer(4U); ++seed) {
      CAPTURE(seed);
      sim::World w(options("robot", seed));
      Host h(w);
      REQUIRE(h.activate());
      h.stream = [&](link::Command& c, double t) {
        const float knee = static_cast<float>(-30.0 * kDegree * std::min(t, 1.0));
        const float way = static_cast<float>(36.0 * kDegree * std::clamp(t - 1.0, 0.0, 1.0));
        for (std::size_t i = 0; i < 12; ++i) c.slots[i] = spring(0.0F, 300.0F, 5.0F);
        c.slots[2].position = c.slots[8].position = knee;
        c.slots[1].position = way;
        c.slots[7].position = -way;
        c.slots[1].velocity = t > 1.0 ? 3.0F : 0.0F;  // and go on pushing
        c.slots[7].velocity = -c.slots[1].velocity;
      };
      h.restart_stream();
      h.run(3.0);
      CHECK(h.state() == State::kActive);
      CHECK(h.has_warning(warning::kLegGuard));
      // Their springs give way a little to weight and friction.
      CHECK(leg_distance(w) == about(static_cast<double>(config::kClashMinDistance), 0.04));
    }
  }

  TEST_CASE("legs that somebody presses together: the robot sits down. While it sits that is no fault") {
    for (const int run : {0, 1, 2, 3}) {
      const bool sitting = run % 2 != 0;
      const std::size_t front = run < 2 ? 1 : 4;  // hip pitch of the left or of the right legs
      CAPTURE(sitting);
      CAPTURE(front);
      sim::World w(options("robot", 4));
      Host h(w);
      REQUIRE(h.activate());
      h.stream = [&](link::Command& c, double t) {
        const float knee = static_cast<float>(-30.0 * kDegree * std::min(t, 1.0));
        for (std::size_t i = 0; i < 12; ++i) c.slots[i] = spring(0.0F, i % 6 == front ? 3.0F : 300.0F, 5.0F);
        c.slots[front + 1].position = c.slots[front + 7].position = knee;
      };
      h.restart_stream();
      h.run(1.5);
      REQUIRE(h.state() == State::kActive);
      if (sitting) CHECK(h.request(Action::kSit) == Result::kOk);
      w.command(std::string("hand ") + w.slots()[front].name + " 34");
      w.command(std::string("hand ") + w.slots()[front + 6].name + " -34");
      REQUIRE(h.run_until([&] { return h.state() == (sitting ? State::kOff : State::kFault); }, 2.0));
      CHECK(leg_distance(w) < 0.095);
      CHECK(h.status.faults == (sitting ? 0U : fault::kPositionLimit));
      CHECK(w.outputs().permit == sitting);
      if (!sitting) continue;
      CHECK(h.request(Action::kArm) == Result::kNotReady);  // the hands are still there
      CHECK(h.ack.detail == fault::kPositionLimit);
    }
  }

  TEST_CASE("legs that a torque or a speed throws together are braked before they meet") {
    double closest = 10.0;
    for (unsigned seed = 1; seed <= 12; seed += kSanitized ? 4 : 1) {
      CAPTURE(seed);
      sim::World w(options("robot", seed));
      Host h(w);
      REQUIRE(h.activate());
      const bool by_speed = seed % 3 == 0;
      const float push = by_speed ? 0.4F * static_cast<float>(seed) : 2.0F + static_cast<float>(seed);  // rad/s or N·m
      h.stream = [&](link::Command& c, double t) {  // first the legs get long, or they would pass each other
        const float knee = static_cast<float>(-30.0 * kDegree * std::min(t, 1.0));
        for (std::size_t i = 0; i < 12; ++i) {
          const config::Kind kind = w.slots()[i].kind;
          c.slots[i] = spring(kind == config::Kind::Flexion ? knee : 0.0F, 150.0F, 5.0F);
          if (kind != config::Kind::Pitch || t < 1.0) continue;
          const float toward = i < 6 ? push : -push;
          c.slots[i] = spring(0.0F, 0.0F, by_speed ? 5.0F : 0.0F, by_speed ? 0.0F : toward);
          c.slots[i].velocity = by_speed ? toward : 0.0F;
        }
      };
      h.restart_stream();
      const double end = w.now() + 2.5;
      while (w.now() < end) {
        h.cycle();
        closest = std::min(closest, leg_distance(w));
      }
      CHECK(h.saw(Event::kWarningSet, 6));  // LEG_GUARD
      CHECK(h.state() == State::kActive);
      CHECK(h.status.faults == 0);
    }
    CHECK(closest > kTouching + 0.004);
    MESSAGE("closest: ", closest * 1000.0, " mm");
  }

  // Every joint gets a speed of its own and no stiffness. In these robots the light joints once stopped in time and the
  // heavy roll did not. Sooner or later the weight pushes a joint past its stop, so most runs end with the robot
  // sitting.
  TEST_CASE("legs whose joints get random speeds do not touch") {
    struct Row {
      unsigned run;
      double period;
    };
    double closest = 10.0;
    for (const Row& row : {Row{66, 0.1}, Row{197, 0.1}, Row{25, 0.25}}) {
      CAPTURE(row.run);
      std::mt19937 random(5000 + row.run);
      sim::World w(options("robot", 20 + row.run));
      Host h(w);
      REQUIRE(h.activate());
      std::array<float, 12> speed{};
      double next = 0.0;
      h.stream = [&](link::Command& c, double t) {
        if (t >= next) {
          next = t + row.period;
          for (std::size_t i = 0; i < 12; ++i) {
            const bool pitch = w.slots()[i].kind == config::Kind::Pitch;
            const float toward = pitch ? (i < 6 ? 1.0F : -1.0F) : (random() % 2 != 0 ? 1.0F : -1.0F);
            const float way = random() % 5 != 0 ? toward : -toward;
            speed[i] = way * static_cast<float>(std::uniform_real_distribution<double>(2.0, 9.0)(random));
          }
        }
        for (std::size_t i = 0; i < 12; ++i) {
          c.slots[i] = spring(0.0F, 0.0F, 5.0F);
          c.slots[i].velocity = speed[i];
        }
      };
      h.restart_stream();
      const double end = w.now() + 7.0;
      while (w.now() < end) {
        h.cycle();
        if (h.status.loop_count % 2 == 0) closest = std::min(closest, leg_distance(w));
      }
    }
    CHECK(closest > kTouching);
    MESSAGE("closest: ", closest * 1000.0, " mm");
  }

  TEST_CASE("a leg that is not where its target is counts where it is") {
    sim::World w(options("robot", 4));
    Host h(w);
    REQUIRE(h.activate());
    double closest = 10.0;
    h.stream = [&](link::Command& c, double t) {
      for (std::size_t i = 0; i < 12; ++i) c.slots[i] = spring(0.0F, 150.0F, 5.0F);
      for (const std::size_t i : {2U, 8U}) c.slots[i].position = static_cast<float>(-30.0 * kDegree * std::min(t, 1.0));
      c.slots[1].kp = 10.0F;  // somebody pushes the left front leg back, and it gives way
      c.slots[7].position = static_cast<float>(-36.0 * kDegree * std::clamp(t - 2.0, 0.0, 1.0));
    };
    h.restart_stream();
    h.run(1.0);
    w.command("hand fl_pitch 30");
    h.run(1.0);
    CHECK(w.plant().axes[1].angle > 20.0 * kDegree);
    const double end = w.now() + 2.0;
    while (w.now() < end) {
      h.cycle();
      closest = std::min(closest, leg_distance(w));
    }
    CHECK(h.has_warning(warning::kLegGuard));
    CHECK(h.state() == State::kActive);
    CHECK(closest > kTouching);
    MESSAGE("closest: ", closest * 1000.0, " mm");
  }

  TEST_CASE("legs that rest on their stops are drawn in, also while the guard is at work") {
    sim::World w(options("robot", 3));
    Host h(w);
    REQUIRE(h.power_up());
    w.command("hand fl_pitch -38");  // spread wide. From here the way back to the soft limits brings the legs closer
    w.command("hand rl_pitch 38");
    w.command("hand fl_flexion 38");
    h.run(1.5);
    REQUIRE(h.activate());
    CHECK_FALSE(h.saw(Event::kWarningSet, 6));  // LEG_GUARD
    const auto stiff = h.stream;
    h.stream = [&](link::Command& c, double t) {
      stiff(c, t);
      for (link::SlotCommand& s : c.slots) s.kp = s.kd = 0.0F;
    };
    h.run(1.0);  // limp in ACTIVE: held against the stops, outside the soft limits
    CHECK(w.plant().axes[2].angle > static_cast<double>(w.slots()[2].soft.high));
    h.stream = stiff;
    h.run(0.5);
    CHECK(h.saw(Event::kWarningSet, 6));
    CHECK(h.state() == State::kActive);
    CHECK(h.status.faults == 0);
  }
}
