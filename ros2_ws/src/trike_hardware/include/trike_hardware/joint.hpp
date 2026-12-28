// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What the controllers want from the joints, turned into what the board gets. No ROS in here.
//
// Three rules keep the leg where a person expects it, whatever the programs above do:
//   1. After the start of the drives every joint holds, until the first controller has been switched on for five
//      seconds. Whoever wants to move one in this time has a program that still sends. Then nobody is heard any more,
//      until the drives start anew.
//   2. A controller that was switched on before the drives is not heard: it may still hold an old command. One that is
//      switched on later gets its joints when it begins where they are, slowly and without force. It gets all of them
//      at once, or none.
//   3. A target never runs faster than `fastest`. A speed and a force on top of it stay small, and with a spring that
//      is softer than usual they do not count: nothing would hold the joint back. A policy that walks needs more and
//      has to ask for it.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "trike/link_messages.hpp"
#include "trike/robot_config.hpp"

namespace trike_hardware {

inline constexpr double kNothing = std::numeric_limits<double>::quiet_NaN();

// The command interfaces of a joint. NaN: nobody commands this value.
struct Wish {
  double position = kNothing;  // rad
  double velocity = kNothing;  // rad/s
  double effort = kNothing;    // N·m, on top of the position and velocity terms
  double kp = kNothing;        // N·m/rad
  double kd = kNothing;        // N·m·s/rad
};

// What counts when nobody says anything else.
struct Usual {
  double kp = 0.0;
  double kd = 0.0;
  double fastest = 0.0;  // rad/s that a target may run. 0: any speed and force, the board has the last word
};

class Joints {
 public:
  static constexpr double kRest = 5.0;    // s. So long every joint holds after the drives have started
  static constexpr double kStirs = 0.01;  // rad. A target further away than that is a motion
  // How a controller has to begin. The board has the same rule for the first command after ARM.
  static constexpr double kNear = 0.15;  // rad between the joint and the first target
  static constexpr double kSlow = trike::config::kBringupSpeed;
  static constexpr double kSoft = trike::config::kBringupTorque;
  // rad/s at which a joint goes to the first target, even if `fastest` allows more later
  static constexpr double kGlide = 1.5;

  explicit Joints(std::size_t count) : joints_(count) {}

  // The drives have just started.
  void begin() {
    std::fill(joints_.begin(), joints_.end(), One{});
    rest_ = kRest;
    greeted_ = stirred_ = false;
  }

  // Somebody has just switched a controller on for this joint.
  void greet(std::size_t joint) {
    One& j = joints_[joint];
    j.door = Door::kKnocks;
    j.old_known = false;
    j.arrived = false;
    j.held = kNothing;
    j.first = kNothing;
    j.low = j.high = j.seen;
    if (rest_ > 0.0) rest_ = kRest;  // time enough for a program that sends only now and then
    greeted_ = true;
  }

  // One cycle of the control loop. `time` is how long the last one took, in s.
  template <typename Out>
  void command(const std::vector<Wish>& wishes, const std::vector<double>& measured, const Usual& usual, double time,
               Out out) {
    let_in(wishes, measured);
    watch(wishes, measured);
    if (greeted_) rest_ = std::max(0.0, rest_ - time);  // it may take a while until somebody can want something
    const bool heard = rest_ <= 0.0 && !stirred_;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      out(i, joints_[i].command(heard, wishes[i], measured[i], usual, time));
    }
  }

  // The drives have started only just now, and every joint holds.
  bool rests() const { return rest_ > 0.0; }
  // Somebody wanted to move this joint meanwhile. Now they hold until the drives start anew.
  bool stirred(std::size_t& joint) const {
    joint = stirred_joint_;
    return stirred_;
  }

  // For a message: how far away a controller wants to begin (rad), and with which joint. 0 if nobody is kept waiting.
  double far(std::size_t& joint) const {
    joint = far_joint_;
    return far_;
  }
  // Somebody commands a joint who was switched on before the drives. He is never heard.
  bool too_early() const { return too_early_; }

 private:
  enum class Door { kClosed, kKnocks, kOpen };

  static double or_else(double value, double other) { return std::isfinite(value) ? value : other; }
  static bool same(double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); }

  struct One {
    Door door = Door::kClosed;
    bool old_known = false;  // `old` is what the interfaces said before the new controller spoke
    Wish old;
    bool arrived = false;      // the target has reached the controller's first position
    double seen = kNothing;    // where the joint was in the last cycle
    double low = kNothing, high = kNothing;  // and between which places since the controller was switched on
    double first = kNothing;   // the first position that the controller has said
    double held = kNothing;    // where it stays while nobody commands a position
    double target = kNothing;  // what the board was told the last time
    double spring = 0.0;       // and how stiff

    // Has the new controller said anything yet? Until then the interfaces hold the last word of the one before.
    bool speaks(const Wish& w) const {
      return !(same(w.position, old.position) && same(w.velocity, old.velocity) && same(w.effort, old.effort) &&
               same(w.kp, old.kp) && same(w.kd, old.kd));
    }
    double away(const Wish& w, double measured) const {
      return std::isnan(w.position) ? 0.0 : std::abs(w.position - or_else(target, measured));
    }
    bool gentle(const Wish& w, double measured) const {  // a value that nobody commands is gentle
      return !(away(w, measured) > kNear) && !(std::abs(w.velocity) > kSlow) && !(std::abs(w.effort) > kSoft);
    }

    // The board stops the robot when a command is not a number. Here that means "stay where you are": the angle at
    // which the last position command ended is kept, however long nobody commands anything.
    trike::link::SlotCommand command(bool heard, const Wish& wish, double measured, const Usual& usual, double time) {
      const bool open = heard && door == Door::kOpen;
      const Wish w = open ? wish : Wish{};
      const double kp = or_else(w.kp, usual.kp), kd = or_else(w.kd, usual.kd);
      double position = w.position, velocity = or_else(w.velocity, 0.0), force = or_else(w.effort, 0.0);
      if (usual.fastest > 0.0) {
        const bool soft = kp < usual.kp;
        velocity = soft ? 0.0 : std::clamp(velocity, -usual.fastest, usual.fastest);
        force = soft ? 0.0 : std::clamp(force, -kSoft, kSoft);
      }
      if (std::isfinite(position)) {
        held = kNothing;
      } else {
        // From one controller to the next the target stays, so that a joint under load does not sag a little each time.
        if (!std::isfinite(held)) held = open ? measured : or_else(target, measured);
        position = held;
        // A speed without a position belongs to somebody who set kp to zero. For everybody else it would be a pull
        // away from the place that we hold.
        if (kp > 0.0) velocity = 0.0;
      }
      trike::link::SlotCommand out{};
      if (!std::isfinite(position)) {  // the drive has never said where it is
        out.mode = static_cast<uint8_t>(trike::link::Mode::kIdle);
        return out;
      }
      double fastest = usual.fastest;
      if (!arrived) fastest = fastest > 0.0 ? std::min(fastest, kGlide) : kGlide;
      if (kp > 0.0 && fastest > 0.0 && std::isfinite(target)) {
        // A spring that gets stiffer begins with the force that it has. The target may be far away from the joint.
        const double here = or_else(measured, target);
        if (kp > spring) target = here + (target - here) * spring / kp;
        const double next = std::clamp(position, target - fastest * time, target + fastest * time);
        if (next == position) arrived = open;
        velocity = next == position ? std::clamp(velocity, -fastest, fastest) : 0.0;  // no kick at the first step
        position = next;
      }
      target = kp > 0.0 ? position : measured;  // without stiffness a joint goes where it wants
      spring = std::max(kp, 0.0);
      out.position = static_cast<float>(position);
      out.velocity = static_cast<float>(velocity);
      out.torque = static_cast<float>(force);
      out.kp = static_cast<float>(kp);
      out.kd = static_cast<float>(kd);
      out.mode = static_cast<uint8_t>(trike::link::Mode::kImpedance);
      return out;
    }
  };

  void let_in(const std::vector<Wish>& wishes, const std::vector<double>& measured) {
    bool gentle = true, speaks = false;
    far_ = 0.0;
    too_early_ = false;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      One& j = joints_[i];
      if (j.door == Door::kClosed) too_early_ |= std::isfinite(wishes[i].position);
      if (j.door != Door::kKnocks) continue;
      if (!j.old_known) {
        j.old = wishes[i];
        j.old_known = true;
      }
      speaks |= j.speaks(wishes[i]);
      gentle &= j.gentle(wishes[i], measured[i]);
      if (j.away(wishes[i], measured[i]) > std::max(far_, kNear)) {
        far_ = j.away(wishes[i], measured[i]);
        far_joint_ = i;
      }
    }
    if (!speaks) far_ = 0.0;
    if (!speaks || !gentle) return;
    for (One& j : joints_) {
      if (j.door == Door::kKnocks) j.door = Door::kOpen;
    }
  }

  // Every joint holds. Does somebody want to move one all the same? A controller that only takes over begins with an
  // angle that the joint has had in the meantime, and stays there. This looks at everybody who was switched on, also at
  // those who are not heard because they begin too far away or too fast.
  void watch(const std::vector<Wish>& wishes, const std::vector<double>& measured) {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      One& j = joints_[i];
      j.seen = measured[i];
      j.low = std::fmin(j.low, j.seen);
      j.high = std::fmax(j.high, j.seen);
      const double wish = wishes[i].position;
      if (rest_ <= 0.0 || stirred_ || j.door == Door::kClosed || !std::isfinite(wish)) continue;
      const bool begins = std::isnan(j.first);
      if (begins && same(wish, j.old.position)) continue;  // perhaps still the word of the controller before
      if (begins) j.first = wish;
      if (wish < (begins ? j.low : j.first) - kStirs || wish > (begins ? j.high : j.first) + kStirs) {
        stirred_ = true;
        stirred_joint_ = i;
      }
    }
  }

  std::vector<One> joints_;
  double rest_ = kRest;  // s that are left
  bool greeted_ = false, stirred_ = false;
  std::size_t stirred_joint_ = 0;
  double far_ = 0.0;
  std::size_t far_joint_ = 0;
  bool too_early_ = false;
};

}  // namespace trike_hardware
