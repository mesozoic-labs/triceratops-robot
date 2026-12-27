// What the controllers want from the joints, turned into what the board gets. No ROS in here.
//
// Three things keep a joint from jumping, whatever the programs above do:
//   1. After the drives have started, every joint holds. A controller that was switched on before that is not heard:
//      it may still hold an old command.
//   2. A controller that is switched on later gets its joints when it begins where they are, slowly and without force.
//      It gets all of them at once, or none.
//   3. A target never runs faster than `fastest`. A policy that walks needs more and has to ask for it.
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
  double fastest = 0.0;  // rad/s that a target may run. 0: any speed, the board has the last word
};

class Joints {
 public:
  // How a controller has to begin. The board has the same rule for the first command after ARM.
  static constexpr double kNear = 0.15;  // rad between the joint and the first target
  static constexpr double kSlow = trike::config::kBringupSpeed;
  static constexpr double kSoft = trike::config::kBringupTorque;
  // rad/s at which a joint goes to the first target, even if `fastest` allows more later
  static constexpr double kGlide = 1.5;

  explicit Joints(std::size_t count) : joints_(count) {}

  // The drives have just started.
  void begin() { std::fill(joints_.begin(), joints_.end(), One{}); }

  // Somebody has just switched a controller on for this joint.
  void greet(std::size_t joint) {
    One& j = joints_[joint];
    j.door = Door::kKnocks;
    j.old_known = false;
    j.arrived = false;
    j.held = kNothing;
  }

  // One cycle of the control loop. `time` is how long the last one took, in s.
  template <typename Out>
  void command(const std::vector<Wish>& wishes, const std::vector<double>& measured, const Usual& usual, double time,
               Out out) {
    let_in(wishes, measured);
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      out(i, joints_[i].command(wishes[i], measured[i], usual, time));
    }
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
    bool arrived = false;     // the target has reached the controller's first position
    double held = kNothing;   // where it stays while nobody commands a position
    double target = kNothing;  // what the board was told the last time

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
    trike::link::SlotCommand command(const Wish& wish, double measured, const Usual& usual, double time) {
      const bool open = door == Door::kOpen;
      const Wish w = open ? wish : Wish{};
      const double kp = or_else(w.kp, usual.kp), kd = or_else(w.kd, usual.kd);
      double position = w.position, velocity = or_else(w.velocity, 0.0);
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
        const double next = std::clamp(position, target - fastest * time, target + fastest * time);
        if (next == position) arrived = open;
        velocity = next == position ? std::clamp(velocity, -fastest, fastest) : 0.0;  // no kick at the first step
        position = next;
      }
      target = kp > 0.0 ? position : measured;  // without stiffness a joint goes where it wants
      out.position = static_cast<float>(position);
      out.velocity = static_cast<float>(velocity);
      out.torque = static_cast<float>(or_else(w.effort, 0.0));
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

  std::vector<One> joints_;
  double far_ = 0.0;
  std::size_t far_joint_ = 0;
  bool too_early_ = false;
};

}  // namespace trike_hardware
