// What the controllers want from one joint, turned into what the board gets.
#pragma once

#include <cmath>
#include <limits>

#include "trike/link_messages.hpp"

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

// The board stops the robot when a command is not a number. Here that means "stay where you are": the angle at which
// the last position command ended is kept, however long nobody commands anything.
class Joint {
 public:
  trike::link::SlotCommand command(const Wish& wish, double measured, double kp, double kd) {
    trike::link::SlotCommand out{};
    out.mode = static_cast<uint8_t>(trike::link::Mode::kImpedance);
    double velocity = or_else(wish.velocity, 0.0);
    double position = wish.position;
    if (std::isfinite(position)) {
      held_ = kNothing;
    } else {
      if (!std::isfinite(held_)) held_ = measured;
      position = held_;
      // A speed without a position belongs to somebody who set kp to zero. For everybody else it would be a pull away
      // from the place that we hold.
      if (or_else(wish.kp, kp) > 0.0) velocity = 0.0;
    }
    if (!std::isfinite(position)) {  // the drive has never said where it is
      out.mode = static_cast<uint8_t>(trike::link::Mode::kIdle);
      return out;
    }
    out.position = static_cast<float>(position);
    out.velocity = static_cast<float>(velocity);
    out.torque = static_cast<float>(or_else(wish.effort, 0.0));
    out.kp = static_cast<float>(or_else(wish.kp, kp));
    out.kd = static_cast<float>(or_else(wish.kd, kd));
    return out;
  }

  void forget() { held_ = kNothing; }

 private:
  static double or_else(double value, double other) { return std::isfinite(value) ? value : other; }

  double held_ = kNothing;
};

}  // namespace trike_hardware
