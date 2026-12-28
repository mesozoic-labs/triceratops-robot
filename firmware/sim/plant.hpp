// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What the drives move: a bench setup, or legs that hang from something solid. Joint angles and torques as in
// robot/robot.yaml. Everything is simple on purpose. It has to feel right to the controller, not predict the robot.
#pragma once

#include <array>
#include <cmath>
#include <memory>
#include <vector>

#include "real.hpp"
#include "trike/robot_config.hpp"

namespace sim {

struct Axis {
  double angle = 0.0;  // rad
  double speed = 0.0;
  double inertia = 0.0;   // of the rotor
  double friction = 0.0;  // N·m
  double damping = 0.0;   // N·m·s/rad

  bool pinned = false;   // the zeroing pin is in
  bool by_hand = false;  // a person moves it
  double hand_angle = 0.0;
};

class Plant {
 public:
  virtual ~Plant() = default;

  // One step with the given torques from the drives.
  virtual void step(const std::vector<double>& torques, double step) = 0;

  virtual double load_cell_force() const = 0;  // N. On the leg's stand the cell carries the plate under the foot

  // What the sensor inside a drive sees. A gear may give and have play between it and the output.
  virtual const Axis& at_sensor(std::size_t i) const { return axes[i]; }

  std::vector<Axis> axes;

 protected:
  // Torque from hands, pins and damping.
  double outside(std::size_t i) const;
  // With dry friction.
  void move(std::size_t i, double acceleration, double inertia, double step);
};

enum class Bench {
  kFree,     // the output turns freely
  kDisc,     // a disc of known inertia on it
  kArm,      // a lever on it presses on the load cell
  kBrake,    // it turns against a brake, and the load cell holds the brake
  kCoupled,  // the outputs of both drives face each other, joined by a coupling
};

// The defaults are the motor rig's, from cad/rig.
struct BenchOptions {
  Bench setup = Bench::kFree;
  double disc_inertia = 0.0485;  // kg·m2: steel, 320 mm across, 6 mm thick
  double arm_length = NAN;       // m from the axis to the load cell. NaN: 0.110, or 0.160 for the arm on an X6
  double brake = 0.0;            // N·m it holds with
};

// Both may change while it runs. `warmer`: K of the first motor above 25 degrees C, for the friction of its gear.
std::unique_ptr<Plant> make_bench(const BenchOptions& options, const Real& real, const double& warmer);

// The legs of a profile with three slots per leg, in the order roll, pitch, flexion. A plate under a foot is at
// `plate`, in meters from the chassis origin (the floor: -kGroundBelowOrigin), or absent if that is NaN. The parts of the
// legs weigh what robot/bodies.yaml says.
std::unique_ptr<Plant> make_legs(const std::vector<trike::config::Slot>& slots, const double& plate);

// Where a leg's knee and ankle are, from this file's own geometry.
struct LegPoints {
  std::array<double, 3> knee;
  std::array<double, 3> ankle;
};
LegPoints points_of(const trike::config::LegGeometry& leg, double roll, double pitch, double flexion);

}  // namespace sim
