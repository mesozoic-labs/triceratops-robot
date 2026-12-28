// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// What a real motor on a real rig has and the plain simulation has not: play in the gear, friction that sticks, copper
// that resists more when it is hot, a load cell that creeps. Nobody has measured any of it yet. So all of it is off until
// somebody sets it: with the command `set KEY VALUE`, or from the start with `virtual_board --set KEY=VALUE`.
#pragma once

#include <cmath>
#include <string>

namespace sim {

struct Real {
  // The motor. NaN: as the seed has drawn it
  double kt = NAN;
  double kt_warm = 0.0;
  double saturation = 0.0;
  double current_noise = 0.0;
  double current_offset = 0.0;
  double inertia = NAN;
  double friction = NAN;
  double friction_static = 1.0;
  double friction_minus = 1.0;
  double friction_load = 0.0;
  double friction_warm = 0.0;
  double damping = NAN;
  double delay = NAN;
  double jitter = 0.0;
  double slow = 0.0003;
  double own_idea = 1.0;
  double holds = 0.0;
  double rotor_only = 0.0;
  // Its gear
  double gear = 0.0;
  double play = 0.0;
  double encoder = 0.0;
  // Heat
  double copper = 0.0;
  double loss = 1.0;
  double inside = 1.0;
  double outside = 1.0;
  double winding_heat = 1.0;
  double case_heat = 1.0;
  double side_heat = 0.0;
  double side_in = 1.0;
  double side_out = 1.0;
  double sensor = 0.0;
  double sensor_share = 1.0;
  double sensor_moves = 1.0;
  double air = 25.0;
  double air_rate = 0.0;
  double plate = 0.5;
  double thermistor_off = 0.0;
  // The motor rig: what sits on the face plate, and the load cell
  double face_plate = 0.0;
  double arm_inertia = 0.01;
  double arm_stiffness = 3000.0;
  double arm_weight = 0.0;
  double rod = 0.0;
  double rod_out = 0.0;
  double cell_scale = 1.0;
  double cell_zero = 0.0;
  double cell_drift = 0.0;
  double cell_creep = 0.0;
  double cell_noise = 2e-5;
  double cable = 0.0;
  double hanging = 0.0;
  double disc_off = 0.0;
  // Its supply
  double clamp = 1.0;
  double capacitor = 0.00083;

  double* find(const std::string& key);  // nullptr if there is no such thing
  static std::string help();             // one line for each: what it is, its unit, and what it is without `set`
};

}  // namespace sim
