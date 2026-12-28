// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Where a leg's knee and ankle are for given joint angles, and back. Geometry from robot_config.hpp, chassis frame:
// x forward, y left, z up, meters and radians.
#pragma once

#include "trike/robot_config.hpp"

namespace trike {

struct Point {
  float x;
  float y;
  float z;
};

struct LegAngles {
  float roll;
  float pitch;
  float flexion;
};

struct LegPose {
  Point knee;
  Point ankle;
};

LegPose forward(const config::LegGeometry& leg, const LegAngles& angles);

// The joint angles that put the ankle at `ankle`, with the knee bent the way the leg is built. False if it is out of
// reach. The angles are not checked against the joint limits.
bool inverse(const config::LegGeometry& leg, const Point& ankle, LegAngles& angles);

// leg_clash_guard's measure: the distance between two lower legs seen from the side, that is between their lines from
// knee to ankle in the x-z plane. 0 if they cross.
float side_view_distance(const LegPose& one, const LegPose& other);

}  // namespace trike
