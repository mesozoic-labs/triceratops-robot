// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "trike/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace trike {
namespace {

constexpr float kPi = 3.14159265358979F;

struct Flat {  // a point in the leg's plane, or in the side view: x forward, z up
  float x;
  float z;
};

// Turns a point about the y axis by the right-hand rule: a positive angle takes z toward x.
Flat turn(const float (&p)[2], float angle) {
  const float c = std::cos(angle);
  const float s = std::sin(angle);
  return {p[0] * c + p[1] * s, p[1] * c - p[0] * s};
}

float wrap(float angle) { return std::remainder(angle, 2.0F * kPi); }

// From the leg's plane to the chassis: the plane lies `out` beside the roll axis and swings about it.
Point place(const config::LegGeometry& leg, Flat p, float cos_roll, float sin_roll) {
  const float out = leg.side * leg.plane_offset;
  return {leg.hip[0] + p.x, leg.hip[1] + out * cos_roll - p.z * sin_roll, leg.hip[2] + out * sin_roll + p.z * cos_roll};
}

float cross(Flat a, Flat b, Flat c) { return (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x); }

float distance_to_line(Flat p, Flat a, Flat b) {
  const Flat along{b.x - a.x, b.z - a.z};
  const float t =
      std::clamp(((p.x - a.x) * along.x + (p.z - a.z) * along.z) / (along.x * along.x + along.z * along.z), 0.0F, 1.0F);
  return std::hypot(p.x - a.x - t * along.x, p.z - a.z - t * along.z);
}

}  // namespace

LegPose forward(const config::LegGeometry& leg, const LegAngles& angles) {
  const float upper = leg.pitch_axis * angles.pitch;
  const float lower = upper + leg.flexion_axis * angles.flexion;
  const Flat knee = turn(leg.knee, upper);
  const Flat shin = turn(leg.ankle, lower);
  const float roll = leg.roll_axis * angles.roll;
  const float c = std::cos(roll);
  const float s = std::sin(roll);
  return {place(leg, knee, c, s), place(leg, {knee.x + shin.x, knee.z + shin.z}, c, s)};
}

bool inverse(const config::LegGeometry& leg, const Point& ankle, LegAngles& angles) {
  const Point d{ankle.x - leg.hip[0], ankle.y - leg.hip[1], ankle.z - leg.hip[2]};
  const float out = leg.side * leg.plane_offset;

  // Seen from the front, the ankle lies `out` beside the roll axis and `down` below it, whatever the roll angle is.
  const float down_squared = d.y * d.y + d.z * d.z - out * out;
  if (!(down_squared > 0.0F)) return false;  // also catches a target that is not a number
  const float z = -std::sqrt(down_squared);
  const float roll = wrap(std::atan2(d.z, d.y) - std::atan2(z, out));

  // In the leg's plane: two links, with the bend between them the same way as at zero.
  const float upper = std::hypot(leg.knee[0], leg.knee[1]);
  const float lower = std::hypot(leg.ankle[0], leg.ankle[1]);
  const float knee_at = std::atan2(leg.knee[1], leg.knee[0]);
  const float bend_at_zero = wrap(std::atan2(leg.ankle[1], leg.ankle[0]) - knee_at);
  const float reach_squared = d.x * d.x + z * z;
  const float cosine = (reach_squared - upper * upper - lower * lower) / (2.0F * upper * lower);
  if (!(std::fabs(cosine) <= 1.0F)) return false;
  const float bend = std::copysign(std::acos(cosine), bend_at_zero);
  const float direction = std::atan2(z, d.x) - std::atan2(lower * std::sin(bend), upper + lower * std::cos(bend));

  angles.roll = leg.roll_axis * roll;
  angles.pitch = leg.pitch_axis * wrap(knee_at - direction);
  angles.flexion = leg.flexion_axis * wrap(bend_at_zero - bend);
  return true;
}

float side_view_distance(const LegPose& one, const LegPose& other) {
  const Flat a{one.knee.x, one.knee.z};
  const Flat b{one.ankle.x, one.ankle.z};
  const Flat c{other.knee.x, other.knee.z};
  const Flat d{other.ankle.x, other.ankle.z};
  if (cross(a, b, c) * cross(a, b, d) < 0.0F && cross(c, d, a) * cross(c, d, b) < 0.0F) return 0.0F;
  return std::min(
      {distance_to_line(a, c, d), distance_to_line(b, c, d), distance_to_line(c, a, b), distance_to_line(d, a, b)});
}

}  // namespace trike
