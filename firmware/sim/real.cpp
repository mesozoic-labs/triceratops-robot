// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "real.hpp"

#include <cstdio>

namespace sim {
namespace {

struct Knob {
  const char* key;
  double Real::*value;
  const char* about;
};

constexpr Knob kKnobs[] = {
    {"kt", &Real::kt, "N m at the output for each ampere that the drive counts"},
    {"kt_warm", &Real::kt_warm, "change of it for each K above 25 (magnets: about -0.001)"},
    {"saturation", &Real::saturation, "share by which an ampere makes less at 21 N m. It grows with the square"},
    {"current_noise", &Real::current_noise, "A, in the current that the drive tells"},
    {"current_offset", &Real::current_offset, "A, the same"},
    {"inertia", &Real::inertia, "kg m2 of the rotor, at the output"},
    {"friction", &Real::friction, "N m of the gear while it moves"},
    {"friction_static", &Real::friction_static, "times that, until it moves"},
    {"friction_minus", &Real::friction_minus, "times that, clockwise"},
    {"friction_load", &Real::friction_load, "N m more for each N m that goes through the gear"},
    {"friction_warm", &Real::friction_warm, "share of it that goes with each K above 25"},
    {"damping", &Real::damping, "N m s/rad"},
    {"delay", &Real::delay, "s from the end of a command to its first torque"},
    {"jitter", &Real::jitter, "s: each command comes later by up to this"},
    {"slow", &Real::slow, "s, time constant of its current"},
    {"own_idea", &Real::own_idea, "N m that its motion mode makes for each N m asked for"},
    {"holds", &Real::holds, "N m/rad: told to let go, it holds its place with this, up to 10 N m"},
    {"rotor_only", &Real::rotor_only,
     "1: after a power cut it knows its rotor's place, and has lost count of the turns"},
    {"gear", &Real::gear, "N m/rad, stiffness of the gear. 0: rigid. For --setup arm and disc"},
    {"play", &Real::play, "rad, the whole play of the gear"},
    {"encoder", &Real::encoder, "1: it reads its angle behind the gear, not at the rotor"},
    {"copper", &Real::copper, "1/K by which the winding resists more when it is warm (0.00393)"},
    {"loss", &Real::loss, "times the heat in the winding"},
    {"inside", &Real::inside, "times the K/W from the winding to the housing"},
    {"outside", &Real::outside, "times the K/W from the housing to the air"},
    {"winding_heat", &Real::winding_heat, "times the J/K of the winding"},
    {"case_heat", &Real::case_heat, "times the J/K of housing and plate"},
    {"side_heat", &Real::side_heat, "J/K of a second mass that warms up behind the housing, such as arm and ring"},
    {"side_in", &Real::side_in, "K/W from the housing to it"},
    {"side_out", &Real::side_out, "K/W from it to the air"},
    {"sensor", &Real::sensor, "K that the motor's own sensor tells too much"},
    {"sensor_share", &Real::sensor_share, "where that sensor sits. 1: in the winding, 0: on the housing"},
    {"sensor_moves", &Real::sensor_moves, "share of the warmth that it follows. 0: it always tells 25 degrees C"},
    {"air", &Real::air, "degrees C of the room"},
    {"air_rate", &Real::air_rate, "K by which the room gets warmer in an hour (--heat-speed counts)"},
    {"plate", &Real::plate, "share of the housing's warmth that the plate has"},
    {"thermistor_off", &Real::thermistor_off, "1 to 4: a wire of this thermistor is broken"},
    {"face_plate", &Real::face_plate, "kg m2 of the face plate with its screws"},
    {"arm_inertia", &Real::arm_inertia, "kg m2 of the lever arm"},
    {"arm_stiffness", &Real::arm_stiffness, "N m/rad of arm, load line and frame"},
    {"arm_weight", &Real::arm_weight, "N m with which the arm presses down by its own weight"},
    {"rod", &Real::rod, "N m that the rod ends hold back for each N m"},
    {"rod_out", &Real::rod_out, "m by which the upper rod end is screwed out"},
    {"cell_scale", &Real::cell_scale, "times: what the load cell says"},
    {"cell_zero", &Real::cell_zero, "mV/V that it says with nothing on it"},
    {"cell_drift", &Real::cell_drift, "mV/V more for each K that the room gets warmer"},
    {"cell_creep", &Real::cell_creep, "share of its load that comes slowly, in 20 minutes (--heat-speed counts)"},
    {"cell_noise", &Real::cell_noise, "mV/V"},
    {"cable", &Real::cable, "N with which its cable pulls at it"},
    {"hanging", &Real::hanging, "N that hang on it, off the rig, to calibrate it"},
    {"disc_off", &Real::disc_off, "N m, the disc's weight times how far it sits off the axis"},
    {"clamp", &Real::clamp, "0: the clamp is dead"},
    {"capacitor", &Real::capacitor, "F on the bus of the motor rig"},
};

}  // namespace

double* Real::find(const std::string& key) {
  for (const Knob& k : kKnobs) {
    if (key == k.key) return &(this->*k.value);
  }
  return nullptr;
}

std::string Real::help() {
  const Real plain;
  std::string text;
  for (const Knob& k : kKnobs) {
    const double usual = plain.*k.value;
    char line[200];
    if (std::isnan(usual)) std::snprintf(line, sizeof line, "%-16s %s. Without it: drawn at random\n", k.key, k.about);
    else std::snprintf(line, sizeof line, "%-16s %s. Without it: %g\n", k.key, k.about, usual);
    text += line;
  }
  return text;
}

}  // namespace sim
