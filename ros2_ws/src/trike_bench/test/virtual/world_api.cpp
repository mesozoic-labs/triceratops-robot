// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The simulated world of firmware/sim behind plain C functions, for ctypes. A number that is NaN means "as usual".
#include <algorithm>
#include <cmath>
#include <cstring>
#include <exception>
#include <string>

#include "trike/kinematics.hpp"
#include "world.hpp"

namespace {

void copy(const std::string& text, char* out, std::size_t room) {
  const std::size_t size = std::min(text.size(), room - 1);
  std::memcpy(out, text.data(), size);
  out[size] = '\0';
}

}  // namespace

extern "C" {

struct Setup {
  const char* profile;
  const char* bench;  // free, disc, arm, brake or coupled
  const char* dut;
  const char* load;
  unsigned seed;
  int calibrated;
  int start_by_hand;
  int says_real;  // the board does not say that it is a virtual one
  int missing;    // CAN ID of a drive that is not there, 0 for none
  double heat_speed;
  double arm_length;
  double disc_inertia;
  double brake;
  double plate;
};

sim::World* world_new(const Setup* s, char* problem, std::size_t room) {
  try {
    sim::Options o;
    o.profile = s->profile;
    o.seed = s->seed;
    o.calibrated = s->calibrated != 0;
    o.start_by_hand = s->start_by_hand != 0;
    o.says_real = s->says_real != 0;
    if (s->missing != 0) o.missing.push_back(s->missing);
    o.dut = s->dut;
    o.load = s->load;
    const std::string bench = s->bench;
    o.bench.setup = bench == "free"    ? sim::Bench::kFree
                    : bench == "disc"  ? sim::Bench::kDisc
                    : bench == "arm"   ? sim::Bench::kArm
                    : bench == "brake" ? sim::Bench::kBrake
                                       : sim::Bench::kCoupled;
    if (!std::isnan(s->heat_speed)) o.heat_speed = s->heat_speed;
    if (!std::isnan(s->arm_length)) o.bench.arm_length = s->arm_length;
    if (!std::isnan(s->disc_inertia)) o.bench.disc_inertia = s->disc_inertia;
    if (!std::isnan(s->brake)) o.bench.brake = s->brake;
    if (!std::isnan(s->plate)) o.plate = s->plate;
    return new sim::World(o);
  } catch (const std::exception& e) {
    copy(e.what(), problem, room);
    return nullptr;
  }
}

void world_free(sim::World* w) { delete w; }

void world_cycle(sim::World* w) { w->cycle(); }

// A bar in front of the foot, for the stumble test: the ankle of a leg does not get past x (chassis frame, m). The bar
// is hard and the foot does not spring back. Called after every cycle. Only the drives' own inertia counts here.
void world_bar(sim::World* w, double x) {
  auto& axes = w->plant().axes;
  const auto& leg = trike::config::kLegs[static_cast<std::size_t>(w->slots()[0].leg)];
  const auto ankle_x = [&](double pitch, double flexion) {
    return sim::points_of(leg, axes[0].angle, pitch, flexion).ankle[0];
  };
  const double here = ankle_x(axes[1].angle, axes[2].angle);
  if (here <= x) return;
  constexpr double kStep = 1e-6;
  const double way[2] = {(ankle_x(axes[1].angle + kStep, axes[2].angle) - here) / kStep,
                         (ankle_x(axes[1].angle, axes[2].angle + kStep) - here) / kStep};
  const double speed = way[0] * axes[1].speed + way[1] * axes[2].speed;
  const double wanted = -20.0 * (here - x);  // out again, slowly
  if (speed <= wanted) return;
  const double ease[2] = {way[0] / axes[1].inertia, way[1] / axes[2].inertia};
  const double push = (speed - wanted) / (way[0] * ease[0] + way[1] * ease[1]);
  for (std::size_t j = 0; j < 2; ++j) axes[1 + j].speed -= push * ease[j];
}

// The firmware's own kinematics, to compare them with trike_bench/kinematics.py. leg: 0 to 3, as in kLegs.
void leg_forward(int leg, const double* angles, double* ankle) {
  const auto point = trike::forward(trike::config::kLegs[static_cast<std::size_t>(leg)],
                                    {static_cast<float>(angles[0]), static_cast<float>(angles[1]),
                                     static_cast<float>(angles[2])}).ankle;
  ankle[0] = point.x;
  ankle[1] = point.y;
  ankle[2] = point.z;
}

int leg_inverse(int leg, const double* ankle, double* angles) {
  trike::LegAngles found{};
  const bool ok = trike::inverse(trike::config::kLegs[static_cast<std::size_t>(leg)],
                                 {static_cast<float>(ankle[0]), static_cast<float>(ankle[1]),
                                  static_cast<float>(ankle[2])}, found);
  angles[0] = found.roll;
  angles[1] = found.pitch;
  angles[2] = found.flexion;
  return ok ? 1 : 0;
}

double world_now(sim::World* w) { return w->now(); }

int world_usb(sim::World* w) { return w->usb() ? 1 : 0; }

void world_write(sim::World* w, const unsigned char* data, std::size_t size) { w->from_host(data, size); }

std::size_t world_read(sim::World* w, unsigned char* out, std::size_t room) {
  const auto data = w->to_host();
  const std::size_t size = std::min(data.size(), room);
  std::copy_n(data.begin(), size, out);
  return size;
}

void world_command(sim::World* w, const char* line, char* out, std::size_t room) { copy(w->command(line), out, room); }

}  // extern "C"
