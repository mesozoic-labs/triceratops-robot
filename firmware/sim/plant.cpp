// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "plant.hpp"

#include <algorithm>
#include <cmath>

#include "leg_bodies.hpp"

namespace sim {
namespace {

constexpr double kGravity = 9.81;
constexpr double kPinStiffness = 4000.0;  // N·m/rad
constexpr double kHandStiffness = 40.0;   // what an arm does: firm, not violent
constexpr double kHandStrength = 15.0;    // N·m
constexpr double kStopStiffness = 600.0;  // of the rubber: about 35 N·m over the 4 degrees from stop_deg to hard_deg
constexpr double kStopDamping = 3.0;
constexpr double kBrakeStiffness = 3000.0;  // N·m/rad, from the output over the cork to the load cell. Estimated
constexpr double kArmDamping = 3.0;
constexpr double kRodStiffness = 40000.0;    // N·m/rad, before the rod ends slide
constexpr double kPlateStiffness = 40000.0;  // N/m
constexpr double kPlateDamping = 200.0;
constexpr double kNewPose = 0.002;  // rad a joint may move before the leg's geometry is worked out again

using Vector = std::array<double, 3>;

Vector operator+(const Vector& a, const Vector& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vector operator-(const Vector& a, const Vector& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vector operator*(double s, const Vector& a) { return {s * a[0], s * a[1], s * a[2]}; }
double dot(const Vector& a, const Vector& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vector cross(const Vector& a, const Vector& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

struct Turn {  // a rotation, as the images of the three axes
  Vector x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
  Vector of(const Vector& v) const { return v[0] * x + v[1] * y + v[2] * z; }
  Vector back(const Vector& v) const { return {dot(v, x), dot(v, y), dot(v, z)}; }
};

Turn about(const Vector& axis, double angle) {
  const double c = std::cos(angle), s = std::sin(angle);
  const auto image = [&](const Vector& v) { return c * v + s * cross(axis, v) + ((1.0 - c) * dot(axis, v)) * axis; };
  return {image({1, 0, 0}), image({0, 1, 0}), image({0, 0, 1})};
}

Turn then(const Turn& outer, const Turn& inner) { return {outer.of(inner.x), outer.of(inner.y), outer.of(inner.z)}; }

// One leg in some pose.
struct Chain {
  std::array<Vector, 3> axis;   // of roll, pitch and flexion, along positive motion
  std::array<Vector, 3> joint;  // a point on each
  Vector ankle;
  Turn yoke, upper, lower;
};

Chain chain(const trike::config::LegGeometry& leg, double roll, double pitch, double flexion) {
  Chain c;
  const Vector hip{leg.hip[0], leg.hip[1], leg.hip[2]};
  const Vector roll_axis{leg.roll_axis, 0, 0};
  c.yoke = about(roll_axis, roll);
  const Vector pitch_axis = leg.pitch_axis * c.yoke.y;
  c.upper = then(about(pitch_axis, pitch), c.yoke);
  const Vector flexion_axis = leg.flexion_axis * c.yoke.y;
  c.lower = then(about(flexion_axis, flexion), c.upper);
  const Vector side = hip + c.yoke.of({0, leg.side * leg.plane_offset, 0});
  const Vector knee = side + c.upper.of({leg.knee[0], 0, leg.knee[1]});
  c.axis = {roll_axis, pitch_axis, flexion_axis};
  c.joint = {hip, side, knee};
  c.ankle = knee + c.lower.of({leg.ankle[0], 0, leg.ankle[1]});
  return c;
}

class BenchPlant final : public Plant {
 public:
  BenchPlant(const BenchOptions& options, const Real& real, const double& warmer)
      : o_(options), real_(real), warmer_(warmer) {
    axes.resize(2);
  }

  void step(const std::vector<double>& torques, double step) override {
    const std::array<double, 2> t{torques[0] + outside(0), torques[1] + outside(1)};
    if (o_.setup == Bench::kCoupled) {
      // Face to face, so one turns the other way round. The coupling is stiff.
      const double both = axes[0].inertia + axes[1].inertia;
      const double friction = axes[0].friction;
      axes[0].friction += axes[1].friction;
      move(0, (t[0] - t[1]) / both, both, step);
      axes[0].friction = friction;
      axes[1].angle = -axes[0].angle;
      axes[1].speed = -axes[0].speed;
      return;
    }
    first(t[0], step);
    move(1, t[1] / axes[1].inertia, axes[1].inertia, step);
  }

  double load_cell_force() const override { return force_; }
  const Axis& at_sensor(std::size_t i) const override {
    return i == 0 && real_.encoder > 0.5 && geared() ? output_ : axes[i];
  }

 private:
  bool geared() const { return real_.gear > 0.0 && (o_.setup == Bench::kArm || o_.setup == Bench::kDisc); }

  // The motor under test: its rotor, its gear, and what sits on the output.
  void first(double motor, double step) {
    Axis& rotor = axes[0];
    double more = real_.face_plate;  // kg·m2 behind the gear
    if (o_.setup == Bench::kDisc) more += o_.disc_inertia;
    if (o_.setup == Bench::kArm) more += real_.arm_inertia;
    if (!geared()) {
      const double held = against(rotor, step);
      rub(motor - held, rotor.inertia + more, held, step);
      output_ = rotor;
      return;
    }
    const double held = against(output_, step);
    const double twist = rotor.angle - output_.angle, gap = 0.5 * real_.play;
    const double spring = std::fabs(twist) <= gap ? 0.0 : real_.gear * (twist - std::copysign(gap, twist));
    // Some damping while the teeth touch: a twentieth of what would stop the swing at once
    const double damping = spring == 0.0 ? 0.0 : 0.1 * std::sqrt(real_.gear * std::min(rotor.inertia, more));
    const double through = spring + damping * (rotor.speed - output_.speed);
    rub(motor - through, rotor.inertia, through, step);
    output_.speed += (through - held) / more * step;
    output_.angle += output_.speed * step;
  }

  // The torque with which the outside world holds against the output.
  double against(const Axis& output, double step) {
    if (o_.setup == Bench::kDisc) return real_.disc_off * std::cos(output.angle);
    if (o_.setup == Bench::kArm) {
      const double press =
          real_.arm_stiffness * (output.angle - real_.rod_out / o_.arm_length) + kArmDamping * output.speed;
      const double most = real_.rod * std::fabs(press);  // what rubs in the rod ends does not reach the load cell
      rod_ = std::clamp(rod_ + kRodStiffness * output.speed * step, -most, most);
      force_ = press / o_.arm_length;
      return press + rod_ + real_.arm_weight;
    }
    if (o_.setup == Bench::kBrake) {  // the output drags the brake along until it slips
      const double most = o_.brake / kBrakeStiffness;
      dragged_ = std::clamp(dragged_ + output.speed * step, -most, most);
      const double held = std::clamp(kBrakeStiffness * dragged_ + kArmDamping * output.speed, -o_.brake, o_.brake);
      force_ = held / o_.arm_length;
      return held;
    }
    force_ = 0.0;
    return 0.0;
  }

  // The first axis moves like the others, but its friction is that of a real gear: larger until it moves, larger one
  // way, larger under load, smaller when it is warm.
  void rub(double torque, double inertia, double through, double step) {
    Axis& a = axes[0];
    const double plain = a.friction;
    a.friction += real_.friction_load * std::fabs(through);
    a.friction *= std::max(0.1, 1.0 - real_.friction_warm * warmer_);
    if (a.speed == 0.0) a.friction *= real_.friction_static;
    if (a.speed + torque / inertia * step < 0.0) a.friction *= real_.friction_minus;
    move(0, torque / inertia, inertia, step);
    a.friction = plain;
  }

  const BenchOptions& o_;
  const Real& real_;
  const double& warmer_;
  Axis output_;
  double force_ = 0.0;
  double rod_ = 0.0;      // N·m
  double dragged_ = 0.0;  // rad
};

class LegPlant final : public Plant {
 public:
  LegPlant(const std::vector<trike::config::Slot>& slots, const double& plate) : slots_(slots), plate_(plate) {
    axes.resize(slots.size());
    poses_.resize(slots.size() / 3);
  }

  void step(const std::vector<double>& torques, double step) override {
    on_plate_ = 0.0;
    for (std::size_t first = 0; first + 2 < slots_.size(); first += 3) step_leg(first, torques, step);
  }

  double load_cell_force() const override { return on_plate_; }

 private:
  struct Pose {  // what follows from the angles of one leg
    std::array<double, 3> angles{NAN, NAN, NAN};
    double mass[3][3] = {};  // without the drives
    double weight[3] = {};   // torque of gravity
    double sole = 0.0;       // height of the lowest point
    double rise[3] = {};     // of the sole with each joint, m/rad
  };

  // Mass matrix and gravity from the way each body's center moves with each joint. Terms with the square of the speed
  // are left out: at these speeds they are small. The foot turns with the lower link here, as if it had no ankle.
  Pose pose_of(std::size_t first) const {
    const std::size_t which = static_cast<std::size_t>(slots_[first].leg);
    const trike::config::LegGeometry& leg = trike::config::kLegs[which];
    const LegBodies& bodies = kLegBodies[which];
    Pose p;
    p.angles = {axes[first].angle, axes[first + 1].angle, axes[first + 2].angle};
    const Chain c = chain(leg, p.angles[0], p.angles[1], p.angles[2]);
    add_body(c, bodies.yoke, c.yoke, c.joint[0], 1, p);
    add_body(c, bodies.upper, c.upper, c.joint[1], 2, p);
    add_body(c, bodies.lower, c.lower, c.joint[2], 3, p);
    add_body(c, bodies.foot, c.lower, c.ankle, 3, p);
    p.sole = c.ankle[2] - trike::config::kGroundBelowAnkle;
    for (std::size_t j = 0; j < 3; ++j) p.rise[j] = cross(c.axis[j], c.ankle - c.joint[j])[2];
    return p;
  }

  void step_leg(std::size_t first, const std::vector<double>& torques, double step) {
    Pose& p = poses_[first / 3];
    double moved[3];
    bool same = true;
    for (std::size_t j = 0; j < 3; ++j) {
      moved[j] = axes[first + j].angle - p.angles[j];
      same = same && std::fabs(moved[j]) < kNewPose;  // false for the NaN it starts with
    }
    if (!same) {
      p = pose_of(first);
      std::fill(std::begin(moved), std::end(moved), 0.0);
    }

    double torque[3];
    for (std::size_t j = 0; j < 3; ++j) {
      const double weight = axes[first + j].by_hand ? 0.0 : p.weight[j];  // whoever moves a leg also carries it
      torque[j] = torques[first + j] + outside(first + j) + stop(first + j) + weight;
    }
    if (!std::isnan(plate_)) {
      double depth = plate_ - p.sole;
      double speed = 0.0;
      for (std::size_t j = 0; j < 3; ++j) {
        depth -= p.rise[j] * moved[j];
        speed += p.rise[j] * axes[first + j].speed;
      }
      const double force = depth > 0.0 ? std::max(kPlateStiffness * depth - kPlateDamping * speed, 0.0) : 0.0;
      for (std::size_t j = 0; j < 3; ++j) torque[j] += p.rise[j] * force;
      on_plate_ += force;
    }

    double mass[3][3];
    double plain[3];  // the diagonal, before the matrix is taken apart
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) mass[i][j] = p.mass[i][j] + (i == j ? axes[first + i].inertia : 0.0);
      plain[i] = mass[i][i];
    }
    for (std::size_t i = 0; i < 3; ++i) {  // Gauss
      for (std::size_t k = i + 1; k < 3; ++k) {
        const double f = mass[k][i] / mass[i][i];
        for (std::size_t j = i; j < 3; ++j) mass[k][j] -= f * mass[i][j];
        torque[k] -= f * torque[i];
      }
    }
    double acceleration[3];
    for (std::size_t i = 3; i-- > 0;) {
      double rest = torque[i];
      for (std::size_t j = i + 1; j < 3; ++j) rest -= mass[i][j] * acceleration[j];
      acceleration[i] = rest / mass[i][i];
    }
    for (std::size_t j = 0; j < 3; ++j) move(first + j, acceleration[j], plain[j], step);
  }

  // A body that hangs at `start` and moves with the first `joints` joints.
  static void add_body(const Chain& c, const Body& b, const Turn& turn, const Vector& start, std::size_t joints,
                       Pose& p) {
    const Vector center = start + turn.of({b.center[0], b.center[1], b.center[2]});
    const double(&i)[6] = b.inertia;
    std::array<Vector, 3> way{};   // of its center with each joint
    std::array<Vector, 3> axis{};  // as the body sees it
    std::array<Vector, 3> spin{};  // angular momentum about its own center
    for (std::size_t j = 0; j < joints; ++j) {
      way[j] = cross(c.axis[j], center - c.joint[j]);
      const Vector a = axis[j] = turn.back(c.axis[j]);
      spin[j] = {i[0] * a[0] + i[3] * a[1] + i[4] * a[2], i[3] * a[0] + i[1] * a[1] + i[5] * a[2],
                 i[4] * a[0] + i[5] * a[1] + i[2] * a[2]};
      p.weight[j] -= b.mass * kGravity * way[j][2];
    }
    for (std::size_t j = 0; j < joints; ++j) {
      for (std::size_t k = 0; k < joints; ++k) p.mass[j][k] += b.mass * dot(way[j], way[k]) + dot(axis[j], spin[k]);
    }
  }

  double stop(std::size_t i) const {
    const trike::config::Range& r = slots_[i].stop;
    const double past = std::max(axes[i].angle - r.high, 0.0) + std::min(axes[i].angle - r.low, 0.0);
    return past == 0.0 ? 0.0 : -kStopStiffness * past - kStopDamping * axes[i].speed;
  }

  std::vector<trike::config::Slot> slots_;
  std::vector<Pose> poses_;
  const double& plate_;
  double on_plate_ = 0.0;  // N
};

}  // namespace

double Plant::outside(std::size_t i) const {
  const Axis& a = axes[i];
  double torque = -a.damping * a.speed;
  if (a.pinned) torque -= kPinStiffness * a.angle + 10.0 * a.speed;
  if (a.by_hand) {
    torque += std::clamp(kHandStiffness * (a.hand_angle - a.angle) - 3.0 * a.speed, -kHandStrength, kHandStrength);
  }
  return torque;
}

void Plant::move(std::size_t i, double acceleration, double inertia, double step) {
  Axis& a = axes[i];
  // Dry friction takes speed away, but never more than there is.
  const double speed = a.speed + acceleration * step;
  const double brake = a.friction / inertia * step;
  a.speed = std::fabs(speed) <= brake ? 0.0 : speed - std::copysign(brake, speed);
  a.angle += a.speed * step;
}

std::unique_ptr<Plant> make_bench(const BenchOptions& options, const Real& real, const double& warmer) {
  return std::make_unique<BenchPlant>(options, real, warmer);
}

std::unique_ptr<Plant> make_legs(const std::vector<trike::config::Slot>& slots, const double& plate) {
  return std::make_unique<LegPlant>(slots, plate);
}

LegPoints points_of(const trike::config::LegGeometry& leg, double roll, double pitch, double flexion) {
  const Chain c = chain(leg, roll, pitch, flexion);
  return {c.joint[2], c.ankle};
}

}  // namespace sim
