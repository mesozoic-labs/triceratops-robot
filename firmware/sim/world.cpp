// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "world.hpp"

#include <algorithm>
#include <cstdio>
#include <sstream>
#include <stdexcept>

#include "trike/calibration.hpp"

namespace sim {
namespace {

namespace config = trike::config;
namespace flag = trike::link::slot_flag;

constexpr double kDegree = 3.14159265358979323846 / 180.0;
constexpr double kCycle = 1.0 / config::kLoopHz;
constexpr int kSteps = 20;  // of the physics in one cycle

constexpr double kBoardStart = 0.3;    // s from a reset to the first cycle (Teensy core: start-up waits 0.3 s)
constexpr double kChipWatchdog = 1.0;  // s, firmware/teensy
constexpr double kPrecharge = 0.3;     // s from the start button to the closed contactor

// The leg's stop circuit, normal and at its slowest (electrical/stop_circuit.md), s.
struct Box {
  double pump;    // the supervisor board stays awake this long after the last beat
  double relays;  // then the relays and the contactor open
  double delay;   // and on the robot this much later after a stop, so that it can sit down
  double permit;  // on the rig the relay at the permit lets go first. A shorter break changes nothing. Estimated
};
constexpr Box kNormalBox{0.05, 0.01, 1.5, 0.005};
constexpr Box kSlowBox{0.2, 0.03, 1.75, 0.015};

// The 48 V side of electrical/power.md. No current flows back into the supply. The clamp puts its resistor across the
// bus from the moment the bus is this much above the clamp's input until it is almost back. When the contactor opens,
// the input empties by itself, and the clamp pulls the bus down after it.
constexpr double kSupplyVolts = 48.0;
constexpr double kSupplyOhms = 0.1;
constexpr double kClampOn = 2.5;      // V
constexpr double kClampOff = 0.5;     // V
constexpr double kClampNeeds = 10.0;  // V, or it does nothing
constexpr double kClampEmpty = 0.4;   // s, 1000 ohm x 0.4 mF at its input
constexpr double kBrakeOhms = 2.0;
// F, on the bus. The rig has only what is in the clamp (0.8 mF, not measured) and in the drive: Real::capacitor and
// electrical/rig/README.md.
constexpr double kCapacitor = 0.0055;
constexpr double kSamplePeriod = 0.0005;  // s, load cell
constexpr double kCreepTime = 1200.0;     // s until a load cell has got used to most of its load. Estimated
constexpr float kSkin = 33.0F;  // degrees C between two fingers, and the s that a thermistor needs there. Estimated
constexpr double kFingerTime = 8.0;

const config::Profile& profile_named(const std::string& name) {
  for (const config::Profile& p : config::kProfiles) {
    if (name == p.name) return p;
  }
  throw std::invalid_argument("no profile '" + name + "': use bench, leg or robot");
}

}  // namespace

World::World(const Options& options)
    : options_(options),
      random_(options.seed),
      buses_{CanBus{config::kCanBitrate}, CanBus{config::kCanBitrate}, CanBus{config::kCanBitrate}},
      storage_(2 * trike::kStorageHalf, 0xFF) {
  const config::Profile& profile = profile_named(options.profile);
  slots_.assign(profile.slots, profile.slots + profile.count);
  const bool bench = on_rig();
  if (std::isnan(options_.bench.arm_length)) {  // each motor has its own hole in the rig's arm
    options_.bench.arm_length = options_.bench.setup == Bench::kArm && options_.dut == "x6" ? 0.160 : 0.110;
  }
  plant_ = bench ? make_bench(options_.bench, real_, warmer_) : make_legs(slots_, options_.plate);
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    const bool large = bench ? (i == 0 ? options.dut : options.load) == "x6" : is_x6(config::kDrives[slots_[i].drive]);
    Truth truth = random_truth(random_, large);
    if (options.timeout_echo) truth.timeout_echo = *options.timeout_echo;
    drives_.emplace_back(large ? x6() : x4(), truth, slots_[i].node);
    drives_[i].heat_speed = options.heat_speed;
    drives_[i].plugged = std::count(options.missing.begin(), options.missing.end(), slots_[i].node) == 0;
    Axis& axis = plant_->axes[i];
    axis.inertia = truth.inertia;
    axis.friction = truth.friction;
    axis.damping = truth.damping;
  }
  for (const auto& [key, value] : options.real) {
    if (!set(key, value)) throw std::invalid_argument("--set does not know '" + key + "'");
  }
  // Without power a leg hangs down. Let it.
  const std::vector<double> nothing(slots_.size(), 0.0);
  for (int i = 0; i < 30000; ++i) plant_->step(nothing, kCycle / kSteps);

  clock_zero_ = -static_cast<double>(options.clock) * 1e-6;
  if (options.calibrated) write_calibration();
  controller_.emplace(*this, start());
}

trike::Controller::Start World::start() const {
  trike::Controller::Start start;
  start.firmware = options_.says_real ? "0123456789" : "virtual board";
  start.virtual_board = !options_.says_real;
  return start;
}

bool World::set(const std::string& key, double value) {
  double* const found = real_.find(key);
  if (found == nullptr) return false;
  *found = value;
  for (std::size_t i = 0; i < (on_rig() ? 1U : drives_.size()); ++i) {
    drives_[i].real = real_;
    Truth& truth = drives_[i].truth();
    Axis& axis = plant_->axes[i];
    if (std::isnan(value)) continue;  // it stays as it is
    if (key == "kt") truth.torque_per_amp = value;
    if (key == "delay") truth.command_delay = value;
    if (key == "inertia") truth.inertia = axis.inertia = value;
    if (key == "friction") truth.friction = axis.friction = value;
    if (key == "damping") truth.damping = axis.damping = value;
  }
  return true;
}

void World::write_calibration() {
  trike::CalibrationStore store(*this);
  store.load();
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    if (slots_[i].kind != config::Kind::Bench) store.set(true_calibration(i));
  }
  store.save();
  while (store.poll() == trike::CalibrationStore::Progress::kBusy) {
    std::copy(write_data_.begin(), write_data_.end(), storage_.begin() + static_cast<long>(write_at_));
    write_left_ = 0;
  }
}

trike::link::Calibration World::true_calibration(std::size_t i) const {
  const Truth& t = drives_[i].truth();
  trike::link::Calibration c = trike::uncalibrated(slots_[i].node);
  c.slot = static_cast<uint8_t>(i);
  c.direction = t.direction > 0.0 ? 1 : -1;
  c.flags = trike::kCompleteFlags | flag::kTimeoutConfirmed;
  c.drive_zero = static_cast<float>(t.zero);
  c.torque_per_amp = static_cast<float>(t.torque_per_amp);
  c.motion_position_range = static_cast<float>(t.motion_position);
  c.motion_velocity_range = static_cast<float>(t.motion_velocity);
  c.motion_torque_range = static_cast<float>(t.motion_torque);
  c.motion_kp_max = static_cast<float>(t.motion_kp);
  c.motion_kd_max = static_cast<float>(t.motion_kd);
  c.config_hash = config::kConfigHash;
  return c;
}

VirtualDrive& World::drive(int node) {
  for (VirtualDrive& d : drives_) {
    if (d.node() == node) return d;
  }
  throw std::invalid_argument("no drive with CAN ID " + std::to_string(node));
}

// --- time ------------------------------------------------------------------------------------------------------------

void World::run(double seconds) {
  const double end = time_ + seconds - 0.5 * kCycle;
  while (time_ < end) cycle();
}

void World::cycle() {
  if (time_ < hangs_until_ && time_ - hangs_since_ >= kChipWatchdog) restart(trike::link::ResetCause::kWatchdog);
  if (time_ >= awake_at_ && time_ >= hangs_until_ && board_has_power()) run_board();
  run_stop_circuit();
  constexpr double step = kCycle / kSteps;
  const double start = time_;
  for (int i = 1; i <= kSteps; ++i) {
    run_supply(step);
    run_plant(step);
    time_ = start + i * step;
    run_buses(time_);
  }
}

void World::run_board() {
  for (const Arrival& a : arrivals_) controller_->on_can(a.bus, a.frame, a.when);
  arrivals_.clear();
  controller_->on_host(to_board_.data(), to_board_.size());
  to_board_.clear();
  for (CanBus& bus : buses_) bus.drop_from_board();  // the board never sends a frame of the last cycle late
  if (write_left_ > 0) {                             // one byte of memory per cycle, as on the Teensy
    const std::size_t i = write_data_.size() - write_left_--;
    if (storage_works) storage_[write_at_ + i] = write_data_[i];
  }
  controller_->step(read_inputs());
}

void World::restart(trike::link::ResetCause cause) {
  trike::Controller::Start again = start();
  again.reset_cause = cause;
  outputs_ = trike::Outputs{};
  arrivals_.clear();
  to_board_.clear();
  write_left_ = 0;
  hangs_until_ = 0.0;
  clock_zero_ = time_;
  awake_at_ = time_ + kBoardStart;
  for (CanBus& bus : buses_) bus.drop_from_board();
  controller_.emplace(*this, again);
}

uint32_t World::clock_at(double time) const {
  return static_cast<uint32_t>(static_cast<uint64_t>(std::llround((time - clock_zero_) * 1e6)));
}

uint32_t World::now_us() { return clock_at(std::max(time_, awake_at_)); }  // nobody asks while it starts

// --- power -----------------------------------------------------------------------------------------------------------

// The leg has a supervisor board. Each change of the heartbeat keeps it awake for a moment, if the permit is there. The
// motor rig has only a relay at the permit, which needs its 24 V.
bool World::board_agrees() const {
  const Box& box = options_.slow_box ? kSlowBox : kNormalBox;
  if (on_rig()) return time_ - permitted_at_ <= box.permit && adapter_on_;
  return time_ - fed_at_ <= box.pump;
}

// Emergency stop, guard, heartbeat and permit in one loop. If one of them opens it, only the start button closes it.
void World::run_stop_circuit() {
  if (outputs_.heartbeat != beat_) {
    beat_ = outputs_.heartbeat;
    if (outputs_.permit || permit_stuck_) fed_at_ = time_;
  }
  const bool permitted = adapter_on_ && (outputs_.permit || (permit_stuck_ && board_has_power()));
  if (permitted) permitted_at_ = time_;
  const bool person_agrees = !stop_pressed_ && !guard_open_;
  if (on_rig() ? permitted : board_agrees()) agreed_at_ = time_;
  if (relay_ && !(person_agrees && board_agrees())) {
    relay_ = false;
    relay_off_at_ = time_;
  }
  if (!options_.start_by_hand) {
    if (relay_ || !person_agrees || !board_agrees()) start_possible_since_ = -1.0;
    else if (start_possible_since_ < 0.0) start_possible_since_ = time_;
    if (start_possible_since_ >= 0.0 && time_ - start_possible_since_ > 0.2) press_start();
  }
  // On the rig and on the leg's stand the power goes at once: a hand may be in there. Only the robot would fall, so its
  // stop relay leaves it time to sit down.
  const Box& box = options_.slow_box ? kSlowBox : kNormalBox;
  const double delay = options_.stop_delay.value_or(slots_.size() > 3 ? box.delay : 0.0);
  const bool still_closed = contactor_ && time_ - agreed_at_ < box.relays && time_ - relay_off_at_ < box.relays + delay;
  const bool closed = relay_ ? time_ - relay_on_at_ >= kPrecharge : still_closed;
  contactor_ = (closed || (contactor_ && contactor_welded_)) && !contactor_stuck_open_;
}

void World::press_start() {
  if (relay_ || stop_pressed_ || guard_open_ || !board_agrees()) return;
  relay_ = true;
  relay_on_at_ = time_;
  start_possible_since_ = -1.0;
}

void World::run_supply(double step) {
  double power = 0.0;
  for (VirtualDrive& d : drives_) {
    d.supply(volts_, step);
    power += d.power_used();
  }
  const bool charging = relay_ && !contactor_ && !contactor_stuck_open_;  // through the precharge resistor
  const bool joined = contactor_ || bypassed_;
  const double ohms = joined ? kSupplyOhms : 20.0;
  const bool fed = supply_on_ && (joined || charging);
  if (!fed) clamp_input_ *= 1.0 - step / kClampEmpty;
  else clamp_input_ = joined ? kSupplyVolts : volts_;
  if (volts_ > clamp_input_ + kClampOn && real_.clamp > 0.5) braking_ = true;
  if (volts_ < clamp_input_ + kClampOff || volts_ < kClampNeeds) braking_ = false;
  const double lost = volts_ / (braking_ ? kBrakeOhms : 1000.0);
  const double capacitor = on_rig() ? real_.capacitor : kCapacitor;
  // The supply only gives. Its current is reckoned for the end of the step: with the small capacitor of the rig the
  // voltage would otherwise shoot over when OUTPUT goes on.
  const double per_ampere = step / capacitor;  // V
  volts_ = std::max(volts_ - (power / std::max(volts_, 10.0) + lost) * per_ampere, 0.0);
  supply_current_ = fed ? std::clamp((kSupplyVolts - volts_) / (ohms + per_ampere), 0.0, supply_most_) : 0.0;
  volts_ += supply_current_ * per_ampere;
  if (forced_volts_ && joined) volts_ = *forced_volts_;
}

// --- buses and machines ----------------------------------------------------------------------------------------------

void World::run_buses(double until) {
  for (std::size_t b = 0; b < buses_.size(); ++b) {
    CanBus& bus = buses_[b];
    if (bus.empty()) continue;
    const bool somebody = std::any_of(drives_.begin(), drives_.end(), [&](const VirtualDrive& d) {
      return d.powered() && d.hears && slots_[static_cast<std::size_t>(&d - drives_.data())].bus == b;
    });
    if (bus_off_[b] || !somebody) {  // nobody acknowledges: the board repeats its frame until it gives up
      bus.clear();
      continue;
    }
    bus.run(until, [&](const CanBus::Frame& f, double when) {
      if (f.from != CanBus::kBoard) {
        arrivals_.push_back({static_cast<uint8_t>(b), {f.id, f.data}, clock_at(when)});
        if (on_drive_frame) on_drive_frame(b, {f.id, f.data}, when);
        return;
      }
      for (std::size_t i = 0; i < drives_.size(); ++i) {
        if (slots_[i].bus != b) continue;
        CanBus::Frame reply;
        reply.from = static_cast<int>(i);
        const bool answers = drives_[i].receive(f.id, f.data, when, reply.id, reply.data);
        reply.ready = drives_[i].answers_at(when);
        if (answers && std::uniform_real_distribution<double>(0.0, 1.0)(random_) >= loss_) bus.send(reply);
      }
    });
  }
}

void World::run_plant(double step) {
  torques_.resize(slots_.size());
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    const Axis& axis = plant_->at_sensor(i);
    torques_[i] =
        slots_[i].sign * drives_[i].torque(slots_[i].sign * axis.angle, slots_[i].sign * axis.speed, time_, step);
  }
  warmer_ = drives_[0].temperature() - 25.0;
  plant_->step(torques_, step);
  if (time_ >= next_sample_) {
    next_sample_ += kSamplePeriod;
    std::normal_distribution<double> noise(0.0, real_.cell_noise);  // about 10 mN of a 100 kg cell. Estimated
    const double force = plant_->load_cell_force() + real_.cable + real_.hanging;
    crept_ += (force - crept_) * std::min(1.0, options_.heat_speed * kSamplePeriod / kCreepTime);
    const double felt = real_.cell_scale * (force + real_.cell_creep * crept_);
    const double zero = real_.cell_zero + real_.cell_drift * (drives_[0].air() - real_.air);
    samples_.push_back(felt / options_.cell_capacity * options_.cell_output + zero + noise(random_));
    if (samples_.size() > 4) samples_.erase(samples_.begin());
    sample_time_ = time_;
  }
}

std::array<double, trike::kBuses> World::bus_loads() {
  std::array<double, trike::kBuses> loads{};
  for (std::size_t b = 0; b < loads.size(); ++b) {
    loads[b] = std::exchange(buses_[b].busy, 0.0) / std::max(time_ - busy_since_, 1e-9);
  }
  busy_since_ = time_;
  return loads;
}

// --- trike::Board ----------------------------------------------------------------------------------------------------

trike::Inputs World::read_inputs() {
  trike::Inputs in;
  // The leg's safety relay says "stop" from any opening of its loop to the next START. The rig shows only the button.
  // Its relays turn both signals round, so without 24 V it shows "stop" and "closed".
  in.stop_requested = on_rig() ? stop_pressed_ || guard_open_ || !adapter_on_ : !relay_;
  in.contactor_closed = contactor_ || (on_rig() && !adapter_on_);
  std::normal_distribution<double> noise(0.0, 0.03);
  in.bus_voltage = static_cast<float>(forced_reading_.value_or(volts_ + noise(random_)));
  in.bus_current = on_rig() ? NAN : static_cast<float>(supply_current_);  // the rig has no sensor for it
  in.bus_off = bus_off_;
  if (slots_.size() <= 3) {  // the boxes of the rig and of the leg have these sensors
    const auto drive = [&](std::size_t i) { return static_cast<float>(drives_[i].case_temperature()); };
    const auto air = static_cast<float>(drives_[0].air()), share = static_cast<float>(real_.plate);
    const auto plate = [&](std::size_t i) { return air + share * (drive(i) - air); };
    // Chapter 5 of the guide: on the motor, on its plate, in the air, none. Chapter 12: on the plates of the drives.
    if (on_rig()) in.case_temperature = {drive(0), plate(0), air, NAN};
    else in.case_temperature = {plate(0), plate(1), plate(2), air};
    const auto off = static_cast<std::size_t>(real_.thermistor_off);
    if (off >= 1 && off <= in.case_temperature.size()) in.case_temperature[off - 1] = NAN;
    if (held_ > 0) {
      float& reads = in.case_temperature[held_ - 1];
      if (std::isnan(held_from_)) held_from_ = reads;
      reads = kSkin + (held_from_ - kSkin) * static_cast<float>(std::exp((held_since_ - time_) / kFingerTime));
    }
    in.load_cell_present = true;
    in.load_cell_count = samples_.size();
    for (std::size_t i = 0; i < samples_.size(); ++i) in.load_cell[i] = static_cast<float>(samples_[i]);
    in.load_cell_us = clock_at(sample_time_);
    in.load_cell_period_us = static_cast<float>(kSamplePeriod * 1e6);
    samples_.clear();
  }
  return in;
}

bool World::can_send(uint8_t bus, const trike::CanFrame& frame) {
  if (on_board_frame) on_board_frame(bus, frame);
  if (bus_off_[bus] || buses_[bus].waiting_from_board() >= 24) return false;  // as many mailboxes as the Teensy has
  buses_[bus].send({frame.id, frame.data, CanBus::kBoard, time_});
  return true;
}

bool World::host_send(const uint8_t* data, std::size_t size) {
  if (!usb_ || to_host_.size() + size > host_room) return false;
  to_host_.insert(to_host_.end(), data, data + size);
  return true;
}

void World::storage_read(std::size_t at, uint8_t* data, std::size_t size) {
  std::copy_n(storage_.begin() + static_cast<long>(at), size, data);
}

void World::storage_write(std::size_t at, const uint8_t* data, std::size_t size) {
  write_data_.assign(data, data + size);
  write_at_ = at;
  write_left_ = size;
}

// --- the person at the controls --------------------------------------------------------------------------------------

std::string World::help() {
  char plate[128];
  std::snprintf(plate, sizeof plate,
                "plate Z | plate none             height of the foot plate, m from the chassis origin (floor: -%.3f)\n",
                static_cast<double>(config::kGroundBelowOrigin));
  return "stop | release | start           emergency stop pressed, released; start button pressed\n"
         "guard open | guard close         the cover's switch\n"
         "relay S                          leg and robot: the stop relay is set to a delay of S seconds\n"
         "contactor open | contactor free  a contactor that drops out, and works again\n"
         "contactor weld                   once closed it stays closed, until \"contactor free\"\n"
         "bypass on | bypass off           a wire leads around the contactor: no stop button cuts the power\n"
         "supply off | supply on           the switch OUTPUT of the 48 V supply\n"
         "supply A                         its current limit is A amperes. At its limit the voltage falls\n"
         "adapter off | adapter on         24 V for the relays of the motor rig (--profile bench)\n"
         "permit stuck | permit free       the permit's wire touches 5 V: power is allowed whatever the board says\n"
         "unplug N | plug N                drive N loses its plug, power and CAN\n"
         "mute N | unmute N                drive N loses only its CAN wire\n"
         "heat N T                         drive N is at T degrees C\n"
         "finger N | finger off            a person holds the end of thermistor N between two fingers, and lets go\n"
         "error N BITS                     drive N reports these errors (manual 2.13), 0 for none\n"
         "timeout N works | fails          drive N obeys its communication timeout (0xB3), or not\n"
         "id N M                           drive N now has CAN ID M: a new one has ID 1\n"
         "voltage V | voltage normal       the drive bus is at V volts\n"
         "sensor V | sensor normal         the board measures V volts, whatever the bus has\n"
         "loss P                           this share of the drives' answers gets lost, 0 to 1\n"
         "bus B off | bus B on             CAN controller B of the board gives up, and comes back\n"
         "hang S                           the board's control loop hangs for S seconds\n"
         "reboot                           the board starts again\n"
         "usb out | usb in                 the USB cable. The motor rig's board gets its power from it\n"
         "pin J in | pin J out             zeroing pin of joint J (name, CAN ID, or all)\n"
         "hand J DEG | hand J off          a person moves joint J to an angle, and lets go\n"
         "brake T                          the brake holds with T N m (bench, --setup brake)\n" +
         std::string(plate) +
         "set KEY VALUE                    what else a real motor has: play, friction that sticks, ... \"set\" alone\n"
         "                                 lists all of it\n"
         "truth                            what this board's drives are really like, as JSON\n"
         "now                              the first drive as it is now, as JSON: warmth, torque, load cell, supply\n"
         "status                           one line about now\n";
}

std::size_t World::slot_of(const std::string& name) const {
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    if (name == slots_[i].name || name == std::to_string(slots_[i].node)) return i;
  }
  throw std::invalid_argument("no joint or drive '" + name + "'");
}

std::string World::command(const std::string& line) {
  std::istringstream in(line);
  std::string word, first, second;
  in >> word >> first >> second;
  const auto number = [](const std::string& text) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(value)) throw std::invalid_argument("not a number: " + text);
    return value;
  };
  try {
    if (word.empty()) return "";
    if (word == "help") return help();
    if (word == "truth") return truth();
    if (word == "status") return status();
    if (word == "now") return present();
    if (word == "set" && first.empty()) return Real::help();
    if (word == "set") {
      if (!set(first, number(second))) return "there is no '" + first + "' to set. \"set\" alone lists what there is\n";
    } else if (word == "stop") {
      press_stop();
    } else if (word == "release") {
      release_stop();
    } else if (word == "start") {
      press_start();
      if (!relay_) return "nothing happens: the stop circuit is open\n";
    } else if (word == "guard" && (first == "open" || first == "close")) {
      guard_open_ = first == "open";
    } else if (word == "contactor" && (first == "open" || first == "free" || first == "weld")) {
      contactor_stuck_open_ = first == "open";
      contactor_welded_ = first == "weld";
    } else if (word == "bypass" && (first == "off" || first == "on")) {
      bypassed_ = first == "on";
    } else if (word == "supply" && (first == "off" || first == "on")) {
      supply_on_ = first == "on";
    } else if (word == "supply") {
      supply_most_ = std::max(number(first), 0.1);
    } else if (word == "adapter" && (first == "off" || first == "on")) {
      if (!on_rig()) return "the leg's board lives on this adapter too: use reboot\n";
      adapter_on_ = first == "on";
    } else if (word == "relay") {
      if (on_rig()) return "the motor rig has no stop relay\n";
      options_.stop_delay = std::clamp(number(first), 0.0, 10.0);
    } else if (word == "permit" && (first == "stuck" || first == "free")) {
      permit_stuck_ = first == "stuck";
    } else if (word == "plug" || word == "unplug") {
      drives_[slot_of(first)].plugged = word == "plug";
    } else if (word == "mute" || word == "unmute") {
      drives_[slot_of(first)].hears = word == "unmute";
    } else if (word == "heat") {
      drives_[slot_of(first)].set_temperature(number(second));
    } else if (word == "finger") {
      const double which = first == "off" ? 0.0 : number(first);
      if (which != 0.0 && which != 1.0 && which != 2.0 && which != 3.0 && which != 4.0)
        return "the board reads four thermistors, 1 to 4\n";
      held_ = static_cast<std::size_t>(which);
      held_since_ = time_;
      held_from_ = NAN;
    } else if (word == "error") {
      drives_[slot_of(first)].set_errors(static_cast<uint16_t>(std::stoul(second, nullptr, 0)));
    } else if (word == "timeout" && (second == "works" || second == "fails")) {
      drives_[slot_of(first)].truth().timeout_works = second == "works";
    } else if (word == "id") {
      const double id = number(second);
      if (id < 1.0 || id > 32.0) return "a CAN ID is 1 to 32\n";
      drives_[slot_of(first)].set_node(static_cast<int>(id));
    } else if (word == "voltage") {
      forced_volts_ = first == "normal" ? std::nullopt : std::optional<double>(number(first));
    } else if (word == "sensor") {
      if (first == "normal") forced_reading_ = std::nullopt;
      else forced_reading_ = first == "nan" ? NAN : number(first);
    } else if (word == "loss") {
      loss_ = number(first);
    } else if (word == "bus" && (second == "off" || second == "on")) {
      bus_off_.at(static_cast<std::size_t>(number(first))) = second == "off";
    } else if (word == "hang") {
      hangs_since_ = time_;
      hangs_until_ = time_ + number(first);
    } else if (word == "reboot") {
      restart(trike::link::ResetCause::kPower);
    } else if (word == "usb" && (first == "out" || first == "in")) {
      if (usb_ == (first == "in")) return "";
      usb_ = !usb_;
      to_host_.clear();
      if (on_rig()) restart(trike::link::ResetCause::kPower);
      if (!board_has_power())
        return "the board of the motor rig has no other supply: it is dark, the contactor opens\n";
    } else if (word == "pin" && (second == "in" || second == "out")) {
      for (std::size_t i = 0; i < slots_.size(); ++i) {
        if (first == "all" || slot_of(first) == i) plant_->axes[i].pinned = second == "in";
      }
    } else if (word == "hand") {
      Axis& axis = plant_->axes[slot_of(first)];
      axis.by_hand = second != "off";
      if (axis.by_hand) axis.hand_angle = number(second) * kDegree;
    } else if (word == "plate") {
      if (options_.profile != "leg") return "there is no plate: start with --profile leg\n";
      options_.plate = first == "none" ? NAN : number(first);
    } else if (word == "brake") {
      if (options_.bench.setup != Bench::kBrake) return "there is no brake: start with --profile bench --setup brake\n";
      options_.bench.brake = std::max(0.0, number(first));
    } else {
      return "not understood: " + line + " (try help)\n";
    }
  } catch (const std::exception&) {
    return "not understood: " + line + " (try help)\n";
  }
  return "";
}

std::string World::status() const {
  std::ostringstream out;
  char text[96];
  std::snprintf(text, sizeof text, "%8.2f s  %-8s faults 0x%05X  %4.1f V  contactor %s ", time_,
                board_has_power() ? trike::link::name(controller_->state()) : "dark",
                static_cast<unsigned>(controller_->status().faults), volts_, contactor_ ? "closed" : "open");
  out << text;
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    std::snprintf(text, sizeof text, " %s %.1f", slots_[i].name, plant_->axes[i].angle / kDegree);
    out << text;
  }
  out << " deg\n";
  return out.str();
}

std::string World::present() const {
  const VirtualDrive& d = drives_[0];
  std::ostringstream out;
  out.precision(9);
  out << "{\"winding\": " << d.temperature() << ", \"case\": " << d.case_temperature() << ", \"air\": " << d.air()
      << ", \"torque\": " << slots_[0].sign * d.truth().direction * d.last_torque()
      << ", \"load_cell_N\": " << plant_->load_cell_force() << ", \"watts\": " << d.power_used()
      << ", \"bus_V\": " << volts_ << ", \"supply_A\": " << supply_current_ << "}\n";
  return out.str();
}

std::string World::truth() const {
  std::ostringstream out;
  out.precision(9);
  out << "{\"profile\": \"" << options_.profile << "\", \"seed\": " << options_.seed << ", \"drives\": [";
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    const VirtualDrive& d = drives_[i];
    const Truth& t = d.truth();
    out << (i > 0 ? ",\n  " : "\n  ") << "{\"slot\": \"" << slots_[i].name << "\", \"node\": " << d.node()
        << ", \"bus\": " << int{slots_[i].bus} << ", \"present\": " << (d.plugged ? "true" : "false")
        << ", \"model\": \"" << t.name << "\", \"direction\": " << t.direction << ", \"drive_zero\": " << t.zero
        << ", \"torque_per_amp\": " << t.torque_per_amp << ", \"inertia\": " << t.inertia
        << ", \"friction\": " << t.friction << ", \"damping\": " << t.damping
        << ", \"command_delay\": " << t.command_delay << ", \"reply_delay\": " << t.reply_delay
        << ", \"motion_position_range\": " << t.motion_position << ", \"motion_velocity_range\": " << t.motion_velocity
        << ", \"motion_torque_range\": " << t.motion_torque << ", \"motion_kp_max\": " << t.motion_kp
        << ", \"motion_kd_max\": " << t.motion_kd << ", \"rom_time\": " << t.rom_time << "}";
  }
  out << "],\n \"disc_inertia\": " << options_.bench.disc_inertia << ", \"arm_length\": " << options_.bench.arm_length
      << ", \"brake\": " << options_.bench.brake << ", \"cell_capacity\": " << options_.cell_capacity
      << ", \"cell_output\": " << options_.cell_output << "}\n";
  return out.str();
}

}  // namespace sim
