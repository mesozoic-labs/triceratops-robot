// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// A board with drives, a supply, a stop circuit and something to move, in one process. The Controller in it is the real
// one, compiled from firmware/core. Time is virtual: cycle() is 2 ms of it, however long the computer takes.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "can_bus.hpp"
#include "plant.hpp"
#include "trike/controller.hpp"
#include "virtual_drive.hpp"

namespace sim {

struct Options {
  std::string profile = "leg";       // the drives that exist: bench, leg or robot
  unsigned seed = 1;                 // chooses everything that nobody has measured yet
  std::vector<int> missing;          // CAN IDs of drives that are not there
  bool calibrated = false;           // leg and robot: the board's memory already holds the true calibration
  bool start_by_hand = false;        // nobody presses the start button unless told to
  bool slow_box = false;             // every relay takes the longest time of electrical/stop_circuit.md
  std::optional<double> stop_delay;  // s that the stop relay waits for the sitting down, instead of 1.5 (robot) or 0
  double heat_speed = 1.0;           // the drives warm up this much faster than in life
  std::optional<bool> timeout_echo;  // how all drives answer 0xB3, instead of as V4.4 says in its text
  uint32_t clock = 0;                // where the board's microsecond clock starts

  BenchOptions bench;
  std::string dut = "x4";  // bench: the drive under test, and the second one
  std::string load = "x4";
  double cell_capacity = 490.5;  // N, a 50 kg load cell as on the motor rig
  double cell_output = 2.0;      // mV/V at that force
  double plate = NAN;            // leg: height of the foot plate from the chassis origin, m. NaN: none

  std::vector<std::pair<std::string, double>> real;  // what else a real motor has (real.hpp): key and value
  bool says_real = false;                            // for tests alone: the board does not say that it is a virtual one
};

class World final : public trike::Board {
 public:
  explicit World(const Options& options);

  void cycle();  // one control cycle of the board, and 2 ms for everything else
  void run(double seconds);

  // The two ends of the USB cable.
  void from_host(const uint8_t* data, std::size_t size) {
    if (usb_) to_board_.insert(to_board_.end(), data, data + size);
  }
  std::vector<uint8_t> to_host() { return std::exchange(to_host_, {}); }
  bool usb() const { return usb_; }  // false: the cable is pulled out
  std::size_t host_room = 1U << 20;  // the board drops a packet that finds less room than it needs

  // Does what a line of text says (see help()). Returns what to show for it.
  std::string command(const std::string& line);
  static std::string help();
  std::string truth() const;    // everything a builder would have to find out, as JSON
  std::string status() const;   // one line
  std::string present() const;  // the first drive as it is now, as JSON

  void press_stop() { stop_pressed_ = true; }
  void release_stop() { stop_pressed_ = false; }
  void press_start();
  void restart(trike::link::ResetCause cause);  // the board, not the drives

  double now() const { return time_; }
  const Options& options() const { return options_; }
  trike::Controller& controller() { return *controller_; }
  VirtualDrive& drive(int node);
  Plant& plant() { return *plant_; }
  const std::vector<trike::config::Slot>& slots() const { return slots_; }
  trike::link::Calibration true_calibration(std::size_t slot) const;
  double volts() const { return volts_; }
  bool contactor() const { return contactor_; }
  const trike::Outputs& outputs() const { return outputs_; }
  std::vector<uint8_t>& storage() { return storage_; }
  bool storage_works = true;

  // Tests may watch every frame that the board sends, and every one that reaches it and when. The number is the bus.
  std::function<void(std::size_t, const trike::CanFrame&)> on_board_frame;
  std::function<void(std::size_t, const trike::CanFrame&, double)> on_drive_frame;
  // For each bus the share of the time it was busy since the last call.
  std::array<double, trike::kBuses> bus_loads();

  // --- trike::Board ---
  uint32_t now_us() override;
  bool can_send(uint8_t bus, const trike::CanFrame& frame) override;
  bool host_send(const uint8_t* data, std::size_t size) override;
  void apply(const trike::Outputs& outputs) override { outputs_ = outputs; }
  void storage_read(std::size_t at, uint8_t* data, std::size_t size) override;
  void storage_write(std::size_t at, const uint8_t* data, std::size_t size) override;
  bool storage_busy() override { return write_left_ > 0; }

 private:
  struct Arrival {
    uint8_t bus;
    trike::CanFrame frame;
    uint32_t when;
  };

  bool on_rig() const { return slots_[0].kind == trike::config::Kind::Bench; }
  // The motor rig feeds its Teensy over the USB cable alone. The leg's box has a 5 V supply of its own for it.
  bool board_has_power() const { return usb_ || !on_rig(); }
  bool board_agrees() const;  // to power for the drives, as far as the stop circuit can tell
  void run_board();
  trike::Inputs read_inputs();
  void run_stop_circuit();
  void run_supply(double step);
  void run_buses(double until);
  void run_plant(double step);
  void write_calibration();
  std::size_t slot_of(const std::string& name) const;  // name or CAN ID
  uint32_t clock_at(double time) const;
  trike::Controller::Start start() const;
  bool set(const std::string& key, double value);

  Options options_;
  std::mt19937 random_;
  std::vector<trike::config::Slot> slots_;
  std::vector<VirtualDrive> drives_;
  Real real_;            // of the motor under test, or of every motor of a leg
  double warmer_ = 0.0;  // K, the first motor above 25 degrees C
  std::unique_ptr<Plant> plant_;
  std::array<CanBus, trike::kBuses> buses_;
  std::array<bool, trike::kBuses> bus_off_{};
  double busy_since_ = 0.0;
  double loss_ = 0.0;  // share of the drives' answers that get lost

  double time_ = 0.0;        // s
  double clock_zero_ = 0.0;  // when the board's clock was 0
  double awake_at_ = 0.0;    // the board runs from here on
  double hangs_until_ = 0.0;
  double hangs_since_ = 0.0;
  bool usb_ = true;

  bool stop_pressed_ = false;
  bool guard_open_ = false;
  bool relay_ = false;  // the stop relay has pulled in, after the start button
  double relay_off_at_ = -10.0;
  double agreed_at_ = -10.0;  // the board, for the last time
  double start_possible_since_ = -1.0;
  double relay_on_at_ = 0.0;
  bool contactor_ = false;
  bool contactor_stuck_open_ = false;
  bool contactor_welded_ = false;
  bool bypassed_ = false;  // 48 V reach the drives past the contactor
  double permitted_at_ = -1.0;
  double fed_at_ = -1.0;  // the supervisor board, by a change of the heartbeat while it had the permit
  bool beat_ = false;
  bool permit_stuck_ = false;

  bool adapter_on_ = true;  // 24 V for the rig's relays
  bool supply_on_ = true;
  double volts_ = 0.0;             // on the drives' side of the contactor
  double supply_most_ = INFINITY;  // A, its current limit
  double supply_current_ = 0.0;
  double clamp_input_ = 0.0;
  bool braking_ = false;  // the clamp has its resistor on the bus
  std::optional<double> forced_volts_;
  std::optional<double> forced_reading_;

  std::vector<uint8_t> storage_;
  std::vector<uint8_t> write_data_;
  std::size_t write_at_ = 0;
  std::size_t write_left_ = 0;

  double next_sample_ = 0.0;
  std::vector<double> samples_;
  double sample_time_ = 0.0;
  double crept_ = 0.0;    // N that the load cell has got used to
  std::size_t held_ = 0;  // the thermistor that somebody holds between two fingers, counted from 1
  double held_since_ = 0.0;
  float held_from_ = NAN;  // degrees C that it had then

  std::vector<Arrival> arrivals_;
  std::vector<double> torques_;
  std::vector<uint8_t> to_board_;
  std::vector<uint8_t> to_host_;
  trike::Outputs outputs_;
  std::optional<trike::Controller> controller_;
};

}  // namespace sim
