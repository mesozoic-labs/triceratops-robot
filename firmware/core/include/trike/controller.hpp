// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The control loop between the computer and the drives. It decides everything; the hardware behind Board only obeys.
//
// Call on_host() and on_can() with whatever arrived, and step() once per control cycle. Nothing here waits, allocates
// memory or throws. The states, checks and faults are described in firmware/README.md and robot/link.yaml.
//
// controller.cpp          time, states, faults, messages from the computer
// controller_drives.cpp   targets, limits, and what is sent to which drive in which cycle
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "trike/board.hpp"
#include "trike/calibration.hpp"
#include "trike/drive.hpp"
#include "trike/link.hpp"
#include "trike/robot_config.hpp"

namespace trike {

inline constexpr uint32_t kPeriodUs = 1'000'000U / config::kLoopHz;

// Faults that cut the drives at once. All others let the robot sit down first.
inline constexpr uint32_t kLimpFaults = link::fault::kContactorStuck | link::fault::kDrivesLost |
                                        link::fault::kDriveNotLimp | link::fault::kBusOvervoltage |
                                        link::fault::kOverspeed | link::fault::kLoopLate | link::fault::kCanError |
                                        link::fault::kContactorOpen | link::fault::kInternal;

// While the motion mode is locked, IMPEDANCE is worked out here, about 3 ms behind the joint. Higher gains than these
// would make a light joint swing: with the smallest inertia the X4 may have (0.0106 kg m2) kd = 2 keeps 55 degrees of
// phase.
inline constexpr float kBoardKpMax = config::kStandKp;
inline constexpr float kBoardKdMax = 2.0F;

// So many times its speed limit is OVERSPEED (robot/link.yaml).
inline constexpr float kOverspeedFactor = 1.5F;

class Controller {
 public:
  struct Start {
    const char* firmware = "";  // git description of the build
    link::ResetCause reset_cause = link::ResetCause::kPower;
    bool virtual_board = false;
  };

  Controller(Board& board, const Start& start);

  void on_host(const uint8_t* data, std::size_t size);
  void on_can(uint8_t bus, const CanFrame& frame, uint32_t received_us);
  void step(const Inputs& inputs);

  link::State state() const { return state_; }
  const link::Status& status() const { return status_; }  // the last one sent
  uint32_t dropped_packets() const { return decoder_.dropped(); }

 private:
  friend struct ControllerProbe;  // of the tests: gives give_order() what the program itself never gives it

  static constexpr uint8_t kNoSlot = 255;
  static bool within(float value, float limit) { return value >= -limit && value <= limit; }  // false for NaN

  // --- controller.cpp ---
  void keep_time(uint32_t board_us);
  uint64_t full_time(uint32_t board_us) const;  // of a moment close to now
  float since(uint64_t when) const { return now_ > when ? static_cast<float>(now_ - when) * 1e-6F : 0.0F; }  // seconds
  bool armed() const {
    return state_ == link::State::kArming || state_ == link::State::kActive || state_ == link::State::kSitting;
  }

  void enter(link::State next);
  void withdraw_permit();
  void raise(uint32_t fault, uint8_t slot = kNoSlot);
  void warn(uint32_t warning);
  void watch_inputs();
  void watch_voltage();
  void watch_presence();
  void watch_drives();
  void watch_drive(uint8_t index);
  bool knows_angle(uint8_t index);
  void run_state();

  link::Result ready(uint32_t& detail) const;
  void continue_arming();
  void end_arming(link::Result result, uint32_t detail);

  void handle(const link::Packet& packet);
  void select_profile(const link::SelectProfile& message, uint16_t sequence);
  void request(const link::Request& message, uint16_t sequence);
  void take_command(const link::Command& message, const link::Header& header);
  void take_goals();
  void set_calibration(const link::Calibration& message, uint16_t sequence);
  void read_calibration(const link::ReadCalibration& message, uint16_t sequence);
  void erase_calibration(uint32_t which, uint16_t sequence);
  void begin_saving(std::optional<uint16_t> request);
  void run_saving();
  bool busy() const { return arming_ != Arming::kNo || saving_ || access_.waiting; }
  bool sensible(const Drive& drive, const link::SlotCommand& command) const;
  bool first_command_is_quiet();
  bool is_quiet(const Drive& drive, const link::SlotCommand& command) const;

  template <typename T>
  void send(const T& message);
  void ack(link::Type type, uint16_t sequence, link::Result result, uint32_t detail = 0);
  void notice(link::Event event, float value, uint8_t slot = kNoSlot);
  void send_identity();
  void send_notices();
  void send_status();
  bool beats() const;
  void set_outputs();

  // --- controller_drives.cpp ---
  using Joints = std::array<float, config::kMaxSlots>;  // rad
  void go_limp();
  void hold_still();
  void move_targets();
  void guard_legs(std::array<Target, config::kMaxSlots>& next);
  float leg_distance(std::size_t side, const Joints& joints) const;
  float look_ahead(std::size_t side, const Joints& here, Joints& change) const;
  bool legs_too_close() const;
  float fastest(const Drive& drive, float angle, float way) const;
  Target next_target(const Drive& drive);
  float torque_for(const Drive& drive, const rmd::Motion& motion) const;
  float allowed_torque(const Drive& drive, float asked) const;
  CanFrame command_frame(Drive& drive);
  bool within_limits(const Drive& drive, const CanFrame& frame) const;
  bool give_order(uint8_t index, const CanFrame& frame);
  void command_drives();
  void poll_drives();
  void idle_turn(Drive& drive, uint8_t index);
  void idle_drives();
  bool send_to(Drive& drive, const rmd::Data& data, Drive::Purpose purpose);
  bool put(uint8_t bus, const CanFrame& frame);
  void measure_load();
  void start_access(const link::DriveAccess& message);
  void forget_what_changes(const link::DriveAccess& message);
  void run_access();
  void answer_access(link::Result result, const uint8_t (&data)[8]);
  void start_timeout_test(uint32_t slot, uint16_t sequence);
  bool run_timeout_test(uint8_t index);

  uint8_t count() const { return profile_ != nullptr ? profile_->count : uint8_t{0}; }
  bool is_bench() const { return count() > 0 && drives_[0].is_bench(); }

  Board& board_;
  Start start_;
  link::Decoder decoder_;
  CalibrationStore store_;
  std::array<Drive, config::kMaxSlots> drives_{};
  const config::Profile* profile_ = nullptr;

  // Time. 64 bits, so that nothing below has to think about the board's clock starting again after 71 minutes. The
  // lower half is always the board's own clock. The upper half starts at 1, so that 0 can mean "never".
  uint64_t now_;
  uint64_t due_ = 0;  // when this cycle should have begun
  uint32_t loop_count_ = 0;
  uint32_t late_us_ = 0;
  uint32_t loop_time_us_ = 0;
  uint32_t late_score_ = 0;

  link::State state_ = link::State::kSetup;
  uint64_t entered_ = 0;
  uint32_t faults_ = 0;
  uint32_t warnings_ = 0;
  std::array<uint64_t, 32> warned_{};

  Inputs inputs_{};
  bool stop_requested_ = true;  // after a filter of a few milliseconds
  bool contactor_closed_ = false;
  uint32_t stop_cycles_ = 0;
  uint32_t contactor_cycles_ = 0;
  bool contactor_stuck_ = false;
  uint32_t stuck_cycles_ = 0;
  uint64_t permitted_;  // when the board gave its permit for the last time
  uint64_t unstopped_;  // when nobody asked for a stop for the last time
  uint64_t heard_;      // when the computer said something that this board understands for the last time
  float patience_ = config::kHostGone;  // s without a word from it in OFF, until the board takes its permit back
  bool alone_ = false;                  // that has happened
  bool has_opened_ = false;             // the contactor, since the board had to do without its permit
  uint32_t open_cycles_ = 0;
  bool went_dark_ = false;  // the bus, since the contactor opened for the last time
  uint32_t dark_cycles_ = 0;
  uint64_t innocent_;  // when it was closed, or the bus dark, for the last time
  uint32_t low_voltage_cycles_ = 0;
  uint32_t high_voltage_cycles_ = 0;
  uint64_t voltage_agreed_ = 0;
  std::array<std::array<uint8_t, 3>, 4> leg_slots_{};  // for each leg the slots of roll, pitch and flexion, or kNoSlot
  std::array<uint8_t, config::kMaxSlots> overspeed_cycles_{};
  std::array<uint8_t, config::kMaxSlots> mismatch_count_{};
  struct Turning {  // whether the angle of a drive changes as its speed says
    uint64_t at = 0;
    float angle = 0.0F;   // the last one, rad
    float moved = 0.0F;   // how far it turned, by its angle, rad
    float turned = 0.0F;  // and by its speed
  };
  std::array<Turning, config::kMaxSlots> turning_{};
  uint32_t twins_ = 0;  // a bit for each CAN ID that two drives have, once the computer knows it
  std::array<bool, config::kMaxSlots> was_inside_{};  // has been inside its soft limits since arming
  std::array<float, config::kMaxSlots> armed_at_{};   // where it was at arming

  link::Command command_{};
  uint16_t command_sequence_ = 0;
  uint64_t command_time_ = 0;
  uint32_t command_stamp_ = 0;      // the computer's clock
  uint32_t command_period_us_ = 0;  // from one command to the next
  uint32_t commands_since_arming_ = 0;

  enum class Arming : uint8_t { kNo, kAsked, kTimeouts, kAngles };
  Arming arming_ = Arming::kNo;
  uint16_t arming_sequence_ = 0;
  uint64_t arming_deadline_ = 0;
  uint32_t probed_ = 0;       // a bit for each drive that was asked for its angle in the motion mode
  uint64_t quiet_until_ = 0;  // a drive may be writing its ROM until then, and is not lost if it keeps quiet

  bool saving_ = false;
  std::optional<uint16_t> saving_request_;  // whose sequence number the answer carries, if a request asked for it

  struct Access {
    bool waiting = false;
    link::DriveAccess message{};
    bool sent = false;
    uint64_t deadline = 0;
  } access_;

  struct TimeoutTest {
    uint8_t slot = kNoSlot;
    uint64_t speak_again = 0;
    uint64_t asked_at = 0;
    bool by_speed = false;
    float before = 0.0F;
  } test_;

  std::array<uint32_t, kBuses> bus_frames_{};  // in the present measuring window
  std::array<uint8_t, kBuses> bus_load_{};
  uint64_t load_since_ = 0;
  std::array<uint8_t, config::kMaxSlots> turn_{};
  std::array<uint8_t, kBuses> status_turn_{};

  float cell_mean_ = NAN;  // of about the last 0.1 s, before the tare
  float cell_zero_ = 0.0F;

  static constexpr std::size_t kOrdinaryNotices = 32;
  std::array<link::Notice, kOrdinaryNotices + 32> notices_{};  // the rest is kept for faults, so that none gets lost
  std::size_t notice_first_ = 0;
  std::size_t notice_count_ = 0;

  uint16_t sequence_ = 0;
  Outputs outputs_{};
  link::Status status_{};
  std::array<uint8_t, link::kMaxEncoded> buffer_{};
};

}  // namespace trike
