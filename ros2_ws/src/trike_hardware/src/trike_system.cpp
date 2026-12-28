// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The robot, or one leg, as a hardware component of ros2_control.
//
//   configure     opens the port, compares the robot files, chooses the profile. The drives stay limp and tell angles
//   activate      arms the drives. Every joint holds where it is until a controller moves it. If the board refuses, the
//                 connection stays as it is: a new one would open the contactor, and START would never help
//   deactivate    sits down
//   an error      the board sits down by itself when we fall silent. This driver never cuts the drives
//
// If the board stops by itself (stop button, a lost drive, …), write() asks for DEACTIVATE. A person then has to call
// ~/clear, press START and activate again. ~/why says what is in the way. joint.hpp says which controller may move the
// joints, and when. Two more services are for /trike/arm and /trike/sit of trike_bringup: ~/settled says whether the
// first seconds are over in which every joint holds, and ~/give_up ends an activation that is still under way.
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "trike_hardware/board.hpp"
#include "trike_hardware/joint.hpp"

namespace trike_hardware {

namespace config = trike::config;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using link::State;
using std_srvs::srv::Trigger;

// While controllers change over, the controller manager holds a lock and waits for the next cycle of its control loop.
// An answer other than OK from read() or write() would wait for the same lock in this loop, and nobody could arm or sit
// any more until the launch starts anew. So such an answer comes a moment later. Nothing waits for it but a message:
// the board has stopped the drives by itself.
class ChangeOver {
 public:
  void prepared() { ends_in(5.0); }   // as long as /trike/arm lets the controller manager try
  void performed() { ends_in(0.5); }  // it still has to switch the controllers off and on, which takes a few ms
  bool under_way() const { return Clock::now().time_since_epoch().count() < end_; }

 private:
  void ends_in(double time) {
    end_ = (Clock::now() + std::chrono::duration_cast<Clock::duration>(Seconds(time))).time_since_epoch().count();
  }
  std::atomic<Clock::rep> end_{0};
};

namespace {

constexpr double kStale = 0.1;  // s without news from the board while its drives work: the link is broken
constexpr double kLongestCycle = 0.03;  // s. After a pause a target must not run faster to catch up
constexpr const char* kApart = "there is no connection to the board. /trike/arm makes one";
constexpr const char* kWishes[] = {"position", "velocity", "effort", "kp", "kd"};
constexpr const char* kStates[] = {"position", "velocity", "effort"};
constexpr const char* kImu[] = {"orientation.x",      "orientation.y",         "orientation.z",
                                "orientation.w",      "angular_velocity.x",    "angular_velocity.y",
                                "angular_velocity.z", "linear_acceleration.x", "linear_acceleration.y",
                                "linear_acceleration.z"};

template <typename Names>
bool contains(const Names& names, const std::string& name) {
  return std::any_of(std::begin(names), std::end(names), [&](const char* n) { return name == n; });
}

}  // namespace

class TrikeSystem final : public hardware_interface::SystemInterface {
 public:
  ~TrikeSystem() override { services_.reset(); }

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    const auto parameter = [this](const std::string& name) {
      const auto found = info_.hardware_parameters.find(name);
      return found == info_.hardware_parameters.end() ? std::string() : found->second;
    };
    port_ = parameter("port");
    profile_ = find_profile(parameter("profile"));
    if (!profile_ || profile_->slots[0].leg == config::Leg::None) {
      return refuse("the parameter `profile` must be leg or robot, not `" + parameter("profile") + "`");
    }
    const std::string gains = parameter("gains");
    if (gains != "" && gains != "stand" && gains != "walk") {
      return refuse("the parameter `gains` must be stand or walk");
    }
    usual_.kp = gains == "walk" ? config::kWalkKp : config::kStandKp;
    usual_.kd = gains == "walk" ? config::kWalkKd : config::kStandKd;
    const std::string fastest = parameter("fastest");
    char* rest = nullptr;
    usual_.fastest = fastest.empty() ? Joints::kGlide : std::strtod(fastest.c_str(), &rest);
    if (!std::isfinite(usual_.fastest) || usual_.fastest < 0.0 || (rest && *rest != '\0')) {
      return refuse("the parameter `fastest` must be a speed in rad/s, or 0 for no limit but the board's");
    }
    if (info_.joints.size() != profile_->count) {
      return refuse("the profile `" + std::string(profile_->name) + "` has " + std::to_string(profile_->count) +
                    " drives, the description " + std::to_string(info_.joints.size()) + " joints");
    }
    drives_.clear();
    for (const auto& joint : info_.joints) {
      Drive drive;
      while (drive.slot < profile_->count && joint.name != profile_->slots[drive.slot].name) ++drive.slot;
      if (drive.slot == profile_->count) return refuse("no drive moves the joint " + joint.name);
      for (const auto& i : joint.command_interfaces) {
        if (!contains(kWishes, i.name)) return refuse(joint.name + " cannot be commanded by `" + i.name + "`");
      }
      for (const auto& i : joint.state_interfaces) {
        if (!contains(kStates, i.name)) return refuse(joint.name + " does not measure `" + i.name + "`");
      }
      drives_.push_back(drive);
    }
    joints_ = Joints(drives_.size());
    wishes_.assign(drives_.size(), Wish{});
    measured_.assign(drives_.size(), kNothing);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    find_handles();
    offer_services();  // they also answer when there is no board
    report_ = {};
    // The board was silent for a moment or has started again, and it speaks now. A new connection would open the
    // contactor, although a person may have pressed START already.
    if (const auto same = connected(); same && same->speaks()) {
      const std::string problem = same->choose_again();
      return problem.empty() ? agree() : refuse(problem);
    }
    connect(nullptr);
    std::string port = port_;
    if (port.empty()) {
      const std::vector<std::string> found = find_ports();
      if (found.empty()) return refuse("there is no board. Is its USB cable in?");
      if (found.size() > 1) {  // the rig and the leg, or somebody still practices. Never guess whose motors will move
        std::string all;
        for (const std::string& p : found) all += " port:=" + p;
        return refuse("there is more than one board. Unplug one, end the virtual one, or choose:" + all);
      }
      port = found.front();
    }
    auto board = std::make_shared<Board>(port, *profile_, [logger = get_logger()](bool bad, const std::string& text) {
      if (bad) RCLCPP_WARN(logger, "%s", text.c_str());
      else RCLCPP_INFO(logger, "%s", text.c_str());
    });
    if (const std::string problem = board->open(); !problem.empty()) return refuse(problem);
    const link::Identity identity = board->identity();
    const char* what = identity.virtual_board ? "VIRTUAL board" : "Teensy";
    RCLCPP_INFO(get_logger(), "%s at %s, firmware %.32s, profile %s", what, port.c_str(), identity.firmware,
                profile_->name);
    connect(std::move(board));
    return agree();
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override {
    connect(nullptr);
    return agree();
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    for (Drive& d : drives_) {
      d.last.fill(kNothing);
      for (auto& handle : d.wishes) {
        if (handle) set_command(handle, kNothing, true);
      }
    }
    joints_.begin();
    settled_ = kRests;
    stopped_ = false;
    if (const std::string problem = board_->arm(); !problem.empty()) {
      refuse(problem);
      return CallbackReturn::FAILURE;  // stays inactive, with the connection and the board's permit for the 48 V
    }
    greeted_ = 0;  // whoever was switched on before the drives may still hold an old command
    report_ = board_->report();  // the control loop must not take the last word from before for a stop
    RCLCPP_INFO(get_logger(), "The drives work. Every joint holds. Nobody can move one before the first controller has "
                "been switched on for %.0f s.", Joints::kRest);
    return agree();
  }

  // These two run beside the control loop, just before the controllers change over.
  return_type prepare_command_mode_switch(const std::vector<std::string>&, const std::vector<std::string>&) override {
    change_over_.prepared();
    return return_type::OK;
  }

  return_type perform_command_mode_switch(const std::vector<std::string>& start,
                                          const std::vector<std::string>&) override {
    uint32_t theirs = 0;
    for (std::size_t j = 0; j < drives_.size(); ++j) {
      const std::string& name = info_.joints[j].name;
      const bool ours = std::any_of(start.begin(), start.end(), [&](const std::string& wish) {
        return wish.size() > name.size() && wish[name.size()] == '/' && wish.compare(0, name.size(), name) == 0;
      });
      if (ours) theirs |= 1U << j;
    }
    greeted_ |= theirs;
    change_over_.performed();
    return return_type::OK;
  }

  // Also called by the control loop, right after write() has seen that the board stopped by itself. Then the board
  // knows what it does, and nobody may wait here.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    settled_ = kRests;
    if (stopped_) return CallbackReturn::SUCCESS;
    if (const std::string problem = board_->sit(); !problem.empty()) return refuse(problem);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override {
    connect(nullptr);
    return CallbackReturn::SUCCESS;
  }

  // The link is broken. Nothing goes out any more, so the board sits down 0.1 s later. Configure to begin anew.
  CallbackReturn on_error(const rclcpp_lifecycle::State&) override { return CallbackReturn::SUCCESS; }

  return_type read(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (board_->latest(report_)) publish();
    const bool works = report_.status.state == static_cast<uint8_t>(State::kActive);
    if (board_->lost() || (works && report_.age > kStale)) {
      if (change_over_.under_way()) return return_type::OK;
      RCLCPP_ERROR(get_logger(), "Nothing comes from the board any more.");
      return return_type::ERROR;
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (report_.status.state != static_cast<uint8_t>(State::kActive)) {
      if (change_over_.under_way()) return return_type::OK;
      stopped_ = true;
      return return_type::DEACTIVATE;
    }
    const uint32_t greeted = greeted_.exchange(0);
    for (std::size_t j = 0; j < drives_.size(); ++j) {
      if ((greeted >> j & 1U) != 0) joints_.greet(j);
      Drive& d = drives_[j];
      Wish& wish = wishes_[j];
      double* values[] = {&wish.position, &wish.velocity, &wish.effort, &wish.kp, &wish.kd};
      for (std::size_t i = 0; i < d.wishes.size(); ++i) {
        // If somebody else holds the value just now, the one of the last cycle counts.
        if (d.wishes[i]) get_command(d.wishes[i], d.last[i], false);
        *values[i] = d.wishes[i] ? d.last[i] : kNothing;
      }
      measured_[j] = report_.status.slots[d.slot].position;
    }
    const Clock::time_point now = Clock::now();  // our own clock: nobody can set it
    const double time = std::min(Seconds(now - wrote_).count(), kLongestCycle);
    wrote_ = now;
    link::Command command{};
    joints_.command(wishes_, measured_, usual_, time,
                    [&](std::size_t j, const link::SlotCommand& slot) { command.slots[drives_[j].slot] = slot; });
    board_->command(command);
    std::size_t joint = 0;
    settled_ = joints_.stirred(joint) ? static_cast<int>(joint) : joints_.rests() ? kRests : kSettled;
    complain();
    return return_type::OK;
  }

 private:
  using StateHandle = hardware_interface::StateInterface::SharedPtr;
  using CommandHandle = hardware_interface::CommandInterface::SharedPtr;

  struct Drive {
    std::size_t slot = 0;  // where the board has it
    std::array<StateHandle, 3> states{};
    std::array<CommandHandle, 5> wishes{};
    std::array<double, 5> last{kNothing, kNothing, kNothing, kNothing, kNothing};
  };

  // Tells a person why a controller does not get the joints.
  void complain() {
    std::size_t joint = 0;
    const double far = joints_.far(joint);
    if (const std::string stirred = who_stirred(); !stirred.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Nobody can move the joints until the drives start anew: %s.", stirred.c_str());
    } else if (far > 0.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "A controller wants to begin with %s %.2f rad away from where it is. All its joints hold "
                           "until it begins where the robot stands.",
                           info_.joints[joint].name.c_str(), far);
    } else if (joints_.too_early()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "A controller was switched on before the drives. It may still hold an old command, so "
                           "nobody listens to it. Call /trike/sit, then /trike/arm.");
    }
  }

  // Somebody did not wait until the drives had started. Any thread may ask.
  std::string who_stirred() const {
    const int joint = settled_;
    if (joint < 0) return "";
    return "a program still sends motions: it wanted to move " + info_.joints[static_cast<std::size_t>(joint)].name +
           " right after the start. End it before you arm again";
  }

  CallbackReturn refuse(const std::string& why) {
    RCLCPP_ERROR(get_logger(), "%s.", why.c_str());
    std::lock_guard lock(mutex_);
    why_ = why;
    return CallbackReturn::ERROR;
  }

  CallbackReturn agree() {
    std::lock_guard lock(mutex_);
    why_.clear();
    return CallbackReturn::SUCCESS;
  }

  // Services and diagnostics run in other threads. They work with a copy of the pointer, so the board cannot vanish
  // under their hands. The old one closes its port here, not in the middle of an answer.
  void connect(std::shared_ptr<Board> board) {
    std::lock_guard lock(mutex_);
    board_ = std::move(board);
  }

  std::shared_ptr<Board> connected() const {
    std::lock_guard lock(mutex_);
    return board_;
  }

  // Looking a name up takes time that the control loop does not have.
  void find_handles() {
    const auto state = [this](const std::string& name) {
      return has_state(name) ? get_state_interface_handle(name) : nullptr;
    };
    for (std::size_t j = 0; j < drives_.size(); ++j) {
      const std::string& name = info_.joints[j].name;
      for (std::size_t i = 0; i < std::size(kStates); ++i) drives_[j].states[i] = state(name + "/" + kStates[i]);
      for (std::size_t i = 0; i < std::size(kWishes); ++i) {
        const std::string wish = name + "/" + kWishes[i];
        drives_[j].wishes[i] = has_command(wish) ? get_command_interface_handle(wish) : nullptr;
      }
    }
    sensors_.clear();
    for (const auto& sensor : info_.sensors) {
      for (const auto& i : sensor.state_interfaces) {
        const auto value = source(sensor.name, i.name);
        if (!value) RCLCPP_WARN(get_logger(), "The board does not measure %s/%s.", sensor.name.c_str(), i.name.c_str());
        else sensors_.push_back({state(sensor.name + "/" + i.name), value});
      }
    }
  }

  // Where in a Status a sensor's value stands.
  using Source = std::function<double(const link::Status&)>;
  Source source(const std::string& sensor, const std::string& value) const {
    if (sensor == "imu") {
      static constexpr std::size_t kOrientation[] = {1, 2, 3, 0};  // the board sends w first
      for (std::size_t i = 0; i < std::size(kImu); ++i) {
        if (value != kImu[i]) continue;
        if (i < 4) return [i](const link::Status& s) { return s.orientation[kOrientation[i]]; };
        if (i < 7) return [i](const link::Status& s) { return s.angular_velocity[i - 4]; };
        return [i](const link::Status& s) { return s.linear_acceleration[i - 7]; };
      }
    }
    if (sensor == "power") {
      if (value == "voltage") return [](const link::Status& s) { return s.bus_voltage; };
      if (value == "current") return [](const link::Status& s) { return s.bus_current; };
    }
    if (sensor == "temperature") {
      for (std::size_t i = 0; i < profile_->count; ++i) {
        if (value == profile_->slots[i].name) return [i](const link::Status& s) { return s.slots[i].temperature; };
      }
      for (std::size_t i = 0; i < 4; ++i) {
        if (value != "case_" + std::to_string(i + 1)) continue;
        return [i](const link::Status& s) { return s.case_temperature[i]; };
      }
    }
    return {};
  }

  void publish() {
    const link::Status& s = report_.status;
    for (const Drive& d : drives_) {
      const link::SlotState& slot = s.slots[d.slot];
      const double values[] = {slot.position, slot.velocity, slot.torque};
      for (std::size_t i = 0; i < d.states.size(); ++i) {
        if (d.states[i]) std::ignore = d.states[i]->set_value(values[i], false);
      }
    }
    for (const auto& [handle, value] : sensors_) std::ignore = handle->set_value(value(s), false);
  }

  void offer_services() {
    if (services_ || !get_node()) return;
    services_ = std::make_unique<Services>(get_node());
    services_->clear = get_node()->create_service<Trigger>(
        "~/clear", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr answer) {
          const auto board = connected();
          const bool needed = board && board->stopped();
          const std::string problem = board ? board->clear() : kApart;
          answer->success = problem.empty();
          answer->message = !problem.empty() ? problem
                            : needed         ? "Cleared. Turn the red button back and press START."
                                             : "There is nothing to clear.";
        });
    services_->why = get_node()->create_service<Trigger>(
        "~/why", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr answer) {
          const auto board = connected();
          std::string now = board ? board->trouble() : "";
          if (now.empty()) now = who_stirred();
          std::lock_guard lock(mutex_);
          answer->message = now.empty() ? why_ : now;
          if (!board && why_.empty()) answer->message = kApart;
          answer->success = answer->message.empty();
        });
    // Success: every joint holds, and from now on a program may move them. No message: the first seconds are not over.
    services_->settled = get_node()->create_service<Trigger>(
        "~/settled", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr answer) {
          const auto board = connected();
          answer->message = board ? board->trouble() : kApart;
          if (answer->message.empty()) answer->message = who_stirred();
          answer->success = answer->message.empty() && settled_ == kSettled;
        });
    services_->give_up = get_node()->create_service<Trigger>(
        "~/give_up", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr answer) {
          const auto board = connected();
          answer->message = board ? board->sit() : "";
          answer->success = answer->message.empty();
        });
    services_->updater.setHardwareID(profile_->name);
    services_->updater.add("board", [this](diagnostic_updater::DiagnosticStatusWrapper& d) { tell_board(d); });
    for (std::size_t i = 0; i < profile_->count; ++i) {
      services_->updater.add(profile_->slots[i].name,
                             [this, i](diagnostic_updater::DiagnosticStatusWrapper& d) { tell_drive(d, i); });
    }
  }

  void tell_board(diagnostic_updater::DiagnosticStatusWrapper& d) {
    using D = diagnostic_msgs::msg::DiagnosticStatus;
    const auto board = connected();
    if (!board || board->lost()) return d.summary(D::ERROR, "no connection");
    const Board::Report r = board->report();
    const link::Status& s = r.status;
    const std::string faults = names(s.faults, link::fault::name), warnings = names(s.warnings, link::warning::name);
    const char* state = link::name(static_cast<State>(s.state));
    if (r.age > kStale) d.summary(D::ERROR, "silent");
    else if (!faults.empty()) d.summary(D::ERROR, "stopped: " + faults);
    else if (!warnings.empty()) d.summary(D::WARN, std::string(state) + ", " + warnings);
    else d.summary(D::OK, state);
    d.add("state", state);
    d.add("faults", faults);
    d.add("warnings", warnings);
    d.add("inputs", names(s.inputs, link::input::name));
    d.addf("48 V bus (V)", "%.1f", s.bus_voltage);
    d.addf("48 V bus (A)", "%.2f", s.bus_current);
    d.addf("last news (ms)", "%.1f", 1000.0 * r.age);
    d.add("broken packets", r.dropped);
    d.add("longest cycle now (us)", s.loop_time_us);
    d.addf("CAN load (%)", "%u %u %u", s.can_load[0], s.can_load[1], s.can_load[2]);
  }

  void tell_drive(diagnostic_updater::DiagnosticStatusWrapper& d, std::size_t i) {
    using D = diagnostic_msgs::msg::DiagnosticStatus;
    const auto board = connected();
    if (!board || board->lost()) return d.summary(D::ERROR, "no connection");
    const link::SlotState slot = board->report().status.slots[i];
    const std::string errors = names(slot.drive_errors, link::drive_error::name);
    const std::string flags = names(slot.flags, link::slot_flag::name);
    if ((slot.flags & link::slot_flag::kOnline) == 0) d.summary(D::WARN, "silent");
    else if (!errors.empty()) d.summary(D::ERROR, errors);
    else if ((slot.flags & link::slot_flag::kFullLimits) == 0) d.summary(D::WARN, "not calibrated: 3 N·m, 20 rpm");
    else if (slot.temperature >= config::kTemperatureWarn) d.summary(D::WARN, "warm");
    else d.summary(D::OK, "good");
    d.add("temperature (C)", static_cast<int>(slot.temperature));
    d.add("errors", errors);
    d.add("flags", flags);
    d.add("missed answers", slot.missed);
    d.add("CAN number", static_cast<int>(profile_->slots[i].node));
  }

  struct Services {
    explicit Services(const rclcpp::Node::SharedPtr& node) : updater(node) {}
    diagnostic_updater::Updater updater;
    rclcpp::Service<Trigger>::SharedPtr clear;
    rclcpp::Service<Trigger>::SharedPtr why;
    rclcpp::Service<Trigger>::SharedPtr settled;
    rclcpp::Service<Trigger>::SharedPtr give_up;
  };

  std::string port_;
  const config::Profile* profile_ = nullptr;
  Usual usual_;
  std::vector<Drive> drives_;  // in the order of the description, like the next three
  Joints joints_{0};           // belongs to the control loop
  std::atomic<uint32_t> greeted_{0};  // for these joints somebody has switched a controller on
  // What the control loop knows about the first seconds: they last, they are over, or the joint that somebody wanted to
  // move meanwhile.
  static constexpr int kRests = -2, kSettled = -1;
  std::atomic<int> settled_{kRests};
  ChangeOver change_over_;
  std::vector<Wish> wishes_;
  std::vector<double> measured_;
  Clock::time_point wrote_{};  // when the last command went out
  std::vector<std::pair<StateHandle, Source>> sensors_;
  mutable std::mutex mutex_;  // for the next two, see connect()
  std::shared_ptr<Board> board_;
  std::string why_;  // what was in the way the last time
  std::unique_ptr<Services> services_;
  Board::Report report_;  // belongs to the control loop, like the next one
  bool stopped_ = false;  // the board has stopped by itself
};

}  // namespace trike_hardware

PLUGINLIB_EXPORT_CLASS(trike_hardware::TrikeSystem, hardware_interface::SystemInterface)
