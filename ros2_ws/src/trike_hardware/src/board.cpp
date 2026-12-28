// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "trike_hardware/board.hpp"

#include <fcntl.h>
#include <glob.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

namespace trike_hardware {

namespace config = trike::config;
using link::Action;
using link::Result;
using link::State;

namespace {

constexpr uint8_t kSilence = 20;    // tenths of a second. After that the board takes its permit for the 48 V back
constexpr double kAlive = 0.5;      // s between two signs of life
constexpr double kPace = 0.95 / config::kHostHz;  // s between two commands. The board draws a line from one to the next
constexpr double kLetGo = 0.6;       // s that the board may need until each drive has confirmed that it let go
constexpr double kPowerUp = 2.0;     // s that the power may need after START until it is there
constexpr double kAwake = 4.0;       // s that a drive may need after START until it has told its name
constexpr double kHoldLonger = 0.5;  // s that this thread keeps holding after the drives work, for the control loop
constexpr double kSilent = 1.0;      // s without news: the connection is broken, not just a busy computer
constexpr const char* kEnough = "somebody said sit meanwhile";

Seconds seconds(double value) { return Seconds(value); }

Clock::time_point after(Clock::time_point now, double value) {
  return now + std::chrono::duration_cast<Clock::duration>(seconds(value));
}

// What belongs to every session. All other events are worth a warning, those of a later firmware too.
bool is_ordinary(link::Event event) {
  switch (event) {
    case link::Event::kBoot:
    case link::Event::kStateChanged:
    case link::Event::kFaultCleared:
    case link::Event::kWarningSet:
    case link::Event::kDriveOnline:
    case link::Event::kContactor:
    case link::Event::kCalibrationSaved:
    case link::Event::kTimeoutTested: return true;
    default: return false;
  }
}

}  // namespace

const config::Profile* find_profile(const std::string& name) {
  for (const config::Profile& p : config::kProfiles) {
    if (name == p.name) return &p;
  }
  return nullptr;
}

std::vector<std::string> find_ports() {
  std::vector<std::string> ports;
  for (const char* pattern : {"/dev/serial/by-id/usb-Teensyduino*", "/tmp/trike_board"}) {
    glob_t found{};
    if (::glob(pattern, 0, nullptr, &found) == 0) {
      ports.insert(ports.end(), found.gl_pathv, found.gl_pathv + found.gl_pathc);
    }
    ::globfree(&found);
  }
  return ports;
}

std::string names(uint32_t bits, const char* (*name)(unsigned)) {
  std::string text;
  for (unsigned bit = 0; bit < 32; ++bit) {
    if (bits >> bit & 1U) text += (text.empty() ? "" : ", ") + std::string(name(bit));
  }
  return text;
}

struct Board::Question {
  link::Type type;
  const void* payload;
  std::size_t size;
  bool sent = false;
  uint16_t sequence = 0;
  std::optional<link::Ack> answer;
};

Board::Board(std::string port, const config::Profile& profile, Log log)
    : port_(std::move(port)), profile_(profile), log_(std::move(log)) {}

Board::~Board() {
  if (thread_.joinable()) {
    if (!lost_) {
      sit();
      select(0, 0.5, 2);  // the board takes its permit back at once
    }
    end_ = true;
    const uint64_t one = 1;
    (void)!::write(bell_, &one, sizeof one);
    thread_.join();
  }
  if (file_ >= 0) ::close(file_);
  if (bell_ >= 0) ::close(bell_);
}

// --- for everybody but the control loop ------------------------------------------------------------------------------

std::string Board::open() {
  file_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  const int error = file_ < 0 ? errno : 0;
  if (error == ENOENT) return "there is no " + port_ + ". Is the board's USB cable in?";
  if (error == EACCES) {
    return port_ + " is not open to you. The rule for the board's port is missing: chapter 6 of docs/guide";
  }
  if (error == EBUSY || (file_ >= 0 && ::flock(file_, LOCK_EX | LOCK_NB) != 0)) {
    return port_ + " is in use by another program. End that one first";
  }
  if (file_ < 0) return port_ + " cannot be opened: " + std::strerror(error);
  termios t{};
  if (::tcgetattr(file_, &t) != 0) return port_ + " is no serial port";
  ::cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // closing the port must not restart the board
  ::cfsetspeed(&t, B115200);                   // USB does not care
  ::tcsetattr(file_, TCSANOW, &t);
  ::tcflush(file_, TCIOFLUSH);
  bell_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  out_.push_back(0);  // ends whatever half a packet the board may have in its ear
  thread_ = std::thread([this] { run(); });

  std::unique_lock lock(mutex_);
  if (!news_.wait_for(lock, seconds(3.0), [this] { return known_ || lost_; }) || lost_) {
    return "nobody answers at " + port_ + ". Is the program on the Teensy? Chapter 7 of docs/guide";
  }
  if (identity_.config_hash != config::kConfigHash) {
    char text[200];
    std::snprintf(text, sizeof text,
                  "the board was built from other robot files (0x%08X) than this driver (0x%08X). Build both from the "
                  "same copy of the repository, and flash the board: chapter 7 of docs/guide",
                  identity_.config_hash, config::kConfigHash);
    return text;
  }
  // No serial monitor may take away what the board says. The virtual board's port is a pseudo terminal: that would keep
  // the mark after us, and then only root could open it again.
  if (!identity_.virtual_board) ::ioctl(file_, TIOCEXCL);
  lock.unlock();

  // A program that was killed may have left the drives at work. They sit down by themselves within about a second.
  if (!wait(3.0, [this] { return count_ > 0 && (is(State::kSetup) || is(State::kOff) || is(State::kFault)); })) {
    return "the board is still at work for another program";
  }
  const Report now = report();
  if (now.status.state == static_cast<uint8_t>(State::kFault)) {
    if (now.status.profile == profile_.id) return "";  // a person has to clear it
    if (const std::string problem = clear(); !problem.empty()) return problem;
  }
  return choose();
}

std::optional<link::Ack> Board::select(uint8_t profile, double limit, int tries) {
  link::SelectProfile select{};
  select.config_hash = config::kConfigHash;
  select.profile = profile;
  select.silence = kSilence;
  const auto patience = after(Clock::now(), kLetGo);
  for (;;) {
    const auto answer = ask(select, limit, tries);
    // The board refuses until every drive has confirmed that it let go.
    if (!answer || answer->result != static_cast<uint8_t>(Result::kWrongState) || Clock::now() > patience) {
      return answer;
    }
    wait(0.05, [] { return false; });
  }
}

std::string Board::choose() {
  const auto choice = select(profile_.id, 1.0, 3);
  if (!choice) return "the board does not answer";
  if (choice->result != static_cast<uint8_t>(Result::kOk)) {
    return std::string("the board refuses the profile `") + profile_.name + "`: " +
           link::name(static_cast<Result>(choice->result));
  }
  if (!wait(1.0, [this] { return status_.profile == profile_.id; })) return "the board did not change its profile";
  return "";
}

bool Board::powered() const {
  // A contactor without its permit is about to open: after a fault only START brings the power back.
  constexpr auto both = link::input::kContactorClosed | link::input::kContactorPermitted;
  return (status_.inputs & both) == both;
}

std::string Board::choose_again() {
  {
    std::lock_guard lock(mutex_);
    if (!is(State::kSetup)) return "";
  }
  return choose();
}

std::string Board::broken() const {
  const bool silent = count_ == 0 || Seconds(Clock::now() - came_).count() > kSilent;
  return lost_ || silent ? "nothing comes from the board any more. Is its USB cable in?" : "";
}

std::string Board::obstacle() const {
  if (const std::string link = broken(); !link.empty()) return link;
  if (status_.faults != 0 || is(State::kFault)) {
    return "the board has stopped (" + stopped_by() + "). Look for the reason, then call /trike/clear";
  }
  if (is(State::kSetup)) return "the board has started again. Call /trike/clear";
  if (!is(State::kOff)) {
    return std::string("the board is not ready, it says ") + link::name(static_cast<State>(status_.state));
  }
  if (!powered()) return "there is no 48 V. Turn the red button back and press START, again if nothing happens";
  return "";
}

std::string Board::trouble() {
  std::lock_guard lock(mutex_);
  return is(State::kActive) ? broken() : obstacle();
}

bool Board::speaks() {
  std::lock_guard lock(mutex_);
  return broken().empty();
}

bool Board::stopped() {
  std::lock_guard lock(mutex_);
  return status_.faults != 0 || is(State::kFault) || is(State::kSetup);
}

std::string Board::arm() {
  {
    std::lock_guard lock(mutex_);
    arming_ = true;
    armer_ = std::this_thread::get_id();
    enough_ = false;
  }
  std::string problem = start();
  bool enough = false;
  {
    std::lock_guard lock(mutex_);
    enough = enough_;
    if (enough || !problem.empty()) stream_ = Stream::kNone;
  }
  if (enough) {  // our ARM may have reached the board after the other thread's SIT
    let_go();
    problem = kEnough;
  }
  {
    std::lock_guard lock(mutex_);
    arming_ = false;
  }
  news_.notify_all();
  return problem;
}

std::string Board::start() {
  if (const std::string problem = choose_again(); !problem.empty()) return problem;
  // Somebody may have pressed START just now. It takes a moment until the power is there.
  wait(kPowerUp, [this] { return enough_ || powered() || !is(State::kOff) || status_.faults != 0; });
  {
    std::lock_guard lock(mutex_);
    if (const std::string problem = obstacle(); !problem.empty()) return problem;
  }
  // After START a drive needs a moment before it says who it is. If one stays silent, ARM will say which.
  wait(kAwake, [this] {
    constexpr auto awake = link::slot_flag::kOnline | link::slot_flag::kModelMatches;
    return enough_ || std::all_of(status_.slots, status_.slots + profile_.count,
                                  [](const link::SlotState& slot) { return (slot.flags & awake) == awake; });
  });
  {
    std::lock_guard lock(mutex_);
    if (enough_) return kEnough;
    target_ = {};
    hold(target_);
    stream_ = Stream::kHold;
    hold_until_ = after(Clock::now(), 6.0);
  }
  link::Request request{};
  request.action = static_cast<uint8_t>(Action::kArm);
  const auto ack = ask(request, 2.5, 1);  // the first time after START the drives are asked a lot
  if (!ack) return "the board does not answer";
  if (ack->result != static_cast<uint8_t>(Result::kOk)) {
    const auto result = static_cast<Result>(ack->result);
    std::string who;
    for (unsigned i = 0; i < profile_.count; ++i) {
      if (ack->detail >> i & 1U) who += (who.empty() ? "" : ", ") + std::string(profile_.slots[i].name);
    }
    if (result == Result::kNotReady) {
      std::lock_guard lock(mutex_);
      who = names(ack->detail, link::fault::name) + culprits();
    }
    return std::string("the board does not start the drives: ") + link::name(result) +
           (who.empty() ? "" : " (" + who + ")");
  }
  wait(3.0, [this] { return enough_ || (!is(State::kOff) && !is(State::kArming)); });
  std::lock_guard lock(mutex_);
  if (!is(State::kActive)) return "the drives did not start: " + stopped_by();
  hold_until_ = after(Clock::now(), kHoldLonger);
  return "";
}

std::string Board::sit() {
  {
    std::lock_guard lock(mutex_);
    enough_ = true;
    if (!arming_ && !is(State::kActive) && !is(State::kArming) && !is(State::kSitting)) {
      stream_ = Stream::kNone;
      return "";
    }
  }
  news_.notify_all();
  return let_go();
}

std::string Board::let_go() {
  link::Request request{};
  request.action = static_cast<uint8_t>(Action::kSit);
  ask(request, 0.3, 3);
  const auto me = std::this_thread::get_id();
  std::unique_lock lock(mutex_);
  stream_ = Stream::kNone;
  const bool done = news_.wait_for(lock, seconds(config::kSitTime + 1.0), [&] {
    const bool limp = is(State::kOff) || is(State::kFault) || is(State::kSetup);
    return lost_ || (limp && (!arming_ || me == armer_));
  });
  return done && !lost_ ? "" : "the board did not say that it has sat down";
}

std::string Board::clear() {
  if (const std::string problem = choose_again(); !problem.empty()) return problem;
  link::Request request{};
  request.action = static_cast<uint8_t>(Action::kClear);
  const auto ack = ask(request, 1.0, 2);
  if (!ack) return "the board does not answer";
  if (ack->result == static_cast<uint8_t>(Result::kOk)) {
    if (!wait(1.0, [this] { return !is(State::kFault); })) return "the board did not leave FAULT";
    return report().status.profile == profile_.id ? choose() : "";  // it may never have heard how soon we count as gone
  }
  std::lock_guard lock(mutex_);
  if (ack->result == static_cast<uint8_t>(Result::kWrongState) && status_.faults == 0) return "";  // nothing to clear
  return std::string("the board does not clear: ") + link::name(static_cast<Result>(ack->result)) + " (" +
         stopped_by() + ")";
}

Board::Report Board::report() {
  std::lock_guard lock(mutex_);
  return {status_, count_ ? Seconds(Clock::now() - came_).count() : 1e9, count_, dropped_};
}

link::Identity Board::identity() {
  std::lock_guard lock(mutex_);
  return identity_;
}

std::string Board::stopped_by() const {
  if (status_.faults != 0) return names(status_.faults, link::fault::name);
  return link::name(static_cast<State>(status_.state));
}

std::string Board::culprits() const {
  std::string text;
  for (std::size_t i = 0; i < profile_.count; ++i) {
    const link::SlotState& slot = status_.slots[i];
    std::string why;
    if ((slot.flags & link::slot_flag::kOnline) == 0) why = "does not answer";
    else if (slot.drive_errors != 0) why = "reports " + names(slot.drive_errors, link::drive_error::name);
    else if (slot.temperature >= config::kTemperatureLimit)
      why = "has " + std::to_string(static_cast<int>(slot.temperature)) + " °C";
    else if ((slot.flags & link::slot_flag::kModelMatches) == 0) why = "is not the motor that belongs there";
    if (!why.empty()) text += (text.empty() ? ": " : ", ") + std::string(profile_.slots[i].name) + " " + why;
  }
  return text;
}

bool Board::wait(double limit, const std::function<bool()>& until) {
  std::unique_lock lock(mutex_);
  return news_.wait_for(lock, seconds(limit), [&] { return lost_ || until(); }) && !lost_;
}

template <typename T>
std::optional<link::Ack> Board::ask(const T& message, double limit, int tries) {
  for (int i = 0; i < tries && !lost_; ++i) {
    Question question{link::TypeOf<T>::value, &message, sizeof(T), false, 0, {}};
    std::unique_lock lock(mutex_);
    questions_.push_back(&question);
    const uint64_t one = 1;
    (void)!::write(bell_, &one, sizeof one);
    news_.wait_for(lock, seconds(limit), [&] { return question.answer.has_value() || lost_; });
    questions_.erase(std::find(questions_.begin(), questions_.end(), &question));
    if (question.answer) return question.answer;
  }
  return {};
}

// --- for the control loop --------------------------------------------------------------------------------------------

bool Board::latest(Report& report) {
  std::unique_lock lock(mutex_, std::try_to_lock);
  if (!lock || count_ == 0) return false;
  report.age = Seconds(Clock::now() - came_).count();
  if (count_ == seen_) return false;
  seen_ = count_;
  report.status = status_;
  report.count = count_;
  report.dropped = dropped_;
  return true;
}

void Board::command(const link::Command& command) {
  {
    std::unique_lock lock(mutex_, std::try_to_lock);
    if (!lock || stream_ == Stream::kNone) return;  // the next one comes in a moment
    target_ = command;
    fresh_ = true;
    stream_ = Stream::kFollow;
  }
  const uint64_t one = 1;
  (void)!::write(bell_, &one, sizeof one);
}

// --- the thread ------------------------------------------------------------------------------------------------------

void Board::run() {
  while (!end_) {
    pollfd wanted[2] = {{file_, static_cast<short>(POLLIN | (out_.empty() ? 0 : POLLOUT)), 0}, {bell_, POLLIN, 0}};
    ::poll(wanted, 2, 2);
    if (wanted[1].revents & POLLIN) {
      uint64_t rings = 0;
      (void)!::read(bell_, &rings, sizeof rings);
    }
    if (wanted[0].revents & (POLLHUP | POLLERR | POLLNVAL) || !receive()) {
      lost_ = true;
      log_(true, "The board is gone: " + port_ + ". Is its USB cable in?");
      news_.notify_all();
      return;
    }
    send_due(Clock::now());
    if (!out_.empty()) {
      const ssize_t size = ::write(file_, out_.data(), out_.size());
      if (size > 0) out_.erase(out_.begin(), out_.begin() + size);
    }
  }
}

bool Board::receive() {
  uint8_t in[4096];
  for (;;) {
    const ssize_t size = ::read(file_, in, sizeof in);
    if (size < 0) return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
    if (size == 0) return true;
    for (ssize_t i = 0; i < size; ++i) {
      if (decoder_.feed(in[i])) take(decoder_.packet());
    }
    dropped_ = decoder_.dropped();
    if (size < static_cast<ssize_t>(sizeof in)) return true;
  }
}

void Board::take(const link::Packet& packet) {
  link::Notice notice{};
  if (packet.read(notice)) {
    const auto event = static_cast<link::Event>(notice.event);
    const bool bits = std::isfinite(notice.value) && notice.value >= 0.0F;
    const unsigned value = bits ? static_cast<unsigned>(notice.value) : 0U;
    std::string text = link::name(event);
    if (notice.slot < profile_.count) text = std::string(profile_.slots[notice.slot].name) + ": " + text;
    if (event == link::Event::kStateChanged) text += std::string(" to ") + link::name(static_cast<State>(value));
    else if (event == link::Event::kFaultSet || event == link::Event::kFaultCleared)
      text += std::string(" ") + link::fault::name(value);
    else if (event == link::Event::kWarningSet) text += std::string(" ") + link::warning::name(value);
    else if (event == link::Event::kDriveError) text += " " + names(value, link::drive_error::name);
    else if (bits) text += ", value " + std::to_string(value);  // firmware/LINK.md says what it means
    log_(!is_ordinary(event), "Board: " + text);
    return;
  }
  link::Identity identity{};
  link::Ack ack{};
  bool news = false;
  {
    std::lock_guard lock(mutex_);
    if (packet.read(identity)) {
      if (known_ && identity.uptime_ms < identity_.uptime_ms) log_(true, "The board has started again.");
      identity_ = identity;
      known_ = news = true;
    } else if (packet.read(ack)) {
      for (Question* q : questions_) {
        if (q->sent && q->sequence == ack.sequence) q->answer = ack;
      }
      news = true;
    } else if (packet.read(status_)) {
      came_ = Clock::now();
      ++count_;
      news = true;
      // A limp joint may still move while the board checks. What counts is where it is when the drives take over.
      if (stream_ == Stream::kHold && is(State::kOff)) hold(target_);
      if (stream_ == Stream::kFollow && !is(State::kActive) && !is(State::kArming)) stream_ = Stream::kNone;
    }
  }
  if (news) news_.notify_all();
}

void Board::hold(link::Command& command) const {
  for (std::size_t i = 0; i < profile_.count; ++i) {
    link::SlotCommand& slot = command.slots[i];
    slot = {};
    if (!std::isfinite(status_.slots[i].position)) continue;  // it does not answer: no torque
    slot.position = status_.slots[i].position;
    slot.kp = config::kStandKp;
    slot.kd = config::kStandKd;
    slot.mode = static_cast<uint8_t>(link::Mode::kImpedance);
  }
}

void Board::send_due(Clock::time_point now) {
  std::lock_guard lock(mutex_);
  for (Question* q : questions_) {
    if (q->sent) continue;
    transmit(q->type, q->payload, q->size, &q->sequence);
    q->sent = true;
  }
  if (stream_ == Stream::kHold && now > hold_until_) stream_ = Stream::kNone;
  const bool due = now - streamed_ >= seconds(kPace);
  if (due && ((stream_ == Stream::kFollow && fresh_) || stream_ == Stream::kHold)) {
    transmit(link::Type::kCommand, &target_, sizeof target_);
    streamed_ = now;
    fresh_ = false;
  }
  if (now - spoke_ >= seconds(kAlive)) transmit(link::Type::kHello, nullptr, 0);
}

void Board::transmit(link::Type type, const void* payload, std::size_t size, uint16_t* sequence) {
  if (out_.size() > 4 * link::kMaxEncoded) return;  // the port is stuck. The board will sit down, as it should
  const auto now = Clock::now();
  const auto us = static_cast<uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count());
  stamp_ = us - stamp_ == 0U ? stamp_ + 1U : us;  // no two alike: the board divides by the time between two commands
  uint8_t packet[link::kMaxEncoded];
  const std::size_t length = link::encode(type, ++sequence_, stamp_, payload, size, packet);
  out_.insert(out_.end(), packet, packet + length);
  if (sequence) *sequence = sequence_;
  spoke_ = now;
}

}  // namespace trike_hardware
