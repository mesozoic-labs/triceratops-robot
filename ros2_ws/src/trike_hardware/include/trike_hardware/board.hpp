// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The Teensy at the other end of a USB cable, or the virtual board. No ROS in here.
//
// A thread of its own talks to the board: it reads what comes, says "I am still here" twice a second, and sends the
// newest command at the pace that the board expects. So the control loop only swaps values with this thread, and
// never waits for a cable. If the control loop stands still, nothing is sent, and the board sits down by itself.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "trike/link.hpp"
#include "trike/link_messages.hpp"
#include "trike/robot_config.hpp"

namespace trike_hardware {

namespace link = trike::link;
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;

const trike::config::Profile* find_profile(const std::string& name);  // nullptr if there is none of that name

// The ports of all Teensys, and that of a virtual board if one runs.
std::vector<std::string> find_ports();

// Names of all bits that are set, for a person.
std::string names(uint32_t bits, const char* (*name)(unsigned));

class Board {
 public:
  struct Report {
    link::Status status{};
    double age = 1e9;       // s since it arrived
    uint32_t count = 0;     // how many have arrived
    uint32_t dropped = 0;   // broken packets
  };

  using Log = std::function<void(bool bad, const std::string& text)>;

  Board(std::string port, const trike::config::Profile& profile, Log log);
  ~Board();  // sits down if it has to, takes the permit back and closes the port
  Board(const Board&) = delete;
  Board& operator=(const Board&) = delete;

  // Each of these waits for the board, a few seconds at most. They return what is in the way, or nothing if it worked.
  // sit() from another thread also ends an arm() that is still under way.
  std::string open();
  std::string arm();
  std::string sit();
  std::string clear();
  std::string choose_again();  // the profile, if the board has forgotten it because it has started again

  // For the control loop: they never wait. latest() is false if there is nothing newer than last time.
  bool latest(Report& report);
  void command(const link::Command& command);

  // For everybody else.
  std::string trouble();  // what keeps the drives from working now, or nothing
  bool stopped();         // a person has to look and call clear()
  bool speaks();          // news have come within the last second
  Report report();
  link::Identity identity();
  bool lost() const { return lost_; }  // the port is gone for good

 private:
  struct Question;

  std::optional<link::Ack> select(uint8_t profile, double seconds, int tries);
  std::string choose();        // the profile, and how soon the board counts us as gone
  std::string start();         // the drives
  std::string let_go();        // SIT, until the drives are limp
  bool is(link::State state) const { return status_.state == static_cast<uint8_t>(state); }  // with the mutex held
  bool powered() const;                                                                      // the same

  void run();
  bool receive();
  void take(const link::Packet& packet);
  void send_due(Clock::time_point now);
  void transmit(link::Type type, const void* payload, std::size_t size, uint16_t* sequence = nullptr);
  void hold(link::Command& command) const;  // every joint where it is
  template <typename T>
  std::optional<link::Ack> ask(const T& message, double seconds, int tries);
  bool wait(double seconds, const std::function<bool()>& until);  // until is called with the mutex held
  std::string obstacle() const;                                   // with the mutex held, like the next four
  std::string broken() const;                                     // the connection
  std::string stopped_by() const;
  std::string culprits() const;                                   // the drives that are not ready, and why

  const std::string port_;
  const trike::config::Profile& profile_;
  const Log log_;
  int file_ = -1;
  int bell_ = -1;  // wakes the thread
  std::thread thread_;
  std::atomic<bool> end_{false};
  std::atomic<bool> lost_{false};

  std::mutex mutex_;  // for everything below. Nobody holds it for longer than it takes to copy a Status
  std::condition_variable news_;
  link::Identity identity_{};
  bool known_ = false;  // an Identity has come
  link::Status status_{};
  Clock::time_point came_{};
  uint32_t count_ = 0;
  std::deque<Question*> questions_;

  // What to stream. The board begins to move only with a stream, so while it arms this thread keeps the joints where
  // they are. The control loop takes over with its first command. If that does not come, the stream ends.
  enum class Stream { kNone, kHold, kFollow } stream_ = Stream::kNone;
  link::Command target_{};
  bool fresh_ = false;  // target_ has not been sent yet
  Clock::time_point hold_until_{};
  bool arming_ = false;     // a thread is in arm() ...
  std::thread::id armer_;   // ... this one ...
  bool enough_ = false;     // ... and another one has said sit() since

  // Only the thread itself uses these.
  link::Decoder decoder_;
  std::atomic<uint32_t> dropped_{0};
  uint16_t sequence_ = 0;
  uint32_t stamp_ = 0;
  Clock::time_point spoke_{};
  Clock::time_point streamed_{};
  std::vector<uint8_t> out_;  // what the port has not taken yet

  uint32_t seen_ = 0;  // for latest()
};

}  // namespace trike_hardware
