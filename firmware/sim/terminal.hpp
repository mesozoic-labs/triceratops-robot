// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The virtual board's USB port and its controls: a pseudo-terminal that looks like a serial port, and lines of text
// from the keyboard or from a named pipe. Linux and macOS.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace sim {

// Opened at a fixed path, so that a program finds it again after a restart.
class Port {
 public:
  explicit Port(std::string path) : path_(std::move(path)) { open(); }
  ~Port() { close(); }
  Port(const Port&) = delete;
  Port& operator=(const Port&) = delete;

  void open();   // plugs the cable in
  void close();  // pulls it out: a program that has the port open gets an error, as in life
  void plug(bool in) { in ? open() : close(); }

  std::vector<uint8_t> read();
  void write(const std::vector<uint8_t>& data);
  bool has_room() const { return waiting_.size() < 65'536; }  // false once the reader is 0.2 s behind

 private:
  std::string path_;
  int board_end_ = -1;
  int computer_end_ = -1;  // kept open, so that the settings stay when a program closes the port
  std::vector<uint8_t> waiting_;
  int alone_ = 0;  // cycles without a sign of anybody
};

class Controls {
 public:
  explicit Controls(std::string pipe);
  ~Controls();
  Controls(const Controls&) = delete;
  Controls& operator=(const Controls&) = delete;

  std::vector<std::string> lines();  // that have come since the last call

 private:
  struct Source {
    int fd;
    std::string text;
  };
  std::string pipe_;
  std::vector<Source> sources_;
};

// Refuses a second board at the same path. The lock ends with the program, however it ends.
class Lock {
 public:
  explicit Lock(const std::string& path);
  ~Lock();
  Lock(const Lock&) = delete;
  Lock& operator=(const Lock&) = delete;

 private:
  std::string path_;
  int fd_ = -1;
};

}  // namespace sim
