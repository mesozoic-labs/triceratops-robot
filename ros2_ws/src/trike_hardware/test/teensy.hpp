// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The virtual board as a program, for the tests of the driver.
#pragma once

#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

inline void nap(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }

// The program firmware/sim/virtual_board, with a port of its own.
class Teensy {
 public:
  explicit Teensy(std::vector<std::string> options = {"--calibrated"}) {
    char folder[] = "/tmp/trike_test_XXXXXX";
    folder_ = ::mkdtemp(folder);
    port = folder_ + "/board";
    std::vector<std::string> words{std::getenv("VIRTUAL_BOARD"), "--profile", "leg", "--port", port};
    words.insert(words.end(), options.begin(), options.end());
    child_ = ::fork();
    if (child_ == 0) {
      std::vector<char*> arguments;
      for (std::string& w : words) arguments.push_back(w.data());
      arguments.push_back(nullptr);
      (void)!std::freopen("/dev/null", "r", stdin);
      (void)!std::freopen((folder_ + "/told").c_str(), "w", stdout);
      ::execv(arguments[0], arguments.data());
      ::_exit(127);
    }
    for (int i = 0; i < 500 && ::access(port.c_str(), F_OK) != 0; ++i) nap(0.02);
  }
  ~Teensy() {
    ::kill(child_, SIGTERM);
    ::waitpid(child_, nullptr, 0);
    (void)!std::system(("rm -r " + folder_).c_str());
  }
  void say(const std::string& line) const { std::ofstream(port + ".control") << line << std::endl; }
  void freeze(bool still) const { ::kill(child_, still ? SIGSTOP : SIGCONT); }
  // The last thing that it told about something: "CONTACTOR  0" or "CONTACTOR  1", for example.
  std::string last(const std::string& about) const {
    std::ifstream file(folder_ + "/told");
    std::string found;
    for (std::string line; std::getline(file, line);) {
      if (const auto at = line.find(about); at != std::string::npos) found = line.substr(at);
    }
    return found;
  }

  std::string port;

 private:
  std::string folder_;
  pid_t child_ = 0;
};
