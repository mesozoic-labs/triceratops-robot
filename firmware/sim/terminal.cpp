// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "terminal.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace sim {
namespace {

[[noreturn]] void fail(const std::string& what) { throw std::runtime_error(what + ": " + std::strerror(errno)); }

}  // namespace

void Port::open() {
  if (board_end_ >= 0) return;
  board_end_ = ::posix_openpt(O_RDWR | O_NOCTTY);
  if (board_end_ < 0 || ::grantpt(board_end_) != 0 || ::unlockpt(board_end_) != 0)
    fail("cannot make a pseudo-terminal");
  const std::string name = ::ptsname(board_end_);
  computer_end_ = ::open(name.c_str(), O_RDWR | O_NOCTTY);
  if (computer_end_ < 0) fail("cannot open " + name);
  termios settings{};
  ::tcgetattr(computer_end_, &settings);
  ::cfmakeraw(&settings);  // bytes, not lines
  ::tcsetattr(computer_end_, TCSANOW, &settings);
  ::fcntl(board_end_, F_SETFL, ::fcntl(board_end_, F_GETFL) | O_NONBLOCK);

  // Only ever replaces a link that an earlier board left behind, never a file.
  struct stat old {};
  if (::lstat(path_.c_str(), &old) == 0) {
    if (!S_ISLNK(old.st_mode)) throw std::runtime_error(path_ + " exists and is not a link: choose another --port");
    ::unlink(path_.c_str());
  }
  if (::symlink(name.c_str(), path_.c_str()) != 0) fail("cannot make the link " + path_);
}

void Port::close() {
  if (board_end_ < 0) return;
  ::unlink(path_.c_str());
  ::close(computer_end_);
  ::close(board_end_);
  board_end_ = computer_end_ = -1;
  waiting_.clear();
}

std::vector<uint8_t> Port::read() {
  std::vector<uint8_t> data(4096);
  const ssize_t size = board_end_ < 0 ? 0 : ::read(board_end_, data.data(), data.size());
  data.resize(size > 0 ? static_cast<std::size_t>(size) : 0);
  if (!data.empty()) alone_ = 0;
  return data;
}

// A Teensy sends nothing while its port is closed, but a pseudo-terminal keeps what nobody reads until it is full. The
// next program that opens the port wants news, not history, and an answer to its first question.
void Port::write(const std::vector<uint8_t>& data) {
  if (board_end_ < 0) return;
  waiting_.insert(waiting_.end(), data.begin(), data.end());
  if (waiting_.empty()) return;
  const ssize_t size = ::write(board_end_, waiting_.data(), waiting_.size());
  if (size > 0) waiting_.erase(waiting_.begin(), waiting_.begin() + size);
  alone_ = size > 0 ? 0 : alone_ + 1;
  if (alone_ > 50) {  // 0.1 s
    ::tcflush(computer_end_, TCIFLUSH);
    // The packet that is cut in two keeps its end, a zero. Without it the next packet would be spoiled as well.
    const auto end = std::find(waiting_.begin(), waiting_.end(), uint8_t{0});
    waiting_.resize(static_cast<std::size_t>(end - waiting_.begin()) + 1);
    alone_ = 0;
  }
}

Controls::Controls(std::string pipe) : pipe_(std::move(pipe)) {
  sources_.push_back({STDIN_FILENO, {}});
  ::unlink(pipe_.c_str());
  if (::mkfifo(pipe_.c_str(), 0600) != 0) fail("cannot make the pipe " + pipe_);
  // Opened for writing as well, so that it does not end when the first writer goes away.
  const int fd = ::open(pipe_.c_str(), O_RDWR | O_NONBLOCK);
  if (fd < 0) fail("cannot open " + pipe_);
  sources_.push_back({fd, {}});
}

Controls::~Controls() {
  ::close(sources_.back().fd);
  ::unlink(pipe_.c_str());
}

std::vector<std::string> Controls::lines() {
  std::vector<std::string> result;
  for (Source& s : sources_) {
    if (s.fd < 0) continue;
    fd_set set;
    FD_ZERO(&set);
    FD_SET(s.fd, &set);
    timeval no_time{0, 0};
    if (::select(s.fd + 1, &set, nullptr, nullptr, &no_time) <= 0) continue;
    char data[512];
    const ssize_t size = ::read(s.fd, data, sizeof data);
    if (size <= 0) {
      if (size == 0) s.fd = -1;  // the keyboard has gone: a board in the background goes on
      continue;
    }
    s.text.append(data, static_cast<std::size_t>(size));
    for (std::size_t end = 0; (end = s.text.find('\n')) != std::string::npos;) {
      result.push_back(s.text.substr(0, end));
      s.text.erase(0, end + 1);
    }
  }
  return result;
}

Lock::Lock(const std::string& path) : path_(path + ".lock") {
  fd_ = ::open(path_.c_str(), O_RDWR | O_CREAT, 0600);
  if (fd_ < 0) fail("cannot open " + path_);
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    ::close(fd_);
    throw std::runtime_error("another virtual board is running at " + path + ". Stop it, or choose another --port");
  }
}

Lock::~Lock() {
  ::unlink(path_.c_str());
  ::close(fd_);
}

}  // namespace sim
