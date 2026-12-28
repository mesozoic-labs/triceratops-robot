// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// A head without hardware, in real time, for programs that talk to one. They connect to tcp://localhost:7060 and find
// the same firmware, servos with weight and friction, a STOP and a START.
//
//   trike-head-sim [--robot] [--start] [--port 7060] [--memory FILE] [--seed N]
//
// Then type: start, stop, touch left_cheek, let go, noise, hold neck_yaw 10, let loose neck_yaw, blow neck_pitch 12,
// break jaw, mend jaw, robot, stand, state, quit.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>
#include <thread>

#include "world.hpp"

using namespace head;
using head::sim::World;

namespace {

constexpr std::size_t kNone = 99;

// One program at a time. A new one takes the place of the old one.
class Door {
 public:
  explicit Door(uint16_t port) : listener_(socket(AF_INET, SOCK_STREAM, 0)) {
    const int yes = 1;
    setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // this computer only
    address.sin_port = htons(port);
    open_ = bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 && listen(listener_, 1) == 0;
    fcntl(listener_, F_SETFL, O_NONBLOCK);
  }
  ~Door() {
    if (guest_ >= 0) close(guest_);
    close(listener_);
  }
  bool open() const { return open_; }

  void exchange(World& world) {
    if (const int guest = accept(listener_, nullptr, nullptr); guest >= 0) {
      if (guest_ >= 0) close(guest_);
      guest_ = guest;
      const int yes = 1;
      setsockopt(guest_, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
      fcntl(guest_, F_SETFL, O_NONBLOCK);
      world.from_head.clear();
      rest_.clear();
    }
    world.computer_listens = guest_ >= 0 && rest_.size() < 4096;
    if (guest_ < 0) return;
    char data[4096];
    ssize_t size;
    while ((size = read(guest_, data, sizeof(data))) > 0) world.to_head.insert(world.to_head.end(), data, data + size);
    if (size == 0) return leave();
    rest_.append(world.from_head.begin(), world.from_head.end());
    world.from_head.clear();
    const ssize_t sent = send(guest_, rest_.data(), rest_.size(), MSG_NOSIGNAL);
    if (sent > 0) rest_.erase(0, static_cast<std::size_t>(sent));
    else if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) leave();
  }

 private:
  void leave() {
    close(guest_);
    guest_ = -1;
  }

  int listener_, guest_ = -1;
  bool open_ = false;
  std::string rest_;
};

std::size_t joint_named(const std::string& name) {
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (name == kJoint[i].name) return i;
  }
  return kNone;
}

void print_state(World& world) {
  std::printf("%8.2f s  %s on the %s", static_cast<double>(world.time()), link::name(world.head().state()),
              link::name(world.head().place()));
  for (std::size_t i = 0; i < kJoints; ++i) {
    std::printf("  %s %.1f", kJoint[i].name, static_cast<double>(world.joints[i].angle));
  }
  std::printf("\n");
}

// Returns false for quit.
bool obey(World& world, const std::string& line, float& noise) {
  std::istringstream in(line);
  std::string word, name;
  float value = 0.0F;
  in >> word;
  if (word == "quit") return false;
  if (word == "start") return world.start(), true;
  if (word == "stop") return world.stop(), true;
  if (word == "noise") return noise = 0.15F, true;
  if (word == "state") return print_state(world), true;
  if (word == "robot") return world.senses.on_stand = false, true;
  if (word == "stand") return world.senses.on_stand = true, true;
  in >> name;
  if (word == "let" && name == "go") return world.senses.feelings.touch.fill(0.0F), true;
  if (word == "let") in >> name;
  if (word == "touch") {
    for (std::size_t i = 0; i < kPads; ++i) {
      if (name == kPadName[i]) return world.senses.feelings.touch[i] = 0.9F, true;
    }
  }
  const std::size_t joint = joint_named(name);
  if (joint != kNone) {
    in >> value;
    const auto which = static_cast<Joint>(joint);
    if (word == "hold") return world.hold(which, value - 0.5F, value + 0.5F), true;
    if (word == "let") return world.let_loose(which), true;
    if (word == "blow") return world.blow(which, value), true;
    if (word == "break") return world.servos[joint].dead = true, true;
    if (word == "mend") return world.servos[joint].dead = false, true;
  }
  if (!word.empty()) std::printf("I do not understand: %s\n", line.c_str());
  return true;
}

}  // namespace

int main(int count, char** words) {
  uint16_t port = 7060;
  uint32_t seed = 1;
  bool start = false, robot = false;
  std::string memory;
  for (int i = 1; i < count; ++i) {
    const std::string word = words[i];
    const std::string next = i + 1 < count ? words[i + 1] : "";
    if (word == "--robot") robot = true;
    else if (word == "--start") start = true;
    else if (word == "--port" && !next.empty()) port = static_cast<uint16_t>(std::stoi(next)), ++i;
    else if (word == "--seed" && !next.empty()) seed = static_cast<uint32_t>(std::stoul(next)), ++i;
    else if (word == "--memory" && !next.empty()) memory = next, ++i;
    else {
      std::printf("trike-head-sim [--robot] [--start] [--port 7060] [--memory FILE] [--seed N]\n");
      return word == "--help" ? 0 : 2;
    }
  }
  Door door(port);
  if (!door.open()) {
    std::printf("Port %u is taken. Is another simulated head running?\n", static_cast<unsigned>(port));
    return 1;
  }
  World world(seed);
  if (std::ifstream file(memory, std::ios::binary); file) {
    world.memory.assign(std::istreambuf_iterator<char>(file), {});
  }
  if (robot) world.senses.on_stand = false;
  world.boot();
  std::printf("A simulated head at tcp://localhost:%u. Type start, stop, touch snout, noise, state or quit.\n",
              static_cast<unsigned>(port));
  std::fflush(stdout);

  auto next = std::chrono::steady_clock::now();
  link::State shown = link::State::kOff;
  int saves = 0;
  float noise = 0.0F;
  std::string line;
  bool typing = true;
  for (int step = 0;; ++step) {
    if (step == 100 && start) world.start();
    noise = std::max(0.0F, noise - kPeriod);
    world.senses.feelings.noise = noise > 0.0F ? 30.0F : 0.0F;
    door.exchange(world);
    world.run(kPeriod);
    if (world.head().state() != shown) {
      shown = world.head().state();
      print_state(world);
      std::fflush(stdout);
    }
    if (world.saves != saves && !memory.empty()) {
      saves = world.saves;
      std::ofstream(memory, std::ios::binary)
          .write(reinterpret_cast<const char*>(world.memory.data()), static_cast<std::streamsize>(world.memory.size()));
    }
    pollfd keys{STDIN_FILENO, POLLIN, 0};
    while (typing && poll(&keys, 1, 0) > 0) {
      char letter = 0;
      if (read(STDIN_FILENO, &letter, 1) <= 0) typing = false;
      else if (letter != '\n') line += letter;
      else {
        if (!obey(world, line, noise)) return 0;
        std::fflush(stdout);
        line.clear();
      }
    }
    next += std::chrono::milliseconds(10);
    std::this_thread::sleep_until(next);
    // On a busy computer the head waits. If it made up for lost time, its watchdog would bite before a program can talk
    if (std::chrono::steady_clock::now() - next > std::chrono::milliseconds(50))
      next = std::chrono::steady_clock::now();
  }
}
