// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The virtual board: a serial port that behaves like the Teensy with drives attached. firmware/README.md explains it.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "terminal.hpp"
#include "trike/link.hpp"
#include "world.hpp"

namespace {

namespace link = trike::link;

constexpr char kUsage[] =
    "A virtual board: the real firmware with simulated drives, on a port that looks like the Teensy's USB port.\n"
    "\n"
    "  virtual_board [options]\n"
    "\n"
    "  --profile NAME        which drives there are: bench, leg or robot (leg)\n"
    "  --port PATH           where the port appears (/tmp/trike_board)\n"
    "  --calibrated          leg and robot: zeros, directions and scales are already in the board's memory\n"
    "  --seed N              another set of zeros, directions, inertias and scales (1)\n"
    "  --missing N[,N...]    CAN IDs of drives that are not there\n"
    "  --storage FILE        the board's memory, kept in this file from one start to the next. A file that exists\n"
    "                        counts more than --calibrated\n"
    "  --truth FILE          write what the drives are really like to this file, as JSON\n"
    "  --start-by-hand       wait for the command `start` instead of pressing the start button whenever possible\n"
    "  --heat-speed X        the drives warm up X times faster than in life (1)\n"
    "  --set KEY=VALUE       what else a real motor has: play in its gear, friction that sticks, copper that resists\n"
    "                        more when it is hot, ... Once or more. The command set lists all of it\n"
    "  --timeout-reply R     how drives answer 0xB3: echo (as the manual's text says) or zero (as its example shows)\n"
    "  --stop-delay S        how long the stop relay waits for the sitting down, s (leg 0, robot 1.5)\n"
    "  --clock US            where the board's microsecond clock starts; it wraps at 4294967296 (0)\n"
    "\n"
    "  --setup NAME          bench: what is on the output of the first drive: free, disc, arm, brake or coupled "
    "(free)\n"
    "  --dut M, --load M     bench: x4 or x6 as the drive under test and as the second drive (x4)\n"
    "  --disc-inertia J      bench: kg m2 (0.0485)\n"
    "  --arm-length L        bench: m from the axis to the load cell (0.110, or 0.160 for the arm on an x6)\n"
    "  --brake T             bench: N m the brake holds with (0). The command brake changes it\n"
    "  --cell-capacity F     bench, leg: N (490.5), and --cell-output S: mV/V at that force (2)\n"
    "  --plate Z             leg: height of the foot plate on its load cell, m from the chassis origin. The floor is\n"
    "                        at -%.3f (none)\n"
    "\n"
    "While it runs, type a command here or send it to PATH.control:  echo stop > /tmp/trike_board.control\n";

volatile std::sig_atomic_t interrupted = 0;

// Options that say something about one kind of box only. With another profile they would be ignored without a word.
struct Only {
  const char* option;
  const char* profiles;
};
constexpr Only kOnly[] = {
    {"--calibrated", "leg or robot"},
    {"--stop-delay", "leg or robot"},
    {"--plate", "leg"},
    {"--setup", "bench"},
    {"--dut", "bench"},
    {"--load", "bench"},
    {"--disc-inertia", "bench"},
    {"--arm-length", "bench"},
    {"--brake", "bench"},
    {"--cell-capacity", "bench or leg"},
    {"--cell-output", "bench or leg"},
};

struct Settings {
  sim::Options world;
  std::vector<std::string> missing;
  std::string port = "/tmp/trike_board";
  std::string storage;
  std::string truth;
};

Settings read_options(int count, char** values) {
  Settings s;
  for (int i = 1; i < count; ++i) {
    const std::string name = values[i];
    const auto text = [&]() -> std::string {
      if (++i >= count) throw std::invalid_argument(name + " needs a value");
      return values[i];
    };
    const auto number_in = [&](const std::string& t) {
      std::size_t used = 0;
      double value = 0.0;
      try {
        value = std::stod(t, &used);
      } catch (const std::exception&) {
        used = 0;
      }
      if (used == 0 || used != t.size() || !std::isfinite(value)) {
        throw std::invalid_argument(name + " needs a number, not '" + t + "'");
      }
      return value;
    };
    const auto number = [&] { return number_in(text()); };
    const auto from = [&](double least) {
      const double value = number();
      if (value < least) throw std::invalid_argument(name + " is too small");
      return value;
    };
    const auto whole = [&] {
      const double value = from(0.0);
      if (value > UINT32_MAX || value != std::floor(value)) {
        throw std::invalid_argument(name + " needs a whole number from 0 to 4294967295");
      }
      return static_cast<uint32_t>(value);
    };
    const auto one_of = [&](std::initializer_list<const char*> choices) {
      const std::string t = text();
      for (const char* c : choices) {
        if (t == c) return t;
      }
      throw std::invalid_argument(name + " does not know '" + t + "'");
    };
    if (name == "--help" || name == "-h") {
      std::printf(kUsage, static_cast<double>(trike::config::kGroundBelowOrigin));
      std::exit(0);
    }
    if (name == "--profile") s.world.profile = one_of({"bench", "leg", "robot"});
    else if (name == "--port") s.port = text();
    else if (name == "--calibrated") s.world.calibrated = true;
    else if (name == "--seed") s.world.seed = whole();
    else if (name == "--missing") {
      std::istringstream list(text());
      for (std::string id; std::getline(list, id, ',');) s.missing.push_back(id);
    } else if (name == "--storage") s.storage = text();
    else if (name == "--truth") s.truth = text();
    else if (name == "--start-by-hand") s.world.start_by_hand = true;
    else if (name == "--heat-speed") s.world.heat_speed = from(0.0);
    else if (name == "--set") {
      const std::string t = text();
      const std::size_t at = std::min(t.find('='), t.size());
      s.world.real.emplace_back(t.substr(0, at), number_in(t.substr(std::min(at + 1, t.size()))));
    } else if (name == "--timeout-reply") s.world.timeout_echo = one_of({"echo", "zero"}) == "echo";
    else if (name == "--stop-delay") s.world.stop_delay = from(0.0);
    else if (name == "--clock") s.world.clock = whole();
    else if (name == "--setup") {
      const std::string setup = one_of({"free", "disc", "arm", "brake", "coupled"});
      s.world.bench.setup = setup == "free"    ? sim::Bench::kFree
                            : setup == "disc"  ? sim::Bench::kDisc
                            : setup == "arm"   ? sim::Bench::kArm
                            : setup == "brake" ? sim::Bench::kBrake
                                               : sim::Bench::kCoupled;
    } else if (name == "--dut") s.world.dut = one_of({"x4", "x6"});
    else if (name == "--load") s.world.load = one_of({"x4", "x6"});
    else if (name == "--disc-inertia") s.world.bench.disc_inertia = from(0.0);
    else if (name == "--arm-length") s.world.bench.arm_length = from(0.001);
    else if (name == "--brake") s.world.bench.brake = from(0.0);
    else if (name == "--cell-capacity") s.world.cell_capacity = from(0.001);
    else if (name == "--cell-output") s.world.cell_output = from(0.001);
    else if (name == "--plate") s.world.plate = number();
    else throw std::invalid_argument("unknown option " + name);
  }
  for (const Only& rule : kOnly) {
    const bool given = std::find(values + 1, values + count, std::string(rule.option)) != values + count;
    if (given && std::string(rule.profiles).find(s.world.profile) == std::string::npos) {
      throw std::invalid_argument(std::string(rule.option) + " is for --profile " + rule.profiles + ", not for " +
                                  s.world.profile);
    }
  }
  for (const trike::config::Profile& profile : trike::config::kProfiles) {
    if (s.world.profile != profile.name) continue;
    for (const std::string& id : s.missing) {
      const auto is_it = [&](const trike::config::Slot& slot) { return std::to_string(slot.node) == id; };
      if (std::none_of(profile.slots, profile.slots + profile.count, is_it)) {
        throw std::invalid_argument("--missing: the profile " + s.world.profile + " has no drive with CAN ID " + id);
      }
      s.world.missing.push_back(std::stoi(id));
    }
  }
  return s;
}

// Shows on the screen what the board tells the computer about events.
class Log {
 public:
  void read(const std::vector<uint8_t>& data, const sim::World& world) {
    for (const uint8_t byte : data) {
      link::Notice n{};
      if (decoder_.feed(byte) && decoder_.packet().read(n)) show(n, world);
    }
  }

 private:
  static void show(const link::Notice& n, const sim::World& world) {
    const auto event = static_cast<link::Event>(n.event);
    const auto bit = static_cast<unsigned>(n.value);
    std::string text = link::name(event);
    char value[32];
    switch (event) {
      case link::Event::kStateChanged: text = link::name(static_cast<link::State>(bit)); break;
      case link::Event::kBoot: text += std::string("  ") + link::name(static_cast<link::ResetCause>(bit)); break;
      case link::Event::kFaultSet:
      case link::Event::kFaultCleared: text += std::string("  ") + link::fault::name(bit); break;
      case link::Event::kWarningSet: text += std::string("  ") + link::warning::name(bit); break;
      case link::Event::kDriveOnline:
      case link::Event::kStopRequested:
      case link::Event::kCalibrationSaved: break;
      default: std::snprintf(value, sizeof value, "  %g", static_cast<double>(n.value)); text += value;
    }
    if (n.slot < world.slots().size()) text += std::string("  ") + world.slots()[n.slot].name;
    std::printf("%9.3f s  %s\n", world.now(), text.c_str());
    std::fflush(stdout);
  }

  link::Decoder decoder_;
};

bool load(const std::string& file, std::vector<uint8_t>& memory) {
  std::ifstream in(file, std::ios::binary);
  if (!in) return false;
  in.read(reinterpret_cast<char*>(memory.data()), static_cast<std::streamsize>(memory.size()));
  return true;
}

void store(const std::string& file, const std::vector<uint8_t>& memory) {
  std::ofstream out(file, std::ios::binary);
  out.write(reinterpret_cast<const char*>(memory.data()), static_cast<std::streamsize>(memory.size()));
  if (!out) std::fprintf(stderr, "cannot write %s\n", file.c_str());
}

int run(const Settings& settings) {
  sim::World world(settings.world);
  std::vector<uint8_t> memory;  // what the file holds
  if (!settings.storage.empty() && load(settings.storage, world.storage())) {
    memory = world.storage();
    world.restart(link::ResetCause::kPower);  // so that the board reads it
  }
  const sim::Lock lock(settings.port);
  sim::Port port(settings.port);
  sim::Controls controls(settings.port + ".control");
  if (!settings.truth.empty()) std::ofstream(settings.truth) << world.truth();

  std::printf(
      "Virtual board, profile %s, seed %u. Everything about the drives is simulated.\n"
      "  port      %s\n"
      "  commands  type them here (help lists them, quit ends), or: echo stop > %s.control\n",
      settings.world.profile.c_str(), settings.world.seed, settings.port.c_str(), settings.port.c_str());
  std::fflush(stdout);

  Log log;
  const auto cycle = std::chrono::microseconds(trike::kPeriodUs);
  auto next = std::chrono::steady_clock::now();
  while (interrupted == 0) {
    next += cycle;
    std::this_thread::sleep_until(next);
    // A computer that was busy catches up, but not with more than ten cycles.
    const auto now = std::chrono::steady_clock::now();
    if (now - next > 10 * cycle) next = now;

    for (const std::string& line : controls.lines()) {
      if (line == "quit") return 0;
      std::fputs(world.command(line).c_str(), stdout);
      if (line == "help") std::puts("quit                             ends the program");
      port.plug(world.usb());
      std::fflush(stdout);
    }
    const std::vector<uint8_t> heard = port.read();
    world.from_host(heard.data(), heard.size());
    world.host_room = port.has_room() ? 4096 : 0;
    world.cycle();
    const std::vector<uint8_t> said = world.to_host();
    log.read(said, world);
    port.write(said);
    if (!settings.storage.empty() && !world.storage_busy() && memory != world.storage()) {
      memory = world.storage();
      store(settings.storage, memory);
    }
  }
  return 0;
}

}  // namespace

int main(int count, char** values) {
  std::signal(SIGINT, [](int) { interrupted = 1; });
  std::signal(SIGTERM, [](int) { interrupted = 1; });
  std::signal(SIGHUP, [](int) { interrupted = 1; });
  std::signal(SIGPIPE, SIG_IGN);
  try {
    return run(read_options(count, values));
  } catch (const std::exception& problem) {
    std::fprintf(stderr, "virtual_board: %s\n", problem.what());
    return 2;
  }
}
