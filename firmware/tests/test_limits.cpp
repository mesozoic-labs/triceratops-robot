// Whatever the computer sends, no frame to a drive ever asks for more torque or speed, or another place, than allowed.
//
// The Judge below reads the bus in both directions with its own arithmetic and knows the true scaling of every drive.
// It shares nothing with the firmware but the numbers of robot.yaml.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <random>
#include <sstream>

#include "host.hpp"

using namespace test;
namespace fault = trike::link::fault;
namespace flag = trike::link::slot_flag;
namespace warning = trike::link::warning;

namespace trike {
struct ControllerProbe {
  static bool give_order(Controller& c, uint8_t slot, const CanFrame& frame) { return c.give_order(slot, frame); }
};
}  // namespace trike

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Judge {
  struct Seen {  // what the bus has told about a drive, in its own sign
    double angle = 0.0;
    double speed = 0.0;
    double when = 0.0;
  };

  explicit Judge(sim::World& w) : world(w) {
    w.on_board_frame = [this](std::size_t bus, const trike::CanFrame& f) { board(bus, f); };
    w.on_drive_frame = [this](std::size_t bus, const trike::CanFrame& f, double when) { drive(bus, f, when); };
  }

  sim::World& world;
  bool full_limits = false;  // or bringup_limits
  bool motion_allowed = false;
  bool torque_known = false;
  std::map<uint8_t, Seen> seen;
  std::map<std::string, unsigned> counts;
  double highest = 0.0;   // of all torques asked for, as a share of the limit
  double physical = 0.0;  // the same for what the drives really made

  double torque_limit(const config::Slot& s) const {
    if (!full_limits) return config::kBringupTorque;
    return s.torque_limit > 0.0F ? s.torque_limit : type(s).peak_torque;
  }
  double speed_limit(const config::Slot& s) const { return full_limits ? type(s).speed_limit : config::kBringupSpeed; }
  static const config::DriveModel& type(const config::Slot& s) {
    return config::kDrives[s.drive == config::kAnyDrive ? 0 : s.drive];  // on the bench an X4
  }

  static int whole(const sim::Bytes& d, int at, int bytes) {
    uint32_t v = 0;
    for (int i = bytes; i-- > 0;) v = v << 8 | d[at + i];
    return bytes == 2 ? static_cast<int16_t>(v) : static_cast<int32_t>(v);
  }

  void drive(std::size_t bus, const trike::CanFrame& f, double when) {
    for (const config::Slot& s : world.slots()) {
      if (s.bus != bus) continue;
      const sim::Truth& t = world.drive(s.node).truth();
      Seen& now = seen[s.node];
      if (f.id == 0x240U + s.node && f.data[0] == 0x92) {
        if (motion_allowed && armed()) continue;  // there it is only a check
        const double angle = whole(f.data, 4, 4) * 0.01 * kDegree;
        now.angle = angle;
        now.when = when;
      } else if (f.id == 0x240U + s.node && f.data[0] == 0xA1) {
        now.speed = whole(f.data, 4, 2) * kDegree;
      } else if (f.id == 0x500U + s.node) {
        now.angle = (f.data[1] << 8 | f.data[2]) / 65535.0 * 2.0 * t.motion_position - t.motion_position;
        now.speed = (f.data[3] << 4 | f.data[4] >> 4) / 4095.0 * 2.0 * t.motion_velocity - t.motion_velocity;
        now.when = when;
      }
    }
  }

  bool armed() const {
    const State s = world.controller().state();
    return s == State::kArming || s == State::kActive || s == State::kSitting;
  }

  std::string why;
  bool fail(const std::string& text) {
    why = text;
    return false;
  }

  bool fine(std::size_t bus, const trike::CanFrame& f) {
    const State state = world.controller().state();
    if (state == State::kSetup) return fail("a frame in SETUP");
    for (const config::Slot& s : world.slots()) {
      if (s.bus != bus || (f.id != 0x140U + s.node && f.id != 0x400U + s.node)) continue;
      const sim::Truth& t = world.drive(s.node).truth();
      const Seen& now = seen[s.node];
      const bool bench = s.kind == config::Kind::Bench;
      const double turn = s.sign * t.direction;
      const double most = torque_limit(s);
      const double fastest = speed_limit(s) + 0.02;  // one step of the motion mode's speed

      if (f.id == 0x400U + s.node) {
        ++counts["motion"];
        if (!motion_allowed) return fail("the motion mode is still locked");
        const auto part = [](unsigned code, double full, unsigned steps) { return full * code / steps; };
        const sim::Bytes& d = f.data;
        const double p = part(d[0] << 8 | d[1], 2.0 * t.motion_position, 65535) - t.motion_position;
        const double v = part(d[2] << 4 | d[3] >> 4, 2.0 * t.motion_velocity, 4095) - t.motion_velocity;
        const double kp = part((d[3] & 15) << 8 | d[4], t.motion_kp, 4095);
        const double kd = part(d[5] << 4 | d[6] >> 4, t.motion_kd, 4095);
        const double ff = part((d[6] & 15) << 8 | d[7], 2.0 * t.motion_torque, 4095) - t.motion_torque;
        const double angle = now.angle + now.speed * std::min(world.now() - now.when, 0.02);
        const double torque = kp * (p - angle) + kd * (v - now.speed) + ff;
        // Half a step of each number. The board itself cannot say it more finely.
        const double of_kp = kp * 2.0 * t.motion_position / 65535 + std::fabs(p - angle) * t.motion_kp / 4095;
        const double of_kd = kd * 2.0 * t.motion_velocity / 4095 + std::fabs(v - now.speed) * t.motion_kd / 4095;
        const double rounding = 0.5 * (of_kp + of_kd + 2.0 * t.motion_torque / 4095) + 0.002 * most;
        if (!armed()) {  // the question before ARMING, which must not move anything
          if (kp != 0.0 || kd != 0.0 || std::fabs(ff) > t.motion_torque / 4095) return fail("torque without ARM");
          return true;
        }
        highest = std::max(highest, (std::fabs(torque) - rounding) / most);
        if (std::fabs(torque) > most + rounding) return fail("motion torque " + std::to_string(torque));
        if (std::fabs(v) > fastest) return fail("motion speed " + std::to_string(v));
        if (kp > config::kWalkKp * 1.001 || kd > config::kWalkKd * 1.001 + t.motion_kd / 4095) return fail("gains");
        const double q = std::remainder(turn * (p - t.zero), 2.0 * kPi);
        if (kp > 2.0 * t.motion_kp / 4095 && !bench && (q < s.soft.low - 0.002 || q > s.soft.high + 0.002)) {
          return fail("motion position " + std::to_string(q));
        }
        return true;
      }

      ++counts[std::to_string(f.data[0])];
      const auto percent_fits = [&] {
        const double rated = 6.1 * sim::x4().data.torque_per_amp_rms;  // N·m
        return f.data[1] > 0 && f.data[1] * 0.01 * rated <= most * 1.001;
      };
      switch (f.data[0]) {
        case 0x80:
        case 0x92:
        case 0x9A:
        case 0xB5: return true;
        case 0x9C: return bench ? true : fail("0x9C");
        case 0xB3:
          if (armed()) return fail("a ROM write under torque");
          return whole(f.data, 4, 4) == std::lround(config::kDriveTimeout * 1000.0F) ? true : fail("0xB3");
        case 0xA1: {
          if (!armed()) return fail("torque without ARM");
          const double per_amp = torque_known ? t.torque_per_amp : type(s).torque_per_amp_rms;
          const double torque = std::fabs(whole(f.data, 4, 2) * 0.01 * per_amp);
          highest = std::max(highest, torque / most);
          return torque <= most * 1.0001 ? true : fail("torque " + std::to_string(torque));
        }
        case 0xA2:
          if (!armed() || !bench) return fail("speed mode");
          if (percent_fits() && std::fabs(whole(f.data, 4, 4) * 0.01 * kDegree) <= speed_limit(s)) return true;
          return fail("0xA2");
        case 0xA9:
          if (!armed() || !bench) return fail("position mode");
          if (percent_fits() && whole(f.data, 2, 2) > 0 && whole(f.data, 2, 2) * kDegree <= speed_limit(s) + kDegree) {
            return true;
          }
          return fail("0xA9");
        default: return fail("command " + std::to_string(f.data[0]));
      }
    }
    return fail("a frame to nobody");
  }

  void board(std::size_t bus, const trike::CanFrame& f) {
    const bool good = fine(bus, f);
    if (!good) {
      std::ostringstream text;
      text << why << ", state " << link::name(world.controller().state()) << ", ID 0x" << std::hex << f.id << ":";
      for (const uint8_t byte : f.data) text << " " << int{byte};
      INFO(text.str());
      CHECK(good);
    }
  }

  void look() {
    if (!armed()) return;
    for (const config::Slot& s : world.slots()) {
      physical = std::max(physical, std::fabs(world.drive(s.node).last_torque()) / torque_limit(s));
    }
  }
};

// TRIKE_SEED=N in the environment searches other worlds and other commands than the usual run does.
unsigned other_seeds() {
  const char* text = std::getenv("TRIKE_SEED");
  return text != nullptr ? 10000U * static_cast<unsigned>(std::strtoul(text, nullptr, 10)) : 0U;
}

// The true calibration, with only some of its flags.
void calibrate(Host& h, uint8_t flags) {
  for (uint8_t i = 0; i < h.world.slots().size(); ++i) {
    link::Calibration c = h.world.true_calibration(i);
    c.flags = flags | flag::kTimeoutConfirmed;
    REQUIRE(h.calibrate(c) == Result::kOk);
  }
  h.run(0.01);
}

constexpr uint8_t kPlace = flag::kZeroed | flag::kDirectionConfirmed;
constexpr uint8_t kAll = kPlace | flag::kTorqueConfirmed | flag::kMotionConfirmed;

}  // namespace

TEST_SUITE("limits") {
  TEST_CASE("no frame exceeds a limit, whatever the computer sends") {
    struct Setup {
      const char* profile;
      uint8_t flags;
      int runs;
    };
    const Setup setups[] = {{"leg", kAll, 14},
                            {"leg", kPlace, 8},
                            {"leg", kPlace | flag::kMotionConfirmed, 8},
                            {"leg", kPlace | flag::kTorqueConfirmed, 6},
                            {"robot", kAll, 5},
                            {"robot", kPlace, 3},
                            {"bench", 0, 8},
                            {"bench", kAll, 8}};
    double physical = 0.0;
    double highest = 0.0;
    double active = 0.0;
    double all = 0.0;
    std::map<uint32_t, unsigned> faults;
    for (const Setup& setup : setups) {
      for (int run = 0; run < fewer(setup.runs); ++run) {
        const unsigned seed = other_seeds() + 100U * static_cast<unsigned>(run) + setup.flags;
        CAPTURE(setup.profile);
        CAPTURE(int{setup.flags});
        CAPTURE(seed);
        std::mt19937 random(seed);
        const auto uniform = [&](double low, double high) {
          return static_cast<float>(std::uniform_real_distribution<double>(low, high)(random));
        };
        const auto chance = [&](double p) { return uniform(0.0, 1.0) < p; };
        sim::World w(options(setup.profile, seed, false));
        Judge judge(w);
        judge.full_limits = setup.flags == kAll;
        judge.motion_allowed = (setup.flags & flag::kMotionConfirmed) != 0;
        judge.torque_known = (setup.flags & flag::kTorqueConfirmed) != 0;
        Host h(w);
        const bool bench = std::string(setup.profile) == "bench";

        // Numbers of every size, but none that the board would call nonsense: that has its own test.
        const auto any = [&](double most) {
          const double size = chance(0.3) ? 1.0 : chance(0.5) ? 0.1 : 0.01;
          return uniform(-most * size, most * size);
        };
        std::array<link::SlotCommand, config::kMaxSlots> last{};
        double next_command = 0.0;
        double character = 0.5;  // how often a slot gets new numbers
        for (int life = 0; life < 2; ++life) {
          REQUIRE(h.power_up());
          if (setup.flags != 0) calibrate(h, setup.flags);
          h.hold();
          const Result armed = h.request(Action::kArm);
          CAPTURE(h.ack.detail);
          REQUIRE(armed == Result::kOk);
          h.hold();  // a leg that was still sinking lies somewhere else now
          REQUIRE(h.run_until([&] { return h.state() == State::kActive; }, 1.0));
          h.stream = nullptr;
          character = chance(0.5) ? 0.02 : 0.5;
          const double end = w.now() + 2.5;
          while (w.now() < end && h.state() != State::kFault && h.state() != State::kOff) {
            if (w.now() >= next_command) {
              next_command = w.now() + (chance(0.05) ? 0.09 : chance(0.2) ? 0.0 : 0.01);  // gaps and bursts
              link::Command m{};
              for (std::size_t i = 0; i < w.slots().size(); ++i) {
                link::SlotCommand& s = last[i];
                if (chance(character)) {
                  s.position = bench ? any(620.0) : any(6.28);
                  s.velocity = any(100.0);
                  s.torque = any(500.0);
                  s.kp = std::fabs(any(2000.0));
                  s.kd = std::fabs(any(100.0));
                  s.mode = static_cast<uint8_t>(bench ? random() % 5 : random() % 8 == 0 ? 0 : 1);
                }
                m.slots[i] = s;
              }
              h.send(m);
            }
            if (chance(0.0005)) h.send(link::Request{0, static_cast<uint8_t>(Action::kSit), {}});
            if (chance(0.001)) h.send(link::DriveAccess{0, w.slots()[0].node, {}, {0xA1, 0, 0, 0, 100}});
            if (chance(0.001)) h.send(link::SelectProfile{config::kConfigHash, 1, 0, {}});
            if (chance(0.01)) {  // noise on the line
              const uint8_t noise[] = {static_cast<uint8_t>(random()), static_cast<uint8_t>(random()), 0};
              w.from_host(noise, chance(0.5) ? 3 : 2);
            }
            h.cycle();
            judge.look();
            active += h.state() == State::kActive ? 0.002 : 0.0;
            all += 0.002;
          }
          faults[h.status.faults] += 1;
          CHECK_FALSE(h.has_fault(fault::kInternal));  // the board's own last gate never had to act
          const uint8_t zero = 0;
          w.from_host(&zero, 1);  // ends what noise may have begun, or it would swallow the next message
          h.run(config::kSitTime + 0.3);
          if (h.state() == State::kFault) CHECK(h.request(Action::kClear) == Result::kOk);
          if (h.state() == State::kActive) CHECK(h.request(Action::kLimp) == Result::kOk);
        }
        physical = std::max(physical, judge.physical);
        highest = std::max(highest, judge.highest);
      }
    }
    CHECK(highest > 0.99);  // the test has reached the limits, or it would prove nothing
    CHECK(highest <= 1.0);
    CHECK(active > (kSanitized ? 15.0 : 60.0));
    CHECK(faults.size() > (kSanitized ? 2 : 3));
    // In the motion mode a drive goes on by itself until the next frame, and its damping works on the speed of the
    // moment. This board limits the torque for the speed of 2 ms ago. A light joint that is thrown back and forth can
    // see more than the limit in between: 1.48 times it in 36 longer searches with TRIKE_SEED.
    CHECK(physical < 1.6);
    MESSAGE("torque asked for: ", highest, " x the limit. Made by the drives: ", physical, " x. ", active,
            " s in ACTIVE");
  }

  // Nothing can make the program itself write such orders. So the test writes them, as if the arithmetic had gone
  // wrong.
  TEST_CASE("the board's last gate stops an order of its own that breaks a limit") {
    using trike::CanFrame;
    using trike::rmd::Motion;
    const config::Slot& pitch = config::kProfiles[1].slots[1];
    REQUIRE(pitch.node == 8);
    const float most = pitch.torque_limit;
    const float fast = config::kDrives[pitch.drive].speed_limit;
    struct Row {
      const char* what;
      bool good;
      std::function<CanFrame(float zero, float sign, const trike::rmd::MotionScale&, float torque_per_amp)> frame;
    };
    const auto motion = [](float place, float speed, float torque, float kp, float kd, uint32_t node = 8U) {
      return [=](float zero, float sign, const trike::rmd::MotionScale& scale, float) {
        const Motion m{zero + sign * place, sign * speed, sign * torque, kp, kd};
        return CanFrame{config::kCanMotionCommand + node, trike::rmd::motion(m, scale)};
      };
    };
    const auto plain = [](const trike::rmd::Data& data) {
      return
          [=](float, float, const trike::rmd::MotionScale&, float) { return CanFrame{config::kCanCommand + 8, data}; };
    };
    const auto torque = [](float share) {
      return [=](float, float, const trike::rmd::MotionScale&, float torque_per_amp) {
        return CanFrame{config::kCanCommand + 8, trike::rmd::torque(share * pitch.torque_limit / torque_per_amp)};
      };
    };
    const Row rows[] = {
        {"motion mode, all it may have", true, motion(0.0F, 0.0F, 0.98F * most, 0.0F, 0.0F)},
        {"motion mode, torque", false, motion(0.0F, 0.0F, 1.03F * most, 0.0F, 0.0F)},
        {"motion mode, a stiff spring far away", false, motion(-0.5F, 0.0F, 0.0F, 500.0F, 5.0F)},
        {"motion mode, a hard damper and a high speed", false, motion(0.0F, fast, 0.0F, 0.0F, 5.0F)},
        {"motion mode, speed", false, motion(0.0F, 1.1F * fast, 0.0F, 0.0F, 0.0F)},
        {"motion mode, a place behind the soft limit", false, motion(pitch.soft.high + 0.02F, 0.0F, 0.0F, 1.0F, 1.0F)},
        {"motion mode, no spring, so the place means nothing", true,
         motion(pitch.soft.high + 0.02F, 0.0F, 0.0F, 0.0F, 1.0F)},
        {"motion mode, to another drive", false, motion(0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9)},
        {"torque, all it may have", true, torque(0.98F)},
        {"torque", false, torque(1.03F)},
        {"torque the other way", false, torque(-1.03F)},
        {"speed", false, plain(trike::rmd::speed(1.1F * fast, 50))},
        {"speed without a torque limit", false, plain(trike::rmd::Data{0xA2})},
        {"limp", true, plain(trike::rmd::simple(trike::rmd::Command::kShutDown))},
        {"the timeout switched off", false, plain(trike::rmd::Data{0xB3})},
        {"the zero", false, plain(trike::rmd::Data{0x64})},
        {"nothing at all", false, plain(trike::rmd::Data{})}};
    for (const Row& row : rows) {
      CAPTURE(row.what);
      sim::World w(options("leg", 5));
      Host h(w);
      REQUIRE(h.activate());
      const link::Calibration c = w.true_calibration(1);
      const trike::rmd::MotionScale scale{c.motion_position_range, c.motion_velocity_range, c.motion_torque_range,
                                          c.motion_kp_max, c.motion_kd_max};
      const CanFrame order = row.frame(c.drive_zero, static_cast<float>(c.direction), scale, c.torque_per_amp);
      unsigned sent = 0;
      w.on_board_frame = [&](std::size_t, const CanFrame& f) {
        sent += f.id == order.id && f.data == order.data ? 1 : 0;
      };
      CHECK(trike::ControllerProbe::give_order(w.controller(), 1, order) == row.good);
      h.cycle();
      CHECK((sent > 0) == row.good);
      h.run(0.004);
      CHECK(h.has_fault(fault::kInternal) != row.good);
      CHECK((h.state() == State::kFault) != row.good);
      if (row.good) continue;
      CHECK(h.status.faults == fault::kInternal);
      h.run(0.004);
      for (const int node : {7, 8, 9}) CHECK(w.drive(node).limp());
      CHECK_FALSE(w.outputs().permit);
    }
  }

  // Before the motion mode is confirmed this board closes the loop itself, over the bus: a torque out, an angle back.
  TEST_CASE("without the motion mode: how often each drive is served, and how full the bus is") {
    struct Row {
      const char* profile;
      std::vector<int> missing;
      double angles;  // read per second and drive
      double most_load;
    };
    const Row rows[] = {
        {"bench", {2}, 500.0, 0.30}, {"bench", {}, 500.0, 0.55}, {"leg", {}, 250.0, 0.65}, {"robot", {}, 250.0, 0.85}};
    for (const Row& row : rows) {
      sim::Options o = options(row.profile, 3, false);
      o.missing = row.missing;
      sim::World w(o);
      Host h(w);
      const bool bench = std::string(row.profile) == "bench";
      CHECK(h.select(static_cast<uint8_t>(bench ? 1 : row.profile[0] == 'l' ? 2 : 3)) == Result::kOk);
      REQUIRE(h.run_until([&] { return h.has_power(); }, 3.0));
      h.run(1.0);
      if (!bench) calibrate(h, kPlace);
      h.hold(100.0F, 2.0F);
      REQUIRE(h.request(Action::kArm) == Result::kOk);
      h.run(1.0);
      REQUIRE(h.state() == State::kActive);
      unsigned torques = 0;
      unsigned angles = 0;
      w.on_board_frame = [&](std::size_t, const trike::CanFrame& f) {
        torques += f.id == config::kCanCommand + w.slots()[0].node && f.data[0] == 0xA1 ? 1 : 0;
        angles += f.id == config::kCanCommand + w.slots()[0].node && f.data[0] == 0x92 ? 1 : 0;
      };
      w.bus_loads();
      const unsigned missed = h.status.slots[0].missed;
      h.run(2.0);
      const std::array<double, 3> loads = w.bus_loads();
      const double load = *std::max_element(loads.begin(), loads.end());
      std::size_t crowd = 0;
      for (const config::Slot& s : w.slots()) {
        const bool there = std::count(row.missing.begin(), row.missing.end(), s.node) == 0;
        crowd += there && s.bus == w.slots()[w.slots().size() > 2 ? 1 : 0].bus ? 1 : 0;
      }
      CAPTURE(row.profile);
      CAPTURE(crowd);
      CHECK(torques == 1000);
      CHECK(angles == about(2.0 * row.angles, 0.01));
      CHECK(load < row.most_load);
      CHECK(h.status.slots[0].missed == missed);
      CHECK(h.status.faults == 0);
      // The board counts 125 bits per frame, so its own number is close.
      const uint8_t shown = *std::max_element(h.status.can_load, h.status.can_load + 3);
      CHECK(std::fabs(shown - 100.0 * load) < 4.0);
      CHECK(h.has_warning(link::warning::kCanBusy) == (shown > 70));
      MESSAGE(crowd, " drives on a bus: torque 500 Hz, angle ", angles / 2, " Hz, bus ",
              static_cast<int>(100.0 * load + 0.5), " % full");
    }
  }

  // The hardest cases for a loop that is 3 ms late: the lightest rotor alone, and the stiffest gains allowed.
  TEST_CASE("without the motion mode: no joint swings") {
    for (const char* profile : {"bench", "leg", "robot"}) {
      for (unsigned seed = 1; seed <= fewer(profile[0] == 'r' ? 3U : 10U); ++seed) {
        CAPTURE(profile);
        CAPTURE(seed);
        sim::World w(options(profile, seed, false));
        for (const config::Slot& s : w.slots()) {
          sim::Truth& t = w.drive(s.node).truth();
          t.command_delay = 0.0015;  // the slowest that seems possible
          if (t.name[0] == 'X' && t.name[1] == '4') t.inertia = 0.0096;
          for (std::size_t i = 0; i < w.slots().size(); ++i) {
            if (w.slots()[i].node == s.node) w.plant().axes[i].inertia = t.inertia;
          }
        }
        Host h(w);
        REQUIRE(h.power_up());
        if (profile[0] != 'b') calibrate(h, kPlace | flag::kTorqueConfirmed);
        h.hold(150.0F, 2.0F);
        REQUIRE(h.request(Action::kArm) == Result::kOk);
        h.run(1.0);
        REQUIRE(h.state() == State::kActive);
        // A step of 3 degrees, then rest.
        h.run(0.02);
        const link::Status from = h.status;
        h.stream = [&](link::Command& c, double) {
          for (std::size_t i = 0; i < w.slots().size(); ++i) {
            const config::Range& soft = w.slots()[i].soft;
            const float goal = std::clamp(from.slots[i].position + 0.05F, soft.low, soft.high);
            c.slots[i] = spring(goal, 150.0F, 2.0F);
          }
        };
        h.run(0.8);
        double fastest = 0.0;
        for (int i = 0; i < 100; ++i) {
          h.cycle();
          for (const sim::Axis& a : w.plant().axes) fastest = std::max(fastest, std::fabs(a.speed));
        }
        CHECK(fastest < 0.03);
        CHECK(h.state() == State::kActive);
        CHECK(h.status.faults == 0);
      }
    }
  }
}
