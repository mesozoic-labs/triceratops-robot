// The connection against the virtual board as a program, over a real pseudo-terminal and in real time.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "trike_hardware/board.hpp"

using namespace trike_hardware;
using link::State;

namespace {

void nap(double seconds) { std::this_thread::sleep_for(Seconds(seconds)); }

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

class BoardTest : public ::testing::Test {
 protected:
  std::unique_ptr<Board> connect(const Teensy& teensy) {
    return std::make_unique<Board>(teensy.port, *find_profile("leg"), [](bool, const std::string&) {});
  }
  // Somebody arms, and somebody else says sit a little later. Returns what arm() says.
  static std::string sit_during_arm(Board& board, double later) {
    std::atomic<bool> begun = false;
    auto arming = std::async(std::launch::async, [&] {
      begun = true;
      return board.arm();
    });
    while (!begun) std::this_thread::yield();
    nap(later);
    EXPECT_EQ(board.sit(), "") << later;
    EXPECT_EQ(state(board), State::kOff) << later;
    return arming.get();
  }
  static State state(Board& board) { return static_cast<State>(board.report().status.state); }
  static bool sees(Board& board, uint32_t input) { return (board.report().status.inputs & input) != 0; }
  template <typename F>
  static bool until(double seconds, F f) {
    for (int i = 0; i < seconds / 0.01; ++i) {
      if (f()) return true;
      nap(0.01);
    }
    return f();
  }
  static bool powered(Board& board) {
    return until(20.0, [&] {
      const auto s = board.report().status;
      return (s.inputs & link::input::kContactorClosed) && s.bus_voltage > 46.0F &&
             (s.slots[0].flags & s.slots[1].flags & s.slots[2].flags & link::slot_flag::kModelMatches);
    });
  }
  // What a control loop does: a command every 10 ms. Offsets from where the joints were at the beginning.
  static void drive(Board& board, double seconds, float roll) {
    const auto begin = board.report().status;
    for (int i = 0; i < seconds * 100; ++i) {
      link::Command c{};
      const float part = std::min(static_cast<float>(i) / 100.0F, 1.0F);
      for (int j = 0; j < 3; ++j) {
        c.slots[j].position = begin.slots[j].position + (j == 0 ? part * roll : 0.0F);
        c.slots[j].kp = 150.0F;
        c.slots[j].kd = 5.0F;
        c.slots[j].mode = static_cast<uint8_t>(link::Mode::kImpedance);
      }
      board.command(c);
      nap(0.01);
    }
  }
};

TEST_F(BoardTest, ArmsFollowsAndSitsDown) {
  Teensy teensy;
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  EXPECT_TRUE(board->identity().virtual_board);
  ASSERT_TRUE(powered(*board));
  ASSERT_EQ(board->arm(), "");
  EXPECT_EQ(state(*board), State::kActive);
  const float before = board->report().status.slots[0].position;
  drive(*board, 2.0, 0.1F);
  EXPECT_EQ(state(*board), State::kActive);
  EXPECT_NEAR(board->report().status.slots[0].position, before + 0.1F, 0.02F);
  EXPECT_EQ(board->sit(), "");
  EXPECT_EQ(state(*board), State::kOff);
  EXPECT_EQ(board->report().dropped, 0U);
}

TEST_F(BoardTest, AControlLoopThatStandsStillMakesItSitDown) {
  Teensy teensy;
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  ASSERT_TRUE(powered(*board));
  ASSERT_EQ(board->arm(), "");
  drive(*board, 0.3, 0.0F);
  EXPECT_TRUE(until(5.0, [&] { return state(*board) == State::kFault; }));      // nobody calls command() any more
  EXPECT_EQ(board->report().status.faults, link::fault::kHostTimeout);
  EXPECT_NE(board->arm(), "");                                                   // not before somebody has cleared it
  EXPECT_EQ(board->clear(), "");
  ASSERT_TRUE(powered(*board));
  EXPECT_EQ(board->arm(), "");
}

TEST_F(BoardTest, AfterAStopSomebodyHasToClearIt) {
  Teensy teensy;
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  ASSERT_TRUE(powered(*board));
  ASSERT_EQ(board->arm(), "");
  EXPECT_EQ(board->trouble(), "");
  teensy.say("stop");
  drive(*board, 2.5, 0.0F);
  EXPECT_NE(state(*board), State::kActive);
  EXPECT_FALSE(sees(*board, link::input::kContactorClosed));
  EXPECT_NE(board->trouble().find("STOP"), std::string::npos) << board->trouble();
  teensy.say("release");
  EXPECT_NE(board->arm(), "");
  EXPECT_EQ(board->clear(), "");
  ASSERT_TRUE(powered(*board));
  EXPECT_EQ(board->arm(), "");
}

TEST_F(BoardTest, NoticesThatTheCableIsOut) {
  Teensy teensy;
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  teensy.say("usb out");
  EXPECT_TRUE(until(5.0, [&] { return board->lost() || board->report().age > 0.5; }));
  EXPECT_NE(board->arm(), "");
}

TEST_F(BoardTest, SaysWhyItDoesNotArm) {
  Teensy teensy({"--start-by-hand"});  // nothing is calibrated, and nobody presses START
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  nap(0.5);
  EXPECT_NE(board->arm().find("START"), std::string::npos);
  EXPECT_NE(board->trouble().find("START"), std::string::npos);
  // Like a person: START does nothing before the board has given its permit, so press it until it works
  ASSERT_TRUE(until(20.0, [&] { return teensy.say("start"), sees(*board, link::input::kContactorClosed); }));
  ASSERT_TRUE(powered(*board));
  EXPECT_EQ(board->trouble(), "");
  const std::string why = board->arm();
  EXPECT_NE(why.find("NOT_CALIBRATED"), std::string::npos) << why;
  EXPECT_NE(why.find("rl_pitch"), std::string::npos) << why;
}

TEST_F(BoardTest, OnlyOneProgramAtATime) {
  Teensy teensy;
  auto first = connect(teensy);
  ASSERT_EQ(first->open(), "");
  auto second = connect(teensy);
  EXPECT_NE(second->open(), "");
  first.reset();
  // The virtual board would keep a mark that nobody else may open its port. As root one does not notice it.
  const int file = ::open(teensy.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  int marked = 1;
  EXPECT_EQ(::ioctl(file, TIOCGEXCL, &marked), 0);
  EXPECT_EQ(marked, 0);
  ::close(file);
  auto third = connect(teensy);
  EXPECT_EQ(third->open(), "");
}

// sit() has the last word, also when the board's answer to ARM is still on its way.
TEST_F(BoardTest, SitEndsAnArmingThatIsUnderWay) {
  Teensy teensy;
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  ASSERT_TRUE(powered(*board));
  for (const double later : {0.01, 0.015, 0.02, 0.05, 0.1, 0.3, 0.45, 0.6}) {
    sit_during_arm(*board, later);
    nap(0.3);
    EXPECT_EQ(state(*board), State::kOff) << later;  // and nothing starts them later
  }
  EXPECT_EQ(board->arm(), "");
  EXPECT_EQ(board->sit(), "");
}

TEST_F(BoardTest, SitEndsTheWaitForADriveThatIsSilent) {
  Teensy teensy({"--calibrated", "--missing", "8"});
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  ASSERT_TRUE(until(20.0, [&] { return board->report().status.bus_voltage > 46.0F; }));
  const auto begin = Clock::now();
  EXPECT_EQ(sit_during_arm(*board, 0.3), "somebody said sit meanwhile");
  EXPECT_LT(Seconds(Clock::now() - begin).count(), 2.0);
  const std::string why = board->arm();
  EXPECT_NE(why.find("rl_pitch does not answer"), std::string::npos) << why;
  EXPECT_EQ(why.find("rl_roll"), std::string::npos) << why;
}

// The reset button, or a moment without power: the board has forgotten its profile and gives no permit.
TEST_F(BoardTest, AfterARestartOfTheBoardClearMakesItReadyAgain) {
  for (const bool at_work : {false, true}) {
    Teensy teensy;
    auto board = connect(teensy);
    ASSERT_EQ(board->open(), "");
    ASSERT_TRUE(powered(*board));
    if (at_work) {
      ASSERT_EQ(board->arm(), "");
      drive(*board, 0.3, 0.0F);
    }
    teensy.say("reboot");
    ASSERT_TRUE(until(5.0, [&] { return state(*board) == State::kSetup; }));
    EXPECT_NE(board->trouble().find("started again"), std::string::npos) << board->trouble();
    EXPECT_TRUE(board->stopped());
    EXPECT_EQ(board->clear(), "");
    EXPECT_FALSE(board->stopped());
    ASSERT_TRUE(powered(*board));
    EXPECT_EQ(board->arm(), "");
  }
}

TEST_F(BoardTest, SaysThatNothingComesAnyMore) {
  Teensy teensy;
  auto board = connect(teensy);
  ASSERT_EQ(board->open(), "");
  ASSERT_TRUE(powered(*board));
  EXPECT_TRUE(board->speaks());
  teensy.freeze(true);
  nap(1.5);
  EXPECT_FALSE(board->speaks());
  EXPECT_NE(board->trouble().find("nothing comes"), std::string::npos) << board->trouble();
  teensy.freeze(false);
  EXPECT_TRUE(until(3.0, [&] { return board->speaks(); }));
}

// The control program crashes or is killed. Nobody can take the permit back any more, so the board has to notice it.
TEST_F(BoardTest, AfterAKilledDriverThePowerIsGone) {
  for (const bool at_work : {false, true}) {
    Teensy teensy;
    const pid_t driver = ::fork();
    if (driver == 0) {
      auto board = connect(teensy);
      if (!board->open().empty() || !powered(*board) || (at_work && !board->arm().empty())) ::_exit(1);
      for (;;) at_work ? drive(*board, 1.0, 0.0F) : nap(1.0);
    }
    const std::string sign = at_work ? "ACTIVE" : "CONTACTOR  1";
    ASSERT_TRUE(until(30.0, [&] { return !teensy.last(sign).empty(); })) << sign;
    nap(1.0);
    EXPECT_EQ(teensy.last("CONTACTOR"), "CONTACTOR  1");
    ::kill(driver, SIGKILL);
    int end = 0;
    ::waitpid(driver, &end, 0);
    ASSERT_TRUE(WIFSIGNALED(end));  // it had not given up before
    EXPECT_TRUE(until(4.0, [&] { return teensy.last("CONTACTOR") == "CONTACTOR  0"; })) << at_work;

    auto next = connect(teensy);
    ASSERT_EQ(next->open(), "");
    if (at_work) {
      EXPECT_EQ(state(*next), State::kFault);
      EXPECT_NE(next->arm(), "");
      EXPECT_EQ(next->clear(), "");
    }
    ASSERT_TRUE(powered(*next));
    EXPECT_EQ(next->arm(), "");
  }
}

TEST_F(BoardTest, SaysWhenNobodyIsThere) {
  Board board("/dev/null", *find_profile("leg"), [](bool, const std::string&) {});
  EXPECT_NE(board.open(), "");
  Board none("/tmp/there_is_no_such_port", *find_profile("leg"), [](bool, const std::string&) {});
  EXPECT_NE(none.open(), "");
}

TEST(Profile, Names) {
  ASSERT_NE(find_profile("leg"), nullptr);
  EXPECT_EQ(find_profile("leg")->count, 3);
  EXPECT_EQ(find_profile("robot")->count, 12);
  EXPECT_EQ(find_profile("tail"), nullptr);
}

}  // namespace
