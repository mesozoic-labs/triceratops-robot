// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The driver between the controller manager and the virtual board as a program, in real time.
#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "../src/trike_system.cpp"  // it has no header, because nobody else needs the class
#include "teensy.hpp"

using namespace trike_hardware;

namespace {

const std::vector<std::string> kJoints{"rl_roll", "rl_pitch", "rl_flexion"};
const std::vector<std::string> kTheirs{"rl_roll/position", "rl_pitch/position", "rl_flexion/position"};

class DriverTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::InitOptions quiet;
    quiet.auto_initialize_logging(false);
    quiet.set_domain_id(99);
    rclcpp::init(0, nullptr, quiet);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info.name = "trike";
    params.hardware_info.type = "system";
    params.hardware_info.hardware_parameters = {{"port", teensy.port}, {"profile", "leg"}};
    params.clock = std::make_shared<rclcpp::Clock>();
    params.executor = executor;
    for (const std::string& name : kJoints) {
      hardware_interface::ComponentInfo joint;
      joint.name = name;
      joint.type = "joint";
      hardware_interface::InterfaceInfo position;
      position.name = "position";
      joint.command_interfaces = joint.state_interfaces = {position};
      params.hardware_info.joints.push_back(joint);
    }
    ASSERT_EQ(driver.init(params), CallbackReturn::SUCCESS);
    states = driver.on_export_state_interfaces();
    commands = driver.on_export_command_interfaces();
    const rclcpp_lifecycle::State before;
    ASSERT_EQ(driver.on_configure(before), CallbackReturn::SUCCESS);
    before_the_drives();
    ASSERT_EQ(driver.on_activate(before), CallbackReturn::SUCCESS);
    loop = std::thread([this] {
      const rclcpp::Time now(0, 0);
      const rclcpp::Duration cycle(0, 5'000'000);
      while (!end) {
        if (driver.read(now, cycle) != return_type::OK || driver.write(now, cycle) != return_type::OK) objects = true;
        nap(0.005);
      }
    });
    nap(0.3);
  }
  void TearDown() override {
    end = true;
    if (loop.joinable()) loop.join();
  }
  virtual void before_the_drives() {}
  bool objects_within(double time) {
    for (double t = 0.0; t < time && !objects; t += 0.01) nap(0.01);
    return objects;
  }

  Teensy teensy;
  std::shared_ptr<rclcpp::Executor> executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  TrikeSystem driver;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> states;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands;
  std::atomic<bool> objects{false};  // read() or write() has answered something else than OK
  std::atomic<bool> end{false};
  std::thread loop;
};

TEST_F(DriverTest, SaysAtOnceThatTheBoardHasStopped) {
  EXPECT_FALSE(objects);
  teensy.say("stop");
  EXPECT_TRUE(objects_within(0.5));
}

// A controller that is switched on while the drives are off may still hold an old command when they start.
class TooEarlyTest : public DriverTest {
  void before_the_drives() override {
    EXPECT_EQ(driver.prepare_command_mode_switch(kTheirs, {}), return_type::OK);
    EXPECT_EQ(driver.perform_command_mode_switch(kTheirs, {}), return_type::OK);
  }
};

TEST_F(TooEarlyTest, NobodyListensToWhoeverWasThereBeforeTheDrives) {
  const double begin = states[0]->get_optional().value();
  nap(Joints::kRest + 0.5);
  EXPECT_TRUE(commands[0]->set_value(begin + 0.1));  // gentle, and near enough for everybody who may move a joint
  nap(1.5);
  EXPECT_NEAR(states[0]->get_optional().value(), begin, 0.02);

  EXPECT_EQ(driver.perform_command_mode_switch(kTheirs, {}), return_type::OK);  // the first one that counts
  nap(0.1);
  EXPECT_TRUE(commands[0]->set_value(begin));
  nap(Joints::kRest + 0.5);
  EXPECT_TRUE(commands[0]->set_value(begin + 0.1));
  nap(1.5);
  EXPECT_NEAR(states[0]->get_optional().value(), begin + 0.1, 0.04);
}

// The controller manager waits for its control loop then, and would wait for ever.
class ChangeOverTest : public DriverTest, public ::testing::WithParamInterface<const char*> {};

TEST_P(ChangeOverTest, SaysItWhenTheControllersHaveChangedOver) {
  EXPECT_EQ(driver.prepare_command_mode_switch(kTheirs, {}), return_type::OK);
  teensy.say(GetParam());
  EXPECT_FALSE(objects_within(1.0));
  EXPECT_EQ(driver.perform_command_mode_switch(kTheirs, {}), return_type::OK);
  EXPECT_FALSE(objects_within(0.3));
  EXPECT_TRUE(objects_within(1.0));
}

// A change-over that comes to nothing.
TEST_P(ChangeOverTest, SaysItInTheEndInAnyCase) {
  EXPECT_EQ(driver.prepare_command_mode_switch(kTheirs, {}), return_type::OK);
  teensy.say(GetParam());
  EXPECT_FALSE(objects_within(4.0));
  EXPECT_TRUE(objects_within(2.0));
}

INSTANTIATE_TEST_SUITE_P(Driver, ChangeOverTest, ::testing::Values("stop", "usb out"));

}  // namespace
