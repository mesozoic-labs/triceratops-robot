// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The drive protocol against the worked examples of the maker's manual, "CAN BUS Motor Motion Protocol V4.4". Each test
// names the section it takes its bytes from.
#include <doctest/doctest.h>

#include <cmath>
#include <string>

#include "about.hpp"
#include "trike/rmd.hpp"

using namespace trike;
using rmd::Command;
using rmd::Data;
using rmd::kDegree;
using test::about;

TEST_SUITE("rmd") {
  TEST_CASE("commands without values") {
    CHECK(rmd::simple(Command::kShutDown) == Data{0x80});     // 2.16
    CHECK(rmd::simple(Command::kStop) == Data{0x81});         // 2.17
    CHECK(rmd::simple(Command::kReadAngle) == Data{0x92});    // 2.11
    CHECK(rmd::simple(Command::kReadStatus1) == Data{0x9A});  // 2.13
    CHECK(rmd::simple(Command::kReadStatus2) == Data{0x9C});  // 2.14
    CHECK(rmd::simple(Command::kReadMode) == Data{0x70});     // 2.26
    CHECK(rmd::simple(Command::kReset) == Data{0x76});        // 2.27
    CHECK(rmd::simple(Command::kReadRuntime) == Data{0xB1});  // 2.30
    CHECK(rmd::simple(Command::kReadVersion) == Data{0xB2});  // 2.31
  }

  TEST_CASE("torque, 2.18") {
    CHECK(rmd::torque(1.0F) == Data{0xA1, 0, 0, 0, 0x64, 0, 0, 0});
    CHECK(rmd::torque(-1.0F) == Data{0xA1, 0, 0, 0, 0x9C, 0xFF, 0, 0});
    const rmd::Status2 plus = rmd::read_status2({0xA1, 0x32, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00});
    CHECK(plus.temperature == 50);
    CHECK(plus.current == about(1.0));
    CHECK(plus.velocity == about(500.0 * kDegree));
    CHECK(plus.angle == about(45.0 * kDegree));
    const rmd::Status2 minus = rmd::read_status2({0xA1, 0x32, 0x9C, 0xFF, 0x0C, 0xFE, 0xD3, 0xFF});
    CHECK(minus.current == about(-1.0));
    CHECK(minus.velocity == about(-500.0 * kDegree));
    CHECK(minus.angle == about(-45.0 * kDegree));
  }

  TEST_CASE("speed, 2.19") {
    // The example leaves the torque limit in byte 1 at 0, which means none. The encoder never does that.
    CHECK(rmd::speed(100.0F * kDegree, 60) == Data{0xA2, 60, 0, 0, 0x10, 0x27, 0, 0});
    CHECK(rmd::speed(-100.0F * kDegree, 60) == Data{0xA2, 60, 0, 0, 0xF0, 0xD8, 0xFF, 0xFF});
    CHECK(rmd::speed(1.0F, 0)[1] == 1);
  }

  TEST_CASE("position, 2.20, and with a torque limit, 2.23") {
    CHECK(rmd::position(360.0F * kDegree, 500.0F * kDegree) == Data{0xA4, 0, 0xF4, 0x01, 0xA0, 0x8C, 0, 0});
    CHECK(rmd::position(-360.0F * kDegree, 500.0F * kDegree) == Data{0xA4, 0, 0xF4, 0x01, 0x60, 0x73, 0xFF, 0xFF});
    CHECK(rmd::position_force(360.0F * kDegree, 500.0F * kDegree, 60) ==
          Data{0xA9, 0x3C, 0xF4, 0x01, 0xA0, 0x8C, 0, 0});
    CHECK(rmd::position_force(-360.0F * kDegree, 500.0F * kDegree, 60) ==
          Data{0xA9, 0x3C, 0xF4, 0x01, 0x60, 0x73, 0xFF, 0xFF});
    // A speed or a torque of 0 would mean "no limit".
    CHECK(rmd::position(1.0F, 0.0F)[2] == 1);
    CHECK(rmd::position_force(1.0F, 0.0F, 0)[1] == 1);
  }

  TEST_CASE("angle over many turns, 2.11") {
    CHECK(rmd::read_angle({0x92, 0, 0, 0, 0xA0, 0x8C, 0, 0}) == about(360.0 * kDegree));
    CHECK(rmd::read_angle({0x92, 0, 0, 0, 0x60, 0x73, 0xFF, 0xFF}) == about(-360.0 * kDegree));
  }

  TEST_CASE("status 1, 2.13") {
    const rmd::Status1 s = rmd::read_status1({0x9A, 0x32, 0x00, 0x01, 0xE5, 0x01, 0x04, 0x00});
    CHECK(s.temperature == 50);
    CHECK(s.brake_released);
    CHECK(s.voltage == about(48.5));
    CHECK(s.errors == 0x0004);  // undervoltage
  }

  TEST_CASE("status 2, 2.14") {
    const rmd::Status2 s = rmd::read_status2({0x9C, 0x32, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00});
    CHECK(s.temperature == 50);
    CHECK(s.current == about(1.0));
    CHECK(s.velocity == about(500.0 * kDegree));
    CHECK(s.angle == about(45.0 * kDegree));
  }

  TEST_CASE("run time, 2.30, and version, 2.31") {
    CHECK(rmd::read_u32({0xB1, 0, 0, 0, 0, 0, 0, 0x10}) == 268435456U);
    CHECK(rmd::read_u32({0xB2, 0, 0, 0, 0x2E, 0x89, 0x34, 0x01}) == 20220206U);
  }

  TEST_CASE("communication timeout, 2.32") {
    CHECK(rmd::set_timeout(1000) == Data{0xB3, 0, 0, 0, 0xE8, 0x03, 0, 0});
    // The first example sends 0, which switches the protection off. This encoder cannot.
    CHECK(rmd::set_timeout(0) == Data{0xB3, 0, 0, 0, 1, 0, 0, 0});
    CHECK(rmd::read_u32(rmd::set_timeout(50)) == 50);
  }

  TEST_CASE("bit rate, 2.33") {
    CHECK(rmd::set_baudrate(0) == Data{0xB4});
    CHECK(rmd::set_baudrate(1) == Data{0xB4, 0, 0, 0, 0, 0, 0, 1});
  }

  TEST_CASE("mode, 2.26") { CHECK(rmd::read_mode({0x70, 0, 0, 0, 0, 0, 0, 0x03}) == 3); }

  TEST_CASE("model name, 2.34") {
    const auto text = [](const rmd::NamePart& p) { return std::string(p.letters.data(), p.count); };
    CHECK(rmd::read_model(1) == Data{0xB5, 0x01, 0x01});
    CHECK(rmd::read_model(3) == Data{0xB5, 0x01, 0x03});  // the example does not show this. The table does
    const rmd::NamePart first = rmd::read_name({0xB5, 0x01, 0x01, 0x58, 0x38, 0x53, 0x32, 0x56});
    CHECK(text(first) == "X8S2V");
    CHECK(first.first == 0);
    CHECK_FALSE(first.whole);
    const rmd::NamePart last = rmd::read_name({0xB5, 0x01, 0x03, '-', 'L', 0, 0xFF, 7});
    CHECK(text(last) == "-L   ");
    CHECK(last.first == 10);
    // The form before V4.4, with the example of the open-source driver myactuator_rmd.
    const rmd::NamePart old = rmd::read_name({0xB5, 0x58, 0x38, 0x53, 0x32, 0x56, 0x31, 0x30});
    CHECK(text(old) == "X8S2V10");
    CHECK(old.whole);
    CHECK(rmd::read_name({0xB5, 0x01, 0x00, 'X'}).count == 0);
    CHECK(rmd::read_name({0xB5, 0x01, 0x04, 'X'}).count == 0);

    CHECK(rmd::identify("X8S2V") == rmd::Model::kUnknown);  // the example's drive, which this robot has not
    CHECK(rmd::identify("RMD-X4-P36-36-E-L") == rmd::Model::kX4);
    CHECK(rmd::identify("X6-P20-60-E") == rmd::Model::kX6P20_60);
    CHECK(rmd::identify("X6-P20-50-E-L") == rmd::Model::kX6P20_50);
    CHECK(rmd::identify("X6") == rmd::Model::kX6);
    CHECK(rmd::identify("") == rmd::Model::kUnknown);
    CHECK(rmd::facts(rmd::Model::kX6).peak_torque == rmd::facts(rmd::Model::kX6P20_50).peak_torque);  // the weaker one
    CHECK(rmd::facts(rmd::Model::kX6).peak_torque < rmd::facts(rmd::Model::kX6P20_60).peak_torque);
    // A drive nobody knows: no more torque than any of them, and a limit in percent is taken of the largest current.
    for (const rmd::Model m : {rmd::Model::kX4, rmd::Model::kX6P20_50, rmd::Model::kX6P20_60}) {
      CHECK(rmd::facts(rmd::Model::kUnknown).peak_torque <= rmd::facts(m).peak_torque);
      CHECK(rmd::facts(rmd::Model::kUnknown).rated_current >= rmd::facts(m).rated_current);
    }
  }

  TEST_CASE("functions, 2.36") {
    CHECK(rmd::function(rmd::Function::kClearTurns, 0) == Data{0x20, 0x01});
    CHECK(rmd::function(rmd::Function::kCanIdFilter, 1) == Data{0x20, 0x02, 0, 0, 1, 0, 0, 0});
    CHECK(rmd::function(rmd::Function::kSetCanId, 7) == Data{0x20, 0x05, 0, 0, 7, 0, 0, 0});
  }

  TEST_CASE("the motion mode's worked example, chapter 4") {
    // 10 rad, 1.02 rad/s, kp 10, kd 10 and 0.416 of full torque, with the example's own full scales: 12.5 rad, 45
    // rad/s, 500 and 50. Each code is the example's, so the manual's text ("kd 0 to 5") and its table (12.566 rad, kp
    // to 1000) must be wrong if the example is right. That is for the bench to find out.
    const rmd::MotionScale scale{12.5F, 45.0F, 30.0F, 500.0F, 50.0F};
    const Data command{0xE6, 0x66, 0x82, 0xE0, 0x52, 0x33, 0x3B, 0x55};
    const rmd::Motion m = rmd::read_motion(command, scale);
    CHECK(m.position == about(10.0, 0.0001));
    CHECK(m.velocity == about(1.02, 0.02));
    CHECK(m.kp == about(10.0, 0.01));
    CHECK(m.kd == about(10.0, 0.01));
    CHECK(m.torque == about(0.4168 * 30.0, 0.001));
    CHECK(rmd::motion(m, scale) == command);

    const rmd::MotionReply r = rmd::read_motion_reply({0x01, 0xE6, 0x65, 0x82, 0xEB, 0x55, 0x00, 0x00}, scale);
    CHECK(r.node == 1);
    CHECK(r.position == about(10.0, 0.0001));
    CHECK(r.velocity == about(1.02, 0.02));
    CHECK(r.torque == about(0.4168 * 30.0, 0.001));
  }

  TEST_CASE("every reading of the manual's full scales survives a round trip") {
    for (const float position : rmd::kPositionScales) {
      for (const float kp : rmd::kKpScales) {
        for (const float kd : rmd::kKdScales) {
          for (const float torque : {rmd::kTorqueScaleBeforeV44, 30.0F, 60.0F}) {
            const rmd::MotionScale scale{position, rmd::kVelocityScale, torque, kp, kd};
            const rmd::Motion in{-1.2345F, 3.21F, -7.5F, 123.0F, 2.5F};
            const rmd::Motion out = rmd::read_motion(rmd::motion(in, scale), scale);
            CHECK(std::fabs(out.position - in.position) <= position / 65535.0F * 1.01F);
            CHECK(std::fabs(out.velocity - in.velocity) <= rmd::kVelocityScale / 4095.0F * 1.01F);
            CHECK(std::fabs(out.torque - in.torque) <= torque / 4095.0F * 1.01F);
            CHECK(std::fabs(out.kp - in.kp) <= 0.5F * kp / 4095.0F * 1.01F);
            CHECK(std::fabs(out.kd - in.kd) <= 0.5F * kd / 4095.0F * 1.01F);
          }
        }
      }
    }
  }

  TEST_CASE("a frame never asks for more than its number") {
    for (int i = -4000; i <= 4000; ++i) {
      const float value = static_cast<float>(i) * 0.01357F;
      CHECK(std::fabs(rmd::read_order(rmd::torque(value)).current) <= std::fabs(value) * 1.000001F);
      CHECK(std::fabs(rmd::read_order(rmd::speed(value, 10)).velocity) <= std::fabs(value) * 1.000001F);
      CHECK(std::fabs(rmd::read_order(rmd::position(value, 1.0F)).angle) <= std::fabs(value) * 1.000001F);
      if (std::fabs(value) > kDegree) {
        CHECK(rmd::read_order(rmd::position(0.0F, value)).velocity <= std::fabs(value) * 1.000001F);
      }
    }
  }

  TEST_CASE("nonsense becomes zero or the edge of the field, never another number") {
    CHECK(rmd::torque(NAN) == rmd::torque(0.0F));
    CHECK(rmd::speed(NAN, 10) == rmd::speed(0.0F, 10));
    CHECK(rmd::read_order(rmd::torque(1e30F)).current == about(327.67));
    CHECK(rmd::read_order(rmd::torque(-INFINITY)).current == about(-327.67));
    const rmd::MotionScale scale{12.5F, 45.0F, 30.0F, 500.0F, 5.0F};
    const rmd::Motion m = rmd::read_motion(rmd::motion({NAN, NAN, NAN, NAN, NAN}, scale), scale);
    CHECK(std::fabs(m.position) < 0.001F);
    CHECK(std::fabs(m.torque) < 0.01F);
    CHECK(m.kp == 0.0F);
    CHECK(m.kd == 0.0F);
  }
}
