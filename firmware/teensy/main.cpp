// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The program on the Teensy: a timer sets the pace, the controller does the work, a watchdog restarts the chip if the
// loop ever stops.
#include <Arduino.h>
#include <CrashReport.h>

#include <optional>

#include "can.hpp"
#include "teensy_board.hpp"
#include "trike/controller.hpp"
#include "version.hpp"

namespace {

using namespace trike;
using namespace trike::teensy;

TeensyBoard board;
std::optional<Controller> controller;
IntervalTimer timer;
volatile uint32_t ticks = 0;

// Restarts the chip one second after the last call of feed_watchdog(). It is so long because erasing a piece of the
// flash memory, now and then after a SAVE, stops everything for up to 0.4 s (maker). Nobody waits for it: the stop
// circuit opens the contactor when the heartbeat has been missing for 0.2 s.
void start_watchdog() {
  CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON);
  WDOG1_WMCR = 0;
  WDOG1_WCR = WDOG_WCR_WT(1) | WDOG_WCR_SRS | WDOG_WCR_WDA | WDOG_WCR_WDE;  // (1 + 1) x 0.5 s
}

void feed_watchdog() {
  WDOG1_WSR = 0x5555;
  WDOG1_WSR = 0xAAAA;
}

link::ResetCause reset_cause() {
  const uint32_t causes = SRC_SRSR;
  SRC_SRSR = causes;  // writing ones clears them, or the next start would see them again
  if (CrashReport) {
    CrashReport.clear();
    return link::ResetCause::kCrash;
  }
  if ((causes & SRC_SRSR_WDOG_RST_B) != 0) return link::ResetCause::kWatchdog;
  if ((causes & SRC_SRSR_IPP_RESET_B) != 0) return link::ResetCause::kPower;
  return link::ResetCause::kOther;
}

}  // namespace

void setup() {
  start_watchdog();  // first, because the libraries wait for the hardware without a limit
  board.begin();
  controller.emplace(board, Controller::Start{TRIKE_VERSION, reset_cause(), false});
  timer.begin([] { ticks = ticks + 1; }, kPeriodUs);
}

void loop() {
  static uint32_t seen = 0;
  while (ticks == seen) board.wait();
  seen = ticks;  // a cycle that came too late is skipped, not made up for
  feed_watchdog();

  Arrival arrival;
  while (next_arrival(arrival)) controller->on_can(arrival.bus, arrival.frame, arrival.time_us);
  uint8_t data[1024];
  for (int i = 0; i < 4; ++i) controller->on_host(data, board.host_receive(data, sizeof data));
  board.start_cycle();
  controller->step(board.read_inputs());
}
