// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// FlexCAN_T4 may be used in this file only: every file that includes it gets a set of interrupt functions of its own.
#include "can.hpp"

#include <Arduino.h>
#include <FlexCAN_T4.h>

#include "ring.hpp"
#include "trike/robot_config.hpp"

namespace trike::teensy {

namespace {

namespace pin = config::pin;
static_assert(pin::kCan0Tx == 22 && pin::kCan0Rx == 23 && pin::kCan1Tx == 1 && pin::kCan1Rx == 0 &&
                  pin::kCan2Tx == 31 && pin::kCan2Rx == 30,
              "FlexCAN_T4 is used with its default pins");

FlexCAN_T4<CAN1, RX_SIZE_2, TX_SIZE_2> controller_0;
FlexCAN_T4<CAN2, RX_SIZE_2, TX_SIZE_2> controller_1;
FlexCAN_T4<CAN3, RX_SIZE_2, TX_SIZE_2> controller_2;

// Three full buses bring at most 54 frames in a control cycle. The three interrupts have the same priority, so they
// never interrupt each other and count as one writer.
Ring<Arrival, 256> arrivals;

// Called in the interrupt, at the end of the frame.
template <uint8_t kBus>
void received(const CAN_message_t& message) {
  if (message.flags.extended || message.flags.remote || message.len != 8) return;  // no drive sends such a thing
  Arrival arrival{micros(), kBus, {message.id, {}}};
  for (std::size_t i = 0; i < 8; ++i) arrival.frame.data[i] = message.buf[i];
  arrivals.push(arrival);
}

volatile uint32_t* registers(uint32_t address) { return reinterpret_cast<volatile uint32_t*>(address); }

// FlexCAN_T4 halts a controller before every change and waits for that without a limit. A controller whose input stays
// low, as on a pin without a transceiver, might never halt. So it is halted here first. If that takes longer than the
// longest frame it is reset, because a reset ends with the controller halted. Nobody has seen this on a real chip.
void halt(uint32_t address) {
  volatile uint32_t& main = *registers(address);
  const uint32_t halted = main | FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT;
  main = halted;
  for (uint32_t asked = micros(); (main & FLEXCAN_MCR_FRZ_ACK) == 0;) {
    if (micros() - asked < 300) continue;
    main = main | FLEXCAN_MCR_SOFT_RST;
    while ((main & FLEXCAN_MCR_SOFT_RST) != 0) {
    }
    main = halted;
    asked = micros();
  }
}

// `address`: of its registers. The input gets a pull-up of 100 kilohm, so that a pin without a transceiver reads high,
// like a free bus. A transceiver drives it both ways and does not notice.
template <typename Can>
void start(Can& can, uint32_t address, uint8_t input, _MB_ptr callback) {
  pinMode(input, INPUT_PULLUP);
  can.begin();  // makes the pin a CAN input that only keeps its last level
  *portControlRegister(input) |= IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(2);
  halt(address);
  can.setBaudRate(config::kCanBitrate);
  can.setMaxMB(32);
  halt(address);
  can.enableFIFO();  // leaves it halted, until take_over()
  can.onReceive(FIFO, callback);
  can.enableFIFOInterrupt();
}

}  // namespace

std::array<CanPort, kBuses> can_ports{CanPort(registers(CAN1)), CanPort(registers(CAN2)), CanPort(registers(CAN3))};

void start_can() {
  start(controller_0, CAN1, pin::kCan0Rx, received<0>);
  start(controller_1, CAN2, pin::kCan1Rx, received<1>);
  start(controller_2, CAN3, pin::kCan2Rx, received<2>);
  for (CanPort& port : can_ports) port.take_over(micros());
}

bool next_arrival(Arrival& arrival) { return arrivals.pop(arrival); }

}  // namespace trike::teensy
