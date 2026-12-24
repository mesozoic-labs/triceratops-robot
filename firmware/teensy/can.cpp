// FlexCAN_T4 may be used in this file only: every file that includes it gets a set of interrupt functions of its own.
#include "can.hpp"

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

template <typename Can>
void start(Can& can, _MB_ptr callback) {
  can.begin();
  can.setBaudRate(config::kCanBitrate);
  can.setMaxMB(32);
  can.enableFIFO();
  can.onReceive(FIFO, callback);
  can.enableFIFOInterrupt();
}

volatile uint32_t* registers(uint32_t address) { return reinterpret_cast<volatile uint32_t*>(address); }

}  // namespace

std::array<CanPort, kBuses> can_ports{CanPort(registers(CAN1)), CanPort(registers(CAN2)), CanPort(registers(CAN3))};

void start_can() {
  start(controller_0, received<0>);
  start(controller_1, received<1>);
  start(controller_2, received<2>);
  for (CanPort& port : can_ports) port.take_over(micros());
}

bool next_arrival(Arrival& arrival) { return arrivals.pop(arrival); }

}  // namespace trike::teensy
