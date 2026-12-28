// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "teensy_board.hpp"

#include <Arduino.h>
#include <avr/eeprom.h>

#include "can.hpp"
#include "conversions.hpp"
#include "trike/link.hpp"
#include "trike/robot_config.hpp"

namespace trike::teensy {

namespace {

namespace pin = config::pin;

constexpr int kUsbBuffer = 2048;  // the core sends in pieces of this size
static_assert(link::kMaxEncoded <= kUsbBuffer);
static_assert(E2END + 1 == kEepromSize);

float share_of_supply(uint8_t analog_pin) { return static_cast<float>(analogRead(analog_pin)) / 4096.0F; }

uint8_t* storage(std::size_t at) { return reinterpret_cast<uint8_t*>(eeprom_address(at)); }

}  // namespace

void TeensyBoard::begin() {
  for (const uint8_t output :
       {pin::kSupervisorHeartbeat, pin::kContactorPermit, pin::kFanPwm, pin::kStatusRed, pin::kStatusGreen}) {
    digitalWrite(output, LOW);
    pinMode(output, OUTPUT);
  }
  analogWriteFrequency(pin::kFanPwm, 25'000);  // what fans with four wires expect
  pinMode(pin::kStopRequestN, INPUT_PULLUP);   // a broken wire reads as a stop
  pinMode(pin::kContactorFeedbackN, INPUT_PULLUP);
  analogReadResolution(12);
  analogReadAveraging(4);
  load_cell_.begin();
  start_can();
}

// For the first 15 ms after a program has opened the port the core sends nothing. What comes in waits as long, so that
// every request gets its answer.
std::size_t TeensyBoard::host_receive(uint8_t* data, std::size_t size) {
  const bool open = (usb_cdc_line_rtsdtr & (USB_SERIAL_DTR | USB_SERIAL_RTS)) != 0;
  if (open && !Serial) return 0;
  const int count = usb_serial_read(data, size);  // never waits
  return count > 0 ? static_cast<std::size_t>(count) : 0;
}

void TeensyBoard::start_cycle() {
  const uint32_t now = micros();
  for (CanPort& port : can_ports) port.start_cycle(now);
  if (write_left_ > 0) {  // one byte in each cycle, because interrupts are off while the flash memory is written
    eeprom_write_byte(storage(write_at_++), *write_data_++);
    --write_left_;
  }
}

Inputs TeensyBoard::read_inputs() {
  Inputs inputs;
  inputs.stop_requested = digitalReadFast(pin::kStopRequestN) != LOW;
  inputs.contactor_closed = digitalReadFast(pin::kContactorFeedbackN) == LOW;
  inputs.bus_voltage = bus_volts(share_of_supply(pin::kBusVoltage));
  inputs.bus_current = bus_amps(share_of_supply(pin::kBusCurrent));
  for (std::size_t bus = 0; bus < kBuses; ++bus) inputs.bus_off[bus] = can_ports[bus].take_bus_off();

  constexpr std::array<uint8_t, 4> kThermistors{pin::kThermistor1, pin::kThermistor2, pin::kThermistor3,
                                                pin::kThermistor4};
  case_temperature_[next_thermistor_] = thermistor_celsius(share_of_supply(kThermistors[next_thermistor_]));
  next_thermistor_ = (next_thermistor_ + 1) % kThermistors.size();
  inputs.case_temperature = case_temperature_;

  load_cell_.read(inputs, micros());

  // STUB: there is no driver for the BNO085 yet, the motion sensor that the profile `robot` needs on pins kImuSda and
  // kImuScl. Until somebody writes one, the board reports that none is present, whatever is connected.
  inputs.imu_present = false;
  return inputs;
}

void TeensyBoard::wait() {
  const uint32_t now = micros();
  for (CanPort& port : can_ports) port.poll(now);
}

uint32_t TeensyBoard::now_us() { return micros(); }

bool TeensyBoard::can_send(uint8_t bus, const CanFrame& frame) { return can_ports[bus].send(frame); }

// Sends only while a program has the port open. With two free pieces, the one in use and one more, a packet always fits
// and the core never waits.
bool TeensyBoard::host_send(const uint8_t* data, std::size_t size) {
  if (!Serial || usb_serial_write_buffer_free() < kUsbBuffer) return false;
  usb_serial_write(data, size);
  return true;
}

void TeensyBoard::apply(const Outputs& outputs) {
  digitalWriteFast(pin::kSupervisorHeartbeat, outputs.heartbeat);
  digitalWriteFast(pin::kContactorPermit, outputs.permit);
  digitalWriteFast(pin::kStatusRed, outputs.red);
  digitalWriteFast(pin::kStatusGreen, outputs.green);
  const int fan = static_cast<int>(outputs.fan * 256.0F);
  if (fan != fan_) analogWrite(pin::kFanPwm, fan);
  fan_ = fan;
}

void TeensyBoard::storage_read(std::size_t at, uint8_t* data, std::size_t size) {
  for (std::size_t i = 0; i < size; ++i) data[i] = eeprom_read_byte(storage(at + i));
}

void TeensyBoard::storage_write(std::size_t at, const uint8_t* data, std::size_t size) {
  write_at_ = at;
  write_data_ = data;
  write_left_ = size;
}

}  // namespace trike::teensy
