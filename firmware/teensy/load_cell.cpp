// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Commands and registers: ADS1220 datasheet, sections 8.5 and 8.6.
#include "load_cell.hpp"

#include <Arduino.h>
#include <SPI.h>

#include "conversions.hpp"
#include "ring.hpp"
#include "trike/robot_config.hpp"

namespace trike::teensy {

namespace {

namespace pin = config::pin;
static_assert(pin::kLoadcellMosi == 11 && pin::kLoadcellMiso == 12 && pin::kLoadcellSck == 13,
              "the default pins of SPI");

constexpr uint8_t kResetChip = 0x06;
constexpr uint8_t kStart = 0x08;
constexpr uint8_t kReadRegisters = 0x23;   // four, from the first
constexpr uint8_t kWriteRegisters = 0x43;  // four, from the first
constexpr uint8_t kRegisters[4] = {
    0x0E,  // between AIN0 and AIN1, gain 128
    0xD4,  // turbo mode, 2000 samples per second, one after the other
    0xC0,  // measured against the supply, which also feeds the load cell
    0x00,
};
constexpr float kNominalPeriod = 505.9F;  // us: 2072 cycles of the chip's 4.096 MHz clock (maker)
constexpr uint32_t kRetry = 1'000'000;    // us

// Slow enough for half a meter of wire and the resistors that protect the inputs (electrical/boards.md).
const SPISettings kBusSettings(1'000'000, MSBFIRST, SPI_MODE1);

struct Sample {
  uint32_t time_us;
  int32_t code;
};
Ring<Sample, 16> samples;

void select() {
  SPI.beginTransaction(kBusSettings);
  digitalWriteFast(pin::kLoadcellCs, LOW);
  delayNanoseconds(100);
}

void deselect() {
  delayNanoseconds(100);
  digitalWriteFast(pin::kLoadcellCs, HIGH);
  SPI.endTransaction();
}

// The chip has a new value. Three bytes take 24 us, during which a CAN interrupt may come first.
void fetch() {
  const uint32_t now = micros();
  select();
  const uint8_t high = SPI.transfer(0);
  const uint8_t middle = SPI.transfer(0);
  const uint8_t low = SPI.transfer(0);
  deselect();
  samples.push({now, cell_code(high, middle, low)});
}

}  // namespace

void LoadCell::begin() {
  digitalWrite(pin::kLoadcellCs, HIGH);
  pinMode(pin::kLoadcellCs, OUTPUT);
  pinMode(pin::kLoadcellDrdyN, INPUT_PULLUP);
  SPI.begin();
  tried_us_ = micros() - 2 * kRetry;  // so that the first cycle looks for it
}

bool LoadCell::configure() {
  detachInterrupt(pin::kLoadcellDrdyN);
  select();
  SPI.transfer(kResetChip);
  delayMicroseconds(60);  // the datasheet asks for 50 us and 32 cycles of the chip's clock
  SPI.transfer(kWriteRegisters);
  for (const uint8_t value : kRegisters) SPI.transfer(value);
  SPI.transfer(kReadRegisters);
  bool right = true;
  for (const uint8_t value : kRegisters) right = SPI.transfer(0) == value && right;
  if (right) SPI.transfer(kStart);
  deselect();
  if (!right) return false;
  attachInterrupt(pin::kLoadcellDrdyN, fetch, FALLING);
  NVIC_SET_PRIORITY(IRQ_GPIO6789, 144);  // after the CAN controllers, which have 128
  return true;
}

void LoadCell::read(Inputs& inputs, uint32_t now_us) {
  Sample sample;
  while (inputs.load_cell_count < inputs.load_cell.size() && samples.pop(sample)) {
    const float step = static_cast<float>(sample.time_us - newest_us_);
    if (!present_) {
      period_us_ = kNominalPeriod;
    } else if (step > 0.8F * kNominalPeriod && step < 1.2F * kNominalPeriod) {
      period_us_ += (step - period_us_) / 256.0F;  // the chip's clock is right to 2 % only (maker)
    }
    present_ = true;
    heard_us_ = now_us;
    newest_us_ = sample.time_us;
    inputs.load_cell[inputs.load_cell_count++] = cell_millivolts_per_volt(sample.code);
  }
  if (now_us - heard_us_ > 100'000) present_ = false;
  if (!present_ && now_us - tried_us_ > kRetry) {
    tried_us_ = now_us;
    configure();
  }
  inputs.load_cell_present = present_;
  inputs.load_cell_us = newest_us_;
  inputs.load_cell_period_us = period_us_;
}

}  // namespace trike::teensy
