// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "senses.hpp"

#include <hardware/adc.h>
#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/i2c.h>
#include <pico/time.h>

#include <algorithm>

#include "pins.hpp"

namespace head {
namespace {

// --- Analog: four inputs, one after the other, into a ring ---
constexpr std::size_t kInputs = 4;  // ear, 12 V, 5 V, supply of the controller
constexpr unsigned kRingBits = 13;  // bytes: 1024 rounds, 32 ms
constexpr std::size_t kRing = (1U << kRingBits) / sizeof(uint16_t);
alignas(1U << kRingBits) std::array<volatile uint16_t, kRing> ring;

constexpr float kStep = 3.3F / 4096.0F;                // volts
constexpr float kDivider12 = (47.0F + 10.0F) / 10.0F;  // resistors on the board, kΩ
constexpr float kDivider5 = (10.0F + 10.0F) / 10.0F;

// --- The touch chip AT42QT1070, five of its seven keys ---
constexpr uint8_t kChip = 0x1B, kId = 0x2E;
constexpr uint8_t kSignals = 4, kUsual = 18;  // registers: what each key measures, and what it measures without a hand
constexpr unsigned kPatience = 2000;          // µs for one exchange

// Register, value. The chip follows weather and warmth by itself, and stops doing so while somebody touches a key
constexpr uint8_t kSetUp[][2] = {
    {39, 8 << 2}, {40, 8 << 2}, {41, 8 << 2}, {42, 8 << 2}, {43, 8 << 2},  // mean of 8, each key for itself
    {44, 0},      {45, 0},                                                 // two keys are not connected
    {54, 1},                                                               // a new round every 8 ms
    {56, 1},  // nobody is touching: this is the usual value
};
constexpr float kNear = 6.0F, kFirm = 60.0F;  // counts: noise, and a hand through 3 mm of nylon (estimated)

bool tell(uint8_t at, uint8_t value) {
  const uint8_t bytes[2] = {at, value};
  return i2c_write_timeout_us(i2c0, kChip, bytes, 2, false, kPatience) == 2;
}

bool ask(uint8_t at, uint8_t* into, std::size_t size) {
  return i2c_write_timeout_us(i2c0, kChip, &at, 1, false, kPatience) == 1 &&
         i2c_read_timeout_us(i2c0, kChip, into, size, false, kPatience) == static_cast<int>(size);
}

}  // namespace

void SenseBoard::begin() {
  // The button and the wire to the stand
  gpio_init(pin::kSet);
  gpio_pull_up(pin::kSet);
  gpio_init(pin::kWhere);
  gpio_disable_pulls(pin::kWhere);
  gpio_init(pin::kWherePull);
  gpio_disable_pulls(pin::kWherePull);
  gpio_set_input_enabled(pin::kWherePull, false);

  i2c_init(i2c0, 400000);
  for (unsigned wire : {pin::kSda, pin::kScl}) gpio_set_function(wire, GPIO_FUNC_I2C);

  adc_init();
  for (unsigned input : {pin::kEar, pin::kVolts12, pin::kVolts5, pin::kVoltsIn}) adc_gpio_init(input);
  adc_select_input(0);
  adc_set_round_robin((1U << kInputs) - 1);
  adc_fifo_setup(true, true, 1, false, false);
  adc_set_clkdiv(static_cast<float>(clock_get_hz(clk_adc)) / static_cast<float>(Ear::kRate * kInputs) - 1.0F);
  channel_ = static_cast<unsigned>(dma_claim_unused_channel(true));
  dma_channel_config config = dma_channel_get_default_config(channel_);
  channel_config_set_transfer_data_size(&config, DMA_SIZE_16);
  channel_config_set_read_increment(&config, false);
  channel_config_set_write_increment(&config, true);
  channel_config_set_ring(&config, true, kRingBits);
  channel_config_set_dreq(&config, DREQ_ADC);
  dma_channel_configure(channel_, &config, ring.data(), &adc_hw->fifo, dma_encode_endless_transfer_count(), true);
  adc_run(true);
}

const Senses& SenseBoard::read(float dt) {
  read_analog();
  ear_.step(dt);
  senses_.ear_works = ear_.works();
  senses_.feelings.noise = ear_.noise();
  if (steps_ % 4 == 0) read_touch(4.0F * dt);
  read_where();
  senses_.button = !gpio_get(pin::kSet);
  ++steps_;
  return senses_;
}

void SenseBoard::read_analog() {
  const uint32_t bytes = dma_channel_hw_addr(channel_)->write_addr - reinterpret_cast<uintptr_t>(ring.data());
  const uint32_t end = bytes / sizeof(uint16_t) / kInputs * kInputs;  // whole rounds only
  uint32_t rounds = 0, volts12 = 0, volts5 = 0;
  for (; taken_ != end; taken_ = (taken_ + kInputs) % kRing, ++rounds) {
    ear_.hear(ring[taken_]);
    volts12 += ring[taken_ + 1];
    volts5 += ring[taken_ + 2];
  }
  if (rounds == 0) return;
  const float scale = kStep / static_cast<float>(rounds);
  senses_.servo_12v = static_cast<float>(volts12) * scale * kDivider12;
  senses_.servo_5v = static_cast<float>(volts5) * scale * kDivider5;
}

bool SenseBoard::set_up_touch() {
  uint8_t id = 0;
  if (!ask(0, &id, 1) || id != kId) return false;
  for (const auto& pair : kSetUp) {
    if (!tell(pair[0], pair[1])) return false;
  }
  return true;
}

void SenseBoard::read_touch(float dt) {
  if (!touch_ready_) {
    senses_.touch_works = false;
    senses_.feelings.touch.fill(0.0F);
    if ((retry_ -= dt) > 0.0F) return;
    retry_ = 1.0F;
    touch_ready_ = set_up_touch();
    return;
  }
  std::array<uint8_t, 2 * kPads> now{}, usual{};
  if (!ask(kSignals, now.data(), now.size()) || !ask(kUsual, usual.data(), usual.size())) {
    touch_ready_ = false;
    retry_ = 0.0F;
    return;
  }
  for (std::size_t i = 0; i < kPads; ++i) {  // a hand makes the value smaller
    const int nearer = (usual[2 * i] << 8 | usual[2 * i + 1]) - (now[2 * i] << 8 | now[2 * i + 1]);
    senses_.feelings.touch[i] = limit((static_cast<float>(nearer) - kNear) / (kFirm - kNear), 0.0F, 1.0F);
  }
  senses_.touch_works = true;
}

// Contact 10 of the port. The stand joins it to 0 V through 10 kΩ. A weak pull-up (47 kΩ) then reads low, and with a
// stronger one beside it (2.2 kΩ) it reads high. An open wire is high both times, a short circuit is low both times,
// and both mean: not on the stand. The input is switched off between two looks because of the fault RP2350-E9.
void SenseBoard::read_where() {
  gpio_set_input_enabled(pin::kWhere, true);
  busy_wait_us_32(2);
  const bool high = gpio_get(pin::kWhere);
  gpio_set_input_enabled(pin::kWhere, false);
  if (strong_) senses_.on_stand = high && weak_low_;
  else weak_low_ = !high;
  strong_ = !strong_;
  gpio_put(pin::kWherePull, true);
  gpio_set_dir(pin::kWherePull, strong_);
}

}  // namespace head
