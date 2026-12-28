// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "servo_bus.hpp"

#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/pio.h>
#include <hardware/timer.h>

#include "pins.hpp"
#include "wires.pio.h"

namespace head {
namespace {

constexpr std::size_t kRing = 256;  // bytes. The longest answer is much shorter
alignas(kRing) std::array<std::array<volatile uint8_t, kRing>, 2> rings;

struct Pins {
  unsigned tx, direction, rx;
};
constexpr std::array<Pins, 2> kPins{{{pin::kTx12, pin::kDir12, pin::kRx12}, {pin::kTx5, pin::kDir5, pin::kRx5}}};

}  // namespace

void ServoBus::begin() {
  const unsigned send_at = pio_add_program(pio0, &servo_send_program);
  const unsigned listen_at = pio_add_program(pio0, &servo_listen_program);
  for (std::size_t i = 0; i < lines_.size(); ++i) {
    Line& line = lines_[i];
    const Pins& pins = kPins[i];
    line.sender = pio_claim_unused_sm(pio0, true);
    line.listener = pio_claim_unused_sm(pio0, true);

    // The wire rests high, the buffer listens
    pio_sm_set_pins_with_mask(pio0, line.sender, 1U << pins.tx, 1U << pins.tx | 1U << pins.direction);
    pio_sm_set_pindirs_with_mask(pio0, line.sender, ~0U, 1U << pins.tx | 1U << pins.direction);
    pio_gpio_init(pio0, pins.tx);
    pio_gpio_init(pio0, pins.direction);
    pio_sm_config sender = servo_send_program_get_default_config(send_at);
    sm_config_set_out_pins(&sender, pins.tx, 1);
    sm_config_set_set_pins(&sender, pins.tx, 1);
    sm_config_set_sideset_pins(&sender, pins.direction);
    sm_config_set_out_shift(&sender, true, false, 32);
    sm_config_set_fifo_join(&sender, PIO_FIFO_JOIN_TX);
    sm_config_set_mov_status(&sender, STATUS_TX_LESSTHAN, 1);
    pio_sm_init(pio0, line.sender, send_at, &sender);

    pio_gpio_init(pio0, pins.rx);
    gpio_pull_up(pins.rx);  // while we send the buffer lets go of this pin
    pio_sm_set_consecutive_pindirs(pio0, line.listener, pins.rx, 1, false);
    pio_sm_config listener = servo_listen_program_get_default_config(listen_at);
    sm_config_set_in_pins(&listener, pins.rx);
    sm_config_set_jmp_pin(&listener, pins.rx);
    sm_config_set_in_shift(&listener, true, false, 32);
    sm_config_set_fifo_join(&listener, PIO_FIFO_JOIN_RX);
    pio_sm_init(pio0, line.listener, listen_at, &listener);

    line.channel = dma_claim_unused_channel(true);
    dma_channel_config config = dma_channel_get_default_config(static_cast<unsigned>(line.channel));
    channel_config_set_transfer_data_size(&config, DMA_SIZE_8);
    channel_config_set_read_increment(&config, false);
    channel_config_set_write_increment(&config, true);
    channel_config_set_ring(&config, true, 8);  // 256 bytes
    channel_config_set_dreq(&config, pio_get_dreq(pio0, line.listener, false));
    // The eight bits arrive at the upper end of the word
    const auto* from = reinterpret_cast<const volatile uint8_t*>(&pio0->rxf[line.listener]) + 3;
    dma_channel_configure(static_cast<unsigned>(line.channel), &config, rings[i].data(), from,
                          dma_encode_endless_transfer_count(), true);

    speed(static_cast<Chain>(i), 1000000);
    pio_sm_set_enabled(pio0, line.listener, true);
    pio_sm_set_enabled(pio0, line.sender, true);
  }
}

void ServoBus::speed(Chain chain, uint32_t bits_per_second) {
  const Line& line = lines_[static_cast<std::size_t>(chain)];
  const float divider = static_cast<float>(clock_get_hz(clk_sys)) / (8.0F * static_cast<float>(bits_per_second));
  pio_sm_set_clkdiv(pio0, line.sender, divider);
  pio_sm_set_clkdiv(pio0, line.listener, divider);
}

uint32_t ServoBus::arrived(std::size_t chain) const {
  const auto channel = static_cast<unsigned>(lines_[chain].channel);
  return dma_channel_hw_addr(channel)->write_addr - reinterpret_cast<uintptr_t>(rings[chain].data());
}

void ServoBus::send(Chain chain, const uint8_t* data, std::size_t size) {
  const auto i = static_cast<std::size_t>(chain);
  Line& line = lines_[i];
  for (std::size_t k = 0; k < size; ++k) {
    // Whatever arrives from the last byte on is the answer. It may come sooner than an interrupt ends
    if (k + 1 == size) line.taken = arrived(i);
    pio_sm_put_blocking(pio0, line.sender, data[k]);
  }
  // The sender waits for more only when the last bit is out. It has turned the buffer round by then
  const uint32_t waits = 1U << (PIO_FDEBUG_TXSTALL_LSB + line.sender);
  pio0->fdebug = waits;
  while ((pio0->fdebug & waits) == 0) tight_loop_contents();
}

int ServoBus::receive(Chain chain, uint32_t microseconds) {
  const auto i = static_cast<std::size_t>(chain);
  Line& line = lines_[i];
  const uint32_t start = time_us_32();
  while (arrived(i) == line.taken) {
    if (time_us_32() - start >= microseconds) return -1;
  }
  const uint8_t byte = rings[i][line.taken];
  line.taken = (line.taken + 1) % kRing;
  return byte;
}

}  // namespace head
