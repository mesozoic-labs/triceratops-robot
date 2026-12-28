// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "lights.hpp"

#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/pio.h>

#include "pins.hpp"
#include "wires.pio.h"

namespace head {
namespace {

std::array<uint32_t, kLights> words;

}  // namespace

void Lights::begin() {
  const unsigned at = pio_add_program(pio1, &lights_program);
  machine_ = pio_claim_unused_sm(pio1, true);
  pio_gpio_init(pio1, pin::kLights);
  pio_sm_set_consecutive_pindirs(pio1, machine_, pin::kLights, 1, true);
  pio_sm_config config = lights_program_get_default_config(at);
  sm_config_set_set_pins(&config, pin::kLights, 1);
  sm_config_set_out_pins(&config, pin::kLights, 1);  // MOV PINS writes to these
  sm_config_set_out_shift(&config, false, true, 24);
  sm_config_set_fifo_join(&config, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&config, static_cast<float>(clock_get_hz(clk_sys)) / 8e6F);
  pio_sm_init(pio1, machine_, at, &config);
  pio_sm_set_enabled(pio1, machine_, true);

  channel_ = static_cast<unsigned>(dma_claim_unused_channel(true));
  dma_channel_config dma = dma_channel_get_default_config(channel_);
  channel_config_set_dreq(&dma, pio_get_dreq(pio1, machine_, true));
  dma_channel_configure(channel_, &dma, &pio1->txf[machine_], words.data(), words.size(), false);
}

void Lights::show(const Strip& strip) {
  if (dma_channel_is_busy(channel_)) return;
  for (std::size_t i = 0; i < strip.size(); ++i) {
    const Rgb& light = strip[i];
    words[i] = static_cast<uint32_t>(light.green) << 24 | static_cast<uint32_t>(light.red) << 16 |
               static_cast<uint32_t>(light.blue) << 8;
  }
  dma_channel_transfer_from_buffer_now(channel_, words.data(), words.size());
}

}  // namespace head
