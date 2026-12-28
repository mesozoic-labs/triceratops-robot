// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "displays.hpp"

#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>
#include <hardware/spi.h>
#include <pico/critical_section.h>
#include <pico/flash.h>
#include <pico/multicore.h>
#include <pico/time.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>

#include "head/eyes.hpp"
#include "pins.hpp"

namespace head {
namespace {

constexpr uint32_t kBits = 37500000;  // per second. The display takes up to 100 MHz, 200 mm of cable does not
constexpr uint32_t kPause = 1000000 / static_cast<uint32_t>(eyes::kPictures);  // µs from picture to picture
constexpr unsigned kDim = 2047;  // steps of the backlight: 73 kHz, nobody sees or hears it

struct Screen {
  spi_inst_t* spi;
  unsigned sck, din, dc, cs;
  bool left;
  unsigned channel = 0;
  uint32_t due = 0;
  int shown = 0;  // pictures since it was last reminded
};
std::array<Screen, 2> screens{{{spi0, pin::kLeftSck, pin::kLeftDin, pin::kLeftDc, pin::kLeftCs, true},
                               {spi1, pin::kRightSck, pin::kRightDin, pin::kRightDc, pin::kRightCs, false}}};
std::array<Picture, 2> pictures;
EyePainter painter;

// What the first processor hands over
struct Order {
  std::array<EyeLook, 2> eyes{};
  std::array<std::array<char, 16>, 4> words{};
  std::array<uint8_t, 2> eye_turn{};
  float screen = 0.0F;
};
Order order;
critical_section_t gate;
std::atomic<uint32_t> sent{0};

// Start-up values of the display's maker: number, count of values, values. They set voltages and the brightness curve.
// As in https://github.com/adafruit/Adafruit_GC9A01A by Limor Fried and Phil Burgess for Adafruit Industries, BSD
// license. Their whole notice stands in ready/NOTICES.txt
// clang-format off
constexpr uint8_t kStart[] = {
    0xEF, 0, 0xEB, 1, 0x14, 0xFE, 0, 0xEF, 0, 0xEB, 1, 0x14, 0x84, 1, 0x40, 0x85, 1, 0xFF, 0x86, 1, 0xFF,
    0x87, 1, 0xFF, 0x88, 1, 0x0A, 0x89, 1, 0x21, 0x8A, 1, 0x00, 0x8B, 1, 0x80, 0x8C, 1, 0x01, 0x8D, 1, 0x01,
    0x8E, 1, 0xFF, 0x8F, 1, 0xFF, 0xB6, 2, 0x00, 0x00, 0x3A, 1, 0x05, 0x90, 4, 0x08, 0x08, 0x08, 0x08,
    0xBD, 1, 0x06, 0xBC, 1, 0x00, 0xFF, 3, 0x60, 0x01, 0x04, 0xC3, 1, 0x13, 0xC4, 1, 0x13, 0xC9, 1, 0x22,
    0xBE, 1, 0x11, 0xE1, 2, 0x10, 0x0E, 0xDF, 3, 0x21, 0x0C, 0x02, 0xF0, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A,
    0xF1, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F, 0xF2, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A,
    0xF3, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F, 0xED, 2, 0x1B, 0x0B, 0xAE, 1, 0x77, 0xCD, 1, 0x63, 0xE8, 1, 0x34,
    0x62, 12, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70,
    0x63, 12, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70,
    0x64, 7, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07, 0x66, 10, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00,
    0x00, 0x00, 0x67, 10, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98,
    0x74, 7, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00, 0x98, 2, 0x3E, 0x07, 0x35, 0, 0x21, 0};
// clang-format on
constexpr uint8_t kSleepOut = 0x11, kInverted = 0x21, kDisplayOn = 0x29, kColumns = 0x2A, kRows = 0x2B, kWrite = 0x2C,
                  kMount = 0x36, kDots = 0x3A;
// The four ways to mount it, in quarter turns: which way rows and columns run. Bit 3: blue and red are swapped
constexpr std::array<uint8_t, 4> kTurn{0x48, 0x28, 0x88, 0xE8};

void command(const Screen& s, uint8_t number, const uint8_t* values, std::size_t count) {
  gpio_put(s.cs, true);  // the end of the last picture
  spi_set_format(s.spi, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
  gpio_put(s.dc, false);
  gpio_put(s.cs, false);
  spi_write_blocking(s.spi, &number, 1);
  if (count > 0) {
    gpio_put(s.dc, true);
    spi_write_blocking(s.spi, values, count);
  }
  gpio_put(s.cs, true);
}

void set_up(Screen& s) {
  spi_init(s.spi, kBits);
  for (unsigned p : {s.sck, s.din}) {
    gpio_set_function(p, GPIO_FUNC_SPI);
    gpio_set_slew_rate(p, GPIO_SLEW_RATE_FAST);
  }
  for (unsigned p : {s.dc, s.cs}) {
    gpio_init(p);
    gpio_put(p, true);
    gpio_set_dir(p, true);
  }
  s.channel = static_cast<unsigned>(dma_claim_unused_channel(true));
}

// The next dots fill the display from its corner to the opposite one.
void whole_picture(const Screen& s) {
  constexpr uint8_t kAll[4] = {0, 0, 0, static_cast<uint8_t>(kEyeSize - 1)};
  command(s, kColumns, kAll, 4);
  command(s, kRows, kAll, 4);
}

void start(const Screen& s) {
  for (std::size_t i = 0; i < sizeof(kStart); i += 2U + kStart[i + 1]) {
    command(s, kStart[i], &kStart[i + 2], kStart[i + 1]);
  }
  whole_picture(s);
  command(s, kSleepOut, nullptr, 0);
}

// A spark from a hand can make a display forget that it is awake. So it hears again now and then what it knows already.
void remind(const Screen& s) {
  constexpr uint8_t kSixteenBits = 0x05;
  for (uint8_t number : {kDisplayOn, kInverted, kSleepOut}) command(s, number, nullptr, 0);
  command(s, kDots, &kSixteenBits, 1);
  whole_picture(s);
}

bool sending(const Screen& s) { return dma_channel_is_busy(s.channel) || spi_is_busy(s.spi); }

void send(const Screen& s, const Picture& picture, uint8_t turn) {
  command(s, kMount, &kTurn[turn % 4U], 1);
  command(s, kWrite, nullptr, 0);
  spi_set_format(s.spi, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
  gpio_put(s.dc, true);
  gpio_put(s.cs, false);
  dma_channel_config config = dma_channel_get_default_config(s.channel);
  channel_config_set_transfer_data_size(&config, DMA_SIZE_16);
  channel_config_set_dreq(&config, spi_get_dreq(s.spi, true));
  dma_channel_configure(s.channel, &config, &spi_get_hw(s.spi)->dr, picture.data(), picture.size(), true);
}

// One eye after the other: paint, send, paint the other one while this one is on its way.
[[noreturn]] void second_processor() {
  flash_safe_execute_core_init();  // so that the first one may stop us while it writes to the flash memory
  for (Screen& s : screens) set_up(s);
  gpio_put(pin::kEyesReset, false);
  sleep_ms(10);
  gpio_put(pin::kEyesReset, true);
  sleep_ms(120);
  for (const Screen& s : screens) start(s);
  sleep_ms(120);

  Order now;
  float brightness = 0.0F;
  bool on = false;
  const uint32_t begin = time_us_32();
  for (std::size_t i = 0; i < screens.size(); ++i) screens[i].due = begin + static_cast<uint32_t>(i) * kPause / 2;
  for (;;) {
    for (std::size_t i = 0; i < screens.size(); ++i) {
      Screen& s = screens[i];
      while (static_cast<int32_t>(time_us_32() - s.due) < 0 || sending(s)) tight_loop_contents();
      critical_section_enter_blocking(&gate);
      now = order;
      critical_section_exit(&gate);

      if (now.words[0][0] != '\0') {
        EyePainter::write(pictures[i],
                          {now.words[0].data(), now.words[1].data(), now.words[2].data(), now.words[3].data()},
                          color565(255, 170, 60));
      } else {
        painter.paint(pictures[i], now.eyes[i], s.left);
      }
      if (on && ++s.shown >= 2 * eyes::kPictures) remind(s), s.shown = 0;
      send(s, pictures[i], now.eye_turn[i]);
      const uint32_t count = ++sent;
      if (!on && count > 4) {  // both hold a whole picture
        for (const Screen& each : screens) {
          while (sending(each)) tight_loop_contents();
          command(each, kDisplayOn, nullptr, 0);
        }
        on = true;
      }
      brightness = on ? now.screen : 0.0F;
      pwm_set_gpio_level(pin::kEyesLight, static_cast<uint16_t>(brightness * brightness * (kDim + 1)));
      s.due += kPause;
      if (static_cast<int32_t>(time_us_32() - s.due) > static_cast<int32_t>(kPause)) s.due = time_us_32();
    }
  }
}

}  // namespace

void Displays::begin() {
  critical_section_init(&gate);
  gpio_init(pin::kEyesReset);
  gpio_set_dir(pin::kEyesReset, true);
  gpio_set_function(pin::kEyesLight, GPIO_FUNC_PWM);
  pwm_config config = pwm_get_default_config();
  pwm_config_set_wrap(&config, kDim);
  pwm_init(pwm_gpio_to_slice_num(pin::kEyesLight), &config, true);
  pwm_set_gpio_level(pin::kEyesLight, 0);
  multicore_launch_core1(second_processor);
}

void Displays::show(const Show& show) {
  Order next;
  next.eyes = show.eyes;
  next.eye_turn = show.eye_turn;
  next.screen = limit(show.screen, 0.0F, 1.0F);
  for (std::size_t i = 0; i < next.words.size(); ++i) {
    if (show.words[i]) std::strncpy(next.words[i].data(), show.words[i], next.words[i].size() - 1);
  }
  critical_section_enter_blocking(&gate);
  order = next;
  critical_section_exit(&gate);
}

uint32_t Displays::pictures() const { return sent; }

}  // namespace head
