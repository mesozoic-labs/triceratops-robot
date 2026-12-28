// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The head's program on a Raspberry Pi Pico 2, on the head board TR-H-703. Everything that decides something is in
// core/. The first processor talks with servos, senses and computer a hundred times a second, the second one paints the
// eyes.
#include <hardware/gpio.h>
#include <hardware/watchdog.h>
#include <pico/binary_info.h>
#include <pico/bootrom.h>
#include <pico/stdio/driver.h>
#include <pico/stdio_usb.h>
#include <pico/time.h>
#include <pico/unique_id.h>
#include <tusb.h>

#include <algorithm>

#include "displays.hpp"
#include "head/head.hpp"
#include "lights.hpp"
#include "memory.hpp"
#include "pins.hpp"
#include "senses.hpp"
#include "servo_bus.hpp"

namespace head {
namespace {

class HeadBoard final : public Board {
 public:
  void begin() { bus_.begin(); }

  uint32_t now() override { return time_us_32(); }
  void servo_power(bool on) override { gpio_put(pin::kServoOn, on); }

  void speed(Chain chain, uint32_t bits_per_second) override { bus_.speed(chain, bits_per_second); }
  void send(Chain chain, const uint8_t* data, std::size_t size) override { bus_.send(chain, data, size); }
  int receive(Chain chain, uint32_t microseconds) override { return bus_.receive(chain, microseconds); }

  std::size_t from_computer(uint8_t* data, std::size_t room) override {
    const int count = stdio_usb.in_chars(reinterpret_cast<char*>(data), static_cast<int>(room));
    return static_cast<std::size_t>(std::max(count, 0));
  }
  bool to_computer(const uint8_t* data, std::size_t size) override {
    if (!stdio_usb_connected() || tud_cdc_write_available() < size) return false;
    stdio_usb.out_chars(reinterpret_cast<const char*>(data), static_cast<int>(size));
    return true;
  }

  bool load(void* data, std::size_t size) override { return store_.load(data, size); }
  bool save(const void* data, std::size_t size) override { return store_.save(data, size); }
  void restart_as_drive() override { reset_usb_boot(0, 0); }

  std::array<uint8_t, 8> serial() override {
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    std::array<uint8_t, 8> bytes{};
    std::copy_n(id.id, bytes.size(), bytes.begin());
    return bytes;
  }
  link::ResetCause reset_cause() override {
    // A new program is started by the chip's own watchdog too, but not because time ran out
    return watchdog_enable_caused_reboot() ? link::ResetCause::kWatchdog : link::ResetCause::kPower;
  }

 private:
  ServoBus bus_;
  PicoFlash flash_;
  Store store_{flash_};
};

HeadBoard board;
Displays displays;
Lights lights;
SenseBoard senses;

// The lamp on the controller: a short flash each second while the servos are off, on while they are driven, quick
// flashes when something is wrong.
bool lamp(link::State state, uint32_t step) {
  if (state == link::State::kFault) return step % 20 < 10;
  return state == link::State::kOff || state == link::State::kNumbering ? step % 100 < 5 : true;
}

[[noreturn]] void run() {
  constexpr auto kStep = static_cast<uint32_t>(kPeriod * 1e6F);
  constexpr uint32_t kLate = kStep / 4;
  // Before anything else: no power for the servos. A resistor on the board says the same until this line runs
  gpio_init(pin::kServoOn);
  gpio_set_dir(pin::kServoOn, true);
  gpio_init(pin::kLamp);
  gpio_set_dir(pin::kLamp, true);
  gpio_init(PICO_SMPS_MODE_PIN);  // less ripple on 3.3 V, for the microphone
  gpio_set_dir(PICO_SMPS_MODE_PIN, true);
  gpio_put(PICO_SMPS_MODE_PIN, true);

  stdio_usb_init();
  board.begin();
  lights.begin();
  senses.begin();
  displays.begin();
  static Head head(board);
  watchdog_enable(static_cast<uint32_t>(safety::kChipWatchdog * 1000.0F), true);

  uint32_t due = time_us_32(), seen = 0, seen_step = 0;
  for (uint32_t step = 0;; ++step) {
    while (static_cast<int32_t>(time_us_32() - due) < 0) tight_loop_contents();
    const uint32_t from = time_us_32();
    const bool late = from - due > kLate;
    due = late ? from + kStep : due + kStep;

    head.step(senses.read(kPeriod));
    displays.show(head.show());
    if (step % 2 == 0) lights.show(head.show().lights);
    gpio_put(pin::kLamp, lamp(head.state(), step));

    // If the second processor stands still for a second, the program is broken: start again, with the servos off
    if (step % 100 == 0) {
      const uint32_t pictures = displays.pictures();
      head.pictures(0.5F * static_cast<float>(pictures - seen));
      if (pictures != seen || step < 200) seen_step = step;
      seen = pictures;
    }
    if (step - seen_step < 200) watchdog_update();
    head.took(time_us_32() - from, late);
  }
}

}  // namespace
}  // namespace head

// Can be read in the finished file, see make_ready.py
bi_decl(bi_program_feature(head::kFingerprintText));

int main() { head::run(); }
