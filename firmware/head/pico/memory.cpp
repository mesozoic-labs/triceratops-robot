// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "memory.hpp"

#include <hardware/flash.h>
#include <hardware/regs/addressmap.h>
#include <hardware/watchdog.h>
#include <pico/flash.h>

#include "head/config.hpp"

namespace head {
namespace {

// Near the end of the memory, far from the program. The very last sector stays free: when a new program is copied onto
// the drive, a chip of the first series writes a page there (its fault RP2350-E10).
constexpr uint32_t kPlace = PICO_FLASH_SIZE_BYTES - (Flash::kSectors + 1) * Flash::kSector;

struct Job {
  uint32_t at;
  const uint8_t* bytes;  // null: erase a sector
};

// No processor may read a program from the flash memory while it is written, so the other one stands still and nothing
// interrupts this one. Erasing takes 0.05 s, in the worst case 0.4 s (maker of the memory). No joint moves then.
void run(Job job) {
  watchdog_enable(1500, true);
  flash_safe_execute(
      [](void* pointer) {
        const Job& now = *static_cast<const Job*>(pointer);
        if (now.bytes) flash_range_program(now.at, now.bytes, Flash::kPage);
        else flash_range_erase(now.at, Flash::kSector);
      },
      &job, 100);
  watchdog_enable(static_cast<uint32_t>(safety::kChipWatchdog * 1000.0F), true);
}

}  // namespace

const uint8_t* PicoFlash::data() const { return reinterpret_cast<const uint8_t*>(XIP_BASE + kPlace); }

void PicoFlash::erase(std::size_t sector) { run({kPlace + static_cast<uint32_t>(sector * kSector), nullptr}); }

void PicoFlash::write(std::size_t page, const uint8_t* bytes) {
  run({kPlace + static_cast<uint32_t>(page * kPage), bytes});
}

}  // namespace head
