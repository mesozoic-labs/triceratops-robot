# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Which controller can draw two eyes that look alive, and still talk to the servos? The table in README.md.

    python3 -m electrical.head.eyes

A picture has 240 x 240 dots of 16 bits, and 25 new pictures a second is the least at which a glance looks smooth. Every
picture has to be painted and sent to the display. All times are calculated or come from a program that imitates the
chip (simulated). None was measured.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

DOTS = 240 * 240
BITS = 16 * DOTS
PICTURE = 2 * DOTS / 1000  # KB. Without room for a whole one, it has to be painted while it is on its way
SEEN = 45239  # dots of the round picture. The corners are never painted
ENOUGH = 25  # pictures a second
# Processor cycles for one dot with the painter of firmware/head/core/src/eyes.cpp. Simulated: the ready program for the
# RP2350 in the emulator rp2350js, and the same source for the smaller core of the SAMD21 in the emulator rp2040js
CORTEX_M33, CORTEX_M0 = 35, 93
DISPLAY = 14.99  # $, https://www.switch-science.com/products/7347


@dataclass(frozen=True)
class Choice:
    name: str
    clock: float  # MHz
    memory: float  # KB
    cycles: float  # for one dot
    share: float  # of one core that is free for painting. Where servos and USB share it: 0.7 (estimated)
    wire: float  # MHz, clock of the wire to a display
    wires: int  # displays that it can feed at the same time
    eyes: int  # that it has to draw
    price: float  # $, controller and displays of the whole head
    source: str
    flash: str
    why: str

    @property
    def fits(self) -> bool:
        return self.memory >= self.eyes * PICTURE

    @property
    def sending(self) -> float:
        """ms until every eye has its next picture."""
        return BITS / self.wire / 1000 * math.ceil(self.eyes / self.wires)

    @property
    def painting(self) -> float:
        return SEEN * self.cycles / self.clock / 1000 * self.eyes / self.share

    @property
    def pictures(self) -> float:
        """Each second in each eye. With a whole picture in memory, one is painted while the other one is sent."""
        return 1000 / (max(self.sending, self.painting) if self.fits else self.sending + self.painting)


CHOICES = (
    Choice("OpenRB-150", 48, 32, CORTEX_M0, 0.7, 12, 1, 2, 28.64 + 2 * DISPLAY, "https://www.robotis.us/robot-parts/",
           "Arduino IDE", "Even with nothing to paint, and with its wire at the chip's limit of 24 MHz instead of the "
           f"12 of its library, it would be {24e6 / BITS / 2:.0f}"),
    Choice("Raspberry Pi Pico 2", 150, 520, CORTEX_M33, 1.0, 37.5, 2, 2, 6.60 + 2 * DISPLAY,
           "https://www.sparkfun.com/raspberry-pi-pico-2-with-headers.html", "copy one file onto a drive",
           "Its second core only paints. **Chosen**"),
    Choice("Teensy 4.1", 600, 1024, CORTEX_M33, 0.7, 37.5, 2, 2, 33.60 + 2 * DISPLAY,
           "https://pjrc.com/store/teensy41_pins.html", "a loader program of its maker",
           "More than enough, but dearer. Cycles taken as on the Pico 2"),
    Choice("one Waveshare RP2350-LCD-1.28 in each eye, a Pico 2 for the servos", 150, 520, CORTEX_M33, 1.0, 37.5, 1, 1,
           6.60 + 2 * 17.99, "https://waveshare.com/RP2350-LCD-1.28.htm", "copy three files onto three drives",
           "4 wires to each eye instead of 8, but three programs that must agree"),
)


def table() -> str:
    out = ["| Controller | Room for a whole picture | Sending | Painting | Pictures a second "
           "| Controllers and displays | New program | |", "| --- | --- | ---: | ---: | ---: | ---: | --- | --- |"]
    for c in CHOICES:
        out.append(f"| [{c.name}]({c.source}) | {'yes' if c.fits else f'**no**, {c.memory:.0f} of {PICTURE:.0f} KB'} | "
                   f"{c.sending:.0f} ms | {c.painting:.0f} ms | {'**' if c.pictures < ENOUGH else ''}{c.pictures:.0f}"
                   f"{'**' if c.pictures < ENOUGH else ''} | ${c.price:.0f} | {c.flash} | {c.why} |")
    return "\n".join(out)


if __name__ == "__main__":
    print(table())
