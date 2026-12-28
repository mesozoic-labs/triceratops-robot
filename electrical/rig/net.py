# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads the rig's wiring.yaml with the tools of electrical/netlist.py, and knows the modules that only the rig has."""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import NamedTuple

import yaml

from electrical.netlist import Wire, Wiring, copper, reach, split

HERE = Path(__file__).parent
SOURCE = HERE / "wiring.yaml"
SETUP = "rig"

# What is inside: (terminal, terminal, "link" always joined, "no" or "nc" contact that is open or closed at rest).
# The relay module has four relays with two changeover contacts each: 3B-NO is relay 3, second contact, open at rest.
KINDS: dict[str, list[tuple[str, str, str]]] = {
    "relay_module": [(f"{n}{half}-C", f"{n}{half}-{side}", side.lower()) for n in "1234" for half in "AB"
                     for side in ("NO", "NC")],
    "teensy_adapter": [("GND1", "GND2", "link"), ("GND1", "GND3", "link"), ("3V3a", "3V3b", "link")],
    "can_module": [], "amplifier": [], "voltmeter": [],
}


class Contact(NamedTuple):
    a: str                          # DEVICE.TERMINAL
    b: str
    rest: bool                      # closed while nothing moves it
    by: str                         # what moves it: K1, KR.1, S0, S2, TH1

    @property
    def name(self) -> str:
        device, one = split(self.a)
        return f"{device} {one} to {split(self.b)[1]}"


class Rig(Wiring):
    """The wiring of the rig. There is one setup, so `wires` holds what `of(SETUP)` returns."""

    def inside(self, device: str) -> list[tuple[str, str, str]]:
        kind, own = self.devices[device]["kind"], self.terminals(device)
        if kind not in KINDS:
            return super().inside(device)
        return [(f"{device}.{a}", f"{device}.{b}", what) for a, b, what in KINDS[kind] if a in own and b in own]

    @lru_cache
    def contacts(self) -> tuple[Contact, ...]:
        out = []
        for d, v in self.devices.items():
            for a, b, what in self.inside(d):
                if what in ("no", "nc"):
                    by = f"{d}.{split(a)[1][0]}" if v["kind"] == "relay_module" else d
                    out.append(Contact(a, b, what == "nc", by))
        return tuple(out)

    @lru_cache
    def ends(self) -> tuple[str, ...]:
        """Every terminal of every device."""
        return tuple(f"{d}.{t}" for d in self.devices for t in self.terminals(d))

    @lru_cache
    def links(self, teensy: bool) -> tuple[tuple[str, str], ...]:
        """What is always joined inside the devices. The Teensy joins its GND pins only while it sits in its adapter."""
        return tuple((a, b) for d in self.devices if teensy or d != "TA"
                     for a, b, what in self.inside(d) if what == "link")

    def at(self, end: str) -> list[Wire]:
        """The wires at a terminal."""
        return [x for x in self.wires.values() if end in (x.start, x.end)]

    @lru_cache
    def net(self, end: str) -> frozenset[str]:
        """Everything that wires, plugs and bars join with this terminal."""
        return frozenset(reach(copper(self, SETUP), end))

    # --- places of resistors that bridge two terminals of one row -----------------------------------------------------

    @lru_cache
    def bridge(self, device: str) -> tuple[str, str] | None:
        """The two terminals that a resistor joins, if they stand in one row of one device."""
        if self.devices[device]["place"] != "inline":
            return None
        ends = []
        for t in ("1", "2"):
            leg, = self.at(f"{device}.{t}")
            ends.append(leg.start if leg.end == f"{device}.{t}" else leg.end)
        a, b = (split(e)[0] for e in ends)
        return tuple(ends) if a == b and self.place(ends[0])[2] == self.place(ends[1])[2] else None

    @lru_cache
    def box(self, device: str) -> tuple[float, float, float, float] | None:
        """Such a resistor lies across, 6 mm in front of its terminals. Others stand a little aside if their terminal
        holds a wire too."""
        ends = self.bridge(device)
        if not ends:
            own = super().box(device)
            if own and self.devices[device]["place"] == "inline":
                leg, = self.at(f"{device}.1")
                if len(self.at(leg.start)) > 1:
                    return own[0] + 3.2, *own[1:]
            return own
        (x0, y, side), (x1, _, _) = self.place(ends[0]), self.place(ends[1])
        long = min(8.0, abs(x1 - x0) - 2.4)
        return (x0 + x1 - long) / 2, y - 9 if side == "top" else y + 6, long, 3

    @lru_cache
    def place(self, end: str) -> tuple[float, float, str]:
        device, terminal = split(end)
        ends = self.bridge(device)
        if not ends:
            x, y, side = super().place(end)
            if (self.devices[device]["kind"], side) == ("clamp", "bottom"):     # out of the way of the other names
                left, _, wide, _ = self.box(device)
                x += 0.25 * (left + wide / 2 - x)
            return x, y, side
        x, y, w, h = self.box(device)
        left = (self.place(ends[0])[0] < self.place(ends[1])[0]) == (terminal == "1")
        return (x, y + h / 2, "left") if left else (x + w, y + h / 2, "right")


@lru_cache
def load_rig() -> Rig:
    return Rig(yaml.safe_load(SOURCE.read_text()))
