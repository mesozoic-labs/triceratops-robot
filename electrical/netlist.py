# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads wiring.yaml: devices, wires, where they are, and what is joined with what.

    python -m electrical.netlist K1.A1      show everything that is joined with this terminal
"""

from __future__ import annotations

import math
import sys
from collections import defaultdict
from collections.abc import Iterable
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import yaml

SOURCE = Path(__file__).with_name("wiring.yaml")
RIG = Path(__file__).parent / "rig" / "wiring.yaml"
SIDES = ("top", "bottom", "left", "right")

# What is inside a device: (terminal, terminal, what joins them). A pair counts only if the device has both terminals.
#   link      always joined          no, nc    contact that is open or closed without power on the coil
#   quick     contact of the stop relay that opens at once          slow      one that opens after the delay
#   diode     from the first to the second only                    reverse   conducts only if the supply is swapped
#   brake     the clamp's switch, open unless the bus is too high
CONTACTOR = [("1", "2", "no"), ("3", "4", "no"), ("5", "6", "no"), ("13", "14", "no"), ("21", "22", "nc"),
             ("A1", "A2", "coil")]
RELAY4 = [*((f"{n}1", f"{n}4", "no") for n in "1234"), *((f"{n}1", f"{n}2", "nc") for n in "1234"),
          ("A1", "A2", "coil")]
KINDS: dict[str, list[tuple[str, str, str]]] = {
    "source48": [], "source24": [], "strip": [], "connector": [], "capacitor": [], "lamp": [], "voltmeter": [],
    "dcdc": [], "bar": [], "usb_isolator": [], "fan": [], "computer": [], "drive": [], "amplifier": [],
    "thermistor": [], "load_cell": [],
    "board_io": [("0V", t, "link") for t in ("0V2", "0V_ADC", "0V_CUR", "0V_VBUS", "0V_HB", "0V_T", "0V_EN",
                                             "0V_LIGHT", "0V_SPARE")]
    + [("CAN0_0V", t, "link") for t in ("CAN1_0V", "CAN2_0V")] + [("3V3_ADC", "3V3_CUR", "link")],
    "board_sup": [("0V", "0V2", "link")],
    "fuse": [("1", "2", "fuse")],
    "bridge": [("-", "+", "reverse")],
    "contactor": CONTACTOR,
    "relay4": RELAY4,
    "stop_relay": [("13", "14", "quick"), ("23", "24", "quick"), ("37", "38", "slow"), ("47", "48", "slow")],
    "two_nc": [("11", "12", "nc"), ("21", "22", "nc")],
    "one_no": [("3", "4", "no")],
    "thermal": [("1", "2", "nc")],
    "resistor": [("1", "2", "resistor")],
    "current_sensor": [("IP+", "IP-", "link")],
    "clamp": [("IN+", "OUT+", "diode"), ("IN-", "OUT-", "link"), ("OUT+", "BR1", "link"), ("BR2", "OUT-", "brake")],
}


class WiringError(ValueError):
    pass


@dataclass(frozen=True)
class Wire:
    id: int
    group: str
    start: str                      # DEVICE.TERMINAL
    end: str
    awg: int
    color: str
    mm: int                         # as written: 0 means "from the places in the box"
    amps: float
    text: str
    cable: str = ""


def split(end: str) -> tuple[str, str]:
    device, _, terminal = end.partition(".")
    return device, terminal


class Wiring:
    def __init__(self, data: dict):
        self.data = data
        self.devices: dict[str, dict] = data["devices"]
        self.cables: dict[str, dict] = data["cables"]
        self.wires: dict[int, Wire] = {}
        for group, wires in data["wires"].items():
            for w in wires:
                if w["id"] in self.wires:
                    raise WiringError(f"wire {w['id']} exists twice")
                self.wires[w["id"]] = Wire(w["id"], group, w["from"], w["to"], w["awg"], w["color"], w["mm"], w["amps"],
                                           w["for"],
                                           w.get("cable", ""))

    # --- devices -----------------------------------------------------------------------------------------------------

    def terminals(self, device: str) -> list[str]:
        d = self.devices[device]
        return [str(t) for side in SIDES for t in d.get(side, [])]

    def inside(self, device: str) -> list[tuple[str, str, str]]:
        """The device's internal connections as (DEVICE.TERMINAL, DEVICE.TERMINAL, what)."""
        d, own = self.devices[device], self.terminals(device)
        if d["kind"] == "bar":
            return [(f"{device}.{own[0]}", f"{device}.{t}", "link") for t in own[1:]]
        return [(f"{device}.{a}", f"{device}.{b}", what) for a, b, what in KINDS[d["kind"]] if a in own and b in own]

    # --- setups ------------------------------------------------------------------------------------------------------

    def of(self, setup: str) -> list[Wire]:
        """The wires of a setup. This file has one, `leg`. The motor rig has a file of its own."""
        groups = self.data["setups"][setup]
        return [w for w in self.wires.values() if w.group in groups]

    def mates(self, setup: str) -> list[tuple[str, str]]:
        """Pairs of contacts that touch when every plug is in its socket."""
        return [(f"{a}.{t}", f"{b}.{t}") for a, b in self.data["mates"][setup].items()
                for t in self.terminals(a) if t in self.terminals(b)]

    def devices_of(self, setup: str) -> list[str]:
        used = {split(end)[0] for w in self.of(setup) for end in (w.start, w.end)}
        used |= {d for pair in self.data["mates"][setup].items() for d in pair}
        return [d for d in self.devices if d in used]

    # --- places ------------------------------------------------------------------------------------------------------

    @lru_cache
    def box(self, device: str) -> tuple[float, float, float, float] | None:
        """x, y, width, height. A resistor that hangs in a wire sits right at the terminal where its short end goes."""
        d = self.devices[device]
        if "box" in d:
            return tuple(d["box"])
        if d["place"] == "inline":
            short = next((w for w in self.wires.values() if w.end == f"{device}.1" and w.mm and w.mm <= 40), None)
            if short and self.box(split(short.start)[0]):
                x, y, side = self.place(short.start)
                return (x - 1.5, y - 13, 3, 9) if side == "top" else (x - 1.5, y + 4, 3, 9)
        return None

    @lru_cache
    def place(self, end: str) -> tuple[float, float, str]:
        """Where a terminal is: x, y and the side of its device."""
        device, terminal = split(end)
        d, box = self.devices[device], self.box(device)
        if box is None:
            raise WiringError(f"{device} has no place in the box")
        x, y, w, h = box
        if d["place"] == "inline":
            up = y < self.place(next(e.start for e in self.wires.values() if e.end == f"{device}.1"))[1]
            top = (terminal == "2") == up
            return x + w / 2, y if top else y + h, "top" if top else "bottom"
        for side in SIDES:
            names = [str(t) for t in d.get(side, [])]
            if terminal in names:
                share, inset = (names.index(terminal) + 0.5) / len(names), d.get("inset", 0)
                if side in ("left", "right"):
                    share = inset + (1 - 2 * inset) * share
                return {"top": (x + share * w, y, side), "bottom": (x + share * w, y + h, side),
                        "left": (x, y + share * h, side), "right": (x + w, y + share * h, side)}[side]
        raise WiringError(f"{end}: no such terminal")

    def length(self, wire: Wire) -> int:
        """Length to cut, in mm: as written, or worked out from the places, generously, in steps of 50 mm."""
        if wire.mm:
            return wire.mm
        (x0, y0, _), (x1, y1, _) = self.place(wire.start), self.place(wire.end)
        way = abs(x1 - x0) + abs(y1 - y0)
        places = {self.devices[split(e)[0]]["place"] for e in (wire.start, wire.end)}
        extra = 80 + 0.25 * way                         # both ends, and the way around other devices
        extra += 150 if places & {"wall", "top"} else 0                             # from the plate to a wall
        return max(100, 50 * math.ceil((way + extra) / 50))


@lru_cache
def load_wiring() -> Wiring:
    return Wiring(yaml.safe_load(SOURCE.read_text()))


@lru_cache
def load_rig() -> Wiring:
    """The motor rig, only to compare: the leg's box begins as the box of the rig."""
    return Wiring(yaml.safe_load(RIG.read_text()))


def stays(w: Wiring) -> dict[int, int]:
    """The wires that are in the box already when it comes from the rig: number here -> number there. Both ends, gauge
    and color are the same, and it is long enough. The color of a jumper wire says nothing."""
    there = {frozenset((x.start, x.end)): x for x in load_rig().wires.values()}
    out = {}
    for x in w.wires.values():
        y = there.get(frozenset((x.start, x.end)))
        if y and (x.awg, x.cable) == (y.awg, y.cable) and (x.color == y.color or x.cable == "C25") \
                and load_rig().length(y) >= w.length(x):
            out[x.id] = y.id
    return out


def at_home(w: Wiring, device: str) -> bool:
    """Does this device sit in the box of the motor rig already, at the same place? For a fuse that means its holder."""
    here, there = w.devices[device], load_rig().devices.get(device)
    return there is not None and all(here.get(k) == there.get(k) for k in ("kind", "place", "box")) \
        and (here["bill"] == there["bill"] or here["kind"] == "fuse")


def neighbors(edges: Iterable[tuple[str, str]]) -> dict[str, set[str]]:
    out: dict[str, set[str]] = defaultdict(set)
    for a, b in edges:
        out[a].add(b)
        out[b].add(a)
    return out


def reach(edges: Iterable[tuple[str, str]], start: str) -> set[str]:
    """Everything that is joined with `start`."""
    joined, seen, todo = neighbors(edges), {start}, [start]
    while todo:
        for other in joined[todo.pop()]:
            if other not in seen:
                seen.add(other)
                todo.append(other)
    return seen


def copper(w: Wiring, setup: str, without: Iterable[int] = (),
           inside: tuple[str, ...] = ("link",)) -> list[tuple[str, str]]:
    """The joints of a setup: wires, plugs, and the internal connections named in `inside`."""
    skip = set(without)
    edges = [(x.start, x.end) for x in w.of(setup) if x.id not in skip] + w.mates(setup)
    return edges + [(a, b) for d in w.devices_of(setup) for a, b, what in w.inside(d) if what in inside]


def main() -> int:
    w = load_wiring()
    for end in sys.argv[1:]:
        for setup in w.data["setups"]:
            others = sorted(reach(copper(w, setup), end) - {end})
            print(f"{setup}: {end} is joined with {', '.join(others) or 'nothing'}")
    if len(sys.argv) == 1:
        for setup in w.data["setups"]:
            print(f"{setup}: {len(w.devices_of(setup))} devices, {len(w.of(setup))} wires")
    return 0


if __name__ == "__main__":
    sys.exit(main())
