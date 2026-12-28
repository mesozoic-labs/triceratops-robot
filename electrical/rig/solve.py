# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Voltages and resistances anywhere in the rig's wiring, for one position of its contacts.

`Network` turns wiring.yaml into resistors, sources and diodes and solves it (Kirchhoff, direct current). The meter
tests of the guide and the study of failures both get their numbers from here. Values are the makers' where a source
stands in README.md, otherwise typical ones: good enough to see what is on and what is off.
"""

from __future__ import annotations

import math
import os
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from functools import lru_cache

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")          # several threads only get in each other's way here
import numpy as np  # noqa: E402

from electrical.rig.net import SETUP, Rig  # noqa: E402

COIL = 107.0                        # ohm, K1: 5.4 W at 24 V (maker)
RELAY_INPUT = (1.4, 10300.0)        # V and ohm: gives the maker's 0.1 mA at 2.5 V, 0.35 mA at 5 V, 2.2 mA at 24 V
RELAY_SUPPLY = (4800.0, 1200.0)     # ohm: the module alone, and each relay that is on (maker: 20 mA)
PULLUP = 22000.0                    # ohm, inside the Teensy, INPUT_PULLUP
OUTPUT = 40.0                       # ohm, an output of the Teensy (estimated)
BRIDGE = 350.0                      # ohm, each arm of the load cell (typical: 350 or 1,000)
THERMISTOR = 10000.0                # ohm at 25 °C
VOLTMETER = 4800.0                  # ohm: about 10 mA at 48 V (estimated)
MOTOR_IDLE, MOTOR_WORKS = 700.0, 10.0       # ohm: electronics alone, and about 5 A
CAN_INPUT = 30000.0                 # ohm, a CAN pin to its own 0 V (typical)
FUSE = {"F1": 0.006, "F4": 0.15}    # ohm (typical)
CONTACT = 0.01                      # ohm
LEAK = 1e-9                         # siemens from every point to the star point: keeps loose ends calculable
INFINITE = 20e6                     # ohm, from here on a multimeter shows "OL"
STAR = "XD0.F"

SUPPLY = 48.0                       # V, what the 48 V supply is set to
SUPPLY_LIMIT = 10.0                 # A, its current limit
ADAPTER, ADAPTER_LIMIT = 24.0, 3.75         # V and A: 150 % of 2.5 A (estimated)


@dataclass(frozen=True)
class Part:
    """Between two nets. resistor: volt = 0. source: lifts a over b, gives at most `limit`. diode: current goes only
    from a to b."""

    kind: str
    a: str
    b: str
    ohm: float
    volt: float = 0.0
    limit: float = math.inf
    name: str = ""


class Nets:
    """Which terminals are joined. One of them stands for all, `net` gives its name."""

    def __init__(self, boss: Mapping[str, str] | None = None):
        self.boss = dict(boss or {})

    def net(self, end: str) -> str:
        while end in self.boss:
            end = self.boss[end]
        return end

    def join(self, pairs: Iterable[tuple[str, str]]) -> None:
        for a, b in pairs:
            a, b = self.net(a), self.net(b)
            if a != b:
                self.boss[a] = b


@lru_cache
def wired(w: Rig, without: frozenset[int], plugs: bool, teensy: bool) -> dict[str, str]:
    """What wires, plugs and the parts themselves join, whatever the contacts do."""
    nets = Nets()
    nets.join((x.start, x.end) for x in w.of(SETUP) if x.id not in without)
    nets.join((*(w.mates(SETUP) if plugs else ()), *w.links(teensy)))
    return {end: nets.net(end) for end in w.ends() if end in nets.boss}


class Network(Nets):
    """closed: which contacts are closed, as (terminal, terminal). parts: resistors, sources and diodes. plugs: the
    motor's plug is in. teensy: the board sits in its adapter. Without it nothing joins the adapter's GND terminals."""

    def __init__(self, w: Rig, closed: Iterable[tuple[str, str]], parts: Sequence[Part], without: Iterable[int] = (),
                 shorts: Iterable[tuple[str, str]] = (), plugs: bool = True, teensy: bool = True):
        super().__init__(wired(w, frozenset(without), plugs, teensy))
        self.join((*closed, *shorts))
        self.parts = list(parts)
        names = {self.net(e) for e in (*w.ends(), STAR)} | {self.net(e) for p in self.parts for e in (p.a, p.b)}
        self.index = {n: i for i, n in enumerate(sorted(names))}

    def _place(self, p: Part) -> tuple[int, int]:
        return self.index[self.net(p.a)], self.index[self.net(p.b)]

    def solve(self) -> None:
        """Finds the voltage of every net and `amps` of every part. Which sources are in their current limit and which
        diodes conduct is found by trying."""
        on = [p.kind != "diode" for p in self.parts]
        limited = [False] * len(self.parts)
        zero = self.index[self.net(STAR)]
        places = [self._place(p) for p in self.parts]
        for _ in range(60):
            matrix, right = np.eye(len(self.index)) * LEAK, np.zeros(len(self.index))
            for p, (i, j), works, limit in zip(self.parts, places, on, limited):
                if limit:
                    right[i] += p.limit
                    right[j] -= p.limit
                elif works:
                    g = 1 / p.ohm
                    matrix[i, i] += g
                    matrix[j, j] += g
                    matrix[i, j] -= g
                    matrix[j, i] -= g
                    lift = p.volt * g
                    right[i] += lift
                    right[j] -= lift
            matrix[zero, :], matrix[zero, zero], right[zero] = 0.0, 1.0, 0.0
            v = np.linalg.solve(matrix, right)
            amps, again = [], False
            for n, (p, (i, j)) in enumerate(zip(self.parts, places)):
                gap = float(v[i] - v[j])
                if p.kind == "source":
                    out = p.limit if limited[n] else (p.volt - gap) / p.ohm if on[n] else 0.0
                    if limited[n] and gap > p.volt + 1e-6:
                        limited[n], again = False, True
                    elif not limited[n] and on[n] and out > p.limit * (1 + 1e-9):
                        limited[n], again = True, True
                    elif on[n] and out < -1e-6:         # a supply does not swallow current
                        on[n], again = False, True
                    elif not on[n] and gap < p.volt - 1e-6:
                        on[n], again = True, True
                elif p.kind == "diode":
                    out = (gap - p.volt) / p.ohm if on[n] else 0.0
                    if on[n] and out < -1e-9 or not on[n] and gap > p.volt + 1e-6:
                        on[n], again = not on[n], True
                else:
                    out = (gap - p.volt) / p.ohm if p.volt else gap / p.ohm
                amps.append(out)
            if not again:
                break
        self.limited = {p.name for p, one in zip(self.parts, limited) if one}
        self.values = v
        self.amps = {p.name: a for p, a in zip(self.parts, amps) if p.name}

    def volt(self, end: str, against: str = STAR) -> float:
        return float(self.values[self.index[self.net(end)]] - self.values[self.index[self.net(against)]])

    def floats(self, end: str) -> bool:
        """Nothing holds this point. An input that floats shows anything."""
        here = self.net(end)
        return here != self.net(STAR) and all(here not in (self.net(p.a), self.net(p.b)) for p in self.parts)

    def ohms(self, pairs: Sequence[tuple[str, str]]) -> list[float]:
        """What a meter shows between two points without power: resistors only, diodes and supplies count as open."""
        n = len(self.index)
        matrix = np.eye(n) * 1e-10
        for p in self.parts:
            if p.kind == "resistor":
                i, j = self._place(p)
                matrix[[i, j], [i, j]] += 1 / p.ohm
                matrix[[i, j], [j, i]] -= 1 / p.ohm
        right = np.zeros((n, len(pairs)))
        places = [(self.index[self.net(a)], self.index[self.net(b)]) for a, b in pairs]
        for column, (i, j) in enumerate(places):
            right[i, column] += 1.0
            right[j, column] -= 1.0
        v = np.linalg.solve(matrix, right)
        return [0.0 if i == j else min(float(v[i, c] - v[j, c]), INFINITE) for c, (i, j) in enumerate(places)]


def passive(w: Rig, warm: Mapping[str, float] | None = None) -> list[Part]:
    """Everything that a meter sees as a resistor: resistors, fuses, coil, load cell, thermistors."""
    out = []
    for d, v in w.devices.items():
        if v["kind"] == "resistor":
            out.append(Part("resistor", f"{d}.1", f"{d}.2", v["ohms"], name=d))
        elif v["kind"] == "fuse":
            out.append(Part("resistor", f"{d}.1", f"{d}.2", FUSE[d], name=d))
        elif v["kind"] == "thermistor":
            out.append(Part("resistor", f"{d}.1", f"{d}.2", (warm or {}).get(d, THERMISTOR), name=d))
        elif v["kind"] == "contactor":
            out.append(Part("resistor", f"{d}.A1", f"{d}.A2", COIL, name=d))
        elif v["kind"] == "load_cell":
            out += [Part("resistor", f"{d}.{a}", f"{d}.{b}", BRIDGE, name=f"{d} {a} {b}")
                    for a in ("E+", "E-") for b in ("S+", "S-")]
    return out


def electronics(w: Rig, relays_on: Iterable[str] = (), motor: float = MOTOR_IDLE) -> list[Part]:
    """What modules, voltmeter and motor take while they have power. The motor is there only if its plug is in."""
    base, each = RELAY_SUPPLY
    out = [Part("resistor", "KR.V+", "KR.GND", 1 / (1 / base + len(set(relays_on)) / each), name="KR"),
           *(Part("diode", f"KR.IN{n}", "KR.GND", RELAY_INPUT[1], RELAY_INPUT[0], name=f"KR.{n}") for n in "123"),
           Part("resistor", "H3.+", "H3.-", VOLTMETER, name="H3"),
           Part("resistor", "M1.VCC", "M1.GND", motor, name="M1"),
           Part("resistor", "M1.CANH", "M1.GND", CAN_INPUT), Part("resistor", "M1.CANL", "M1.GND", CAN_INPUT),
           Part("resistor", "U3.5V", "U3.GND", 83.0, name="U3"),
           Part("resistor", "U3.H", "U3.inside", CAN_INPUT), Part("resistor", "U3.L", "U3.inside", CAN_INPUT),
           Part("resistor", "U3.inside", "U3.G", 1e6),
           Part("resistor", "U5.DVDD", "U5.DGND", 3300.0), Part("resistor", "U5.AVDD", "U5.AGND", 3300.0),
           Part("diode", "D1.-", "D1.+", 0.02, 1.6, name="D1"),
           Part("diode", "U2.IN+", "U2.OUT+", 0.002, 0.02, name="U2")]
    return out


def supply(volt: float = SUPPLY, limit: float = SUPPLY_LIMIT) -> Part:
    return Part("source", "PS1.+", "PS1.-", 0.005, volt, limit, "PS1")


def adapter(volt: float = ADAPTER) -> Part:
    return Part("source", "PS2.+", "PS2.-", 0.05, volt, ADAPTER_LIMIT, "PS2")


def teensy(w: Rig, permit: bool | None) -> list[Part]:
    """The Teensy with USB power. permit: pin 5 high or low. None: the pin floats, as in the first moment after a
    reset."""
    out = [Part("source", "TA.3V3a", "TA.GND1", 0.5, 3.3, 0.25, "3V3"),
           Part("source", "TA.VIN", "TA.GND1", 0.3, 5.0, 0.5, "5V"),
           Part("resistor", "TA.2", "TA.3V3a", PULLUP), Part("resistor", "TA.3", "TA.3V3a", PULLUP)]
    if permit is not None:
        out.append(Part("resistor", "TA.5", "TA.3V3a" if permit else "TA.GND1", OUTPUT, name="permit"))
    return out
