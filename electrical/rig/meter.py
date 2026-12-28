# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads tests.yaml and works out what the meter shows in every row.

    python -m electrical.rig.meter              every row with its value
    python -m electrical.rig.meter K1.13 K1.14  resistance between two points, everything switched off
"""

from __future__ import annotations

import sys
from dataclasses import dataclass
from functools import lru_cache

import yaml

from electrical.netlist import WiringError, split
from electrical.rig import solve
from electrical.rig.machine import Failure, Machine
from electrical.rig.net import HERE, Rig, load_rig


PUSH = 3.0, 2000.0                  # V and ohm of a meter that is set to diode test: about 1 mA (usual)
TWO_DIODES = 1.1                    # V that D1 drops at 1 mA. Two of its four diodes stand in a row (typical)


@dataclass(frozen=True)
class Reading:
    row: dict
    start: str
    end: str
    unit: str                       # ohm or volt
    value: float

    @property
    def good(self) -> bool:
        low, high = self.row[self.unit]
        return low <= round(self.value, 6) and (high is None or self.value <= high)


@lru_cache
def tests() -> dict:
    return yaml.safe_load((HERE / "tests.yaml").read_text())


def many(x: str | list[str]) -> list[str]:
    return x if isinstance(x, list) else [x]


def pairs(row: dict) -> list[tuple[str, str]]:
    """The points of a row, probe by probe."""
    if "pairs" in row:
        return [tuple(p) for p in row["pairs"]]
    return [(a, b) for a in many(row["from"]) for b in many(row["to"])]


def exists(w: Rig, end: str) -> None:
    device, terminal = split(end)
    if device not in w.devices or terminal not in w.terminals(device):
        raise WiringError(f"tests.yaml: {end} does not exist")


def cold(w: Rig, failure: Failure = Failure()) -> list[Reading]:
    """Every row of the tests without power that can be worked out, also with something broken."""
    states: dict[tuple, list[tuple[dict, str, str]]] = {}
    for block in tests()["cold"]:
        for row in block["rows"]:
            if not row.get("by_hand"):
                key = tuple(tuple(row.get(k, ())) for k in ("pressed", "without", "pulled"))
                for a, b in pairs(row):
                    exists(w, a)
                    exists(w, b)
                    states.setdefault(key, []).append((row, a, b))
    out = []
    for (pressed, without, pulled), some in states.items():
        moved = {*pressed, *failure.held}
        closed = [(c.a, c.b) for c in w.contacts() if (c.a, c.b) in failure.closed
                  or ((c.by in moved and c.by not in failure.dead) != c.rest and (c.a, c.b) not in failure.opened)]
        gone, ohms = {*pulled, *failure.blown}, dict(failure.ohms)
        parts = [solve.Part(p.kind, p.a, p.b, ohms.get(p.name, p.ohm), name=p.name) for p in solve.passive(w)
                 if p.name not in gone] + [p for p in failure.parts if p.kind == "resistor"]
        joined = {*without, *failure.cut}, failure.shorts, False, False         # no motor, no Teensy
        ohmic = [one for one in some if "ohm" in one[0]]
        values = solve.Network(w, closed, parts, *joined).ohms([(a, b) for _, a, b in ohmic])
        out += [Reading(row, a, b, "ohm", value) for (row, a, b), value in zip(ohmic, values)]
        for row, a, b in some:
            if "volt" in row:                           # the diode test: the meter pushes a little current from a to b
                net = solve.Network(w, closed, [
                    *parts, solve.Part("source", a, b, PUSH[1], PUSH[0]),
                    solve.Part("diode", "D1.-", "D1.+", ohms.get("D1", 0.02), TWO_DIODES)], *joined)
                net.solve()
                out.append(Reading(row, a, b, "volt", net.volt(a, b)))
    order = [row["id"] for block in tests()["cold"] for row in block["rows"]]
    return sorted(out, key=lambda r: order.index(r.row["id"]))


# The words for what is done, in tests.yaml and mistakes.yaml
ACTS = {"permit": Machine.select, "START": Machine.start, "START held": lambda m: m.press("S2"),
        "OUTPUT on": lambda m: m.switch(True), "OUTPUT off": lambda m: m.switch(False), "S0": lambda m: m.press("S0"),
        "S0 back": lambda m: m.release("S0"), "arm": Machine.arm, "60 V": lambda m: m.breaks(Failure(supply=60.0)),
        "USB out": lambda m: m.breaks(Failure(off=("USB",))), "24 V out": lambda m: m.breaks(Failure(off=("PS2",))),
        "computer frozen": lambda m: m.breaks(Failure(off=("computer",))),
        "strip off": lambda m: m.breaks(Failure(off=("PS1", "PS2"))), "strip on": lambda m: m.breaks(Failure()),
        "board starts": lambda m: m.breaks(m.failure.without((*m.failure.off, "USB"))).breaks(m.failure)}


def live(w: Rig, failure: Failure = Failure()) -> list[Reading]:
    """Every row of the tests with power that can be worked out."""
    out = []
    for block in tests()["live"]:
        for row in block["rows"]:
            if row.get("by_hand"):
                continue
            m = Machine(failure, w, block.get("board", True), block.get("motor", False))
            for act in row.get("acts", ()):
                ACTS[act](m)
            for one in row.get("pressed", ()):
                m.press(one)
            for a, b in pairs(row):
                exists(w, a)
                exists(w, b)
                if "ohm" in row:
                    out.append(Reading(row, a, b, "ohm", m.net.ohms([(a, b)])[0]))
                else:
                    out.append(Reading(row, a, b, "volt", m.net.volt(a, b)))
    return out


def main() -> int:
    w = load_rig()
    if len(sys.argv) == 3:
        closed = [(c.a, c.b) for c in w.contacts() if c.rest]
        ohm, = solve.Network(w, closed, solve.passive(w), plugs=False, teensy=False).ohms([(sys.argv[1], sys.argv[2])])
        print("OL, no connection" if ohm >= solve.INFINITE else f"{ohm:.4g} ohm")
        return 0
    bad = 0
    for r in cold(w) + live(w):
        bad += not r.good
        print(f"{r.row['id']:4} {r.start:9} {r.end:9} {r.value:12.4g} {r.unit}  "
              f"{'' if r.good else f'NOT in {r.row[r.unit]}'}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
