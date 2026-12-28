# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What a multimeter shows between two points of the finished wiring. The tests of the guide get their values from here.

    python -m electrical.meter XD1.F XD0.F      resistance in the leg's box with everything switched off

Resistors, coils, contacts and wires count. Chips, lamps, empty capacitors, the clamp and the converter count as open:
where they matter, tests.yaml says so.
"""

from __future__ import annotations

import sys
from collections.abc import Iterable, Mapping, Sequence

from electrical.boards import load_boards, types, value
from electrical.calc import GAUGES
from electrical.netlist import Wiring, load_wiring

# Coils at 20 °C in ohm. K1, K2: 5.4 W at 24 V (maker). K3, K5: about 1 W at 12 and 24 V (maker, series 55)
COIL = {"K1": 107.0, "K2": 107.0, "K3": 140.0, "K5": 600.0}
TOUCH = 0.01                        # ohm, a terminal, a closed contact, a fuse
INFINITE = 20e6                     # ohm, from here on a multimeter shows "OL"
BOARDS = {"IO": "TR-E-101", "SUP": "TR-E-102"}


class Meter:
    """One state of the wiring: which relays are on, what is pressed, which wires, relays and fuses are taken out."""

    def __init__(self, w: Wiring, setup: str = "leg", on: Iterable[str] = (), pressed: Iterable[str] = (),
                 without: Iterable[int] = (), pulled: Iterable[str] = (), plugs: bool = False, clamp: bool = False):
        on, pressed, without, pulled = set(on), set(pressed), set(without), set(pulled)
        self.edges: list[tuple[str, str, float]] = []
        for x in w.of(setup):
            if x.id not in without:
                self.edges.append((x.start, x.end,
                                   TOUCH + w.length(x) / 1000 * (GAUGES[x.awg].resistance if x.awg in GAUGES else 0.2)))
        if plugs:
            self.edges += [(a, b, TOUCH) for a, b in w.mates(setup)]
        for d in w.devices_of(setup):
            for a, b, what in w.inside(d) if d not in pulled else ():
                works = d in on or d in pressed
                if what in ("link", "fuse") or (what in ("no", "quick", "slow") and works) \
                        or (what == "nc" and not works) or (what == "diode" and clamp):
                    self.edges.append((a, b, TOUCH))
                elif what == "coil":
                    self.edges.append((a, b, COIL[d]))
                elif what == "resistor":
                    self.edges.append((a, b, w.devices[d]["ohms"]))
        for device, number in BOARDS.items():
            board = load_boards()[number]
            net = {pin: f"{number}:{name}" for pin, name in board.pins.items()}
            self.edges += [(f"{device}.{pin[5:]}" if pin.startswith("lead.") else pin, name, TOUCH / 10)
                           for pin, name in net.items()]
            self.edges += [(i, f"{number}:{name}", TOUCH / 10) for i, name in board.test_points.items()]
            for p in board.parts:
                if p["kind"] in ("resistor", "ptc"):        # a fuse that resets itself is a resistor too
                    ohms = value(p["value"]) if p["kind"] == "resistor" else sum(types()[p["type"]]["ohms"]) / 2
                    self.edges.append((net[f"{p['id']}.1"], net[f"{p['id']}.2"], ohms))
                elif p["kind"] == "dip switch":             # 120 ohm switched on for CAN line 0
                    self.edges.append((net[f"{p['id']}.1"], net[f"{p['id']}.6"], TOUCH))
        # every point -> its neighbors and the conductance to each, in siemens
        self.near: dict[str, dict[str, float]] = {f"{d}.{t}": {} for d in w.devices_of(setup) for t in w.terminals(d)}
        for a, b, ohm in self.edges:
            for one, two in ((a, b), (b, a)):
                here = self.near.setdefault(one, {})
                if a != b:
                    here[two] = here.get(two, 0.0) + 1 / ohm

    def reduced(self, keep: Iterable[str]) -> dict[str, dict[str, float]]:
        """The network with every point removed that is not in `keep`.

        A point with the conductances g1, g2, g3 ... to its neighbors can be replaced by conductances
        gi · gj / (g1 + g2 + g3 ...) between each two of them. Nothing is subtracted, so 0.01 and 100,000 ohm may stand
        side by side.
        """
        keep = set(keep)
        near = {point: dict(others) for point, others in self.near.items()}
        for point in sorted(near.keys() - keep, key=lambda p: (len(self.near[p]), p)):          # simple ones first
            others = near.pop(point)
            total = sum(others.values())
            for one, g in others.items():
                del near[one][point]
                for two, h in others.items():
                    if one != two:
                        near[one][two] = near[one].get(two, 0.0) + g * h / total
        return near

    def ohms(self, pairs: Sequence[tuple[str, str]]) -> list[float]:
        """The resistance between the two points of each pair."""
        found = [self.reduced(pair)[pair[0]].get(pair[1], 0.0) for pair in pairs]
        return [1 / g if g > 1 / INFINITE else INFINITE for g in found]

    def volt(self, point: str, sources: Mapping[str, float]) -> float:
        """The voltage of a point while the points in `sources` are held at a voltage. A loose end shows zero."""
        if point in sources:
            return sources[point]
        near = self.reduced([point, *sources])[point]
        return sum(g * sources[other] for other, g in near.items()) / sum(near.values()) if near else 0.0


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    meter = Meter(load_wiring())
    unknown = [end for end in sys.argv[1:] if end not in meter.near]
    if unknown:
        print("not in the box:", ", ".join(unknown))
        return 2
    ohm, = meter.ohms([(sys.argv[1], sys.argv[2])])
    print("OL, no connection" if ohm >= INFINITE else f"{ohm:.4g} ohm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
