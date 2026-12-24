"""The two soldered boards. Checks boards.yaml and writes the supervisor board's netlist for the simulations.

    python -m electrical.boards         check both boards and print what connects to what

The circuit diagram (`nets`) and the hole of every pin stand in boards.yaml apart from each other. Here the holes are
turned back into nets, and both must agree. So a wire in the wrong column is found before anybody solders it.
"""

from __future__ import annotations

import re
import sys
from collections import defaultdict
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import yaml

SOURCE = Path(__file__).with_name("boards.yaml")
TOP, BOTTOM = "abcde", "fghij"
ROW_Y = {row: i for i, row in enumerate(TOP)} | {row: i + 7 for i, row in enumerate(BOTTOM)}    # in steps of 2.54 mm
RAIL_Y = {"T+": -3, "T-": -2, "B-": 13, "B+": 14}

# Teensy 4.1 with the USB plug at the left, seen from above (maker's pin card).
TEENSY_TOP = ("VIN GND2 3V3a 23 22 21 20 19 18 17 16 15 14 13 GND3 41 40 39 38 37 36 35 34 33").split()
TEENSY_BOTTOM = ("GND1 0 1 2 3 4 5 6 7 8 9 10 11 12 3V3b 24 25 26 27 28 29 30 31 32").split()

# Pins that may stay open, with the reason.
OPEN = {"U101": "Teensy pins that bench and leg do not use",
        "U104": "driver channels 2, 4, 6 and 8 and the diode pin: the lamps are LEDs and the fan input is a signal",
        "U201": "output 4: never used"}


class BoardError(ValueError):
    pass


@dataclass(frozen=True)
class Hole:
    row: str                        # a to j, or T+ T- B+ B-
    column: int

    @property
    def strip(self) -> str:
        """The piece of copper this hole belongs to."""
        if self.row in RAIL_Y:
            return self.row
        return f"{'T' if self.row in TOP else 'B'}{self.column}"

    @property
    def xy(self) -> tuple[float, float]:
        return self.column, RAIL_Y[self.row] if self.row in RAIL_Y else ROW_Y[self.row]

    def __str__(self) -> str:
        return f"{self.row}{self.column}"


def hole(text: str, near: int | None = None) -> Hole:
    match = re.fullmatch(r"([a-j]|[TB][+-])(\d*)", str(text))
    if not match or not (match[2] or near):
        raise BoardError(f"{text}: not a hole")
    return Hole(match[1], int(match[2] or near))


def pin_holes(part: dict) -> dict[str, Hole]:
    """Where each pin of a part goes."""
    kind, pins = part["kind"], part["pins"]
    first = hole(pins[0], hole(pins[1]).column if len(pins) > 1 and len(str(pins[0])) == 2 and str(pins[0])[0] in "TB"
                 else None)
    if kind == "teensy":
        top = {name: Hole("c", first.column + i) for i, name in enumerate(TEENSY_TOP)}
        return top | {name: Hole("g", first.column + i) for i, name in enumerate(TEENSY_BOTTOM)}
    if kind.startswith("dip"):
        count = int(kind[3:])
        half = count // 2
        lower = {str(i + 1): Hole("f", first.column + i) for i in range(half)}
        return lower | {str(count - i): Hole("e", first.column + i) for i in range(half)}
    if kind == "to92":
        return {name: hole(p) for name, p in zip(("REF", "A", "K"), pins)}
    return {"1": first, "2": hole(pins[1], first.column)}


# Half the width of a body across its two leads, and the length of the body, in steps of 2.54 mm.
BODY = {"resistor": (0.45, 2.5), "resistor1w": (0.75, 4.0), "resistor2w": (1.0, 6.0), "diode": (0.4, 1.7),
        "diode1a": (0.55, 2.1),
        "ceramic": (0.5, 1.8)}
ROUND = {"C201": 2.0, "C202": 2.0, "C203": 2.0}         # radius of the electrolytic capacitors, 10 mm across


def body(part: dict) -> tuple[float, float, float, float]:
    """The rectangle a part covers: x0, y0, x1, y1."""
    holes = list(pin_holes(part).values())
    xs, ys = [h.xy[0] for h in holes], [h.xy[1] for h in holes]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    x_first, y_first = holes[0].xy
    if part["kind"] == "electrolytic":
        r = ROUND[part["id"]]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        return cx - r, cy - r, cx + r, cy + r
    if part.get("stand"):
        return x_first - 0.5, y_first - 0.5, x_first + 0.5, y_first + 0.5
    if part["kind"] in BODY:
        half, length = BODY[part["kind"]]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        span = min(length, max(x1 - x0, y1 - y0)) / 2
        if x1 - x0 >= y1 - y0:
            return cx - span, cy - half, cx + span, cy + half
        return cx - half, cy - span, cx + half, cy + span
    if part["kind"] == "to92":
        return x0 - 0.4, y0 - 0.6, x1 + 0.4, y0 + 0.9
    return x0 - 0.45, y0 - 0.1, x1 + 0.45, y1 + 0.1


class Board:
    def __init__(self, number: str, data: dict):
        self.number, self.data = number, data
        self.parts = data["parts"]
        self.wires = [tuple(self._wire(w)) for w in data["wires"]]
        self.leads = {str(name): hole(at) for name, at in data["leads"].items()}
        self.pins = {f"{p['id']}.{name}": h for p in self.parts for name, h in pin_holes(p).items()}
        self.pins |= {f"lead.{name}": h for name, h in self.leads.items()}

    @staticmethod
    def _wire(ends: list) -> tuple[Hole, Hole]:
        columns = [re.sub(r"\D", "", str(e)) for e in ends]
        return tuple(hole(e, int(columns[1 - i]) if columns[1 - i] else None) for i, e in enumerate(ends))

    def strips(self) -> dict[str, str]:
        """Which strips the wires join: strip -> name of its group."""
        parent: dict[str, str] = {}

        def find(s: str) -> str:
            parent.setdefault(s, s)
            while parent[s] != s:
                s = parent[s]
            return s
        for h in self.pins.values():
            find(h.strip)
        for a, b in self.wires:
            parent[find(a.strip)] = find(b.strip)
        return {s: find(s) for s in parent}

    def problems(self) -> list[str]:
        out = []
        group = self.strips()
        real = defaultdict(set)
        for pin, h in self.pins.items():
            real[group[h.strip]].add(pin)
        wanted = {name: set(pins) for name, pins in self.data["nets"].items()}
        known = set().union(*wanted.values())
        for pin in sorted(known - set(self.pins)):
            out.append(f"{pin} stands in a net but not on the board")
        for name, pins in wanted.items():
            groups = {group[self.pins[p].strip] for p in pins if p in self.pins}
            if len(groups) > 1:
                parts = [sorted(real[g] & pins) for g in groups]
                out.append(f"net {name} falls apart: {parts}")
            extra = set().union(*(real[g] for g in groups)) - pins
            if extra:
                out.append(f"net {name} also touches {sorted(extra)}")
        for pin in sorted(set(self.pins) - known):
            if pin.split(".")[0] not in OPEN:
                out.append(f"{pin} is in no net")

        used = defaultdict(list)
        for what, h in [*self.pins.items(), *((f"wire {a}-{b}", end) for a, b in self.wires for end in (a, b))]:
            if h.row not in RAIL_Y:
                used[h].append(what)
            if not 1 <= h.column <= self.data["columns"]:
                out.append(f"{what}: column {h.column} is off the board")
        for h, whats in used.items():
            if len(whats) > 1:
                out.append(f"hole {h} is used twice: {whats}")
        boxes = [(p, body(p)) for p in self.parts]
        for i, (p, a) in enumerate(boxes):
            for q, b in boxes[i + 1:]:
                if min(a[2], b[2]) - max(a[0], b[0]) > 0.01 and min(a[3], b[3]) - max(a[1], b[1]) > 0.01:
                    out.append(f"{p['id']} and {q['id']} touch")
            own = {str(h) for h in pin_holes(p).values()}
            for h, whats in used.items():
                x, y = h.xy
                if str(h) not in own and a[0] + 0.05 < x < a[2] - 0.05 and a[1] + 0.05 < y < a[3] - 0.05:
                    out.append(f"hole {h} ({whats[0]}) lies under {p['id']}")
        return out


@lru_cache
def load_boards() -> dict[str, Board]:
    return {number: Board(number, data) for number, data in yaml.safe_load(SOURCE.read_text()).items()}


# --- netlist for ngspice ---------------------------------------------------------------------------------------------

UNITS = {"k": 1e3, "n": 1e-9, "u": 1e-6}


def value(text: str) -> float:
    match = re.fullmatch(r"([\d.]+)([knu]?)", str(text))
    if not match:
        raise BoardError(f"{text}: not a value")
    return float(match[1]) * UNITS.get(match[2], 1.0)


def spice(board: Board, tolerance: dict[str, float] | None = None) -> str:
    """The board as a subcircuit. Its pins are the leads, in the order of boards.yaml. `tolerance` scales parts."""
    tolerance = tolerance or {}
    net = {pin: name for name, pins in board.data["nets"].items() for pin in pins}
    node = {name: "0" if name == "0V" else "n_" + re.sub(r"\W", "", name.replace("+", "p").replace("-", "m"))
            for name in board.data["nets"]}
    at = lambda pin: node[net[pin]] if pin in net else "nc_" + pin.replace(".", "_")      # noqa: E731
    leads = [name for name in board.leads if net[f"lead.{name}"] != "0V"]
    lines = [f"* {board.number}, written by electrical/boards.py from boards.yaml",
             f".subckt {board.number.replace('-', '_')} " + " ".join(node[net[f'lead.{n}']] for n in leads)]
    for part in board.parts:
        i, kind = part["id"], part["kind"]
        size = value(part["value"]) * tolerance.get(i, 1.0) if kind.startswith(("resistor", "ceramic",
                                                                                "electrolytic")) else 0
        if kind.startswith("resistor"):
            lines.append(f"{i} {at(i + '.1')} {at(i + '.2')} {size:g}")
        elif kind == "ceramic":
            lines.append(f"{i} {at(i + '.1')} {at(i + '.2')} {size:g}")
        elif kind == "electrolytic":            # with its series resistance
            lines += [f"{i} {at(i + '.1')} {i}_s {size:g}", f"R{i} {i}_s {at(i + '.2')} 0.3"]
        elif kind.startswith("diode"):
            lines.append(f"{i} {at(i + '.1')} {at(i + '.2')} D{part['value']}")
        elif part["value"] == "TL431B":
            lines.append(f"X{i} {at(i + '.K')} {at(i + '.A')} TL431")
        else:
            pins = " ".join(at(f"{i}.{n + 1}") for n in range(int(kind[3:])))
            lines.append(f"X{i} {pins} {part['value']}")
    return "\n".join([*lines, ".ends", ""])


def main() -> int:
    bad = 0
    for number, board in load_boards().items():
        problems = board.problems()
        bad += len(problems)
        print(f"{number} {board.data['name']}: {len(board.parts)} parts, {len(board.wires)} wires, "
              f"{len(board.leads)} leads, {len(board.data['nets'])} nets, {len(problems)} problems")
        for p in problems:
            print("  " + p)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
