# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The symbols of the schematic. One symbol per type of part, so that a symbol knows its footprint and its part number.

All places are in mm, y down, seen from the middle of the symbol. Pins end on a grid of 1.27 mm.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field
from functools import lru_cache

from electrical.boards import load_boards, types

Point = tuple[float, float]
STEP = 2.54
LEFT, RIGHT, UP, DOWN = (-1, 0), (1, 0), (0, -1), (0, 1)

# What KiCad's check of the schematic has to know about the pins of chips. Every other pin is "passive".
KINDS = {
    "AMS1117-3.3": {"IN": "power_in", "OUT": "power_out", "GND": "power_in"},
    "TLE4250-2G": {"I": "power_in", "Q": "power_out", "GND1": "power_in", "GND2": "power_in", "ADJ": "input"},
    "LM339": {"3": "power_in", "12": "power_in", **dict.fromkeys(("4", "5", "6", "7", "8", "9", "10", "11"), "input"),
              **dict.fromkeys(("1", "2", "13", "14"), "open_collector")},
    "L293DD": {"VS": "power_in", "VSS": "power_in", **{f"GND{n}": "power_in" for n in range(1, 9)},
               **dict.fromkeys(("EN12", "EN34", "IN1", "IN2", "IN3", "IN4"), "input"),
               **{f"OUT{n}": "output" for n in range(1, 5)}},
    "TCAN1042HV": {"VCC": "power_in", "VIO": "power_in", "GND": "power_in", "TXD": "input", "RXD": "output",
                   "STB": "input", "CANH": "bidirectional", "CANL": "bidirectional"},
    "74AHCT125": {"VCC": "power_in", "GND": "power_in",
                  **{f"{n}{k}": "input" for n in range(1, 5) for k in ("OE", "A")},
                  **{f"{n}Y": "tri_state" for n in range(1, 5)}},
    "2N7002": {"G": "input"}, "AO3401A": {"G": "input"}, "SI2319A": {"G": "input"}, "NCV8402A": {"G": "input"},
}


@dataclass(frozen=True)
class Pin:
    name: str                       # as boards.yaml calls it
    number: str                     # the pad
    x: float
    y: float
    way: Point                      # points away from the part
    length: float = STEP
    shown: str = ""                 # printed inside the part
    kind: str = "passive"


@dataclass
class Unit:
    """What stands in one place on the sheet. Most symbols have one unit, a chip with four gates has five."""
    pins: list[Pin]
    lines: list[list[Point]] = field(default_factory=list)
    areas: list[list[Point]] = field(default_factory=list)          # filled
    circles: list[tuple[float, float, float]] = field(default_factory=list)
    boxes: list[tuple[float, float, float, float]] = field(default_factory=list)
    texts: list[tuple[float, float, str, float]] = field(default_factory=list)
    names: tuple[Point, Point] = ((0, 0), (0, 0))                   # where name and value stand
    centered: bool = False                                          # name and value: above and below, or to the right
    side: str = "middle"                                            # of a box: "left" puts its name at the left corner

    @property
    def body(self) -> tuple[float, float, float, float]:
        """The space that wires stay out of."""
        points = [p for line in self.lines + self.areas for p in line]
        points += [(x + k * r, y + k * r) for x, y, r in self.circles for k in (-1, 1)]
        points += [p for x1, y1, x2, y2 in self.boxes for p in ((x1, y1), (x2, y2))]
        xs, ys = [p[0] for p in points], [p[1] for p in points]
        return min(xs), min(ys), max(xs), max(ys)

    @property
    def anchor(self) -> Point:
        """The first pin: drawing.yaml names its place."""
        return self.pins[0].x, self.pins[0].y


def pair(first: str, second: str, pads: dict[str, str], **shapes) -> Unit:
    """A part with two pins, lying: the first one left."""
    return Unit([Pin(first, pads[first], -3.81, 0, LEFT, 1.27), Pin(second, pads[second], 3.81, 0, RIGHT, 1.27)],
                names=((0, -2.6), (0, 2.6)), centered=True, **shapes)


def diode(pads: dict[str, str], bar: list[Point], *more: list[Point], areas: list[list[Point]] = ()) -> Unit:
    return pair("A", "K", pads, lines=[[(-1.27, -1.27), (-1.27, 1.27), (1.27, 0), (-1.27, -1.27)], bar, *more,
                                       [(-2.54, 0), (-1.27, 0)], [(1.27, 0), (2.54, 0)]], areas=list(areas))


def three(side: str, top: str, bottom: str, pads: dict[str, str], kinds: dict[str, str], **shapes) -> Unit:
    """A part with a control pin on the left and its two others above and below."""
    pins = [Pin(side, pads[side], -5.08, 0, LEFT, 2.54, kind=kinds.get(side, "passive")),
            Pin(top, pads[top], 2.54, -5.08, UP, 2.54), Pin(bottom, pads[bottom], 2.54, 5.08, DOWN, 2.54)]
    return Unit(pins, names=((4.2, -1.3), (4.2, 1.3)), **shapes)


def arrow(tip: Point, way: Point, size: float = 1.0) -> list[Point]:
    (x, y), (u, v) = tip, way
    return [(x, y), (x - u * size - v * size / 2, y - v * size + u * size / 2),
            (x - u * size + v * size / 2, y - v * size - u * size / 2), (x, y)]


def box(left: list[Pin | None], right: list[Pin | None], top: list[Pin], bottom: list[Pin], half: float,
        value_inside: bool = False, shift: int = 0) -> Unit:
    """A chip or plug: a box with pins on its sides, 2.54 mm apart. `half` is half its width. None leaves a gap. The
    pins above and below stand at the right end, so that the name has room at the left. `shift` moves the upper ones
    left."""
    high = max(len(left), len(right), 1) - 1
    y0 = -((high + 1) // 2) * STEP
    y1, y2 = y0 - STEP, y0 + (high + 1) * STEP
    pins = []
    for row, x, way in ((left, -half - STEP, LEFT), (right, half + STEP, RIGHT)):
        for n, p in enumerate(row):
            if p:
                pins.append(Pin(p.name, p.number, x, y0 + n * STEP, way, STEP, p.shown, p.kind))
    for row, y, way, gap in ((top, y1 - STEP, UP, 3 * STEP), (bottom, y2 + STEP, DOWN, STEP)):
        end = half - half % STEP - STEP - (shift * STEP if way == UP else 0)
        for n, p in enumerate(row):
            pins.append(Pin(p.name, p.number, end - (len(row) - 1 - n) * gap, y, way, STEP, p.shown, p.kind))
    return Unit(pins, boxes=[(-half, y1, half, y2)],
                names=((-half, y1 - 1.2), (0, 0) if value_inside else (-half, y2 + 1.3) if top or not bottom
                                                              else (-half + 6.4, y1 - 1.2)),
                centered=True, side="middle" if value_inside else "left")


def comparator(plus: str, minus: str, out: str) -> Unit:
    k = KINDS["LM339"]
    return Unit([Pin(plus, plus, -7.62, -2.54, LEFT, 2.54, kind=k[plus]),
                 Pin(minus, minus, -7.62, 2.54, LEFT, 2.54, kind=k[minus]),
                 Pin(out, out, 7.62, 0, RIGHT, 2.54, kind=k[out])],
                lines=[[(-5.08, -5.08), (-5.08, 5.08), (5.08, 0), (-5.08, -5.08)], [(-4.4, -2.54), (-3.2, -2.54)],
                       [(-3.8, -3.14), (-3.8, -1.94)], [(-4.4, 2.54), (-3.2, 2.54)]],
                names=((0.6, -4.6), (0.6, 4.6)))


def buffer(n: int, pads: dict[str, str]) -> Unit:
    k = KINDS["74AHCT125"]
    return Unit([Pin(f"{n}A", pads[f"{n}A"], -6.35, 0, LEFT, 2.54, kind=k[f"{n}A"]),
                 Pin(f"{n}Y", pads[f"{n}Y"], 6.35, 0, RIGHT, 2.54, kind=k[f"{n}Y"]),
                 Pin(f"{n}OE", pads[f"{n}OE"], 0, 5.08, DOWN, 1.8, kind=k[f"{n}OE"])],
                lines=[[(-3.81, -3.81), (-3.81, 3.81), (3.81, 0), (-3.81, -3.81)]], circles=[(0, 2.6, 0.68)],
                names=((0.8, -3.6), (3.4, 3.0)))


def supply(vcc: str, gnd: str, kinds: dict[str, str], pads: dict[str, str]) -> Unit:
    return Unit([Pin(vcc, pads[vcc], 0, -5.08, UP, 2.54, kind=kinds[vcc]),
                 Pin(gnd, pads[gnd], 0, 5.08, DOWN, 2.54, kind=kinds[gnd])],
                boxes=[(-1.9, -2.54, 1.9, 2.54)], names=((2.7, -1.3), (2.7, 1.3)))


MOS = [[(-2.54, 0), (-0.6, 0)], [(-0.6, -2.0), (-0.6, 2.0)], [(0.1, -2.4), (0.1, -1.2)], [(0.1, -0.6), (0.1, 0.6)],
       [(0.1, 1.2), (0.1, 2.4)], [(0.1, -1.8), (2.54, -1.8), (2.54, -2.54)], [(0.1, 1.8), (2.54, 1.8), (2.54, 2.54)]]
BJT = [[(-2.54, 0), (-0.4, 0)], [(-0.4, -2.0), (-0.4, 2.0)], [(-0.4, -0.8), (2.54, -2.54)], [(-0.4, 0.8), (2.54, 2.54)]]


def units(kind: str) -> list[Unit]:
    """The symbol of a type of part."""
    t = types()[kind]
    pads, what, k = t["pads"], t["symbol"], KINDS.get(kind, {})
    if what == "R":
        return [pair("1", "2", pads, boxes=[(-2.54, -1.016, 2.54, 1.016)])]
    if what == "PTC":
        return [pair("1", "2", pads, boxes=[(-2.54, -1.016, 2.54, 1.016)],
                     lines=[[(-3.0, 1.9), (-2.0, 1.9), (2.4, -1.9)]])]
    if what == "C":
        return [pair("1", "2", pads,
                     lines=[[(-0.5, -2.0), (-0.5, 2.0)], [(0.5, -2.0), (0.5, 2.0)], [(-2.54, 0), (-0.5, 0)],
                                            [(0.5, 0), (2.54, 0)]])]
    if what == "CP":
        return [pair("+", "-", pads,
                     lines=[[(-2.54, 0), (-1.0, 0)], [(0.6, 0), (2.54, 0)], [(-2.3, -1.6), (-1.3, -1.6)],
                                            [(-1.8, -2.1), (-1.8, -1.1)]],
                     boxes=[(-1.0, -2.0, -0.4, 2.0)],
                     areas=[[(0.1, -2.0), (0.6, -2.0), (0.6, 2.0), (0.1, 2.0), (0.1, -2.0)]])]
    if what == "D":
        return [diode(pads, [(1.27, -1.27), (1.27, 1.27)])]
    if what == "Schottky":
        return [diode(pads, [(0.67, -0.8), (0.67, -1.27), (1.27, -1.27), (1.27, 1.27), (1.87, 1.27), (1.87, 0.8)])]
    if what == "Zener":
        return [diode(pads, [(0.77, -1.67), (1.27, -1.27), (1.27, 1.27), (1.77, 1.67)])]
    if what == "TVS":
        return [pair("1", "2", pads, lines=[
            [(-2.4, -1.27), (-2.4, 1.27), (0, 0), (-2.4, -1.27)], [(2.4, -1.27), (2.4, 1.27), (0, 0), (2.4, -1.27)],
            [(-0.6, -1.67), (0, -1.27), (0, 1.27), (0.6, 1.67)], [(-2.54, 0), (-2.4, 0)], [(2.4, 0), (2.54, 0)]])]
    if what == "LED":
        return [diode(pads, [(1.27, -1.27), (1.27, 1.27)], [(-0.2, -1.6), (0.9, -2.7)], [(0.9, -1.6), (2.0, -2.7)],
                      areas=[arrow((0.9, -2.7), (0.707, -0.707), 0.7), arrow((2.0, -2.7), (0.707, -0.707), 0.7)])]
    if what == "BAV99":
        return [three("COM", "K", "A", pads, k, lines=[
            [(-2.54, 0), (2.54, 0)], [(2.54, -2.54), (2.54, 2.54)],
            [(1.54, -0.7), (3.54, -0.7), (2.54, -1.9), (1.54, -0.7)],
            [(1.54, -1.9), (3.54, -1.9)], [(1.54, 1.9), (3.54, 1.9), (2.54, 0.7), (1.54, 1.9)],
            [(1.54, 0.7), (3.54, 0.7)]])]
    if what == "NMOS":
        return [three("G", "D", "S", pads, k, lines=[*MOS, [(0.1, 0), (2.54, 0), (2.54, 1.8)]],
                      areas=[arrow((0.2, 0), LEFT)])]
    if what == "PMOS":
        return [three("G", "S", "D", pads, k, lines=[*MOS, [(0.1, 0), (2.54, 0), (2.54, -1.8)]],
                      areas=[arrow((1.5, 0), RIGHT)])]
    if what == "NPN":
        return [three("B", "C", "E", pads, k, lines=BJT, areas=[arrow((2.3, 2.4), (0.86, 0.51))])]
    if what == "PNP":
        return [three("B", "E", "C", pads, k, lines=BJT, areas=[arrow((-0.2, -0.9), (-0.86, 0.51))])]
    if what == "SCR":
        return [three("G", "A", "K", pads, k,
                      lines=[[(2.54, -2.54), (2.54, 2.54)], [(1.27, -1.27), (3.81, -1.27), (2.54, 1.0), (1.27, -1.27)],
                                                     [(1.27, 1.0), (3.81, 1.0)], [(-2.54, 0), (0.4, 0), (2.0, 1.0)]])]
    if what == "Reference":
        return [three("REF", "K", "A", pads, k,
                      lines=[[(2.54, -2.54), (2.54, 2.54)], [(1.27, 1.1), (3.81, 1.1), (2.54, -1.1), (1.27, 1.1)],
                                                       [(0.9, -0.7), (1.27, -1.1), (3.81, -1.1), (4.18, -1.5)],
                             [(-2.54, 0), (1.9, 0)]])]
    if what == "Opto":
        return [Unit([Pin("1", pads["1"], -7.62, -2.54, LEFT), Pin("2", pads["2"], -7.62, 2.54, LEFT),
                      Pin("4", pads["4"], 7.62, -2.54, RIGHT), Pin("3", pads["3"], 7.62, 2.54, RIGHT)],
                     boxes=[(-5.08, -5.08, 5.08, 5.08)],
                     lines=[[(-5.08, -2.54), (-3.2, -2.54), (-3.2, 2.54), (-5.08, 2.54)],
                            [(-4.2, -0.9), (-2.2, -0.9), (-3.2, 0.9), (-4.2, -0.9)],
                            [(-4.2, 0.9), (-2.2, 0.9)], [(-1.5, -0.6), (0.3, -0.6)], [(-1.5, 0.6), (0.3, 0.6)],
                            [(1.8, -1.6), (1.8, 1.6)], [(1.8, -0.7), (3.4, -2.54), (5.08, -2.54)],
                            [(1.8, 0.7), (3.4, 2.54), (5.08, 2.54)]],
                     areas=[arrow((0.7, -0.6), RIGHT, 0.8), arrow((0.7, 0.6), RIGHT, 0.8),
                            arrow((3.2, 2.32), (0.66, 0.75), 0.8)],
                     names=((0, -6.7), (0, 6.7)), centered=True)]
    if what == "DIP3":
        rows = [(-2.54, "1", "6"), (0.0, "2", "5"), (2.54, "3", "4")]
        return [Unit([p for y, a, b in rows
                      for p in (Pin(a, pads[a], -7.62, y, LEFT), Pin(b, pads[b], 7.62, y, RIGHT))],
                     boxes=[(-5.08, -5.08, 5.08, 5.08)], circles=[(x, y, 0.4) for y, *_ in rows for x in (-2.4, 2.4)],
                     lines=[line for y, *_ in rows for line in ([(-5.08, y), (-2.8, y)], [(2.8, y), (5.08, y)],
                                                                [(-2.0, y - 0.2), (2.0, y - 1.6)])],
                     names=((0, -6.7), (0, 6.7)), centered=True)]
    if what == "LM339":
        return [comparator("5", "4", "2"), comparator("7", "6", "1"), comparator("9", "8", "14"),
                comparator("11", "10", "13"), supply("3", "12", KINDS["LM339"], pads)]
    if what == "AHCT125":
        return [*(buffer(n, pads) for n in range(1, 5)), supply("VCC", "GND", k, pads)]
    if what == "L293DD":
        def row(*names: str | None) -> list[Pin | None]:
            return [n and Pin(n, pads[n], 0, 0, LEFT, shown=n, kind=k[n]) for n in names]
        return [box(row("IN1", "EN12", "IN2", None, "IN3", "EN34", "IN4", None, None),
                    row("OUT1", None, "OUT2", None, "OUT3", None, "OUT4"),
                    row("VSS", "VS"), row(*(f"GND{n}" for n in range(1, 9))), 15.24, value_inside=True, shift=3)]
    if what == "chip":
        left, right, top, bottom = ([Pin(n, pads[n], 0, 0, LEFT, shown=n, kind=k.get(n, "passive"))
                                     for n in t.get(side, ())]
                                    for side in ("left", "right", "top", "bottom"))
        return [box([*([None] if top else []), *left, None, *([] if len(left) > 2 else [None])],
                    [*([None] if top else []), *right], top, bottom, 10.16)]
    if what == "conn":
        return [box([], [Pin(n, p, 0, 0, RIGHT, shown=n) for n, p in pads.items()], [], [], 2.54)]
    raise ValueError(f"{kind}: no symbol {what}")


def plug(poles: list[str]) -> Unit:
    """A plug or socket strip whose pins carry names."""
    half = 3.81 if max(map(len, poles)) < 5 else 6.35
    return box([], [Pin(str(n), str(n), 0, 0, RIGHT, shown=name) for n, name in enumerate(poles, 1)], [], [], half)


TEST_POINT = Unit([Pin("1", "1", 0, 0, LEFT, 2.54)], circles=[(3.2, 0, 0.66)], names=((4.6, 0), (4.6, 0)))
FLAG = Unit([Pin("1", "1", 0, 0, DOWN, 0, kind="power_out")],
            lines=[[(0, 0), (0, -1.27), (-1.02, -1.9), (0, -2.54), (1.02, -1.9), (0, -1.27)]],
            names=((0, -3.6), (0, -3.6)), centered=True)


@dataclass(frozen=True)
class Symbol:
    """A symbol of the library: its name there, its units, and the type of part it stands for."""
    name: str
    units: tuple[Unit, ...]
    kind: str = ""


@lru_cache
def symbols() -> dict[str, Symbol]:
    """The symbol of every part, plug, socket strip and test point: J101 -> its symbol."""
    out: dict[str, Symbol] = {}
    of_kind: dict[str, Symbol] = {}
    for b in load_boards().values():
        for p in b.parts:
            if p["id"] in b.sockets:
                for j, row in b.sockets[p["id"]].items():
                    out[j] = Symbol(f"{j}_{p['type']}", (plug(row),), "SOCKET-24")
            else:
                kind = p["type"]
                if kind not in of_kind:
                    of_kind[kind] = Symbol(kind.replace(".", "_"), tuple(units(kind)), kind)
                out[p["id"]] = of_kind[kind]
        for j, p in b.plugs.items():
            out[j] = Symbol(f"{j}_{p['type'].replace('.', '_')}", (plug(list(p["poles"])),), p["type"])
        out |= {i: Symbol("TestPoint", (TEST_POINT,)) for i in b.test_points}
    return out


def library() -> Iterator[Symbol]:
    """Every symbol once, in the order of its name."""
    yield from {s.name: s for s in [*symbols().values(), Symbol("PWR_FLAG", (FLAG,))]}.values()
