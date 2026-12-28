# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The circuits of controller and supervisor as pictures: the same sheets that KiCad shows, for readers without KiCad.

electrical/pcb/drawing.py lays the sheets out. This module draws them, and follows every wire to see whether each pin
reaches the net that boards.yaml gives it.
"""

from __future__ import annotations

from collections import defaultdict

from electrical.boards import Board
from electrical.pcb.drawing import TITLE, Placed, Sheet, sheets
from electrical.pictures.svg import FAINT, INK, SOFT, Svg

SCALE = 4.0                         # px for each mm of the sheet
MARGIN = 6.0                        # mm around the frames
LETTERS = 1.35                      # size of a font for each mm that KiCad's letters are high
NET, WIRED, FILLED, REFERENCE = "#1d63c4", "#1f7a3d", "#fdf6dc", "#8a2b1d"
ANCHOR = {"left": "start", "right": "end", "middle": "middle"}
Point = tuple[float, float]


class BoardCircuit:
    """One of the two circuits. `s` holds the finished picture."""

    def __init__(self, board: Board, title: str):
        self.board, self.sheet = board, sheets()[board.number]
        x1, y1, x2, y2 = (f(frame[k] for frame in self.sheet.frames) for k, f in enumerate((min, min, max, max)))
        self.x0, self.y0 = x1 - MARGIN, y1 - MARGIN - 6
        self.s = Svg((x2 - self.x0 + MARGIN) * SCALE, (y2 - self.y0 + MARGIN) * SCALE, title)
        self.text((x1, y1 - 5), title, 3.2, INK, "left", True)
        self.draw(self.sheet)

    def at(self, p: Point) -> Point:
        return (p[0] - self.x0) * SCALE, (p[1] - self.y0) * SCALE

    def text(self, p: Point, text: str, size: float, color: str = INK, side: str = "left", bold: bool = False,
             angle: float = 0) -> None:
        self.s.text(*self.at(p), text, size * LETTERS * SCALE, color, ANCHOR[side], bold, angle)

    def draw(self, sheet: Sheet) -> None:
        for x1, y1, x2, y2 in sheet.frames:
            self.s.rect(*self.at((x1, y1)), (x2 - x1) * SCALE, (y2 - y1) * SCALE, "none", FAINT, 1.5, 6)
        for x, y, text, size, bold in sheet.texts:
            self.text((x, y), text, size * (1 if bold and size >= TITLE else 0.95), INK if bold else SOFT, "left", bold)
        for a, b in sheet.wires:
            self.s.line([self.at(a), self.at(b)], WIRED, 1.2)
        for points in sheet.lines:
            self.s.line([self.at(p) for p in points], WIRED, 1.4)
        for p in sheet.dots:
            self.s.circle(*self.at(p), 2.6, WIRED, None)
        for x, y in sheet.open_pins:
            for d in (1, -1):
                self.s.line([self.at((x - 0.7, y - 0.7 * d)), self.at((x + 0.7, y + 0.7 * d))], SOFT, 1.2)
        for p in sheet.parts:
            self.part(p)
        for net, (x, y), side in sheet.labels:
            if side in ("left", "right"):
                self.text((x + (0.2 if side == "right" else -0.2), y - 1.0), net, 1.27, NET,
                          {"right": "left", "left": "right"}[side])
            else:
                self.text((x - 1.0, y + (-0.2 if side == "up" else 0.2)), net, 1.27, NET,
                          "left" if side == "up" else "right", angle=-90)

    def part(self, p: Placed) -> None:
        u = p.shape
        for x1, y1, x2, y2 in u.boxes:
            (a, b), (c, d) = self.at(p.at((x1, y1))), self.at(p.at((x2, y2)))
            self.s.rect(min(a, c), min(b, d), abs(a - c), abs(b - d), FILLED, INK, 1.3)
        for line in u.lines:
            self.s.line([self.at(p.at(q)) for q in line], INK, 1.3)
        for area in u.areas:
            self.s.polygon([self.at(p.at(q)) for q in area], INK)
        for x, y, r in u.circles:
            self.s.circle(*self.at(p.at((x, y))), r * SCALE, "none", INK, 1.3)
        for x, y, text, size in u.texts:
            self.text(p.at((x, y)), text, size, INK, "middle")
        plain = len([q for v in p.symbol.units for q in v.pins]) <= 2
        for pin in u.pins:
            end, way = p.at((pin.x, pin.y)), p.way(pin)
            inner = end[0] - way[0] * pin.length, end[1] - way[1] * pin.length
            self.s.line([self.at(end), self.at(inner)], INK, 1.1)
            flat = way[0] != 0
            if pin.shown:
                x, y = inner[0] - way[0] * 0.7, inner[1] - way[1] * 0.7
                side = ("left" if way[0] < 0 else "right") if flat else ("left" if way[1] > 0 else "right")
                self.text((x, y), pin.shown, 1.27, INK, side, angle=0 if flat else -90)
            if not plain and not p.part.startswith("#"):
                x, y = (end[0] + inner[0]) / 2, (end[1] + inner[1]) / 2
                self.text((x, y - 0.8) if flat else (x - 0.8, y), pin.number, 1.0, SOFT, "middle",
                          angle=0 if flat else -90)
        if p.part.startswith("#"):
            return
        for n, (x, y, text, side) in enumerate(p.names()):
            self.text((x, y), text, 1.27, REFERENCE if n == 0 else SOFT, side, n == 0)

    def problems(self) -> list[str]:
        """Follows the wires: every pin has to end at the name of its own net."""
        group: dict[Point, Point] = {}

        def root(p: Point) -> Point:
            while group.setdefault(p, p) != p:
                p = group[p]
            return p
        key = lambda p: (round(p[0], 2), round(p[1], 2))                                                   # noqa: E731
        wires = [(key(a), key(b)) for a, b in self.sheet.wires]
        for a, b in wires:
            group[root(a)] = root(b)
        within = lambda p, a, b: (min(a[0], b[0]) <= p[0] <= max(a[0], b[0])                               # noqa: E731
                                  and min(a[1], b[1]) <= p[1] <= max(a[1], b[1]))
        labels = [(net, key(p)) for net, p, _ in self.sheet.labels]
        for p in [key(p) for p in self.sheet.dots] + [p for _, p in labels]:
            for a, b in wires:
                if within(p, a, b):
                    group[root(p)] = root(a)
        names: dict[Point, set[str]] = defaultdict(set)
        for net, p in labels:
            names[root(p)].add(net)
        out = [f"{' and '.join(sorted(some))} are joined" for some in names.values() if len(some) > 1]
        wanted = self.board.pads()
        for p in self.sheet.parts:
            for pin in p.shape.pins if not p.part.startswith("#") else ():
                found = names.get(root(key(p.at((pin.x, pin.y)))), set())
                net = wanted.get(f"{p.part}.{pin.number}")
                if found != ({net} if net else set()):
                    drawn = sorted(found) or "nothing"
                    out.append(f"{p.part}.{pin.number} ({pin.name}) is drawn at {drawn}, not at {net}")
        return out


def controller_circuit(board: Board, title: str) -> BoardCircuit:
    return BoardCircuit(board, title)


def supervisor_circuit(board: Board, title: str) -> BoardCircuit:
    return BoardCircuit(board, title)
