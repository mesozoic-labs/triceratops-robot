# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures of the printed circuit board: where each terminal, test point and lamp is, and which wire goes where.

    board_map(title)                        the whole board
    BoardPicture(board, title).parts()      one half of it
    BoardPicture(board, title).wires()      one half with the wires of wiring.yaml at its terminals and the test points
                                            of tests.yaml, for the builder of the box: without the names of small parts

The places come from electrical/pcb/layout.yaml, the cases of the parts from the board that KiCad opens.
"""

from __future__ import annotations

import math
import re
from functools import lru_cache

from electrical.boards import Board, load_boards, types
from electrical.netlist import Wiring, load_wiring
from electrical.pcb.footprints import on_board
from electrical.pcb.project import layout
from electrical.pcb.sexpr import every, get
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg, text_width
from robot.definition import ROOT

ORIGIN = (60.0, 45.0)               # corner of the board on the sheet of KiCad, as in electrical/pcb/board.py
HALF = {"TR-E-102": ("SUPERVISOR", "#eaf1fb"), "TR-E-101": ("CONTROLLER", "#eef6ea")}
DEVICE = {"TR-E-101": "IO", "TR-E-102": "SUP"}      # what wiring.yaml calls the halves
LAMP = {"green": "#1f9a48", "yellow": "#e6bd00", "red": "#d3222a"}
POINT, PLUG, SOCKET, PART = "#f3cf5b", "#5e9e6f", "#d9dde2", "#ffffff"
NAMES = {"J111": "", "J112": "", "J121": "IMU", "J122": "TOUCH", "J123": "LIGHT 1", "J124": "LIGHT 2",
         "J125": "J125 free pins", "J126": "J126 spare wires", "S101": "S101 120 Ω for CAN"}
Box = tuple[float, float, float, float]


def turn(x: float, y: float, degrees: float) -> tuple[float, float]:
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return x * c + y * s, y * c - x * s


@lru_cache
def cases() -> dict[str, Box]:
    """The space that every part takes on the board: x1, y1, x2, y2 in mm from the upper left corner."""
    out = {}
    for name, node in on_board().items():
        x, y, *a = (float(v) for v in every(node, "at")[0][1:])
        points = [turn(float(p[1]), float(p[2]), a[0] if a else 0) for shape in ("fp_line", "fp_rect", "fp_poly")
                  for one in every(node, shape) if get(one, "layer") == "F.CrtYd"
                  for p in every(one, "start") + every(one, "end") + every(one, "pts", "xy")]
        if points:
            xs, ys = [p[0] + x - ORIGIN[0] for p in points], [p[1] + y - ORIGIN[1] for p in points]
            out[name] = min(xs), min(ys), max(xs), max(ys)
    return out


class BoardPicture:
    """One half of the board, or both when `board` is None."""

    plain = False                                       # without the names of small parts and of free pins

    def __init__(self, board: Board | None, title: str, scale: float = 8.0):
        self.title, self.scale, self.plan = title, scale, layout()
        self.boards = [board] if board else [load_boards()[n] for n in HALF]
        left, right = self.plan["gap"]
        self.x1 = right if board and board.number == "TR-E-101" else 0
        self.x2 = left if board and board.number == "TR-E-102" else self.plan["board"]["width"]
        self.height = self.plan["board"]["height"]

    def at(self, x: float, y: float) -> tuple[float, float]:
        return self.left + (x - self.x1) * self.scale, self.top + y * self.scale

    def box(self, s: Svg, b: Box, fill: str, stroke: str = SOFT, width: float = 1, radius: float = 2) -> None:
        (x1, y1), (x2, y2) = self.at(*b[:2]), self.at(*b[2:])
        s.rect(x1, y1, x2 - x1, y2 - y1, fill, stroke, width, radius)

    def poles(self) -> list[tuple[Board, str, str, float, float, str]]:
        """Every pole: its half, plug, terminal, place, and the edge that its wire comes from."""
        out = []
        for b in self.boards:
            for j, plug in b.plugs.items():
                x, y, a = self.plan["places"][j]
                for n, t in enumerate(plug["poles"]):
                    dx, dy = turn(n * types()[plug["type"]]["pitch"], 0, a)
                    out.append((b, j, t, x + dx, y + dy, {0: "bottom", 90: "right", 180: "top", 270: "left"}[a]))
        return out

    def base(self, room: dict[str, float]) -> Svg:
        """The board with everything but the terminals. `room` is the free space at the four edges in pixels."""
        self.left, self.top = room["left"], room["top"]
        wide, high = (self.x2 - self.x1) * self.scale, self.height * self.scale
        s = Svg(self.left + wide + room["right"], self.top + high + room["bottom"], self.title)
        s.text(10, 20, self.title, 16, bold=True)
        s.rect(self.left, self.top, wide, high, PAPER, INK, 1.6, 10)
        for b in self.boards:
            (left, right), width = self.plan["gap"], self.plan["board"]["width"]
            left, right = (0, left) if b.number == "TR-E-102" else (right, width)
            self.box(s, (left + 0.4, 0.4, right - 0.4, self.height - 0.4), HALF[b.number][1], None, 0, 8)
        mine = {p["id"] for b in self.boards for p in b.parts if not p["shows"] and p["id"] not in NAMES}
        for i, one in sorted(cases().items()):
            if i in mine:
                self.part(s, i, one)
        for x, y in self.plan["holes"]:
            if self.x1 < x < self.x2:
                s.circle(*self.at(x, y), 1.6 * self.scale, PAPER, INK, 1.2)
                s.text(*self.at(x, y), "M3", 10.5 if self.plain else 9, SOFT, "middle")
        for x, y, w, h in self.plan["slots"]:
            if self.x1 < x < self.x2:
                self.box(s, (x - w / 2, y - h / 2, x + w / 2, y + h / 2), PAPER, INK)
        self.sockets(s)
        self.points(s)
        return s

    def part(self, s: Svg, i: str, b: Box) -> None:
        self.box(s, b, PART, FAINT, 0.8)
        if self.plain:
            return
        wide, high = (b[2] - b[0]) * self.scale, (b[3] - b[1]) * self.scale
        size = min(10.0, max(wide, high) / text_width(i, 1) * 0.86, min(wide, high) * 0.8)
        if size >= 6:
            s.text(*self.at((b[0] + b[2]) / 2, (b[1] + b[3]) / 2), i, size, SOFT, "middle",
                   angle=0 if wide >= high * 0.95 else -90)

    def sockets(self, s: Svg) -> None:
        """What is plugged onto the board without a screw."""
        ids = [p["id"] for b in self.boards for p in b.parts if p["id"] in NAMES]
        for i in [*ids, *(j for b in self.boards for rows in b.sockets.values() for j in rows)]:
            if i in cases():
                self.box(s, cases()[i], SOCKET, SOFT)
        if "J111" not in {j for b in self.boards for rows in b.sockets.values() for j in rows}:
            return
        x1, y1, x2, y2 = cases()["J111"][0], cases()["J111"][1], cases()["J112"][2], cases()["J112"][3]
        self.box(s, (x1, y1, x2, y2), "none", INK, 1.6, 4)
        s.text(*self.at((x1 + x2) / 2, (y1 + y2) / 2 + 6), "Teensy 4.1", 17, INK, "middle", True, -90)
        s.text(*self.at((x1 + x2) / 2, 2.2), "USB", 12, INK, "middle", True)
        for i, text in NAMES.items():
            if not text:
                continue
            a, b, c, d = cases()[i]
            header = i in ("J125", "J126")
            if self.plain and not header:               # the name inside the socket, one word below the other
                lines = re.sub(r"(\d) (?=Ω)|(for) ", lambda m: f"{m[1] or m[2]}\u00a0", text).split(" ")
                for k, line in enumerate(lines):
                    px, py = self.at((a + c) / 2, (b + d) / 2)
                    s.text(px, py + 12.5 * (k - (len(lines) - 1) / 2), line, 11, INK, "middle", True)
                continue
            s.text(*self.at((a + c) / 2, d + 1.1 if header else b - 1.0), text, 11, INK, "middle", True)
            if header and not self.plain:
                x, y, _ = self.plan["places"][i]
                for pin, net in self.boards[-1].part[i]["pins"].items():
                    text = re.sub(r"^X(?=\d)|_EXT$", "", net).replace("_", " ")
                    s.text(*self.at(x + 2.54 * (int(pin) - 1), y), text, 7 if len(text) < 6 else 5.6, INK, "middle",
                           angle=-90)

    def points(self, s: Svg) -> None:
        """Test points and lamps with the names that are printed on the board."""
        wanted = tested() if self.plain else None
        for b in self.boards:
            for i, net in b.test_points.items():
                x, y, _ = self.plan["places"][i]
                if wanted is not None:
                    if i in wanted:
                        self.point(s, x, y, f"{i} {net}")
                    continue
                s.circle(*self.at(x, y), 1.25 * self.scale, POINT, INK, 1)
                s.text(*self.at(x, y), i[2:], 8, INK, "middle")
                right = x < 47 or x > 49
                s.text(*self.at(x + (1.6 if right else -1.6), y), net, 11, INK, "start" if right else "end")
            for p in b.parts:
                if p["shows"]:
                    x, y, _ = self.plan["places"][p["id"]]
                    s.circle(*self.at(x, y), 0.9 * self.scale, LAMP[str(p["value"])], INK, 1)
                    s.text(*self.at(x + 1.8, y), p["shows"], 11, INK, bold=True)

    def point(self, s: Svg, x: float, y: float, text: str, size: float = 12) -> None:
        """One test point. Its name stands where nothing else is, or outside at the end of a thin line."""
        wide, high, r = text_width(text, size, True) / self.scale, size * 0.8 / self.scale, 1.25
        spots = {"start": (x + r + 0.6, y), "end": (x - r - 0.6, y), "below": (x, y + r + 0.4 + high / 2),
                 "above": (x, y - r - 0.4 - high / 2)}
        slots = [(a - w / 2, b - h / 2, a + w / 2, b + h / 2) for a, b, w, h in self.plan["slots"]]
        others = [*cases().values(), *slots]
        for how, (px, py) in spots.items():
            left = px - {"start": 0, "end": wide}.get(how, wide / 2)
            if self.x1 + 0.5 < left and left + wide < self.x2 - 0.5 and not any(
                    a < left + wide and c > left and b < py + high / 2 and d > py - high / 2 for a, b, c, d in others):
                s.text(*self.at(px, py), text, size, INK, how if how in ("start", "end") else "middle", True)
                break
        else:
            s.line([self.at(x, y), self.at(self.x2 + 1.2, y)], INK, 1)
            s.text(*self.at(self.x2 + 1.8, y), text, size, INK, bold=True)
        s.circle(*self.at(x, y), r * self.scale, POINT, INK, 1)

    def plugs(self, s: Svg) -> None:
        for b in self.boards:
            for j in b.plugs:
                self.box(s, cases()[j], PLUG, INK, 1.2)
        for b, j, _, x, y, edge in self.poles():
            r = 0.95
            self.box(s, (x - r, y - r, x + r, y + r), PAPER, INK, 1, 1)
        for b in self.boards:
            for j, plug in b.plugs.items():
                x1, y1, x2, y2 = cases()[j]
                x, y, a = self.plan["places"][j]
                dx, dy = turn(0, 5.2 if types()[plug["type"]]["pitch"] < 4 else 6.2, a)
                n, pitch = len(plug["poles"]), types()[plug["type"]]["pitch"]
                mx, my = turn((n - 1) * pitch / 2, 0, a)
                s.text(*self.at(x + dx + mx, y + dy + my), j, 13, PAPER, "middle", True, -90 if a in (90, 270) else 0)

    def names(self, s: Svg, lines: dict[tuple[str, str], list[tuple[str, str | None]]], size: float = 12) -> None:
        """What stands at each terminal, outside the board: text, and the color of the wire or None."""
        for b, _, t, x, y, edge in self.poles():
            for k, (text, color) in enumerate(lines[b.number, t]):
                shift = (k - (len(lines[b.number, t]) - 1) / 2) * (size + 1)
                flat = edge in ("left", "right")
                px, py = self.at(x if not flat else (self.x2 if edge == "right" else self.x1), y if flat else
                                 (0 if edge == "top" else self.height))
                sx, sy = {"top": (shift, -14), "bottom": (shift, 14), "left": (-14, shift), "right": (14, shift)}[edge]
                bold = color is None
                if color:
                    ex, ey = {"top": (0, -24), "bottom": (0, 24), "left": (-24, 0), "right": (24, 0)}[edge]
                    s.wire([(px + sx, py + sy), (px + sx + ex, py + sy + ey)], color, 4)
                    sx, sy = sx + ex * 1.25, sy + ey * 1.25
                anchor = {"top": "start", "bottom": "end", "left": "end", "right": "start"}[edge]
                s.text(px + sx, py + sy, text, size, INK, anchor, bold, 0 if flat else -90)

    def legend(self, s: Svg, y: float) -> None:
        x = self.left if s.width > 900 else 20
        point = "test point of the tests" if self.plain else "test point, 101 is TP101"
        entries = [(POINT, point), (LAMP["green"], "lamp"), (PLUG, "plug with screw terminals"),
                   (SOCKET, "socket or row of pins"), (PAPER, "opening for a cable tie")]
        if self.plain and not self.boards[0].sockets:
            entries = entries[:3]                       # the left half has neither
        for k, (color, text) in enumerate(entries):
            if s.width < 900:
                px, py = x + (k % 2) * 200, y + (k // 2) * 20
            else:
                px, py = x + sum(text_width(t, 12) + 44 for _, t in entries[:k]), y
            (s.circle(px + 6, py, 6, color, INK, 1) if k < 2 else s.rect(px, py - 6, 12, 12, color, INK, 1, 1))
            s.text(px + 18, py, text, 12, SOFT)

    def parts(self) -> str:
        """Terminals, test points and lamps."""
        s = self.base({"left": 24, "top": 130, "right": 110 if self.x2 > 60 else 24,
                       "bottom": 130 if self.x2 > 60 else 150})
        self.plugs(s)
        self.names(s, {(b.number, t): [(t, None)] for b in self.boards for t in b.leads})
        self.legend(s, s.height - (22 if s.width > 900 else 56))
        return s.render()

    def wires(self, w: Wiring | None = None) -> str:
        """The wires that go into each terminal: number, and where the other end is."""
        w = w or load_wiring()
        lines: dict[tuple[str, str], list[tuple[str, str | None]]] = {}
        for b in self.boards:
            for t in b.leads:
                here = f"{DEVICE[b.number]}.{t}"
                some = [(f"{x.id} to {x.end if x.start == here else x.start}", x.color)
                        for x in sorted(w.wires.values(), key=lambda x: x.id)
                        if here in (x.start, x.end)]
                lines[b.number, t] = [(f"{t}: {text}", color) for text, color in some] or [(f"{t}: free", None)]
        wide, self.plain = self.x2 - self.x1 > 60, True
        self.scale = 5.6 if wide else 7.0               # so the letters stay large when the page shrinks the picture
        s = self.base({"left": 24, "top": 224, "right": 190 if wide else 100, "bottom": 290})
        self.plugs(s)
        self.names(s, lines, 12)
        self.legend(s, s.height - (22 if s.width > 900 else 56))
        return s.render()


@lru_cache
def tested() -> frozenset[str]:
    """The test points that the tests of the box use."""
    text = (ROOT / "electrical/tests.yaml").read_text()
    return frozenset(re.findall(r"\bTP\d{3}\b", text))


def board_map(title: str) -> str:
    """The whole board with the names of terminals, test points and lamps."""
    return BoardPicture(None, title).parts()
