# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Lays out the schematic: symbols where drawing.yaml puts them, wires that find their own way, names at the rest.

The result is a list of things to draw. schematic.py writes them as KiCad's schematic, pictures/board_circuit.py as a
picture. All places are in mm on the sheet, y down.
"""

from __future__ import annotations

import heapq
import textwrap
from collections import defaultdict
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import yaml

from electrical.boards import OPEN, Board, load_boards, types
from electrical.pcb.symbols import DOWN, FLAG, LEFT, RIGHT, STEP, UP, Pin, Point, Symbol, Unit, symbols

SOURCE = Path(__file__).with_name("drawing.yaml")
GRID = STEP / 2                                     # wires run on this grid
EDGE = 1.5                                          # steps that every frame is moved in from the edge of the sheet
SIDES = {"left": LEFT, "right": RIGHT, "up": UP, "down": DOWN}
TEXT, NOTE, TITLE = 1.27, 1.5, 2.2                  # height of letters, mm
Node = tuple[int, int]


class DrawingError(ValueError):
    pass


def turned(p: Point, side: str, flip: bool) -> Point:
    """A place in a symbol after the symbol was mirrored and turned: it points right at first."""
    x, y = p[0], -p[1] if flip else p[1]
    return {"right": (x, y), "down": (-y, x), "left": (-x, -y), "up": (y, -x)}[side]


@dataclass
class Placed:
    """One unit of a symbol on the sheet."""
    part: str
    symbol: Symbol
    unit: int
    x: float
    y: float
    side: str
    flip: bool
    name: str = ""
    value: str = ""
    tight: bool = False                             # name and value in one line, for rows close to each other

    @property
    def shape(self) -> Unit:
        return FLAG if self.part.startswith("#") else self.symbol.units[self.unit]

    def at(self, p: Point) -> Point:
        x, y = turned(p, self.side, self.flip)
        return round(self.x + x, 3), round(self.y + y, 3)

    def way(self, pin: Pin) -> tuple[int, int]:
        x, y = turned(pin.way, self.side, self.flip)
        return round(x), round(y)

    @property
    def body(self) -> tuple[float, float, float, float]:
        x1, y1, x2, y2 = self.shape.body
        (a, b), (c, d) = self.at((x1, y1)), self.at((x2, y2))
        return min(a, c), min(b, d), max(a, c), max(b, d)

    def names(self) -> list[tuple[float, float, str, str]]:
        """Where name and value stand: x, y, text, and the side at x: left, right or middle."""
        two = len(self.shape.pins) == 2 and self.shape.centered and not self.shape.pins[0].shown
        x1, y1, x2, y2 = self.body
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        if two and self.side in ("left", "right") and self.tight:       # one line above a lying part
            return [(cx - 0.4, y1 - 1.1, self.name, "right"), (cx + 0.4, y1 - 1.1, self.value, "left")]
        if two and self.side in ("left", "right"):
            return [(cx, y1 - 1.1, self.name, "middle"), (cx, y2 + 1.2, self.value, "middle")]
        if two:                                             # beside a standing one
            return [(x2 + 0.8, cy - 1.0, self.name, "left"), (x2 + 0.8, cy + 1.0, self.value, "left")]
        if self.part.startswith("TP"):
            return [(x2 + 0.8, cy, self.name, "left")]
        out = []
        for (x, y), text in zip(self.shape.names, (self.name, self.value)):
            px, py = self.at((x, y))
            side = "middle" if self.shape.centered else "left"
            if not self.shape.centered and self.side in ("left", "right"):
                px = x2 + 0.8 if self.side == "right" else x1 - 0.8
                side = "left" if self.side == "right" else "right"
                py = self.y + y
            elif not self.shape.centered:                   # a transistor that lies: names above or below its channel
                top = self.side == "up"
                px, side = cx, "middle"
                py = (y1 - (4.4 if text == self.name else 2.7)) if top else (y2 + (2.7 if text == self.name else 4.4))
            else:                                           # a box: its name stands left above it, the value left below
                side = self.shape.side
                px, py = self.x + x if side == "middle" else x1 + x - self.shape.body[0], self.y + y
            out.append((round(px, 3), round(py, 3), text, side))
        return out


@dataclass
class Sheet:
    """Everything to draw for one of the two boards."""
    board: Board
    paper: str
    parts: list[Placed] = field(default_factory=list)
    wires: list[tuple[Point, Point]] = field(default_factory=list)
    dots: list[Point] = field(default_factory=list)
    labels: list[tuple[str, Point, str]] = field(default_factory=list)      # net, place, side of the text
    open_pins: list[Point] = field(default_factory=list)
    lines: list[list[Point]] = field(default_factory=list)                  # signs of 0 V and of supplies
    frames: list[tuple[float, float, float, float]] = field(default_factory=list)
    texts: list[tuple[float, float, str, float, bool]] = field(default_factory=list)    # x, y, text, size, bold


def shown_value(kind: str) -> str:
    """What the schematic and the parts list print for a type: value, and what matters beside it."""
    t = types()[kind]
    if t["kind"] == "plug":
        return f"{t['poles']} poles, {t['pitch']:g} mm"
    value, limits = str(t["value"]), t.get("limits", {})
    if t["kind"] == "resistor":
        return value + (f" {t['tolerance']}" if t["tolerance"] != "1 %" else "") + (
            f" {limits['power']:g} W" if limits["power"] >= 0.5 else "")
    if t["kind"] in ("ceramic", "tantalum", "electrolytic"):
        return f"{value} {limits['volts']:g} V"
    if t["kind"] == "ptc":
        return f"PTC {value}"
    return value


# --- wires -----------------------------------------------------------------------------------------------------------

class Grid:
    """Finds the way of the wires: short, with few bends, around the parts, across other wires only straight."""

    def __init__(self) -> None:
        self.blocked: set[Node] = set()
        self.dear: dict[Node, float] = defaultdict(float)
        self.used: dict[Node, dict[str, set[Node]]] = defaultdict(dict)     # node -> net -> ways that its wire takes

    @staticmethod
    def node(p: Point) -> Node:
        n = round(p[0] / GRID), round(p[1] / GRID)
        if abs(n[0] * GRID - p[0]) > 0.01 or abs(n[1] * GRID - p[1]) > 0.01:
            raise DrawingError(f"{p} is not on the grid")
        return n

    def block(self, x1: float, y1: float, x2: float, y2: float, cost: float = 0) -> None:
        """Keeps wires out of a rectangle, or makes them dear there."""
        for i in range(round(x1 / GRID - 0.4), round(x2 / GRID + 0.4) + 1):
            for j in range(round(y1 / GRID - 0.4), round(y2 / GRID + 0.4) + 1):
                if x1 - 0.3 <= i * GRID <= x2 + 0.3 and y1 - 0.3 <= j * GRID <= y2 + 0.3:
                    if cost:
                        self.dear[i, j] += cost
                    else:
                        self.blocked.add((i, j))

    def connect(self, net: str, ends: list[tuple[Node, Node | None]], area: tuple[Node, Node]) -> None:
        """Joins the ends of a net. An end is a node and the way that its wire has to leave it."""
        ways = dict(ends)
        todo = sorted(ways)
        tree = {todo.pop(0)}
        while set(todo) - tree:
            path = self._path(net, tree, {n: ways[n] for n in todo if n not in tree}, ways, area)
            if path is None:
                raise DrawingError(f"no way for net {net} to {sorted(set(todo) - tree)}")
            for a, b in zip(path, path[1:]):
                d = b[0] - a[0], b[1] - a[1]
                self.used[a].setdefault(net, set()).add(d)
                self.used[b].setdefault(net, set()).add((-d[0], -d[1]))
            tree |= set(path)

    def _path(self, net: str, tree: set[Node], goals: dict[Node, Node | None], ways: dict, area: tuple[Node, Node]
              ) -> list[Node] | None:
        (x1, y1), (x2, y2) = area
        queue, best, before, count = [], {}, {}, 0
        rows = {n[1] for n, way in ways.items() if way in (RIGHT, LEFT, None)}    # a wire keeps to the rows of its pins
        for n in sorted(tree):
            for d in (RIGHT, LEFT, UP, DOWN):
                if n in ways and ways[n] and ways[n] != d and net not in self.used.get(n, ()):
                    continue
                best[n, d] = 0.0
                heapq.heappush(queue, (0.0, count, n, d))
                count += 1
        while queue:
            cost, _, n, d = heapq.heappop(queue)
            if cost > best.get((n, d), 1e9):
                continue
            if n in goals and (goals[n] is None or goals[n] == (-d[0], -d[1])):
                path = [n]
                state = (n, d)
                while state in before:
                    state = before[state]
                    if path[-1] != state[0]:
                        path.append(state[0])
                return path[::-1]
            for turn in (RIGHT, LEFT, UP, DOWN):
                if turn == (-d[0], -d[1]):
                    continue
                m = n[0] + turn[0], n[1] + turn[1]
                if not (x1 <= m[0] <= x2 and y1 <= m[1] <= y2):
                    continue
                if turn != d and set(self.used.get(n, ())) - {net}:
                    continue                                    # no bend on a strange wire
                if m in self.blocked and m not in goals and m not in tree:
                    continue
                if m in goals and goals[m] and goals[m] != (-turn[0], -turn[1]):
                    continue
                extra = self.dear.get(m, 0) + (0 if turn == d else 3)
                others = [ways for other, ways in self.used.get(m, {}).items() if other != net]
                if others:
                    if len(others) > 1 or len(others[0]) != 2 or turn in others[0] or (-turn[0], -turn[1]) in others[0]:
                        continue                                # only across, and not at its bends and ends
                    extra += 5
                if turn in (RIGHT, LEFT) and m[1] not in rows:
                    extra += 0.4
                new = cost + 1 + extra
                if new < best.get((m, turn), 1e9):
                    best[m, turn] = new
                    before[m, turn] = (n, d)
                    heapq.heappush(queue, (new, count, m, turn))
                    count += 1
        return None


# --- sheet -----------------------------------------------------------------------------------------------------------

def text_box(net: str, at: Point, side: str) -> tuple[float, float, float, float]:
    x, y = at
    w, h = len(net) * 1.12 + 0.6, 1.9
    return {"right": (x, y - h, x + w, y - 0.1), "left": (x - w, y - h, x, y - 0.1), "up": (x - h, y - w, x - 0.1, y),
            "down": (x - h, y, x - 0.1, y + w)}[side]


class Layout:
    """Builds the sheet of one board."""

    def __init__(self, board: Board, data: dict):
        self.b, self.sheet = board, Sheet(board, data["paper"])
        self.net = {}                               # part.pin -> net, sockets and plugs too
        for p in board.parts:
            if p["id"] not in board.sockets:
                self.net |= {f"{p['id']}.{pin}": net for pin, net in p["pins"].items()}
        for i, rows in board.sockets.items():
            pins = board.part[i]["pins"]
            self.net |= {f"{j}.{n}": pins[pin] for j, row in rows.items() for n, pin in enumerate(row, 1)}
        for j, plug in board.plugs.items():
            self.net |= {f"{j}.{n}": net for n, net in enumerate(plug["poles"].values(), 1)}
        self.net |= {f"{i}.1": net for i, net in board.test_points.items()}
        blocks = {b["title"]: b for b in board.data["blocks"]}
        self.count: dict[str, int] = defaultdict(int)
        for title, frame in data["frames"].items():
            self.frame(title, blocks.pop(title, None), frame)
        if blocks:
            raise DrawingError(f"{SOURCE.name} has no frame for {sorted(blocks)}")
        self.flags(data)
        seen = {f"{p.part}.{pin.name}" for p in self.sheet.parts for pin in p.shape.pins}
        if set(self.net) - seen:
            raise DrawingError(f"{SOURCE.name}: not drawn: {sorted(set(self.net) - seen)}")

    def frame(self, title: str, block: dict | None, frame: dict) -> None:
        s = self.sheet
        x0, y0 = ((v + EDGE) * STEP for v in frame["at"])
        w, h = (v * STEP for v in frame["size"])
        s.frames.append((x0, y0, x0 + w, y0 + h))
        s.texts.append((x0 + 1.5, y0 + 2.4, title, TITLE, True))
        note = " ".join((frame.get("note") or (block or {}).get("note") or "").split())
        lines = textwrap.wrap(note, int((w - 3) / (NOTE * 0.86)))
        for n, line in enumerate(lines):
            s.texts.append((x0 + 1.5, y0 + 5.8 + 2.5 * n, line, NOTE, False))
        top = y0 + STEP * (2 + -(-(2.5 * len(lines) + 0.6) // STEP))
        spot = lambda p: (round(x0 + p[0] * STEP, 3), round(top + p[1] * STEP, 3))                         # noqa: E731
        for text, x, y in frame.get("texts", ()):
            for n, line in enumerate(text.split("\n")):
                s.texts.append((*[a + b for a, b in zip(spot((x, y)), (0, 2.6 * n))], line, NOTE, False))
        placed = [self.place(name, spot(p), p[2]) for name, p in frame["parts"].items()]
        for p in placed:
            p.tight = frame.get("tight", False)
        s.parts += placed
        for p in placed:                                # what the board prints beside a lamp
            shows = self.b.part[p.part]["shows"] if p.part in self.b.part else None
            if shows:
                x1, y1, x2, y2 = p.body
                lying = p.side in ("left", "right")
                s.texts.append((x2 + (4.2 * STEP if lying else 0.8), (y1 + y2) / 2 + (0 if lying else 3),
                                f"lamp {shows}", NOTE, True))
        if block:
            drawn = {p.part for p in placed} - {j for rows in self.b.sockets.values() for j in rows}
            wanted = {i for i in block["parts"] if i not in self.b.sockets}
            if drawn != wanted:
                raise DrawingError(f"{title}: drawn or listed only once: {sorted(drawn ^ wanted)}")
        self.wire(placed, frame, spot, ((x0, top - STEP), (x0 + w, y0 + h)), title)

    def place(self, name: str, at: Point, how: str) -> Placed:
        part, _, unit = name.partition(".")
        side, flip = how.split()[0], "flip" in how
        symbol = symbols()[part]
        n = "ABCDEFGH".index(unit) if unit else 0
        ax, ay = turned(symbol.units[n].anchor, side, flip)
        if part in self.b.test_points:
            value = self.b.test_points[part]
        else:
            value = "" if symbol.kind.startswith(("PLUG", "SOCKET")) else shown_value(symbol.kind)
        return Placed(part, symbol, n, at[0] - ax, at[1] - ay, side, flip, name, value)

    def wire(self, placed: list[Placed], frame: dict, spot, area: tuple[Point, Point], title: str) -> None:
        s, grid = self.sheet, Grid()
        ports = {str(net): (spot(p), p[2]) for net, p in frame.get("ports", {}).items()}
        alone = frame.get("alone", [])
        ends: dict[str, list[tuple[Node, Node | None]]] = defaultdict(list)
        stubs = []
        for p in placed:
            grid.block(*p.body)
            for x, y, text, side in p.names():
                wide = len(text) * 1.12
                left = {"left": x, "right": x - wide, "middle": x - wide / 2}[side]
                grid.block(left, y - 0.8, left + wide, y + 0.8, cost=12)
        for p in placed:
            for pin in p.shape.pins:
                full = f"{p.part}.{pin.name}"
                at, way, net = p.at((pin.x, pin.y)), p.way(pin), self.net[full]
                here = grid.node(at)
                grid.blocked.add(here)
                for k in range(1, round(pin.length / GRID) + 1):            # the pin itself
                    grid.blocked.add((here[0] - way[0] * k, here[1] - way[1] * k))
                if net == OPEN:
                    s.open_pins.append(at)
                elif alone == "all" or full in alone or p.part[0] == "J" and pin.shown and p.symbol.kind != "x" and (
                        p.symbol.kind.startswith(("PLUG", "SOCKET", "HEADER"))) or (
                        net in self.b.rails and net not in ports and net not in frame.get("wired", ())):
                    stubs.append((net, at, way))
                else:
                    ends[net].append((here, way))
        for net, at, way in stubs:
            self.stub(net, at, way, grid)
        for net, (at, side) in ports.items():
            if net not in ends:
                raise DrawingError(f"{title}: port {net} leads nowhere")
            s.labels.append((net, at, side))
            grid.block(*text_box(net, at, side), cost=12)
        lo, hi = grid.node((round(area[0][0] / GRID) * GRID, round(area[0][1] / GRID) * GRID)), (
            round(area[1][0] / GRID) - 1, round(area[1][1] / GRID) - 1)
        order = sorted(ends, key=lambda n: (net_span(ends[n]), n))
        for net in order:
            points = ends[net]
            if net in ports:
                node = grid.node(ports[net][0])
                if node not in dict(points):
                    points = [*points, (node, None)]
            nodes = [n for n, _ in points]
            if len(set(nodes)) > 1:
                try:
                    grid.connect(net, points, (lo, hi))
                except DrawingError as e:
                    raise DrawingError(f"{title}: {e}") from None
            elif net not in ports:
                self.stub(net, (nodes[0][0] * GRID, nodes[0][1] * GRID), points[0][1], grid)
        self.collect(grid, ends, ports)

    def stub(self, net: str, at: Point, way: tuple[int, int], grid: Grid) -> None:
        """A pin that gets the name of its net. 0 V below a pin gets the usual sign, a supply above it a bar."""
        s = self.sheet
        x, y = at
        if net.endswith("0V") and way == DOWN:
            s.wires.append(((x, y), (x, y + GRID)))
            for k, half in enumerate((1.3, 0.8, 0.3)):
                s.lines.append([(x - half, y + GRID + 0.45 * k), (x + half, y + GRID + 0.45 * k)])
            s.labels.append((net, (x, y + GRID), "right"))
            box = (x - 1.3, y, x + 1.3 + len(net), y + 2.4)
        elif way == UP and net in self.b.rails:
            s.wires.append(((x, y - GRID), (x, y)))
            s.lines.append([(x - 1.3, y - GRID), (x + 1.3, y - GRID)])
            s.labels.append((net, (x, y - GRID), "right"))
            box = (x - 1.3, y - GRID - 2, x + len(net) * 1.12 + 0.6, y)
        else:
            end = x + way[0] * GRID, y + way[1] * GRID
            s.wires.append(((x, y), end))
            side = next(name for name, w in SIDES.items() if w == way)
            s.labels.append((net, end, side))
            box = text_box(net, end, side)
        grid.block(*box, cost=15)
        a, b = grid.node(at), (grid.node(at)[0] + way[0], grid.node(at)[1] + way[1])
        grid.blocked |= {a, b}

    def collect(self, grid: Grid, ends: dict, ports: dict) -> None:
        """Turns the used nodes into straight wires, dots where three meet, and one name per net."""
        s = self.sheet
        runs: dict[str, list[tuple[Node, Node]]] = defaultdict(list)
        for net, some in ends.items():
            mine = {n: ways[net] for n, ways in grid.used.items() if net in ways}
            stops = {n for n, ways in mine.items() if len(ways) != 2 or tuple(map(sum, zip(*ways))) != (0, 0)}
            stops |= {n for n, _ in some} & set(mine)
            for n in sorted(stops):
                for way in sorted(mine[n]):
                    if way in ((1, 0), (0, 1)):
                        m = n[0] + way[0], n[1] + way[1]
                        while m not in stops:
                            m = m[0] + way[0], m[1] + way[1]
                        runs[net].append((n, m))
                if len(mine[n]) + sum(a == n for a, _ in some) > 2 and len(mine[n]) > 1:
                    s.dots.append((round(n[0] * GRID, 3), round(n[1] * GRID, 3)))
        place = lambda n: (round(n[0] * GRID, 3), round(n[1] * GRID, 3))                                   # noqa: E731
        for net, some in runs.items():
            s.wires += [(place(a), place(b)) for a, b in some]
            if net not in ports:
                flat = [r for r in some if r[0][1] == r[1][1]]
                wide = len(net) * 1.12 + 0.6
                def quality(r: tuple[Node, Node]) -> tuple:
                    x, y = place(r[0])
                    box = (x, y - 1.9, x + wide, y - 0.2)
                    bad = sum(grid.dear.get((i, j), 0) > 0 or (i, j) in grid.blocked
                              for i in range(round(box[0] / GRID), round(box[2] / GRID) + 1) for j in (r[0][1] - 1,))
                    return bad, -(r[1][0] - r[0][0]), r
                if flat:
                    a, _ = min(flat, key=quality)
                    s.labels.append((net, place(a), "right"))
                    grid.block(*text_box(net, place(a), "right"), cost=12)
                else:
                    a, b = max(some, key=lambda r: (r[1][1] - r[0][1], r))
                    s.labels.append((net, place((a[0], (a[1] + b[1] + 1) // 2)), "right"))

    def flags(self, data: dict) -> None:
        """Marks that tell KiCad's check which nets get their supply through a plug or a part without direction."""
        need, have = set(), set()
        for p in self.sheet.parts:
            for pin in p.shape.pins:
                net = self.net[f"{p.part}.{pin.name}"]
                if net != OPEN:
                    (need if pin.kind == "power_in" else have if pin.kind == "power_out" else set()).add(net)
        nets = sorted(need - have)
        x0, y0 = ((v + EDGE) * STEP for v in data["marks"])
        self.sheet.frames.append((x0, y0, x0 + STEP * max(28, 4 + 5 * len(nets)), y0 + 7 * STEP))
        self.sheet.texts.append((x0 + 1.5, y0 + 2.4, "Marks for the check: these nets are supplied", NOTE, True))
        for n, net in enumerate(nets):
            x, y = x0 + STEP * (3 + 5 * n), y0 + 4 * STEP
            self.sheet.parts.append(Placed(f"#FLG{n + 1:02d}", Symbol("PWR_FLAG", (FLAG,)), 0, x, y, "right", False))
            self.sheet.wires.append(((x, y), (x, y + GRID)))
            self.sheet.labels.append((net, (x, y + GRID), "right"))
            self.net[f"#FLG{n + 1:02d}.1"] = net


def net_span(ends: list[tuple[Node, Node | None]]) -> int:
    xs, ys = [n[0] for n, _ in ends], [n[1] for n, _ in ends]
    return max(xs) - min(xs) + max(ys) - min(ys)


@lru_cache
def sheets() -> dict[str, Sheet]:
    data = yaml.safe_load(SOURCE.read_text())
    return {number: Layout(board, data[number]).sheet for number, board in load_boards().items()}
