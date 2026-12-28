# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Draws the circuit diagrams TR-H-703.kicad_sch and TR-H-713.kicad_sch from circuit.yaml.

    python3 -m electrical.head.schematic

One sheet for each board, one frame for each group of parts. Parts with two contacts stand in rows, joined by wires.
Everything else has the names of its nets at its pins: equal names are joined.
"""

from __future__ import annotations

import math
import textwrap
import uuid

from electrical.head.circuit import HERE, Board, Part, load
from electrical.head.kicad_text import Text, dump, every, first, pins, symbol

GRID = 2.54
SHEET = {"A2": (594.0, 420.0), "A3": (420.0, 297.0)}
WIDTH = 139.7  # of a frame
LETTER = 1.15  # width of a letter of the size 1.27
POWER = {"sym": ("power",), "fp": ()}  # the library with the flags for KiCad's check
RAILS = {"0V", "3V3", "SERVO_12V", "SWITCHED_12V", "SERVO_5V", "ON_5V", "VSYS", "LIGHT_5V", "QUIET_E", "QUIET_T",
         "SAFE_12V",
         "FUSED_12V", "EYES_12V", "PHASE"}
NOTHING = "null"


def identity(*key: object) -> list:
    return ["uuid", Text(uuid.uuid5(uuid.NAMESPACE_URL, "/".join(map(str, ("triceratops-head", *key)))))]


def open_net(part: Part, contact: str) -> str:
    """What KiCad calls the net of a contact that is joined to nothing."""
    names = {n: v[3] for unit in pins(part.symbol).values() for n, v in unit.items()}
    word = names.get(contact, "").replace("~", "", names.get(contact) == "~").replace("/", "{slash}")
    return f"unconnected-({part.ref}-{word + '-' if word else ''}Pad{contact})"


def font(size: float, *more: list, bold: bool = False) -> list:
    return ["effects", ["font", ["size", size, size], *([["bold", "yes"]] if bold else [])], *more]


def up(x: float) -> float:
    return math.ceil(round(x / GRID, 3)) * GRID


def body(name: str) -> list[float]:
    """How far the drawing of a symbol reaches from its middle: left, right, up, down."""
    reach = [2.0, 2.0, 2.0, 2.0]
    for unit in every(symbol(name), "symbol"):
        points = [p[1:3] for shape in every(unit, "rectangle") for p in (first(shape, "start"), first(shape, "end"))]
        points += [p[1:3] for shape in every(unit, "polyline") for p in every(first(shape, "pts"), "xy")]
        for x, y in (map(float, p) for p in points):
            reach = [max(r, v) for r, v in zip(reach, (-x, x, y, -y))]
    return reach


class Sheet:
    def __init__(self, board: Board, paper: str) -> None:
        self.board, self.paper = board, paper
        self.root = identity(board.id)[1]
        self.items: list[list] = []
        self.used: dict[str, list] = {}

    # --- pieces ---

    def wire(self, x1: float, y1: float, x2: float, y2: float) -> None:
        self.items.append(["wire", ["pts", ["xy", x1, y1], ["xy", x2, y2]],
                           ["stroke", ["width", 0], ["type", "default"]],
                           identity(self.board.id, "wire", len(self.items))])

    def label(self, net: str, x: float, y: float, angle: int, side: str) -> None:
        self.items.append(["label", Text(net), ["at", x, y, angle], font(1.27, ["justify", side, "bottom"]),
                           identity(self.board.id, "label", len(self.items))])

    def text(self, words: str, x: float, y: float, size: float, bold: bool = False) -> None:
        self.items.append(["text", Text(words), ["exclude_from_sim", "no"], ["at", x, y, 0],
                           font(size, ["justify", "left", "top"], bold=bold),
                           identity(self.board.id, "text", len(self.items))])

    def frame(self, x: float, y: float, width: float, height: float) -> None:
        self.items.append(["rectangle", ["start", x, y], ["end", x + width, y + height],
                           ["stroke", ["width", 0.2], ["type", "default"]], ["fill", ["type", "none"]],
                           identity(self.board.id, "frame", len(self.items))])

    def part(self, part: Part | None, name: str, ref: str, unit: int, x: float, y: float, turn: int,
             texts: tuple[tuple[float, float], tuple[float, float]], side: str = "left") -> None:
        """A symbol. `texts`: where its name and its value stand."""
        self.used[name] = symbol(name)
        shown = {"Reference": ref, "Value": self.board.value(part)} if part else {"Reference": ref, "Value": "PWR_FLAG"}
        hidden = {}
        if part:
            hidden = {"Footprint": part.footprint, "Part": part.buy.get("part", ""), "LCSC": part.buy.get("lcsc", "")}
        fields = []
        # Letters of a turned symbol stand upright only if they are turned back
        for (field, value), place in zip(shown.items(), texts):
            fields.append(["property", Text(field), Text(value), ["at", *place, turn % 180],
                           font(1.27, *([["justify", side]] if side != "center" else []),
                                *([["hide", "yes"]] if value == "point" else []))])
        for field, value in hidden.items():
            fields.append(["property", Text(field), Text(value), ["at", x, y, 0], font(1.27, ["hide", "yes"])])
        bought = "yes" if part and "lcsc" in part.buy else "no"
        numbers = [n for u, p in pins(name).items() for n in p if u in (0, unit)]
        self.items.append(["symbol", ["lib_id", Text(name)], ["at", x, y, turn], ["unit", unit],
                           ["exclude_from_sim", "no"], ["in_bom", bought], ["on_board", "yes" if part else "no"],
                           ["dnp", "no"],
                           identity(self.board.id, ref, unit), *fields,
                           *(["pin", Text(n), identity(self.board.id, ref, unit, n)] for n in numbers),
                           ["instances", ["project", Text(self.board.id),
                                          ["path", Text(f"/{self.root}"), ["reference", Text(ref)], ["unit", unit]]]]])

    # --- parts with two contacts, in rows ---

    @staticmethod
    def rows(parts: list[Part]) -> list[list[tuple[Part, str, str]]]:
        """Rows of parts that follow each other: (part, contact on the left, contact on the right)."""
        left = {p.ref: p for p in parts}
        out = []

        def next_one(net: str) -> tuple[Part, str, str] | None:
            for p in left.values():
                a, b = p.nets
                if net in (p.nets[a], p.nets[b]):
                    return (p, a, b) if p.nets[a] == net else (p, b, a)
            return None

        while left:
            p = next(iter(left.values()))
            del left[p.ref]
            row = [(p, *p.nets)]
            while (net := row[-1][0].nets[row[-1][2]]) not in RAILS and (found := next_one(net)):
                row.append(found)
                del left[found[0].ref]
            while (net := row[0][0].nets[row[0][1]]) not in RAILS and (found := next_one(net)):
                row.insert(0, (found[0], found[2], found[1]))
                del left[found[0].ref]
            if row[0][0].nets[row[0][1]] == "0V":  # current flows from the left to the right
                row = [(q, b, a) for q, a, b in reversed(row)]
            out.append(row)
        return out

    @staticmethod
    def gap(net: str | None) -> float:
        return up(len(net or "") * LETTER + 1.5) if net else GRID

    def row_width(self, row: list) -> float:
        names = [row[0][0].nets[row[0][1]], *(p.nets[b] for p, _, b in row)]
        return sum(map(self.gap, names)) + sum(self.span(p) for p, *_ in row)

    @staticmethod
    def span(part: Part) -> float:
        a, b = (pins(part.symbol).get(1) or pins(part.symbol)[0]).values() if len(pins(part.symbol)) == 1 else \
            {**pins(part.symbol).get(0, {}), **pins(part.symbol).get(1, {})}.values()
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def draw_row(self, row: list, x: float, y: float) -> None:
        net = row[0][0].nets[row[0][1]]
        for k, (part, a, b) in enumerate(row):
            wide = self.gap(net)
            if net:
                self.wire(x, y, x + wide, y)
                self.label(net, x + 0.6 if k else x, y, 0, "left")
            x += wide
            contacts = {n: v for u in pins(part.symbol).values() for n, v in u.items()}
            for turn in (0, 90, 180, 270):
                (ax, ay), (bx, by) = (self.turned(*contacts[c][:2], turn) for c in (a, b))
                if abs(ay - by) < 0.01 and ax < bx:
                    break
            middle = x + (bx - ax) / 2
            self.part(part, part.symbol, part.ref, 1, x - ax, y - ay, turn, ((middle, y - 3.4), (middle, y + 3.4)),
                      "center")
            x += bx - ax
            net = part.nets[b]
        if net:
            self.wire(x, y, x + self.gap(net), y)
            self.label(net, x + self.gap(net), y, 0, "right")

    @staticmethod
    def turned(x: float, y: float, turn: int) -> tuple[float, float]:
        """A point of a symbol (y upward) on the sheet (y downward)."""
        c, s = round(math.cos(math.radians(turn))), round(math.sin(math.radians(turn)))
        return x * c - y * s, -(x * s + y * c)

    # --- everything else ---

    def around(self, part: Part, unit: int) -> tuple[dict, float, float, float, float]:
        """The pins of a unit and how far its names reach to the left, right, top, bottom."""
        own = {**pins(part.symbol).get(0, {}), **pins(part.symbol).get(unit, {})}
        reach = body(part.symbol)
        for contact, (x, y, angle, *_) in own.items():
            net = part.net(contact)
            far = 2.54 + (len(net) * LETTER + 1.0 if net else 1.0)
            side = {0: 0, 180: 1, 270: 2, 90: 3}[int(angle) % 360]  # the way from the pin's end into the part
            size = {0: -x, 1: x, 2: y, 3: -y}[side]
            reach[side] = max(reach[side], size + far)
            for k, value in enumerate((-x, x, y, -y)):
                reach[k] = max(reach[k], value + 2.0)
        words = max(len(part.ref), 0 if part.what == "point" else len(self.board.value(part)))
        return own, reach[0], max(reach[1], self.names_at(part, own)[0] + words * LETTER + 1.5), *reach[2:]

    @staticmethod
    def names_at(part: Part, own: dict) -> tuple[float, float]:
        """Where name and value of a part stand, from its middle: above its drawing, beside the pins on top."""
        above = [v[0] for v in own.values() if int(v[2]) % 360 == 270]
        left, _, top, _ = body(part.symbol)
        return (max(above) + 2.0, -top) if above else (2 - left, -top - 1.4)

    def draw_part(self, part: Part, unit: int, x: float, y: float) -> None:
        own = self.around(part, unit)[0]
        tx, ty = self.names_at(part, own)
        tx, ty = x + tx, y + ty
        self.part(part, part.symbol, part.ref, unit, x, y, 0, ((tx, ty - 2.0), (tx, ty)))
        for contact, (px, py, angle, *_) in own.items():
            ax, ay = x + px, y - py
            net = part.net(contact)
            if not net:
                self.items.append(["no_connect", ["at", ax, ay], identity(self.board.id, part.ref, contact, "open")])
                continue
            way = {0: (-1, 0), 180: (1, 0), 270: (0, -1), 90: (0, 1)}[int(angle) % 360]
            bx, by = ax + way[0] * GRID, ay + way[1] * GRID
            self.wire(ax, ay, bx, by)
            self.label(net, bx, by, 90 if way[1] else 0, "right" if way[0] < 0 or way[1] > 0 else "left")

    # --- groups and sheet ---

    def group(self, title: str, words: str, parts: list[Part], x: float, y: float, draw: bool) -> float:
        """Draws a group with its upper left corner at x, y. Returns its height."""
        lines = textwrap.wrap(words, 92)
        if draw:
            self.text(title, x + 2, y + 2, 2.2, bold=True)
            self.text("\n".join(lines), x + 2, y + 7, 1.5)
        below = y + 7 + len(lines) * 2.55 + 4
        small = [p for p in parts if len(p.nets) == 2 and not p.symbol.startswith("Connector")]
        large = [(p, u) for p in parts if p not in small for u in sorted(pins(p.symbol))
                 if u or len(pins(p.symbol)) == 1]
        cursor, high = x + 2, 0.0
        for part, unit in large:
            _, left, right, top, bottom = self.around(part, unit)
            top += 3
            if cursor + left + right > x + WIDTH:
                cursor, below, high = x + 2, below + high, 0.0
            if draw:
                self.draw_part(part, unit, self.snap(cursor + left), self.snap(below + top))
            cursor += up(left + right)
            high = max(high, up(top + bottom))
        below += high
        cursor = x + 4
        rows = sorted(self.rows(small), key=lambda r: -self.row_width(r)) if small else []
        started = False
        while rows:
            fits = next((r for r in rows if cursor + self.row_width(r) < x + WIDTH), None)
            if fits is None or not started:
                below += 8.89
                cursor, started = x + 4, True
                fits = rows[0]
            rows.remove(fits)
            if draw:
                self.draw_row(fits, self.snap(cursor), self.snap(below))
            cursor += self.row_width(fits) + 7.62
        height = below - y + (7.0 if started else 1.0)
        if draw:
            self.frame(x, y, WIDTH, height)
        return height

    @staticmethod
    def snap(value: float) -> float:
        return round(round(value / 1.27) * 1.27, 4)

    def draw(self) -> list:
        width, height = SHEET[self.paper]
        columns = [12.7 + k * (WIDTH + 2.54) for k in range(int((width - 20) // (WIDTH + 2.54)))]
        filled = [14.0] * len(columns)
        groups = [(g["title"], g["text"], [self.board.parts[r] for r in g["parts"]]) for g in self.board.groups]
        for title, words, parts in groups:
            tall = self.group(title, words, parts, 0, 0, draw=False)
            k = next((k for k in range(len(columns)) if filled[k] + tall < height - 14),
                     min(range(len(columns)), key=filled.__getitem__))
            self.group(title, words, parts, columns[k], filled[k], draw=True)
            filled[k] += tall + 2.54
        self.flags(columns, filled)
        if max(filled) > height - 10:
            print(f"{self.board.id}: too tall for {self.paper}: {max(filled):.0f}")
        return ["kicad_sch", ["version", "20250114"], ["generator", Text("electrical/head")],
                ["generator_version", Text("9.0")], ["uuid", Text(self.root)], ["paper", Text(self.paper)],
                ["title_block", ["title", Text(f"{self.board.id} {self.board.name}")],
                 ["rev", Text(self.board.revision)],
                 ["company", Text("Triceratops robot by Michael Kudlaty, Mesozoic Labs")],
                 ["comment", 1, Text("https://github.com/mesozoic-labs/triceratops-robot")],
                 ["comment", 2, Text("CERN-OHL-P-2.0. Made from circuit.yaml. Not built and not measured yet")]],
                ["lib_symbols", *self.used.values()], *self.items,
                ["sheet_instances", ["path", Text("/"), ["page", Text("1")]]], ["embedded_fonts", "no"]]

    def flags(self, columns: list[float], filled: list[float]) -> None:
        """KiCad's check wants to know which nets bring power: they come from a plug or through a coil."""
        kinds: dict[str, set[str]] = {}
        for part in self.board.parts.values():
            for unit in pins(part.symbol).values():
                for contact, (*_, kind) in unit.items():
                    kinds.setdefault(part.net(contact) or "", set()).add(kind)
        wanting = sorted(n for n, k in kinds.items() if n and "power_in" in k and "power_out" not in k)
        k = min(range(len(columns)), key=filled.__getitem__)
        x, y = columns[k], filled[k]
        self.text("For KiCad's check: these nets bring power", x + 2, y + 2, 1.5)
        for n, net in enumerate(wanting):
            px, py = self.snap(x + 10 + 22 * (n % 6)), self.snap(y + 14 + 14 * (n // 6))
            self.part(None, "power:PWR_FLAG", f"#FLG{n + 1}", 1, px, py, 0, ((px, py - 5.5), (px, py - 3.6)), "center")
            self.wire(px, py, px, py + GRID)
            self.label(net, px, py + GRID, 90, "right")
        filled[k] += 26


def own_symbols() -> None:
    """The library head.kicad_sym: the two sides of the controller with the names of its pins."""
    shapes = {p.symbol: p.shape for b in load().values() for p in b.parts.values() if p.symbol.startswith("head:")}
    out: list = ["kicad_symbol_lib", ["version", "20241209"], ["generator", Text("electrical/head")]]
    for full, shape in sorted(shapes.items()):
        name = full.split(":")[1]
        frame = ["rectangle", ["start", -8.89, 25.4], ["end", 0, -26.67],
                 ["stroke", ["width", 0.254], ["type", "default"]], ["fill", ["type", "background"]]]
        body = ["symbol", Text(f"{name}_1_1"), frame]
        for contact, words in shape["contacts"].items():
            body.append(["pin", "passive", "line", ["at", 2.54, 24.13 - 2.54 * (int(contact) - 1), 180],
                         ["length", 2.54], ["name", Text(words), font(1.27)], ["number", Text(contact), font(1.27)]])
        fields = {"Reference": "X", "Value": name, "Footprint": shape["footprint"], "Datasheet": "", "Description":
                  "One side of a Raspberry Pi Pico 2 in a strip of sockets"}
        words = [["property", Text(k), Text(v), ["at", 0, 0, 0],
                  font(1.27, *([] if k in ("Reference", "Value") else [["hide", "yes"]]))] for k, v in fields.items()]
        out.append(["symbol", Text(name), ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes"], *words,
                    body])
    (HERE / "head.kicad_sym").write_text(dump(out) + "\n")


def libraries(kind: str, ending: str, home: str, used: set[str]) -> None:
    """Which libraries the two boards use, so that they open on any computer with KiCad 9."""
    rows = [f'\t(lib (name "{name}")(type "KiCad")(uri "${{{"KIPRJMOD" if name == "head" else home}}}/{name}.{ending}")'
            '(options "")(descr ""))' for name in sorted({u.split(":")[0] for u in used} | {"head", *POWER[kind]})]
    (HERE / f"{kind}-lib-table").write_text("\n".join([f"({kind}_lib_table", "\t(version 7)", *rows, ")\n"]))


def main() -> None:
    own_symbols()
    libraries("sym", "kicad_sym", "KICAD9_SYMBOL_DIR", {p.symbol for b in load().values() for p in b.parts.values()})
    libraries("fp", "pretty", "KICAD9_FOOTPRINT_DIR", {p.footprint for b in load().values() for p in b.parts.values()}
              | {"MountingHole:"})
    for board in load().values():
        file = HERE / f"{board.id}.kicad_sch"
        file.write_text(dump(Sheet(board, "A2" if len(board.parts) > 60 else "A3").draw()) + "\n")
        print(file.name)


if __name__ == "__main__":
    main()
