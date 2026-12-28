# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Writes the schematic and its library of symbols for KiCad.

    python -m electrical.pcb.schematic

boards.yaml says what is joined, parts.yaml which part it is, drawing.yaml where it stands. The first sheet holds the
two halves of the board as two sheets. Each has its own names of nets: the 0V of the controller is not the 0V of the
supervisor.
"""

from __future__ import annotations

import re
import textwrap

from electrical.boards import load_boards, types
from electrical.pcb.drawing import NOTE, SIDES, TEXT, Placed, Sheet, sheets, shown_value, turned
from electrical.pcb.footprints import footprint_of, write_library
from electrical.pcb.project import (ADDRESS, CREDIT, DATE, HERE, LICENSE, NAME, REVISION, SCHEMATIC, SHEETS, TITLE,
                                    identity, write_project)
from electrical.pcb.sexpr import Quoted as Q
from electrical.pcb.sexpr import dump
from electrical.pcb.symbols import DOWN, LEFT, RIGHT, UP, Pin, Symbol, Unit, library

LIBRARY = HERE / "library" / "TR-E.kicad_sym"
FORMAT = [["version", "20250114"], ["generator", Q("eeschema")], ["generator_version", Q("9.0")]]
ANGLE = {RIGHT: 0, UP: 90, LEFT: 180, DOWN: 270}
PREFIX = {"resistor": "R", "ceramic": "C", "tantalum": "C", "electrolytic": "C", "ptc": "F", "plug": "J", "socket": "J",
          "header": "J", "socket strip": "J", "mosfet": "Q", "bjt": "Q", "switch": "Q", "thyristor": "Q",
          "dip switch": "S"}


def clean(name: str) -> str:
    """A name that KiCad takes for a symbol."""
    return re.sub(r"[^\w+-]", "_", name)


def font(size: float = TEXT, justify: str = "", bold: bool = False, hide: bool = False) -> list:
    return ["effects", ["font", ["size", size, size], *([["bold", "yes"]] if bold else [])],
            *([["justify", *justify.split()]] if justify else []), *([["hide", "yes"]] if hide else [])]


def stroke(width: float = 0.2) -> list:
    return ["stroke", ["width", width], ["type", "default"]]


def fields(symbol: Symbol) -> dict[str, str]:
    """What a symbol knows about its part, and hands on to the parts list."""
    if not symbol.kind:
        test = symbol.name == "TestPoint"
        return {"Value": symbol.name, "Footprint": "TestPoint:TestPoint_THTPad_D2.0mm_Drill1.0mm" if test else "",
                "Datasheet": "",
                "Description": "Hole for the tip of a meter" if test else "This net gets its supply from outside"}
    t = types()[symbol.kind]
    return {"Value": shown_value(symbol.kind), "Footprint": footprint_of(symbol.kind), "Datasheet": "",
            "Description": f"{t['kind']}, {shown_value(symbol.kind)}",
            "Manufacturer": t["maker"], "MPN": str(t["number"]), "LCSC": t.get("lcsc", "")}


def shapes(u: Unit, name: str) -> list:
    """The drawing of a unit, y up as in a library."""
    p = lambda x, y: ["xy", x, -y if y else 0]                                                             # noqa: E731
    out: list = ["symbol", Q(name)]
    out += [["rectangle", ["start", x1, -y1], ["end", x2, -y2], stroke(0.254), ["fill", ["type", "background"]]]
            for x1, y1, x2, y2 in u.boxes]
    out += [["polyline", ["pts", *(p(*q) for q in line)], stroke(0.254), ["fill", ["type", "none"]]]
            for line in u.lines]
    out += [["polyline", ["pts", *(p(*q) for q in area)], stroke(0.0), ["fill", ["type", "outline"]]]
            for area in u.areas]
    out += [["circle", ["center", x, -y], ["radius", r], stroke(0.254), ["fill", ["type", "none"]]]
            for x, y, r in u.circles]
    out += [["text", Q(text), ["at", x, -y, 0], font(size)] for x, y, text, size in u.texts]
    for pin in u.pins:
        out.append(["pin", pin.kind, "line", ["at", pin.x, -pin.y if pin.y else 0, ANGLE[(-pin.way[0], -pin.way[1])]],
                    ["length", pin.length], ["name", Q(pin.shown or pin.name), font()],
                    ["number", Q(pin.number), font()]])
    return out


def library_symbol(symbol: Symbol, prefix: str = "") -> list:
    name = clean(symbol.name)
    pins = [pin for u in symbol.units for pin in u.pins]
    plain = len(pins) <= 2                              # two pins need no numbers
    kind = types()[symbol.kind]["kind"] if symbol.kind else ""
    letter = {"TestPoint": "TP", "PWR_FLAG": "#FLG"}.get(symbol.name) or PREFIX.get(kind) or (
        "D" if {"A", "K"} <= {pin.name for pin in pins} and kind != "reference" else "U")
    flag, test = letter == "#FLG", letter == "TP"
    out = ["symbol", Q(prefix + name)]
    if flag:
        out.append(["power"])
    if plain:
        out.append(["pin_numbers", ["hide", "yes"]])
    out.append(["pin_names", ["offset", 0.6], *([] if any(pin.shown for pin in pins) else [["hide", "yes"]])])
    out += [["exclude_from_sim", "no"], ["in_bom", "no" if flag or test else "yes"],
            ["on_board", "no" if flag else "yes"]]
    (rx, ry), (vx, vy) = symbol.units[0].names
    out.append(["property", Q("Reference"), Q(letter), ["at", rx, -ry, 0], font(hide=flag)])
    for key, value in fields(symbol).items():
        out.append(["property", Q(key), Q(value), ["at", vx, -vy, 0],
                    font(hide=key != "Value" or kind in ("plug", "socket strip"))])
    out += [shapes(u, f"{name}_{n}_1") for n, u in enumerate(symbol.units, 1)]
    return [*out, ["embedded_fonts", "no"]]


def text_way(p: Placed, side: str) -> tuple[int, str]:
    """KiCad turns the texts of a symbol with the symbol. The angle and side to store, so that a text stands upright."""
    wanted = {"left": RIGHT, "right": LEFT, "middle": RIGHT}[side]
    for angle, ways in ((0, {"left": (1, 0), "right": (-1, 0)}), (90, {"left": (0, -1), "right": (0, 1)})):
        for name, way in ways.items():
            if turned(way, p.side, p.flip) == wanted:
                return angle, "" if side == "middle" else name
    raise AssertionError


def placed(p: Placed, number: str) -> list:
    sheet = SHEETS[number]
    angle = ANGLE[SIDES[p.side]]
    own = [p.unit] if p.unit else []
    out: list = ["symbol", ["lib_id", Q(f"TR-E:{clean(p.symbol.name)}")], ["at", p.x, p.y, angle]]
    if p.flip:
        out.append(["mirror", "x" if angle in (0, 180) else "y"])
    flag, test = p.part[0] == "#", p.part.startswith("TP")
    out += [["unit", p.unit + 1], ["exclude_from_sim", "no"], ["in_bom", "no" if flag or test else "yes"],
            ["on_board", "no" if flag else "yes"], ["dnp", "no"], ["uuid", Q(identity("symbol", p.part, *own))]]
    at = {name: (x, y, side) for name, (x, y, _, side) in zip(("Reference", "Value"), [] if flag else p.names())}
    kind = types()[p.symbol.kind]["kind"] if p.symbol.kind else ""
    values = {"Reference": p.part, **fields(p.symbol)}
    if test:
        values["Value"] = p.value
    for key, value in values.items():
        x, y, side = at.get(key, (p.x, p.y, "middle"))
        turn, justify = text_way(p, side)
        hide = key not in at or key == "Value" and kind in ("plug", "socket strip")
        out.append(["property", Q(key), Q(value), ["at", x, y, turn], font(justify=justify, hide=hide)])
    out += [["pin", Q(pin.number), ["uuid", Q(identity("pin", p.part, pin.number))]]
            for u in p.symbol.units for pin in u.pins
            ] if not flag else [["pin", Q("1"), ["uuid", Q(identity("pin", number, p.part))]]]
    out.append(["instances", ["project", Q(NAME), ["path", Q(f"/{identity('root')}/{identity('sheet', sheet)}"),
                                                   ["reference", Q(p.part)], ["unit", p.unit + 1]]]])
    return out


def head(paper: str, title: str, comment: str) -> list:
    return [["paper", Q(paper)], ["title_block", ["title", Q(title)], ["date", Q(DATE)], ["rev", Q(REVISION)],
                                  ["company", Q(CREDIT)], ["comment", 1, Q(ADDRESS)],
                                  ["comment", 2, Q(f"License {LICENSE}")], ["comment", 3, Q(comment)]]]


def text(x: float, y: float, what: str, size: float, bold: bool, *key: object) -> list:
    return ["text", Q(what), ["exclude_from_sim", "no"], ["at", x, y, 0], font(size, "left", bold),
            ["uuid", Q(identity(*key))]]


def sub_sheet(s: Sheet) -> str:
    number, name = s.board.number, SHEETS[s.board.number]
    key = lambda *what: ["uuid", Q(identity(name, *what))]                                                 # noqa: E731
    used = {p.symbol.name: p.symbol for p in s.parts}
    out: list = ["kicad_sch", *FORMAT, ["uuid", Q(identity("file", name))],
                 *head(s.paper, f"{number} {s.board.data['name']}",
                       "Made from electrical/boards.yaml. Change it there, not here"),
                 ["lib_symbols", *(library_symbol(used[k], "TR-E:") for k in sorted(used))]]
    out += [["rectangle", ["start", x1, y1], ["end", x2, y2], stroke(0.15), ["fill", ["type", "none"]], key("frame", n)]
            for n, (x1, y1, x2, y2) in enumerate(s.frames)]
    out += [text(x, y, what, size, bold, name, "text", n) for n, (x, y, what, size, bold) in enumerate(s.texts)]
    out += [["junction", ["at", x, y], ["diameter", 0], ["color", 0, 0, 0, 0], key("dot", n)]
            for n, (x, y) in enumerate(s.dots)]
    out += [["no_connect", ["at", x, y], key("open", n)] for n, (x, y) in enumerate(s.open_pins)]
    out += [["polyline", ["pts", *(["xy", *p] for p in line)], stroke(), ["fill", ["type", "none"]], key("line", n)]
            for n, line in enumerate(s.lines)]
    out += [["wire", ["pts", ["xy", *a], ["xy", *b]], stroke(0), key("wire", n)] for n, (a, b) in enumerate(s.wires)]
    for n, (net, at, side) in enumerate(s.labels):
        angle = ANGLE[SIDES[side]]
        out.append(["label", Q(net), ["at", *at, angle], font(TEXT, "right bottom" if angle >= 180 else "left bottom"),
                    key("label", n)])
    out += [placed(p, number) for p in sorted(s.parts, key=lambda p: (p.part, p.unit))]
    return dump([*out, ["embedded_fonts", "no"]]) + "\n"


INTRODUCTION = """\
One printed circuit board with two circuits that share nothing but the plate they stand on. Their 0 V, 5 V and 24 V
meet only in the wires of the box. So a short circuit, a wrong chip or a program that hangs on one half leaves the
other half alone.

controller: carries the Teensy 4.1, which runs the program. It talks to the drives over three CAN lines, reads the
sensors, and sends two signals to the other half: HB, a heartbeat that changes in every pass of the program, and PERMIT.

supervisor: has no program. It holds the coil of K3 only while the heartbeat beats and the permit is there, and it lets
K2 close only when the 48 V bus is charged. It takes both away when the voltage gets too high.

The emergency stop does not need this board. It opens the contactors through the stop relay and its own wires.

These sheets are written by a program from electrical/boards.yaml. Whoever changes a value changes it there and runs
python -m electrical.pcb.schematic and python -m electrical.pcb.board, then python -m electrical.pcb.check."""


def root() -> str:
    out: list = ["kicad_sch", *FORMAT, ["uuid", Q(identity("root"))],
                 *head("A4", f"{NAME} {TITLE}", "Made from electrical/boards.yaml. Change it there, not here"),
                 ["lib_symbols"]]
    y = 24.0
    for n, line in enumerate(INTRODUCTION.split("\n")):
        out.append(text(20, y, line, NOTE, False, "root", "text", n)) if line else None
        y += 3 if line else 1.6
    for n, (number, name) in enumerate(SHEETS.items(), 1):
        x, top, w, h = 20.32 + (n - 1) * 91.44, 101.6, 76.2, 25.4
        about = {"controller": "Teensy, CAN, sensors, lamps, lights",
                 "supervisor": "watchdog and limits, no program"}[name]
        out += [text(x + 4, top + 9, f"{number} {load_boards()[number].data['name']}", 2.2, True, "root", name, "a"),
                text(x + 4, top + 15, about, NOTE, False, "root", name, "b"),
                ["sheet", ["at", x, top], ["size", w, h], ["exclude_from_sim", "no"], ["in_bom", "yes"],
                 ["on_board", "yes"], ["dnp", "no"],
                 stroke(0.254), ["fill", ["color", 0, 0, 0, 0.0]], ["uuid", Q(identity("sheet", name))],
                 ["property", Q("Sheetname"), Q(name), ["at", x, top - 0.7, 0], font(TEXT, "left bottom")],
                 ["property", Q("Sheetfile"), Q(f"{name}.kicad_sch"), ["at", x, top + h + 0.6, 0],
                  font(TEXT, "left top")],
                 ["instances", ["project", Q(NAME), ["path", Q(f"/{identity('root')}"), ["page", Q(str(n + 1))]]]]]]
    out.append(["sheet_instances", ["path", Q("/"), ["page", Q("1")]]])
    return dump([*(o for o in out if o is not None), ["embedded_fonts", "no"]]) + "\n"


def texts() -> dict[Path, str]:
    """Every file of the schematic: path and content."""
    out = {SCHEMATIC: root(), **{HERE / f"{SHEETS[n]}.kicad_sch": sub_sheet(s) for n, s in sheets().items()}}
    out[LIBRARY] = dump(["kicad_symbol_lib", ["version", "20241209"], ["generator", Q("electrical.pcb")],
                         ["generator_version", Q("9.0")],
                         *(library_symbol(s) for s in sorted(library(), key=lambda s: s.name))]) + "\n"
    out[HERE / "sym-lib-table"] = table("sym_lib_table", "TR-E.kicad_sym", "Symbols of this board")
    out[HERE / "fp-lib-table"] = table("fp_lib_table", "TR-E.pretty", "Footprints of the pluggable screw terminals")
    return out


def table(kind: str, file: str, about: str) -> str:
    return (f'({kind}\n  (version 7)\n  (lib (name "TR-E")(type "KiCad")(uri "${{KIPRJMOD}}/library/{file}")'
            f'(options "")(descr "{about}"))\n)\n')


def main() -> int:
    write_project()
    write_library()
    LIBRARY.parent.mkdir(exist_ok=True)
    for path, content in texts().items():
        path.write_text(content)
        print("wrote", path.relative_to(HERE))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
