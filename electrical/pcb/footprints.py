# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Footprints: our own ones for the pluggable screw terminals, and what is read out of KiCad's library.

KiCad's library has footprints for the plugs of one maker, with holes that fit only that maker's thin pins. Ours take
the 1.0 mm square pins of the other makers too: hole 1.5 mm at pitch 3.81 mm, 1.7 mm at pitch 5.08 mm. Outline and place
of the pins are the same, so either make fits.
"""

from __future__ import annotations

import os
import re
from functools import lru_cache
from pathlib import Path

from electrical.boards import types
from electrical.pcb.project import BOARD
from electrical.pcb.sexpr import Quoted as Q
from electrical.pcb.sexpr import dump, every, get, parse

HERE = Path(__file__).parent
OWN = HERE / "library" / "TR-E.pretty"

# pitch: hole, pad, how far the body goes back from the pins, where the printed line behind it is, how far the body goes
# forward, how far it goes beyond the last pin without and with flange, and the name of the 3D model in KiCad's library
PLUGS = {
    3.81: {"drill": 1.5, "pad": (2.4, 3.6), "back": 1.2, "line": 2.15, "front": 8.0, "plain": 2.6, "flange": 7.1,
           "model": "Connector_Phoenix_MC.3dshapes/PhoenixContact_MC_1,5_{n}-{g}-3.81_1x{n:02d}_P3.81mm_Horizontal"},
    5.08: {"drill": 1.7, "pad": (2.9, 4.0), "back": 2.0, "line": 2.35, "front": 10.0, "plain": 2.54, "flange": 7.62,
           "model": "Connector_Phoenix_MSTB.3dshapes/PhoenixContact_MSTB_2,5_{n}-{g}-5,08_1x{n:02d}_P5.08mm_Horizontal"}
}
OVERHANG = 0.3                      # mm, the front of a plug stands over the edge of the board
TOOLING = "ToolingHole_1.152mm"


def plug_name(kind: str) -> str:
    return kind.replace("PLUG-", "Plug_").replace("F-", "mm_flange_").replace("-", "mm_")


def plug_footprint(kind: str) -> list:
    """The half of a pluggable terminal that is soldered to the board. Pin 1 at the origin, the plug comes from +y."""
    t = types()[kind]
    p, n, pitch = PLUGS[t["pitch"]], t["poles"], t["pitch"]
    side = p["flange"] if t["flange"] else p["plain"]
    x1, x2, y1, y2 = -side, (n - 1) * pitch + side, -p["back"], p["front"]
    name = plug_name(kind)

    def line(layer: str, width: float, *points: tuple[float, float]) -> list:
        return [["fp_line", ["start", *a], ["end", *b], ["stroke", ["width", width], ["type", "solid"]],
                 ["layer", Q(layer)]] for a, b in zip(points, points[1:])]

    def text(what: str, value: str, y: float, layer: str) -> list:
        return ["property", Q(what), Q(value), ["at", (n - 1) * pitch / 2, y, 0], ["layer", Q(layer)],
                ["effects", ["font", ["size", 1, 1], ["thickness", 0.15]]]]
    s, edge, back = 0.12, y2 - OVERHANG - 0.25, -p["line"]
    out = ["footprint", Q(name), ["version", "20241229"], ["generator", Q("electrical.pcb")], ["layer", Q("F.Cu")],
           ["descr", Q(f"Pluggable screw terminal, half on the board, {n} poles, pitch {pitch} mm, lying"
                       + (", with threaded flange" if t["flange"] else ""))],
           text("Reference", "REF**", back - 1.8, "F.SilkS"), text("Value", name, y2 + 1.5, "F.Fab"),
           ["attr", "through_hole"],
           *line("F.Fab", 0.1, (x1, y1), (x2, y1), (x2, y2), (x1, y2), (x1, y1)),
           *line("F.SilkS", 0.12, (x1 - s, edge), (x1 - s, back), (x2 + s, back), (x2 + s, edge)),
           *line("F.CrtYd", 0.05, (x1 - 0.5, back - 0.25), (x2 + 0.5, back - 0.25), (x2 + 0.5, y2 + 0.5),
                 (x1 - 0.5, y2 + 0.5), (x1 - 0.5, back - 0.25)),
           ["fp_poly", ["pts", ["xy", 0, back - 0.2], ["xy", -0.6, back - 1], ["xy", 0.6, back - 1]],
            ["stroke", ["width", 0.1], ["type", "solid"]], ["fill", "yes"], ["layer", Q("F.SilkS")]]]
    for i in range(n):
        out.append(["pad", Q(str(i + 1)), "thru_hole", "roundrect" if i == 0 else "oval", ["at", i * pitch, 0],
                    ["size", *p["pad"]], ["drill", p["drill"]], ["layers", Q("*.Cu"), Q("*.Mask")],
                    ["remove_unused_layers", "no"], *([["roundrect_rratio", 0.1]] if i == 0 else [])])
    model = p["model"].format(n=n, g="GF" if t["flange"] else "G") + ("_ThreadedFlange" if t["flange"] else "")
    out.append(["model", Q("${KICAD9_3DMODEL_DIR}/" + model + ".stpZ"), ["offset", ["xyz", 0, 0, 0]],
                ["scale", ["xyz", 1, 1, 1]], ["rotate", ["xyz", 0, 0, 0]]])
    return out


def tooling_hole() -> list:
    """A hole for a pin of the assembler's machine, as JLCPCB describes it: 1.152 mm, the lacquer 0.148 mm back."""
    def text(what: str, value: str, y: float) -> list:
        return ["property", Q(what), Q(value), ["at", 0, y, 0], ["layer", Q("F.Fab")],
                ["effects", ["font", ["size", 1, 1], ["thickness", 0.15]]]]
    return ["footprint", Q(TOOLING), ["version", "20241229"], ["generator", Q("electrical.pcb")], ["layer", Q("F.Cu")],
            ["descr", Q("Hole 1.152 mm for the machine that fits the parts, not plated")],
            text("Reference", "REF**", -2), text("Value", TOOLING, 2),
            ["attr", "exclude_from_pos_files", "exclude_from_bom"],
            ["fp_circle", ["center", 0, 0], ["end", 1, 0], ["stroke", ["width", 0.05], ["type", "solid"]],
             ["fill", "no"], ["layer", Q("F.CrtYd")]],
            ["pad", Q(""), "np_thru_hole", "circle", ["at", 0, 0], ["size", 1.152, 1.152], ["drill", 1.152],
             ["layers", Q("*.Cu"), Q("*.Mask")], ["solder_mask_margin", 0.148]]]


def own_footprints() -> dict[str, list]:
    plugs = {plug_name(kind): plug_footprint(kind) for kind, t in types().items() if t["kind"] == "plug"}
    return {**plugs, TOOLING: tooling_hole()}


def footprint_of(kind: str) -> str:
    """Library and name of the footprint of a type, as KiCad writes it."""
    t = types()[kind]
    return f"TR-E:{plug_name(kind)}" if t["kind"] == "plug" else t["footprint"]


@lru_cache
def on_board() -> dict[str, list]:
    """The footprint of every part as the board file holds it: R101 -> nested lists."""
    text = BOARD.read_text()
    text = text[:text.index("\n\t(segment")]                    # the tracks and areas behind it take long to read
    nodes = [parse(block) for block in re.split(r"\n\t(?=\(footprint )", text)[1:]]
    return {next(p[2] for p in every(n, "property") if p[1] == "Reference"): n for n in nodes}


def turned_back(node: list) -> list:
    """A footprint out of the board file as it is in its library. On the board the pads are turned with the part."""
    turned = float((every(node, "at")[0] + [0])[3])
    out = [[list(k) if isinstance(k, list) else k for k in n] if isinstance(n, list) else n for n in node]
    for at in every(out, "pad", "at"):
        at[3:] = [(float((at + [0])[3]) - turned) % 360]
    return out


@lru_cache
def footprint(name: str) -> list:
    """The footprint as nested lists: ours, KiCad's, or without KiCad the one that the board file holds."""
    library, one = name.split(":")
    if library == "TR-E":
        return own_footprints()[one]
    file = Path(os.environ.get("KICAD9_FOOTPRINT_DIR", "/usr/share/kicad/footprints"), f"{library}.pretty",
                f"{one}.kicad_mod")
    if file.exists():
        return parse(file.read_text())
    return turned_back(next(n for n in on_board().values() if n[1] == name))


@lru_cache
def outline(name: str) -> tuple[float, float, float, float]:
    """The space that a footprint keeps for itself, before it is turned: x1, y1, x2, y2."""
    points = []
    for shape in ("fp_line", "fp_rect", "fp_poly", "fp_circle", "fp_arc"):
        for node in every(footprint(name), shape):
            if get(node, "layer") != "F.CrtYd":
                continue
            some = [tuple(map(float, p[1:3])) for key in ("start", "end", "mid") for p in every(node, key)]
            some += [tuple(map(float, p[1:3])) for p in every(node, "pts", "xy")]
            if shape == "fp_circle":
                (cx, cy), (ex, ey) = (tuple(map(float, every(node, k)[0][1:3])) for k in ("center", "end"))
                r = ((cx - ex) ** 2 + (cy - ey) ** 2) ** 0.5
                some = [(cx - r, cy - r), (cx + r, cy + r)]
            points += some
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


@lru_cache
def pads(name: str) -> tuple[dict, ...]:
    return pads_in(footprint(name))


def pads_in(footprint_: list) -> tuple[dict, ...]:
    """Number, place, size, shape and hole of every pad."""
    out = []
    for node in every(footprint_, "pad"):
        at = [float(x) for x in every(node, "at")[0][1:]]
        out.append({"number": str(node[1]), "x": at[0], "y": at[1], "turn": at[2] % 360 if len(at) > 2 else 0.0,
                    "size": tuple(float(x) for x in every(node, "size")[0][1:]), "kind": node[2], "shape": node[3],
                    "drill": float(every(node, "drill")[0][1]) if every(node, "drill") and
                    every(node, "drill")[0][1] != "oval" else 0.0})
    return tuple(out)


def library_files() -> dict[Path, str]:
    """The files of our own footprints: path and content."""
    return {OWN / f"{name}.kicad_mod": dump(node) + "\n" for name, node in own_footprints().items()}


def write_library() -> None:
    OWN.mkdir(parents=True, exist_ok=True)
    for path, content in library_files().items():
        path.write_text(content)
