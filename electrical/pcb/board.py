# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Writes the printed circuit board from boards.yaml, parts.yaml, layout.yaml and routes.txt.

    python -m electrical.pcb.board            write TR-E-101-102.kicad_pcb
    python -m electrical.pcb.board --route    lay the tracks again that layout.yaml does not name (needs a C++ compiler)

layout.yaml says where each part sits and lays the tracks that matter: supply, 0 V, the outputs of the supervisor, CAN.
routes.txt holds the others as the router left them, so nobody needs the router to make the same board again.
"""

from __future__ import annotations

import itertools
import math
import re
import sys
import tempfile
from collections.abc import Iterable, Iterator
from pathlib import Path

from electrical.boards import Board, load_boards, types
from electrical.pcb.drawing import shown_value
from electrical.pcb.footprints import PLUGS, TOOLING, footprint, footprint_of, outline, pads
from electrical.pcb.project import (ADDRESS, BOARD, CREDIT, DATE, HERE, LICENSE, NAME, REVISION, SHEETS, TITLE,
                                    identity, layout,
                                    net_name, open_pads, pad_nets, project_text, rules, run, tool, write_project)
from electrical.pcb.sexpr import Quoted as Q
from electrical.pcb.sexpr import dump

ORIGIN = (60.0, 45.0)               # upper left corner of the board on the drawing sheet, mm
LAYERS = ("F.Cu", "In1.Cu", "In2.Cu", "B.Cu")
TEST_POINT = "TestPoint:TestPoint_THTPad_D2.0mm_Drill1.0mm"
HOLE = "MountingHole:MountingHole_3.2mm_M3"
FIDUCIAL = "Fiducial:Fiducial_1mm_Mask2mm"
VIA = (0.6, 0.3)
FIDUCIAL_ROOM = 1.2                 # mm around the middle of a mark for the machine
HEAD = 3.3                          # mm, no copper outside this far around a screw: its head may scratch the lacquer
ROUTES = HERE / "routes.txt"
Point = tuple[float, float]


def turn(x: float, y: float, degrees: float) -> Point:
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return x * c + y * s, y * c - x * s


def on_sheet(p: Iterable[float]) -> Point:
    x, y = p
    return round(x + ORIGIN[0], 4), round(y + ORIGIN[1], 4)


def fitted() -> dict[str, tuple[str, str, str]]:
    """Everything with a footprint: part -> (number of its half, type or "", name of the footprint)."""
    out = {}
    for number, b in load_boards().items():
        out |= {i: (number, t["type"], footprint_of(t["type"])) for i, t in b.fitted().items()}
        out |= {i: (number, "", TEST_POINT) for i in b.test_points}
    return out


def pad_places() -> dict[str, tuple[Point, tuple[float, float], str]]:
    """Every pad on the board. R101.1 -> place, size as it is, "smd" or "thru_hole". Of two with one name the first."""
    out = {}
    for i, (_, _, name) in fitted().items():
        x, y, a = layout()["places"][i]
        for p in pads(name):
            px, py = turn(p["x"], p["y"], a)
            size = p["size"][::-1] if round((a + p["turn"]) / 90) % 2 else p["size"]
            out.setdefault(f"{i}.{p['number']}", ((x + px, y + py), size, p["kind"]))
    return out


# --- parts -----------------------------------------------------------------------------------------------------------

def text_item(kind: list, value: str, at: Point, angle: float, layer: str, size: float, key: tuple, justify: str = "",
              thick: float | None = None) -> list:
    effects = ["effects", ["font", ["size", size, size], ["thickness", thick or round(max(0.15, size * 0.15), 3)]]]
    sides = [*([justify] if justify else []), *(["mirror"] if layer.startswith("B.") else [])]
    return [*kind, Q(value), ["at", *at, angle], ["layer", Q(layer)], ["uuid", Q(identity(*key))],
            effects + ([["justify", *sides]] if sides else [])]


def placed(i: str, name: str, at: list[float], nets: dict[str, str], value: str, label: tuple[Point, float, str] | None,
           attributes: tuple[str, ...] = (), path: str = "", sheet: str = "",
           fields: dict[str, str] | None = None) -> list:
    """A footprint of the library on the board."""
    x, y, a = at
    out: list = ["footprint", Q(name), ["layer", Q("F.Cu")], ["uuid", Q(identity(i))], ["at", *on_sheet((x, y)), a]]
    out += [n for n in footprint(name) if isinstance(n, list) and n[0] in ("descr", "tags")]
    where, angle, justify = label or ((0, 0), 0, "")
    out.append(text_item(["property", Q("Reference")], i, where, angle, "F.SilkS", 0.8, (i, "reference"), justify))
    if label is None:
        out[-1].insert(5, ["hide", "yes"])
    for field, content in {"Value": value, **(fields or {})}.items():
        out.append(text_item(["property", Q(field)], content, (0, 0), 0, "F.Fab", 0.8, (i, field)))
        out[-1].insert(5, ["hide", "yes"])
    if path:
        out += [["path", Q(path)], ["sheetname", Q(f"/{sheet}/")], ["sheetfile", Q(f"{sheet}.kicad_sch")]]
    kind = next((n[1] for n in footprint(name) if isinstance(n, list) and n[0] == "attr"), "")
    out.append(["attr", *([kind] if kind in ("smd", "through_hole") else []), *attributes])
    counts: dict[str, int] = {}
    for node in footprint(name):
        if not isinstance(node, list) or node[0] in ("version", "generator", "generator_version", "layer", "descr",
                                                     "tags", "property", "attr", "uuid", "embedded_fonts"):
            continue
        node = [list(n) if isinstance(n, list) else n for n in node]
        counts[node[0]] = n = counts.get(node[0], 0) + 1
        if node[0] in ("pad", "fp_text"):
            spot = next(k for k in node if isinstance(k, list) and k[0] == "at")
            own = float(spot[3]) if len(spot) > 3 else 0.0
            spot[3:] = [round((own + a) % 360, 3)]
        if node[0] == "pad" and node[1] in nets:
            node.append(["net", nets[node[1]]])
            node.append(["pintype", Q("passive")])
            if name == TEST_POINT:
                node.append(["zone_connect", 2])        # nobody solders here, so the area may touch it all around
        if node[0] != "model":
            node = [k for k in node if not (isinstance(k, list) and k[0] in ("uuid", "tstamp"))]
            node.append(["uuid", Q(identity(i, node[0], n))])
        out.append(node)
    return out


# --- names beside the parts -------------------------------------------------------------------------------------------

class Free:
    """Finds room for the names of the parts on the silkscreen."""

    def __init__(self) -> None:
        self.boxes: list[tuple[float, float, float, float]] = []

    def take(self, x1: float, y1: float, x2: float, y2: float) -> None:
        self.boxes.append((min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)))

    def is_free(self, x1: float, y1: float, x2: float, y2: float) -> bool:
        w, h = layout()["board"]["width"], layout()["board"]["height"]
        return x1 > 0.6 and y1 > 0.6 and x2 < w - 0.6 and y2 < h - 0.6 and not any(
            x1 < b[2] and x2 > b[0] and y1 < b[3] and y2 > b[1] for b in self.boxes)


LETTERS = {0.476: "!',.:;Iij", 0.524: "l", 0.571: "ft", 0.619: "r", 0.667: "()", 0.762: " *JT_vy", 0.81: "Lksxz",
           0.857: "?AFVYce", 0.905: "Eabdghnopqu", 0.952: "$0123456789SXZ", 1.048: "/HNOQUw", 1.143: "%MWΩ",
           1.238: "&+-=×"}
WIDTH = {letter: width for width, letters in LETTERS.items() for letter in letters}


def text_size(text: str, size: float) -> Point:
    """Width and height of a text in KiCad's own letters."""
    return (sum(WIDTH.get(c, 1.0) for c in text) - 0.05) * size, size * 1.2


def body(i: str) -> tuple[float, float, float, float]:
    """The space of a part on the board."""
    x, y, a = layout()["places"][i]
    o = outline(fitted()[i][2])
    corners = [turn(px, py, a) for px in (o[0], o[2]) for py in (o[1], o[3])]
    return (x + min(c[0] for c in corners), y + min(c[1] for c in corners),
            x + max(c[0] for c in corners), y + max(c[1] for c in corners))


def labels(free: Free) -> dict[str, tuple[Point, float, str]]:
    """Place, angle and side of the name of every part, seen from the part. A part without room gets no name here: the
    drawing in order/ shows all of them."""
    out: dict[str, tuple[Point, float, str]] = {}
    size = 0.8
    space = {i: body(i) for i in fitted() if i[0] != "T"}
    order = sorted(space, key=lambda i: ((space[i][0] - space[i][2]) * (space[i][3] - space[i][1]), i))
    for shifts in ((0,), (0.5, -0.5), (1, -1)):
        for i in order:
            if i in out:
                continue
            x, y, a = layout()["places"][i]
            x1, y1, x2, y2 = space[i]
            w, h = text_size(i, size)
            cx, cy, up = (x1 + x2) / 2, (y1 + y2) / 2, h / 2 + 0.1
            spots = []
            for k in shifts:
                spots += [(cx + k, y1 - up, 0), (cx + k, y2 + up, 0), (x1 - w / 2 - 0.1, cy + k, 0),
                          (x2 + w / 2 + 0.1, cy + k, 0), (x1 - up, cy + k, 90), (x2 + up, cy + k, 90)]
            for tx, ty, angle in spots:
                hw, hh = (h / 2, w / 2) if angle else (w / 2, h / 2)
                if free.is_free(tx - hw, ty - hh, tx + hw, ty + hh):
                    free.take(tx - hw, ty - hh, tx + hw, ty + hh)
                    out[i] = (turn(tx - x, ty - y, -a), angle, "")
                    break
    return out


def terminal_names() -> Iterator[tuple[str, Point, float, str, float]]:
    """The name beside every pole of a plug: text, place, angle, side, size."""
    for b in load_boards().values():
        for j, plug in b.plugs.items():
            x, y, a = layout()["places"][j]
            pitch = types()[plug["type"]]["pitch"]
            size = 1.3 if pitch > 4 and max(map(len, plug["poles"])) < 6 else 1.0
            away = PLUGS[pitch]["line"] + 1.3
            for n, name in enumerate(plug["poles"]):
                px, py = turn(n * pitch, 0, a)
                dx, dy = turn(0, -away, a)
                side = "right" if a in (90, 180) else "left"
                yield name, (x + px + dx, y + py + dy), 0 if a == 90 else 90, side, size


def prints(free: Free) -> list[tuple[str, Point, float, str, float, str]]:
    """Every other text on the silkscreen: text, place, angle, side, size, layer. Takes the room it needs."""
    out = [(*t, "F.SilkS") for t in terminal_names()]
    for b in load_boards().values():
        for i, net in b.test_points.items():
            x, y, _ = layout()["places"][i]
            out.append((net, (x + 1.4, y), 0, "left", 1.0, "F.SilkS") if x < 47 or x > 49 else
                       (net, (x - 1.4, y), 0, "right", 1.0, "F.SilkS"))
        for p in b.parts:
            x, y, _ = layout()["places"].get(p["id"], (0, 0, 0))
            if p["shows"]:
                out.append((p["shows"], (x + 2, y), 0, "left", 1.0, "F.SilkS"))
            if p["kind"] == "header":
                for pin, net in p["pins"].items():
                    text = re.sub(r"^X(?=\d)|^(NECK|TAIL|BACK)_|_EXT$", "", net)
                    out.append((text, (x + 2.54 * (int(pin) - 1), y - 2.4), 0, "",
                                0.9 if len(text) < 3 else 0.8, "F.SilkS"))
    names = {"name": f"{NAME}  {TITLE}", "revision": f"Revision {REVISION}", "credit": CREDIT, "address": ADDRESS,
             "license": LICENSE}
    for text, x, y, angle, side, size, layer in layout()["prints"]:
        for key, value in names.items():
            text = text.replace("{" + key + "}", value)
        out.append((text, (x, y), angle, side, size, layer))
    for text, (x, y), angle, side, size, layer in out:
        if layer == "F.SilkS":
            for n, line in enumerate(text.split("\n")):
                w, h = text_size(line, size)
                along = {"left": (0, w), "right": (-w, 0), "": (-w / 2, w / 2)}[side]
                shift = (n - (text.count("\n")) / 2) * size * 1.62
                if angle:
                    free.take(x - h / 2 + shift, y - along[1], x + h / 2 + shift, y - along[0])
                else:
                    free.take(x + along[0], y - h / 2 + shift, x + along[1], y + h / 2 + shift)
    return out


# --- copper ----------------------------------------------------------------------------------------------------------

def halves(net: str) -> str:
    """The full name of a net in layout.yaml: "5V" alone would be in both halves, "102:5V" names the supervisor's."""
    if ":" in net:
        half, net = net.split(":")
        return net_name(f"TR-E-{half}", net)
    found = [net_name(n, net) for n, b in load_boards().items() if net in b.nets]
    if len(found) != 1:
        raise ValueError(f"layout.yaml: net {net} is in {len(found)} halves. Write 101:{net} or 102:{net}")
    return found[0]


def point(p: str | list[float]) -> Point:
    """A place in layout.yaml: [x, y], or a pad such as R101.1."""
    return pad_places()[p][0] if isinstance(p, str) else (p[0], p[1])


def segment(net: int, layer: str, width: float, a: Point, b: Point, key: tuple) -> list:
    return ["segment", ["start", *on_sheet(a)], ["end", *on_sheet(b)], ["width", width], ["layer", Q(layer)],
            ["net", net], ["uuid", Q(identity(*key))]]


def via(net: int, at: Point, key: tuple, size: tuple[float, float] = VIA) -> list:
    return ["via", ["at", *on_sheet(at)], ["size", size[0]], ["drill", size[1]], ["layers", Q("F.Cu"), Q("B.Cu")],
            ["net", net], ["uuid", Q(identity(*key))]]


def zone(net: int, name: str, layer: str, points: Iterable[Point], priority: int, key: tuple, solid: bool = False,
         spoke: float = 0.4, clearance: float = 0.25) -> list:
    return ["zone", ["net", net], ["net_name", Q(name)], ["layer", Q(layer)], ["uuid", Q(identity(*key))],
            ["hatch", "edge", 0.5], ["priority", priority], ["connect_pads", *(["yes"] if solid else []),
                                                             ["clearance", clearance]],
            ["min_thickness", 0.25], ["filled_areas_thickness", "no"],
            ["fill", "yes", ["thermal_gap", 0.3], ["thermal_bridge_width", spoke], ["smoothing", "fillet"],
             ["radius", 0.3], ["island_removal_mode", 0]],
            ["polygon", ["pts", *(["xy", *on_sheet(p)] for p in points)]]]


def closed(name: str, layers: Iterable[str], points: Iterable[Point]) -> list:
    """An area without copper."""
    return ["zone", ["net", 0], ["net_name", Q("")], ["layers", *(Q(x) for x in layers)], ["uuid", Q(identity(name))],
            ["name", Q(name)], ["hatch", "edge", 0.5], ["connect_pads", ["clearance", 0]],
            ["min_thickness", 0.25], ["filled_areas_thickness", "no"],
            ["keepout", ["tracks", "not_allowed"], ["vias", "not_allowed"], ["pads", "allowed"],
             ["copperpour", "not_allowed"], ["footprints", "allowed"]],
            ["placement", ["enabled", "no"], ["sheetname", Q("")]],
            ["fill", ["thermal_gap", 0.5], ["thermal_bridge_width", 0.5]],
            ["polygon", ["pts", *(["xy", *on_sheet(p)] for p in points)]]]


def rectangle(x1: float, y1: float, x2: float, y2: float) -> list[Point]:
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def routes() -> list[tuple]:
    """The tracks and vias in routes.txt: ("track", net, layer, width, points) or ("via", net, point)."""
    out = []
    for line in ROUTES.read_text().splitlines() if ROUTES.exists() else ():
        if line.startswith("#") or not line.strip():
            continue
        net, what, *numbers = line.split()
        values = [float(n) for n in numbers]
        pairs = list(zip(values[-2:] if what == "via" else values[1::2],
                         values[-1:] if what == "via" else values[2::2]))
        out.append(("via", net, pairs[0]) if what == "via" else ("track", net, what, values[0], pairs))
    return out


def copper(nets: dict[str, int]) -> list[list]:
    """Tracks, vias and filled areas."""
    out = []
    plan = layout()
    for n, (net, layer, width, *points) in enumerate(plan["tracks"]):
        full = halves(net)
        for k, (a, b) in enumerate(zip(points, points[1:])):
            out.append(segment(nets[full], layer, width, point(a), point(b), ("track", n, k)))
    for n, (net, *points) in enumerate(plan["vias"]):
        out += [via(nets[halves(net)], point(p), ("via", n, k)) for k, p in enumerate(points)]
    for n, (what, net, *rest) in enumerate(routes()):
        if what == "via":
            out.append(via(nets[net], rest[0], ("route", n)))
        else:
            layer, width, points = rest
            out += [segment(nets[net], layer, width, a, b, ("route", n, k))
                    for k, (a, b) in enumerate(zip(points, points[1:]))]
    w, h = plan["board"]["width"], plan["board"]["height"]
    left, right = plan["gap"]
    edge = 0.5
    sides = {"TR-E-102": rectangle(edge, edge, left, h - edge), "TR-E-101": rectangle(right, edge, w - edge, h - edge)}
    for number, area in sides.items():
        name = net_name(number, "0V")
        for layer in LAYERS:
            out.append(zone(nets[name], name, layer, area, 0, ("zone", number, layer),
                            spoke=0.8 if "In" in layer else 0.4))
    for n, area in enumerate(plan["areas"]):
        name = halves(area["net"])
        out.append(zone(nets[name], name, area["layer"], [tuple(p) for p in area["points"]], 1, ("area", n),
                        solid=area.get("solid", False), spoke=0.8))
    out.append(closed("gap between the halves", LAYERS, rectangle(left, 0.2, right, h - 0.2)))
    for n, (x, y) in enumerate(plan["holes"], 1):
        ring = [turn(HEAD, 0, k * 15) for k in range(24)]
        out.append(closed(f"head of screw {n}", ("F.Cu", "B.Cu"), [(x + dx, y + dy) for dx, dy in ring]))
    return out


# --- board -----------------------------------------------------------------------------------------------------------

def edge(w: float, h: float, r: float) -> Iterator[list]:
    """The outline with round corners."""
    lines = [((r, 0), (w - r, 0)), ((w, r), (w, h - r)), ((w - r, h), (r, h)), ((0, h - r), (0, r))]
    corners = [((r, 0), (0, r), (r, r)), ((w, r), (w - r, 0), (w - r, r)), ((w - r, h), (w, h - r), (w - r, h - r)),
               ((0, h - r), (r, h), (r, h - r))]
    stroke = ["stroke", ["width", 0.1], ["type", "solid"]]
    for n, (a, b) in enumerate(lines):
        yield ["gr_line", ["start", *on_sheet(a)], ["end", *on_sheet(b)], stroke, ["layer", Q("Edge.Cuts")],
               ["uuid", Q(identity("edge", n))]]
    for n, (a, b, c) in enumerate(corners):
        k = r / math.sqrt(2)
        middle = (c[0] + math.copysign(k, a[0] + b[0] - 2 * c[0]), c[1] + math.copysign(k, a[1] + b[1] - 2 * c[1]))
        yield ["gr_arc", ["start", *on_sheet(a)], ["mid", *on_sheet(middle)], ["end", *on_sheet(b)], stroke,
               ["layer", Q("Edge.Cuts")], ["uuid", Q(identity("corner", n))]]


def slots() -> Iterator[list]:
    """Openings for cable ties, cut like the outline."""
    stroke = ["stroke", ["width", 0.1], ["type", "solid"]]
    for n, (x, y, w, h) in enumerate(layout()["slots"]):
        yield ["gr_rect", ["start", *on_sheet((x - w / 2, y - h / 2))], ["end", *on_sheet((x + w / 2, y + h / 2))],
               stroke, ["fill", "no"], ["layer", Q("Edge.Cuts")], ["uuid", Q(identity("slot", n))]]


def header() -> list[list]:
    names = {"F.Cu": 0, "In1.Cu": 4, "In2.Cu": 6, "B.Cu": 2}
    others = [(9, "F.Adhes"), (11, "B.Adhes"), (13, "F.Paste"), (15, "B.Paste"), (5, "F.SilkS"), (7, "B.SilkS"),
              (1, "F.Mask"), (3, "B.Mask"), (17, "Dwgs.User"), (19, "Cmts.User"), (21, "Eco1.User"), (23, "Eco2.User"),
              (25, "Edge.Cuts"), (27, "Margin"), (31, "F.CrtYd"), (29, "B.CrtYd"), (35, "F.Fab"), (33, "B.Fab")]
    plain = {"F.SilkS": "F.Silkscreen", "B.SilkS": "B.Silkscreen", "F.CrtYd": "F.Courtyard", "B.CrtYd": "B.Courtyard"}
    corner = on_sheet((0, layout()["board"]["height"]))
    return [["version", "20241229"], ["generator", Q("pcbnew")], ["generator_version", Q("9.0")],
            ["general", ["thickness", 1.6], ["legacy_teardrops", "no"]], ["paper", Q("A4")],
            ["title_block", ["title", Q(f"{NAME} {TITLE}")], ["date", Q(DATE)], ["rev", Q(REVISION)],
             ["company", Q(CREDIT)], ["comment", 1, Q(ADDRESS)], ["comment", 2, Q(f"License {LICENSE}")]],
            ["layers", *([names[n], Q(n), "power" if n.startswith("In") else "signal"] for n in LAYERS),
             *([k, Q(n), "user", *([Q(plain[n])] if n in plain else [])] for k, n in others)],
            ["setup", ["pad_to_mask_clearance", 0], ["allow_soldermask_bridges_in_footprints", "no"],
             ["tenting", "front", "back"], ["aux_axis_origin", *corner], ["grid_origin", *corner]]]


def compose() -> str:
    """The board as text."""
    by_pad = {**pad_nets(), **open_pads()}
    nets = {name: n for n, name in enumerate(sorted(set(by_pad.values())), 1)}
    node: list = ["kicad_pcb", *header(), ["net", 0, Q("")], *(["net", n, Q(name)] for name, n in nets.items())]
    free = Free()
    parts = fitted()
    for i, (_, _, name) in parts.items():
        x1, y1, x2, y2 = body(i)
        free.take(x1 - 0.08, y1 - 0.08, x2 + 0.08, y2 + 0.08)
    for x, y in layout()["holes"]:
        free.take(x - 3.5, y - 3.5, x + 3.5, y + 3.5)
    for x, y in layout()["fiducials"] + layout()["tooling"]:
        free.take(x - 1.4, y - 1.4, x + 1.4, y + 1.4)
    for x, y, w, h in layout()["slots"]:
        free.take(x - w / 2 - 0.3, y - h / 2 - 0.3, x + w / 2 + 0.3, y + h / 2 + 0.3)
    for _, _, *points in layout()["lines"]:
        for (x1, y1), (x2, y2) in zip(points, points[1:]):
            free.take(min(x1, x2) - 0.2, min(y1, y2) - 0.2, max(x1, x2) + 0.2, max(y1, y2) + 0.2)
    texts = prints(free)
    names = labels(free)
    boards: dict[str, Board] = load_boards()
    for i, (number, kind, name) in parts.items():
        own = {pad.split(".")[1]: Q(net) for pad, net in by_pad.items() if pad.split(".")[0] == i}
        sheet = SHEETS[number]
        value = shown_value(kind) if kind else boards[number].test_points[i]
        fields = {"MPN": types()[kind].get("number", "")} if kind else {}
        node.append(placed(i, name, layout()["places"][i], {k: [nets[v], v] for k, v in own.items()}, value,
                           names.get(i), ("exclude_from_pos_files", "exclude_from_bom") if not kind else (),
                           f"/{identity('sheet', sheet)}/{identity('symbol', i)}", sheet, fields))
        for pad in node[-1]:
            if isinstance(pad, list) and pad[0] == "pad":
                for k in pad:
                    if isinstance(k, list) and k[0] == "net":
                        k[1:] = k[1]
    for n, (x, y) in enumerate(layout()["holes"], 1):
        node.append(placed(f"H{n}", HOLE, [x, y, 0], {}, "M3", None,
                           ("board_only", "exclude_from_pos_files", "exclude_from_bom")))
    for what, name, places in (("FID", FIDUCIAL, layout()["fiducials"]),
                               ("TOOL", f"TR-E:{TOOLING}", layout()["tooling"])):
        for n, (x, y) in enumerate(places, 1):
            node.append(placed(f"{what}{n}", name, [x, y, 0], {}, name.split(":")[1], None,
                               ("board_only", "exclude_from_pos_files", "exclude_from_bom")))
    plan = layout()["board"]
    node += [*edge(plan["width"], plan["height"], plan["corner"]), *slots()]
    for n, (text, at, angle, side, size, layer) in enumerate(texts):
        node.append(text_item(["gr_text"], text, on_sheet(at), angle, layer, size, ("print", n), side))
    for n, (layer, width, *points) in enumerate(layout()["lines"]):
        node += [["gr_line", ["start", *on_sheet(a)], ["end", *on_sheet(b)],
                  ["stroke", ["width", width], ["type", "solid"]],
                  ["layer", Q(layer)], ["uuid", Q(identity("line", n, k))]]
                 for k, (a, b) in enumerate(zip(points, points[1:]))]
    node += copper(nets)
    return dump(node) + "\n"


FILL = """
import sys, pcbnew
board = pcbnew.LoadBoard(sys.argv[1])
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
board.Save(sys.argv[1])
"""


def steady(text: str) -> str:
    """KiCad gives a few hidden texts a new random id each time. Here they get one that stays."""
    count = itertools.count()
    return re.sub(r'(?<=\(uuid ")[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[0-9a-f-]{17}',
                  lambda _: identity("KiCad", next(count)), text)


def finished() -> str:
    """The board file as KiCad saves it once it has filled the areas. KiCad looks for its rules beside the board."""
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder, BOARD.name)
        file.write_text(compose())
        file.with_suffix(".kicad_pro").write_text(project_text())
        file.with_suffix(".kicad_dru").write_text(rules())
        run(tool("python"), "-c", FILL, file)
        return steady(file.read_text())


def main() -> int:
    if "--route" in sys.argv:
        from electrical.pcb.router import route
        route()
    write_project()
    BOARD.write_text(finished())
    print(f"wrote {BOARD.name}: {len(fitted())} parts")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
