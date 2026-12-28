# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""boards.py: a circuit board with all its parts as nets of triangles, one net for each color, from a KiCad file.

Needs the CAD programs and KiCad's library of 3D shapes, which comes with KiCad 9. KICAD9_3DMODEL_DIR names its folder.
Tracks and printed words are not drawn. Units: millimeters. A board lies in its own frame: the middle of its outline at
zero, x to the right and y up as in KiCad's window, z = 0 on its lower face.
"""
import gzip
import os
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np
from electrical.head.kicad_text import every, first, parse

LIBRARY = Path(os.environ.get("KICAD9_3DMODEL_DIR", "/usr/share/kicad/3dmodels"))
MASK, THICK = "#1b4a33", 1.2                    # color of the lacquer, and mm
METALS = {"#d2d1c7", "#dbbc7f"}                 # pins of tin and of gold in KiCad's library
TALL = {"Connector": (6.0, "#e4e3cf"), "Button": (2.5, "#262525"), "Fuse": (1.5, "#5f7f4a")}     # mm, for stand_in()


def there():
    return LIBRARY.is_dir()


def name_of(red, green, blue):
    """Red, green and blue from 0 to 1, as light adds up, as the usual #rrggbb. Metals say so."""
    parts = [12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055 for c in (red, green, blue)]
    text = "#" + "".join(f"{round(255 * min(max(c, 0), 1)):02x}" for c in parts)
    metal = any(max(abs(int(text[k:k + 2], 16) - int(m[k:k + 2], 16)) for k in (1, 3, 5)) <= 3 for m in METALS)
    return text + " metal" if metal else text


@lru_cache
def shape(path):
    """One part of KiCad's library: a list of (color, points, triangles)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

    document, reader = TDocStd_Document(TCollection_ExtendedString("a part")), STEPCAFControl_Reader()
    reader.SetColorMode(True)
    with tempfile.NamedTemporaryFile(suffix=".step") as file:
        file.write(gzip.decompress(path.read_bytes()) if path.suffix == ".stpZ" else path.read_bytes())
        file.flush()
        reader.ReadFile(file.name)
    reader.Transfer(document)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(document.Main())

    def color(of):
        found = Quantity_Color()
        for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if colors.GetColor(of, kind, found):
                return name_of(found.Red(), found.Green(), found.Blue())
        return None

    def every_one(of, kind):
        look = TopExp_Explorer(of, kind)
        while look.More():
            yield look.Current()
            look.Next()

    free, found = TDF_LabelSequence(), []
    shapes.GetFreeShapes(free)
    for k in range(1, free.Length() + 1):
        whole = shapes.GetShape_s(free.Value(k))
        BRepMesh_IncrementalMesh(whole, 0.04, False, 0.35)
        for solid in every_one(whole, TopAbs_SOLID):
            for face in every_one(solid, TopAbs_FACE):
                way = TopLoc_Location()
                net = BRep_Tool.Triangulation_s(TopoDS.Face_s(face), way)
                if net is None:
                    continue
                move = way.Transformation()
                points = [net.Node(n).Transformed(move) for n in range(1, net.NbNodes() + 1)]
                corners = np.array([net.Triangle(n).Get() for n in range(1, net.NbTriangles() + 1)]) - 1
                if face.Orientation() == TopAbs_REVERSED:
                    corners = corners[:, ::-1]
                found.append((color(face) or color(solid) or color(whole) or "#808080",
                              np.array([(p.X(), p.Y(), p.Z()) for p in points]), corners))
    return found


def box(size, at):
    """at: the middle of its lower face."""
    import cadquery as cq

    solid = cq.Workplane("XY").box(*size, centered=(True, True, False)).translate(at)
    points, triangles = solid.val().tessellate(0.05)
    return np.array([p.toTuple() for p in points]), np.array(triangles)


def stand_in(part):
    """A box as long and wide as the outline that KiCad draws, for a part whose shape the library does not have."""
    ends = np.array([[float(v) for v in first(line, end)[1:3]] for line in every(part, "fp_line")
                     if first(line, "layer")[1] == "F.Fab" for end in ("start", "end")])
    (x, y), (more_x, more_y) = ends.min(0), ends.max(0)
    tall, color = next(TALL[kind] for kind in TALL if part[1].startswith(kind))
    return [(color, *box((more_x - x, more_y - y, tall), ((x + more_x) / 2, -(y + more_y) / 2, 0)))]


def turned(points, degrees):
    c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    return points @ np.array(((c, s, 0), (-s, c, 0), (0, 0, 1)))


def board(path, hidden=()):
    """Everything on the board of the .kicad_pcb file `path` as {color: (points, triangles)}, and the places of its
    parts as {name: (x, y, degrees)}. hidden: names of parts that are not drawn."""
    import cadquery as cq

    tree = parse(Path(path).read_text())
    edges = np.array([[float(v) for v in first(line, end)[1:3]] for kind in ("gr_line", "gr_arc", "gr_rect") for line in
                      every(tree, kind) if first(line, "layer")[1] == "Edge.Cuts" for end in ("start", "end")])
    low, high = edges.min(0), edges.max(0)
    middle, size = (low + high) / 2, high - low
    plate, nets, places = cq.Workplane("XY").box(*size, THICK, centered=(True, True, False)), {}, {}
    for part in every(tree, "footprint"):
        x, y, *turn = map(float, first(part, "at")[1:])
        x, y, turn = x - middle[0], middle[1] - y, turn[0] if turn else 0.0
        name = next(p[2] for p in every(part, "property") if p[1] == "Reference")
        places[name] = x, y, turn
        if name.startswith("H"):
            plate = plate.cut(cq.Workplane("XY").center(x, y).circle(1.6).extrude(THICK))
        if name in hidden or first(part, "layer")[1] != "F.Cu":
            continue
        for model in every(part, "model"):
            offset, tilt = ([float(v) for v in first(first(model, what), "xyz")[1:]] for what in ("offset", "rotate"))
            if any(tilt[:2]):
                raise SystemExit(f"{name}: a part that stands on its side is not foreseen")
            file = LIBRARY / model[1].split("}/")[1]
            for color, points, triangles in shape(file) if file.exists() else stand_in(part):
                points = turned(turned(points, -tilt[2]) + offset, turn) + (x, y, THICK)
                nets.setdefault(color, []).append((points, triangles))
    points, triangles = plate.val().tessellate(0.05, 0.2)
    nets.setdefault(MASK, []).append((np.array([p.toTuple() for p in points]), np.array(triangles)))
    return {color: joined(some) for color, some in nets.items()}, places


def joined(nets):
    starts = np.cumsum([0] + [len(points) for points, _ in nets])
    return (np.concatenate([points for points, _ in nets]),
            np.concatenate([np.asarray(triangles) + start for (_, triangles), start in zip(nets, starts)]))


def pico(x, y, z):
    """A Raspberry Pi Pico 2 that lies along x with its USB socket to the front, as boxes. x, y: its middle, z: its
    lower face. Sizes of the board and the socket from the maker's drawing, the chips about right."""
    def on(size, dx=0.0, dy=0.0):
        return box(size, (x + dx, y + dy, z + 1.0))

    pads = [on((1.6, 1.6, 0.05), 24.13 - 2.54 * n, side * 8.89) for n in range(20) for side in (-1, 1)]
    return {"#2a5f3c": box((51, 21, 1.0), (x, y, z)), "#d2d1c7 metal": joined([on((5.6, 8.0, 2.7), 24.0), *pads]),
            "#262525": joined([on((7, 7, 0.9), -1.5), on((3, 3, 0.8), 9.0, -5.5), on((2, 2, 0.8), 9.5, 4.5)]),
            "#e4e3cf": on((3.4, 3.0, 1.6), 12.6, 5.0)}
