# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""A one-page PDF drawing of a part: views, overall sizes, a hole table and the notes a machine shop needs.

The STEP file is the master for the shape. The drawing carries what a STEP file cannot: threads, fits, material, finish
and general tolerance.
"""

from __future__ import annotations

import math

import cadquery as cq
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Curve  # noqa: E402
from OCP.BRepLib import BRepLib  # noqa: E402
from OCP.GCPnts import GCPnts_TangentialDeflection  # noqa: E402
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt  # noqa: E402
from OCP.HLRAlgo import HLRAlgo_Projector  # noqa: E402
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape  # noqa: E402

from .credit import AUTHOR, CREDIT, LICENSE, ORGANIZATION, SOURCE
from .part import Feature, Part, Vec, bounds, number

# view name: direction from the part towards the eye, and what points up on the paper
VIEWS: dict[str, tuple[Vec, Vec]] = {
    "top (+z)": ((0, 0, 1), (0, 1, 0)), "bottom (-z)": ((0, 0, -1), (0, 1, 0)),
    "front (-y)": ((0, -1, 0), (0, 0, 1)), "back (+y)": ((0, 1, 0), (0, 0, 1)),
    "right (+x)": ((1, 0, 0), (0, 0, 1)), "left (-x)": ((-1, 0, 0), (0, 0, 1)),
}
PAGE = (420.0, 297.0)               # A3, mm


def _axes(eye: Vec, up: Vec) -> tuple[Vec, Vec]:
    """Paper right and paper up, as directions in the part."""
    right = cq.Vector(*up).cross(cq.Vector(*eye)).normalized()
    return right.toTuple(), cq.Vector(*eye).cross(right).normalized().toTuple()


def outline(shape: cq.Shape, eye: Vec, up: Vec) -> tuple[list, list]:
    """Visible and hidden edges as lists of (x, y) polylines on the paper."""
    right, _ = _axes(eye, up)
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(), gp_Dir(*eye), gp_Dir(*right))))
    algo.Update()
    algo.Hide()
    edges = HLRBRep_HLRToShape(algo)

    def lines(*compounds) -> list:
        out = []
        for compound in compounds:
            if compound is None or compound.IsNull():
                continue
            BRepLib.BuildCurves3d_s(compound)
            for edge in cq.Shape.cast(compound).Edges():
                corners = GCPnts_TangentialDeflection(BRepAdaptor_Curve(edge.wrapped), 0.2, 0.01)      # rad, mm
                points = [corners.Value(i + 1) for i in range(corners.NbPoints())]
                out.append([(p.X(), p.Y()) for p in points])
        return out

    return (lines(edges.VCompound(), edges.Rg1LineVCompound(), edges.OutLineVCompound()), lines(edges.HCompound(), edges.OutLineHCompound()))


def _view_of(f: Feature) -> str:
    """The view that looks at the open end of this hole."""
    eye = tuple(-c for c in f.into)
    for name, (direction, _) in VIEWS.items():
        if sum(a * b for a, b in zip(direction, eye)) > 0.999:
            return name
    return ""


def _label(index: int) -> str:
    return chr(ord("A") + index) if index < 26 else f"A{chr(ord('A') + index - 26)}"


def _pack(sizes: list[tuple[float, float, float, float]]) -> tuple[float, list[tuple[float, float, float, float]]]:
    """The largest scale at which the views fit on the sheet in rows, and a cell (x, y, width, height) for each view."""
    room, tall, beside, below = 274.0, 278.0, 16.0, 22.0        # beside and below: room for sizes and labels
    for scale in (5, 2, 1, 0.5, 0.2, 0.1, 0.05):
        rows: list[list[tuple[float, float]]] = []
        for u0, u1, v0, v1 in sizes:
            w, h = scale * (u1 - u0) + beside, scale * (v1 - v0) + below
            if not rows or sum(c[0] for c in rows[-1]) + w > room:
                rows.append([])
            rows[-1].append((w, h))
        highs = [max(h for _, h in row) for row in rows]
        if max(w for row in rows for w, _ in row) <= room and sum(highs) <= tall:
            break
    cells, y = [], 287.0
    for row, high in zip(rows, highs):
        high += (tall - sum(highs)) / len(rows)
        y -= high
        x, spare = 9.0, (room - sum(w for w, _ in row)) / len(row)
        for w, _ in row:
            cells.append((x, y, w + spare, high))
            x += w + spare
    return scale, cells


def draw(part: Part, path: str, *, revision: str, extra_views: tuple[str, ...] = (), flat: bool = False,
         packed: bool = False) -> None:
    """flat: the part also has a DXF, and the sheet says what that file leaves out. packed: the views stand in rows, at
    the largest scale that fits on the sheet; good for long parts."""
    shape = part.solid.val() if len(part.solid.vals()) == 1 else cq.Compound.makeCompound(part.solid.vals())
    box = bounds(shape)
    by_view: dict[str, list[Feature]] = {}
    slanted = []
    for f in part.features:
        view = _view_of(f)
        by_view.setdefault(view, []).append(f) if view else slanted.append(f)
    order = sorted(by_view, key=lambda v: -len(by_view[v]))
    for name in (*extra_views, "top (+z)", "front (-y)", "right (+x)"):
        if name not in order and len(order) < 3:
            order.append(name)
    order, unseen = order[:4], order[4:]

    fig = plt.figure(figsize=(PAGE[0] / 25.4, PAGE[1] / 25.4))
    paper = fig.add_axes((0, 0, 1, 1))
    paper.set_xlim(0, PAGE[0])
    paper.set_ylim(0, PAGE[1])
    paper.axis("off")
    paper.plot([8, 412, 412, 8, 8], [8, 8, 289, 289, 8], "k", lw=0.8)

    # Views on the left, two by two, all at one scale.
    cells = [(14, 152, 130, 130), (150, 152, 130, 130), (14, 16, 130, 130), (150, 16, 130, 130)]
    sizes = []
    for name in order:
        eye, up = VIEWS[name]
        right, top = _axes(eye, up)
        corners = [cq.Vector(x, y, z) for x in (box.xmin, box.xmax) for y in (box.ymin, box.ymax) for z in (box.zmin, box.zmax)]
        us = [c.dot(cq.Vector(*right)) for c in corners]
        vs = [c.dot(cq.Vector(*top)) for c in corners]
        sizes.append((min(us), max(us), min(vs), max(vs)))
    need = max(max((s[1] - s[0]) / 100, (s[3] - s[2]) / 96) for s in sizes)
    scale = next((s for s in (5, 2, 1, 0.5, 0.2, 0.1) if s * need <= 1), 0.05)
    if packed:
        scale, cells = _pack(sizes)
    rows: list[tuple[str, str, str, str, str]] = []
    label = 0
    taken: list[tuple[float, float]] = []
    for (x0, y0, w, h), name, (u0, u1, v0, v1) in zip(cells, order, sizes):
        eye, up = VIEWS[name]
        right, top = _axes(eye, up)
        cx, cy = x0 + w / 2 - scale * (u0 + u1) / 2 + 4, y0 + h / 2 - scale * (v0 + v1) / 2 + 2
        visible, hidden = outline(shape, eye, up)
        for line in hidden:
            paper.plot([cx + scale * p[0] for p in line], [cy + scale * p[1] for p in line], color="0.6", lw=0.35, ls=(0, (4, 3)))
        for line in visible:
            paper.plot([cx + scale * p[0] for p in line], [cy + scale * p[1] for p in line], "k", lw=0.7)
        paper.text(x0 + w / 2, y0 + 1, f"{name}   {_ratio(scale)}", ha="center", va="bottom", fontsize=7)
        _size(paper, (cx + scale * u0, cy + scale * v0), (cx + scale * u1, cy + scale * v0), number(u1 - u0), 0)
        _size(paper, (cx + scale * u0, cy + scale * v0), (cx + scale * u0, cy + scale * v1), number(v1 - v0), 1)
        paper.plot(cx + scale * u0, cy + scale * v0, marker="+", color="tab:red", ms=7, mew=1)
        groups: dict[str, list[Feature]] = {}
        for f in by_view.get(name, []):
            groups.setdefault(f.text(), []).append(f)
        for text, holes in groups.items():
            tag = _label(label)
            label += 1
            for n, f in enumerate(holes, 1):
                u = sum(a * b for a, b in zip(f.at, right))
                v = sum(a * b for a, b in zip(f.at, top))
                paper.plot(cx + scale * u, cy + scale * v, marker="+", color="tab:blue", ms=3.5, mew=0.5)
                radius = scale * f.cut_d / 2
                aside = 0.71 * radius + 0.4 if radius < 6 else 0.8          # beside a small hole, not on it
                lx, ly = cx + scale * u + aside, cy + scale * v + aside
                while packed and any(abs(lx - a) < 4 and abs(ly - b) < 1.8 for a, b in taken):      # never one tag on another
                    ly += 0.6
                taken.append((lx, ly))
                paper.text(lx, ly, f"{tag}{n}", fontsize=4.6, color="tab:blue")
                rows.append((f"{tag}{n}", number(u - u0), number(v - v0), text, name.split()[0]))

    # The page has no room for a fifth view, but the table names its holes all the same.
    for name in unseen:
        right, top = _axes(*VIEWS[name])
        corners = [(x, y, z) for x in (box.xmin, box.xmax) for y in (box.ymin, box.ymax) for z in (box.zmin, box.zmax)]
        for f in by_view[name]:
            x, y = (sum(a * b for a, b in zip(f.at, way)) - min(sum(a * b for a, b in zip(c, way)) for c in corners)
                    for way in (right, top))
            rows.append((f"{_label(label)}1", number(x), number(y), f"{f.text()}, seen from {name}, not drawn",
                         name.split()[0]))
            label += 1

    # Title block, bottom right. It grows upward with the number of notes.
    made = {"mill": "CNC milled", "turn": "Turned", "print": "3D printed", "cut": "Laser or waterjet cut",
            "rout": "Routed, not laser cut", "cast": "Cast in a printed mold", "hand": "Sawn and drilled by hand",
            "scissors": "Cut out with scissors"}[part.process]
    fits = any(f.fit for f in part.features)
    material = part.material[0].upper() + part.material[1:]
    lines = [
        (f"{part.number}  {part.name}", 11, "bold"),
        (f"{material}. {made}." + (f" Stock: {part.stock}." if part.stock else ""), 7.5, "normal"),
        (f"Finish: {part.finish or 'as machined, all edges broken 0.2 to 0.5 mm'}", 7, "normal"),
        ("Tolerance ISO 2768-mK unless the table gives a fit." + (" Fits: H7, H8 as in ISO 286." if fits else ""),
         7, "normal"),
        *((note, 7, "normal") for note in part.notes),
        ("The STEP file is the master for the shape. This sheet adds threads and fits."
         + (" The DXF shows only what goes right through." if flat else ""), 7, "normal"),
        (f"Quantity per assembly: {part.quantity}    Mass {part.mass_kg * 1000:.0f} g    Units mm    Design {revision}",
         7, "normal"),
        (f"{CREDIT}. License {LICENSE}.", 6, "normal"),
        (SOURCE, 6, "normal"),
    ]
    written = [(row, points, weight) for text, points, weight in lines
               for row in _wrap(text, 62 if points > 10 else 84)]
    ceiling = max(72.0, 14.0 + 0.52 * sum(points for _, points, _ in written))
    paper.plot([284, 412], [ceiling, ceiling], "k", lw=0.8)
    paper.plot([284, 284], [8, 289], "k", lw=0.8)
    y = ceiling - 4.0
    for row, points, weight in written:
        paper.text(288, y, row, fontsize=points, weight=weight, va="top")
        y -= points * 0.52

    # Hole table on the right.
    x, y = 288.0, 282.0
    paper.text(x, y, "Holes, from the red corner of each view (mm)", fontsize=7.5, weight="bold", va="top")
    y -= 7
    size = 5.4 if len(rows) <= 48 else 4.2 if len(rows) <= 64 else 3.4
    step = 3.3 if len(rows) <= 48 else 2.5 if len(rows) <= 64 else 1.95
    for row in [("Hole", "X", "Y", "Size", "")] + rows:
        for offset, value in zip((0, 9, 22, 35), row[:4]):
            paper.text(x + offset, y, value, fontsize=size, va="top", weight="bold" if row[0] == "Hole" else "normal")
        y -= step
        if y < ceiling + 2:
            paper.text(x, y, "Table continues in the STEP file", fontsize=5, va="top", color="tab:red")
            break
    if packed and not rows:
        paper.text(x, y, "none", fontsize=size, va="top")
    if slanted:
        paper.text(x, y - 1, f"{len(slanted)} hole(s) at an angle: see the STEP file", fontsize=5.5, va="top")

    fig.savefig(path, metadata={
        "Title": f"{part.number} {part.name}", "Author": f"{AUTHOR}, {ORGANIZATION}", "Subject": f"{CREDIT}. {SOURCE}. License {LICENSE}.",
        "CreationDate": None, "ModDate": None, "Producer": None, "Creator": "cad/common/drawing.py"})
    plt.close(fig)


def _ratio(scale: float) -> str:
    return f"{scale:g}:1" if scale >= 1 else f"1:{1 / scale:g}"


def _wrap(text: str, width: int) -> list[str]:
    rows, row = [], ""
    for word in text.split():
        if row and len(row) + len(word) + 1 > width:
            rows.append(row)
            row = word
        else:
            row = f"{row} {word}".strip()
    return rows + [row]


def _size(paper, a, b, text: str, vertical: int) -> None:
    """An overall dimension just outside the view."""
    gap = 6.0
    if vertical:
        x = a[0] - gap
        paper.annotate("", (x, a[1]), (x, b[1]), arrowprops={"arrowstyle": "<->", "lw": 0.5, "shrinkA": 0, "shrinkB": 0})
        paper.text(x - 1, (a[1] + b[1]) / 2, text, fontsize=6.5, rotation=90, ha="right", va="center")
    else:
        y = a[1] - gap
        paper.annotate("", (a[0], y), (b[0], y), arrowprops={"arrowstyle": "<->", "lw": 0.5, "shrinkA": 0, "shrinkB": 0})
        paper.text((a[0] + b[0]) / 2, y - 1, text, fontsize=6.5, ha="center", va="top")


assert math.isclose(PAGE[0] / PAGE[1], math.sqrt(2), rel_tol=0.01)
