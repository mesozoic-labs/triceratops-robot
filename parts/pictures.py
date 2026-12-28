# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures of the parts that a laser cuts, drawn from the same DXF files that the shop gets.

Two parts that look alike stand side by side. Each hole carries the size of the screw that goes through it, so that a
builder can check the delivery with his own screws. build_lists.py writes the files. They are plain text (SVG).
"""

from __future__ import annotations

import json
import math
from collections import defaultdict
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from robot.definition import ROOT

FOLDER = "docs/guide/images/order"
# What goes through a hole of this size (mm), the word beside the hole, and the color of both.
FITS = {3.4: ("M3 goes through", "M3", "#0b63ce"), 4.5: ("M4 goes through", "M4", "#b45309"),
        5.0: ("thread M6, an M6 turns in", "thread M6", "#c02626"),
        5.6: ("for the two pins of the X6", "pin", "#6b21a8"),
        6.6: ("M6 goes through", "M6", "#15803d"), 8.4: ("M8 goes through", "M8", "#7a4b00"),
        9.0: ("M8 goes through", "M8", "#7a4b00")}
OTHER = ("measure it", "", "#4b5563")
METAL = {"S235 steel": "#aab1ba", "6061-T6 aluminium": "#dfe3e8"}
CARD = 85.6, 54.0                                                       # a bank card in mm, to show the scale
FONT = "font-family=\"Arial, Helvetica, 'Liberation Sans', sans-serif\""

Point = tuple[float, float]


@dataclass(frozen=True)
class Shape:
    """The lines of a DXF file. y points up, as in the file."""

    paths: tuple[str, ...]                                              # each closed line, as the d of an SVG path
    circles: tuple[tuple[float, float, float], ...]                     # x, y, diameter, without the outline
    flats: tuple[float, ...]                                            # six-sided holes: size across the flats
    box: tuple[float, float, float, float]                              # left, bottom, right, top
    round: bool                                                         # is the outline a circle?

    @property
    def size(self) -> tuple[float, float]:
        return self.box[2] - self.box[0], self.box[3] - self.box[1]


# --- read a DXF file -------------------------------------------------------------------------------------------------

def entities(text: str) -> list[tuple[str, dict[int, float]]]:
    """Every line, arc and circle with its numbers. A DXF file is a list of pairs: a code, then its value."""
    raw = [x.strip() for x in text.splitlines()]
    pairs = [(int(a), b) for a, b in zip(raw[::2], raw[1::2])]
    start = next(i for i, p in enumerate(pairs) if p == (2, "ENTITIES"))
    out: list[tuple[str, dict[int, float]]] = []
    for code, value in pairs[start + 1:]:
        if (code, value) == (0, "ENDSEC"):
            break
        if code == 0:
            out.append((value, {}))
        elif 10 <= code <= 59:
            out[-1][1][code] = float(value)
    return out


def loops(pieces: list[tuple[Point, Point, str, str]]) -> list[tuple[list[Point], str]]:
    """Joins pieces of line to closed lines. A piece is (start, end, SVG from start to end, SVG from end to start)."""
    left, out = list(pieces), []
    while left:
        first, here, there, _ = left.pop(0)
        points, path = [first, here], [f"M {first[0]:.3f} {first[1]:.3f}", there]
        while math.dist(first, here) > 0.02:
            i, turned = next((i, math.dist(p[1], here) < 0.02) for i, p in enumerate(left)
                             if min(math.dist(p[0], here), math.dist(p[1], here)) < 0.02)
            start, end, there, back = left.pop(i)
            here = start if turned else end
            path.append(back if turned else there)
            points.append(here)
        out.append((points, " ".join(path) + " Z"))
    return out


def ring(x: float, y: float, r: float) -> str:
    return f"M {x - r:.3f} {y:.3f} a {r:.3f} {r:.3f} 0 1 0 {2 * r:.3f} 0 a {r:.3f} {r:.3f} 0 1 0 {-2 * r:.3f} 0 Z"


@lru_cache
def shape(path: Path) -> Shape:
    circles, pieces, outermost = [], [], {}
    for kind, n in entities(path.read_text(encoding="utf-8")):
        if kind == "CIRCLE":
            circles.append((n[10], n[20], 2 * n[40]))
        elif kind == "LINE":
            a, b = (n[10], n[20]), (n[11], n[21])
            pieces.append((a, b, f"L {b[0]:.3f} {b[1]:.3f}", f"L {a[0]:.3f} {a[1]:.3f}"))
        elif kind == "ARC":
            turn = (n[51] - n[50]) % 360
            quarters = [q for q in (0, 90, 180, 270) if 0 < (q - n[50]) % 360 < turn]          # the outermost points
            a, b, *most = ((n[10] + n[40] * math.cos(t), n[20] + n[40] * math.sin(t))
                           for t in map(math.radians, (n[50], n[51], *quarters)))
            far = int(turn > 180)
            outermost.setdefault(a, []).extend(most)
            pieces.append((a, b, f"A {n[40]:.3f} {n[40]:.3f} 0 {far} 1 {b[0]:.3f} {b[1]:.3f}",
                           f"A {n[40]:.3f} {n[40]:.3f} 0 {far} 0 {a[0]:.3f} {a[1]:.3f}"))
        else:
            raise ValueError(f"{path.name}: this program does not know {kind}")
    closed = loops(pieces)
    reach = [points + [q for a, most in outermost.items() if any(math.dist(a, p) < 0.02 for p in points) for q in most]
             for points, _ in closed]
    paths = [d for _, d in closed] + [ring(x, y, d / 2) for x, y, d in circles]
    boxes = [(min(xs), min(ys), max(xs), max(ys)) for xs, ys in (zip(*points) for points in reach)]
    boxes += [(x - d / 2, y - d / 2, x + d / 2, y + d / 2) for x, y, d in circles]
    outline = max(range(len(boxes)), key=lambda i: boxes[i][2] - boxes[i][0])
    flats = []
    for i, (points, _) in enumerate(closed):
        if i != outline:
            corners = points[:-1]
            if len(corners) != 6:
                raise ValueError(f"{path.name}: a hole with {len(corners)} corners")
            flats.append(math.sqrt(3) * math.dist(corners[0], corners[3]) / 2)
    return Shape(tuple(paths), tuple(c for i, c in enumerate(circles) if len(closed) + i != outline), tuple(flats),
                 boxes[outline], outline >= len(closed))


# --- say what is in it -----------------------------------------------------------------------------------------------

def groups(s: Shape) -> list[tuple[float, float, list[Point]]]:
    """Holes of one size on one circle: (diameter of the hole, of the circle, places), the small ones first."""
    found: dict[tuple[float, float], list[Point]] = defaultdict(list)
    for x, y, d in s.circles:
        found[round(d, 1), round(4 * math.hypot(x, y)) / 2].append((x, y))
    return [(d, circle, sorted(places)) for (d, circle), places in sorted(found.items())]


def words(s: Shape) -> list[tuple[str, str]]:
    """A line for each kind of hole, with its color."""
    out, middle = [], "the middle" if abs(s.box[0] + s.box[2]) < 1 else "the middle hole"
    for d, circle, places in groups(s):
        fits, _, color = FITS.get(d, OTHER)
        n = len(places)
        square = n == 4 and all(abs(abs(x) - abs(y)) < 0.05 for x, y in places)
        where = (f"square of {2 * abs(places[0][0]):g} mm" if square else "in the middle" if circle == 0 else
                 f"circle of {circle:g} mm" if n > 1 else f"{circle / 2:g} mm from {middle}")
        out.append((f"{n} hole{'s' if n > 1 else ''} {d:g} mm, {where}: {fits}", color))
    out += [(f"six-sided hole, {size:.1f} mm across: for the head of the M8 × 70", "#4b5563") for size in s.flats]
    return out


# --- draw ------------------------------------------------------------------------------------------------------------

def put(s: Shape, x: float, y: float, scale: float, metal: str) -> str:
    """The part with the middle of its outline at (x, y). Its y axis is turned over."""
    left, bottom, right, top = s.box
    middle = (left + right) / 2, (bottom + top) / 2
    return (f'<g transform="translate({x:.1f} {y:.1f}) scale({scale:.4f} {-scale:.4f}) translate({-middle[0]:.3f} '
            f'{-middle[1]:.3f})"><path fill="{metal}" fill-rule="evenodd" stroke="#1b1f24" stroke-width="1.2" '
            f'vector-effect="non-scaling-stroke" d="{" ".join(s.paths)}"/></g>')


def text(x: float, y: float, content: str, size: int = 13, color: str = "#1b1f24", weight: str = "normal",
         anchor: str = "start", halo: bool = False) -> str:
    content = content.replace("&", "&amp;").replace("<", "&lt;")
    around = ' stroke="#ffffff" stroke-width="3.5" paint-order="stroke"' if halo else ""
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{color}" font-weight="{weight}" '
            f'text-anchor="{anchor}"{around}>{content}</text>')


def tags(s: Shape, x: float, y: float, scale: float) -> list[str]:
    """Beside one hole of each kind the screw that goes through it, and a colored rim around all of them."""
    left, bottom, right, top = s.box
    holes = [(x + (px - (left + right) / 2) * scale, y - (py - (bottom + top) / 2) * scale, d / 2 * scale, d, circle)
             for d, circle, places in groups(s) for px, py in places]
    out = [f'<circle cx="{px:.1f}" cy="{py:.1f}" r="{r:.1f}" fill="none" stroke="{FITS.get(d, OTHER)[2]}" '
           'stroke-width="2.4"/>' for px, py, r, d, _ in holes]
    boxes: list[tuple[float, float, float, float]] = []

    def crowded(box: tuple[float, float, float, float]) -> float:
        """How many holes and other words are in the way of a word. Half a point for one that leaves the part."""
        a, b, c, e = box
        hit = sum(math.dist((px, py), (min(max(px, a), c), min(max(py, b), e))) < r + 1 for px, py, r, *_ in holes)
        hit += sum(a < c2 and a2 < c and b < e2 and b2 < e for a2, b2, c2, e2 in boxes)
        return hit + 0.5 * (a < x - s.size[0] * scale / 2 or c > x + s.size[0] * scale / 2)

    for d, circle, _ in groups(s):
        _, tag, color = FITS.get(d, OTHER)
        wide = 8.5 * len(tag)
        places = [box for px, py, r, d2, circle2 in holes if (d2, circle2) == (d, circle) for box in (
            (px + r + 3, py - 7, px + r + 3 + wide, py + 7), (px - r - 3 - wide, py - 7, px - r - 3, py + 7),
            (px - wide / 2, py - r - 17, px + wide / 2, py - r - 3),
            (px - wide / 2, py + r + 3, px + wide / 2, py + r + 17))]
        if tag:
            box = min(places, key=lambda b: (crowded(b), -b[0]))
            boxes.append(box)
            out.append(text((box[0] + box[2]) / 2, box[3] - 2.5, tag, 13, color, "bold", "middle", halo=True))
    return out


def svg(width: int, height: int, title: str, body: list[str]) -> str:
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" '
            f'{FONT}>\n<title>{title}</title>\n<rect width="100%" height="100%" fill="#ffffff"/>\n' + "\n".join(body)
            + "\n</svg>\n")


def pair(parts: list[tuple[str, dict, Shape]]) -> str:
    """One or two parts side by side at the same scale, with a list of their holes."""
    wide = 900 / len(parts)
    scale = min(min((wide - 50) / s.size[0], 270 / s.size[1]) for *_, s in parts)
    lines = max(len(words(s)) for *_, s in parts)
    body = []
    for i, (number, part, s) in enumerate(parts):
        x = wide * (i + 0.5)
        size = f"{s.size[0]:g} mm across" if s.round else f"{s.size[0]:g} × {s.size[1]:g} mm"
        facts = (f"{part['quantity']} piece{'s' if part['quantity'] > 1 else ''}, {size}, "
                 f"{part['material'].split()[-1]}, {part['stock'].split(', any')[0]}")
        body += [text(x, 26, f"{number}  {part['name']}", 17, weight="bold", anchor="middle"),
                 text(x, 46, facts, 13, "#4b5563", anchor="middle"),
                 put(s, x, 200, scale, METAL[part["material"]]), *tags(s, x, 200, scale)]
        for n, (line, color) in enumerate(words(s)):
            y = 364 + 21 * n
            body += [f'<circle cx="{wide * i + 26:.1f}" cy="{y - 4.5}" r="5" fill="{color}"/>',
                     text(wide * i + 38, y, line)]
    return svg(900, 364 + 21 * lines, " and ".join(f"{number} {part['name']}" for number, part, _ in parts), body)


def overview(parts: list[tuple[str, dict, Shape]]) -> str:
    """All parts at one scale: the largest on the left, the others beside it in rows, with a bank card."""
    scale, left, gap, y, row, body = 0.85, 20.0, 22.0, 46.0, 0.0, []
    items = [(*s.size, number, part["name"], part, s) for number, part, s in sorted(parts, key=lambda p: -p[2].size[1])]
    x = left
    for i, (w, h, number, name, part, s) in enumerate([*items, (*CARD, "bank card", "to compare", None, None)]):
        room = max(w * scale, 96)
        if x + room > 895:
            x, y, row = left, y + row + 58, 0.0
        pieces = f"{part['quantity']} × " if part and part["quantity"] > 1 else ""
        body += [text(x, y - 22, number, 14, weight="bold"), text(x, y - 6, pieces + name, 12, "#4b5563")]
        body.append(put(s, x + w * scale / 2, y + h * scale / 2, scale, METAL[part["material"]]) if s else
                    f'<rect x="{x:.1f}" y="{y:.1f}" width="{w * scale:.1f}" height="{h * scale:.1f}" rx="3" '
                    'fill="#fff7d6" stroke="#8a6d1a"/>')
        x += room + gap
        if i == 0:
            left, tall = x, y + h * scale
        else:
            row = max(row, h * scale)
    return svg(900, round(max(tall, y + row) + 16), "The parts that a laser cuts, all at one scale", body)


# --- files -----------------------------------------------------------------------------------------------------------

@lru_cache
def cut_parts(manifest: str) -> list[tuple[str, dict, Shape]]:
    """Number, entry in the manifest and shape of every part that a laser cuts."""
    folder = (ROOT / manifest).parent
    made = json.loads((ROOT / manifest).read_text(encoding="utf-8"))["parts"]
    return [(number, part, shape(folder / next(f for f in part["files"] if f.endswith(".dxf"))))
            for number, part in made.items() if part["process"] == "cut"]


def pairs(manifest: str) -> dict[str, list[tuple[str, dict, Shape]]]:
    """The file of each picture, and the one or two parts on it."""
    parts = cut_parts(manifest)
    return {f"{FOLDER}/{'-'.join(number.lower() for number, *_ in two)}.svg": two
            for two in (parts[i:i + 2] for i in range(0, len(parts), 2))}


def files(manifest: str) -> dict[str, str]:
    """Every picture of a stage."""
    name = Path(manifest).parent.name
    return {f"{FOLDER}/{name}-parts.svg": overview(cut_parts(manifest))} | {
        path: pair(two) for path, two in pairs(manifest).items()}
