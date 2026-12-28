# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""A small writer for SVG pictures. All sizes are in pixels. Text uses whatever plain font the reader's machine has."""

from __future__ import annotations

from collections.abc import Sequence
from html import escape

FONT = "Arial, Helvetica, 'Liberation Sans', sans-serif"
INK, SOFT, FAINT, PAPER = "#1b1f24", "#5b636d", "#b9c0c8", "#ffffff"

# The colors of the wires in wiring.yaml, as they are drawn.
WIRE = {"red": "#d3222a", "black": "#1b1b1b", "brown": "#8a5324", "blue": "#1d63c4", "orange": "#ef8a00",
        "grey": "#8b9299",
        "yellow": "#e6bd00", "white": "#ffffff", "violet": "#8d3fb0", "green": "#1f9a48", "pink": "#ff79b8",
        "green-yellow": "#2c9b3f"}

Point = tuple[float, float]


def number(v: float) -> str:
    return f"{v:.1f}".rstrip("0").rstrip(".") if v % 1 else f"{v:.0f}"


class Svg:
    def __init__(self, width: float, height: float, title: str):
        self.width, self.height, self.title = round(width), round(height), title
        self.parts: list[str] = []

    def add(self, name: str, text: str = "", **attributes) -> None:
        given = " ".join(f'{k.rstrip("_").replace("_", "-")}="{number(v) if isinstance(v, (int, float)) else v}"'
                         for k, v in attributes.items() if v is not None)
        self.parts.append(f"<{name} {given}>{text}</{name}>" if text else f"<{name} {given}/>")

    def rect(self, x: float, y: float, w: float, h: float, fill: str = PAPER, stroke: str | None = INK,
             width: float = 1.2,
             radius: float = 0, dash: str | None = None) -> None:
        self.add("rect", x=x, y=y, width=w, height=h, fill=fill, stroke=stroke, stroke_width=width if stroke else None,
                 rx=radius or None,
                 stroke_dasharray=dash)

    def circle(self, x: float, y: float, r: float, fill: str = PAPER, stroke: str | None = INK,
               width: float = 1.2) -> None:
        self.add("circle", cx=x, cy=y, r=r, fill=fill, stroke=stroke, stroke_width=width if stroke else None)

    def line(self, points: Sequence[Point], color: str = INK, width: float = 1.5, dash: str | None = None,
             round_: float = 0) -> None:
        """A line through the points. `round_` is the radius of its corners."""
        self.add("path", d=_path(points, round_), fill="none", stroke=color, stroke_width=width, stroke_dasharray=dash,
                 stroke_linecap="round" if not dash else None, stroke_linejoin="round")

    def polygon(self, points: Sequence[Point], fill: str, stroke: str | None = None, width: float = 1.2) -> None:
        self.add("polygon", points=" ".join(f"{number(x)},{number(y)}" for x, y in points), fill=fill, stroke=stroke,
                 stroke_width=width if stroke else None)

    def wire(self, points: Sequence[Point], color: str, width: float = 3.0, round_: float = 5) -> None:
        """An insulated wire. A white edge keeps crossings readable. White wires get a dark one, earth wires stripes."""
        self.line(points, PAPER, width + 3, round_=round_)
        if color == "white":
            self.line(points, INK, width + 1.2, round_=round_)
            self.line(points, PAPER, width - 0.8, round_=round_)
            return
        self.line(points, WIRE[color], width, round_=round_)
        if color == "green-yellow":
            self.line(points, "#ffd400", width * 0.8, dash="6 6", round_=round_)

    def text(self, x: float, y: float, text: str, size: float = 12, color: str = INK, anchor: str = "start",
             bold: bool = False,
             angle: float = 0, halo: bool = False) -> None:
        """One line of text, y is its middle. `halo` puts white behind the letters."""
        lines = text.split("\n")
        for i, one in enumerate(lines):
            dy = (i - (len(lines) - 1) / 2) * size * 1.2 + size * 0.35
            turn = f"rotate({number(angle)} {number(x)} {number(y)})" if angle else None
            self.add("text", escape(one), x=x, y=y + dy, font_size=size, fill=color,
                     text_anchor=None if anchor == "start" else anchor,
                     font_weight="bold" if bold else None, transform=turn, paint_order="stroke" if halo else None,
                     stroke=PAPER if halo else None, stroke_width=3 if halo else None,
                     stroke_linejoin="round" if halo else None)

    def arrow(self, points: Sequence[Point], color: str = INK, width: float = 1.8, size: float = 8,
              both: bool = False) -> None:
        self.line(points, color, width)
        ends = [(points[-2], points[-1])] + ([(points[1], points[0])] if both else [])
        for (x0, y0), (x1, y1) in ends:
            length = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 or 1
            ux, uy = (x1 - x0) / length, (y1 - y0) / length
            self.polygon([(x1 + ux * 1.5, y1 + uy * 1.5), (x1 - ux * size - uy * size * 0.45,
                                                           y1 - uy * size + ux * size * 0.45),
                          (x1 - ux * size + uy * size * 0.45, y1 - uy * size - ux * size * 0.45)], color)

    def render(self) -> str:
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" height="{self.height}" '
                f'viewBox="0 0 {self.width} {self.height}" font-family="{FONT}">')
        return "\n".join([head, f"<title>{escape(self.title)}</title>",
                          f'<rect width="100%" height="100%" fill="{PAPER}"/>',
                          *self.parts, "</svg>", ""])


# How wide the letters of a plain font are, as a share of its size.
_WIDE = {**dict.fromkeys("ijl'|", 0.23), **dict.fromkeys("ftI .,:;!()[]/", 0.29), **dict.fromkeys("r-", 0.34),
         **dict.fromkeys("ckszvxyJ", 0.5),
         **dict.fromkeys("ABEKPSVXY&", 0.67), **dict.fromkeys("CDHNRUw", 0.73), **dict.fromkeys("GOQΩ", 0.78),
         **dict.fromkeys("mMW%@", 0.88),
         **dict.fromkeys("FTZL", 0.6)}


def text_width(text: str, size: float, bold: bool = False) -> float:
    """Roughly how wide a line of text gets, in pixels."""
    return sum(_WIDE.get(c, 0.56) for c in text) * size * (1.07 if bold else 1.0)


def _path(points: Sequence[Point], radius: float) -> str:
    p = [(float(x), float(y)) for x, y in points]
    out = [f"M{number(p[0][0])} {number(p[0][1])}"]
    for i in range(1, len(p)):
        x, y = p[i]
        if radius and i < len(p) - 1:
            before, after = _toward(p[i], p[i - 1], radius), _toward(p[i], p[i + 1], radius)
            out.append(f"L{number(before[0])} {number(before[1])}"
                       f"Q{number(x)} {number(y)} {number(after[0])} {number(after[1])}")
        else:
            out.append(f"L{number(x)} {number(y)}")
    return "".join(out)


def _toward(a: Point, b: Point, distance: float) -> Point:
    length = ((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5
    share = min(distance, length / 2) / length if length else 0
    return a[0] + (b[0] - a[0]) * share, a[1] + (b[1] - a[1]) * share
