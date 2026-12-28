# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Engraved numbers and words on printed parts, drawn from straight strokes so that every computer makes the same shape."""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq

from .part import Part, Vec

# Strokes on a grid 4 wide and 6 high, as lines through points.
STROKES: dict[str, tuple[tuple[tuple[float, float], ...], ...]] = {
    "0": (((0, 0), (4, 0), (4, 6), (0, 6), (0, 0)),),
    "1": (((1, 5), (2, 6), (2, 0)),),
    "2": (((0, 6), (4, 6), (4, 3), (0, 3), (0, 0), (4, 0)),),
    "3": (((0, 6), (4, 6), (4, 0), (0, 0)), ((1, 3), (4, 3))),
    "4": (((0, 6), (0, 3), (4, 3)), ((4, 6), (4, 0))),
    "5": (((4, 6), (0, 6), (0, 3), (4, 3), (4, 0), (0, 0)),),
    "6": (((4, 6), (0, 6), (0, 0), (4, 0), (4, 3), (0, 3)),),
    "7": (((0, 6), (4, 6), (1.5, 0)),),
    "8": (((0, 0), (4, 0), (4, 6), (0, 6), (0, 0)), ((0, 3), (4, 3))),
    "9": (((4, 3), (0, 3), (0, 6), (4, 6), (4, 0), (0, 0)),),
    "-": (((0.5, 3), (3.5, 3)),),
    "/": (((0, 0), (4, 6)),),
    ".": (((0.9, 0), (1.1, 0)),),
    "A": (((0, 0), (0, 4.4), (1.4, 6), (2.6, 6), (4, 4.4), (4, 0)), ((0, 2.6), (4, 2.6))),
    "B": (((0, 0), (0, 6), (3, 6), (4, 4.6), (3, 3.2), (4, 1.6), (3, 0), (0, 0)), ((0, 3.2), (3, 3.2))),
    "C": (((4, 6), (0, 6), (0, 0), (4, 0)),),
    "D": (((0, 0), (0, 6), (2.6, 6), (4, 4.6), (4, 1.4), (2.6, 0), (0, 0)),),
    "E": (((4, 6), (0, 6), (0, 0), (4, 0)), ((0, 3), (3, 3))),
    "F": (((4, 6), (0, 6), (0, 0)), ((0, 3), (3, 3))),
    "G": (((4, 6), (0, 6), (0, 0), (4, 0), (4, 3), (2.2, 3)),),
    "H": (((0, 0), (0, 6)), ((4, 0), (4, 6)), ((0, 3), (4, 3))),
    "I": (((2, 0), (2, 6)), ((1, 6), (3, 6)), ((1, 0), (3, 0))),
    "J": (((4, 6), (4, 0), (0, 0), (0, 2)),),
    "K": (((0, 0), (0, 6)), ((4, 6), (0, 3), (4, 0))),
    "L": (((0, 6), (0, 0), (4, 0)),),
    "M": (((0, 0), (0, 6), (2, 3), (4, 6), (4, 0)),),
    "N": (((0, 0), (0, 6), (4, 0), (4, 6)),),
    "O": (((1.2, 0), (0, 1.2), (0, 4.8), (1.2, 6), (2.8, 6), (4, 4.8), (4, 1.2), (2.8, 0), (1.2, 0)),),
    "P": (((0, 0), (0, 6), (4, 6), (4, 3), (0, 3)),),
    "Q": (((1.2, 0), (0, 1.2), (0, 4.8), (1.2, 6), (2.8, 6), (4, 4.8), (4, 1.2), (2.8, 0), (1.2, 0)), ((2.4, 1.6), (4, 0))),
    "R": (((0, 0), (0, 6), (4, 6), (4, 3), (0, 3)), ((1.5, 3), (4, 0))),
    "S": (((4, 6), (0, 6), (0, 3), (4, 3), (4, 0), (0, 0)),),
    "T": (((0, 6), (4, 6)), ((2, 6), (2, 0))),
    "U": (((0, 6), (0, 0), (4, 0), (4, 6)),),
    "V": (((0, 6), (2, 0), (4, 6)),),
    "W": (((0, 6), (0.8, 0), (2, 4), (3.2, 0), (4, 6)),),
    "X": (((0, 0), (4, 6)), ((0, 6), (4, 0))),
    "Y": (((0, 6), (2, 3), (4, 6)), ((2, 3), (2, 0))),
    "Z": (((0, 6), (4, 6), (0, 0), (4, 0)),),
}


@lru_cache
def _letter(letter: str, scale: float, width: float, depth: float) -> list[cq.Shape]:
    """The strokes of one letter as cutters, with the letter's lower left corner at 0."""
    out = []
    for line in STROKES[letter] if letter != " " else ():
        for (x0, y0), (x1, y1) in zip(line, line[1:]):
            a, b = (x0 * scale, y0 * scale), (x1 * scale, y1 * scale)
            angle = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            tool = cq.Workplane("XY").slot2D(math.dist(a, b) + width, width, angle).extrude(-depth).val()
            out.append(tool.moved(cq.Location(cq.Vector((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0))))
    return [out[0].fuse(*out[1:])] if len(out) > 1 else out


def engrave(part: Part, text: str | tuple[str, ...], at: Vec, *, size: float = 5.0, depth: float = 0.6, below: bool = False) -> None:
    """Cuts `text` into a face that looks along +z, or along -z with below=True. A tuple gives several lines.

    `at` is the lower left corner of the text, `size` the height of a letter; lines stand 1.8 × size apart. Cut the
    holes first: text that runs into one of them, or over an edge, is an error."""
    scale, width = size / 6.0, max(0.6, size * 0.13)
    # Seen from below, x runs the other way.
    side = -1 if below else 1
    where = cq.Plane(origin=at, xDir=(side, 0, 0), normal=(0, 0, side)).location
    lines = (text,) if isinstance(text, str) else text
    # Copies: parts that shared the faces of a letter would also share their meshes, and spoil them for each other.
    letters = {letter: [tool.copy() for tool in _letter(letter, scale, width, depth)]
               for letter in set("".join(lines).upper())}
    tools = [tool.moved(where * cq.Location(cq.Vector(column * 5.6 * scale, row * 1.8 * size, 0)))
             for row, line in enumerate(reversed(lines)) for column, letter in enumerate(line.upper()) for tool in letters[letter]]
    # all at once: much faster than one after the other
    before = part.solid.val()
    after = before.cut(*tools)
    if before.Volume() - after.Volume() < 0.98 * sum(tool.Volume() for tool in tools):
        raise ValueError(f"{part.number}: the text {text} runs into a hole or over an edge")
    part.solid = cq.Workplane(obj=after)


# The words of the credit (credit.py) that stand on one visible part of everything that is built.
CREDIT_LINES = ("Triceratops robot", "Michael Kudlaty", "Mesozoic Labs", "github.com/mesozoic-labs", "/triceratops-robot")


def text_width(text: str, size: float) -> float:
    return (len(text) * 5.6 - 1.6) * size / 6.0 + max(0.6, size * 0.13)


def engrave_credit(part: Part, at: Vec, *, size: float = 3.0, depth: float = 0.6, below: bool = False) -> None:
    """Engraves the credit in five lines. `at` is the lower left corner of the block, which is
    text_width("github.com/mesozoic-labs", size) wide and 8.2 × size high."""
    engrave(part, CREDIT_LINES, at, size=size, depth=depth, below=below)
