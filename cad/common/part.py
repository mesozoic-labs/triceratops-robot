# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""A part to be made: its solid, plus a record of every hole.

Holes are cut through the methods of `Part`, never by hand. Each one is then recorded once and used three times: in the
model, in the drawing's hole table and in the check that every screw meets a thread.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

Vec = tuple[float, float, float]
AXES: dict[str, Vec] = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0),
                        "+z": (0, 0, 1), "-z": (0, 0, -1)}

# Coarse metric threads: tap drill, clearance hole (ISO 273 medium), counterbore for a socket head (DIN 974-1).
TAP_DRILL = {"M2.5": 2.05, "M3": 2.5, "M4": 3.3, "M5": 4.2, "M6": 5.0, "M8": 6.8, "M10": 8.5}
PITCH = {"M2.5": 0.45, "M3": 0.5, "M4": 0.7, "M5": 0.8, "M6": 1.0, "M8": 1.25, "M10": 1.5}
CLEARANCE = {"M2.5": 2.9, "M3": 3.4, "M4": 4.5, "M5": 5.5, "M6": 6.6, "M8": 9.0, "M10": 11.0}
COUNTERBORE = {"M2.5": (5.5, 2.9), "M3": (6.5, 3.4), "M4": (8.0, 4.4), "M5": (10.0, 5.4), "M6": (11.0, 6.4),
               "M8": (15.0, 8.6), "M10": (18.0, 10.6)}
# Countersink for ISO 10642 flat-head screws: diameter at the surface, 90 degrees.
COUNTERSINK = {"M3": 6.7, "M4": 9.0, "M5": 11.2, "M6": 13.4, "M8": 17.9}


def vector(direction: str | Vec) -> Vec:
    if isinstance(direction, str):
        return AXES[direction]
    length = math.sqrt(sum(c * c for c in direction))
    return tuple(c / length for c in direction)


@lru_cache(maxsize=512)
def bounds(shape: cq.Shape) -> cq.BoundBox:
    """The size of a shape from its exact surfaces. Shape.BoundingBox() changes a little once the shape was meshed.

    It takes up to two seconds for a plate with many pockets. A shape never changes, so once is enough."""
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, box, False, False)
    return cq.BoundBox(box)


def number(x: float) -> str:
    return f"{x:.2f}".rstrip("0").rstrip(".")


@dataclass(frozen=True)
class Feature:
    """One round hole. `at` is where the tool enters the surface and `into` is the way it moves."""

    kind: str                       # hole | tap
    at: Vec
    into: Vec
    d: float                        # diameter of the finished hole, or the thread's nominal diameter
    depth: float
    through: bool = False
    thread: str = ""
    fit: str = ""
    counterbore: tuple[float, float] | None = None      # diameter, depth
    countersink: float | None = None                    # diameter at the surface, 90 degrees
    note: str = ""
    tag: str = ""                   # lets an assembly find this hole again

    @property
    def cut_d(self) -> float:
        return TAP_DRILL[self.thread] if self.thread else self.d

    def text(self) -> str:
        size = self.thread or f"Ø{number(self.d)}{' ' + self.fit if self.fit else ''}"
        out = f"{size} through" if self.through else f"{size} × {number(self.depth)} deep"
        if self.counterbore:
            out += f", counterbore Ø{number(self.counterbore[0])} × {number(self.counterbore[1])}"
        if self.countersink:
            out += f", countersink Ø{number(self.countersink)} × 90°"
        return out + (f" ({self.note})" if self.note else "")


class Part:
    """One made part, in its own frame. `solid` starts as the outline; cut the holes with the methods below."""

    def __init__(self, number: str, name: str, solid: cq.Workplane, *, material: str, process: str, quantity: int = 1,
                 finish: str = "", stock: str = "", notes: tuple[str, ...] = ()) -> None:
        if process not in ("mill", "turn", "print", "cut", "rout", "cast", "hand", "scissors"):
            raise ValueError(f"{number}: process must be mill, turn, print, cut, rout, cast, hand or scissors")
        if material not in DENSITY:
            raise ValueError(f"{number}: unknown material {material!r}. Use one of: {', '.join(DENSITY)}")
        self.number, self.name, self.solid = number, name, solid
        self.material, self.process, self.quantity = material, process, quantity
        self.finish, self.stock, self.notes = finish, stock, notes
        self.features: list[Feature] = []

    def _cut(self, at: Vec, into: Vec, d: float, start: float, end: float) -> None:
        origin = tuple(a + start * i for a, i in zip(at, into))
        tool = cq.Solid.makeCylinder(d / 2, end - start, cq.Vector(*origin), cq.Vector(*into))
        self.solid = self.solid.cut(cq.Workplane(obj=tool))

    def add(self, f: Feature) -> Feature:
        over = 0.2
        self._cut(f.at, f.into, f.cut_d, -over, f.depth + (over if f.through else 0.0))
        if f.counterbore:
            self._cut(f.at, f.into, f.counterbore[0], -over, f.counterbore[1])
        if f.countersink:
            r = f.countersink / 2
            cone = cq.Solid.makeCone(r, 0.0, r, cq.Vector(*f.at), cq.Vector(*f.into))
            self.solid = self.solid.cut(cq.Workplane(obj=cone))
        self.features.append(f)
        return f

    def hole(self, at: Vec, into: str | Vec, d: float, depth: float, *, through: bool = False, fit: str = "",
             note: str = "", tag: str = "") -> Feature:
        """A plain or fitted hole: a bearing seat, a pin hole, a cable hole."""
        return self.add(Feature("hole", tuple(map(float, at)), vector(into), d, depth, through, fit=fit, note=note,
                                tag=tag))

    def tap(self, at: Vec, into: str | Vec, thread: str, depth: float, *, through: bool = False, note: str = "",
            tag: str = "") -> Feature:
        """A threaded hole. `depth` is the full thread; ask for no more than 2.5 diameters."""
        return self.add(Feature("tap", tuple(map(float, at)), vector(into), float(thread[1:]), depth, through,
                                thread=thread, note=note, tag=tag))

    def clearance(self, at: Vec, into: str | Vec, size: str, depth: float, *, head: str = "", head_depth: float = 0.0,
                  through: bool = True, note: str = "", tag: str = "") -> Feature:
        """A screw passes through here. head: "" on the surface, "socket" sunk in a counterbore, "flat" countersunk."""
        bore = (COUNTERBORE[size][0], head_depth or COUNTERBORE[size][1]) if head == "socket" else None
        sink = COUNTERSINK[size] if head == "flat" else None
        return self.add(Feature("hole", tuple(map(float, at)), vector(into), CLEARANCE[size], depth, through,
                                counterbore=bore, countersink=sink, note=note, tag=tag))

    def tagged(self, tag: str) -> list[Feature]:
        found = [f for f in self.features if f.tag == tag]
        if not found:
            raise KeyError(f"{self.number} has no hole tagged {tag!r}")
        return found

    @property
    def volume_cm3(self) -> float:
        return self.solid.val().Volume() / 1000.0

    @property
    def mass_kg(self) -> float:
        return self.volume_cm3 * DENSITY[self.material] / 1000.0


# g/cm3
DENSITY = {
    "6061-T6 aluminium": 2.70, "7075-T6 aluminium": 2.81, "4140 steel": 7.85, "303 stainless steel": 8.0,
    "S235 steel": 7.85, "PA12 nylon (MJF)": 1.01, "TPU (MJF)": 1.10, "polycarbonate": 1.20, "POM": 1.41,
    "plywood": 0.68, "softwood": 0.50, "neoprene foam with fabric": 0.25,
}
