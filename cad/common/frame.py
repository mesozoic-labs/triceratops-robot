# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Bought parts for frames and test rigs: T-slot profile and what bolts to it, a load cell, rod ends, insulators.

The profile is a generic 40 mm one with slot 8 (8 mm wide, 40 mm apart). Makers differ in the details, so the shapes
here are typical, not exact: the checks leave room for that. Buy profile, slot nuts and brackets from one maker.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq

from .fasteners import NUT, Bought, Screw
from .part import Feature

# Slot 8: opening, thickness of its lips, then a wider space with sloping sides down to the floor (mm).
SLOT_OPENING, SLOT_LIP, SLOT_WIDTH, SLOT_STEP, SLOT_FLOOR, SLOT_FLOOR_WIDTH = 8.2, 5.0, 20.0, 7.3, 12.3, 10.0
# Thread of a slot nut, measured down from the surface of the profile.
SLOT_NUT_THREAD = (1.5, 9.8)
BRACKET_LEG, BRACKET_THICKNESS, BRACKET_HOLE = 40.0, 6.0, 21.0
INSULATOR_HEIGHT, INSULATOR_THREAD = 25.0, 8.0
# "Light" profiles, catalogue values of three European makers, rounded down: kg/m, and second moments of area in cm4.
PROFILES = {(40, 40): {"kg_per_m": 1.5, "i_weak": 8.4, "i_strong": 8.4},
            (80, 40): {"kg_per_m": 3.0, "i_weak": 16.6, "i_strong": 69.5}}
ROD_END = {"M8": {"bore": 8.0, "ball_width": 12.0, "head_width": 9.0, "head_d": 24.0, "ball_d": 15.875, "length": 42.0,
                  "thread": 25.0, "static_n": 8200.0}}


@lru_cache
def profile(width: int, height: int, length: int) -> Bought:
    """Centred on the origin, long in x, `width` in y, `height` in z."""
    solid = cq.Workplane("YZ").rect(width, height).extrude(length / 2, both=True).edges("|X").fillet(1.5)
    half = SLOT_OPENING / 2
    outline = [(-half, 1), (-half, -SLOT_LIP), (-SLOT_WIDTH / 2, -SLOT_LIP), (-SLOT_WIDTH / 2, -SLOT_STEP),
               (-SLOT_FLOOR_WIDTH / 2, -SLOT_FLOOR)]
    outline += [(-y, z) for y, z in reversed(outline)]
    lanes = [0.0] if width == 40 else [-20.0, 20.0]
    places = [(y, height / 2, 0) for y in lanes] + [(y, -height / 2, 180) for y in lanes]
    places += [(-width / 2, 0, 90), (width / 2, 0, -90)]
    for y, z, turn in places:
        slot = cq.Workplane("YZ").polyline(outline).close().extrude(length / 2 + 1, both=True)
        solid = solid.cut(slot.rotate((0, 0, 0), (1, 0, 0), turn).translate((0, y, z)))
    bores = cq.Workplane("YZ").pushPoints([(y, 0) for y in lanes]).circle(3.4)
    solid = solid.cut(bores.extrude(length / 2 + 1, both=True))
    return Bought(f"PROFILE-S8-{width}x{height}x{length}",
                  f"T-slot aluminium profile {width} × {height} mm, slot 8, light type, cut square to {length} ±0.5 mm",
                  solid)


@lru_cache
def slot_nut(size: str) -> Bought:
    """The profile's surface is z = 0 and the slot runs along x."""
    top, bottom = SLOT_NUT_THREAD
    d = float(size[1:])
    shape = cq.Workplane("XY").workplane(offset=-top).rect(16, SLOT_OPENING - 0.4).extrude(-(SLOT_LIP - top + 0.1))
    wide = cq.Workplane("XY").workplane(offset=-SLOT_LIP - 0.1).rect(22, 15)
    shape = shape.union(wide.extrude(-(bottom - SLOT_LIP - 0.1)))
    shape = shape.cut(cq.Workplane("XY").circle(d / 2).extrude(-20))
    thread = Feature("tap", (0.0, 0.0, -top), (0.0, 0.0, -1.0), d, bottom - top, through=True, thread=size,
                     tag="thread")
    return Bought(f"SLOTNUT-S8-{size}",
                  f"Slot nut {size} for slot 8, steel, the kind that goes in from the front (drop-in)",
                  shape, (thread,))


@lru_cache
def bracket() -> Bought:
    """The inner corner is the origin; the legs lie along +x and +z, the width along y."""
    leg, t = BRACKET_LEG, BRACKET_THICKNESS
    shape = cq.Workplane("XY").box(leg, 38, t, centered=(False, True, False))
    shape = shape.union(cq.Workplane("XY").box(t, 38, leg, centered=(False, True, False)))
    for y in (-19.0, 16.0):
        rib = cq.Workplane("XZ", origin=(0, y + 3, 0)).polyline([(0, 0), (leg, 0), (leg, t), (t, leg), (0, leg)])
        shape = shape.union(rib.close().extrude(3))
    shape = shape.cut(cq.Workplane("XY").center(BRACKET_HOLE, 0).circle(4.5).extrude(t))
    shape = shape.cut(cq.Workplane("YZ").center(0, BRACKET_HOLE).circle(4.5).extrude(t))
    return Bought("BRACKET-S8-40",
                  "Corner bracket 40 × 40 × 40 mm, die-cast, for 40 mm profile with slot 8 and M8 screws", shape)


@lru_cache
def insulator() -> Bought:
    """Stands on z = 0. A threaded insert at each end, no metal from one end to the other."""
    h, deep = INSULATOR_HEIGHT, INSULATOR_THREAD
    outline = [(0, 0), (13, 0), (13, 6), (11, 9), (11, h - 9), (13, h - 6), (13, h), (0, h)]
    shape = cq.Workplane("XZ").polyline(outline).close().revolve(360, (0, 0, 0), (0, 1, 0))
    shape = shape.cut(cq.Workplane("XY").circle(3).extrude(deep))
    shape = shape.cut(cq.Workplane("XY").workplane(offset=h).circle(3).extrude(-deep))
    threads = (Feature("tap", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 6.0, deep, thread="M6", tag="foot"),
               Feature("tap", (0.0, 0.0, h), (0.0, 0.0, -1.0), 6.0, deep, thread="M6", tag="top"))
    return Bought("INSULATOR-25-M6", "Busbar insulator 25 mm high, M6 inserts at both ends (sold as SM-25), "
                  "glass-filled polyester", shape, threads)


@lru_cache
def load_cell(height: float = 76.2) -> Bought:
    """S-beam, 50 kg. The force runs along z through the origin, its middle. 50.8 wide in x, 12.7 thick in y."""
    w, t, h = 50.8, 12.7, height
    shape = cq.Workplane("XY").box(w, t, h)
    for side in (-1, 1):
        shape = shape.cut(cq.Workplane("XY").box(38, t, 3).translate((side * (w / 2 - 19), 0, side * (h / 2 - 15))))
    window = cq.Workplane("XZ").rect(20, h - 54).extrude(t, both=True)
    shape = shape.cut(window.edges("|Y").fillet(min(6.0, h / 2 - 28)))            # a low cell has a low window
    threads = []
    for side in (-1, 1):
        end = cq.Workplane("XY").workplane(offset=side * h / 2)
        shape = shape.cut(end.circle(4).extrude(-side * 13.5))
        threads.append(Feature("tap", (0.0, 0.0, side * h / 2), (0.0, 0.0, -float(side)), 8.0, 13.5, thread="M8",
                               tag="end"))
    return Bought("LOADCELL-S-50KG", "S-beam load cell, 50 kg, tension and compression, M8 × 1.25 threads, "
                  "72 to 83 mm high, 2 mV/V, error 0.05 % of full scale or better, safe overload 150 %",
                  shape, tuple(threads))


@lru_cache
def rod_end(size: str = "M8") -> Bought:
    """The ball's centre is the origin, its bore runs along y and the shank along -z."""
    r = ROD_END[size]
    shape = cq.Workplane("XZ").circle(r["head_d"] / 2).extrude(r["head_width"] / 2, both=True)
    shape = shape.union(cq.Workplane("XZ").circle(6.8).extrude(r["ball_width"] / 2, both=True))
    neck = r["length"] - r["thread"]
    shape = shape.union(cq.Workplane("XY").circle(5.5).extrude(-neck))
    shape = shape.union(cq.Workplane("XY").circle(float(size[1:]) / 2).extrude(-r["length"]))
    shape = shape.cut(cq.Workplane("XZ").circle(r["bore"] / 2).extrude(20, both=True))
    return Bought(f"ROD-END-{size}-MALE", f"Rod end, male {size} right-hand thread, bore 8 mm, PTFE-lined and free "
                  "of play (size SA8T/K)", shape)


@lru_cache
def thin_nut(size: str) -> Bought:
    """Jam nut, ISO 4035. Sits on z = 0, upwards."""
    height = {"M6": 3.2, "M8": 4.0}[size]
    corners = NUT[size][0] / math.cos(math.pi / 6)
    shape = cq.Workplane("XY").polygon(6, corners).circle(float(size[1:]) / 2).extrude(height)
    return Bought(f"ISO4035-{size}-04", f"Thin nut {size}, used as a lock nut", shape)


@lru_cache
def knurled_nut(size: str) -> Bought:
    """Turned by hand: DIN 466, the high kind. Stands on z = 0, upwards. Typical sizes."""
    collar, head, height, grip = {"M6": (14.0, 24.0, 15.0, 5.0)}[size]
    d = float(size[1:])
    shape = cq.Workplane("XY").circle(collar / 2).extrude(height - grip)
    shape = shape.union(cq.Workplane("XY").workplane(offset=height - grip).polygon(24, head).extrude(grip))
    shape = shape.cut(cq.Workplane("XY").circle(d / 2).extrude(height))
    thread = Feature("tap", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), d, height, through=True, thread=size, tag="thread")
    return Bought(f"DIN466-{size}", f"Knurled nut {size}, high kind (DIN 466)", shape, (thread,))


@lru_cache
def toothed_washer(size: str) -> Bought:
    """Bites through the anodized skin of a profile, so that an earth wire makes contact. Lies on z = 0."""
    d, h = {"M6": (11.0, 0.7)}[size]
    shape = cq.Workplane("XY").circle(d / 2).circle(float(size[1:]) / 2 + 0.2).extrude(h)
    return Bought(f"DIN6797-A-{size}", f"Toothed lock washer {size}, outside teeth (DIN 6797 A)", shape)


@lru_cache
def sleeve(outside: float, inside: float, length: float) -> Bought:
    """Round spacer, stands on z = 0."""
    shape = cq.Workplane("XY").circle(outside / 2).circle(inside / 2).extrude(length)
    return Bought(f"SPACER-{outside:g}x{inside:g}x{length:g}",
                  f"Round spacer, {outside:g} mm outside, {inside:g} mm bore, {length:g} mm "
                  "long, steel or aluminium", shape)


@lru_cache
def handle() -> Bought:
    """Bow handle on z = 0, its two threads 128 mm apart along x."""
    path = cq.Workplane("XZ").moveTo(-64, 0).lineTo(-64, 28).lineTo(64, 28).lineTo(64, 0)
    shape = cq.Workplane("XY").center(-64, 0).circle(5).sweep(path, transition="right")
    threads = []
    for x in (-64.0, 64.0):
        shape = shape.cut(cq.Workplane("XY").center(x, 0).circle(2).extrude(12))
        threads.append(Feature("tap", (x, 0.0, 0.0), (0.0, 0.0, 1.0), 4.0, 12.0, thread="M4", tag="handle"))
    return Bought("HANDLE-128-M4", "Furniture pull handle, screw holes 128 mm apart, M4", shape, tuple(threads))


@dataclass(frozen=True)
class SetScrew(Screw):
    """No head, flat point. z = 0 is its outer end and it reaches down from there."""

    head: str = "none"
    grade: str = "45H"

    @property
    def id(self) -> str:
        return f"ISO4026-{self.size}x{self.length:g}-{self.grade}"

    @property
    def key(self) -> float:
        return {"M6": 3.0, "M8": 4.0}[self.size]

    def solid(self) -> cq.Workplane:
        shape = cq.Workplane("XY").circle(self.d / 2).extrude(-self.length)
        return shape.cut(cq.Workplane("XY").polygon(6, self.key / 0.8660254).extrude(-self.d / 2))


@dataclass(frozen=True)
class ShoulderScrew(Screw):
    """ISO 7379. `length` counts from the head to the tip: the ground shoulder, then the thread."""

    shoulder_d: float = 8.0
    shoulder: float = 25.0

    @property
    def id(self) -> str:
        return f"ISO7379-{self.shoulder_d:g}x{self.shoulder:g}-{self.size}"

    @property
    def key(self) -> float:
        return {"M6": 4.0}[self.size]

    def solid(self) -> cq.Workplane:
        shape = cq.Workplane("XY").circle(self.shoulder_d / 2).extrude(-self.shoulder)
        shape = shape.union(cq.Workplane("XY").circle(self.d / 2).extrude(-self.length))
        shape = shape.union(cq.Workplane("XY").circle(6.5).extrude(6.0))
        return shape.cut(cq.Workplane("XY").workplane(offset=6.0).polygon(6, self.key / 0.8660254).extrude(-3))
