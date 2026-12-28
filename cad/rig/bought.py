# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Bought parts that only the rig needs, in simple shapes. The rest comes from cad/common/frame.py and fasteners.py.

Sizes are typical ones. Next to each stands where they come from and what was not checked.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq

from cad.common.fasteners import NUT, Bought
from cad.common.frame import ROD_END
from cad.common.part import Feature

# SM-35 with M8 inserts. Two makers' tables: 35 high, 28 across the face, inserts 10 and 11 deep.
INSULATOR_H, INSULATOR_D, INSULATOR_THREAD = 35.0, 28.0, 10.0
HEX_HEAD = {"M8": (13.0, 5.3)}          # across flats, height (ISO 4017)
LARGE_WASHER = {"M8": (24.0, 8.4, 2.0)}     # outside, hole, thickness (DIN 9021)
THRUST = (16.0, 8.0, 5.0)               # F8-16M: outside, bore, height
TEE_NUT = (22.0, 9.5, 11.0, 1.5)        # M8: flange (not verified) and barrel across, barrel long, flange thick
# Die spring for a 20 mm hole and a 10 mm rod, 25 mm long, red (ISO 10243). Its rate in N/mm and the most it may give in
# service (mm), from a shop's table for its R20-025.
SPRING_D, SPRING_BORE, SPRING_L, SPRING_RATE, SPRING_MOST = 18.4, 10.4, 25.0, 216.0, 7.5


@lru_cache
def insulator() -> Bought:
    """Stands on z = 0. A threaded insert at each end, no metal from one end to the other."""
    h, r = INSULATOR_H, INSULATOR_D / 2
    outline = [(0, 0), (r, 0), (r, 7), (r - 3, 11), (r - 3, h - 11), (r, h - 7), (r, h), (0, h)]
    shape = cq.Workplane("XZ").polyline(outline).close().revolve(360, (0, 0, 0), (0, 1, 0))
    shape = shape.cut(cq.Workplane("XY").circle(4).extrude(INSULATOR_THREAD))
    shape = shape.cut(cq.Workplane("XY").workplane(offset=h).circle(4).extrude(-INSULATOR_THREAD))
    threads = (Feature("tap", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 8.0, INSULATOR_THREAD, thread="M8", tag="foot"),
               Feature("tap", (0.0, 0.0, h), (0.0, 0.0, -1.0), 8.0, INSULATOR_THREAD, thread="M8", tag="top"))
    return Bought("INSULATOR-35-M8", "Busbar insulator 35 mm high, M8 inserts at both ends (sold as SM-35 M8), "
                  "glass-filled polyester", shape, threads)


@lru_cache
def hex_bolt(length: float) -> Bought:
    """M8. Head below z = 0, thread above it, right up to the head. Not a `Screw`: a thin nut holds it, not a thread."""
    across, head = HEX_HEAD["M8"]
    shape = cq.Workplane("XY").polygon(6, across / math.cos(math.pi / 6)).extrude(-head)
    shape = shape.union(cq.Workplane("XY").circle(4).extrude(length))
    return Bought(f"ISO4017-M8x{length:g}-8.8", f"Hexagon head screw M8 × {length:g}, threaded up to the head "
                  "(ISO 4017 or DIN 933), class 8.8", shape)


@lru_cache
def large_washer() -> Bought:
    outside, hole, thick = LARGE_WASHER["M8"]
    return Bought("DIN9021-M8", "Large washer M8, 24 × 8.4 × 2 mm (DIN 9021)",
                  cq.Workplane("XY").circle(outside / 2).circle(hole / 2).extrude(thick))


@lru_cache
def thrust_bearing() -> Bought:
    """Lies on z = 0. The upper half turns against the lower one."""
    outside, bore, high = THRUST
    shape = cq.Workplane("XY").circle(outside / 2).circle(bore / 2 + 0.1).extrude(high)
    groove = cq.Workplane("XY").workplane(offset=high / 2 - 0.6).circle(outside / 2 + 1).circle(outside / 2 - 0.8)
    return Bought("F8-16M", "Thrust ball bearing 8 × 16 × 5 mm", shape.cut(groove.extrude(1.2)))


@lru_cache
def spring(length: float = SPRING_L) -> Bought:
    """The die spring of the brake, stands on z = 0, pressed to `length`. Rings on a tube: a real coil takes seconds."""
    turns, r, bore = 6, SPRING_D / 2, SPRING_BORE / 2
    high = length / (turns + (turns - 1) * 0.45)
    shape = cq.Workplane("XY").circle(bore + 1.2).circle(bore).extrude(length)
    for n in range(turns):
        coil = cq.Workplane("XY").workplane(offset=n * 1.45 * high).circle(r).circle(bore).extrude(high)
        shape = shape.union(coil)
    return Bought("DIESPRING-20x10x25-RED", "Die spring, red (heavy load, ISO 10243), for a 20 mm hole and a 10 mm "
                  "rod, 25 mm long, about 216 N per mm", shape)


@lru_cache
def guard_sheet(side: float, thick: float) -> Bought:
    """Clear sheet, stands on z = 0, its middle on y = 0."""
    shape = cq.Workplane("XY").box(side, thick, side, centered=(True, True, False))
    return Bought("SHEET-PC-405x405x4", "Clear polycarbonate sheet 405 × 405 × 4 mm or 16 × 16 × 3/16 in, not acrylic",
                  shape)


@lru_cache
def friction_ring(outside: float, inside: float, thick: float) -> Bought:
    shape = cq.Workplane("XY").circle(outside / 2).circle(inside / 2).extrude(thick)
    return Bought("CORK-COASTER-100x6", "Round cork coaster, 100 mm (4 in) across, 6 mm (1/4 in) thick, plain cork, "
                  "not coated", shape)


@lru_cache
def rod_end(lean: float = 0.0) -> Bought:
    """Male rod end M8. The middle of its ball is the origin and the shank runs along -z.

    lean: degrees between the bore of the ball and the y axis, turned about x. The ball swivels in its housing, so the
    load line may stand a little askew while the screw through the ball stays square."""
    r = ROD_END["M8"]
    ball_r = r["ball_d"] / 2
    shape = cq.Workplane("XZ").circle(r["head_d"] / 2).extrude(r["head_width"] / 2, both=True)
    shape = shape.union(cq.Workplane("XY").circle(5.5).extrude(-(r["length"] - r["thread"])))
    shape = shape.union(cq.Workplane("XY").circle(4).extrude(-r["length"]))
    shape = shape.cut(cq.Workplane("XY").sphere(ball_r))
    ball = cq.Workplane("XY").sphere(ball_r).intersect(cq.Workplane("XY").box(20, r["ball_width"], 20))
    ball = ball.cut(cq.Workplane("XZ").circle(r["bore"] / 2).extrude(20, both=True))
    shape = shape.union(ball.rotate((0, 0, 0), (1, 0, 0), lean))
    return Bought("ROD-END-M8-MALE", "Rod end, male M8 right-hand thread, bore 8 mm, PTFE-lined and free of play "
                  "(size SA8T/K)", shape)


@lru_cache
def toothed_washer() -> Bought:
    """M8. Bites through the anodized skin of a profile, so that an earth wire makes contact. Lies on z = 0."""
    return Bought("DIN6797-A-M8", "Toothed lock washer M8, outside teeth (DIN 6797 A)",
                  cq.Workplane("XY").circle(7.5).circle(4.2).extrude(0.8))


@lru_cache
def tee_nut() -> Bought:
    """M8. The underside of the board is z = 0 and the barrel stands in its hole, upward. The prongs are left out."""
    flange, barrel, high, thick = TEE_NUT
    shape = cq.Workplane("XY").circle(barrel / 2).extrude(high)
    shape = shape.union(cq.Workplane("XY").circle(flange / 2).extrude(-thick)).cut(
        cq.Workplane("XY").workplane(offset=-thick).circle(4).extrude(high + thick))
    thread = Feature("tap", (0.0, 0.0, high), (0.0, 0.0, -1.0), 8.0, high + thick, through=True, thread="M8",
                     tag="thread")
    return Bought("TEENUT-M8", "Tee nut M8 × 1.25 for wood, four prongs, barrel 9.5 mm across and 9 to 15 mm long",
                  shape, (thread,))


@dataclass(frozen=True)
class Stock:
    """What a builder may get, in mm: the sheets that the rig is cut from, and the load cell. Nothing else changes."""

    name: str
    plate: float                        # aluminium: drive plates, face plate, ring, lever arm. Steel: the disc
    spacer: float                       # aluminium: the four small spacers
    board: float                        # plywood
    guard: tuple[float, float]          # polycarbonate: side, thickness
    cell: float = 76.2                  # height of the load cell


METRIC = Stock("metric", 6.0, 5.0, 18.0, (405.0, 4.0))
INCH = Stock("inch", 6.35, 4.76, 18.3, (406.4, 4.76))       # 1/4, 3/16, 23/32 ("3/4 in" plywood), 16 × 16 × 3/16
MIXED = Stock("6 mm with 3/16 in", 6.0, 4.76, 18.0, (405.0, 4.0))   # fits. 1/4 in with 5 mm does not: see the spacers
CELLS = (60.0, 88.0)                    # the lowest and the highest load cell that fits
CELL_MOST = (53.0, 18.0)                # and how wide and how thick it may be
BRACKETS = (4.0, 8.0)                   # thickness of a bracket's leg that M8 × 16 fits. The model has 6 mm

assert NUT["M8"][0] == HEX_HEAD["M8"][0]        # one 13 mm wrench turns every M8 nut and the head of the center bolt
