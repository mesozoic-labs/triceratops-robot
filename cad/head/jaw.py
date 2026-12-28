# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The lower jaw: frame, lever with clutch, link. Parts TR-H-301 to TR-H-303.

The frame hangs on a shoulder screw on each side, outside the core. Its servo sits in the middle, under the servo of the
tilt, and moves the jaw through a clutch, a lever and a link. The clutch limits what a finger between the beaks can feel.
The frame is drawn with the mouth shut.

On the robot the front hips pass close under the chin when the head looks down and to the side. That is why the rails lie
high and close together, and why the pads for the skin sit in front of the hips and behind them.
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq

from . import layout as L
from .layout import DISC_D, DISC_T
from .neck import EAR_R, NYLON, link
from .shapes import Part, box, cyl, hull, nut_seat, slab, union
from .skull import HINGE_Y, JAW_SERVO, JAW_SLOT_AT, JAW_SLOT_R, STRUT_Y
from .skull import JAW_SPRING as SPRING_TOP

ARM_Y = (HINGE_Y[1] + 0.4, HINGE_Y[1] + 5.1)    # inner and outer face of the arm at the hinge. The shoulder is 5.5 long there
PIN_WEB = 2.2                                   # between head and nut of the stop pin
CROSS_X, CROSS_Z = (381.4, 391.4), (34.0, 47.4) # member that joins both sides. Above it the core begins at z = 50
RAIL = ((386.0, 47.4), (419.0, 26.9), (466.0, 26.9))    # middle of each rail, x and y
RAIL_T, RAIL_Z = 4.6, (36.5, 47.5)
EDGE = 2.5                                      # cut off the lower outer edges: there the skin passes the hip of a front leg
CHIN_X, CHIN_Z = (462.8, 466.6), (28.0, 47.5)   # plate at the front end of the rails
PAD_Z = 28.0                                    # face of the pads for the skin
LUG_Y = (JAW_SERVO[1] + 3.0, JAW_SERVO[1] + 8.0)    # level with the lever, so that the link lies flat on both
SKIN_PADS = ((395.0, 42.6), (471.0, 19.5))      # x, y of the nuts for the lower jaw's skin. Its screws come from below
SPRING_AT = (397.6, 24.4)                       # x, z of the other end of the spring


def pin_place() -> tuple[float, float]:
    """x, z of the stop pin, mouth shut."""
    a = math.radians(JAW_SLOT_AT)
    return L.JAW[0] + JAW_SLOT_R * math.cos(a), L.JAW[2] + JAW_SLOT_R * math.sin(a)


def bridge(low: list[tuple[float, float, float]], high: list[tuple[float, float, float]]) -> cq.Workplane:
    """A solid with straight flanks between two faces with the same number of corners."""
    wires = [cq.Wire.makePolygon([cq.Vector(*p) for p in face], close=True) for face in (low, high)]
    return cq.Workplane(obj=cq.Solid.makeLoft(wires, True))


def plank(inside: list[tuple[float, float]], outside: list[tuple[float, float]], z0: float, z1: float) -> cq.Workplane:
    """A flat piece on the left side between two rows of points (x, y), without its lower outer edge."""
    low, high = ([(*p, z) for p in inside] + [(x, y - cut, z) for x, y in reversed(outside)] for z, cut in ((z0, EDGE), (z0 + EDGE, 0.0)))
    return bridge(low, high).union(bridge(high, [(x, y, z1) for x, y, _ in high]))


def _side() -> cq.Workplane:
    x, _, z = L.JAW
    y0, y1 = ARM_Y
    px, pz = pin_place()
    plate = hull("y", [(x, z, 7.6), (px, pz, 5.6), (365.6, 57.6, 5.8)], y0, y1)
    plate = union(plate, cyl("y", 11.2, (px, y0, pz), 3.5 + PIN_WEB))
    # From the hinge the arm dives under the beam of the core, then a rail runs to the chin
    def face(z: float, x0: float, x1: float, y0: float, y1: float) -> list:
        return [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]
    # This piece bears the most when somebody pulls at the open mouth: thicker and wider than the arm
    x0, x1, x2, x3, out = 355.4, 371.4, 362.0, 379.0, y1 + 1.8
    dive = bridge([(x0, y0, 55.0), (x1, y0, 55.0), (x1, out, 51.4), (x0, out, 51.4)],
                  [(x2, 50.0, 44.6), (x3, 50.0, 44.6), (x3, 55.0, 38.0), (x2, 55.0, 38.0)])
    dive = dive.union(slab("x", [(y0, 51.4), (out, 51.4), (out, 56.6), (y1, 58.4), (y0, 58.4)], x0, x1))
    a, b, c = RAIL
    half, bend = RAIL_T / 2, math.atan2(a[1] - b[1], b[0] - a[0])
    wide, turn = half / math.cos(bend), half * math.tan(bend / 2)           # half its width along y, and how the bend moves its corners
    rail = plank([(a[0], a[1] - wide), (b[0] - turn, b[1] - half), (c[0], c[1] - half)],
                 [(a[0], a[1] + wide), (b[0] + turn, b[1] + half), (c[0], c[1] + half)], *RAIL_Z)
    knee = plank([(363.0, 50.0), (375.0, 47.0), (CROSS_X[0], 43.0), (CROSS_X[1], 43.0)],
                 [(363.0, 54.6), (376.0, 54.6), (CROSS_X[1], 48.4)], CROSS_Z[0], CROSS_Z[1] - 1.0)
    return union(plate, dive, rail, knee)


@lru_cache
def frame() -> Part:
    (x0, x1), (z0, z1) = CROSS_X, CROSS_Z
    side = _side()
    cross = box((x0, x1), (-46.0, 46.0), (z0, z1)).cut(box((x0 + 2.8, x1 + 1), (-42.0, 42.0), (z0 - 1, z1 - 3.0)))
    cross = cross.cut(slab("y", [(x0 - 1, z1 - 2.2), (x0 - 1, z1 + 1), (x0 + 2.2, z1 + 1)], -42.0, 42.0))     # the lever of the turn passes
    c0, c1 = CHIN_X
    chin = box((c0, c1), (-RAIL[2][1] - RAIL_T / 2, RAIL[2][1] + RAIL_T / 2), (RAIL_Z[0] + EDGE, CHIN_Z[1])).union(
        box((c0, c1), (-25.0, 25.0), (CHIN_Z[0], CHIN_Z[1])))
    # Lug for the link
    lx, lz = L.JAW_LUG
    y0, y1 = LUG_Y
    lug = hull("y", [(lx, lz, 5.6), (388.0, z1 - 1.5, 4.0), (391.0, z1 - 4.0, 4.0)], y0, y1).union(cyl("y", 5.4, (lx, y1 - 0.5, lz), 1.0))
    lug = lug.union(box((x0 + 1, x1), (y0, y1), (z0, z1 - 2)))
    # Eye for the spring, with room for its first turn
    sx, sz = SPRING_AT
    eye = hull("y", [(sx, sz, 2.9), (x0 + 2.6, z0 - 0.2, 2.6), (x0 + 1.5, z0 + 6, 1.4)], *STRUT_Y)
    up = (SPRING_TOP[0] - sx, 0.0, SPRING_TOP[1] - sz)
    from_eye = 4.0 / math.hypot(up[0], up[2])
    eye = eye.cut(cyl(up, 6.4, (sx + up[0] * from_eye, sum(STRUT_Y) / 2, sz + up[2] * from_eye), 12.0))
    more = [side, side.mirror("XZ"), cross, chin, lug, eye]
    for x, y in SKIN_PADS:
        for s in (1, -1):
            more.append(cyl("z", 10.4, (x, s * y, PAD_Z), 9.0 if x > c0 else RAIL_Z[1] - PAD_Z))
    solid = union(*more)
    part = Part("TR-H-301", "Jaw frame", solid, material=NYLON, process="print")
    x, _, z = L.JAW
    px, pz = pin_place()
    for s in (1, -1):
        part.hole((x, s * ARM_Y[1], z), (0, -s, 0), 6.15, ARM_Y[1] - ARM_Y[0], through=True, note="turns on the shoulder screw", tag="hinge")
        y = ARM_Y[0] + 3.5
        part.clearance((px, s * (y + PIN_WEB), pz), (0, -s, 0), "M4", 3.5 + PIN_WEB, tag="stop")
        nut_seat(part, (px, s * y, pz), (0, -s, 0), "M4", reach=3.6, tag="stop nut")
        for x1_, y1_ in SKIN_PADS:
            part.clearance((x1_, s * y1_, PAD_Z), "+z", "M3", 9.0, through=False, tag="chin")
            nut_seat(part, (x1_, s * y1_, PAD_Z + 3.0), (0, 0, 1), "M3", slot=(0, -s, 0), reach=9.0, tag="chin nut")
    part.clearance((lx, y1 + 0.5, lz), "-y", "M3", 5.5, tag="link")
    nut_seat(part, (lx, y1 - 2.5, lz), (0, -1, 0), "M3", reach=3.0, tag="link nut")
    part.hole((sx, STRUT_Y[0], sz), "+y", 2.6, STRUT_Y[1] - STRUT_Y[0], through=True, note="spring", tag="spring")
    return part


EAR_TOP = 8.2                                   # the clamp screw passes the case of the tilt's servo: its springs need the room
EAR_BACK = 14.0                                 # degrees that the clamp leans away from the arm: the servo of a lid stands in its way


def _lean(x: float, y: float, z: float) -> tuple[float, float, float]:
    c, s = math.cos(math.radians(EAR_BACK)), math.sin(math.radians(EAR_BACK))
    return (x * c - y * s, x * s + y * c, z)


@lru_cache
def lever() -> Part:
    """Like the clutch lever of the neck, with one long arm. z = 0 lies on the horn, the arm runs along x."""
    t = DISC_T
    arm = math.dist(L.JAW_SHAFT, L.JAW_PIN)
    ring = cq.Workplane("XY").circle(15.2).extrude(t).union(hull("z", [(arm, 0, 5.3), (12.0, 0, 7.5)], 0, t))
    ring = ring.union(cyl("z", 5.4, (arm, 0, t - 0.5), 1.0))
    def leaning(solid: cq.Workplane) -> cq.Workplane:
        return solid.rotate((0, 0, 0), (0, 0, 1), EAR_BACK)
    ears = leaning(box((-6.2, 7.4), (8.0, 22.6), (0.0, EAR_TOP), r=1.5, along="x"))
    solid = ring.union(ears).cut(cyl("z", DISC_D + 0.1, (0, 0, -5), 20)).cut(leaning(box((-0.8, 0.8), (8, 25), (-5, 12))))
    solid = solid.cut(cyl("z", 25.6, (0, 0, t), 5))
    part = Part("TR-H-302", "Jaw lever", solid, material=NYLON, process="print")
    part.clearance((arm, 0, t + 0.5), "-z", "M3", t + 0.5, tag="pin")
    nut_seat(part, (arm, 0, 2.6), (0, 0, -1), "M3", reach=3.0, tag="pin nut")
    part.clearance(_lean(-6.2, EAR_R, EAR_TOP / 2), _lean(1, 0, 0), "M3", 13.6, tag="clamp")
    nut_seat(part, _lean(4.6, EAR_R, EAR_TOP / 2), _lean(1, 0, 0), "M3", reach=4.0, tag="clamp nut")
    return part


@lru_cache
def jaw_link() -> Part:
    return link("TR-H-303", "Jaw link", math.dist(L.JAW_PIN, L.JAW_LUG), quantity=1)
