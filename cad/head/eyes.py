# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Eyes, lids and brows. Parts TR-H-401 to TR-H-410.

An eye is a unit of its own that can be put together and tried on the table: a half ball of clear acrylic, glued to a round
display, in a cup. Round the cup turns the lid, a piece of a thin sphere, driven directly by its servo. The unit stands on
the core with two screws.

A brow is a soft ridge on a shaft that turns in the core. Its servo stands beside the head board and pushes a fork on that
shaft with a small ball.

Everything is drawn in the frame of the left eye: a to the front corner of the eye, b up, h outward, from the middle of the
lens ball. Angles about the axis a: 0 looks outward, 90 up, 180 inward, 270 down.
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq
import numpy as np

from cad.common.part import Feature, Vec

from . import layout as L
from .bought import SMALL
from .neck import NYLON
from .skull import BROW_BOSS, BROW_NOSE, BROW_SHAFT, EYE_LOC, EYE_SCREWS, LID_SERVO_A, LID_SERVO_AT, SOFT
from .shapes import Part, ball, box, cone, cyl, hull, largest, mirrored, nut_seat, slab, union

# --- Lens and cup -----------------------------------------------------------------------------------------------------
LENS_R = L.LENS_D / 2
CUP_R = (19.25, 20.35)                      # inner and outer radius of the cup round the lens
LIP = 17.1                                  # radius of the cup's opening: the lens cannot fall out through it
LID_R = (20.9, 22.2)                        # the lid turns round the cup without touching it
LID_SPAN = 128.0                            # degrees that the lid covers
LID_GAP = 0.7
BLOCK = (195.0, 64.0 - L.LID_STOP[1])       # the lid never comes between these angles. Its two edges stop there
STACK = 4.4                                 # display with its board, behind the lens (estimated, see bought.py)
RING = (-STACK - 0.8, -STACK - 3.4)         # the ring behind it, with 0.8 of foam tape between
RING_SCREW = (17.4, -11.2)                  # a, b of its two screws
BOARD_R, TAB = 18.75, 21.65                 # round board with a tab (maker: 40.4 x 37.5)

# --- Axis of the lid --------------------------------------------------------------------------------------------------
HUB_A = (20.95, 23.4)                       # the lid's two hubs, along a
ARM_A = (23.7, 27.7)                        # rear arm
HORN_A = LID_SERVO_A - SMALL["horn"]         # end of the horn
FACE_A = LID_SERVO_A                        # face of the servo's case
JOURNAL_D = 18.0
STUB_D = 6.0
SERVO_AT = LID_SERVO_AT                     # where the long side of the servo points, about a
GROOVE_AT = SERVO_AT + 45.0                 # the lid's groove, open: 45 degrees from the holes in the horn
SERVO_SCREW = (22.5, 8.0)                   # x, y on the servo: the one of its four holes that a screwdriver reaches
YOKE = (229.0, 285.0)                       # sector of the two arms
YOKE_R = 27.6

BASE_Z = 72.6                               # top of the foot, in the robot's frame


def e(a: float, b: float, h: float) -> Vec:
    """From a, b, h to the x, y, z in which the solids of this file are drawn."""
    return (-a, b, h)


def put(solid: cq.Workplane) -> cq.Workplane:
    """Moves a solid from the frame of the left eye into the head."""
    return cq.Workplane(obj=solid.val().moved(EYE_LOC))


def sphere(r: float) -> cq.Workplane:
    return cq.Workplane("XY").sphere(r)


def sector(start: float, end: float, reach: float = 60.0, half: float = 40.0) -> cq.Workplane:
    """Everything between two angles about the axis a."""
    n = max(2, int(abs(end - start) // 45) + 2)
    points = [(0.0, 0.0)]
    for k in range(n):
        t = math.radians(start + (end - start) * k / (n - 1))
        points.append((reach * math.sin(t), reach * math.cos(t)))           # b, h
    return slab("x", points, -half, half)


def servo_way() -> tuple[tuple[float, float], tuple[float, float]]:
    """b, h of the servo's long side and of the direction across it."""
    t = math.radians(SERVO_AT)
    d = (math.sin(t), math.cos(t))
    return d, (-d[1], d[0])


def on_servo(x: float, y: float, a: float) -> tuple[float, float, float]:
    """A point of the lid's servo: x along its long side, y across, in a, b, h."""
    d, c = servo_way()
    return (a, x * d[0] + y * c[0], x * d[1] + y * c[1])


@lru_cache
def bracket() -> Part:
    """Holds lens, display, lid and servo of the left eye. Its foot stands on the core."""
    # Cup: a thin ring round the lens, open to the front and to the back
    cup = sphere(CUP_R[1]).cut(box((-40, 40), (-40, 40), (-40, -3.4)))
    cup = cup.union(cyl("z", 2 * 19.9, (0, 0, -3.4), 6).intersect(sphere(CUP_R[1])))
    rim = math.sqrt(CUP_R[0] ** 2 - LIP ** 2)
    cup = cup.cut(cyl("z", 2 * LIP, (0, 0, rim - 6), 30))
    # Block under it, hollow and open below. The lid stops on its two edges
    wide = 13.0
    block = box((-wide, wide), (-33, -12), (RING[0], 9.0)).intersect(sector(BLOCK[0], BLOCK[1] + 360))
    block = block.cut(box((1.6 - wide, wide - 1.6), (-40, -12), (2.0, 7.4)).cut(sphere(CUP_R[1] + 1.6)))
    # Yoke: two arms that reach round the lid to its axis
    yoke = sphere(YOKE_R).cut(sphere(CUP_R[0])).intersect(sector(*YOKE)).cut(box((-11.0, 11.0), (-40, 40), (-40, 40)))
    yoke = yoke.intersect(box((-ARM_A[1], ARM_A[1]), (-40, 40), (-40, 40)))
    rear = hull("x", [(0, 0, 5.4), (-15.0, -4.5, 6.8)], ARM_A[0], ARM_A[1])
    # Front arm: a plate with the bearing of the driver, and a sleeve for the servo
    d, c = servo_way()
    front = hull("x", [(0, 0, 11.6), (d[0] * 14.6 + c[0] * 1.8, d[1] * 14.6 + c[1] * 1.8, 9.8), (d[0] * 14.6 - c[0] * 1.8, d[1] * 14.6 - c[1] * 1.8, 9.8)],
                 -FACE_A, -ARM_A[0])
    s, half = SMALL, SMALL["wide"] / 2 + 0.15
    x0, x1 = -s["shaft"] - 0.15, s["long"] - s["shaft"] + 0.15

    def outline(grow: float) -> list[tuple[float, float]]:
        return [on_servo(x, y, 0)[1:] for x, y in ((x0 - grow, -half - grow), (x1 + grow, -half - grow), (x1 + grow, half + grow),
                                                 (x0 - grow, half + grow))]
    sleeve = slab("x", outline(1.6), -FACE_A - 11.0, -FACE_A + 2.5, r=2.0).cut(slab("x", outline(0.0), -FACE_A - 12.0, -FACE_A))
    window = [on_servo(x, y, 0)[1:] for x, y in ((-4.0, -20.0), (19.0, -20.0), (19.0, 20.0), (-4.0, 20.0))]
    sleeve = sleeve.cut(slab("x", window, -FACE_A - 8.6, -FACE_A - 1.6, r=1.5))
    solid = union(cup, block, yoke, rear, front, sleeve)
    # Room for lens, display and lid
    solid = solid.cut(sphere(CUP_R[0])).cut(cyl("z", 2 * CUP_R[0], (0, 0, 0), -30))
    solid = solid.cut(box((-12.0, 12.0), (-TAB - 0.6, 0), (RING[0] - 1, -1.0)))                 # tab of the display's board
    solid = solid.cut(box((-21.2, 21.2), (-15.6, 0.0), (RING[0], -15.0)))                       # feet of the ring
    swing = sphere(LID_R[1] + LID_GAP).cut(sphere(CUP_R[1])).intersect(sector(BLOCK[1], BLOCK[0]))
    solid = solid.cut(swing)
    for side in (1, -1):                                    # its hubs
        solid = solid.cut(cyl("x", 14.0, e(side * 20.4, 0, 0), -side * (ARM_A[0] - 20.4)))
    # Pin in the rear arm: the lid snaps on it when the arm is bent back
    solid = solid.union(cyl("x", STUB_D, e(-ARM_A[0] - 0.5, 0, 0), -(ARM_A[0] + 0.5 - 21.3)).faces("<X").edges().chamfer(0.8))
    body = put(solid)
    # Foot, in the robot's frame. Its rear corner passes the hinge of the jaw
    foot = slab("z", [(359.4, 63.8), (359.4, 54.8), (368.0, 48.5), (378.0, 40.5), (388.6, 40.5), (398.0, 44.0), (398.0, 55.0), (386.0, 66.0),
                      (374.0, 72.0), (364.0, 70.0)], 69.0, BASE_Z)
    foot = foot.cut(put(swing)).cut(put(sphere(CUP_R[0]))).cut(put(slab("x", outline(0.3), -60, -FACE_A)))
    body = union(body.intersect(box((340, 450), (0, 100), (69.0, 140)).union(put(box((-60, -ARM_A[0]), (-60, 60), (-60, 60))))), foot)
    # Behind the display a screwdriver passes to the screw of the servo
    body = body.cut(put(cyl("x", 5.4, e(*on_servo(*SERVO_SCREW, ARM_A[0])), 60)))
    part = Part("TR-H-401", "Eye bracket, left", body, material=NYLON, process="print")
    out = L.way(1, 0, 0)
    part.hole(L.eye(ARM_A[0], 0, 0), out, JOURNAL_D + 0.2, FACE_A - ARM_A[0], through=True, note="bearing of the lid's driver",
              tag="lid bearing")
    part.clearance(L.eye(*on_servo(*SERVO_SCREW, ARM_A[0])), out, "M2", FACE_A - ARM_A[0], head="socket", head_depth=FACE_A - ARM_A[0] - 3.0,
                   tag="servo")
    for x, y in EYE_SCREWS:
        part.clearance((x, y, 69.0), "+z", "M3", BASE_Z - 69.0 + 6.0, tag="foot")
        nut_seat(part, (x, y, 70.6), (0, 0, 1), "M3", reach=12.0, tag="foot nut")
    for side in (1, -1):
        a, b = side * RING_SCREW[0], RING_SCREW[1]
        part.clearance(L.eye(a, b, RING[0]), L.way(0, 0, 1), "M3", 9.0, through=False, tag="ring")
        nut_seat(part, L.eye(a, b, RING[0] + 2.4), L.way(0, 0, 1), "M3", slot=L.way(0, -1, 0), reach=12.0, tag="ring nut")
    return largest(part)


@lru_cache
def bracket_right() -> Part:
    return mirrored(bracket(), "TR-H-402", "Eye bracket, right")


# --- Parts that fit both eyes: each is its own mirror image -----------------------------------------------------------

@lru_cache
def lid() -> Part:
    """Drawn open, in the frame of the left eye. Two equal hubs: the lid fits left and right."""
    r0, r1 = LID_R
    start = L.LID_EDGE_OPEN
    solid = sphere(r1).cut(sphere(r0)).intersect(sector(start, start + LID_SPAN))
    solid = solid.cut(cyl("x", 11.0, (-30, 0, 0), 60))
    way = math.radians(GROOVE_AT)
    for side in (1, -1):
        solid = solid.union(cyl("x", 12.0, e(side * HUB_A[0], 0, 0), -side * (HUB_A[1] - HUB_A[0])).cut(sphere(r0 - 0.2)))
        solid = solid.cut(cone("x", STUB_D + 0.2, STUB_D + 1.8, e(side * (HUB_A[1] - 0.8), 0, 0), -side * 0.81))
        groove = slab("x", [(x * math.sin(way) + y * math.cos(way), x * math.cos(way) - y * math.sin(way))
                            for x, y in ((-7, -1.35), (7, -1.35), (7, 1.35), (-7, 1.35))], -side * (HUB_A[1] - 2.0), -side * 30.0)
        solid = solid.cut(groove)
    part = Part("TR-H-403", "Lid", put(solid), material=NYLON, process="print", quantity=2,
                notes=("Smooth the two long edges with fine paper",))
    for side in (1, -1):
        part.hole(L.eye(side * HUB_A[1], 0, 0), L.way(-side, 0, 0), STUB_D + 0.2, HUB_A[1] - HUB_A[0] + 0.6, through=True, note="axis of the lid",
                  tag="axis")
    return part


@lru_cache
def display_ring() -> Part:
    """Presses display and lens into the cup from behind, with a strip of foam tape between. Open below for the plug."""
    h0, h1 = RING
    solid = cyl("z", 37.6, (0, 0, h0), h1 - h0)
    for side in (1, -1):
        solid = solid.union(box((side * 12.0, side * 20.9), (-15.0, -7.4), (h0, h1), r=2.0))
    solid = solid.cut(cyl("z", 29.4, (0, 0, h0 + 1), -6)).cut(box((-11.2, 11.2), (-40, -4.0), (h0 + 1, h1 - 1)))
    solid = solid.intersect(sphere(CUP_R[1] - 0.1).union(box((-30, 30), (-30, -5.0), (-20, 0))))
    part = Part("TR-H-404", "Display ring", put(solid), material=NYLON, process="print", quantity=2)
    for side in (1, -1):
        part.clearance(L.eye(side * RING_SCREW[0], RING_SCREW[1], h1), L.way(0, 0, 1), "M3", h0 - h1, tag="ring")
    return part


@lru_cache
def lid_driver() -> Part:
    """Between horn and lid. z = 0 lies on the horn. Its rim turns in the bracket, its tongue in the groove of the lid."""
    thick = HORN_A - ARM_A[0] - 0.1
    solid = cyl("z", JOURNAL_D, (0, 0, 0), thick).union(cyl("z", STUB_D, (0, 0, 0), HORN_A - HUB_A[0] - 0.3))
    solid = solid.union(box((-5.3, 5.3), (-1.25, 1.25), (0, HORN_A - HUB_A[1] + 1.8)))
    part = Part("TR-H-405", "Lid driver", solid, material=NYLON, process="print", quantity=2)
    q = SMALL["circle"] / math.sqrt(2)
    for x, y in ((q, q), (-q, q), (-q, -q), (q, -q)):
        part.clearance((x, y, thick), "-z", "M2", thick, head="socket", head_depth=1.7, tag="horn")
    return part


# --- Brow -------------------------------------------------------------------------------------------------------------
COLLAR = (BROW_BOSS[1] + 0.1, BROW_BOSS[1] + 2.5)
NECK_D, KEY = 11.0, 8.4                     # shaft outside, and across its two flats
KEY_H = (18.0, 25.0)
RIDGE_H = (18.6, 29.3)                      # hub of the ridge on that end
FORK_H = (-20.3, -12.3)                     # hub of the fork on the shaft. Its outer face and the collar hold the shaft lengthways
FORK_MID = (FORK_H[0] + FORK_H[1]) / 2
BALL_D = 6.0                                # ball on the crank
BROW_LINE = ((-27.4, 12.2), (-23.5, 17.5), (-17.5, 22.5), (-9.5, 26.0), (0.0, 27.0), (9.5, 25.2), (17.5, 20.3), (23.0, 13.0), (25.0, 7.0))
UNDER = ((0.0, 22.2), (20.0, 22.2), (28.0, 21.9), (36.0, 21.3), (42.0, 20.6), (48.0, 19.9), (60.0, 19.7))


def under(r: float) -> float:
    """Height of the brow's lower face over the middle of the lens, at this distance from its axis. The brow turns, so
    lid and skin must stay under this height all the way round (calculated for 25 degrees up and down)."""
    for (r0, h0), (r1, h1) in zip(UNDER, UNDER[1:]):
        if r <= r1:
            return h0 + (h1 - h0) * (r - r0) / (r1 - r0)
    return UNDER[-1][1]


def fork_way() -> float:
    """Direction of the fork at zero, in degrees from a to b."""
    a, b, _ = L.in_eye(L.crank_ball())
    return math.degrees(math.atan2(b - L.BROW_AT[1], a - L.BROW_AT[0]))


@lru_cache
def brow_shaft() -> Part:
    """z is the axis, 0 the plane through the middle of the lens. The gap in the collar points to +x."""
    r0, r1 = BROW_SHAFT / 2, NECK_D / 2
    collar = cyl("z", 14.0, (0, 0, COLLAR[0]), COLLAR[1] - COLLAR[0])
    half = math.radians(NOSE_HALF + L.BROW_STOP[1])
    gap = slab("z", [(0, 0), (20 * math.cos(half), -20 * math.sin(half)), (40, 0), (20 * math.cos(half), 20 * math.sin(half))], COLLAR[0] - 1, COLLAR[1])
    collar = collar.cut(gap.cut(cyl("z", 2 * r0, (0, 0, 0), 40)))
    solid = cyl("z", 2 * r0, (0, 0, FORK_H[0]), COLLAR[0] + 1 - FORK_H[0]).union(collar)
    head = cyl("z", 2 * r1, (0, 0, COLLAR[1] - 0.01), KEY_H[1] - COLLAR[1])
    for s in (1, -1):
        head = head.cut(box((-10, 10), (s * KEY / 2, s * 10), (KEY_H[0], 40)))
    part = Part("TR-H-406", "Brow shaft", solid.union(head), material=NYLON, process="print", quantity=2)
    part.clearance((0, 0, KEY_H[1]), "-z", "M3", 12.5, through=False, tag="ridge")
    nut_seat(part, (0, 0, KEY_H[1] - 7.7), (0, 0, -1), "M3", slot=(-1, 0, 0), reach=8.0, tag="ridge nut")
    return part


NOSE_HALF = 20.0                            # half the width of the stop on the core, in degrees


def in_fork(v: Vec, point: bool = True) -> Vec:
    """A point (or a direction) of the head in the frame of the left fork, at brow 0: x along its legs, z inward."""
    t = math.radians(fork_way())
    a, b, h = L.in_eye(v) - np.array([*L.BROW_AT, FORK_MID]) if point else [float(np.dot(v, w)) for w in (L.EYE_U, L.EYE_V, L.EYE_N)]
    return (a * math.cos(t) + b * math.sin(t), b * math.cos(t) - a * math.sin(t), -h)


@lru_cache
def brow_fork() -> Part:
    """Clamped on the inner end of the shaft. The ball of the crank runs between its two legs. x points along the legs.
    When a blow hits the brow the hub slips on the shaft."""
    half = (FORK_H[1] - FORK_H[0]) / 2
    solid = cyl("z", 13.6, (0, 0, -half), 2 * half).edges().chamfer(1.2).union(hull("z", [(0, 0, 5.8), (10.0, 0, 5.8)], -2.6, 2.9))
    ears = slab("x", [(-15.0, -half + 1.8), (-13.2, -half), (0, -half), (0, half), (-13.2, half), (-15.0, half - 1.8)], -5.6, 5.6)
    solid = solid.union(ears.intersect(box((-5.6, 5.6), (-15.0, 2), (-half, half), r=1.5)))
    wide = BALL_D / 2 + 0.08
    solid = solid.cut(box((7.6, 30), (-wide, wide), (-9, 9))).cut(box((13.8, 30), (-9, 9), (-9, 9)))
    for low, end in ((-1.2, -2.7), (1.5, 3.0)):             # the slot opens to both faces, because the crank swings in it
        solid = solid.cut(slab("x", [(-wide, low), (wide, low), (wide + 0.9, end), (-wide - 0.9, end)], 7.6, 30))
    solid = solid.cut(box((-0.7, 0.7), (-20, 0), (-9, 9)))
    part = Part("TR-H-407", "Brow fork", solid, material=NYLON, process="print", quantity=2)
    # What it passes when the brow moves: the open lid, the horn of the servo and an edge of its case
    x, y, z = L.BROW_SERVO
    t = math.radians(fork_way())
    here = cq.Plane(origin=L.eye(*L.BROW_AT, FORK_MID), xDir=L.way(math.cos(t), math.sin(t), 0), normal=L.way(0, 0, -1)).location
    half, end = SMALL["wide"] / 2 + 0.7, SMALL["long"] - SMALL["shaft"] + 0.7
    case = box((x - SMALL["shaft"] - 0.7, x + end), (y - half, y + half), (z - 0.7, z + 20.0))
    case = cq.Workplane(obj=case.val().moved(here.inverse))
    lens, horn, up = in_fork(tuple(L.EYE_C)), in_fork((x, y, z - 3.6)), in_fork((0, 0, 1), point=False)
    rooms = [room.rotate((0, 0, 0), (0, 0, 1), t) for t in (-25.0, -12.5, 0.0, 12.5, 25.0)
             for room in (ball(2 * (LID_R[1] + 0.7), lens), cyl(up, 17.6, horn, 4.4), case)]
    part.take(*rooms, *(room.mirror("XY") for room in rooms))       # on the right side of the head the fork is turned over
    part.hole((0, 0, half), "-z", BROW_SHAFT + 0.1, 2 * half, through=True, note="slips on the shaft", tag="shaft")
    part.clearance((5.6, -10.6, 0), "-x", "M3", 11.2, tag="clamp")
    nut_seat(part, (-3.2, -10.6, 0), (-1, 0, 0), "M3", reach=4.0, tag="clamp nut")
    return largest(part)


@lru_cache
def brow_crank() -> Part:
    """On the horn of the brow's servo. z = 0 lies on the horn, the arm runs along x."""
    r, deep = L.BROW_BALL[0], L.BROW_BALL[1] - SMALL["horn"]
    solid = cyl("z", 16.0, (0, 0, 0), 3.1).cut(box((6.3, 9), (-9, 9), (-1, 4))).union(cyl("z", 7.6, (0, 0, 0), deep + 3.5))
    solid = solid.union(box((0, 9.6), (-2.2, 2.2), (deep - 3.5, deep + 3.5)))
    solid = solid.union(cone("x", 4.4, 3.6, (9.0, 0, deep), r - 9.0)).union(ball(BALL_D, (r, 0, deep)))
    part = Part("TR-H-408", "Brow crank", solid, material=NYLON, process="print", quantity=2)
    q = SMALL["circle"] / math.sqrt(2)
    for x, y in ((q, q), (-q, q), (-q, -q), (q, -q)):
        part.clearance((x, y, 3.1), "-z", "M2", 3.1, tag="horn")
    return part


@lru_cache
def brow() -> Part:
    """The ridge itself, soft. Thick over the rear corner of the eye, thin in front."""
    line = cq.Edge.makeSpline([cq.Vector(-a, b, 0) for a, b in BROW_LINE])
    pa, pb = L.BROW_AT
    count = 25
    wires = []
    for k in range(count):
        t = 0.02 + 0.98 * k / (count - 1)
        p, way = line.positionAt(t), line.tangentAt(t)
        side = cq.Vector(-way.y, way.x, 0)
        low = under(math.hypot(-p.x - pa, p.y - pb))
        # as in the picture that the owner chose: full at the rear, thinner from the middle on, with five soft scales
        fat = min(1.0, (1.0 - t) / 0.55 + 0.02) ** 0.6 * (0.93 + 0.07 * abs(math.sin(5 * math.pi * t)) ** 0.7)
        wide, high = max(1.6, 6.0 * fat), max(1.8, 6.6 * fat)
        a, b = p - side * wide, p + side * wide
        lift = cq.Vector(0, 0, low)
        top = p + cq.Vector(0, 0, low + high)
        wires.append(cq.Wire.assembleEdges([cq.Edge.makeLine(b + lift, a + lift), cq.Edge.makeThreePointArc(a + lift, top, b + lift)]))
    ridge = cq.Workplane(obj=cq.Solid.makeLoft(wires))
    h0, h1 = RIDGE_H
    solid = ridge.union(cyl("z", 16.0, (-pa, pb, h0), h1 - h0).edges(">Z").fillet(2.4))
    # Its bore ends 1 mm above the shaft: the screw squeezes that floor on the end of the shaft
    key = cyl("z", NECK_D + 0.2, (-pa, pb, h0 - 1), KEY_H[1] - h0 + 1)
    for s in (1, -1):
        flat = box((-10, 10), (s * (KEY / 2 + 0.05), s * 10), (0, 60)).rotate((0, 0, 0), (0, 0, 1), 180.0 - KEY_WAY)
        key = key.cut(flat.translate((-pa, pb, 0)))
    solid = solid.cut(key).cut(cyl("z", 7.8, (-pa, pb, KEY_H[1] + 1.0), 20)).cut(cyl("z", 3.4, (-pa, pb, 20), 20))
    part = Part("TR-H-409", "Brow, left", put(solid), material=SOFT, process="print")
    part.add(Feature("hole", L.eye(pa, pb, KEY_H[1] + 1.0), L.way(0, 0, -1), 3.4, 1.0, True, tag="ridge"))
    return part


KEY_WAY = BROW_NOSE                         # the flats of the key run along the gap in the collar


@lru_cache
def brow_right() -> Part:
    return mirrored(brow(), "TR-H-410", "Brow, right")
