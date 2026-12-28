# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The frame of the skull: everything that tilts with the head hangs on it. Parts TR-H-201 to TR-H-203.

The core is a roof with two webs. In the middle it lies on the bearings of the tilt. In front hangs the mast with the
servos of tilt and jaw, at the sides stand the shelves for the eyes, and two beams reach back to the hinges of the jaw.
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq
import numpy as np

from cad.common.part import Vec

from . import layout as L
from .bought import BALANCE_SPRING, SMALL
from .layout import PX, PZ, RZ
from .neck import (COLLAR_D, COLLAR_X, HOOK_X, HUB_D, HUB_X, NYLON, ROLL_D, ROLL_LIP, ROLL_W, SPRING_EYE, SPRING_LUG,
                   SPRING_Y, cage_clamp)
from .shapes import Part, arc_slot, ball, box, cyl, hull, largest, nut_seat, plane, slab, union

SOFT = "TPU (MJF)"
ROOF = (122.5, 125.5)                       # behind the hub the neck reaches up to z 121 when the nose goes up
HUB = (PX + HUB_X[0], PX + HUB_X[1])
SPLIT = 0.4                                 # gap between core and cap, so that the screws clamp the bearings
CAP_SCREWS = ((364.0, 28.5), (376.0, 28.5))
FLANGE_Y, FLANGE_T = 33.0, 5.8
CAGE_WAY = 15.9                             # half the width of the opening in front of the hub: the cage goes in from above

BOARD_X, BOARD_Y, BOARD_Z = (298.0, 378.0), (-25.0, 25.0), 130.0        # head board TR-H-703, lower face
BOARD_HOLE = 4.0                            # its holes, from both edges

WEB_Y = (27.6, 30.6)
WEB_X = (381.0, 393.0)                      # where the webs go down past the eyes
HINGE_Y = (61.0, 65.5)                      # inner and outer face of the beam at the hinge of the jaw
HINGE_NUT_Y = 59.0                          # here the shoulder of its screw ends, 12 long, against a thin nut
JAW_SLOT_R, JAW_SLOT_AT, JAW_SLOT = 13.5, 130.0, 4.3    # slot for the stop pin of the jaw: radius, angle at zero, width
JAW_KEY = (14.6, 70.4)                      # y, z of a hole in the front plate: way to the screw of the jaw's clutch, mouth 12 degrees open
JAW_SPRING = (399.0, 53.0)                  # x, z where its spring hangs in the strut
SHELF = 69.0                                # top of the beam. The unit of an eye stands on it
BEAM_Z = (54.0, SHELF)
EYE_SCREWS = ((363.8, 59.4), (382.5, 47.5))
TIE_X, TIE_Z = (381.0, 384.6), (50.0, 66.0)     # joins the two webs in front of the neck. The claws of the cage swing above it
STRUT_Y, STRUT_Z = (-18.5, -15.5), (50.0, 69.5) # joins the tie to the mast, on the right of the jaw's lever

ROLL_SERVO = (412.0, 0.0, RZ)               # face of the case. The horn looks back to the neck, the long side down
JAW_SERVO = (L.JAW_SHAFT[0], 7.5, L.JAW_SHAFT[1])       # face of the case. The horn looks to the left, the long side forward
MAST_Y = (10.3, 12.7)
FRONT_X = (455.5, 458.7)                    # plate that carries the snout
FRONT_PADS = ((14.0, 56.0), (14.0, 86.0))   # y, z of its nuts
TOP_PADS = (388.0, 29.0)                    # x, y of a nut in the upper edge of each web
TRAY_PAD, TRAY_PAD_Y = (336.5, 122.0), 66.0 # x, z of a nut outside on the tray, y of its face
BEAM_PAD = (378.5, 58.17, 61.2)             # the same on the outside of the beam, near the corner of the mouth
BEAM_OUT = (0.5062, 0.8624, 0.0)            # where that one looks

LID_SERVO_AT, LID_SERVO_A = 240.0, 31.6     # servo of a lid: where its long side points about the axis of the lid, face of its case

# Tray on each side of the board for the servo of a brow. It also ties the ear of the frill to the hub
BROW_SERVO = L.BROW_SERVO                   # face of the case. The horn looks down, the long side forward
TRAY_X, TRAY_Y = (329.6, 370.0), (36.8, 61.2)   # outside of its walls
TRAY_WALL, TRAY_Z = 2.2, (116.0, 128.0)
BROW_BOSS, BROW_SHAFT, BROW_BOSS_D = (-12.0, 9.5), 8.0, 12.4            # bearing of the brow along n
BROW_NOSE = 215.0                           # the stop of the brow on that bearing, angle from u to v
FORK_ROOM = (-21.2, -11.6)                  # the clamp on the inner end of the shaft swings between these heights along n

# Ear of the frill: a round boss of the frill sits in the hole, two screws hold it. Without the screws the frill can turn
# in the hole, and a servo fits on the inside: that is how it can move one day
FRILL_Y = (49.5, 55.5)
FRILL_PIVOT, FRILL_BORE = (317.0, 134.0), 17.6
FRILL_SCREWS = ((303.5, 141.0), (311.0, 149.0))


def eye_solid(solid: cq.Workplane) -> cq.Workplane:
    """Moves a solid drawn in the frame of the left eye into the head. There x looks back, y up, z outward."""
    return cq.Workplane(obj=solid.val().moved(EYE_LOC))


EYE_LOC = cq.Plane(origin=tuple(L.EYE_C), xDir=tuple(-L.EYE_U), normal=tuple(L.EYE_N)).location


def both(solid: cq.Workplane) -> cq.Workplane:
    return solid.union(solid.mirror("XZ"))


def corners(shaft: Vec, long: Vec, side: Vec) -> list[Vec]:
    """The four corner screws of a small servo, on the plane through `shaft`."""
    return [tuple(s + x * a + y * b for s, a, b in zip(shaft, long, side)) for x, y in SMALL["corner"]]


def _tray() -> cq.Workplane:
    """The tray on the left, with the ear of the frill behind it and the bearing of the brow at its outer front corner."""
    (x0, x1), (y0, y1), (z0, z1), t = TRAY_X, TRAY_Y, TRAY_Z, TRAY_WALL
    top = ROOF[1]
    face = BROW_SERVO[2]
    solid = box((x0, x1), (y0, y1), (z0, z1)).cut(box((x0 + 3.4, x1 - t), (y0 + t - 0.2, y1 - t + 0.2), (face, z1 + 1)))
    solid = solid.union(box((x0, x0 + 3.4), (y0, y1), (z0, z1 + 5)))
    ramp = [(x0 + 1, z1 - 1), (x0 + 1, z1 + 5), (x0 + 8, z1 + 5), (x0 + 24, z1), (x0 + 24, z1 - 1)]        # a pull at the frill bends the tray here
    solid = solid.union(slab("y", ramp, y0, y0 + t - 0.2)).union(slab("y", ramp, y1 - t + 0.2, y1))
    solid = solid.union(cyl("y", 10.4, (TRAY_PAD[0], y1 - 1.0, TRAY_PAD[1]), TRAY_PAD_Y - y1 + 1.0))
    solid = solid.union(box((356.0, 380.0), (y0 - 0.6, y0 + t), (RZ, top)))             # down to the flange of the hub
    solid = solid.union(slab("z", [(368.0, WEB_Y[0]), (384.0, WEB_Y[0]), (384.0, WEB_Y[1]), (370.0, 47.0), (368.0, 47.0)], ROOF[0], top))
    # Ear
    x, z = FRILL_PIVOT
    ear = hull("y", [(x, z, 13.5), *((*at, 6.0) for at in FRILL_SCREWS), (x0 + 1.4, z1 + 3.0, 2.0), (x0 + 1.4, z0 + 2.0, 2.0)], *FRILL_Y)
    solid = solid.union(ear).union(slab("z", [(x0 + 1, 40.0), (x0 + 1, FRILL_Y[0] + 1), (315.0, FRILL_Y[0] + 1), (318.0, 46.0)], *ROOF))
    # Bearing of the brow
    a, b = L.BROW_AT
    r, (h0, h1) = BROW_BOSS_D / 2, BROW_BOSS
    tube = cyl("z", 2 * r, (-a, b, h0), h1 - h0)
    fan = [(c, math.radians(180.0 - BROW_NOSE + s)) for c, s in ((20, -20.0), (25, 0.0), (20, 20.0))]
    nose = slab("z", [(0, 0), *((c * math.cos(k), c * math.sin(k)) for c, k in fan)], h1 - 1.0, h1 + 2.4)     # it stops the brow
    tube = tube.union(cyl("z", 2 * r, (0, 0, h1 - 1.0), 3.4).intersect(nose).translate((-a, b, 0)))
    corner = [cq.Vector(*p) - cq.Vector(*L.EYE_C) for p in ((362.0, y1 - 1, z0 + 2), (350.0, y1 - 1, z0 + 2), (362.0, y1 - 1, z1 - 3))]
    foot = [(-q.dot(cq.Vector(*L.EYE_U)), q.dot(cq.Vector(*L.EYE_V)), 2.0) for q in corner]
    web = hull("z", [(-a, b, r), *foot], h0 + 2.0, h0 + 8.0)
    return solid.union(eye_solid(tube.union(web)).cut(box((320, x1 - t), (y0, y1 - t + 0.2), (face, 160))))


def fork_room() -> cq.Workplane:
    """What the clamp of the left brow's fork sweeps, with its screw and springs. See eyes.brow_fork()."""
    a, b = L.BROW_AT
    p = L.in_eye(L.crank_ball())
    legs = math.degrees(math.atan2(p[1] - b, -(p[0] - a)))                  # as drawn, x looks back
    rooms = []
    for turn in (-25.0, -12.5, 0.0, 12.5, 25.0):
        clamp = box((-7.6, 10.9), (5.0, 17.0), (FORK_ROOM[0], FORK_ROOM[1]), r=2.0)
        rooms.append(clamp.rotate((0, 0, 0), (0, 0, 1), legs + turn).translate((-a, b, 0)))
    return eye_solid(union(*rooms))


def spring_room(air: float = 0.6) -> cq.Workplane:
    """Where the balance spring comes close to the skull: nose up, head turned to its left and tipped to its left. Up to the
    middle between the range of the program and the stops. At the stops the skull may push the coils aside by a millimeter."""
    rooms = []
    for pitch, yaw, roll in (*((p, 36.5, -26.5) for p in (-21.5, -18.5, -15.5, -12.0)), (-21.5, 36.5, -21.5), (-21.5, 36.5, -16.5), (-24, 36.5, -21.5),
                             (-24, 36.5, -16.5), (-26.5, 36.5, -16.5), (-21.5, 32.5, -26.5), (-16.5, 32.5, -26.5), (-21.5, 28.5, -26.5)):
        pose = {"neck_pitch": pitch, "neck_yaw": yaw, "neck_roll": roll}
        back = np.linalg.inv(L.where("neck_roll", pose))
        rear = back @ (HOOK_X + SPRING_EYE[0], SPRING_Y, SPRING_EYE[1], 1.0)
        front = back @ L.where("neck_pitch", pose) @ (PX + SPRING_LUG[0], SPRING_Y, PZ + SPRING_LUG[1], 1.0)
        way = (front - rear)[:3] / np.linalg.norm(front - rear)
        start, long = rear[:3] + (BALANCE_SPRING["hook"] - 1.0) * way, np.linalg.norm(front - rear) - 2 * BALANCE_SPRING["hook"] + 2.0
        plane_ = cq.Plane(origin=tuple(map(float, start)), normal=tuple(map(float, way)))
        rooms.append(cq.Workplane(plane_).circle(BALANCE_SPRING["d"] / 2 + air).extrude(float(long)))
    return union(*rooms)


def lid_servo_room(air: float = 0.6, sleeve: float = 1.6) -> cq.Workplane:
    """The left lid's servo with the sleeve that holds it, that much larger on all sides."""
    t = math.radians(LID_SERVO_AT)
    long, out = cq.Vector(*L.way(0, math.sin(t), math.cos(t))), cq.Vector(*L.EYE_U)
    s = SMALL
    rooms = []
    for a, deep, more in ((LID_SERVO_A, s["deep"] + air, air), (LID_SERVO_A - 3.0, 14.0 + air, air + sleeve)):
        paper = cq.Workplane(cq.Plane(origin=L.eye(a, 0, 0), xDir=long.toTuple(), normal=out.toTuple()))
        rooms.append(paper.center(s["long"] / 2 - s["shaft"], 0).rect(s["long"] + 2 * more, s["wide"] + 2 * more).extrude(deep))
    return union(*rooms)


@lru_cache
def core() -> Part:
    x0, x1 = HUB
    low, top = ROOF
    split = RZ + SPLIT / 2
    # Upper half of the hub, tied to the roof by two ribs
    hub = cyl("x", HUB_D, (x0, 0, RZ), x1 - x0).union(box((x0, x1), (-38.4, 38.4), (RZ, RZ + 6)))
    for s in (1, -1):
        hub = hub.union(box((x0, x1), (s * 7.0, s * 11.0), (RZ + 10, low + 1)))
    # Roof under the board, between the two trays
    cage_way = box((HUB[1] + 0.3, 412.0), (-CAGE_WAY, CAGE_WAY), (RZ + 5, top + 1))
    half = [(298.0, 0), (298.0, 25.0), (327.0, 25.0), (331.0, 29.0), (331.0, 37.5), (372.0, 37.5), (381.0, 31.0), (396.0, 31.0), (396.0, 0)]
    roof = both(slab("z", half, low, top - 0.6))
    roof = roof.cut(box((306.0, 353.0), (-16.6, 16.6), (low - 1, top + 1), r=3))
    roof = roof.cut(box((383.0, 420.0), (-13.5, 13.5), (low - 1, top + 1))).cut(cage_way)
    # Beside the board a key stands up through the roof and swings by 60 degrees: it closes the tube block, which joins head
    # and neck
    roof = roof.cut(both(box((331.0, 353.0), (22.4, 33.4), (low - 1, top + 1), r=3)))
    roof = roof.cut(both(box((348.0, 356.5), (28.4, 33.4), (low - 1, top + 1), r=1.5)))
    roof = roof.union(both(slab("z", [(325.0, 24.0), (325.0, 43.0), (331.0, 41.0), (331.0, 24.0)], low, top - 0.6)))      # to the ear of the frill
    more = [hub, roof]
    # Webs, and the sloping flange that leads to the mast
    web = slab("y", [(372, RZ + 4), (415.5, RZ + 4), (415.5, 117.0), (396, top), (372, top)], *WEB_Y)
    web = web.union(box(WEB_X, WEB_Y, (BEAM_Z[0], top)))
    # A push up at the snout pulls at the lower edge of the web, where it leaves the hub: it spreads there
    web = web.union(slab("z", [(x1 - 1.0, 19.0), (x1 - 1.0, 36.0), (x1 + 1.5, 36.0), (x1 + 9.0, WEB_Y[1]), (x1 + 9.0, WEB_Y[0]), (x1 + 1.5, 19.0)],
                         split, RZ + 6.0))
    flange = slab("y", [(380, low), (395.2, low), (415.5, 113.6), (415.5, 117.0), (396, top), (380, top)], 13.5, WEB_Y[1])
    flange = flange.cut(cage_way)
    bulkhead = box((412.0, 415.5), (MAST_Y[0], WEB_Y[1]), (RZ + 4, 116.0))
    # Beams back to the hinges of the jaw, hollow from below. The units of the eyes stand on them
    line = [(381, 27.6), (381, 37), (369, 50), (357, 58), (343, HINGE_Y[0]), (343, HINGE_Y[1]), (366, HINGE_Y[1]), (389, 52), (389, 32),
            (393, 31), (393, 27.6)]
    beam = slab("z", line, *BEAM_Z)
    hollow = plane("z", BEAM_Z[0] - 1).polyline(line).close().offset2D(-2.3).extrude(SHELF - 3.2 - BEAM_Z[0] + 1)
    hollow = hollow.cut(box((330, 359.0), (50, 70), (40, 80))).cut(box((386.0, 400), (20, 40), (40, 80)))
    for x, y in EYE_SCREWS:
        hollow = hollow.cut(cyl("z", 9.4, (x, y, 40), 40))
    hollow = hollow.cut(cyl(tuple(-q for q in BEAM_OUT), 9.4, BEAM_PAD, 7.0))
    beam = beam.cut(hollow).cut(slab("y", [(342.0, 53.0), (348.0, 53.0), (342.0, 59.0)], 50.0, 70.0))      # passes the base of the neck
    arm = slab("y", [(354.0, 53.0), (354.0, 54.0), (356.0, 55.7), (377.0, 55.7), (379.5, 54.0), (379.5, 53.0)], 50.0, 70.0)            # of the jaw
    beam = beam.cut(arm)
    x, _, z = L.JAW
    hinge = cyl("y", 16.0, (x, HINGE_Y[0], z), HINGE_Y[1] - HINGE_Y[0]).union(cyl("y", 13.0, (x, HINGE_Y[0] + 0.1, z), HINGE_NUT_Y - 3.0 - HINGE_Y[0]))
    lobes = [(x + JAW_SLOT_R * math.cos(math.radians(k)), z + JAW_SLOT_R * math.sin(math.radians(k)), 4.8)
             for k in (JAW_SLOT_AT - L.JAW_STOP[0], JAW_SLOT_AT - L.JAW_STOP[1])]
    hinge = union(hinge, hull("y", [(x, z, 8.0), *lobes], *HINGE_Y), hull("y", [(x, z, 9.0), (360.0, 60.0, 6.0)], *HINGE_Y)).cut(arm)
    for piece in (web, flange, bulkhead, beam, hinge, _tray()):
        more += [piece, piece.mirror("XZ")]
    more.append(box(TIE_X, (-WEB_Y[1], WEB_Y[1]), TIE_Z))
    key_x, _, key_z = cage_clamp()                          # way to the screw of the cage, through the left web
    more.append(cyl("y", 12.6, (key_x, WEB_Y[0], key_z), WEB_Y[1] - WEB_Y[0]))
    # Mast: a box round the servo of the tilt, open to the back. Under it hangs the servo of the jaw
    m0, m1 = MAST_Y
    case = ROLL_SERVO[0] + SMALL["deep"]                    # back of the roll servo
    wall = [(412.0, 72.3), (case + 3, 72.3), (case + 3, 110.0), (415.5, 121.0), (412.0, 121.0)]
    f0, f1 = FRONT_X
    back = JAW_SERVO[1] - SMALL["deep"]                     # back of the jaw servo
    more += [box((case, case + 3), (-m1, m1), (72.3, 110.0)), box((412.0, f1), (back - 3.0, m1), (72.3, 75.3)),
             box((JAW_SERVO[0] - 10.0, f1), (back - 3.0, back), (STRUT_Z[0], 75.3)), box((TIE_X[0], f1), STRUT_Y, STRUT_Z),
             box((f0, f1), (-19.0, 19.0), (50.0, 92.0), r=4.0, along="x").cut(box((f0 - 1, f1 + 1), (-11.4, 3.0), (61.4, 80.6), r=3.0, along="x"))]
    for s in (1, -1):
        more.append(slab("y", wall, s * m0, s * m1))
        y = 1.0 if s > 0 else m0                            # on the left the lever of the jaw needs the room outside
        more.append(slab("y", [(case + 2, 75.0), (f0 + 1, 75.0), (f0 + 1, 91.0), (case + 2, 106.0)], s * y, s * (y + 2.6)))
        for x in (BOARD_X[0] + BOARD_HOLE, BOARD_X[1] - BOARD_HOLE):
            more.append(cyl("z", 7.0, (x, s * (BOARD_Y[1] - BOARD_HOLE), top - 0.7), BOARD_Z - top + 0.7))
            more.append(cyl("z", 9.4, (x, s * (BOARD_Y[1] - BOARD_HOLE), top - 0.7), 2.4))              # round the pocket of the nut
        for z in (51.5, 81.5):
            more.append(box((f0 - 3.5, f0 + 0.1), sorted((s * 9.5, s * 18.5)), (z, z + 9.0)))
        x, y = TOP_PADS
        more.append(box((x - 5.0, x + 5.0), sorted((s * (y - 5.0), s * WEB_Y[1])), (top - 9.0, top)))
    solid = union(*more)
    # Room for the bearings and for the cage in front of them
    solid = solid.cut(box((x0 - 1, x1 + 1), (-60, 60), (74, split)))
    solid = solid.cut(cyl("x", ROLL_LIP, (x0 - 1, 0, RZ), x1 - x0 + 2))
    # Room for clutch and lever of the jaw
    x, z = L.JAW_SHAFT
    room = cyl("y", 50.0, (x, m0 - 1.0, z), 10.7).union(box((x, f0 - 0.2), (m0 - 1.0, 20.5), (z, 79.0)))
    solid = solid.cut(room.intersect(box((400, f0 - 0.2), (0, 30), (66.0, 90.0))))
    part = Part("TR-H-201", "Core of the skull", solid, material=NYLON, process="print")
    part.hole((f1, JAW_KEY[0], JAW_KEY[1]), "-x", 7.0, f1 - f0, through=True, note="way for the key", tag="jaw key")
    for s in (1, -1):                                       # room for the lids and for their servos
        part.take(ball(2 * (22.2 + 0.9), (L.EYE_C[0], s * L.EYE_C[1], L.EYE_C[2])))
        part.take(lid_servo_room() if s > 0 else lid_servo_room().mirror("XZ"))
    for s in (1, -1):                                       # way for the screwdriver to the lower screws of the tilt's servo
        part.hole((f1, s * 8.0, RZ - 22.5), "-x", 6.4, f1 - f0, through=True, note="way for the screwdriver", tag="driver")
    part.hole((key_x, WEB_Y[1], key_z), "-y", 6.6, WEB_Y[1] - WEB_Y[0], through=True, note="way for a screw and its key", tag="cage key")
    for x, z in (L.JAW_PIN, L.JAW_LUG):                     # the two pins of the jaw's link pass the left web
        part.take(cyl("y", 6.8, (x, WEB_Y[0] - 1, z), 5.0))
    x, z = JAW_SPRING
    part.hole((x, STRUT_Y[0], z), "+y", 3.0, STRUT_Y[1] - STRUT_Y[0], through=True, note="spring of the jaw", tag="jaw spring")
    part.take(slab("y", [(TIE_X[0] - 1, 49.0), (396.6, 49.0), (395.2, 51.4), (TIE_X[0] - 1, 51.4)], -30, -10))   # its coils, mouth open
    part.take(spring_room())
    # Open to the rear: the tube with both bearings slides in from there. Only the cap holds them lengthways
    part.hole((x0, 0, RZ), "+x", ROLL_D + 0.1, 21.5, fit="clamp", note="two bearings 6704", tag="roll bearing")
    for s in (1, -1):
        side = "left" if s > 0 else "right"
        for x, y in CAP_SCREWS:
            part.clearance((x, s * y, RZ + 6), "-z", "M3", 6.0, tag="cap")
            part.take(cyl("z", 6.2, (x, s * y, RZ + 6), 30.0))           # way of the screw and its key
        for x in (BOARD_X[0] + BOARD_HOLE, BOARD_X[1] - BOARD_HOLE):
            y = s * (BOARD_Y[1] - BOARD_HOLE)
            part.clearance((x, y, BOARD_Z), "-z", "M3", BOARD_Z - low, tag="board")
            nut_seat(part, (x, y, low + 2.6), (0, 0, -1), "M3", reach=3.0, tag="board nut")
        # Servo of the brow: horn and screws go through the floor of the tray, the screws from below
        x, y, z = BROW_SERVO
        part.take(cyl("z", 17.6, (x, s * y, z + 1), -5.0))
        ring = eye_solid(cyl("z", 19.0, (-L.BROW_AT[0], L.BROW_AT[1], BROW_BOSS[0]), -12.0))                 # room for the fork's hub
        part.take(ring if s > 0 else ring.mirror("XZ"))
        part.take(fork_room() if s > 0 else fork_room().mirror("XZ"))
        for cx, cy in SMALL["corner"][:2] + SMALL["corner"][3:]:            # no screwdriver reaches the fourth
            part.clearance((x + cx, s * (y + cy), TRAY_Z[0]), "+z", "M2", z - TRAY_Z[0], head="socket", head_depth=1.0, tag=f"{side} brow")
        # Screws under the eyes
        for x, y in EYE_SCREWS:
            part.clearance((x, s * y, BEAM_Z[0]), "+z", "M3", SHELF - BEAM_Z[0], head="socket", head_depth=SHELF - BEAM_Z[0] - 5.0,
                           tag=f"{side} eye")
        x, _, z = L.JAW
        part.hole((x, s * HINGE_Y[1], z), (0, -s, 0), 6.1, HINGE_Y[1] - HINGE_NUT_Y + 3.0, through=True, note="shoulder screw",
                  tag="hinge")
        nut_seat(part, (x, s * HINGE_NUT_Y, z), (0, -s, 0), "M5 thin", reach=6.0, corner=(1, 0, 0), tag="hinge nut")
        part.take(arc_slot("y", (x, z), JAW_SLOT_R, JAW_SLOT, JAW_SLOT_AT - L.JAW_STOP[1], JAW_SLOT_AT - L.JAW_STOP[0], s * (HINGE_Y[0] - 1),
                           s * (HINGE_Y[1] + 1)))
        axis, at = L.way(0, 0, -1), L.eye(*L.BROW_AT, BROW_BOSS[1] + 3.0)
        part.hole((at[0], s * at[1], at[2]), (axis[0], s * axis[1], axis[2]), BROW_SHAFT + 0.15, BROW_BOSS[1] - BROW_BOSS[0] + 3.0,
                  through=True, note="shaft of the brow", tag="brow")
        x, z = FRILL_PIVOT
        part.hole((x, s * FRILL_Y[1], z), (0, -s, 0), FRILL_BORE, FRILL_Y[1] - FRILL_Y[0], through=True, note="boss of the frill",
                  tag="frill pivot")
        for x, z in FRILL_SCREWS:
            part.clearance((x, s * FRILL_Y[1], z), (0, -s, 0), "M4", FRILL_Y[1] - FRILL_Y[0], tag="frill")
            nut_seat(part, (x, s * (FRILL_Y[0] + 3.4), z), (0, -s, 0), "M4", reach=4.0, tag="frill nut")
        for y, z in FRONT_PADS:
            part.clearance((f1, s * y, z), "-x", "M3", f1 - f0 + 3.5, tag="snout")
            nut_seat(part, (f0 - 0.6, s * y, z), (-1, 0, 0), "M3", reach=4.0, tag="snout nut")
        x, z = TRAY_PAD
        part.clearance((x, s * TRAY_PAD_Y, z), (0, -s, 0), "M3", 6.4, through=False, tag="side")
        nut_seat(part, (x, s * (TRAY_PAD_Y - 2.6), z), (0, -s, 0), "M3", slot=(0, 0, 1), reach=8.0, tag="side nut")
        x, y, z = BEAM_PAD
        inward = (-BEAM_OUT[0], -s * BEAM_OUT[1], 0.0)
        part.clearance((x, s * y, z), inward, "M3", 7.0, tag="cheek")
        nut_seat(part, (x + 3.6 * inward[0], s * y + 3.6 * inward[1], z), inward, "M3", reach=4.0, tag="cheek nut")
        x, y = TOP_PADS
        part.clearance((x, s * y, top), "-z", "M3", 9.0, through=False, tag="roof")
        nut_seat(part, (x, s * y, top - 4.0), (0, 0, -1), "M3", slot=(0, -s, 0), reach=7.0, tag="roof nut")
    # Servo of the tilt, held from its back; servo of the jaw, the same from the right
    for at in corners((case + 3, 0, RZ), (0, 0, -1), (0, 1, 0)):
        part.clearance(at, "-x", "M2", 3.0, tag="roll servo")
    for at in corners((JAW_SERVO[0], back - 3.0, JAW_SERVO[2]), (1, 0, 0), (0, 0, 1)):
        part.clearance(at, "+y", "M2", 3.0, tag="jaw servo")
    for s in (1, -1):                                       # windows for their plugs
        part.take(box((case - 1, case + 4), (s * 5.6, s * m0), (RZ - 15.4, RZ - 3.6)))
        z = sorted((JAW_SERVO[2] + s * 5.6, JAW_SERVO[2] + s * 10.4))
        part.take(box((JAW_SERVO[0] + 3.6, JAW_SERVO[0] + 15.4), (back - 4, back + 1), z))
    return largest(part)


# Brake of the tilt: a soft pad between the cap and the collar of the tube, pressed by a small set screw from the left
BRAKE_AT = -25.0                            # its direction seen from the front end of the tube, from y to z
BRAKE_X = HUB[0] + 11.5
BRAKE_R = COLLAR_D / 2 + 0.25               # where its pocket begins, from the axis


def brake(r: float) -> Vec:
    a = math.radians(BRAKE_AT)
    return (BRAKE_X, r * math.cos(a), RZ + r * math.sin(a))


def _at_brake(solid: cq.Workplane) -> cq.Workplane:
    """Turns a solid from the direction +y at the height of the tube into the direction of the brake."""
    return solid.rotate((0, 0, RZ), (1, 0, RZ), BRAKE_AT)


@lru_cache
def hub_cap() -> Part:
    """Lower half of the hub. Four screws from above clamp both bearings. Its two noses stop the tilt."""
    x0, x1 = HUB
    top = RZ - SPLIT / 2
    solid = cyl("x", HUB_D, (x0, 0, RZ), x1 - x0).union(box((x0, x1), (-FLANGE_Y, FLANGE_Y), (top - FLANGE_T, top)))
    solid = solid.intersect(box((x0, x1), (-40, 40), (RZ - HUB_D / 2, top)))
    # Nose: the edge of the yaw plate meets it when the head has tilted to its stop
    turn = math.radians(L.STOP["neck_roll"][1])
    edge = 20.8                                             # half width of the yaw plate beside the hub
    c, s = math.cos(turn), math.sin(turn)
    face = [(edge * c - z * s, RZ + edge * s + z * c) for z in (-20.0, -29.5)]
    nose = [face[0], face[1], (face[1][0] + 4.5, face[1][1] + 1.0), (38.5, top), (face[0][0] - 1, top)]
    solid = solid.union(both(slab("x", nose, x0, x0 + 9.3)))
    solid = solid.union(_at_brake(cyl("y", 11.0, (BRAKE_X, BRAKE_R, RZ), 9.4)).intersect(box((x0, x1), (0, 40), (60, top))))
    solid = solid.cut(cyl("x", ROLL_LIP, (x0 - 1, 0, RZ), x1 - x0 + 2))
    # Open in front of the bearing: on its way up the cap passes the claws of the cage. The lip in the core holds the bearing
    solid = solid.cut(box((PX + COLLAR_X[1] + ROLL_W, x1 + 1), (-14.4, 14.4), (60, RZ)))
    part = Part("TR-H-202", "Hub cap", solid, material=NYLON, process="print")
    for x in (PX + COLLAR_X[0] - ROLL_W, PX + COLLAR_X[1]):
        part.hole((x, 0, RZ), "+x", ROLL_D + 0.1, ROLL_W, fit="clamp", note="bearing 6704", tag="roll bearing")
    for x, y in CAP_SCREWS:
        for sy in (1, -1):
            part.clearance((x, sy * y, top), "-z", "M3", FLANGE_T, tag="cap")
            nut_seat(part, (x, sy * y, top - 2.6), (0, 0, -1), "M3", reach=5.0, tag="cap nut")
    inward = tuple(a - b for a, b in zip(brake(0.0), brake(1.0)))
    part.take(_at_brake(box((BRAKE_X - 2.9, BRAKE_X + 2.9), (BRAKE_R, BRAKE_R + 3.4), (RZ - 4.8, RZ + 4.8))))
    part.clearance(brake(BRAKE_R + 9.4), inward, "M4", 6.0, tag="brake")
    nut_seat(part, brake(BRAKE_R + 7.0), inward, "M4", reach=4.0, corner=(0.0, -inward[2], inward[1]), tag="brake nut")
    return part


@lru_cache
def brake_pad() -> Part:
    """Rubs on the collar of the tube. For the case that the servo of the tilt lets go too easily without power."""
    solid = _at_brake(box((BRAKE_X - 2.6, BRAKE_X + 2.6), (BRAKE_R - 2.0, BRAKE_R + 3.2), (RZ - 4.5, RZ + 4.5)))
    solid = solid.cut(cyl("x", COLLAR_D + 0.1, (300, 0, RZ), 100))
    return Part("TR-H-203", "Brake pad", solid, material=SOFT, process="print")
