# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The neck of the head: foot, three joints with their own bearings, clutches and links. Parts TR-H-101 to TR-H-112.

Every part is drawn where it sits at the zero pose, except the few that are used more than once (disc, lever, links).
Order from the port upwards: foot plate - base (stands still) - cradle (nods) - yaw plate with tube block and tube (turns) -
hub of the head (tilts).
"""

from __future__ import annotations

import math
from functools import lru_cache
from itertools import product

import cadquery as cq

from . import layout as L
from .bought import BIG, SMALL
from .layout import CRANK_R, DISC_D, DISC_T, FOOT, PX, PZ, RZ, place
from .shapes import Part, arc_slot, box, cone, cyl, hull, nut_seat, ribs, slab, union

NYLON, ALUMINIUM, STEEL = "PA12 nylon (MJF)", "6061-T6 aluminium", "S235 steel"

# --- Foot -------------------------------------------------------------------------------------------------------------
PLATE_T = 2.0
CUT = 14.0                                  # the corners of plate and base are cut, or the foot would hold harder there
PLATE_TOP = FOOT[2] + PLATE_T
SLAB_TOP = PLATE_TOP + 8.0
MAGNET_D, MAGNET_H, MAGNET_AT = 16.0, 5.0, ((-30.0, 0.0), (30.0, 0.0), (0.0, 30.0), (0.0, -30.0))
HEAD_D, HEAD_H = 9.5, 2.75                  # button heads of the M5 screws. The base finds its place on them
OPENING_X, OPENING_Y = (262.0, 276.0), (-18.0, 18.0)       # way of the cables through the base
LANYARD = (249.5, 26.0)                     # hole for the lanyard
RECESS_R = 51.5                             # room for the yaw drive, about the pitch axis
COLLAR_GROOVE = (1.8, SLAB_TOP - 3.0, SLAB_TOP - 0.2)       # its depth, and from which height to which

# --- Base -------------------------------------------------------------------------------------------------------------
ARM_Y = (32.0, 38.5)                        # inner and outer face of the arms, on both sides
WALL_X = (229.7, 232.7)                     # rear wall that holds the pitch servo
SPRING_Y = 29.4                             # the balance spring lies in this plane, on the left
SPRING_LUG = (0.0, 20.0)                    # its front end on the cradle, from the pitch axis (x, z)
SPRING_Z, SPRING_EYE = 74.0, (10.0, 82.0)   # height of the screw that pulls it. Its rear hook: in front of the printed hook, height
STOP_R, STOP_AT = 25.0, 195.0               # pin of the pitch stop in the left arm: distance and angle about the pitch axis
STOP_BOSS = (25.6, 30.3, 36.0, 41.0)        # its boss on the arm: inner end, seat of the nut, seat of the head, outer end
PIN_SLOT, SLOT_Y = 5.1, (19.5, 25.0)        # its slot in the left cheek: width, and from where to where. The pin is an M5 screw, 4.9 thick

# --- Cradle -----------------------------------------------------------------------------------------------------------
CHEEK_Y = (17.0, 25.0)                      # left cheek. The right one is thinner beside the links
YAW_TOP = -8.0                              # lower face of the yaw plate
AXLE_TOP = -7.0                             # end of the shoulder of the yaw axle, in a pocket of the plate
YAW_AXLE = 25.0                             # length of that shoulder
HOUSING_D = 25.0

# --- Yaw stage --------------------------------------------------------------------------------------------------------
YAW_PLATE_T = 6.0
YAW_NECK = 7.8                              # half width of the plate where it meets the stops
BLOCK_X, BLOCK_D = (17.0, 31.0), 31.0
TUBE_D, TUBE_BORE, TUBE_X = 20.0, 16.0, (17.0, 62.0)
COLLAR_X, COLLAR_D = (38.5, 50.5), 22.0     # between the two bearings of the hub
HUB_X, HUB_D = (33.0, 56.0), 35.0
ROLL_D, ROLL_W, ROLL_LIP = 27.0, 4.0, 25.0  # bearing 6704, and the bore between the two: it only touches their outer rings
CAGE_X = (56.5, 62.0)
ROLL_CRANK_X = 80.0                         # rear face of the clutch disc of the roll servo
EAR_R = 18.0                                # clamp screw of every clutch, from the axis
EAR_X = 5.1                                 # face of the ear that carries the springs, from the middle of the slit
FOOT_SCREWS = ((12.0, 0.0, "M4"), (27.5, 14.6, "M3"), (27.5, -14.6, "M3"))      # of the tube block. The front ones pass beside its body
TONGUE = (64.6, 8.0)                        # front end of the yaw plate, half its width: the front end of the tube rests here


def _octagon(half: float = 40.0, cut: float = CUT) -> list[tuple[float, float]]:
    x, y, a, b = FOOT[0], FOOT[1], half, half - cut
    return [(x + a, y - b), (x + a, y + b), (x + b, y + a), (x - b, y + a), (x - a, y + b), (x - a, y - b), (x - b, y - a),
            (x + b, y - a)]


def port_holes() -> list[tuple[float, float]]:
    h = L.PORT["hole"]
    return [(FOOT[0] + sx * h["along"] / 2, FOOT[1] + sy * h["across"] / 2) for sx in (1, -1) for sy in (1, -1)]


@lru_cache
def foot_plate() -> Part:
    """Stays on the robot or on the stand. Four magnets of the base hold on to it."""
    x, z = FOOT[0], FOOT[2]
    o = L.PORT["opening"]
    # Wider than the opening of the port, up to the magnets: that is lighter, and the plugs pass more easily
    hole = box((x - 20.0, x + 20.0), (-o["across"] / 2, 11.5), (z - 1, z + 5), r=o["corner"])
    part = Part("TR-H-101", "Foot plate", slab("z", _octagon(), z, z + PLATE_T).cut(hole), material=STEEL, process="cut",
                stock="Sheet 2 mm", finish="Zinc plated. No paint: the magnets need bare or plated steel",
                notes=("Deburr both faces", "Flat within 0.2 mm"))
    for x0, y0 in port_holes():
        part.clearance((x0, y0, z + PLATE_T), "-z", "M5", PLATE_T, tag="port")
    part.hole((x, 14.8, z + PLATE_T), "-z", 3.5, PLATE_T, through=True, note="lanyard", tag="lanyard")
    return part


def stop_pin(angle: float = STOP_AT) -> tuple[float, float]:
    """x, z of the pin of the pitch stop, or of a place in its slot."""
    a = math.radians(angle)
    return PX + STOP_R * math.cos(a), PZ + STOP_R * math.sin(a)


@lru_cache
def base() -> Part:
    """Holds on to the foot plate with four magnets. Carries the pitch axis, the pitch servo and the balance spring."""
    z0, y0, y1 = PLATE_TOP, *ARM_Y
    solid = slab("z", _octagon(), z0, SLAB_TOP)
    arm = [(PX, PZ, 9.6), (275.5, 43.0, 3.5), (290.0, 43.0, 3.5)]
    pin = stop_pin()
    left = [arm[0], (278.5, SLAB_TOP + 3.0, 6.5), (292.0, SLAB_TOP + 3.0, 6.5), (*pin, 8.0)]
    solid = union(solid, hull("y", left, y0, y1), hull("y", arm, -y1, -y0))
    # Rails under the arms, and the corner between arm and slab
    for s in (1, -1):
        rail = slab("y", [(262, 44.0), (288, 44.0), (288, z0), (244, z0), (244, SLAB_TOP)], *sorted((s * y0, s * 40.0)))
        solid = solid.union(rail.intersect(slab("z", _octagon(), z0, 60)))
    # The servo stands between a rear wall and a flange on its left. Its horn looks to the right.
    x0, x1 = WALL_X
    top = 74.0
    solid = union(solid, box((x0, x1), (-16.0, 21.5), (z0, top)), box((x0, 261.0), (18.1, 21.5), (z0, top)))
    # Rear end of the spring: a block for the screw that pulls it
    z = SPRING_Z
    solid = solid.union(box((x0, 238.0), (18.1, 34.0), (z - 18.0, z + 6.0)))
    solid = solid.cut(slab("y", [(x0 - 1, z - 19), (x0 - 1, z - 20), (239, z - 20), (239, z - 6)], 21.5, 35))
    solid = solid.union(hull("y", [(236.0, 60.0, 2.0), (236.0, 72.0, 2.0), (258.0, 60.0, 2.0)], 18.1, 21.5))
    # Post on which the cables are tied, above the plane where the foot lets go
    post = box((276.5, 281.0), (-7.0, 7.0), (z0, 51.0), r=1.5)
    for z in (41.0, 46.5):
        post = post.cut(box((275.0, 283.0), (-8.0, -5.8), (z, z + 3.6))).cut(box((275.0, 283.0), (5.8, 8.0), (z, z + 3.6)))
    solid = solid.union(post)
    solid = solid.cut(cyl("y", 2 * RECESS_R, (PX, -31.6, PZ), 63.2))
    solid = solid.cut(box(OPENING_X, OPENING_Y, (z0 - 1, 60.0), r=3.0))
    low = L.PITCH_SERVO[2] - (BIG["long"] - BIG["shaft"])                   # the servo stands on a pad this high
    solid = solid.union(box((x1 - 1, 261.0), (-16.0, 18.5), (SLAB_TOP - 1, low)))
    solid = solid.cut(box((x1, 262.5), (-17.0, 18.1), (low, 100.0)))
    # Hollow from below where nothing holds: a skin of 3 with ribs is left
    x, y = FOOT[0], FOOT[1]
    (o0, o1), (_, o2) = OPENING_X, OPENING_Y
    hollow = slab("z", _octagon(37.2, CUT - 1.2), z0 - 1, z0 + MAGNET_H)
    hollow = hollow.cut(union(*(cyl("z", 21.0, (x + dx, y + dy, z0 - 2), 10) for dx, dy in MAGNET_AT),
                              *(cyl("z", 16.0, (px, py, z0 - 2), 10) for px, py in port_holes()),
                              box((o0 - 2.4, o1 + 2.4), (-o2 - 2.4, o2 + 2.4), (z0 - 2, z0 + 8)), box((o1, 330), (-1.2, 1.2), (z0 - 2, z0 + 8)),
                              *(box((200, 330), sorted((s * o2, s * (o2 + 2.4))), (z0 - 2, z0 + 8)) for s in (1, -1)),
                              *(box((o0 - 4.0, 292.0), sorted((s * 27.0, s * 45.0)), (z0 - 2, z0 + 8)) for s in (1, -1)),
                              *(cyl("z", 9.4, (L.PITCH_SERVO[0] + across, L.PITCH_SERVO[1] - deep, z0 - 2), 10) for across, deep in BIG["end"]),
                              cyl("z", 9.0, (*LANYARD, z0 - 2), 10)))
    solid = solid.cut(hollow)
    # The pin of the stop has a lever, so its boss is long. It twists the arm: a rim on its inner side makes that stiff
    solid = solid.union(cyl("y", 16.0, (pin[0], STOP_BOSS[0], pin[1]), STOP_BOSS[3] - STOP_BOSS[0]))
    rim = hull("y", left, STOP_BOSS[0] + 0.6, y0 + 1).cut(hull("y", [(x, z, r - 3.2) for x, z, r in left], 20.0, y0))
    solid = solid.union(rim.intersect(box((260.0, 307.0), (20, 40), (SLAB_TOP - 1.0, 90.0))))
    solid = solid.union(slab("y", [(267.0, SLAB_TOP - 0.5), (283.0, SLAB_TOP - 0.5), (283.0, 50.0), (280.0, 50.0)], STOP_BOSS[0] + 0.6, 39.0))
    # Room for the hinges of the jaw: they pass here when the head nods and is turned and tilted
    for pitch, yaw, roll in (*product((31, 29, 27), (38,), (28, 25.5, 23)), (31, 35.5, 28), (31, 33, 28)):
        for s in (1, -1):
            m = L.where("neck_roll", {"neck_pitch": pitch, "neck_yaw": s * yaw, "neck_roll": -s * roll})
            tip, inner, outer = ((m @ (L.JAW[0], s * y, L.JAW[2], 1.0))[:3] for y in (48.8, 54.6, 68.0))
            solid = solid.cut(cyl(tuple(outer - inner), 2 * 10.6, tuple(inner), 13.4)).cut(cyl(tuple(outer - tip), 6.8, tuple(tip), 6.0))
    # Groove all round, above the magnets: a cord or a cable tie holds the lower end of a collar here
    d, (g0, g1) = COLLAR_GROOVE[0], COLLAR_GROOVE[1:]
    solid = solid.cut(slab("z", _octagon(50.0, 20.0), g0, g1).cut(slab("z", _octagon(40.0 - d, CUT - d * (2 - math.sqrt(2))), g0, g1)))
    part = Part("TR-H-102", "Base of the neck", solid, material=NYLON, process="print",
                notes=("Magnets and nuts go in without glue",))
    # Pivots. The flange of each bearing lies on the inner face of the arm.
    for s in (1, -1):
        part.hole((PX, s * y0, PZ), (0, s, 0), 13.0, y1 - y0, through=True, fit="press", note="bearing F686", tag="bearing")
    ribs(part, "y", 13.0, (PX, y0 + 0.6, PZ), 3.2)
    ribs(part, "y", 13.0, (PX, -y0 - 3.8, PZ), 3.2)
    # Pin of the pitch stop, in the left arm. It comes from outside, when the cradle hangs in its place.
    inner, nut, head, outer = STOP_BOSS
    part.clearance((pin[0], outer, pin[1]), "-y", "M5", outer - inner, head="socket", head_depth=outer - head, note="stop pin", tag="stop")
    nut_seat(part, (pin[0], nut, pin[1]), (0, -1, 0), "M5", reach=8.0, corner=(0, 0, 1), tag="stop nut")
    # Heads of the port's screws: they place the base. The pockets open downwards, so that the base can tip off.
    for x, y in port_holes():
        part.take(cone("z", HEAD_D + 2.2, HEAD_D + 0.25, (x, y, z0 - 0.01), 1.4))
        part.hole((x, y, z0), "+z", HEAD_D + 0.25, HEAD_H + 0.4, note="head of the port's screw", tag="dome")
    for dx, dy in MAGNET_AT:
        x, y = FOOT[0] + dx, FOOT[1] + dy
        part.hole((x, y, z0), "+z", MAGNET_D + 0.4, MAGNET_H, note="magnet", tag="magnet")
        part.clearance((x, y, z0 + MAGNET_H), "+z", "M3", (low + 0.2 if dx < 0 else SLAB_TOP) - z0 - MAGNET_H, tag="magnet screw")
        under = dict(slot=(1, 0, 0), reach=9.0) if dx < 0 else dict(corner=(1, 0, 0), reach=5.0)      # one slides under the servo
        nut_seat(part, (x, y, SLAB_TOP - 1.4), (0, 0, 1), "M3", **under, tag="magnet nut")
    # Servo: four screws from behind, two from below
    sx, sy, sz = L.PITCH_SERVO
    for along, deep in BIG["side"]:
        part.clearance((x0, sy - deep, sz - along), "+x", "M2.6", x1 - x0, head="socket", head_depth=1.0, tag="servo")
    for across, deep in BIG["end"]:
        if across > 0:
            part.clearance((sx + across, sy - deep, z0), "+z", "M2.6", low - z0, head="socket", head_depth=low - z0 - 2.0,
                           tag="servo below")
    part.clearance((x0, SPRING_Y, SPRING_Z), "+x", "M4", 238.0 - x0, note="screw of the spring", tag="spring")
    part.hole((*LANYARD, SLAB_TOP), "-z", 4.0, SLAB_TOP - z0, through=True, note="lanyard", tag="lanyard")
    return part


@lru_cache
def cradle() -> Part:
    """Nods. Hangs between the arms of the base on two shoulder screws and holds the bearings of the yaw axle."""
    y0, y1 = CHEEK_Y
    low = [(-7.0, -24.0, 2.0), (3.5, -24.0, 2.0)]
    # Slot of the pitch stop, in the left cheek. The pin stands still, so nose down moves the lower end of the slot to it
    lo, hi = (STOP_AT + a for a in L.STOP["neck_pitch"])
    outline = {1: [(0, 0, 9.5), (*SPRING_LUG, 5.5), *low], -1: [(0, 0, 9.5), (0, CRANK_R, 5.5), (0, -CRANK_R, 5.5), *low]}
    solid = hull("y", [(PX, PZ, 9.5), *((*stop_pin(a), 7.0) for a in (lo, hi)), (PX - 7.0, PZ - 24.0, 2.0)], *SLOT_Y)
    for side, circles in outline.items():
        circles = [(PX + x, PZ + z, r) for x, z, r in circles]
        outer = y1 if side > 0 else 23.0
        cheek = hull("y", circles, side * y0, side * outer)
        # Boss of the pivot. Only its end is thin: it presses on the inner ring of the bearing
        cheek = union(cheek, cyl("y", 17.0 if side > 0 else 14.0, (PX, side * y0, PZ), side * (25.0 - y0)),
                      cyl("y", 13.4, (PX, side * y0, PZ), side * (ARM_Y[0] - 1.8 - y0)), cyl("y", 8.4, (PX, side * y0, PZ), side * (ARM_Y[0] - 1.1 - y0)))
        # Yaw stop: a nose beside the pivot, cut along the edge of the yaw plate when it stands at the limit
        a = math.radians(L.STOP["neck_yaw"][1])
        def edge(x: float) -> float:
            return (YAW_NECK + x * math.sin(a)) / math.cos(a)
        nose = slab("z", [(PX + 6.0, side * edge(6.0)), (PX + 9.0, side * edge(9.0)), (PX + 6.0, side * (y0 + 3))], PZ - 9.0, PZ - 1.0)
        cheek = union(cheek, nose).cut(box((PX + 6.2, PX + 20), (side * 16.9, side * 25.1), (PZ + 5.0, PZ + 30)))
        solid = solid.union(cheek)
    solid = solid.union(cyl("z", HOUSING_D, place(0, 0, -31.7), 23.0))
    solid = solid.union(box((PX - 9.0, PX + 5.5), (-y0 - 1, y0 + 1), (PZ - 26.0, PZ - 14.0)))
    for s in (1, -1):                                       # the corners between floor and cheeks bear the most
        solid = solid.union(slab("x", [(s * (y0 - 4.0), PZ - 14.5), (s * (y0 + 0.5), PZ - 14.5), (s * (y0 + 0.5), PZ - 9.7)], PX - 9.0, PX + 5.5))
    for side in (1, -1):                                    # ears for the pins of the yaw links
        solid = solid.union(hull("z", [(PX, side * CRANK_R, 5.4), (PX - 3.0, side * CRANK_R, 5.0)], PZ - 39.0, PZ - 24.0))
        solid = solid.union(cyl("z", 5.4, place(0, side * CRANK_R, -39.5), 1.0))
        solid = solid.union(cyl("y", 5.4, place(0, -23.5, side * CRANK_R), 1.0))
    solid = solid.cut(cyl("z", 14.2, place(0, 0, -45.0), 13.3))          # room for the head of the yaw axle
    part = Part("TR-H-103", "Cradle", solid, material=NYLON, process="print")
    part.hole(place(0, 0, -8.7), "-z", 16.0, 4.4, fit="press", note="bearing 688", tag="upper bearing")
    part.hole(place(0, 0, -31.7), "+z", 16.0, 4.8, fit="press", note="bearing 688", tag="lower bearing")
    part.hole(place(0, 0, -13.0), "-z", 13.2, 14.0, through=True, note="between the bearings")
    ribs(part, "z", 16.0, place(0, 0, -13.0), 3.4)
    ribs(part, "z", 16.0, place(0, 0, -30.7), 3.6)
    for side in (1, -1):
        out = (0, side, 0)
        part.hole(place(0, side * (ARM_Y[0] - 1.1), 0), (0, -side, 0), 6.1, 13.9, through=True, note="shoulder screw", tag="pivot")
        ribs(part, "y", 6.1, place(0, side * 24.5 if side > 0 else -30.0, 0), 5.5, high=0.1)
        nut_seat(part, place(0, side * PIVOT_NUT_Y, 0), (0, -side, 0), "M5", reach=8.0, tag="pivot nut")
        part.clearance(place(0, side * CRANK_R, -39.5), "+z", "M3", 6.8, tag="yaw pin")
        nut_seat(part, place(0, side * CRANK_R, -36.4), (0, 0, 1), "M3", slot=out, reach=8.0, tag="yaw nut")
        part.clearance(place(0, -23.5, side * CRANK_R), "+y", "M3", 6.5, tag="upper pitch pin" if side > 0 else "lower pitch pin")
        nut_seat(part, place(0, -20.6, side * CRANK_R), (0, 1, 0), "M3", reach=3.8, tag="pitch nut")
    part.take(arc_slot("y", (PX, PZ), STOP_R, PIN_SLOT, lo, hi, y0 - 1, y1 + 1))
    lug = place(SPRING_LUG[0], y1, SPRING_LUG[1])
    part.clearance(lug, "-y", "M4", y1 - y0, note="front end of the spring", tag="spring")
    nut_seat(part, (lug[0], y0 + 3.0, lug[2]), (0, -1, 0), "M4", reach=4.0, tag="spring nut")
    return part


PIVOT_NUT_Y = ARM_Y[0] + 3.9 - 12.0         # the shoulder of the pivot screws ends here: 12 long, from the outer bearing face


@lru_cache
def yaw_plate() -> Part:
    """Turns on the yaw axle. The yaw servo hangs under it, the tube block stands on it."""
    n = YAW_NECK
    front, half = TONGUE
    side = [(PX + 17.4, n), (PX + 20.0, 10.6), (PX + 27.0, 17.4), (PX + 28.6, 17.4), (PX + 32.6, 20.8), (PX + 45.0, 20.8),
            (PX + 52.0, 11.0), (PX + 54.2, half), (PX + front, half)]
    outline = [(PX, -n), *[(x, -y) for x, y in side], *reversed(side), (PX, n)]
    solid = slab("z", outline, PZ + YAW_TOP, PZ + YAW_TOP + YAW_PLATE_T)
    solid = solid.union(cyl("z", 25.0, place(0, 0, YAW_TOP), YAW_PLATE_T))
    for s in (1, -1):                                       # windows for the plugs of the servo
        solid = solid.cut(box((PX + 31.6, PX + 43.4), sorted((s * 5.6, s * 13.4)), (PZ - 9, PZ - 1), r=1.6))
    part = Part("TR-H-104", "Yaw plate", solid, material=ALUMINIUM, process="mill", stock="Plate 6 mm",
                notes=("Break all edges 0.3 mm", "Inside corners of the outline R2 or less"))
    top = YAW_TOP + YAW_PLATE_T
    part.hole(place(0, 0, YAW_TOP), "+z", 16.8, AXLE_TOP - YAW_TOP, note="seat of the yaw axle, clear of the bearing")
    part.hole(place(0, 0, top), "-z", 6.3, YAW_PLATE_T, through=True, note="yaw axle M6", tag="axle")
    for x, y, size in FOOT_SCREWS:
        part.tap(place(x, y, top), "-z", size, YAW_PLATE_T, through=True, tag="block")
    for x, y in SMALL["corner"]:
        part.clearance(place(L.YAW_SERVO_X + x, y, top), "-z", "M2", YAW_PLATE_T, head="socket", head_depth=3.0, tag="servo")
    return part


@lru_cache
def tube_block() -> Part:
    """Clamps the tube of the tilt and stands on the yaw plate."""
    (x0, x1), top = BLOCK_X, YAW_TOP + YAW_PLATE_T
    a, b = PX + x0, PX + x1
    foot = slab("z", [(PX + 8.2, -7.2), (PX + 17.6, -7.2), (PX + 23.0, -13.0), (b, -13.0), (b, 13.0), (PX + 23.0, 13.0), (PX + 17.6, 7.2),
                      (PX + 8.2, 7.2)], PZ + top, PZ + top + 5.0)
    foot = foot.union(box((PX - 5.6, PX + 9.0), (-7.2, 7.2), (PZ + top, PZ + top + 5.0)))      # two prongs hold the nut of the yaw axle
    for x, y, _ in FOOT_SCREWS[1:]:
        foot = foot.union(hull("z", [(PX + x, y, 3.5), (PX + x, y * 0.6, 3.5)], PZ + top, PZ + top + 5.0))
    body = cyl("x", BLOCK_D, (a, 0, RZ), x1 - x0)
    body = body.union(box((a, b), (-7.2, 7.2), (PZ + top, RZ)))
    body = body.union(slab("x", [(-10.2, PZ + top), (10.2, PZ + top), (13.8, RZ - 8), (-13.8, RZ - 8)], PX + 22.0, b))
    body = body.intersect(slab("z", [(a, -9.8), (PX + 20.2, -13.8), (b, -13.8), (b, 13.8), (PX + 20.2, 13.8), (a, 9.8)], PZ + top, RZ + 20))
    ears = box((a, b), (-10.4, CLAMP_Y), (RZ + 6.0, RZ + 17.0), r=2.0, along="x")
    solid = union(foot, body, ears)
    solid = solid.cut(cyl("x", TUBE_D + 0.1, (a - 1, 0, RZ), 20)).cut(box((a - 1, b + 1), (-0.8, 0.8), (RZ + 5, RZ + 20)))
    # Fin beside the rear end of the tube: a cable tie holds the cables on it, so that they keep their length behind it
    (f0, f1), (g0, g1), high = (PX + CABLE_FIN[0], a + 1.0), CABLE_FIN[1], CABLE_FIN[2]
    fin = box((f0, f1), (g0, g1), (RZ - high, RZ + high), r=1.0)
    for z in (RZ - high, RZ + high):
        fin = fin.cut(box((f0 + 2.0, f0 + 5.6), (g0 - 1, g1 + 1), (z - 1.4, z + 1.4)))
    solid = solid.union(fin.cut(cyl("x", TUBE_D + 0.1, (a, 0, RZ), 20)))
    part = Part("TR-H-105", "Tube block", solid, material=NYLON, process="print")
    nut_seat(part, place(0, 0, top), (0, 0, 1), "M6", reach=8.0, corner=(1, 0, 0), tag="axle nut")
    part.take(box((PX - 7.0, PX), (-5.15, 5.15), (PZ + top - 1, PZ + top + 8)))        # open to the rear, where the cables pass
    for x, y, size in FOOT_SCREWS:                          # each with a free way down for the screw and its key
        part.clearance(place(x, y, top + 5.0), "-z", size, 5.0, tag="foot")
        part.take(cyl("z", 6.2 if y else 7.6, place(x, y, top + 5.0), 40.0 if y else 8.0))
    z = RZ + TUBE_D / 2 - 1.0 + 2.1
    part.clearance((PX + CLAMP_X, CLAMP_Y, z), "-y", "M4", CLAMP_Y + 10.4, tag="clamp")
    part.take(cyl("y", 8.4, (PX + CLAMP_X, CLAMP_Y, z), 8.0))
    nut_seat(part, (PX + CLAMP_X, -6.9, z), (0, -1, 0), "M4", reach=9.0, corner=(1, 0, 0), tag="clamp nut")     # the tube slides past below it
    return part


CABLE_FIN = (7.0, (-9.6, -6.9), 9.0)        # its rear end, from which y to which, half its height
# This screw also lies in a groove of the tube, so that the tube cannot slip out. CLAMP_Y: under its head. Pulled back by
# CLAMP_BACK it stays in its hole, clear of the tube and of the skull, and the head slides off
CLAMP_X, CLAMP_Y, CLAMP_BACK = 24.0, 9.5, 16.0


@lru_cache
def roll_tube() -> Part:
    """The head tilts on it, and all cables of the head pass through it."""
    (x0, x1), (c0, c1) = TUBE_X, COLLAR_X
    solid = cyl("x", TUBE_D, (PX + x0, 0, RZ), x1 - x0).union(cyl("x", COLLAR_D, (PX + c0, 0, RZ), c1 - c0))
    groove = cyl("x", TUBE_D + 2, (PX + CLAMP_X - 2.3, 0, RZ), 4.6).cut(cyl("x", TUBE_D - 2, (PX + CLAMP_X - 2.3, 0, RZ), 4.6))
    solid = solid.cut(groove).cut(cyl("x", TUBE_BORE, (PX + x0 - 1, 0, RZ), x1 - x0 + 2))
    solid = solid.faces("<X or >X").edges().chamfer(0.6)
    return Part("TR-H-106", "Roll tube", solid, material=ALUMINIUM, process="turn", stock="Round bar 25 mm",
                notes=(f"Ø{TUBE_D:g} h7 on both sides of the collar: two bearings 6704 slide on by hand",
                       "Round both edges of the bore: cables run over them"))


# Claws of the cage: where they begin, how thick they are beside the plate and below it, and the radius of their lower corners.
# The skull swings past them when it tilts: tie and strut keep 34 from the axis. In front the link of the jaw does, from x = 389.3 on
CLAW_X, CLAW_T, CLAW_LOW, CLAW_R = 55.4, 5.5, 3.5, 4.5
PLAY = 0.25                                 # between claws and plate, for printing


def cage_clamp() -> tuple[float, float, float]:
    """Head of the screw that closes the cage round the tube. Its key comes through a hole in the core."""
    return (PX + CAGE_X[0] + 5.0, 7.0, RZ - 14.8)


def _claws() -> cq.Workplane:
    """The foot of the cage: a block on the tongue of the yaw plate, and two claws that reach round its edges and under it.
    Thin ribs take up the play. The aluminium presses them flat when the head slides on."""
    top, rear, end = PZ + YAW_TOP + YAW_PLATE_T, PX + CLAW_X, PX + TONGUE[0]
    low, half = top - YAW_PLATE_T, TONGUE[1] + PLAY
    corners = [(s * (half + CLAW_T - CLAW_R), low - PLAY - CLAW_LOW + CLAW_R, CLAW_R) for s in (1, -1)]
    claws = hull("x", [*corners, *((s * (half + CLAW_T - 1.0), top + 3.0, 1.0) for s in (1, -1))], rear, end)
    claws = claws.cut(box((rear - 1, end + 1), (-half, half), (low - PLAY, top))).cut(box((rear - 1, end + 1), (-6.0, 6.0), (low - 5, top)))
    neck = [(-7.0, top), (7.0, top), (7.0, RZ - 16.5), (10.5, RZ - 9.0), (-10.5, RZ - 9.0), (-7.0, RZ - 16.5)]
    more = [claws, slab("x", neck, PX + CAGE_X[0], PX + CAGE_X[1] + 5.0)]           # behind the neck turns the hub cap
    for s in (1, -1):
        more.append(box((rear, end), sorted((s * TONGUE[1], s * (half + 0.5))), (low + 2.6, low + 3.4)))
        more.append(box((rear, end), sorted((s * 6.6, s * 7.4)), (low - PLAY - 0.5, low)))
    return union(*more)


@lru_cache
def cage() -> Part:
    """Sits on the front end of the tube and stands on the tongue of the yaw plate, with two claws under it: so the tube is
    held at both ends. Its front ring is the clutch of the tilt: it closes round the disc on the servo. The whole cage goes
    into the core from above, through the opening in front of the hub."""
    (x0, x1), r = CAGE_X, 15.2
    a, b, c, d = PX + x0, PX + x1, PX + ROLL_CRANK_X, PX + ROLL_CRANK_X + DISC_T
    rear = cyl("x", 28.4, (a, 0, RZ), x1 - x0).union(_claws())
    ring = cyl("x", 2 * r, (c, 0, RZ), DISC_T).union(box((c - 1.5, d + 1.5), (-7.4, 6.2), (RZ - 22.6, RZ - 8.0), r=1.5, along="y"))
    solid = rear.union(ring)
    for s in (1, -1):
        arm = box((a, c + 0.5), sorted((s * 11.0, s * r)), (RZ - 8.5, RZ - 0.3))
        solid = solid.union(arm.intersect(cyl("x", 2 * r, (a, 0, RZ), d - a)))
    solid = solid.cut(cyl("x", TUBE_D + 0.1, (a - 1, 0, RZ), 15)).cut(box((a - 1, PX + TONGUE[0] + 1), (-0.8, 0.8), (RZ - 23, RZ)))
    solid = solid.cut(cyl("x", DISC_D + 0.1, (c, 0, RZ), DISC_T + 3)).cut(cyl("x", 25.6, (c, 0, RZ), -4))
    solid = solid.cut(box((c - 3, d + 3), (-0.8, 0.8), (RZ - 24, RZ - 8)))
    part = Part("TR-H-107", "Cage with clutch ring", solid, material=NYLON, process="print")
    x, _, z = cage_clamp()
    part.clearance((x, 7.0, z), "-y", "M3", 14.0, tag="clamp")
    part.take(cyl("y", 6.4, (x, 7.0, z), 6.0))
    nut_seat(part, (x, -4.5, z), (0, -1, 0), "M3", reach=8.0, tag="clamp nut")
    part.clearance((c + DISC_T / 2, 6.2, RZ - EAR_R), "-y", "M3", 13.6, tag="clutch")
    nut_seat(part, (c + DISC_T / 2, -4.6, RZ - EAR_R), (0, -1, 0), "M3", reach=4.0, tag="clutch nut")
    return part


@lru_cache
def spring_hook() -> Part:
    """Rear end of the balance spring. The screw in the base pulls it back: that sets the spring. The tip of the screw
    passes under the spring."""
    x, y, z = HOOK_X, SPRING_Y, SPRING_Z
    ex, ez = x + SPRING_EYE[0], SPRING_EYE[1]
    solid = box((x, x + 12.0), (y - 5.2, y + 5.2), (z - 5.0, z + 5.0), r=1.5, along="x")
    solid = solid.union(hull("y", [(x + 3.0, z + 4.0, 3.0), (x + 9.0, z + 3.0, 3.0), (ex, ez, 4.0)], y - 2.6, y + 2.6))
    part = Part("TR-H-112", "Spring hook", solid, material=NYLON, process="print")
    part.clearance((x, y, z), "+x", "M4", 12.0, through=True, tag="screw")
    nut_seat(part, (x + 4.0, y, z), (1, 0, 0), "M4", slot=(0, 1, 0), reach=8.0, tag="nut")
    part.hole((ex, y - 2.6, ez), "+y", 3.0, 5.2, through=True, note="hook of the spring", tag="spring")
    return part


HOOK_X = 242.6                              # rear face of the hook, spring set for the head with skin (calculated)


# --- Parts that are used more than once, in their own frame -----------------------------------------------------------

@lru_cache
def clutch_disc() -> Part:
    """Screwed to the horn of a servo. z = 0 lies on the horn. The lever slips on its rim.

    It is made of the same nylon as the levers: both grow alike when they get warm or damp. On a metal disc the ring of
    the jaw would lose 40 percent of its grip when the inside of the head gets 20 degrees warmer.
    """
    solid = cq.Workplane("XY").circle(DISC_D / 2).extrude(DISC_T).edges().chamfer(0.3)
    solid = solid.cut(cyl("z", 8.6, (0, 0, 0), 2.0))
    part = Part("TR-H-108", "Clutch disc", solid, material=NYLON, process="print", quantity=4,
                notes=("Keep the rim free of oil and paint: the clutch slips on it",))
    r, q = BIG["circle"], SMALL["circle"] / math.sqrt(2)
    part.hole((0, 0, DISC_T), "-z", 5.4, DISC_T, through=True, note="holds it on the port plate while the clutch is set", tag="test")
    for x, y in ((r, 0), (0, r), (-r, 0), (0, -r)):
        part.clearance((x, y, DISC_T), "-z", "M2.6", DISC_T, head="socket", head_depth=3.0, tag="big horn")
    for x, y in ((q, q), (-q, q), (-q, -q), (q, -q)):
        part.clearance((x, y, DISC_T), "-z", "M2", DISC_T, head="socket", head_depth=1.9, tag="small horn")
    return part


@lru_cache
def clutch_lever() -> Part:
    """A split ring that a screw with springs closes round the clutch disc. Its two pins move the joint."""
    t = DISC_T
    ring = cq.Workplane("XY").circle(15.2).extrude(t)
    for s in (1, -1):
        ring = ring.union(hull("z", [(s * CRANK_R, 0, 5.3), (s * 9.0, 0, 9.0)], 0, t))
        ring = ring.union(cyl("z", 5.4, (s * CRANK_R, 0, t - 0.5), 1.0))
    ears = box((-7.4, EAR_X), (8.0, 22.6), (-1.5, t + 1.5), r=1.5, along="x")
    solid = ring.union(ears).cut(cyl("z", DISC_D + 0.1, (0, 0, -5), 20)).cut(box((-0.8, 0.8), (8, 25), (-5, 12)))
    solid = solid.cut(cyl("z", 25.6, (0, 0, -5), 5)).cut(cyl("z", 25.6, (0, 0, t), 5))
    part = Part("TR-H-109", "Clutch lever", solid, material=NYLON, process="print", quantity=2)
    for s in (1, -1):
        part.clearance((s * CRANK_R, 0, t + 0.5), "-z", "M3", t + 0.5, tag="pin")
        nut_seat(part, (s * CRANK_R, 0, 2.6), (0, 0, -1), "M3", reach=3.0, tag="pin nut")
    part.clearance((EAR_X, EAR_R, t / 2), "-x", "M3", EAR_X + 7.4, tag="clamp")
    nut_seat(part, (-4.6, EAR_R, t / 2), (-1, 0, 0), "M3", reach=4.0, tag="clamp nut")
    return part


TEST_ARM = 100.0                            # from the axis of the clutch to the hole for the hook of the scale


@lru_cache
def test_arm() -> Part:
    """A tool: with it a luggage scale measures the clutches before they are screwed to their servos. z = 0 is its flat face.

    Flat face down it is screwed on a clutch lever. The other way round its boss goes into the rear ring of the cage from
    behind, and its two teeth hold the neck between ring and claws."""
    t, long = 5.0, 5.6                                      # long: the claws stand 1.1 behind the ring
    solid = hull("z", [(CRANK_R, 0, 6.5), (0, 0, 10.6), (-CRANK_R, 0, 6.5)], 0, t).union(hull("z", [(0, 0, 9.0), (TEST_ARM, 0, 6.5)], 0, t))
    solid = solid.union(cyl("z", TUBE_D - 0.2, (0, 0, t - 0.1), long + 0.1))
    for s in (1, -1):
        solid = solid.union(box((14.8, 17.6), sorted((s * 8.0, s * 11.4)), (0.0, t + long), r=1.0))
    solid = solid.cut(cyl("z", 10.4, (0, 0, -1), 20)).cut(cyl("z", 8.0, (TEST_ARM, 0, -1), 20))
    part = Part("TR-H-113", "Test arm", solid, material=NYLON, process="print", notes=("A tool, not a part of the head",))
    for s in (1, -1):
        part.clearance((s * CRANK_R, 0, t), "-z", "M3", t, tag="lever")
    return part


LINK_T = 4.5


def link(number: str, name: str, length: float, quantity: int = 2, dip: float = 0.0, boss: float = 0.0, lean: float = 0.0) -> Part:
    """z = 0 lies against the lever. The bearings are pressed in from there, up to a lip. With a dip the upper edge (+y) of
    the middle lies that much below the line between the pins, and it leaves room for a boss of that radius on the axis of the
    lever at every angle of the joint. lean: how much the line between the two axes slopes, in degrees."""
    ends = [(0, 0, 5.7), (length, 0, 5.7)]
    solid = hull("z", ends, 0, LINK_T)
    if dip:
        # Shallow at the ends, where it passes the pivot of the cradle, deep in the middle
        rear, front = ([(x, -dip - 3.0, 3.0), (deep, -dip - 11.0, 3.0)] for x, deep in ((17.0, 32.0), (length - 17.0, length - 32.0)))
        solid = union(hull("z", [*rear, *front], 0, LINK_T), hull("z", [ends[0], *rear], 0, LINK_T), hull("z", [ends[1], *front], 0, LINK_T))
        for a in range(0, int(L.STOP["neck_pitch"][1] + lean) + 4, 3):
            x, y = CRANK_R * math.sin(math.radians(a)), -CRANK_R * math.cos(math.radians(a))
            solid = solid.cut(cyl("z", 2 * boss, (x, y, -1), LINK_T + 2)).cut(cyl("z", 2 * boss, (length - x, y, -1), LINK_T + 2))
    part = Part(number, name, solid, material=NYLON, process="print", quantity=quantity)
    for x in (0.0, length):
        part.hole((x, 0, 0), "+z", 8.0, 4.0, fit="press", note="bearing 693", tag="bearing")
        part.hole((x, 0, 4.0), "+z", 6.6, LINK_T - 4.0, through=True, note="head of the pin")
        ribs(part, "z", 8.0, (x, 0, 0.5), 3.3, high=0.12)
    return part


@lru_cache
def pitch_link() -> Part:
    """Bent downwards, because the rear of the skull comes down on it when the nose goes up."""
    sx, _, sz = L.PITCH_SERVO
    lean = math.degrees(math.atan2(PZ - sz, PX - sx))
    return link("TR-H-110", "Pitch link", math.hypot(PX - sx, PZ - sz), dip=4.0, boss=7.6, lean=lean)


@lru_cache
def yaw_link() -> Part:
    return link("TR-H-111", "Yaw link", L.YAW_SERVO_X)
