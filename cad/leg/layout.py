# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Where everything on the left hind leg sits. Millimeters and degrees.

Frame of the leg: the origin is on the hip pitch axis in the leg plane, x forward, y outboard, z up. All pivots, ranges
and the rod length come from robot/robot.yaml. The numbers written here are choices of this design: plate positions and
thicknesses.

The leg is a stack of layers across y. Every plate that lies in the leg plane is drawn with its own +z pointing inboard,
so a layer (outer, inner) is a plate whose face z = 0 is at y = outer.
"""

from __future__ import annotations

import math

import cadquery as cq
import numpy as np

from robot.definition import load

ROBOT = load()
MM = 1000.0
_hind, _foot = ROBOT["geometry"]["hind"], ROBOT["geometry"]["foot"]
JOINTS = {j["kind"]: j for j in ROBOT["joints"] if j["leg"] == "rl"}

# --- pivots, seen from the outboard side: (x, z) ----------------------------------------------------------------------
KNEE = (_hind["knee"][0] * MM, _hind["knee"][1] * MM)
ANKLE = (KNEE[0] + _hind["ankle"][0] * MM, KNEE[1] + _hind["ankle"][1] * MM)
AXIS_K = (_hind["drive_axis"][0] * MM, _hind["drive_axis"][1] * MM)         # the knee drive's axis
ROD_L = _hind["rod_length"] * MM
# Length of the drive's crank and of the lever on the lower link. The longer they are, the less the rod pulls on the
# bearing inside the knee drive, the weakest place of the leg in a stumble.
CRANK_R = _hind["crank_radius"] * MM
ROLL_Y = -ROBOT["geometry"]["leg_plane_offset"] * MM
FLOOR_Z = -ROBOT["chassis"]["origin_height"] * MM + ROBOT["legs"]["rl"]["hip"][2] * MM
CENTRE_Y = ROLL_Y - ROBOT["legs"]["rl"]["hip"][1] * MM                      # the robot's middle plane
SOLE_R, SOLE_STRAIGHT = _foot["sole_radius"] * MM, _foot["sole_straight"] * MM
SOLE_DROP = _foot["sole_centre_below_ankle"] * MM

THIGH_L = math.hypot(*KNEE)
SHANK_L = math.dist(KNEE, ANKLE)
THIGH_A = math.degrees(math.atan2(KNEE[1], KNEE[0]))                        # direction hip to knee
SHANK_A = math.degrees(math.atan2(ANKLE[1] - KNEE[1], ANKLE[0] - KNEE[0]))  # direction knee to ankle
CRANK_A = THIGH_A + 90.0                                                    # both cranks at zero
AXIS_U = math.hypot(*AXIS_K)                                                # hip to knee-drive axis, along the thigh


def limits(kind: str) -> tuple[tuple[float, float], tuple[float, float]]:
    """(rubber touches, metal touches) for the low and the high end of a joint."""
    j = JOINTS[kind]
    return (j["stop_deg"][0], j["hard_deg"][0]), (j["stop_deg"][1], j["hard_deg"][1])


# --- layers across y (outer face, inner face) -------------------------------------------------------------------------
PLATE = 6.0                                 # every plate that carries a drive or a bearing
HUB_H, DISC_T, GAP = 3.0, 4.5, 1.5  # drive hub, disc on it, air between a drive plate and what turns in front of it
THIGH_OUT = (18.0, 12.0)                    # 24 mm of air between the plates: the lower link and four stock washers
THIGH_IN = (-12.0, -18.0)
ROD_HALF = 6.0                              # the rod lives in |y| < 6
# 0.2 mm less than the washers leave: without that air the knee binds as soon as the long screws of the thigh are tight.
LINK_OUT, LINK_IN = (8.8, 6.0), (-6.0, -9.0)
CRANK_HUB = (THIGH_OUT[0] - HUB_H, ROD_HALF)                                # the crank's half on the knee drive's hub
CRANK_ARM = THIGH_OUT[1] - GAP              # from here on it may be wider than the hole in the outer plate
CRANK_BEARING = (-ROD_HALF, -10.0)                                          # the crank's second cheek
PITCH_FACE = THIGH_IN[1] - DISC_T - HUB_H   # mounting face of the pitch drive
DRIVE_PLATE = (PITCH_FACE + PLATE, PITCH_FACE)
KNEE_FACE = THIGH_OUT[0]                    # mounting face of the knee drive
AXLE_L, AXLE_SUNK = 16.0, 1.0               # length of the stub axle opposite a drive, how deep it sits in its plate
ARM_T = 5.0                                 # outer arm and front bulkhead: they carry nothing but one bushing
ARM = (THIGH_OUT[0] + 7.0 + ARM_T, THIGH_OUT[0] + 7.0)                      # far out: there the bushing carries less

# --- layers along x: rear to front ------------------------------------------------------------------------------------
WALL_X = 31.5                               # inner faces of the yoke's walls: an X4 (55 mm) fits between them
REAR_WALL = (-WALL_X - PLATE, -WALL_X)
ROLL_FACE = REAR_WALL[0] - DISC_T - HUB_H   # mounting face of the roll drive
ROLL_PLATE = (ROLL_FACE, ROLL_FACE + PLATE)
FRONT_WALL = (WALL_X, WALL_X + 5.0)         # it only carries the stub axle at the front
BULKHEAD = (FRONT_WALL[1] + 5.5, FRONT_WALL[1] + 5.5 + ARM_T)
TOP = (31.5, 31.5 + PLATE)                  # top plate, lower and upper face
SPINE = (-120.0, -110.0)                    # inboard and outboard face; the inboard face is the interface

# --- free pieces of cable, mm between the ties, by the joint they cross (see cables.py) -------------------------------
# At the pitch joint the drive at the knee decides: its plug is where the piece begins.
FREE_CABLE = {"pitch": {"X4": 115.0, "X6": 105.0}, "roll, knee cable": 105.0, "roll, pitch cable": 130.0}

# --- the hip interface ------------------------------------------------------------------------------------------------
INTERFACE = [(x, z) for x in (-20.0, 20.0) for z in (-15.0, 25.0)]

# --- frames -----------------------------------------------------------------------------------------------------------

def polar(r: float, degrees: float) -> tuple[float, float]:
    return r * math.cos(math.radians(degrees)), r * math.sin(math.radians(degrees))


def from_thigh(point: tuple[float, float]) -> tuple[float, float]:
    """From the thigh's frame, (toward the knee, forward), to (x, z) of the leg."""
    c, s = polar(1.0, THIGH_A)
    return c * point[0] - s * point[1], s * point[0] + c * point[1]


def side(origin: tuple[float, float], angle: float, y: float) -> cq.Location:
    """Frame of a plate in the leg plane: part x along `angle`, part y 90 degrees further, part z inboard. Its z = 0 is
    at `y`."""
    c, s = polar(1.0, angle)
    return cq.Plane(origin=(origin[0], y, origin[1]), xDir=(c, 0, s), normal=(0, -1, 0)).location


def thigh(y: float) -> cq.Location:
    return side((0.0, 0.0), THIGH_A, y)


def shank(y: float) -> cq.Location:
    return side(KNEE, SHANK_A, y)


def leg(y: float) -> cq.Location:
    """Part x is forward and part y is up."""
    return side((0.0, 0.0), 0.0, y)


def across(x: float) -> cq.Location:
    """Frame of a plate that stands across the leg: part x is outboard, part y is up, part z is forward. Origin on the
    roll axis."""
    return cq.Plane(origin=(x, ROLL_Y, 0), xDir=(0, 1, 0), normal=(1, 0, 0)).location


def drive_loc(origin, axis, up, twist: float) -> cq.Location:
    """Frame of a drive: z leaves the output along `axis`; its housing is turned by `twist` from `up`."""
    z = cq.Vector(*axis)
    base = cq.Plane(origin=origin, xDir=cq.Vector(*up), normal=z).location
    return base * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), twist)


# --- poses ------------------------------------------------------------------------------------------------------------
GROUPS = ("hip", "yoke", "thigh", "crank", "rod", "shank", "foot")
Q = tuple[float, float, float, float]       # roll, pitch, flexion, ankle in degrees


def _turn(axis: str, point: tuple[float, float, float], degrees: float) -> np.ndarray:
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    r = np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]]}[axis])
    out = np.eye(4)
    out[:3, :3] = r
    p = np.array(point)
    out[:3, 3] = p - r @ p
    return out


def place(group: str, q: Q) -> np.ndarray:
    """Where a group moves to from the zero pose, as a 4 x 4 matrix in the leg frame. Signs as in robot.yaml."""
    roll, pitch, flexion, ankle = (*q, 0.0, 0.0, 0.0, 0.0)[:4]
    if group == "hip":
        return np.eye(4)
    yoke = _turn("x", (0, ROLL_Y, 0), roll)
    if group == "yoke":
        return yoke
    upper = yoke @ _turn("y", (0, 0, 0), pitch)
    if group == "thigh":
        return upper
    if group == "crank":
        return upper @ _turn("y", (AXIS_K[0], 0, AXIS_K[1]), flexion)
    if group == "rod":                      # the rod stays parallel to the thigh and follows the crank pin
        at = np.array(polar(CRANK_R, CRANK_A - flexion)) - np.array(polar(CRANK_R, CRANK_A))
        move = np.eye(4)
        move[0, 3], move[2, 3] = at
        return upper @ move
    lower = upper @ _turn("y", (KNEE[0], 0, KNEE[1]), flexion)
    if group == "shank":
        return lower
    if group == "foot":
        return lower @ _turn("y", (ANKLE[0], 0, ANKLE[1]), ankle)
    raise KeyError(group)


def location(matrix: np.ndarray) -> cq.Location:
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in matrix[:3, :].ravel()])
    return cq.Location(t)
