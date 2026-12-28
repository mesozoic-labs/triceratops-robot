# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Where everything in the head is: axes, ranges and the numbers that more than one part uses.

Lengths are millimeters and angles degrees. The frame is the robot's: x forward, y to its left, z up, every joint at zero.
Axes, ranges and stops of the joints, the guard and the port come from robot/expression.yaml. Eyes, lids and brows are
laid out here, from the way the eye looks. That file repeats their axes for others, and cad/tests/test_head.py compares.
"""

from __future__ import annotations

import math
from functools import lru_cache

import numpy as np

from cad.body.posture import expression

SPEC = expression()
JOINT = SPEC["joints"]
PORT = SPEC["ports"]

PITCH = tuple(map(float, JOINT["neck_pitch"]["at"]))        # neck_pitch and neck_yaw cross here
ROLL = tuple(map(float, JOINT["neck_roll"]["at"]))
PX, PZ = PITCH[0], PITCH[2]
RZ = ROLL[2]
FOOT = tuple(map(float, PORT["places"]["neck"]["at"]))      # middle of the port's face
STOP = {name: tuple(map(float, JOINT[name]["stop_deg"])) for name in ("neck_pitch", "neck_yaw", "neck_roll")}
RANGE = {name: tuple(map(float, JOINT[name]["range_deg"])) for name in ("neck_pitch", "neck_yaw", "neck_roll")}


def _ends(joint: str) -> tuple[tuple[float, float], tuple[float, float]]:
    """Range of the software and hard stops."""
    return tuple(map(float, JOINT[joint]["range_deg"])), tuple(map(float, JOINT[joint]["stop_deg"]))

# --- Drives of the neck -----------------------------------------------------------------------------------------------
CRANK_R = 17.0                  # distance of the pins from the axis, the same at both ends of every link
DISC_D, DISC_T = 24.0, 5.0      # clutch disc on a servo's horn
PITCH_SERVO = (247.0, -16.0, 74.3)      # shaft of the servo, at the face of its case. It looks to the right (-y)
YAW_SERVO_X = 28.0              # its shaft, in front of the yaw axis. The servo hangs under the yaw plate, horn down

# --- Slip clutches: a split ring that a screw with disc springs closes round a disc or a shaft ------------------------
# Torque at which each one slips (N m), diameter it slips on, and its springs: how many of 0.2 mm, how many of 0.3 mm. The
# thin ones push almost evenly while they are pressed: there the clutch keeps its setting although the nylon creeps. The
# thick ones have reserve for the case that the friction is lower than assumed
CLUTCH = {"pitch": (1.5, 24.0, 0, 6), "yaw": (1.0, 24.0, 0, 6), "roll": (0.7, 24.0, 2, 2), "jaw": (0.25, 24.0, 6, 0),
          "brow": (0.25, 8.0, 2, 2)}
THIN, THICK = 0.2, 0.3          # mm
FRICTION = 0.25                 # nylon on nylon, dry (estimated: 0.2 to 0.35). That is why each clutch is measured
BRAKE = (80.0, 0, 4)            # pull of each brake screw on the levers of nod and turn (N), its springs


def clutch_pull(torque: float, d: float) -> float:
    """Pull of the clamp screw (N) at which a ring round a disc slips. The ring acts on each half like a belt."""
    return torque / (d / 1000.0 * math.sinh(FRICTION * math.pi))


# --- Head: jaw --------------------------------------------------------------------------------------------------------
JAW = tuple(map(float, JOINT["jaw"]["at"]))     # as far back and as low as the neck lets it
JAW_RANGE, JAW_STOP = _ends("jaw")
JAW_SHAFT = (427.0, 60.0)       # x, z of its servo's shaft
JAW_PIN = (395.0, 70.0)         # x, z of the pin of the servo's lever, mouth shut
JAW_LUG = (395.0, 55.0)         # x, z of the pin on the jaw, mouth shut. Between the two runs the link

# --- Head: eyes -------------------------------------------------------------------------------------------------------
# The left eye looks 14 degrees further forward and 16 degrees further up than the anatomical socket (D78).
# n: the way it looks. u: from the rear corner of the eye to the front one. v: up in the picture. The right eye mirrors it.
_N = np.array([0.6319, 0.7279, 0.2661])
EYE_N = _N / np.linalg.norm(_N)
_V = np.array([0.0, -EYE_N[2], EYE_N[1]])
EYE_V = _V / np.linalg.norm(_V)
EYE_U = np.cross(EYE_N, EYE_V)          # points backward for the left eye ...
if EYE_U[0] < 0:
    EYE_U = -EYE_U                      # ... so it is turned round: u, v, n is a left-handed frame
EYE_ON_SKIN = np.array([388.21, 64.83, 99.63])
LENS_D = 38.1                           # a half ball of 1 1/2 inch
EYE_DEEP = 8.0                          # middle of the lens ball under the plane of the skin
EYE_C = EYE_ON_SKIN - EYE_DEEP * EYE_N

LID_EDGE_OPEN = 64.0                            # angle of the lid's edge about u at 0, wide open. 0 looks along n, positive is up
LID_RANGE, LID_STOP = _ends("left_lid")
BROW_RANGE, BROW_STOP = _ends("left_brow")
BROW_AT = (-27.4, 12.2)                         # axis of the brow, along n: a and b in the frame of the eye
BROW_SERVO = (343.0, 49.0, 119.0)               # face of its servo's case on the left. The horn looks down
BROW_CRANK = 50.0                               # where the crank on that horn points at zero, degrees from x to y
BROW_BALL = (16.0, 19.0)                        # ball of the crank: distance from the shaft, and below the face


def eye(a: float, b: float, h: float) -> tuple[float, float, float]:
    """A point of the left eye: a along u (forward), b along v (up), h along n (outward), from the middle of the ball."""
    return tuple(EYE_C + a * EYE_U + b * EYE_V + h * EYE_N)


def way(a: float, b: float, h: float) -> tuple[float, float, float]:
    """A direction, given in the frame of the left eye."""
    return tuple(a * EYE_U + b * EYE_V + h * EYE_N)


def about_u(r: float, degrees: float, a: float = 0.0) -> tuple[float, float, float]:
    """A point at radius r around u. 0 degrees looks along n (outward), 90 along v (up)."""
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return eye(a, r * s, r * c)


def place(x: float, y: float, z: float) -> tuple[float, float, float]:
    """From the crossing point of pitch and yaw into the robot's frame."""
    return (PX + x, y, PZ + z)


# --- Motion -----------------------------------------------------------------------------------------------------------
# A group is everything that moves together. Levers and links of the neck are groups of their own.
CHAIN = {"neck_pitch": (PITCH, (0, 1, 0), "trunk"), "neck_yaw": (PITCH, (0, 0, 1), "neck_pitch"),
         "neck_roll": (ROLL, (1, 0, 0), "neck_yaw"), "jaw": (JAW, (0, 1, 0), "neck_roll")}


def _other(v) -> tuple[float, float, float]:
    """The same axis on the right side of the head. An axis of turning does not mirror like an arrow."""
    return (-v[0], v[1], -v[2])


_LID, _BROW, _P = tuple(np.cross(EYE_V, EYE_N)), tuple(np.cross(EYE_U, EYE_V)), eye(*BROW_AT, 0)
CHAIN |= {"left_lid": (tuple(EYE_C), _LID, "neck_roll"), "right_lid": ((EYE_C[0], -EYE_C[1], EYE_C[2]), _other(_LID), "neck_roll"),
          "left_brow": (_P, _BROW, "neck_roll"), "right_brow": ((_P[0], -_P[1], _P[2]), _other(_BROW), "neck_roll")}
POSE = ("neck_pitch", "neck_yaw", "neck_roll", "jaw", "left_lid", "right_lid", "left_brow", "right_brow")


def turn(at: tuple, axis: tuple, degrees: float) -> np.ndarray:
    """4 x 4: turns by the right-hand rule around an axis through `at`."""
    a = np.array(axis, float)
    a /= np.linalg.norm(a)
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    out = np.eye(4)
    out[:3, :3] = np.eye(3) + s * k + (1 - c) * k @ k
    out[:3, 3] = np.array(at, float) - out[:3, :3] @ np.array(at, float)
    return out


def in_eye(p) -> np.ndarray:
    """a, b, h of a point near the left eye."""
    q = np.array(p, float) - EYE_C
    return np.array([q @ EYE_U, q @ EYE_V, q @ EYE_N])


def crank_ball(crank: float = 0.0) -> tuple[float, float, float]:
    """Middle of the ball on the left crank, when the crank has turned by so many degrees from x to y."""
    t = math.radians(BROW_CRANK + crank)
    return (BROW_SERVO[0] + BROW_BALL[0] * math.cos(t), BROW_SERVO[1] + BROW_BALL[0] * math.sin(t), BROW_SERVO[2] - BROW_BALL[1])


def _fork(crank: float) -> float:
    """Direction from the axis of the left brow to the ball, in degrees from u to v."""
    a, b, _ = in_eye(crank_ball(crank))
    return math.degrees(math.atan2(b - BROW_AT[1], a - BROW_AT[0]))


@lru_cache(maxsize=4096)
def crank_turn(brow: float) -> float:
    """How far the left crank turns (degrees from x to y) when the brow turns by so many degrees, front end up positive."""
    lo, hi = -45.0, 45.0
    rising = _fork(5.0) > _fork(0.0)
    for _ in range(50):
        mid = (lo + hi) / 2
        if (_fork(mid) - _fork(0.0) < brow) == rising:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


@lru_cache(maxsize=4096)
def jaw_drive(jaw: float) -> tuple[float, tuple[float, float]]:
    """How far the lever on the servo of the jaw turns (degrees, down positive), and where its pin is, for a jaw angle."""
    c, s = math.cos(math.radians(jaw)), math.sin(math.radians(jaw))
    dx, dz = JAW_LUG[0] - JAW[0], JAW_LUG[1] - JAW[2]
    lug = (JAW[0] + dx * c + dz * s, JAW[2] - dx * s + dz * c)
    arm, link = math.dist(JAW_SHAFT, JAW_PIN), math.dist(JAW_PIN, JAW_LUG)
    far = math.dist(JAW_SHAFT, lug)
    base = math.atan2(lug[1] - JAW_SHAFT[1], lug[0] - JAW_SHAFT[0])
    open_by = math.acos((arm ** 2 + far ** 2 - link ** 2) / (2 * arm * far))
    angle = base - open_by                                  # of the two solutions the one with the pin above the lug
    start = math.atan2(JAW_PIN[1] - JAW_SHAFT[1], JAW_PIN[0] - JAW_SHAFT[0])
    turn_by = math.degrees((angle - start + math.pi) % (2 * math.pi) - math.pi)
    return turn_by, (JAW_SHAFT[0] + arm * math.cos(angle), JAW_SHAFT[1] + arm * math.sin(angle))


def shift(vector: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, 3] = vector
    return out


def where(group: str, pose: dict[str, float]) -> np.ndarray:
    """The 4 x 4 transform of a group: from its place at zero to its place in this pose."""
    if group in ("trunk", "port"):
        return np.eye(4)
    if group in CHAIN:
        at, axis, parent = CHAIN[group]
        return where(parent, pose) @ turn(at, axis, pose.get(group, 0.0))
    if group in ("left crank", "right crank"):
        side = 1 if group.startswith("left") else -1
        by = crank_turn(round(pose.get(group.split()[0] + "_brow", 0.0), 6))
        return where("neck_roll", pose) @ turn((BROW_SERVO[0], side * BROW_SERVO[1], 0), (0, 0, 1), side * by)
    if group in ("jaw lever", "jaw link"):
        jaw = round(pose.get("jaw", 0.0), 6)
        by, pin = jaw_drive(jaw)
        if group == "jaw lever":                        # a turn from x to z runs against the right-hand rule about y
            return where("neck_roll", pose) @ turn((JAW_SHAFT[0], 0, JAW_SHAFT[1]), (0, 1, 0), -by)
        lug = where("jaw", {"jaw": jaw}) @ np.array([JAW_LUG[0], 0, JAW_LUG[1], 1.0])
        was = math.atan2(JAW_LUG[1] - JAW_PIN[1], JAW_LUG[0] - JAW_PIN[0])
        now = math.atan2(lug[2] - pin[1], lug[0] - pin[0])
        move = shift(np.array([pin[0] - JAW_PIN[0], 0, pin[1] - JAW_PIN[1]]))
        return where("neck_roll", pose) @ move @ turn((JAW_PIN[0], 0, JAW_PIN[1]), (0, 1, 0), -math.degrees(now - was))
    pitch, yaw = pose.get("neck_pitch", 0.0), pose.get("neck_yaw", 0.0)
    if group == "pitch lever":
        return turn(PITCH_SERVO, (0, 1, 0), pitch)
    if group.endswith("pitch link"):                    # stays parallel to itself, its ends run on two equal circles
        side = 1 if group.startswith("upper") else -1
        a = math.radians(pitch)
        return shift(side * CRANK_R * np.array([math.sin(a), 0, math.cos(a) - 1]))
    if group == "yaw lever":                            # seen from the yaw stage everything on the cradle turns back
        return where("neck_yaw", pose) @ turn(place(YAW_SERVO_X, 0, 0), (0, 0, 1), -yaw)
    if group.endswith("yaw link"):
        side = 1 if group.startswith("left") else -1
        a = math.radians(-yaw)
        return where("neck_yaw", pose) @ shift(side * CRANK_R * np.array([-math.sin(a), math.cos(a) - 1, 0]))
    raise KeyError(group)
