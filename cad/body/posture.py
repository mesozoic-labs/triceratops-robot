# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""How the robot can hold its body with its feet on the floor: joint angles for a posture, and what stops it.

Numbers of the robot come from robot/robot.yaml, postures and ranges from robot/expression.yaml. Lengths in the
interface are millimeters and angles degrees, as in that file; inside they are meters and radians.

Frame: x forward, y left, z up. A posture says where the chassis origin is, measured from the zero pose, and how the
chassis is turned about it. The feet do not slip: a sole is a cylinder along x that rolls on the floor when its leg
leans sideways, so the ankle moves a little although the foot stays where it is.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from functools import cached_property, lru_cache
from math import acos, asin, atan2, cos, degrees, hypot, radians, sin, sqrt

import yaml

from robot.definition import ROOT, load

ROBOT = load()
LEGS = tuple(ROBOT["legs"])                                 # fl fr rl rr
JOINTS = {j["name"]: j for j in ROBOT["joints"]}
OFFSET = ROBOT["geometry"]["leg_plane_offset"]
FOOT = ROBOT["geometry"]["foot"]
HEIGHT = ROBOT["chassis"]["origin_height"]
SOLE_R, SOLE_DROP = FOOT["sole_radius"], FOOT["sole_centre_below_ankle"]
ANKLE = FOOT["ankle_range_deg"]
CLASH = ROBOT["leg_clash_guard"]["min_distance"]
SENSE = {n: JOINTS[f"{n}_flexion"]["axis"][1] for n in LEGS}   # which way positive flexion turns the lower leg about +y


@lru_cache
def expression() -> dict:
    """robot/expression.yaml as nested dictionaries."""
    return yaml.safe_load((ROOT / "robot" / "expression.yaml").read_text())


@dataclass(frozen=True)
class Step:
    """Where a foot is, measured from its place at the zero pose, in millimeters. up > 0: it is in the air."""

    forward: float = 0.0
    outward: float = 0.0
    up: float = 0.0


@dataclass(frozen=True)
class Posture:
    """The chassis measured from the zero pose: lean > 0 tips right, bow > 0 is nose down, twist > 0 turns left."""

    forward: float = 0.0
    left: float = 0.0
    up: float = 0.0
    lean: float = 0.0
    bow: float = 0.0
    twist: float = 0.0
    feet: dict[str, Step] = field(default_factory=dict, hash=False)

    @cached_property
    def turn(self) -> tuple[tuple[float, ...], ...]:
        """Rotation from the chassis to the world, row by row: lean first, then bow, then twist."""
        r, p, y = radians(self.lean), radians(self.bow), radians(self.twist)
        cr, sr, cp, sp, cy, sy = cos(r), sin(r), cos(p), sin(p), cos(y), sin(y)
        return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                (-sp, cp * sr, cp * cr))

    @property
    def origin(self) -> tuple[float, float, float]:
        return self.forward / 1000, self.left / 1000, HEIGHT + self.up / 1000

    def place(self, point: tuple[float, float, float]) -> tuple[float, ...]:
        """A point of the chassis (meters) in the world."""
        return tuple(o + sum(m * p for m, p in zip(row, point)) for o, row in zip(self.origin, self.turn))


class OutOfReach(ValueError):
    """The leg is not long enough, or would fold beyond itself."""


@dataclass(frozen=True)
class Leg:
    """One solved leg. Angles in degrees with the signs of robot.yaml; points in meters in the world."""

    roll: float
    pitch: float
    flexion: float
    ankle: float
    knee_at: tuple[float, float]                            # x and z in the chassis frame, for the clash guard
    ankle_at: tuple[float, float]
    contact: tuple[float, float, float]                     # middle of the sole's line on the floor, in the world
    heading: tuple[float, float, float]                     # direction of that line


def _inverse(name: str, x: float, out: float, z: float) -> tuple[float, float, float]:
    """Ankle seen from the hip (forward, outboard, up) -> roll, pitch, flexion in radians."""
    g = ROBOT["geometry"][ROBOT["legs"][name]["end"]]
    down2 = out * out + z * z - OFFSET * OFFSET
    if down2 <= 0:
        raise OutOfReach(f"{name}: the foot is too close to the hip")
    down = sqrt(down2)
    roll = atan2(z, out) - atan2(-down, OFFSET)
    upper, lower = g["upper_length"], g["lower_length"]
    c = (x * x + down2 - upper * upper - lower * lower) / (2 * upper * lower)
    if abs(c) > 1:
        raise OutOfReach(f"{name}: the leg is {'too short' if c > 0 else 'too long'}")
    first, second = atan2(g["knee"][1], g["knee"][0]), atan2(g["ankle"][1], g["ankle"][0])
    zero = math.remainder(second - first, math.tau)
    bend = math.copysign(acos(c), zero)
    direction = atan2(-down, x) - atan2(lower * sin(bend), upper + lower * cos(bend))
    pitch = math.remainder(first - direction, math.tau)
    flexion = SENSE[name] * math.remainder(zero - bend, math.tau)
    return math.remainder(roll, math.tau), pitch, flexion


def _side_view(name: str, roll: float, pitch: float, flexion: float) -> tuple[tuple[float, float], ...]:
    """Knee and ankle in the chassis frame, seen from the side (x, z)."""
    leg = ROBOT["legs"][name]
    g = ROBOT["geometry"][leg["end"]]
    def turned(p, a):
        return p[0] * cos(a) + p[1] * sin(a), p[1] * cos(a) - p[0] * sin(a)
    kx, kz = turned(g["knee"], pitch)
    ax, az = turned(g["ankle"], pitch + SENSE[name] * flexion)
    lift = OFFSET * sin(roll)
    hx, _, hz = leg["hip"]
    return (hx + kx, hz + lift + kz * cos(roll)), (hx + kx + ax, hz + lift + (kz + az) * cos(roll))


def solve_leg(name: str, posture: Posture) -> Leg:
    leg = ROBOT["legs"][name]
    side, (hx, hy, hz), step = leg["side"], leg["hip"], posture.feet.get(name, Step())
    (a, b, c), (d, e, f), (g, h, i) = posture.turn
    ox, oy, oz = posture.origin
    px, py = hx + step.forward / 1000 - ox, side * (abs(hy) + OFFSET + step.outward / 1000) - oy
    pz = step.up / 1000 - oz
    tilt, ux, uy = 0.0, 1.0, 0.0        # the sole: how far it leans to its left, and where its line points
    for _ in range(20):                 # its tilt depends on the leg's angle, and the other way round
        aside = SOLE_R * tilt + SOLE_DROP * sin(tilt)
        x, y, z = px - aside * uy, py + aside * ux, pz + SOLE_R + SOLE_DROP * cos(tilt)
        x, y, z = a * x + d * y + g * z - hx, b * x + e * y + h * z - hy, c * x + f * y + i * z - hz
        roll, pitch, flexion = _inverse(name, x, side * y, z)
        cr, sr = cos(roll), side * sin(roll)
        nx, ny, nz = b * cr + c * sr, e * cr + f * sr, h * cr + i * sr      # the pitch axis, pointing left
        flat, new = hypot(nx, ny), -asin(max(-1.0, min(1.0, nz)))
        change = abs(new - tilt) + abs(ny / flat - ux) + abs(-nx / flat - uy)
        tilt, ux, uy = new, ny / flat, -nx / flat
        if change < 1e-10:
            break
    # From the chassis' x axis to the sole's line, about the pitch axis: what pitch, flexion and ankle turn together.
    level = atan2(-g * uy * nx + g * ux * ny + (a * uy - d * ux) * nz, a * ux + d * uy)
    bent = pitch + SENSE[name] * flexion
    knee, end = _side_view(name, roll, pitch, flexion)
    contact = (px + ox - SOLE_R * tilt * uy, py + oy + SOLE_R * tilt * ux, step.up / 1000)
    angles = [degrees(v) for v in (roll, pitch, flexion, level - bent)]
    return Leg(*angles, knee, end, contact, (ux, uy, 0.0))


def solve(posture: Posture) -> dict[str, Leg]:
    return {name: solve_leg(name, posture) for name in LEGS}


def side_distance(one: Leg, other: Leg) -> float:
    """The measure of leg_clash_guard: how near two lower legs come, seen from the side."""
    a, b, c, d = one.knee_at, one.ankle_at, other.knee_at, other.ankle_at
    def cross(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    def off(p, q, r):
        ex, ez = r[0] - q[0], r[1] - q[1]
        t = max(0.0, min(1.0, ((p[0] - q[0]) * ex + (p[1] - q[1]) * ez) / (ex * ex + ez * ez)))
        return hypot(p[0] - q[0] - t * ex, p[1] - q[1] - t * ez)
    if cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0:
        return 0.0
    return min(off(a, c, d), off(b, c, d), off(c, a, b), off(d, a, b))


def margins(legs: dict[str, Leg], limits: dict[str, tuple[float, float]] | None = None) -> dict[str, float]:
    """Room left before each limit: degrees for joints and ankles, millimeters for the clash guard. Negative: broken."""
    room: dict[str, float] = {}
    for name, leg in legs.items():
        for kind in ("roll", "pitch", "flexion"):
            low, high = (limits or {}).get(f"{name}_{kind}", JOINTS[f"{name}_{kind}"]["soft_deg"])
            value = getattr(leg, kind)
            room[f"{name}_{kind} low"], room[f"{name}_{kind} high"] = value - low, high - value
        room[f"{name}_ankle low"], room[f"{name}_ankle high"] = leg.ankle - ANKLE[0], ANKLE[1] - leg.ankle
    for side in "lr":
        room[f"clash {side}"] = 1000 * (side_distance(legs[f"f{side}"], legs[f"r{side}"]) - CLASH)
    return room


def tightest(posture: Posture, limits: dict | None = None) -> tuple[str, float]:
    """The limit with the least room, and that room. The ankle of a foot in the air hangs freely and does not count."""
    try:
        room = margins(solve(posture), limits)
    except OutOfReach as e:
        return str(e), -math.inf
    flying = [n for n, s in posture.feet.items() if s.up > 0]
    room = {k: v for k, v in room.items() if not any(k.startswith(f"{n}_ankle") for n in flying)}
    name = min(room, key=room.get)
    return name, room[name]


def allowed(posture: Posture, limits: dict | None = None) -> bool:
    return tightest(posture, limits)[1] >= -1e-6


def furthest(key: str, sign: int, start: Posture = Posture(), limits: dict | None = None,
             most: float = 400.0) -> tuple[float, str]:
    """How far one motion goes from `start` until something stops it, and what does."""
    step, value, why = 8.0, 0.0, "nothing"
    if not allowed(start, limits):
        return math.nan, tightest(start, limits)[0]
    while step > 0.05 and value < most:
        ahead = replace(start, **{key: getattr(start, key) + sign * (value + step)})
        reason, room = tightest(ahead, limits)
        if room >= -1e-6:
            value += step
        else:
            why, step = reason, step / 2
    return sign * value, why
