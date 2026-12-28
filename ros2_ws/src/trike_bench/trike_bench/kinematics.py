# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Where a leg's knee and foot are for given joint angles, and back. Chassis frame: x forward, y left, z up. Meters and
radians. The firmware has the same in firmware/core/src/kinematics.cpp, and a test compares both."""

from __future__ import annotations

import math
from typing import NamedTuple

from .robot import GEOMETRY, JOINTS, LEGS

FOOT = GEOMETRY["foot"]
SOLE_DROP = FOOT["sole_centre_below_ankle"] + FOOT["sole_radius"]       # from the ankle down to the ground, foot level


class Angles(NamedTuple):
    roll: float
    pitch: float
    flexion: float


class Point(NamedTuple):
    x: float
    y: float
    z: float


def _turned(angle: float, x: float, z: float) -> tuple[float, float]:
    """About the y axis: what hangs down swings backward."""
    c, s = math.cos(angle), math.sin(angle)
    return c * x + s * z, c * z - s * x


class Leg:
    def __init__(self, name: str) -> None:
        self.name = name
        leg = LEGS[name]
        self.hip, self.side = leg["hip"], leg["side"]
        shape = GEOMETRY[leg["end"]]
        self.knee, self.ankle = shape["knee"], shape["ankle"]           # (x, z) from the joint above, all at zero
        self.offset = GEOMETRY["leg_plane_offset"] * self.side
        axes = {kind: JOINTS[f"{name}_{kind}"]["axis"] for kind in Angles._fields}
        self._way = Angles(axes["roll"][0], axes["pitch"][1], axes["flexion"][1])

    def _place(self, roll: float, x: float, z: float) -> Point:
        c, s = math.cos(self._way.roll * roll), math.sin(self._way.roll * roll)
        return Point(self.hip[0] + x, self.hip[1] + c * self.offset - s * z, self.hip[2] + s * self.offset + c * z)

    def in_plane(self, pitch: float, flexion: float) -> tuple[tuple[float, float], tuple[float, float]]:
        """Knee and ankle, (x, z) seen from the hip pitch axis."""
        first = self._way.pitch * pitch
        knee = _turned(first, *self.knee)
        shin = _turned(first + self._way.flexion * flexion, *self.ankle)
        return knee, (knee[0] + shin[0], knee[1] + shin[1])

    def forward(self, angles: Angles) -> Point:
        """The ankle. With the foot level the ground is SOLE_DROP below it."""
        _, ankle = self.in_plane(angles.pitch, angles.flexion)
        return self._place(angles.roll, *ankle)

    def tilt(self, angles: Angles) -> float:
        """rad that the sole of a foot in the air is off the level: the spring at the ankle holds the foot as it stands
        in the zero pose of the leg."""
        return self._way.pitch * angles.pitch + self._way.flexion * angles.flexion

    def ground(self, angles: Angles) -> float:
        """m from the hip pitch axis down to the ground that the sole just touches. The foot of a leaning lower leg
        comes down with one end of the flat part of its sole first."""
        tilt = self.tilt(angles)
        sole = (FOOT["sole_centre_below_ankle"] * math.cos(tilt) + 0.5 * FOOT["sole_straight"] * abs(math.sin(tilt))
                + FOOT["sole_radius"])
        return self.hip[2] - self.forward(angles).z + sole

    def bend(self, x: float, z: float) -> tuple[float, float] | None:
        """Pitch and flexion that put the ankle at (x, z) from the hip pitch axis, the knee bent the way it is built."""
        upper, lower = math.hypot(*self.knee), math.hypot(*self.ankle)
        knee_at = math.atan2(self.knee[1], self.knee[0])
        at_zero = math.remainder(math.atan2(self.ankle[1], self.ankle[0]) - knee_at, math.tau)
        cosine = (x * x + z * z - upper * upper - lower * lower) / (2.0 * upper * lower)
        if abs(cosine) > 1.0:
            return None
        bent = math.copysign(math.acos(cosine), at_zero)        # from the upper to the lower leg
        thigh = math.atan2(z, x) - math.atan2(lower * math.sin(bent), upper + lower * math.cos(bent))
        return (self._way.pitch * math.remainder(knee_at - thigh, math.tau),
                self._way.flexion * math.remainder(at_zero - bent, math.tau))

    def inverse(self, ankle: Point) -> Angles | None:
        """None if the ankle cannot get there. The angles are not checked against the joints' limits."""
        y, z = ankle.y - self.hip[1], ankle.z - self.hip[2]
        rest = y * y + z * z - self.offset * self.offset
        if rest <= 0.0:
            return None
        down = -math.sqrt(rest)                     # the leg hangs down, never up
        roll = math.atan2(z, y) - math.atan2(down, self.offset)
        bent = self.bend(ankle.x - self.hip[0], down)
        return bent and Angles(self._way.roll * math.remainder(roll, math.tau), *bent)


def inside(joint: str, angle: float, margin: float = 0.0) -> bool:
    """Is this angle between the joint's soft limits?"""
    low, high = (math.radians(v) for v in JOINTS[joint]["soft_deg"])
    return low + margin <= angle <= high - margin
