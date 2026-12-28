# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Slow motions for one leg. Each function turns the angles that the leg has now into moments: a time, three angles and
three speeds. All begin at the present angles and end at rest. No ROS in here.

Another motion is another function in this file. ros2_ws/README.md says where postures and a walking policy go.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import NamedTuple

from trike_bench.kinematics import Angles, Leg, Point
from trike_bench.robot import JOINTS

STEP = 0.05                     # s between two moments. The controller draws a smooth curve through them
MARGIN = math.radians(1.0)      # kept free before a joint's soft limit
FASTEST = 1.0                   # rad/s of any joint. More is no slow test any more
LONGEST = 600.0                 # s
Way = Callable[[float], Angles]


class Moment(NamedTuple):
    time: float
    angles: Angles
    speeds: Angles


class NotPossible(ValueError):
    """The leg cannot do this, or only faster than a slow test should be."""


def smooth(share: float) -> float:
    """From 0 to 1 without a jerk at either end. In the middle it is 1.875 times as fast as a straight line."""
    u = min(max(share, 0.0), 1.0)
    return u * u * u * (10.0 + u * (6.0 * u - 15.0))


def checked(leg: str, way: Way, seconds: float) -> list[Moment]:
    """The moments of a way. A leg that hangs limp may begin outside of its limits. It must not go further out."""
    if not STEP < seconds <= LONGEST:
        raise NotPossible(f"a motion cannot take {seconds:g} s. {LONGEST:.0f} s are the longest")
    count, near, rest = max(2, math.ceil(seconds / STEP)), 1e-4, Angles(0.0, 0.0, 0.0)
    out = [Moment(0.0, way(0.0), rest)]
    for i in range(1, count):
        t = seconds * i / count
        speeds = Angles(*((b - a) / (2.0 * near) for a, b in zip(way(t - near), way(t + near))))
        out.append(Moment(t, way(t), speeds))
    out.append(Moment(seconds, way(seconds), rest))         # the controller wants an exact zero at the end
    for i, kind in enumerate(Angles._fields):
        joint, first = f"{leg}_{kind}", out[0].angles[i]
        low, high = (math.radians(v) for v in JOINTS[joint]["soft_deg"])
        low, high = low + MARGIN, high - MARGIN
        for far in (min(m.angles[i] for m in out), max(m.angles[i] for m in out)):
            if not min(low, first) - 1e-9 <= far <= max(high, first) + 1e-9:
                raise NotPossible(f"{joint} would have to go to {math.degrees(far):.0f}°. It may go from "
                                  f"{math.degrees(low):.0f}° to {math.degrees(high):.0f}°")
        fastest = max(*(abs(m.speeds[i]) for m in out),
                      *(abs(b.angles[i] - a.angles[i]) / (b.time - a.time) for a, b in zip(out, out[1:])))
        if fastest > FASTEST:
            raise NotPossible(f"{joint} would turn with {fastest * 30 / math.pi:.1f} rpm. A slow test ends at "
                              f"{FASTEST * 30 / math.pi:.1f} rpm: give it more time")
    return out


def _bent(leg: Leg, ankle: Point) -> Angles:
    angles = leg.inverse(ankle)
    if angles is None:
        raise NotPossible(f"the leg {leg.name} is too short, or cannot fold that far")
    return angles


def to(leg: str, now: Angles, goal: Angles, seconds: float = 0.0) -> list[Moment]:
    """All joints together to these angles. Without a time it takes as long as 0.5 rad/s need."""
    far = max(abs(b - a) for a, b in zip(now, goal))
    seconds = seconds or max(1.0, 1.875 * far / 0.5)

    def way(t: float) -> Angles:
        share = smooth(t / seconds)
        return Angles(*(a + share * (b - a) for a, b in zip(now, goal)))
    return checked(leg, way, seconds)


def height(leg: str, now: Angles, up: float = 0.0, seconds: float = 3.0) -> list[Moment]:
    """Stand. The foot goes in a straight line to where it is with all joints at zero, and the body `up` m higher."""
    shape = Leg(leg)
    first, zero = shape.forward(now), shape.forward(Angles(0.0, 0.0, 0.0))
    goal = zero._replace(z=zero.z - up)

    def way(t: float) -> Angles:
        share = smooth(t / seconds)
        return _bent(shape, Point(*(a + share * (b - a) for a, b in zip(first, goal))))
    return checked(leg, way, seconds)


def squat(leg: str, now: Angles, depth: float, period: float = 4.0, times: int = 3) -> list[Moment]:
    """The body goes down by `depth` m and up again, so often. The foot stays where it is."""
    shape = Leg(leg)
    first = shape.forward(now)

    def way(t: float) -> Angles:
        return _bent(shape, first._replace(z=first.z + depth * (1.0 - math.cos(math.tau * t / period)) / 2.0))
    return checked(leg, way, period * times)


def _swell(t: float, period: float, turns: float) -> float:
    """A round motion grows during its first turn and shrinks during its last, so that it begins and ends at rest."""
    return smooth(t / period) * smooth(turns - t / period)


def circle(leg: str, now: Angles, radius: float, period: float = 4.0, turns: int = 5) -> list[Moment]:
    """The foot draws circles around its present place, seen from the side."""
    shape = Leg(leg)
    middle = shape.forward(now)

    def way(t: float) -> Angles:
        r, at = radius * _swell(t, period, turns), math.tau * t / period
        return _bent(shape, middle._replace(x=middle.x + r * math.sin(at), z=middle.z + r * math.cos(at)))
    return checked(leg, way, period * turns)


def sine(leg: str, now: Angles, kind: str, swing: float, period: float = 4.0, turns: int = 5) -> list[Moment]:
    """One joint swings by `swing` rad to both sides of where it is. The other two stand still."""
    def way(t: float) -> Angles:
        away = swing * _swell(t, period, turns) * math.sin(math.tau * t / period)
        return now._replace(**{kind: getattr(now, kind) + away})
    return checked(leg, way, period * turns)
