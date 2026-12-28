# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Every motion begins where the leg is, ends at rest, and never leaves the joints' limits."""

import math

import pytest
from trike_bench.kinematics import Angles, Leg, inside

from trike_motion import motions

ZERO = Angles(0.0, 0.0, 0.0)
LIMP = Angles(*(math.radians(v) for v in (-13.6, 30.0, -40.0)))     # about how a leg hangs in the air without power
ALL = {
    "to": lambda leg, now: motions.to(leg, now, Angles(0.05, 0.1, -0.1)),
    "stand": lambda leg, now: motions.height(leg, now),
    "sit": lambda leg, now: motions.height(leg, now, -0.05),
    "squat": lambda leg, now: motions.squat(leg, now, 0.05),
    "circle": lambda leg, now: motions.circle(leg, now, 0.025),
    "sine": lambda leg, now: motions.sine(leg, now, "pitch", math.radians(8)),
}


@pytest.mark.parametrize("leg", ["fl", "fr", "rl", "rr"])
@pytest.mark.parametrize("name", ALL)
def test_begins_here_and_ends_at_rest(name, leg):
    now = Angles(0.02, 0.05, 0.1)
    moments = ALL[name](leg, now)
    assert moments[0].angles == pytest.approx(now, abs=1e-9)
    for end in (moments[0], moments[-1]):
        assert end.speeds == pytest.approx((0, 0, 0), abs=2e-3)
    for before, after in zip(moments, moments[1:]):
        assert 0.0 < after.time - before.time <= motions.STEP + 1e-9
        for kind, angle in zip(Angles._fields, after.angles):
            assert inside(f"{leg}_{kind}", angle)
        # the speeds belong to the angles
        for a, b, u, v in zip(before.angles, after.angles, before.speeds, after.speeds):
            assert b - a == pytest.approx((u + v) / 2 * (after.time - before.time), abs=2e-4)


def test_the_body_gets_as_high_as_asked():
    leg = Leg("rl")
    for up in (0.02, -0.05):
        foot = leg.forward(motions.height("rl", LIMP, up)[-1].angles)
        zero = leg.forward(ZERO)
        assert (foot.x, foot.y, foot.z + up) == pytest.approx(zero, abs=1e-9)


def test_the_foot_stays_on_its_spot():
    leg = Leg("rl")
    feet = [leg.forward(m.angles) for m in motions.squat("rl", ZERO, 0.05)]
    for foot in feet:
        assert (foot.x, foot.y) == pytest.approx(feet[0][:2], abs=1e-9)
    assert max(f.z for f in feet) - feet[0].z == pytest.approx(0.05, abs=1e-3)


def test_the_circle_is_round():
    leg = Leg("rl")
    middle = leg.forward(ZERO)
    moments = motions.circle("rl", ZERO, 0.02, 4.0, 3)
    far = [math.hypot(f.x - middle.x, f.z - middle.z) for f in (leg.forward(m.angles) for m in moments)]
    assert max(far) == pytest.approx(0.02, abs=1e-6)
    assert all(f == pytest.approx(0.02, abs=1e-6) for m, f in zip(moments, far) if 4.0 <= m.time <= 8.0)


def test_a_limp_leg_may_begin_outside_of_its_limits():
    for angles in (LIMP, LIMP._replace(pitch=math.radians(60)), LIMP._replace(roll=math.radians(-20))):
        assert motions.to("rl", angles, ZERO)[-1].angles == pytest.approx(ZERO, abs=1e-9)


def test_refuses_what_the_leg_cannot_do():
    with pytest.raises(motions.NotPossible, match="flexion"):
        motions.to("rl", ZERO, Angles(0.0, 0.0, math.radians(80)))
    with pytest.raises(motions.NotPossible, match="rpm"):
        motions.sine("rl", ZERO, "pitch", math.radians(15), period=0.5)
    with pytest.raises(motions.NotPossible):
        motions.height("rl", ZERO, 0.2)
    with pytest.raises(motions.NotPossible):
        motions.squat("rl", ZERO, 0.2)


@pytest.mark.parametrize("seconds", [0.0, -3.0, math.nan, math.inf, 1e9])
def test_refuses_times_that_are_none(seconds):
    for plan in (lambda: motions.height("rl", ZERO, 0.01, seconds), lambda: motions.squat("rl", ZERO, 0.02, seconds),
                 lambda: motions.circle("rl", ZERO, 0.02, seconds),
                 lambda: motions.sine("rl", ZERO, "roll", 0.1, seconds)):
        with pytest.raises(motions.NotPossible, match="cannot take"):
            plan()
