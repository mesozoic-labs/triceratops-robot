# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""trike_bench/kinematics.py against the firmware's own, and against itself."""

import ctypes
import math
import random

import pytest
from world import library

from trike_bench.kinematics import Angles, Leg, Point
from trike_bench.robot import JOINTS, LEGS

Three = ctypes.c_double * 3


def poses(leg, count, seed=1):
    chance = random.Random(seed)
    for _ in range(count):
        yield Angles(*(math.radians(chance.uniform(*JOINTS[f"{leg}_{kind}"]["soft_deg"])) for kind in Angles._fields))


@pytest.mark.parametrize("number, name", list(enumerate(LEGS)))
def test_agrees_with_the_firmware(number, name):
    leg, lib = Leg(name), library()
    lib.leg_inverse.restype = ctypes.c_int
    for angles in poses(name, 1000):
        ankle, back = Three(), Three()
        lib.leg_forward(number, Three(*angles), ankle)
        ours = leg.forward(angles)
        assert ours == pytest.approx(tuple(ankle), abs=1e-6)            # the board counts in single precision
        assert lib.leg_inverse(number, Three(*ours), back) == 1
        assert leg.inverse(ours) == pytest.approx(tuple(back), abs=2e-4)


@pytest.mark.parametrize("name", LEGS)
def test_there_and_back(name):
    leg = Leg(name)
    for angles in poses(name, 2000, seed=2):
        assert leg.inverse(leg.forward(angles)) == pytest.approx(angles, abs=1e-9)


def test_out_of_reach():
    leg = Leg("rl")
    assert leg.inverse(Point(leg.hip[0], leg.hip[1] + leg.offset, leg.hip[2] - 1.0)) is None
    assert leg.inverse(Point(leg.hip[0], leg.hip[1], leg.hip[2])) is None
