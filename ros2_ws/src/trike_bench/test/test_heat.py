# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What a motor holds for good, out of a run of 45 to 90 minutes. The motor here is a calculation with four warm masses,
and so its answer is known."""

import math

import numpy as np
import pytest

from trike_bench.heat import COPPER, RISE, Keeper, Witness, burned, cannot_be, for_good, rms
from trike_bench.robot import DRIVES, TEMPERATURE

ROOM = 22.0


def warm_up(good, tau, minutes, first=10.0, torque=None, sensor=0.0, rate=1.0, begin=0.0, step=2.0):
    """Winding, housing, plate and lever arm. `good` is the torque with which the winding ends RISE above the room.
    tau: minutes that the plate needs. torque: held all the time. Without it the thermostat decides. begin: K that the
    motor is warmer than the room at the start. Returns minutes, motor, room and torque, as the programs record them."""
    winding, inside, housing, to_plate = 40.0, 1.5, 150.0, 0.25           # J/K, K/W
    plate_air, housing_air, arm, to_arm, arm_air = 0.45, 0.2, 900.0, 3.0, 0.2
    plate = tau * 60.0 * (plate_air + housing_air) - housing
    outside = housing_air + 1.0 / (to_plate + 1.0 / plate_air) + 1.0 / (to_arm + 1.0 / arm_air)
    watts = RISE / (inside + 1.0 / outside)
    per_torque = watts / good ** 2 / (1.0 + COPPER * (ROOM + RISE - 25.0))
    w, h, p, a = (ROOM + begin * share for share in (1.0, 0.8, 0.75, 0.6))
    keeper, now, rows = Keeper(first), torque or first, []
    for i in range(round(minutes * 60.0 / step)):
        t = i * step / 60.0
        room = ROOM + rate * t / 60.0
        told = math.floor(w + sensor + 0.5)
        now = torque or keeper(t, told)
        rows.append((t, told, room, now))
        heat = per_torque * now ** 2 * (1.0 + COPPER * (w - 25.0))
        q, r, x = (w - h) / inside, (h - p) / to_plate, (h - a) / to_arm
        w += step * (heat - q) / winding
        h += step * (q - r - x - housing_air * (h - room)) / housing
        p += step * (r - plate_air * (p - room)) / plate
        a += step * (x - arm_air * (a - room)) / arm
    return np.array(rows).T


@pytest.mark.parametrize("good, tau", [(7.4, 10.0), (8.6, 20.0), (6.9, 40.0), (9.6, 30.0)])
def test_the_answer_lies_inside_its_error(good, tau):
    for minutes in (30.0, 45.0, 90.0):
        for sensor in (-1.0, 0.0, 1.0):
            answer = for_good(*warm_up(good, tau, minutes, sensor=sensor))
            assert answer.low < good < answer.high, (minutes, sensor, answer)
            if minutes == 90.0:
                assert answer.torque == pytest.approx(good, rel=0.03)
                assert answer.high - answer.low < 0.15 * good


def test_the_thermostat_keeps_the_motor_where_it_should_be():
    t, motor, _, torque = warm_up(8.0, 25.0, 90.0)
    late = t > 40.0
    assert 77.0 <= motor[late].min() and motor[late].max() <= 80.0       # the board warns at 75 °C and stops at 85
    assert torque.max() == 10.0
    assert np.abs(np.diff(torque)).max() < 0.5      # no blow against the lever arm


@pytest.mark.parametrize("good, tau, first", [(6.6, 9.0, 10.0), (8.6, 9.0, 15.0), (8.6, 25.0, 20.0)])
def test_a_weak_motor_does_not_get_too_hot(good, tau, first):
    """The board stops a motor at 85 °C, and nobody gets an answer. The motor has three times the heat that it can take,
    and is still warm from the position before."""
    t, motor, room, torque = warm_up(good, tau, 60.0, first=first, begin=22.0)
    assert motor.max() <= 81.0
    answer = for_good(t, motor, room, torque)
    assert answer.low < good < answer.high


def test_a_motor_that_is_warm_already():
    """The second position of `hold` begins with a motor of 45 °C."""
    answer = for_good(*warm_up(8.2, 25.0, 60.0, begin=23.0))
    assert answer.low < 8.2 < answer.high


def test_a_torque_that_stays_the_same():
    """`warm` on the leg: the torque is what the joint needs. That works, too, but it takes longer."""
    answer = for_good(*warm_up(8.4, 20.0, 90.0, torque=6.5))
    assert answer.low < 8.4 < answer.high


def test_too_little_to_say_anything():
    cold = for_good(*warm_up(9.0, 20.0, 60.0, torque=2.0))
    assert not cold.settled and "too little" in cold.why
    short = for_good(*warm_up(9.0, 40.0, 12.0))
    assert not short.settled and short.why
    assert math.isnan(for_good([], [], [], []).torque)
    assert math.isnan(for_good([0.0, 1.0], [20.0, 21.0], [20.0, 20.0], [0.0, 0.0]).torque)


def test_a_witness_for_the_motors_own_thermometer():
    """Thermistors on the metal around the winding show when the motor's own thermometer is wrong."""
    def winding(t):
        return ROOM + 56.0 * (1.0 - math.exp(-t / 3.0))

    def housing(t):
        return ROOM + 35.0 * (1.0 - math.exp(-t / 15.0))

    def noticed(motor, around=housing):
        watch = Witness("housing", "plate")
        return next((t for t in np.arange(0.0, 60.0, 1.0 / 30.0) if watch(t, motor(t), around(t), 0.5 * (ROOM + around(t)))),
                    math.inf)

    assert noticed(winding) == noticed(lambda t: winding(t) - 8.0) == math.inf          # healthy, or a little wrong
    assert noticed(winding, lambda t: math.nan) == math.inf                             # nobody can tell
    assert housing(noticed(lambda t: 25.0)) < ROOM + 5.2                                # it stands still
    assert housing(noticed(lambda t: 40.0)) < ROOM + 5.2                                # too high, and stands still
    assert winding(noticed(lambda t: ROOM + 0.3 * (winding(t) - ROOM))) < TEMPERATURE["limit"]      # it tells a third
    # It stands at the target, because it was that hot already when the program began: no fault
    assert noticed(lambda t: 77.6 + min(t, 1.0)) == math.inf
    assert housing(noticed(lambda t: 78.0)) < ROOM + 5.2                                # but this one stands still
    # One wrong number for some seconds is no fault either
    assert noticed(lambda t: 0.0 if 9.0 < t < 9.5 else winding(t)) == math.inf


def test_the_witness_says_who_is_wrong():
    """Two thermistors against the motor: it is the motor. One alone may itself be the odd one."""
    before = Witness("housing", "plate").before
    assert before(21.0, 22.0, 23.0) == ""
    assert "speak against it. Do not let this motor press again" in before(14.0, 22.0, 23.0)
    assert "Look first at the thermistor on its plate" in before(21.0, 22.0, 45.0)
    # The only thermistor of a motor on the leg cannot be sure
    assert "Look first at the thermistor on its plate" in Witness("plate").before(14.0, 23.0)
    watch = Witness("housing", "plate")
    said = [watch(t, 25.0, 25.0 + t, 25.0 + 0.5 * t) for t in range(8)]
    assert not any(said[:6]) and "In 6 minutes it has not moved" in said[6] and "speak against it" in said[6]


@pytest.mark.parametrize("model", ["X4", "X6"])
def test_amperes_that_somebody_has_read_at_the_supply(model):
    """They have to fit the heat of the windings. A motor that counts peak amperes tells 1.41 times as many for the same
    heat, and that is no fault."""
    maker = DRIVES[model]["torque_per_phase_arms"]
    for per_amp in (0.9 * maker, maker, 1.1 * maker):
        assert rms(model, per_amp) == 1.0 and rms(model, per_amp * math.sqrt(0.5)) == pytest.approx(math.sqrt(0.5))
    copper = burned(model, 4.0, 25.0)
    assert copper == pytest.approx(1.5 * DRIVES[model]["line_resistance"] * 16.0)
    assert burned(model, 4.0, 80.0) == pytest.approx(1.216 * copper, rel=1e-3)
    for watts in (0.6 * copper, copper, 1.5 * copper + 10.0):
        assert not cannot_be(watts, model, 4.0, 25.0)
    for watts in (0.4 * copper, 10.0 * copper, -3.0):
        assert "the windings alone turned" in cannot_be(watts, model, 4.0, 25.0)
