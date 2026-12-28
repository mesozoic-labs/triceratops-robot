# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What the legs bear without walking, against what the leg is made for (cad/leg/README.md, "Strength")."""

import pytest

from simulation import events
from simulation.poses import GESTURES, JOINTS, LEGS, planned, whole_reserve

HARD_STOP = 150                                     # N·m at a knee that the leg takes metal on metal
STUMBLE = 1003                                      # N on a foot
FOREVER = {"paw": 1.25}                             # load of the hardest drive in a pose that gets too warm for ever
HEAVY = "new, trunk with today's electric parts, center of mass 26 mm ahead"


@pytest.mark.parametrize("kg, name", [(planned, "new"), (whole_reserve, HEAVY), (whole_reserve, HEAVY + ", X4 at the front elbows")],
                         ids=["planned", "everything", "everything, X4 in front"])
def test_nothing_but_a_walk_is_hard(kg, name):
    found = events.measure(kg(), name)                                          # stops by itself if the robot falls
    assert set(GESTURES) <= set(found)
    powered = {event: row for event, row in found.items() if not event.startswith("power fails")}
    assert all(0.1 < row["load"][0] < FOREVER.get(event, 1) for event, row in powered.items()), "no drive gets too hot"
    assert all(row["drive"][0] < 25 for row in powered.values()), "and none comes near its limit"
    assert max(row["stop"][0] for row in found.values()) < HARD_STOP
    assert max(row["foot"][0] for row in found.values()) < STUMBLE
    assert found["power fails"]["load"][0] == 0 and found["power fails"]["stop"][0] > 50


def test_a_robot_has_the_drives_of_its_name():
    (today, lasting), (small, less), (large, more) = (events.robot(planned(), name) for name in (
        "new", "new, X4 at the front elbows", "new, X6 at the hind knees"))
    assert today.body_mass.sum() - small.body_mass.sum() == pytest.approx(1.0, abs=0.1)
    assert large.body_mass.sum() - today.body_mass.sum() == pytest.approx(1.0, abs=0.1)
    knees = [list(JOINTS).index(f"{leg}_flexion") for leg in LEGS]
    assert set(less[knees]) == {min(lasting[knees])} and set(more[knees]) == {max(lasting[knees])}
    others = [i for i in range(12) if i not in knees]
    assert list(less[others]) == list(more[others]) == list(lasting[others])


def test_the_table_has_a_row_for_each_event():
    row = {"load": (0.5, "hind knee"), "drive": (3.0, "hind knee"), "stop": (0.0, "hind knee"), "foot": (50.0, "front")}
    lines = events.table({"play_bow": row}).splitlines()
    assert lines[-1] == "| play bow | 0.50, hind knee | 3 N·m, hind knee | none | 50 N, front |"
