"""What the legs bear without walking, against what the leg is made for (cad/leg/README.md, "Strength")."""

import pytest

from simulation import events
from simulation.poses import GESTURES, planned, whole_reserve

HARD_STOP = 150                                     # N·m at a knee that the leg takes metal on metal
STUMBLE = 1003                                      # N on a foot


@pytest.mark.parametrize("kg, more", [(planned, 0.0), (whole_reserve, 1.95)], ids=["planned", "everything and more"])
def test_nothing_but_a_walk_is_hard(kg, more):
    found = events.measure(kg(), more)                                          # stops by itself if the robot falls
    assert set(GESTURES) <= set(found)
    powered = {name: row for name, row in found.items() if not name.startswith("power fails")}
    assert all(0.1 < row["load"][0] < 0.85 for row in powered.values()), "no drive gets too hot"
    assert all(row["drive"][0] < 25 for row in powered.values()), "and none comes near its limit"
    assert max(row["stop"][0] for row in found.values()) < HARD_STOP
    assert max(row["foot"][0] for row in found.values()) < STUMBLE
    assert found["power fails"]["load"][0] == 0 and found["power fails"]["stop"][0] > 50


def test_more_weight_is_more_weight():
    light, heavy = (events.robot(planned(), more).body_mass.sum() for more in (0.0, 2.0))
    assert heavy - light == pytest.approx(2.0)


def test_the_table_has_a_row_for_each_event():
    row = {"load": (0.5, "hind knee"), "drive": (3.0, "hind knee"), "stop": (0.0, "hind knee"), "foot": (50.0, "front")}
    lines = events.table({"play_bow": row}).splitlines()
    assert lines[-1] == "| play bow | 0.50, hind knee | 3 N·m, hind knee | none | 50 N, front |"
