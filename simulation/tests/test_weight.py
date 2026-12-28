# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The page about loads and weight: its tables, its rule for the balance, and whether its walks are still this robot's."""

import json
import re

import numpy as np
import pytest

from simulation import weight
from simulation.poses import load_model, whole_reserve
from simulation.weight import BUDGET, CHOSEN, FEET, FRONT_X4, HIND_X6, LIGHTER, STOP, WARN, WINDOW, WINDOW_X4, Robot, balanced, walks


def test_the_tables_are_up_to_date():
    assert weight.write(check=True) == [], "run: python -m simulation.weight"


def test_the_page_shows_every_table_and_every_picture():
    text = weight.PAGE.read_text(encoding="utf-8")
    there = {match[2] for page in weight.PAGES for match in weight.MARK.finditer(page.read_text(encoding="utf-8"))}
    assert there == set(weight.TABLES)
    assert set(re.findall(r"\(loads_and_weight/(\w+)\.png\)", text)) == set(weight.PICTURES)


def test_the_text_says_what_the_tables_say():
    """The numbers that somebody wrote into a sentence."""
    text = " ".join(weight.PAGE.read_text(encoding="utf-8").replace("**", "").split())
    budget, chosen, small = (walks(balanced(name)) for name in (BUDGET, CHOSEN, CHOSEN + FRONT_X4))
    below = [weight.three(robot.degrees())[1] for robot in (budget, chosen, small)]
    in_a_heavy_body = [walks(balanced(name + weight.IN_A_HEAVY_BODY + FRONT_X4)).must_hold("X4") for name in (CHOSEN, LIGHTER)]
    parts = weight.weights().values()
    known, guessed, wanted = (sum(row[key] for row in parts) for key in ("known", "estimated", "aim"))
    planned, full = (sum(weight.filled(fill).values()) for fill in ("planned", "full"))
    spot = weight.aim("battery_with_holder")["at"][0]
    lighter, heavier = (weight.center(weight.events.robot(weight.filled("full"), name)[0]) - weight.balance("full")[1]
                        for name in (BUDGET + FRONT_X4, BUDGET + HIND_X6))
    for words in (
            f"it weighs {budget.kg:.1f} kg, and in 19 of 20 walks its warmest motor stays below {below[0]}",
            f"it weighs {chosen.kg:.1f} kg, and that is too much: {below[1]}, in the worst walk {weight.three(chosen.degrees())[2]}",
            f"Heavier than the {weight.MADE_FOR} kg that the hind leg was checked for",
            f"It takes away ${-weight.dollars(CHOSEN, FRONT_X4)} and {chosen.kg - small.kg:.1f} kg",
            f"19 of 20 walks stay below {below[2]}. Lighter electric parts do about the same for ${weight.LIGHTER_COSTS}",
            f"The {weight.three(small.degrees())[2]} belong to a single walk",
            f"With those of today an X4 would have to hold {in_a_heavy_body[0]:.1f} N·m, more than the {weight.MAKER['X4']} that its "
            f"maker promises at 10 rpm. With the two lighter ones it is {in_a_heavy_body[1]:.1f}, just at the limit",
            f"{planned:.2f} kg of them are planned, {full:.2f} kg is the most",
            f"the center of mass lies {WINDOW[0]} to {WINDOW[1]} mm ahead of the middle between front and hind hips",
            f"With an X4 at the front knees it is {WINDOW_X4[0]} to {WINDOW_X4[1]} mm",
            f"{WINDOW[0]} to {WINDOW[1]} mm are {50 + 100 * WINDOW[0] / FEET:.1f} to {50 + 100 * WINDOW[1] / FEET:.1f} % of the weight",
            f"100 mm of battery move the center of mass by {100 * weight.balance('full')[2]:.0f} mm",
            f"{-spot:.0f} mm behind the middle. There the battery stands",
            f"it belongs {weight.battery_for('empty', WINDOW[0]) - spot:.0f} mm further forward",
            f"put it {-lighter:.0f} mm further back, two X6 at the hind knees {-heavier:.0f} mm",
            f"Of the {known + guessed + wanted:.1f} kg without anything for expression {known:.1f} kg are drawn or known from makers, "
            f"{guessed:.1f} kg are estimated, and {wanted:.1f} kg are aims",
            f"have to hold {walks(balanced(CHOSEN + HIND_X6)).must_hold('X6'):.1f} N·m on the rig themselves, "
            f"or {walks(balanced(LIGHTER + HIND_X6)).must_hold('X6'):.1f} with the lighter electric parts"):
        assert words in text, words
    steps = (weight.ROOT / "docs/steps.md").read_text(encoding="utf-8")
    most = min(weight.heaviest(motors, 8.0) for motors in ("", FRONT_X4))
    assert f"If an X4 holds 8 N·m on the motor rig, {most:.1f} kg at most" in steps


@pytest.mark.parametrize("fill", ["planned", "full"])
def test_the_walks_are_those_of_this_robot(fill):
    """A few grams more change nothing. After a real change it has to walk again: the page says how."""
    robot = walks(balanced(BUDGET), fill)
    kg, mm, _ = weight.balance(fill)
    assert robot.kg == pytest.approx(kg, abs=0.25), "the robot has another weight than the one that walked"
    assert WINDOW[0] - 0.5 <= mm <= WINDOW[1] + 0.5, "put the battery elsewhere (simulation/trunk_aims.yaml)"


@pytest.mark.parametrize("fill", ["planned", "full"])
def test_inside_the_rule_the_robot_walks_well(fill):
    robots = [robot for robot in weight.places(fill) if WINDOW[0] <= robot.mm <= WINDOW[1]]
    assert {min(r.mm for r in robots), max(r.mm for r in robots)} == set(WINDOW), "walk at both ends of the rule"
    for robot in robots:
        assert robot.fell == 0 and robot.passed >= 0.92 * len(robot.own), robot.mm
        assert np.quantile(robot.degrees(), weight.OFTEN) < WARN and robot.degrees().max() < STOP, robot.mm


def test_two_scales_find_the_center_of_mass():
    kg, mm = 18.0, 26.0
    front = kg * (0.5 + mm / weight.FEET)
    assert weight.ahead(front, kg - front) == pytest.approx(mm)


def test_heat():
    """A motor that gives in the leg what it holds on the rig, less what the leg's cooling costs, gets RISE warmer."""
    share = weight.results()["in_the_leg"]["hind knee"]["X4"]
    assert weight.warm(8.0 * share, "hind knee", "X4") == pytest.approx(weight.ROOM + weight.RISE)
    robot = Robot("new", 18.5, 26.0, 40, 0, np.zeros(40), np.linspace([0.5, 0.2, 0.2, 0.2], [0.9, 0.2, 0.2, 0.2], 40), np.ones(40))
    degrees = robot.degrees(holds=robot.must_hold("X4") / weight.MAKER["X4"])
    assert np.quantile(degrees, weight.OFTEN) == pytest.approx(WARN) and np.mean(degrees < WARN) == weight.OFTEN
    assert robot.degrees(rod=1.1).max() > robot.degrees().max() > robot.degrees(only="X6").max()


def test_the_larger_motor_counts_where_it_sits():
    x4, x6 = walks(balanced(CHOSEN)), walks(balanced(CHOSEN + HIND_X6))
    assert [[weight.drive_at(joint, name) for joint in weight.JOINTS] for name in (CHOSEN, CHOSEN + HIND_X6, CHOSEN + FRONT_X4)] \
        == [["X4", "X4", "X4", "X6"], ["X6", "X4", "X4", "X6"], ["X4"] * 4]
    assert x6.kg - x4.kg == pytest.approx(1.0, abs=0.05) and x6.degrees().mean() < x4.degrees().mean()
    assert weight.dollars(CHOSEN, HIND_X6) == -weight.dollars(CHOSEN, FRONT_X4) > 300
    assert weight.dollars(LIGHTER, "") == weight.LIGHTER_COSTS and weight.dollars(CHOSEN, "") == 0


def test_a_star_marks_what_the_leg_is_not_made_for():
    leg = (weight.ROOT / "cad/leg/strength.py").read_text(encoding="utf-8")
    assert float(re.search(r"^HEAVIEST = ([\d.]+)", leg, re.M)[1]) == weight.MADE_FOR
    for line in weight.choice_table().splitlines()[2:]:
        assert ("\\*" in line) == (float(re.search(r"([\d.]+) kg", line)[1]) > weight.MADE_FOR + 0.05), line


def test_the_page_says_what_gives_way_in_a_heavier_leg():
    pytest.importorskip("cadquery")
    from cad.leg import strength

    def missing(kg: float) -> dict:
        """Percent by which each place misses the factor that it needs, without what a hind knee with an X6 does not have."""
        return {row.place.part: 100 * (1 - (most / kg) ** strength.GROWS[case]) for most, row, case in strength.too_heavy()
                if most < kg and row.place.part not in ("Hub of an X4", strength.THIGH)}

    assert missing(walks(balanced(CHOSEN)).kg) == {}
    found = missing(walks(balanced(CHOSEN + HIND_X6)).kg)
    assert set(found) == {"Pitch drive", "M3 screws of the yoke", "TR-L-305, 302 upper link with an X6"}
    assert (round(min(found.values())), round(max(found.values()))) == (1, 3)
    assert "the bearing inside the pitch motor, the screws of the yoke and the upper link miss theirs by 1 to 3 %" in " ".join(
        weight.PAGE.read_text(encoding="utf-8").split())


def test_the_cooling_is_that_of_the_leg_and_the_rig():
    pytest.importorskip("cadquery")
    assert weight.results()["in_the_leg"] == weight._in_the_leg()


def test_new_walks_are_taken_over(tmp_path, monkeypatch):
    """Two sets of walks of one robot, as causes.py writes them, three walks over bumps, two over bars as stumbles.py writes
    them, and of each kind one that has not finished."""
    walk = {"variant": "new", "mass": "full", "model": "abc", "kg": 18.5, "ahead_mm": 26.0, "drawn_mm": 25.0, "passed": True,
            "survived": True, "alternation": 0.9, "load": [0.1] * 11 + [0.8], "panel": "follow"}
    monkeypatch.setattr(weight, "PANEL", 2)
    monkeypatch.setattr(weight, "DISTURBED", 3)
    monkeypatch.setattr(weight, "STUMBLES", 2)
    bar = {"bars_mm": 30, "gear": 8600, "fell_s": None, "foot_n": [500.0] * 4, "gear_nm": [20.0] * 12}
    for name, seeds, more in (("one", (3042, 3043), {}), ("other", (5000, 5001), {"load": [0.1] * 11 + [0.9], "passed": False}),
                              ("begun", (3042,), {"mass": "planned"}),
                              ("rough", (71000, 71001, 71002), {"panel": "bumps-10mm", "load": [1.0] * 12}),
                              ("rough, begun", (71000, 71001), {"panel": "bumps-20mm"}),
                              ("bars", (0, 1), bar), ("bars, begun", (0,), bar | {"variant": "new, printed soles"})):
        (tmp_path / f"{name}.jsonl").write_text("\n".join(json.dumps(walk | more | {"seed": seed}) for seed in seeds))
    monkeypatch.setattr(weight, "RESULTS", tmp_path / "results.json")
    monkeypatch.setattr(weight, "FOLDER", tmp_path)
    monkeypatch.setattr(weight, "_in_the_leg", dict)
    monkeypatch.setattr(weight, "_events", lambda *robot: {"name": "new", "fill": "full"})
    weight.collect([tmp_path])
    found = json.loads((tmp_path / "results.json").read_text())
    assert [(row["first"], row.get("under")) for row in found["walks"]] == [(3042, None), (5000, None), (71000, "bumps-10mm")]
    assert [(row["name"], row["walks"], row["hits"]["hind knee"]) for row in found["stumbles"]] == [("new", 2, [20, 20])]
    assert found["model"] == "abc"
    monkeypatch.setattr(weight, "results", lambda: found)
    both, first = weight.walks.__wrapped__("new"), weight.walks.__wrapped__("new", first=3042)
    assert (both.passed, len(both.own), both.load[:, 0].tolist()) == (2, 4, [0.8, 0.8, 0.9, 0.9])
    assert (first.passed, first.load.max(), first.rhythm.tolist(), first.own.tolist()) == (2, 0.8, [0.9, 0.9], [25.0, 25.0])
    assert weight.walks.__wrapped__("new", "planned") is None
    rough = weight.walks.__wrapped__("new", under="bumps-10mm")
    assert (rough.passed, len(rough.own), rough.load.min()) == (3, 3, 1.0)


def test_the_groups_of_the_budget_are_the_whole_robot():
    assert sum(row["kg"] for row in weight.weights().values()) == pytest.approx(load_model().body_mass.sum(), abs=0.01)
    assert sum(weight.filled("full").values()) == pytest.approx(sum(whole_reserve().values()))
