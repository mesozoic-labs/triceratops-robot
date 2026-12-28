# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""robot/bodies.yaml: do its numbers add up, and does it still belong to the designs?"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from robot.definition import load
from robot.generators.mujoco_model import places
from simulation import bodies as B
from simulation import december

DATA = yaml.safe_load(B.FILE.read_text(encoding="utf-8"))
TREE = DATA["bodies"]
EXPRESSION = yaml.safe_load(B.EXPRESSION.read_text(encoding="utf-8"))


def matrix(i: list[float]) -> np.ndarray:
    return np.array([[i[0], i[3], i[4]], [i[3], i[1], i[5]], [i[4], i[5], i[2]]])


def whole(tree: dict) -> tuple[float, np.ndarray]:
    """Mass and center of all bodies together, from the origin of the chassis."""
    start = B.starts(tree)
    kg = sum(b["mass"] for b in tree.values())
    return kg, sum(b["mass"] * (start[n] + b["center"]) for n, b in tree.items()) / kg


def test_nothing_has_moved_on():
    old = B.moved_on()
    assert not old, f"{', '.join(old)} changed. Run: python -m simulation.bodies && python robot/generate.py"


def test_every_program_that_has_a_say_is_watched():
    """The test above follows the import lines. Here Python itself says what it loads to weigh the robot."""
    pytest.importorskip("cadquery")
    code = """import sys, cad.common.clearance, cad.leg.assembly, cad.leg.masses, simulation.bodies
import simulation.december, simulation.leg_parts
for module in list(sys.modules.values()):
    print(getattr(module, "__file__", None) or "")"""
    out = subprocess.run([sys.executable, "-c", code], cwd=B.ROOT, capture_output=True, text=True, check=True).stdout
    files = [Path(line).relative_to(B.ROOT) for line in out.splitlines() if Path(line).is_relative_to(B.ROOT)]
    ours = {f.as_posix() for f in files if "site-packages" not in f.parts and f.name != "__init__.py"}
    assert "cad/leg/masses.py" in ours and ours - {"robot/definition.py"} <= set(B.programs())


@pytest.mark.parametrize("name", TREE)
def test_a_body_is_the_sum_of_its_parts(name):
    body = TREE[name]
    if not body["parts"]:
        assert body["mass"] == 0 and name.startswith("reserve_")
        return
    kg, at, inertia = 0.0, np.zeros(3), np.zeros((3, 3))
    for p in body["parts"]:
        kg, at = kg + p["kg"], at + p["kg"] * np.array(p["at"])
    at /= kg
    for p in body["parts"]:                                 # parallel axes, written out
        x, y, z = np.array(p["at"]) - at
        inertia += matrix(p["inertia"]) + p["kg"] * np.array(
            [[y * y + z * z, -x * y, -x * z], [-x * y, x * x + z * z, -y * z], [-x * z, -y * z, x * x + y * y]])
    assert abs(kg - body["mass"]) < 1e-6 and np.allclose(at, body["center"], atol=1e-7)
    assert np.allclose(inertia, matrix(body["inertia"]), atol=1e-6 * np.trace(inertia))


def test_every_part_is_possible_and_says_where_it_comes_from():
    for name, body in TREE.items():
        for p in body["parts"]:
            assert p["from"] in B.SOURCES and p["budget"] in B.BUDGET, p["name"]
            assert p["kg"] > 0, p["name"]
            a, b, c = np.linalg.eigvalsh(matrix(p["inertia"]))
            assert a >= -1e-12 and a + b >= c * (1 - 1e-4), f"no solid can have the inertia of {p['name']}"
            assert np.linalg.norm(p["at"]) < 0.4, f"{p['name']} is far away from {name}"


def test_the_budget_adds_up():
    b, kg = DATA["budget"], sum(body["mass"] for body in TREE.values())
    parts = [p for body in TREE.values() for p in body["parts"]]
    for kind in B.BUDGET:
        assert sum(p["kg"] for p in parts if p["budget"] == kind) == pytest.approx(b[kind], abs=2e-3)
    assert sum(b[kind] for kind in B.BUDGET) == pytest.approx(kg, abs=2e-3)
    empty, center = whole(TREE)
    assert empty == pytest.approx(b["empty"]["kg"], abs=2e-3) and np.allclose(center, b["empty"]["center"], atol=2e-4)
    assert sum(b["estimated_split"].values()) == pytest.approx(b["estimated"], abs=2e-3)
    split = b["allowance_split"]
    if B.AIMS.exists():                                     # the trunk is an aim, so there is no allowance on top
        assert not split and not b["allowance"] and b["aim"]
        return
    left = split["frame"] + split["shells"] + split["wiring"] + split["small_parts"]
    assert left == pytest.approx(b["allowance"], abs=1e-3) and split["low"] < left < split["high"]
    assert left + split["used_up_by_the_legs"] == pytest.approx(split["december"], abs=1e-3)


def test_the_trunk_can_be_an_aim(tmp_path, monkeypatch):
    """The groups of trunk_aims.yaml take the place of December's trunk and of the allowance, and say what they are."""
    rows = [{"name": "chassis", "kg": 0.8, "at": [10, 0, -40], "size": [398, 160, 80], "note": "a closed box"},
            {"name": "battery", "kg": 1.09, "at": [69, 0, -59], "size": [138, 94, 44], "note": "two packs, holder"}]
    file = tmp_path / B.AIMS.name
    file.write_text(yaml.safe_dump(rows), encoding="utf-8")
    monkeypatch.setattr(B, "AIMS", file)
    tree = B.empty_tree()
    for name, at in places(load(), EXPRESSION, tree).items():
        tree[name]["at"] = at
    assert B.trunk_head_tail(tree, EXPRESSION["room"]) == {}
    parts = {p["name"]: p for p in tree["torso"]["parts"]}
    assert set(parts) == {*B.KEPT, "chassis", "battery"}
    assert parts["battery"]["budget"] == parts["battery"]["from"] == "aim" and parts["battery"]["kg"] == 1.09
    assert parts["battery"]["at"] == pytest.approx([0.069, 0, -0.059])
    assert np.diag(parts["battery"]["inertia"]) == pytest.approx(                   # a box, by the book
        [1.09 / 12 * (a * a + b * b) for a, b in ((0.094, 0.044), (0.138, 0.044), (0.138, 0.094))])
    assert f"simulation/{file.name}" in B.moved_on()        # robot/bodies.yaml does not hold these aims


def test_planned_parts_and_reserve_agree_with_expression_yaml():
    most = {name: p["most"] for name, p in EXPRESSION["mass"]["places"].items()}
    assert DATA["budget"]["reserve"] == pytest.approx(EXPRESSION["mass"]["most"]) == sum(most.values())
    used = dict.fromkeys(most, 0.0)
    for p in DATA["planned"]:
        used[p["place"]] += p["kg"]
    assert sum(used.values()) == pytest.approx(DATA["budget"]["planned"], abs=1e-3)
    assert all(used[name] <= most[name] + 1e-9 for name in most), used


def test_every_part_of_the_head_counts_once():
    """The bodies of the head carry December's parts and the ridges of the brows, `planned` what is new. Together it is
    what expression.yaml says of the head: the training model's own head, and every part that goes beyond it."""
    parts = [p for p in EXPRESSION["parts"].values() if p["place"] == "head" and p["status"] != "option"]
    new = sum(p["kg"] - p["in_model"] for p in parts)
    planned = sum(p["kg"] for p in DATA["planned"] if p["place"] == "head")
    carried = sum(b["mass"] for name, b in TREE.items() if name.startswith(("head", "jaw", "left_", "right_")))
    before = sum(b["mass"] for name, b in yaml.safe_load(december.DATA.read_text(encoding="utf-8"))["bodies"].items()
                 if name.startswith(("head", "jaw", "left_", "right_")))
    assert before == pytest.approx(EXPRESSION["mass"]["model_head"], abs=1e-3)
    assert carried + planned == pytest.approx(before + new, abs=1e-3)


def test_weighing_the_same_drawing_again_gives_the_same_file():
    """The CAD adds up its volumes with another rounding error each time. That dust must not reach the file."""
    rng = np.random.default_rng(1)
    for body in TREE.values():
        for p in body["parts"]:
            for _ in range(5):
                again = matrix(p["inertia"]) + 1e-9 * max(p["inertia"]) * rng.uniform(-1, 1, (3, 3))
                assert B.packed((again + again.T) / 2, 6) == p["inertia"], p["name"]


def test_right_is_the_mirror_of_left():
    for name, body in TREE.items():
        if name.startswith(("fl_", "rl_", "left_")):
            other = TREE[name.replace("fl_", "fr_").replace("rl_", "rr_").replace("left_", "right_")]
            assert body["mass"] == pytest.approx(other["mass"], abs=1e-9)
            assert np.allclose(body["center"], np.array(other["center"]) * [1, -1, 1], atol=1e-9)
            assert np.allclose(body["inertia"], np.array(other["inertia"]) * [1, 1, 1, -1, 1, -1], atol=1e-12)


def test_bodies_start_at_their_joints():
    for name, at in places(load(), EXPRESSION, TREE).items():
        assert np.allclose(TREE[name]["at"], at, atol=1e-9), name


def test_a_reader_without_this_repository_gets_the_same():
    """PyYAML alone is enough, and no two parts of a body share a name."""
    assert DATA["schema"] == "triceratops.bodies/v1" and DATA["measured"] is False
    for body in TREE.values():
        names = [p["name"] for p in body["parts"]]
        assert len(set(names)) == len(names)
