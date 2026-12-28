# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The tools in to_main/ are for work in another repository. Here only what can be said without it: that they are whole,
know each other, and hold nothing that belongs to one computer."""

from __future__ import annotations

import ast
import json
import re
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

HOME = Path(__file__).resolve().parents[1] / "to_main"
FILES = sorted(p for p in HOME.rglob("*") if p.is_file())
NAMES = {p.relative_to(HOME).as_posix(): p for p in FILES}
#: Without what Python and the linters leave behind.
TEXTS = {n: p.read_text(encoding="utf-8") for n, p in NAMES.items() if not re.search(r"(^|/)(\.|__pycache__/)", n)}


@pytest.mark.parametrize("name", TEXTS)
def test_nothing_belongs_to_one_computer(name):
    assert not re.search(r"/(home|root|tmp|Users)/|scratchpad|session_|noreply@", TEXTS[name])


@pytest.mark.parametrize("name", [n for n in TEXTS if n.endswith((".py", ".sh"))])
def test_every_program_can_be_read(name):
    if name.endswith(".py"):
        ast.parse(TEXTS[name], name)
    else:
        assert (HOME / name).stat().st_mode & 0o100, "not executable"
        subprocess.run(["bash", "-n", str(HOME / name)], check=True)


def test_every_program_that_is_named_is_there_and_every_one_is_explained():
    links = {link for link in re.findall(r"\]\(([^)#]+)\)", TEXTS["README.md"]) if "://" not in link}
    for link in links:
        assert (HOME / link).exists(), link
    for name, text in TEXTS.items():
        for named in re.findall(r"\bmeasure/[a-z_]+\.(?:py|sh|c)\b", text):
            assert named in TEXTS, (name, named)
    assert {n for n in TEXTS if "/" not in n or n.startswith("measure/")} == {
        link for link in links if not link.startswith("..") and not link.endswith("/")} | {"README.md"}


def test_the_steps_of_the_command_are_those_that_it_explains():
    text = TEXTS["refresh.sh"]
    steps = re.search(r"^ALL=(.+)$", text, re.M)[1].split(",")
    explained = re.findall(r"^#   ([a-z]+) {2,}\S", text[text.index("# Steps."):], re.M)
    assert steps == explained
    assert set(re.findall(r"does ([a-z]+)", text)) | {"model", "pins", "files", "snapshot"} == set(steps)


def test_the_report_knows_every_block_of_the_pull_request():
    """A name that report.py does not know would leave an empty block in the text."""
    tables = re.search(r"^TABLES = \{(.+?)^\}", TEXTS["measure/report.py"], re.M | re.S)[1]
    known = set(re.findall(r'"([a-z ]+)":', tables))
    text = TEXTS["pull_request.md"]
    begin, end = (re.findall(rf"<!-- {mark} GENERATED: (.+?) -->", text) for mark in ("BEGIN", "END"))
    assert begin == end and len(begin) == len(set(begin)) and set(begin) <= known
    assert text.count("<!-- BY HAND for model none -->") == text.count("<!-- END BY HAND -->") > 0


def test_the_report_says_that_the_robot_does_not_stand(tmp_path, monkeypatch):
    """The main repository wants 37 of 40 trials. Fewer trials are only a trial run of the tools, and say nothing."""
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import report

    def hold(folder: Path, clean: int, trials: int, moved: float) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        limits = {"max_window_displacement_m": 0.0008, "min_eval_episodes": 40, "min_clean_hold_lcb": 0.8}
        result = {"n_clean_seeds": clean, "n_seeds": trials, "clean_seed_lcb": 0.0}
        found = {"passed": trials >= 40 and clean >= 37, "result": result, "thresholds": limits}
        (folder / "hold_heading_report.json").write_text(json.dumps(found), encoding="utf-8")
        (folder / "hold_heading_panel_selected.csv").write_text(f"window_displacement_m\n{moved}\n", encoding="utf-8")

    old, new = tmp_path / "old", tmp_path / "new"
    assert report.standing(old, new) == (True, "")
    hold(old / "hold_official", 38, 40, 0.0011)
    hold(new / "hold/planned", 2, 2, 0.0003)
    assert report.standing(old, new) == (True, "")
    hold(new / "hold/planned", 38, 40, 0.0009)
    hold(new / "hold/full", 37, 40, 0.0009)
    stands, words = report.standing(old, new)
    assert stands and "at least 37 of 40 trials pass, and 37 have to" in words
    hold(new / "hold/planned", 32, 40, 0.00114)
    stands, words = report.standing(old, new)
    assert not stands and words.startswith("**The robot does not pass the test of standing still:**")
    assert "with the planned parts 32 of 40 trials pass, and 37 have to. Its trunk drifts by up to 1.1 mm" in words
    assert "whole reserve" not in words and "passed 38 of 40" in words


def test_a_joint_that_does_not_follow_is_timed_as_the_firmware_does_it(monkeypatch):
    """follows() in firmware/core/src/controller_drives.cpp, here once more and step by step."""
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import numpy as np
    from limits import held_up

    rule, limit, dt = {"angle": 0.15, "time": 0.5, "torque": 0.5}, np.array([21.0, 36.0]), 0.001
    steps, inside = 60, 20
    draw = np.random.default_rng(1)
    ends = np.repeat(draw.uniform(-0.4, 0.4, (steps // 10, 2)), 10, axis=0)
    slow = np.repeat(np.arange(steps * inside) // 90, 2).reshape(-1, 2)              # each piece lasts 90 ms
    pieces = [draw.uniform(-width, width, (slow.max() + 1, 2)) for width in (0.3, 0.6, 40)]
    angle, velocity, force = (piece[slow[:, 0]] for piece in pieces)

    longest, now, before = [0, 0], [0, 0], ends[0]
    for i in range(steps * inside):
        step, part = divmod(i, inside)
        target = ends[step - 1] if step else ends[0]
        target = target + (ends[step] - target) * (part + 1) / inside
        for j in range(2):
            way = target[j] - angle[i, j]
            follows = (abs(way) < rule["angle"] or way * force[i, j] <= 0
                       or abs(force[i, j]) < rule["torque"] * limit[j]
                       or velocity[i, j] * np.sign(way) > rule["angle"] / rule["time"])
            now[j] = 0 if follows else now[j] + 1
            longest[j] = max(longest[j], now[j])
    found = held_up(ends, angle, velocity, force, limit, rule, dt)
    assert found == pytest.approx([n * dt for n in longest]) and min(longest) > 20

    # A joint that something holds: 0.2 rad from its target and pushed with all its torque, for a whole second.
    still = np.zeros((1000, 2))
    held = held_up(np.full((50, 2), 0.2), still, still, still + limit, limit, rule, dt)
    assert held == pytest.approx([1, 1])
    assert held_up(np.full((50, 2), 0.2), still, still + 0.31, still + limit, limit, rule, dt).max() == 0


def test_the_battery_can_stand_anywhere(monkeypatch):
    """A name with any number of millimeters makes a walk with the center of mass so far away."""
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import causes
    import yaml
    from simulation.poses import load_model

    robot = SimpleNamespace(model=load_model())
    budget = yaml.safe_load((HOME.parents[1] / "robot/bodies.yaml").read_text(encoding="utf-8"))["budget"]
    before = causes.center(robot.model)
    assert before == pytest.approx(1000 * budget["empty"]["center"][0], abs=0.1)
    for name, way in {"7.5 mm back": -7.5, "12 mm forward": 12}.items():
        robot.model = load_model()
        which, change = causes.variant(f"new, center of mass {name}")
        change(robot, None)
        assert which == "new" and causes.center(robot.model) == pytest.approx(before + way, abs=0.01)
    with pytest.raises(SystemExit, match="--list"):
        causes.variant("new, center of mass 5 mm up")


def test_a_name_can_be_put_together(monkeypatch):
    """Another trunk, larger drives, another balance and another sole in one robot, whatever comes first in the name."""
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import causes
    import yaml
    from simulation.poses import load_model

    bodies = (HOME.parents[1] / "robot/bodies.yaml").read_text(encoding="utf-8")
    aims = {p["name"]: p for p in yaml.safe_load(bodies)["bodies"]["torso"]["parts"]}
    before, drives = load_model(), {p["id"]: p["kg"] for body in yaml.safe_load(bodies)["bodies"].values()
                                    for p in body["parts"] if p.get("id") in ("X4", "X6")}

    def robot(name: str):
        model = load_model()
        causes.variant(name)[1](SimpleNamespace(model=model), SimpleNamespace(tree=None))
        return model

    trunks = yaml.safe_load(causes.TRUNKS.read_text(encoding="utf-8"))
    for name, rows in trunks.items():
        more = sum(kg - aims[row]["kg"] for row, kg in rows.items())
        model = robot(f"new, trunk {name}, center of mass 24 mm ahead")
        assert model.body_mass.sum() == pytest.approx(before.body_mass.sum() + more, abs=1e-4)
        assert causes.center(model) == pytest.approx(24, abs=0.01)
    two = 2 * (drives["X6"] - drives["X4"] + causes.X6_METAL)
    one, other = (robot(", ".join(["new", *names])) for names in (
        ("center of mass 21.5 mm ahead", "X6 at the hind knees", "hard soles"),
        ("hard soles", "X6 at the hind knees", "center of mass 21.5 mm ahead")))
    assert one.body_mass.sum() == pytest.approx(before.body_mass.sum() + two, abs=1e-4)
    assert (one.body_mass == other.body_mass).all() and (one.body_ipos == other.body_ipos).all()
    assert causes.center(one) == pytest.approx(21.5, abs=0.01) and one.opt.impratio == 10
    assert one.actuator("rl_flexion").forcerange[1] == causes.X6_MOST
    alike = robot("new, X4 at the front elbows")
    assert alike.body_mass.sum() == pytest.approx(before.body_mass.sum() - two, abs=1e-4)
    for field in ("actuator_forcerange", "actuator_gainprm"):
        values = getattr(alike, field)
        assert (values[alike.actuator("fl_flexion").id] == values[alike.actuator("rl_flexion").id]).all(), field
    assert alike.joint("fl_flexion").armature == alike.joint("rl_flexion").armature
    stiff = [robot(f"new, {sole} soles").geom("rl_sole").solref[0] for sole in ("printed", "hard")]
    assert stiff[0] < stiff[1] < before.geom("rl_sole").solref[0]
    heavy = robot("new, X6 at the hind knees, heavy rotors")
    assert {heavy.joint(f"rl_{joint}").armature[0] for joint in ("roll", "pitch")} == {causes.HEAVY_ROTOR}
    assert heavy.joint("rl_flexion").armature == before.joint("fl_flexion").armature
    turned = robot("new, X4 at the front elbows, X6 at the hind knees")
    assert turned.body_mass.sum() == pytest.approx(before.body_mass.sum(), abs=1e-4)
    for now, then in (("fl", "rl"), ("rr", "fr")):
        assert turned.actuator(f"{now}_flexion").forcerange[1] == min(before.actuator(f"{then}_flexion").forcerange[1], 36)
        assert turned.joint(f"{now}_flexion").armature == before.joint(f"{then}_flexion").armature
    for wrong in ("old, hard soles", "new, trunk with lead", "new, hard soles, hard soles", "new, X8 at the hind knees"):
        with pytest.raises(SystemExit):
            robot(wrong)


def test_another_robot_walks_under_the_same_errors(monkeypatch):
    """causes.py --under: the controller allows a drive what its kind may give, and heavier rotors go to that kind."""
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import cases
    import causes
    from simulation.poses import load_model, planned, whole_reserve

    drives = [f"{leg}_{joint}" for leg in causes.LEGS for joint in ("roll", "pitch", "flexion")]

    def robot(name: str) -> SimpleNamespace:
        env = SimpleNamespace(model=load_model())
        causes.variant(name)[1](env, SimpleNamespace(tree=None))
        return env

    heavier = {"": set(drives) - {"fl_flexion", "fr_flexion"}, ", X4 at the front elbows": set(drives),
               ", X6 at the hind knees": {drive for drive in drives if "flexion" not in drive}}
    for name, those in heavier.items():
        model = (env := robot("new" + name + ", center of mass 24 mm ahead")).model
        rotors, mass = {drive: model.joint(drive).armature[0] for drive in drives}, model.body_mass.sum()
        cases.disturb(env, payload=2, inertia=2.7)
        assert model.body_mass.sum() == pytest.approx(mass + 2)
        found = {drive: model.joint(drive).armature[0] / rotors[drive] for drive in drives}
        assert found == pytest.approx({drive: 2.7 if drive in those else 1 for drive in drives}), name

    assert causes.swapped("new") == {}
    front, hind = causes.swapped("new, X4 at the front elbows, heavy rotors"), causes.swapped("new, X6 at the hind knees")
    assert front == {"fl_flexion": "rl_flexion", "fr_flexion": "rl_flexion"}
    assert hind == {"rl_flexion": "fl_flexion", "rr_flexion": "fl_flexion"}
    before = load_model()
    for name, changed in (("X4 at the front elbows", front), ("X6 at the hind knees", hind)):
        for drive, same in changed.items():
            assert robot(f"new, {name}").model.joint(drive).armature == before.joint(same).armature, "the wrong drive"

    env = SimpleNamespace(model=load_model(**planned()))
    cases.fill(env, "full")
    full = env.model.body_mass.sum()
    cases.fill(env, "empty")
    assert full - env.model.body_mass.sum() == pytest.approx(sum(whole_reserve().values()))
    monkeypatch.setattr(cases, "has_reserve", lambda model: False)          # as in the robot that main has today
    cases.fill(env, "full")
    assert full - env.model.body_mass.sum() == pytest.approx(sum(whole_reserve().values()))


def test_the_trunk_in_the_file_is_the_trunk_of_the_model(monkeypatch):
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import causes
    import numpy as np
    import yaml
    from simulation.poses import load_model

    model, before = load_model(), load_model()
    parts = yaml.safe_load((HOME.parents[1] / "robot/bodies.yaml").read_text(encoding="utf-8"))["bodies"]["torso"]["parts"]
    causes.set_body(model, "torso", parts)
    at = model.body("torso").id
    assert model.body_mass[at] == pytest.approx(before.body_mass[at], abs=1e-5)
    assert np.allclose(model.body_ipos[at], before.body_ipos[at], atol=1e-6)
    assert np.allclose(np.sort(model.body_inertia[at]), np.sort(before.body_inertia[at]), rtol=1e-3)


def test_gears_that_give_carry_what_the_drives_give(monkeypatch):
    """stumbles.py puts a rotor and a spring between each drive and its joint. The robot stands on them as before."""
    monkeypatch.syspath_prepend(str(HOME / "measure"))
    import xml.etree.ElementTree as ET

    import mujoco as mj
    import numpy as np
    import stumbles
    from simulation.poses import MODEL, load_model

    tree = ET.parse(MODEL)
    bars = stumbles.with_bars(tree, 0.03)
    stumbles.with_rotors(tree)
    model, plain = mj.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode")), load_model()
    stumbles.soften(model, stumbles.GEAR)
    mj.mj_setConst(model, mj.MjData(model))                 # it leaves every joint where its spring rests
    data, before = mj.MjData(model), mj.MjData(plain)
    assert model.body_mass.sum() == pytest.approx(plain.body_mass.sum(), abs=1e-4)
    assert [model.geom(b).pos[2] + model.geom(b).size[2] for b in bars] == pytest.approx([0.03] * 4)
    stiff = {name: model.tendon_stiffness[model.tendon(f"{name}_gear").id] for name in stumbles.DRIVES}
    assert stiff["fl_flexion"] == 2 * stumbles.GEAR and stiff["rl_flexion"] == stumbles.GEAR

    hits = stumbles.Hits(model, data, ["floor", *bars])
    stumbles.unwind(model, data)
    assert np.abs(data.ten_length).max() == 0
    for _ in range(1500):
        mj.mj_step(plain, before)
        hits.millisecond(np.zeros(model.nu))
    assert hits.gear.max() < 6, "it has to stand there from the first moment, without a jump"
    assert data.qpos[2] == pytest.approx(before.qpos[2], abs=2e-3) and hits.fell is None       # friction holds a little
    hits.start()
    hits.millisecond(np.zeros(model.nu))
    given = np.abs([data.actuator(name).force[0] for name in stumbles.DRIVES])      # friction may hold a part of it
    assert np.abs(hits.gear - given).max() < 0.7 < given.max()
    assert hits.foot.sum() == pytest.approx(9.81 * model.body_mass.sum(), rel=0.03) and not hits.others
