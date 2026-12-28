# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Does simulation/triceratops60.xml say what robot.yaml, expression.yaml and bodies.yaml say?

These tests go the other way round than the generator: they push, turn and weigh the compiled model.
"""

from __future__ import annotations

import math
import re

import mujoco as mj
import numpy as np
import pytest
import yaml

from robot.definition import load
from robot.generators import mujoco_model
from robot.headers import lines_for, with_header
from simulation import changes, december
from simulation.poses import EXPRESSION, FACE, MODEL, ROOT, fill, load_model, whole_reserve

ROBOT = load()
LEG_JOINTS = {j["name"]: j for j in ROBOT["joints"]}
BODIES = yaml.safe_load((ROOT / "robot" / "bodies.yaml").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def model() -> mj.MjModel:
    return load_model()


def test_the_file_is_fresh_and_always_the_same():
    text = with_header(mujoco_model.render(load()), lines_for(mujoco_model.OUTPUT))
    assert text == with_header(mujoco_model.render(load()), lines_for(mujoco_model.OUTPUT))
    assert text == MODEL.read_text(encoding="utf-8"), "Run: python robot/generate.py"


def test_changes_md_is_fresh():
    """All of it but the part that is simulated: its last digit may differ from one computer to the next."""
    calculated = lambda text: re.sub(r"(?ms)^## Standing$.*?(?=^## )", "", text)                      # noqa: E731
    assert calculated(changes.render(simulate=False)) == calculated(changes.FILE.read_text(encoding="utf-8")), \
        "Run: python -m simulation.changes"


def test_changes_md_can_tell_of_a_trunk_that_is_an_aim():
    """Then there is no allowance, and nothing of what the review of December expects of it."""
    budget = BODIES["budget"] | {"aim": 5.8, "allowance": 0.0, "allowance_split": {}}
    page = changes.weight(BODIES | {"budget": budget})
    assert "| Aim | 5.80 | what the trunk's parts may weigh" in page
    assert "Allowance" not in page and "review" not in page


def test_changes_md_says_whether_the_robot_is_in_balance():
    low, high = EXPRESSION["mass"]["center_ahead"]
    says = lambda **mm: " ".join(changes.balance(                                                      # noqa: E731
        {case: {"center": [mm.get(case, low) / 1000, 0, 0]} for case in ("empty", "with_planned", "with_reserve")}))
    assert "It does, in all three rows." in says(with_planned=high)
    page = says(empty=low - 1, with_reserve=high + 2.5)
    assert "It does with the planned parts." in page
    assert f"everywhere:** empty it lies at {low - 1:.1f} mm, with the whole reserve it lies at {high + 2.5:.1f} mm." in page
    assert "It does with" not in says(**dict.fromkeys(("empty", "with_planned", "with_reserve"), low - 4))


def test_changes_md_names_the_weight_of_the_chosen_electric_parts():
    trunk = yaml.safe_load(changes.TRUNKS.read_text(encoding="utf-8"))["with today's electric parts"]
    parts = {p["name"]: p["kg"] for p in BODIES["bodies"]["torso"]["parts"]}
    more = sum(kg - parts[name] for name, kg in trunk.items())
    page = " ".join(changes.chosen(BODIES["budget"]))
    assert f"weigh {more:.2f} kg more than their aims" in page
    assert f"{BODIES['budget']['with_reserve']['kg'] + more:.1f} kg with the whole reserve" in page
    assert changes.chosen(BODIES["budget"] | {"aim": 0}) == []                      # once somebody has drawn the trunk


def test_nothing_of_the_training_model_is_lost(model):
    data = yaml.safe_load(december.DATA.read_text(encoding="utf-8"))
    old = mj.MjModel.from_xml_string(mujoco_model.model(data["robot"], data["expression"], data, data["meshes"]))
    for kind in ("nbody", "njnt", "nu", "nsite", "ncam"):
        get = {"nbody": "body", "njnt": "joint", "nu": "actuator", "nsite": "site", "ncam": "camera"}[kind]
        names = [{getattr(m, get)(i).name for i in range(getattr(m, kind))} for m in (old, model)]
        assert names[0] <= names[1], names[0] - names[1]
    for get, count in (("sensor", old.nsensor), ("actuator", old.nu)):          # the same order, so the same index
        for i in range(count):
            assert getattr(old, get)(i).name == getattr(model, get)(i).name


# --- limits, axes and signs -------------------------------------------------------------------------------------------

def lid_torque() -> float:
    """No clutch protects the lids. "maker: ... 0.215 N·m and 1.47 A at 5 V. Limited to 0.6 A each"."""
    says = EXPRESSION["parts"]["lid_servos"]["basis"]
    found = (float(re.search(p, says)[1]) for p in (r"([\d.]+) N·m", r"([\d.]+) A at", r"to ([\d.]+) A"))
    stall, amperes, limit = found
    return stall * limit / amperes


def test_joints_are_those_of_the_definition(model):
    servo = {model.actuator(i).name: i for i in range(model.nu)}
    data = mj.MjData(model)
    mj.mj_kinematics(model, data)
    for name, j in FACE.items():                                            # test_kinematics.py looks at the legs
        assert np.allclose(data.joint(name).xanchor - data.qpos[:3], np.array(j["at"]) / 1000, atol=1e-6), name
    for name, j in {**LEG_JOINTS, **FACE}.items():
        joint = model.joint(name)
        assert np.allclose(joint.axis, np.array(j["axis"]) / np.linalg.norm(j["axis"])), name
        assert np.allclose(np.degrees(joint.range), j["stop_deg"]), name
        i = servo[name]
        assert model.actuator_trnid[i, 0] == joint.id
        asked = j["soft_deg"] if name in LEG_JOINTS else j["range_deg"]
        assert np.allclose(np.degrees(model.actuator_ctrlrange[i]), asked, atol=1e-6), name
        most = j["torque_limit"] if name in LEG_JOINTS else EXPRESSION["ports"]["clutch"].get(name) or lid_torque()
        assert np.allclose(model.actuator_forcerange[i], [-most, most]), name
        if name in LEG_JOINTS:
            gains = ROBOT["control"]["gains"]["stand"]
            assert np.allclose([model.actuator_gainprm[i, 0], *-model.actuator_biasprm[i, 1:3]],
                               [gains["kp"], gains["kp"], gains["kd"]])
        else:
            assert math.degrees(model.numeric(f"{name}_speed").data[0]) == pytest.approx(j["speed"])


@pytest.mark.parametrize("kg", [{}, whole_reserve()], ids=["empty", "reserve"])
def test_every_servo_answers_quickly_and_does_not_ring(kg):
    """A servo pulls its part back like a spring with a damper. How fast and smoothly depends on what hangs on it."""
    model = load_model(**kg)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    for i in range(model.nu):
        joint, dof = model.actuator_trnid[i, 0], model.jnt_dofadr[model.actuator_trnid[i, 0]]
        push, moved = np.zeros(model.nv), np.zeros(model.nv)
        push[dof] = 1
        mj.mj_mulM(model, data, moved, push)
        spring = model.actuator_gainprm[i, 0] + model.jnt_stiffness[joint]
        damper = model.dof_damping[dof] - model.actuator_biasprm[i, 2]
        hertz, ratio = math.sqrt(spring / moved[dof]) / math.tau, damper / 2 / math.sqrt(spring * moved[dof])
        assert 4 < hertz < 20 and 0.5 < ratio < 1.5, (model.joint(joint).name, hertz, ratio)


# What a positive angle does, in the words of expression.yaml: which point to watch, along which axis, and which way.
SIGNS = {
    "nose down": ("horns", 2, -1), "looks to its left": ("horns", 1, +1), "tips to its right": ("left_horn", 2, +1),
    "opens": ("jaw", 2, -1), "closes": ("lid", 2, -1), "tip to its right": ("tail_tip", 1, -1),
    "lifts the tip": ("tail_tip", 2, +1), "front end up": ("brow", 2, +1)}


@pytest.mark.parametrize("name", FACE)
def test_a_positive_angle_does_what_expression_yaml_says(model, name):
    data = mj.MjData(model)
    says = FACE[name]["positive"]
    assert says in SIGNS, f"say in SIGNS what \"{says}\" means"
    watch, axis, sign = SIGNS[says]
    side = name.partition("_")[0]

    def place() -> float:
        mj.mj_kinematics(model, data)
        tips = [data.site(f"{s}_horn_tip").xpos for s in ("left", "right")]
        if watch == "horns":
            return (tips[0] + tips[1])[axis] / 2
        if watch == "left_horn":
            return tips[0][axis]
        if watch == "tail_tip":
            return data.site("tail_tip").xpos[axis]
        # Jaw, lid and brow: a point 30 mm from the axis, ahead of the joint or outward of it.
        ahead = [0.03, 0, 0] if watch in ("jaw", "brow") else [0, 0.03 if side == "left" else -0.03, 0]
        body = data.body(name)
        return (body.xpos + body.xmat.reshape(3, 3) @ np.array(ahead))[axis]
    before = place()
    data.joint(name).qpos[0] = math.radians(10)
    assert (place() - before) * sign > 0.002


def test_legs_turn_the_way_robot_yaml_says(model):
    """Roll outward moves the foot away from the middle, pitch above zero moves it back, on both sides."""
    data = mj.MjData(model)
    for leg, part in ROBOT["legs"].items():
        for kind, axis, sign in (("roll", 1, part["side"]), ("pitch", 0, -1)):
            data.qpos[:] = model.qpos0
            mj.mj_kinematics(model, data)
            before = data.body(f"{leg}_foot").xpos.copy()
            data.joint(f"{leg}_{kind}").qpos[0] = math.radians(10)
            mj.mj_kinematics(model, data)
            assert (data.body(f"{leg}_foot").xpos - before)[axis] * sign > 0.03, (leg, kind)


# --- stops ------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", [n for n in LEG_JOINTS if n[:2] in ("fl", "rr")])
def test_the_rubber_of_the_stops_gives_way_as_it_should(name):
    """The torque in bodies.yaml squashes it until metal meets metal, a tenth hardly moves it, twice as much goes little
    further.

    MuJoCo has one rubber for both ends of a joint. Roll gives 3.5 degrees inward and 4 outward: the model has 3.5.
    """
    model, most = load_model(), BODIES["rubber"][LEG_JOINTS[name]["kind"]]
    model.opt.gravity[:], model.dof_frictionloss[:] = 0, 0
    model.geom_contype[:] = model.geom_conaffinity[:] = 0
    model.actuator_gainprm[:], model.actuator_biasprm[:] = 0, 0
    dof = model.joint(name).dofadr[0]
    own = model.dof_armature[dof]
    model.dof_armature[:], model.dof_armature[dof] = 1e6, own               # everything else stands still
    stops, hard = (LEG_JOINTS[name][k] for k in ("stop_deg", "hard_deg"))
    travel = min(abs(h - s) for h, s in zip(hard, stops))
    for stop, sign in zip(stops, (-1, 1)):
        give = []
        for torque in (most / 10, most, 2 * most):
            data = mj.MjData(model)
            data.joint(name).qpos[0] = math.radians(stop)
            for _ in range(1500):
                data.qfrc_applied[dof] = sign * torque
                mj.mj_step(model, data)
            give.append(sign * (math.degrees(data.joint(name).qpos[0]) - stop))
        assert 0.02 * travel < give[0] < 0.3 * travel
        assert give[1] == pytest.approx(travel, rel=0.05)
        assert give[2] < 1.25 * travel


def test_both_ends_of_a_joint_have_about_the_same_rubber():
    """MuJoCo gives a joint one rubber for both ends, so bodies.yaml holds the mean. This says when it is too coarse.

    The bent knee has the harder stop of the two: it catches the robot when its power fails. So the model's knee is a
    fifth too soft there and a third too hard at the straight end."""
    pytest.importorskip("cadquery")
    from cad.leg.strength import bumpers
    kinds, near = {"Roll": "roll", "Pitch": "pitch", "Knee": "flexion"}, {"flexion": 0.35}
    for stop in bumpers():
        kind = kinds[re.split(r"\W", stop.joint)[0]]
        assert BODIES["rubber"][kind] == pytest.approx(stop.torque, rel=near.get(kind, 0.15)), stop.joint


# --- soles ------------------------------------------------------------------------------------------------------------

def test_a_foot_is_as_hard_as_it_says():
    """Pushes all four soles flat into the floor. Between 100 and 200 N they sink in as far as `rubber` in bodies.yaml
    says.

    Everything else is made so heavy that it stands still. Then the force belongs to the sole alone.
    """
    model, says = load_model(), BODIES["rubber"]["sole"]
    model.opt.gravity[:], model.dof_frictionloss[:], model.dof_armature[:] = 0, 0, 1e7
    data = mj.MjData(model)
    mj.mj_kinematics(model, data)
    touch = data.qpos[2] - min(data.geom(f"{leg}_sole").xpos[2] - model.geom(f"{leg}_sole").size[0]
                               for leg in ROBOT["legs"])
    sinks = np.linspace(0, 0.004, 81)[1:]
    force = {leg: [] for leg in ROBOT["legs"]}
    for depth in sinks:
        mj.mj_resetData(model, data)
        data.qpos[2] = touch - depth
        mj.mj_forward(model, data)
        for leg, found in force.items():
            found.append(0.0)
            for c in range(data.ncon):
                if model.geom(f"{leg}_sole").id in data.contact[c].geom:
                    push = np.zeros(6)
                    mj.mj_contactForce(model, data, c, push)
                    found[-1] += push[0]
    for leg, found in force.items():
        assert found[-1] > 200 and np.all(np.diff(found) > 0), leg
        one, two = np.interp((100, 200), found, 1000 * sinks)
        assert 100 / (two - one) == pytest.approx(says["newton_per_mm"], rel=0.1), leg


def test_the_feet_hardly_creep():
    """MuJoCo lets a foot creep while something pushes it sideways, and a real sole does not.

    The numbers of the training model let front and hind feet slide apart by 3 mm in ten seconds of standing. A softer
    sole creeps faster, until the main repository's test of standing still finds a drift that no real robot has. If this
    fails, raise `impratio` of SOLE in bodies.py.
    """
    model = load_model(**whole_reserve())
    data = mj.MjData(model)

    def length() -> float:
        fl, fr, rl, rr = (data.geom(f"{leg}_sole").xpos[0] for leg in ("fl", "fr", "rl", "rr"))
        return (fl + fr - rl - rr) / 2

    for _ in range(3000):
        mj.mj_step(model, data)
    before = length()
    for _ in range(5000):
        mj.mj_step(model, data)
    assert abs(length() - before) < 0.002


# --- head and tail without power --------------------------------------------------------------------------------------

@pytest.mark.parametrize("kg", [{}, whole_reserve()], ids=["empty", "reserve"])
@pytest.mark.parametrize("name", ["neck_pitch", "tail_pitch"])
def test_head_and_tail_stay_where_they_are_without_power(name, kg):
    """Spring and friction carry them at every allowed angle with the body tipped by 15 degrees (`balance`)."""
    model = load_model(**kg)
    data, dof = mj.MjData(model), model.joint(name).dofadr[0]
    friction, worst = model.dof_frictionloss[dof], 0.0
    for tip in (-15, 0, 15):
        for angle in np.linspace(*FACE[name]["range_deg"], 9):
            data.qpos[:] = model.qpos0
            mj.mju_axisAngle2Quat(data.qpos[3:7], np.array([0.0, 1, 0]), math.radians(tip))
            data.joint(name).qpos[0] = math.radians(angle)
            mj.mj_forward(model, data)
            worst = max(worst, abs(data.qfrc_bias[dof] - data.qfrc_passive[dof]))
    assert worst < friction, f"{worst:.3f} N·m against {friction} N·m of friction"


# --- mass -------------------------------------------------------------------------------------------------------------

def center(model: mj.MjModel) -> np.ndarray:
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return data.subtree_com[1] - data.qpos[:3]


def test_the_model_weighs_what_the_budget_says(model):
    b = BODIES["budget"]
    assert model.body_subtreemass[1] == pytest.approx(b["empty"]["kg"], abs=1e-3)
    assert np.allclose(center(model), b["empty"]["center"], atol=1e-4)
    full = load_model(**whole_reserve())
    assert full.body_subtreemass[1] == pytest.approx(b["with_reserve"]["kg"], abs=1e-3)
    assert np.allclose(center(full), b["with_reserve"]["center"], atol=1e-4)


def test_the_places_of_the_reserve_are_empty_and_can_be_filled(model):
    places = EXPRESSION["mass"]["places"]
    plan = {name: sum(p["kg"] for p in BODIES["planned"] if p["place"] == name) for name in places}
    plan["back"] += plan.pop("trunk")                       # the trunk has no place of its own
    for name, place in EXPRESSION["mass"]["places"].items():
        if place["most"]:
            data = mj.MjData(model)
            mj.mj_forward(model, data)
            assert np.allclose(model.numeric(f"reserve_{name}_kg").data, [plan[name], place["most"]], atol=1e-4)
            assert model.body(f"reserve_{name}").mass[0] == 0
            assert np.allclose(1000 * (data.body(f"reserve_{name}").xpos - data.qpos[:3]), place["at"])
    some = load_model()
    fill(some, tail=0.1)
    fill(some, tail=0.0)
    assert np.allclose(some.qpos_spring, model.qpos_spring) and np.allclose(some.dof_M0, model.dof_M0)


# --- standing ---------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("kg", [{}, whole_reserve()], ids=["empty", "reserve"])
def test_it_stands_on_its_soles_alone_and_no_drive_overheats(kg):
    model = load_model(**kg)
    data = mj.MjData(model)
    for _ in range(3000):
        mj.mj_step(model, data)
    touching = {tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name))) for c in data.contact[:data.ncon]}
    assert touching == {tuple(sorted(("floor", f"{leg}_sole"))) for leg in ROBOT["legs"]}
    assert abs(data.qpos[2] - ROBOT["chassis"]["origin_height"]) < 0.005 and data.qpos[3] > 0.9999
    for name, j in LEG_JOINTS.items():
        assert abs(data.actuator(name).force[0]) < j["torque_rms"], name
