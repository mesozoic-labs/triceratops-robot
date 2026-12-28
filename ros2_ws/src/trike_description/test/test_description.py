# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The description agrees with the robot's definition and with both simulation models."""

import os
import random
import re
import subprocess
from pathlib import Path

import numpy as np
import pytest
import yaml

from kinematics import Mujoco, Urdf

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[3]
URDF = HERE.parent / "urdf"
LEGS = ("fl", "fr", "rl", "rr")
MODELS = {"ours": REPOSITORY / "simulation/triceratops60.xml"}
if os.environ.get("TRIKE_TRAINING_MODEL"):          # the model of the training project, which is not in this repository
    MODELS["training"] = Path(os.environ["TRIKE_TRAINING_MODEL"])
CLOSE = 1e-4            # m


def read(name):
    return yaml.safe_load((REPOSITORY / "robot" / name).read_text(encoding="utf-8"))


ROBOT, BODIES = read("robot.yaml"), read("bodies.yaml")
WHOLE, LEG = (Urdf((URDF / f"{name}.urdf").read_text(encoding="utf-8")) for name in ("robot", "leg"))


def poses(count, joints=None, seed=1):
    """Random angles, everywhere between the stops."""
    chance = random.Random(seed)
    names = joints or WHOLE.moving()
    return [{n: chance.uniform(WHOLE.joints[n]["limit"]["lower"], WHOLE.joints[n]["limit"]["upper"]) for n in names}
            for _ in range(count)]


@pytest.mark.parametrize("which", MODELS)
def test_feet_are_where_the_simulation_has_them(which):
    model, worst = Mujoco(MODELS[which]), 0.0
    legs = [f"{leg}_{kind}" for leg in LEGS for kind in ("roll", "pitch", "flexion", "ankle")]
    for angles in poses(500, legs):
        ours, theirs = WHOLE.places(angles), model.places(angles)
        for leg in LEGS:
            for mine, other in ((f"{leg}_foot", f"{leg}_foot"), (f"{leg}_sole", f"{leg}_sole")):
                worst = max(worst, np.linalg.norm(ours[mine][:3, 3] - theirs[other][:3, 3]))
                assert np.allclose(ours[mine][:3, :3], theirs[other][:3, :3], atol=1e-6)
    print(f"{which}: the feet differ by {1000 * worst:.6f} mm at most")
    assert worst < CLOSE


def test_head_and_tail_are_where_the_simulation_has_them():
    model = Mujoco(MODELS["ours"])
    for angles in poses(200):
        ours, theirs = WHOLE.places(angles), model.places(angles)
        for name in ("head_roll", "jaw", "left_lid", "right_lid", "left_brow", "right_brow", "tail"):
            assert np.linalg.norm(ours[name][:3, 3] - theirs[name][:3, 3]) < CLOSE, name
            assert np.allclose(ours[name][:3, :3], theirs[name][:3, :3], atol=1e-6), name


@pytest.mark.parametrize("which", MODELS)
def test_mujoco_itself_agrees(which):
    """The proof with the real MuJoCo, wherever it is installed."""
    mujoco = pytest.importorskip("mujoco")
    model = mujoco.MjModel.from_xml_path(str(MODELS[which]))
    data, worst = mujoco.MjData(model), 0.0
    for angles in poses(1000, [n for n in WHOLE.moving() if n[:2] in LEGS], seed=2):
        data.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
        for name, value in angles.items():
            data.joint(name).qpos[0] = value
        mujoco.mj_kinematics(model, data)
        ours = WHOLE.places(angles)
        for leg in LEGS:
            worst = max(worst, np.linalg.norm(ours[f"{leg}_foot"][:3, 3] - data.body(f"{leg}_foot").xpos))
    print(f"MuJoCo, {which}: the feet differ by {1000 * worst:.6f} mm at most")
    assert worst < CLOSE


def test_the_leg_alone_is_the_leg_of_the_robot():
    for angles in poses(200, LEG.moving()):
        alone, whole = LEG.places(angles), WHOLE.places(angles)
        for name in ("rl_roll_yoke", "rl_upper_link", "rl_lower_link", "rl_foot", "rl_sole"):
            assert np.allclose(alone[name], whole[name], atol=1e-9), name


def test_the_floor_is_where_the_robot_stands():
    soles = WHOLE.places({})
    for leg in LEGS:
        assert soles[f"{leg}_sole"][2, 3] == pytest.approx(-ROBOT["chassis"]["origin_height"], abs=1e-6)


def test_mass_and_center():
    empty = BODIES["budget"]["empty"]
    assert WHOLE.mass() == pytest.approx(empty["kg"], abs=0.002)
    places, mass, moment = WHOLE.places({}), 0.0, np.zeros(3)
    for name, link in WHOLE.links.items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        kg = float(inertial.find("mass").get("value"))
        at = [float(v) for v in inertial.find("origin").get("xyz").split()]
        mass, moment = mass + kg, moment + kg * (places[name] @ [*at, 1.0])[:3]
        i = {k: float(v) for k, v in inertial.find("inertia").attrib.items()}
        matrix = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]],
                           [i["ixz"], i["iyz"], i["izz"]]])
        principal = np.linalg.eigvalsh(matrix)
        assert principal[0] > 0.0 and principal[0] + principal[1] >= principal[2] - 1e-9, f"no body turns like {name}"
    assert moment / mass == pytest.approx(empty["center"], abs=0.001)


def test_limits_of_the_legs_are_those_of_the_definition():
    for joint in ROBOT["joints"]:
        limit = WHOLE.joints[joint["name"]]["limit"]
        assert np.degrees([limit["lower"], limit["upper"]]) == pytest.approx(joint["soft_deg"], abs=1e-6)
        assert limit["effort"] == pytest.approx(joint["torque_limit"])
        assert limit["velocity"] == pytest.approx(ROBOT["drives"][joint["drive"]]["speed_limit_rpm"] * np.pi / 30)


def test_no_hind_leg_gets_more_torque_than_it_was_built_for():
    """The hind leg's plates, rods and screws are calculated for the torque of a stalled X4. An X6 makes 60 N·m."""
    built_for = ROBOT.get("leg_strength", {}).get("hind", ROBOT["drives"]["X4"]["stall_torque"])
    for name, joint in {**WHOLE.joints, **LEG.joints}.items():
        if name[:2] in ("rl", "rr") and joint["type"] != "fixed":
            assert joint["limit"]["effort"] <= built_for, (
                f"{name} may make {joint['limit']['effort']} N·m, but the hind leg is built for {built_for}. "
                "Work through cad/leg/strength.py before an X6 goes in there.")


def test_head_and_tail_have_the_joints_of_their_file():
    joints = read("expression.yaml")["joints"]
    for name, j in joints.items():
        limit = WHOLE.joints[name]["limit"]
        assert np.degrees([limit["lower"], limit["upper"]]) == pytest.approx(j["range_deg"], abs=1e-6), name
    assert WHOLE.joints["tail_pitch"]["parent"] == WHOLE.joints["tail_yaw"]["child"]
    assert WHOLE.links["tail_yaw_link"].find("inertial") is None
    chain = [WHOLE.joints[n] for n in ("neck_pitch", "neck_yaw", "neck_roll", "jaw")]
    assert all(b["parent"] == a["child"] for a, b in zip(chain, chain[1:]))
    assert chain[2]["child"] == "head_roll"         # the skull hangs on the last joint of the neck


@pytest.mark.parametrize("name", ["leg", "robot"])
def test_files_are_complete(name, tmp_path):
    text = subprocess.run(["xacro", str(URDF / f"{name}.xacro"), "port:=/dev/x"], check=True, capture_output=True,
                          text=True).stdout
    (tmp_path / "all.urdf").write_text(text, encoding="utf-8")
    checked = subprocess.run(["check_urdf", str(tmp_path / "all.urdf")], capture_output=True, text=True, check=False)
    assert checked.returncode == 0, checked.stdout + checked.stderr
    assert '<param name="port">/dev/x</param>' in text and f'<param name="profile">{name}</param>' in text
    meshes = Path(os.environ.get("TRIKE_MESHES", HERE.parent / "meshes"))
    wanted = set(re.findall(r"package://trike_description/meshes/(\w+\.stl)", text))
    assert wanted, "no outlines at all?"
    assert not [m for m in wanted if not (meshes / m).exists()]
