# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Every pose and gesture that a stranger can ask for keeps every limit, on the way as well as at its end."""

from __future__ import annotations

import math
import re

import mujoco as mj
import numpy as np
import pytest

from cad.body.posture import JOINTS, LEGS, ROBOT, Leg, Posture, side_distance, solve, tightest
from simulation import view
from simulation.poses import EXPRESSION, FACE, GESTURES, ROOT, STAND, Player, between, duration, load_model, seconds
from simulation.poses import way, whole_reserve
from simulation.view import held

HEAD = EXPRESSION["guard"]


@pytest.mark.parametrize("name", [n for n in GESTURES if n != "sit"])
def test_what_is_asked_for_is_allowed(name):
    """Software limits, ankles, distance of the legs, speeds, and the corners where the head would touch something."""
    steps = [STAND, *way(GESTURES[name][1])]
    for a, b in zip(steps, steps[1:]):
        for s in np.linspace(0, 1, 9):
            reason, room = tightest(between(a.body, b.body, s))
            assert room > -1e-6, (name, reason, room)
            angle = {j: a.angle(j) + s * (b.angle(j) - a.angle(j)) for j in FACE}
            for j, value in angle.items():
                low, high = FACE[j]["range_deg"]
                assert low <= value <= high, (name, j)
            down, up = max(0, angle["neck_pitch"]) + angle["jaw"], max(0, -angle["neck_pitch"])
            tilt, half = abs(angle["neck_roll"]), abs(angle["neck_yaw"]) / 2
            assert down <= HEAD["nose_down_plus_jaw"], name
            assert 2 * up + tilt <= HEAD["twice_nose_up_plus_tilt"], name
            assert down + half <= HEAD["with_half_the_turn"]["nose_down_plus_jaw"] + 1e-6, name
            assert up + tilt + half <= HEAD["with_half_the_turn"]["nose_up_plus_tilt"] + 1e-6, name
        for j in FACE:
            fastest = 1.875 * abs(b.angle(j) - a.angle(j)) / seconds(a, b)
            assert fastest <= FACE[j]["speed"], (name, j)


@pytest.mark.parametrize("name", ["bow", "lean", "look_around", "tilt", "yawn", "sit"])
def test_the_simulated_robot_does_it_within_its_limits(name):
    """With the whole mass reserve on board: that is the hardest case."""
    model = load_model(**whole_reserve())
    data, player = mj.MjData(model), Player(model)
    floor = {tuple(sorted(("floor", f"{leg}_sole"))) for leg in LEGS}
    drives = [model.actuator(n).id for n in JOINTS]
    limit = model.actuator_forcerange[drives, 1]
    fastest = np.array([ROBOT["drives"][j["drive"]]["speed_limit_rpm"] * math.pi / 30 for j in JOINTS.values()])
    lowest, highest = np.radians([j["hard_deg" if name == "sit" else "stop_deg"] for j in JOINTS.values()]).T
    for _ in range(500):
        mj.mj_step(model, data)
    feet = {leg: data.geom(f"{leg}_sole").xpos.copy() for leg in LEGS}
    for part in ([name, "stand"] if name == "sit" else [name]):             # it has to get up again
        player.play(part)
        for i in range(int((duration(part) + 0.5) / model.opt.timestep)):
            player(model, data)
            mj.mj_step(model, data)
            if i % 5:
                continue
            q = np.array([data.joint(n).qpos[0] for n in JOINTS])
            assert (q > lowest).all() and (q < highest).all(), (name, i)
            assert (abs(data.actuator_force[drives]) < 0.6 * limit).all(), (name, i)
            assert (abs(np.array([data.joint(n).qvel[0] for n in JOINTS])) < 0.8 * fastest).all(), (name, i)
            touching = {tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name)))
                        for c in data.contact[:data.ncon]}
            assert touching <= floor, (name, touching - floor)
    for leg in LEGS:
        assert np.linalg.norm(data.geom(f"{leg}_sole").xpos - feet[leg]) < 0.01, f"{leg} slipped"
    assert abs(data.qpos[2] - ROBOT["chassis"]["origin_height"]) < 0.006 and data.qpos[3] > 0.999


@pytest.mark.parametrize("name", [n for n in GESTURES if n not in ("sit", "stand")])
def test_the_robot_gets_where_it_should(name):
    """Every joint of head and tail, brows and lids too, and the trunk at its height."""
    data = held(load_model(), name)
    asked = next(p for p in way(GESTURES[name][1]) if p.hold > 0.3)
    for joint in FACE:
        assert abs(math.degrees(data.joint(joint).qpos[0]) - asked.angle(joint)) < 2.5, joint
    assert abs(data.qpos[2] - asked.body.origin[2]) < 0.006


def test_a_gesture_can_be_broken_off_and_the_sliders_work_in_between():
    model = load_model()
    data, player = mj.MjData(model), Player(model)

    def run(seconds: float) -> float:
        """Moves on and returns the biggest jump of a target."""
        jump, before = 0.0, data.ctrl.copy()
        for _ in range(int(seconds / model.opt.timestep)):
            player(model, data)
            jump = max(jump, abs(data.ctrl - before).max())
            before = data.ctrl.copy()
            mj.mj_step(model, data)
        return jump
    player.play("bow")
    assert run(0.9) < 0.01
    player.play("tilt")
    assert run(duration("tilt") + 0.1) < 0.01 and player.playing is None and abs(data.ctrl).max() < 1e-5
    data.actuator("neck_yaw").ctrl[0] = 0.3                                 # somebody moves a slider
    run(0.5)
    assert data.actuator("neck_yaw").ctrl[0] == 0.3 and data.joint("neck_yaw").qpos[0] > 0.2
    player.play("stand")
    assert run(1.5) < 0.01 and abs(data.ctrl).max() < 1e-5
    with pytest.raises(KeyError, match="look_around"):
        player.play("fly")


@pytest.mark.parametrize("milliseconds", [3000, 3001])
def test_the_robot_stands_up_without_a_jerk(milliseconds):
    """Also if somebody asks for it between two of the moments at which the targets change."""
    model = load_model()
    data, player = mj.MjData(model), Player(model)
    legs, hardest = [model.actuator(name).id for name in JOINTS], 0.0
    player.play("sit")
    for ms in range(milliseconds + 2500):
        if ms == milliseconds:
            player.play("stand")
        player(model, data)
        mj.mj_step(model, data)
        if ms >= milliseconds:
            hardest = max(hardest, abs(data.actuator_force[legs]).max())
    assert data.qpos[2] > 0.3 and hardest < 12


def test_two_ways_to_the_same_leg_agree():
    """The player's leg angles put the simulated feet where the posture wants them."""
    model = load_model()
    data = mj.MjData(model)
    body = Posture(forward=-20, left=12, up=-25, lean=5, bow=6, twist=4)
    legs: dict[str, Leg] = solve(body)
    data.qpos[:3] = body.origin
    mj.mju_mat2Quat(data.qpos[3:7], np.array(body.turn).ravel())
    for leg, angles in legs.items():
        for kind in ("roll", "pitch", "flexion", "ankle"):
            data.joint(f"{leg}_{kind}").qpos[0] = math.radians(getattr(angles, kind))
    mj.mj_kinematics(model, data)
    for leg, angles in legs.items():
        axis = data.geom(f"{leg}_sole").xpos
        assert np.allclose(axis, np.array(angles.contact) + [0, 0, ROBOT["geometry"]["foot"]["sole_radius"]], atol=1e-4)
    assert side_distance(legs["fl"], legs["rl"]) > ROBOT["leg_clash_guard"]["min_distance"]


def test_the_readme_is_right(capsys):
    """Its example runs, and every name in its table exists."""
    readme = (ROOT / "simulation" / "README.md").read_text(encoding="utf-8")
    exec(re.search(r"```python\n(.*?)```", readme, re.S)[1], {})           # noqa: S102
    assert 30 < float(capsys.readouterr().out.strip(" []\n")) < 80
    names = re.findall(r"^\| `(\w+)` \|", readme, re.M)
    assert len(names) > 5 and set(names) <= set(GESTURES)


def test_the_terminal_takes_names_and_quit(monkeypatch, capsys):
    """Capital letters and spaces do no harm, a wrong name gets the right ones, and quit ends the program."""
    class Left(Exception):
        pass

    def leave():
        raise Left

    typed = iter(["Look around", "", "no such thing", "Quit"])
    monkeypatch.setattr("builtins.input", lambda _: next(typed))
    monkeypatch.setattr(view, "leave", leave)
    player = Player(load_model())
    with pytest.raises(Left):
        view.ask(player)
    assert player.asked == "look_around"
    assert "no gesture called no_such_thing. There are: stand" in capsys.readouterr().out
