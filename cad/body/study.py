# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The calculations behind robot/expression.yaml and docs/expression.md. Writes study.json beside this file.

    python -m cad.body.study                 everything, about 40 minutes on two processor cores, walking takes 30
    python -m cad.body.study poses joints    only some of: poses reach gestures sleep joints balance pinch still
                                             walking feet

Needs mujoco and scipy. Nothing here is measured: all of it is the training model, moved and loaded.
"""

from __future__ import annotations

import json
import math
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
from itertools import product
from pathlib import Path

import mujoco as mj
import numpy as np

from cad.body import model as M
from cad.body.posture import JOINTS, LEGS, ROBOT, Posture, Step, allowed, expression, furthest, tightest

FILE = Path(__file__).with_name("study.json")
E = expression()
PLACES = {n: p for n, p in E["mass"]["places"].items() if p["most"] > 0}
FULL = {n: p["most"] for n, p in PLACES.items()}
ELSEWHERE = {n: kg for n, kg in FULL.items() if n != "head"}            # beside the drawn head, which has its reserve in it
BODY = {"head": "head_yaw", "tail": "tail"}                             # the rest hangs on the trunk
WIDE = {n: Step(outward=E["posture"]["wide"]["feet_outward"]) for n in LEGS}


# --- the model with masses added --------------------------------------------------------------------------------------

@lru_cache
def _body_at() -> dict[str, np.ndarray]:
    """Where the bodies of the model are, from the chassis origin, with every joint at zero."""
    model = M.build()
    data = mj.MjData(model)
    mj.mj_kinematics(model, data)
    return {n: data.body(n).xpos - data.body("chassis").xpos for n in ("chassis", *BODY.values())}


def add_mass(root: ET.Element, extra: dict[str, float]) -> None:
    """extra: place of expression.yaml -> kilograms, put where that file assumes them."""
    for place, kg in extra.items():
        if kg > 0:
            name = BODY.get(place, "chassis")
            at = np.array(PLACES[place]["at"]) / 1000 - _body_at()[name]
            ET.SubElement(root.find(f'.//body[@name="{name}"]'), "geom", type="sphere", size=".02",
                          pos=" ".join(f"{v:.5f}" for v in at), mass=str(kg), contype="0", conaffinity="0")


def loaded(**extra: float) -> tuple[mj.MjModel, mj.MjData]:
    root = ET.fromstring(M.xml())
    add_mass(root, extra)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return model, mj.MjData(model)


def center(model: mj.MjModel, data: mj.MjData) -> list[float]:
    """Center of mass of the standing robot from the chassis origin, in millimeters."""
    M.put(model, data, Posture())
    return [round(1000 * float(v), 1) for v in data.subtree_com[1] - data.body("chassis").xpos]


def share(torque: np.ndarray) -> float:
    return round(float(abs(torque / M.STEADY).max()), 3)


# --- the head that is drawn -------------------------------------------------------------------------------------------

@lru_cache
def drawn() -> dict[str, dict]:
    """The head of cad/head: what hangs between each of its joints and the next one. As heavy as the reserve allows."""
    from cad.head.calc import links
    model, found = M.build(), links()
    most = float(model.body("head").subtreemass[0]) + FULL["head"]
    grow = most / sum(link["kg"] for link in found.values())
    return {name: {"kg": grow * link["kg"], "center": np.array(link["center"]), "inertia": grow * link["inertia"]}
            for name, link in found.items()}


def _moves(name: str, link: str) -> bool:
    """Does a joint move what hangs behind another one?"""
    while link != name and link in E["joints"]:
        link = E["joints"][link]["parent"]
    return link == name


def _drawn_joint(name: str, tilt: Posture, angles: dict[str, float]) -> tuple[float, float]:
    """What a joint of the drawn head must give to hold still, without its spring, and its inertia about the axis."""
    from cad.body.room import turn
    down, place = np.array(tilt.turn).reshape(3, 3).T @ [0, 0, -9.81], {"trunk": np.eye(4)}
    for joint, j in E["joints"].items():                                    # parents come first in the file
        if joint in drawn():
            place[joint] = place[j["parent"]] @ turn(joint, angles.get(joint, 0.0))
    at, axis = place[name][:3, :3] @ E["joints"][name]["at"] + place[name][:3, 3], place[name][:3, :3] @ E["joints"][name]["axis"]
    torque, inertia = 0.0, 0.0
    for other, link in drawn().items():
        if _moves(name, other):
            turned = place[other][:3, :3]
            arm = (turned @ link["center"] + place[other][:3, 3] - at) / 1000
            torque -= axis @ np.cross(arm, link["kg"] * down)
            inertia += link["kg"] * float(np.sum(np.cross(axis, arm) ** 2)) + axis @ turned @ link["inertia"] @ turned.T @ axis
    return float(torque), float(inertia)


def put_drawn_head(root: ET.Element) -> None:
    """Gives the head of the training model the weight of the drawn one. Jaw, lids and brows stay where they are."""
    here = 1000 * _body_at()["head_yaw"]
    for body, names in (("head", ("neck_pitch",)), ("head_yaw", [n for n in drawn() if n != "neck_pitch"])):
        kg = sum(drawn()[n]["kg"] for n in names)
        middle = sum(drawn()[n]["kg"] * drawn()[n]["center"] for n in names) / kg
        tensor = np.zeros((3, 3))
        for n in names:
            arm = (drawn()[n]["center"] - middle) / 1000
            tensor += drawn()[n]["inertia"] + drawn()[n]["kg"] * (arm @ arm * np.eye(3) - np.outer(arm, arm))
        six = [tensor[i, j] for i, j in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))]
        ET.SubElement(root.find(f'.//body[@name="{body}"]'), "inertial", mass=f"{kg:.6f}",
                      pos=" ".join(f"{v:.6f}" for v in (middle - here) / 1000), fullinertia=" ".join(f"{v:.9f}" for v in six))
    for small in root.find('.//body[@name="head_yaw"]').iter("body"):
        if small.get("name") != "head_yaw":                                 # counted above already
            ET.SubElement(small, "inertial", mass="1e-5", pos="0 0 0", diaginertia="1e-9 1e-9 1e-9")


# --- what the legs can say --------------------------------------------------------------------------------------------

def poses() -> dict:
    model, data = loaded()
    out = {}
    for name, pose in E["poses"].items():
        posture, joints = M.posture_of(pose), pose["joints"]
        why, room = tightest(posture)
        torque, _, rest = M.best_split(model, data, posture, joints)
        beak = M.lowest(model, data, "hollow_skull_equivalent")
        settled, stands = M.settle(model, data, posture, joints)
        out[name] = {"room": round(room, 1), "at": why, "torque": share(torque), "simulated": share(settled),
                     "beak_mm": round(beak), "stands": stands and rest < 0.05}
    return out


def reach() -> dict:
    """How far each motion goes, what stops it, and how hard the drives work at its end."""
    model, data = loaded()
    three = Posture(**E["posture"]["front_left_foot_free"])
    starts = {"": Posture(), "wide ": Posture(feet=WIDE)}
    out = {}
    ways = product(("up", "forward", "left", "lean", "bow", "twist"), (1, -1))
    for (label, start), (key, sign) in product(starts.items(), ways):
        far, why = furthest(key, sign, start)
        end = replace(start, **{key: far})
        torque, _, _ = M.best_split(model, data, end)
        settled, stands = M.settle(model, data, end)
        out[f"{label}{key} {'+' if sign > 0 else '-'}"] = {
            "far": round(far, 1), "stop": why, "torque": share(torque), "simulated": share(settled), "stands": stands}
    # the same with a shift that helps: the best over a coarse grid
    for key, sign in (("bow", 1), ("bow", -1), ("twist", 1)):
        shifts = [Posture(up=u, forward=f) for u in range(-60, 41, 10) for f in range(-60, 61, 10)]
        far, shift = max(((abs(furthest(key, sign, s)[0]), s) for s in shifts if allowed(s)), key=lambda b: b[0])
        out[f"{key} {'+' if sign > 0 else '-'} shifted"] = {"far": round(sign * far, 1), "up": shift.up,
                                                            "forward": shift.forward}
    # all six at once, each somewhere inside its range: how many of such mixtures can be reached
    keys, ends = zip(*E["posture"]["range"].items())
    mixed = np.random.default_rng(1).uniform(*np.array(ends, float).T, (4000, len(keys)))
    out["mixtures inside the range that can be reached"] = round(
        sum(allowed(Posture(**dict(zip(keys, map(float, m))))) for m in mixed) / len(mixed), 3)
    # one front foot in the air
    lift = {}
    for forward in (0, 40, 80, 120):
        ups = [u for u in range(5, 260, 1) if allowed(replace(three, feet={"fl": Step(forward=forward, up=u)}))]
        lift[forward] = max(ups, default=0)
    out["lifted foot, height by distance forward"] = lift
    low = {}
    for key, sign in (("forward", 1), ("forward", -1), ("outward", 1), ("outward", -1)):
        far = 0
        while allowed(replace(three, feet={"fl": replace(Step(up=10), **{key: sign * (far + 1)})})):
            far += 1
        low[f"{key} {'+' if sign > 0 else '-'}"] = far
    out["lifted foot, reach at 10 mm height"] = low
    torque, load, _ = M.best_split(model, data, replace(three, feet={"fl": Step(up=60)}))
    out["on three feet"] = {"torque": share(torque), "load_N": {k: round(v) for k, v in load.items()}}
    # how low the beak gets
    neck = E["joints"]["neck_pitch"]["range_deg"][1]
    lowest = None
    for up, forward, feet in product(range(-60, 41, 10), range(-60, 61, 10), ({}, WIDE)):
        start = Posture(up=up, forward=forward, feet=feet)
        if allowed(start):
            bow = furthest("bow", 1, start)[0]
            M.put(model, data, replace(start, bow=bow), {"neck_pitch": neck})
            height = M.lowest(model, data, "hollow_skull_equivalent")
            if lowest is None or height < lowest["mm"]:
                lowest = {"mm": round(height), "up": up, "forward": forward, "wide": bool(feet), "bow": round(bow, 1)}
    out["lowest beak"] = lowest
    M.put(model, data, Posture(), {"neck_pitch": neck})
    out["beak with only the neck"] = round(M.lowest(model, data, "hollow_skull_equivalent"))
    return out


def gestures() -> dict:
    model, data = loaded()
    return {n: {k: v if isinstance(v, bool) else round(v, 2) for k, v in M.play(model, data, keys).items()}
            for n, keys in M.gestures().items()}


def sleep() -> dict:
    """Sits as low as the software allows, then loses power. Friction of the drives without power is an assumption."""
    model, data = loaded()
    friction = {"X4": 0.2, "X6": 1.6}
    for actuator, drive in zip(M.ACTUATORS, M.DRIVES):
        j = model.joint(actuator).id
        model.jnt_range[j], model.jnt_limited[j] = np.radians(JOINTS[drive]["stop_deg"]), 1
        model.dof_frictionloss[model.jnt_dofadr[j]] = friction["X6" if "X6" in JOINTS[drive]["drive"] else "X4"]
    M.settle(model, data, Posture(up=-60), seconds=2.0)
    out = {"friction_Nm": friction, "height_mm": {"with power": round(1000 * data.qpos[2])}}
    for actuator in M.ACTUATORS:
        i = model.actuator(actuator).id
        model.actuator_gainprm[i], model.actuator_biasprm[i] = 0, 0
    fastest, step = 0.0, model.opt.timestep
    for i in range(int(3 / step)):
        mj.mj_step(model, data)
        fastest = min(fastest, data.qvel[2])
        for t in (0.1, 1.0, 3.0):
            if i == round(t / step) - 1:
                out["height_mm"][f"{t:g} s"] = round(1000 * data.qpos[2])
    turn = np.zeros(9)
    mj.mju_quat2Mat(turn, data.qpos[3:7])
    turn = turn.reshape(3, 3)
    box = E["room"]["voice"]["box"]
    corners = np.array(list(product(*box))) / 1000
    out["fastest_mps"] = round(-fastest, 2)
    out["nose_up_deg"] = round(math.degrees(math.asin(turn[2, 0])), 1)
    out["voice_above_floor_mm"] = round(1000 * float((data.body("chassis").xpos + corners @ turn.T)[:, 2].min()))
    return out


# --- head and tail ----------------------------------------------------------------------------------------------------

def _tilts() -> list[Posture]:
    """Level, and tipped by 15 degrees in eight directions."""
    ways = [math.radians(45 * i) for i in range(8)]
    return [Posture(), *(Posture(lean=15 * math.sin(w), bow=15 * math.cos(w)) for w in ways)]


def _level(data: mj.MjData, model: mj.MjModel, tilt: Posture, joints: dict[str, float]) -> None:
    """The trunk tipped, the legs anywhere: only head and tail are looked at."""
    data.qpos[:], data.qvel[:] = model.qpos0, 0
    mj.mju_mat2Quat(data.qpos[3:7], np.array(tilt.turn).ravel())
    for name, value in joints.items():
        data.joint(name).qpos[0] = math.radians(value)
    mj.mj_forward(model, data)


LIFTS = {"neck_pitch": -1, "jaw": -1, "tail_pitch": 1}     # which way the joint turns when it works against the weight


def _spring(name: str, angle: float, state: str = "full") -> tuple[float, float]:
    """Torque of the balance spring in the joint's positive direction, and the friction that goes with it."""
    b = E["balance"].get(name, {"friction": 0.0})
    b = b.get(state, b)
    if "spring" not in b:
        return 0.0, b["friction"]
    return LIFTS[name] * (b["spring"] + b["per_radian"] * math.radians(angle)), b["friction"]


def joints() -> dict:
    """What each joint of head and tail must give in its fastest gesture, at its worst angle, with the reserve used."""
    model, data = loaded(**FULL)
    whole = np.zeros((model.nv, model.nv))
    out = {}
    for name, joint in E["joints"].items():
        # The other joints of the neck, or of the tail, at both ends of their range. Lids and brows are too light to matter
        others = [n for n in E["joints"] if n != name and n.startswith(name[:4]) and n[:4] in ("neck", "tail")]
        (low, high), weight, inertia = joint["range_deg"], 0.0, 0.0
        for tilt, angle in product(_tilts(), np.linspace(low, high, 7)):
            for turned in product(*[E["joints"][n]["range_deg"] for n in others]):
                angles = {name: angle} | dict(zip(others, turned))
                if name in drawn():
                    holds, inertia = _drawn_joint(name, tilt, angles)
                else:
                    _level(data, model, tilt, angles)
                    holds = data.qfrc_bias[model.joint(name).dofadr[0]]     # what the joint must give to hold still
                weight = max(weight, abs(holds - _spring(name, angle)[0]))  # the spring gives a part of it
        if name not in drawn():
            dof = model.joint(name).dofadr[0]
            mj.mj_fullM(model, data, whole)
            inertia = float(whole[dof, dof])
        turn, seconds = joint["fastest"]
        acceleration = 5.77 * math.radians(turn) / seconds ** 2         # peak of a move with smooth ends
        friction = _spring(name, 0)[1]
        push = inertia * acceleration
        out[name] = {"speed": round(1.875 * turn / seconds), "inertia": round(inertia, 5),
                     "weight": round(weight, 3), "friction": friction, "push": round(push, 3),
                     "torque": round(weight + friction + push, 3)}
    return out


def balance() -> dict:
    """The spring that carries head and tail best: least mismatch over all angles with the body tipped by 15 degrees.

    Looking straight ahead. What is left when the head is turned aside too stands under joints, as weight.
    """
    from scipy.optimize import linprog

    from cad.body import arrangement
    from cad.head.calc import nod_spring
    drawn_spring = {"neck_pitch": lambda angle: nod_spring(angle)[0],
                    "tail_pitch": lambda angle: arrangement.spring(angle)["torque"]}
    out: dict = {}
    for name, (state, extra) in product(("neck_pitch", "tail_pitch"), (("today", {}), ("full", FULL))):
        model, data = loaded(**extra)
        dof = model.joint(name).dofadr[0]
        rows, right, off, coil = [], [], 0.0, 0.0
        ours = name in drawn() and state == "full"                          # the head of cad/head
        for bow, angle in product((-15, 0, 15), np.linspace(*E["joints"][name]["range_deg"], 28)):
            _level(data, model, Posture(bow=bow), {name: angle})
            holds = _drawn_joint(name, Posture(bow=bow), {name: angle})[0] if ours else float(data.qfrc_bias[dof])
            pull, t = LIFTS[name] * holds, math.radians(angle)
            rows += [[1, t, -1], [-1, -t, -1]]
            right += [pull, -pull]
            off = max(off, abs(pull - LIFTS[name] * _spring(name, angle, state)[0]))
            coil = max(coil, abs(pull - drawn_spring[name](angle)))
        best = linprog([0, 0, 1], A_ub=rows, b_ub=right, bounds=[(None, None)] * 3).x
        _level(data, model, Posture(), {})
        level = _drawn_joint(name, Posture(), {})[0] if ours else float(data.qfrc_bias[dof])
        out[f"{name} {state}"] = {
            "level": round(abs(level), 3),
            "least": round(min(right[::2]), 3), "most": round(max(right[::2]), 3),
            "best_spring": [round(float(v), 3) for v in best[:2]], "best_mismatch": round(float(best[2]), 3),
            "mismatch": round(off, 3), "friction": _spring(name, 0, state)[1]}
        if state == "full":
            out[f"{name} {state}"]["coil_spring"] = round(coil, 3)      # the same with the spring that is drawn
    return out


def pinch() -> dict:
    """Where head, jaw and tail can pinch a finger, and how hard."""
    from cad.body import pinch as program
    return program.record()


# --- mass -------------------------------------------------------------------------------------------------------------

def _still_poses() -> dict[str, Posture]:
    three = Posture(**E["posture"]["front_left_foot_free"], feet={"fl": Step(up=60)})
    return {"standing": Posture(), "bow": M.posture_of(E["poses"]["greeting_bow"]),
            "look up": M.posture_of(E["poses"]["look_up"]), "crouch": Posture(up=-62), "three feet": three}


def still() -> dict:
    """Kilograms added at one place until the first leg drive reaches its continuous torque, or the robot tips."""
    out: dict = {"full": {}}
    for name, posture in _still_poses().items():
        torque, _, rest = M.best_split(*loaded(**FULL), posture)
        out["full"][name] = share(torque) if rest < 0.05 else None
    for place in PLACES:
        out[place] = {}
        for name, posture in _still_poses().items():
            low, high = 0.0, 16.0
            for _ in range(8):
                middle = (low + high) / 2
                torque, _, rest = M.best_split(*loaded(**{place: middle}), posture)
                low, high = (middle, high) if share(torque) <= 1 and rest < 0.05 else (low, middle)
            out[place][name] = round(low, 1) if low < 15.9 else "over 16"
    return out


class Loaded:
    """Hands the gait simulation of validation60 our model instead of its own."""

    advance = 0.0

    def __init__(self, extra: dict[str, float]) -> None:
        self.extra = extra

    def model(self, case, gait) -> mj.MjModel:
        from hardware.triceratops_build.validation60.trials import model_xml
        root = ET.fromstring(model_xml(case, gait))
        add_mass(root, self.extra)
        for name in ("neck_pitch", "neck_yaw", "tail_yaw", "tail_pitch"):   # the legs are judged here, not these servos
            root.find(f'.//position[@name="{name}"]').set("forcerange", "-6 6")
        return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))

    def controls(self, t, blend) -> np.ndarray:
        return np.radians([-0.65, 0, 0, 1.05])                          # head and tail held still


GAITS = ("walk", "brisk", "trot")
# Zero points of the leg drives: exact, or a pattern of errors. The worst of twelve for brisk walk and trot come first.
SEEDS = (None, 27, 5, 9)
MORE_SEEDS = (*SEEDS, 1, 2, 3, 4, 6, 7, 8, 10)                          # for the loads in the table of the document
LADDER = {"head": (1, 2, 3), "tail": (0.5, 1, 1.5), "back": (1, 2.5, 4), "front": (1, 2.5, 4)}      # kg added


def _walk(job: tuple) -> dict:
    from hardware.triceratops_build.validation60.trials import Case, trial
    extra, gait, seed = job
    run = trial(Case("design", seed=seed), gait, performance=Loaded(extra))
    use = None if run["fell"] else round(run["rms_fraction"], 3)
    return {"use": use, "joint": run.get("rms_joint"), "kg": run["mass_kg"]}


def walking() -> dict:
    """Hottest leg drive as a share of its continuous torque: three gaits, twelve runs each, four on the ladder."""
    loads = {"nothing": {}, "the whole reserve": FULL, "only head and front": {k: FULL[k] for k in ("head", "front")},
             "only tail and back": {k: FULL[k] for k in ("tail", "back")}}
    loads |= {f"{place} {kg:g}": {place: kg} for place, steps in LADDER.items() for kg in steps}
    main_loads = list(loads)[:4]
    seeds = {name: MORE_SEEDS if name in main_loads else SEEDS for name in loads}
    jobs = [(extra, gait, seed) for name, extra in loads.items() for gait in GAITS for seed in seeds[name]]
    with ProcessPoolExecutor(2) as pool:
        runs = iter(list(pool.map(_walk, jobs)))
    out: dict = {"runs": {}}
    for name, extra in loads.items():
        found = {gait: [next(runs) for _ in seeds[name]] for gait in GAITS}
        out["runs"][name] = {gait: [r["use"] for r in rs] for gait, rs in found.items()}
        if name in main_loads:
            out["runs"][name] |= {"kg": round(found["walk"][0]["kg"], 2), "center_mm": center(*loaded(**extra))}
    out["limit_kg"] = limits(out["runs"])
    return out


def limits(runs: dict) -> dict:
    """place -> gait -> added mass at which the first leg drive gets too hot, in the worst run of SEEDS."""
    out: dict = {}
    for place, steps in LADDER.items():
        out[place] = {}
        for gait in GAITS:
            points = [(0.0, "nothing")] + [(float(kg), f"{place} {kg:g}") for kg in steps]
            worst = [(kg, max(9 if u is None else u for u in runs[n][gait][:len(SEEDS)])) for kg, n in points]
            limit = next((a + (b - a) * (1 - u) / (v - u) for (a, u), (b, v) in zip(worst, worst[1:]) if u <= 1 < v),
                         None)
            out[place][gait] = f"over {steps[-1]:g}" if limit is None else round(limit, 1)
    return out


# --- how hard head and tail pull at their feet ------------------------------------------------------------------------

def add_scales(root: ET.Element) -> None:
    """Puts a scale for force and torque between trunk and head and between trunk and tail, in the ports' faces."""
    chassis, sensors = root.find('.//body[@name="chassis"]'), root.find("sensor")
    contact = root.find("contact") if root.find("contact") is not None else ET.SubElement(root, "contact")
    for port, name in (("neck", "head"), ("tail", "tail")):
        module = chassis.find(f'body[@name="{name}"]')
        at = np.array(E["ports"]["places"][port]["at"]) / 1000
        foot = ET.Element("body", name=f"{port}_foot", pos=" ".join(map(str, at)))
        ET.SubElement(foot, "site", name=f"{port}_foot")
        chassis.insert(list(chassis).index(module), foot)
        chassis.remove(module)
        module.set("pos", " ".join(f"{v:.6f}" for v in np.array(module.get("pos").split(), float) - at))
        foot.append(module)
        ET.SubElement(contact, "exclude", body1="chassis", body2=name)     # it no longer is the trunk's own child
        for kind in ("force", "torque"):
            ET.SubElement(sensors, kind, name=f"{port}_{kind}", site=f"{port}_foot")


def restless(t: float) -> dict[str, float]:
    """Head and tail swing to and fro without a rest, each joint as fast as expression.yaml plans. In degrees."""
    out = {}
    for name in ("neck_pitch", "neck_yaw", "neck_roll", "tail_yaw", "tail_pitch"):
        (turn, seconds), (low, high) = E["joints"][name]["fastest"], E["joints"][name]["range_deg"]
        middle, phase = (low + high) / 2, t % (2 * seconds + 0.4)               # there, 0.2 s of rest, back, rest
        way = M.ease(phase / seconds) - M.ease((phase - seconds - 0.2) / seconds)
        out[name] = middle + turn * (way - 0.5)
    return out


def strong(root: ET.Element, stiff: bool) -> list[str]:
    """Servos of head and tail that never give up, so that nothing hides what they need. Returns their names.

    They follow with the gains of the training model, 5 to 8 Nm per radian: about what the maker's settings give an
    XC430 (calculated). stiff: many times that, for somebody who turns the gains up. It pulls hardest.
    """
    servos = list(root.find("actuator"))[12:]
    for servo in servos:
        servo.set("forcerange", "-6 6")
        if stiff:
            servo.set("kp", "60")
            servo.set("kv", "0.7")
    return [servo.get("name") for servo in servos]


class Restless(Loaded):
    """The same for the gait simulation."""

    def __init__(self, extra: dict[str, float], stiff: bool) -> None:
        super().__init__(extra)
        self.stiff = stiff

    def model(self, case, gait) -> mj.MjModel:
        from hardware.triceratops_build.validation60.trials import model_xml
        root = ET.fromstring(model_xml(case, gait))
        M.change_joints(root)
        add_mass(root, self.extra)
        put_drawn_head(root)
        add_scales(root)
        self.names = strong(root, self.stiff)
        return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))

    def controls(self, t, blend) -> np.ndarray:
        now = restless(t)
        return np.radians([now[n] for n in self.names])


class Pull:
    """Remembers the hardest pull at the two ports, and what each joint must give beyond the spring of `balance`."""

    def __init__(self) -> None:
        self.most: dict[str, float] = {}

    def read(self, model: mj.MjModel, data: mj.MjData) -> None:
        now = {f"{port}_{unit}": float(np.linalg.norm(data.sensor(f"{port}_{kind}").data))
               for port in ("neck", "tail") for kind, unit in (("torque", "Nm"), ("force", "N"))}
        for name in restless(0):
            dof, angle = model.joint(name).dofadr[0], math.degrees(data.joint(name).qpos[0])
            now[name] = abs(data.qfrc_actuator[dof] + data.qfrc_passive[dof] - _spring(name, angle)[0])
        for key, value in now.items():
            self.most[key] = max(self.most.get(key, 0.0), float(value))


def _walk_restless(job: tuple) -> tuple:
    """One walk with head and tail moving. The commands to them change every millisecond, like a servo's own path."""
    from hardware.triceratops_build.validation60.trials import Case, trial
    gait, seed, stiff = job
    case, way, pull = Case("design", seed=seed), Restless(ELSEWHERE, stiff), Pull()

    def each(i: int, model: mj.MjModel, data: mj.MjData) -> None:
        data.ctrl[12:] = way.controls((i + 1) * model.opt.timestep - case.delay, 1.0)      # as late as the leg commands
        if i * model.opt.timestep > 1:
            pull.read(model, data)
    fell = bool(trial(case, gait, performance=way, capture=each)["fell"])
    return gait, fell, pull.most


def tipping() -> dict:
    """A sideways pull at the top of the frill: when it tips the standing robot, and when the breakaway lets go."""
    from cad.body import room
    port, torque = E["ports"]["places"]["neck"]["at"], E["ports"]["breakaway"]["torque"]
    skull = np.array(room.shapes("head")["skull"].bounding_box())
    top = room.shapes("head")["frill"].bounding_box()[5]                            # above the chassis origin, in mm
    foot = 1000 * abs(ROBOT["legs"]["fl"]["hip"][1]) + 1000 * ROBOT["geometry"]["leg_plane_offset"]
    pull = loaded()[0].body_mass.sum() * 9.81 * foot / (top + 1000 * ROBOT["chassis"]["origin_height"])
    return {"pull_N": round(pull, 1), "at_port_Nm": round(pull * (top - port[2]) / 1000, 1),
            "lets_go_at_frill_N": round(1000 * torque / (top - port[2]), 1),
            "lets_go_at_beak_N": round(1000 * torque / (skull[3] - port[0]), 1)}


def _moving(stiff: bool) -> dict:
    root = ET.fromstring(M.xml())
    add_mass(root, ELSEWHERE)
    put_drawn_head(root)
    add_scales(root)
    strong(root, stiff)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    out: dict = {}
    for name, keys in M.gestures().items():
        pull = Pull()

        def each(t: float) -> None:
            if t > 0.05:
                pull.read(model, data)
            for joint, angle in restless(t).items():
                data.actuator(joint).ctrl[0] = math.radians(angle)
        M.play(model, data, keys, after=2.0, joints=restless(0), each=each)
        out[name] = pull.most
    with ProcessPoolExecutor(2) as pool:
        for gait, fell, most in pool.map(_walk_restless, product(GAITS, (None, 27, 5, 1), (stiff,))):
            known = out.setdefault(gait, {"fell": False})
            known["fell"] = known["fell"] or fell
            for key, value in most.items():
                known[key] = max(known.get(key, 0.0), value)
    return {n: {k: v if isinstance(v, bool) else round(v, 2) for k, v in found.items()} for n, found in out.items()}


def feet() -> dict:
    """The hardest pull at the feet of neck and tail, and at their joints, while nothing goes wrong. Reserve used."""
    return {"moving": _moving(False), "moving, stiff servos": _moving(True), "tipping": tipping()}


PARTS = {f.__name__: f for f in (poses, reach, gestures, sleep, joints, balance, pinch, still, walking, feet)}


def main() -> None:
    known = json.loads(FILE.read_text()) if FILE.exists() else {}
    for name in sys.argv[1:] or PARTS:
        known[name] = PARTS[name]()
        print(name, json.dumps(known[name], indent=1, ensure_ascii=False)[:6000])
        FILE.write_text(json.dumps({k: known[k] for k in PARTS if k in known}, indent=1, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
