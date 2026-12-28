# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The training model of the robot, posed by our own inverse kinematics: how hard the drives work in a pose or gesture.

    python -m cad.body.model            prints every pose and gesture of robot/expression.yaml (about a minute)

The model is the one in hardware/triceratops_build/validation60, which rebuilds the training model from files of this
repository. Its head cannot tilt and moves less than expression.yaml plans, so joints and ranges are changed here. Needs
mujoco and scipy.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections.abc import Callable
from dataclasses import replace

import mujoco as mj
import numpy as np

from cad.body.posture import JOINTS, LEGS, ROBOT, Leg, Posture, Step, expression, solve, tightest

E = expression()
LONG = {"fl": "left_fore", "fr": "right_fore", "rl": "left_hind", "rr": "right_hind"}
KINDS = ("roll", "pitch", "flexion")
DRIVES = [f"{leg}_{kind}" for leg in LEGS for kind in KINDS]            # names of robot.yaml
ACTUATORS = [f"{LONG[leg]}_{kind}" for leg in LEGS for kind in KINDS]   # the same, as the model calls them
STEADY = np.array([JOINTS[n]["torque_rms"] for n in DRIVES])
LIMIT = np.array([JOINTS[n]["torque_limit"] for n in DRIVES])
SPEED = np.array([ROBOT["drives"][JOINTS[n]["drive"]]["speed_limit_rpm"] * math.pi / 30 for n in DRIVES])
KP, KD = (ROBOT["control"]["gains"]["stand"][k] for k in ("kp", "kd"))


# --- model ------------------------------------------------------------------------------------------------------------

def xml(ours: bool = True, plain=None) -> str:
    """The training model as text. ours: with the joints of expression.yaml. plain: another function that writes it."""
    from hardware.triceratops_build.validation60.expression import NOMINAL, expressive_xml
    from hardware.triceratops_build.validation60.trials import GAITS
    root = ET.fromstring((plain or expressive_xml)(NOMINAL, GAITS["stand"]))
    if ours:
        change_joints(root)
    return ET.tostring(root, encoding="unicode")


def change_joints(root: ET.Element) -> None:
    """Adds neck_roll with a servo like the one for yaw, and gives head and tail the ranges of expression.yaml."""
    head, servos = root.find('.//body[@name="head_yaw"]'), root.find("actuator")
    yaw = head.find('joint[@name="neck_yaw"]')
    in_degrees = abs(float(yaw.get("range").split()[1])) > 3
    roll = ET.Element("joint", dict(yaw.attrib), name="neck_roll")
    roll.set("axis", " ".join(map(str, E["joints"]["neck_roll"]["axis"])))
    roll.set("pos", f"0 0 {(E['joints']['neck_roll']['at'][2] - E['joints']['neck_yaw']['at'][2]) / 1000}")
    head.insert(list(head).index(yaw) + 1, roll)
    servo = dict(servos.find('position[@name="neck_yaw"]').attrib)
    ET.SubElement(servos, "position", servo, name="neck_roll", joint="neck_roll")
    for name in ("neck_pitch", "neck_yaw", "neck_roll", "tail_yaw", "tail_pitch"):
        low, high = E["joints"][name]["range_deg"]
        in_radians = f"{math.radians(low)} {math.radians(high)}"
        root.find(f'.//joint[@name="{name}"]').set("range", f"{low} {high}" if in_degrees else in_radians)
        servos.find(f'position[@name="{name}"]').set("ctrlrange", in_radians)


def build(ours: bool = True) -> mj.MjModel:
    return mj.MjModel.from_xml_string(xml(ours))


# --- poses ------------------------------------------------------------------------------------------------------------

def posture_of(pose: dict) -> Posture:
    """One entry of `poses` in expression.yaml."""
    feet: dict[str, Step] = {}
    for name, step in pose.get("feet", {}).items():
        feet |= {leg: Step(**step) for leg in (LEGS if name == "all" else [name])}
    return Posture(**pose["body"], feet=feet)


OLD_LID = (-3.0, 50.0)          # a lid of the training model from wide open to shut, in degrees


def as_trained(joints: dict[str, float]) -> dict[str, float]:
    """The same face for the training model. Its lids turn less far than those of cad/head, and it has no brows."""
    out = {}
    for name, angle in joints.items():
        if name.endswith("lid"):
            low, high = E["joints"][name]["range_deg"]
            angle = OLD_LID[0] + (OLD_LID[1] - OLD_LID[0]) * (angle - low) / (high - low)
        if not name.endswith("brow"):
            out[name] = angle
    return out


def put(model: mj.MjModel, data: mj.MjData, posture: Posture, joints: dict[str, float] | None = None,
        legs: dict[str, Leg] | None = None) -> None:
    """Places the model in a pose, at rest. joints: head and tail in degrees, as in expression.yaml."""
    data.qpos[:], data.qvel[:] = model.qpos0, 0
    data.qpos[:3] = posture.origin
    mj.mju_mat2Quat(data.qpos[3:7], np.array(posture.turn).ravel())
    for name, leg in (legs or solve(posture)).items():
        for kind in (*KINDS, "ankle"):
            hangs = kind == "ankle" and posture.feet.get(name, Step()).up > 0
            data.joint(f"{LONG[name]}_{kind}").qpos[0] = 0.0 if hangs else math.radians(getattr(leg, kind))
    for name, value in as_trained(joints or {}).items():
        data.joint(name).qpos[0] = math.radians(value)
    mj.mj_forward(model, data)


def lowest(model: mj.MjModel, data: mj.MjData, geom: str) -> float:
    """Height of the lowest corner of a mesh above the floor, in millimeters."""
    g = model.geom(geom)
    k = g.dataid[0]
    corners = model.mesh_vert[model.mesh_vertadr[k]:model.mesh_vertadr[k] + model.mesh_vertnum[k]]
    return float(1000 * (data.geom_xpos[g.id] + corners @ data.geom_xmat[g.id].reshape(3, 3).T)[:, 2].min())


# --- torque -----------------------------------------------------------------------------------------------------------

def best_split(model: mj.MjModel, data: mj.MjData, posture: Posture, joints: dict | None = None,
               friction: float = 0.5) -> tuple[np.ndarray, dict[str, float], float]:
    """Drive torques with the forces on the feet shared out so that the drives stay as cool as they can.

    Returns the torques, the load on each foot, and what is left over: near zero if the robot can stand like this.
    """
    from scipy.optimize import nnls
    legs = solve(posture)
    put(model, data, posture, joints, legs)
    need = data.qfrc_bias - data.qfrc_passive
    dofs = np.array([model.joint(a).dofadr[0] for a in ACTUATORS])
    standing = [n for n in LEGS if posture.feet.get(n, Step()).up <= 0]
    columns, owners = [], []
    for name in standing:
        body = model.body(f"{LONG[name]}_foot").id
        for along in (-0.02, 0.02):
            jacobian = np.zeros((3, model.nv))
            mj.mj_jac(model, data, jacobian, None,
                      np.array(legs[name].contact) + along * np.array(legs[name].heading), body)
            for a in np.arange(8) * math.pi / 4:
                columns.append(jacobian.T @ np.array([friction * math.cos(a), friction * math.sin(a), 1.0]))
                owners.append(name)
    push = np.array(columns).T
    must = [*range(6), *(model.joint(f"{LONG[n]}_ankle").dofadr[0] for n in standing)]
    heavy = 1e4                         # these rows have to be met, the others are only made small
    forces, _ = nnls(np.vstack([push[must] * heavy, push[dofs] / STEADY[:, None]]),
                     np.concatenate([need[must] * heavy, need[dofs] / STEADY]), maxiter=5000)
    torque = need[dofs] - push[dofs] @ forces
    load = {n: sum(f for f, o in zip(forces, owners) if o == n) for n in LEGS}
    return torque, load, float(np.abs(need[must] - push[must] @ forces).max())


def _command(model: mj.MjModel, data: mj.MjData, joints: dict[str, float]) -> None:
    joints = as_trained(joints)
    for i in range(model.nu):
        name = model.actuator(i).name
        if name in joints:
            data.ctrl[i] = math.radians(joints[name])


def _follow(keys: list[tuple[Posture, float]], t: float) -> np.ndarray:
    """Drive angles at the time t on a path through (posture, seconds to get there). After its end they stay."""
    for (a, _), (b, span) in zip(keys, keys[1:]):
        if t <= span:
            break
        t -= span
    else:
        t = span
    legs = solve(_between(a, b, ease(t / span)))
    return np.radians([getattr(legs[n.split("_")[0]], n.split("_")[1]) for n in DRIVES])


def settle(model: mj.MjModel, data: mj.MjData, posture: Posture, joints: dict | None = None,
           seconds: float = 3.0) -> tuple[np.ndarray, bool]:
    """Moves the simulated robot from its stand into the pose and lets it hold, with the standing gains.

    Returns the torques at the end, and whether it stands. The way matters: planted feet keep some of the push against
    each other that the move leaves behind. A foot that leaves the floor does so after the body has moved.
    """
    planted = {n: s for n, s in posture.feet.items() if s.up <= 0}
    keys = [(Posture(feet=planted), 0.0), (replace(posture, feet=planted), 1.0)]
    if planted != posture.feet:
        keys.append((posture, 0.5))
    put(model, data, keys[0][0], joints)
    data.ctrl[:] = 0
    _command(model, data, joints or {})
    drives, moving = [model.actuator(a).id for a in ACTUATORS], sum(span for _, span in keys)
    for i in range(int((moving + seconds) / model.opt.timestep)):
        if i % 4 == 0:
            data.ctrl[drives] = _follow(keys, i * model.opt.timestep)
        mj.mj_step(model, data)
    return np.array([data.actuator(a).force[0] for a in ACTUATORS]), bool(data.qpos[2] > posture.origin[2] - 0.05)


# --- gestures ---------------------------------------------------------------------------------------------------------

def _between(a: Posture, b: Posture, s: float) -> Posture:
    def mix(x, y, names):
        return {k: getattr(x, k) + s * (getattr(y, k) - getattr(x, k)) for k in names}
    feet = {n: Step(**mix(a.feet.get(n, Step()), b.feet.get(n, Step()), ("forward", "outward", "up"))) for n in LEGS}
    return Posture(**mix(a, b, ("forward", "left", "up", "lean", "bow", "twist")), feet=feet)


def ease(u: float) -> float:
    """From 0 to 1 with a smooth start and end."""
    u = min(1.0, max(0.0, u))
    return u ** 3 * (10 - 15 * u + 6 * u * u)


def play(model: mj.MjModel, data: mj.MjData, keys: list[tuple[Posture, float]], after: float = 0.8,
         joints: dict[str, float] | None = None, each: Callable[[float], None] | None = None) -> dict[str, float]:
    """Moves through (posture, seconds to get there) and returns the hardest moment, as shares of the limits.

    Each leg follows the path with the standing gains and a smooth start and end, like the firmware does. joints: head
    and tail at the start, in degrees. each: called in every step with the time.
    """
    settle(model, data, keys[0][0], joints, seconds=1.0)
    dt, every = model.opt.timestep, 4
    start = {n: data.geom(f"{LONG[n]}_sole").xpos[:2].copy() for n in LEGS}
    torque, speed, squares = np.zeros(12), np.zeros(12), np.zeros(12)
    steps = int((sum(s for _, s in keys) + after) / dt)
    for i in range(steps):
        if i % every == 0:
            now, soon = _follow(keys, i * dt), _follow(keys, i * dt + 1e-3)
            for actuator, value in zip(ACTUATORS, now + KD / KP * (soon - now) / 1e-3):
                data.actuator(actuator).ctrl[0] = value
        if each:
            each(i * dt)
        mj.mj_step(model, data)
        force = np.array([data.actuator(a).force[0] for a in ACTUATORS])
        torque = np.maximum(torque, abs(force))
        speed = np.maximum(speed, [abs(data.joint(a).qvel[0]) for a in ACTUATORS])
        squares += force ** 2
    still = [n for n in LEGS if keys[0][0].feet.get(n) == keys[-1][0].feet.get(n) and all(
        k.feet.get(n, Step()).up == 0 for k, _ in keys)]
    slip = max(float(np.linalg.norm(data.geom(f"{LONG[n]}_sole").xpos[:2] - start[n])) for n in still)
    return {"torque": float((torque / LIMIT).max()), "speed": float((speed / SPEED).max()),
            "steady": float((np.sqrt(squares / steps) / STEADY).max()), "slip_mm": 1000 * slip,
            "stands": bool(data.qpos[2] > keys[-1][0].origin[2] - 0.05)}


def gestures() -> dict[str, list[tuple[Posture, float]]]:
    """The gestures behind `posture.time` in expression.yaml, each as fast as it stands there."""
    t = E["posture"]["time"]
    stand, three = Posture(), Posture(**E["posture"]["front_left_foot_free"])
    lifted = replace(three, feet={"fl": Step(up=60)})
    def foot(forward, up):
        return replace(three, feet={"fl": Step(forward=forward, up=up)})
    return {
        "startle": [(stand, 0), (Posture(up=-24, forward=-55, bow=-7), t["startle"])],
        "bow": [(stand, 0), (posture_of(E["poses"]["greeting_bow"]), t["bow"])],
        "shift_to_three_feet": [(stand, 0), (three, t["shift_to_three_feet"]), (lifted, 0.3)],
        "stomp": [(three, 0), (lifted, 0.3), (lifted, 0.2), (three, t["stomp"])],
        "scrape": [(three, 0), (foot(60, 45), 0.4), (foot(60, 8), 0.15), (foot(-60, 8), t["scrape"]),
                   (foot(60, 45), 0.35)],
        "breathe": [(Posture(up=-t["breath_mm"]), 0), (Posture(up=t["breath_mm"]), t["breathe"] / 2),
                    (Posture(up=-t["breath_mm"]), t["breathe"] / 2)]}


def main() -> None:
    model = build()
    data = mj.MjData(model)
    print("Room to the nearest limit, hottest drive (best split, simulated) as a share of its continuous torque, beak")
    for name, pose in E["poses"].items():
        posture, joints = posture_of(pose), pose["joints"]
        why, room = tightest(posture)
        torque, _, rest = best_split(model, data, posture, joints)
        beak = lowest(model, data, "hollow_skull_equivalent")
        simulated, stands = settle(model, data, posture, joints)
        fall, use = "" if stands and rest < 0.05 else "  FALLS", [abs(v / STEADY).max() for v in (torque, simulated)]
        print(f"{name:14s} {room:4.1f} at {why:20s} {use[0]:.2f} {use[1]:.2f} {beak:4.0f} mm{fall}")
    for name, keys in gestures().items():
        print(name, {k: round(v, 2) for k, v in play(model, data, keys).items()})


if __name__ == "__main__":
    main()
