# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Writes CHANGES.md: what the robot weighs, and what separates this model from the training model of December, and why.

    python -m simulation.changes            writes it
    python -m simulation.changes --check    only says whether it is up to date

Both models are compiled by MuJoCo and compared name by name. A difference without a line in WHY stops the program, so
nothing changes behind your back.
"""

from __future__ import annotations

import re
import sys
import textwrap
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from robot.definition import load
from robot.generators import mujoco_model
from simulation import december
from simulation.poses import EXPRESSION, GESTURES, JOINTS, load_model, planned, whole_reserve
from simulation.view import held

ROOT = Path(__file__).resolve().parents[1]
FILE = Path(__file__).with_name("CHANGES.md")
AIMS = Path(__file__).with_name("trunk_aims.yaml")
TRUNKS = Path(__file__).with_name("to_main") / "measure/trunks.yaml"        # with other parts than those aims

# Everything that may differ, as "kind name field", and the reason. The first line that fits counts.
WHY = [
    (r"mass torso", "The four hip modules of [cad/leg](../cad/leg/README.md) instead of the December roll drives with "
                    "their booms and plates, the camera in the chest, and another allowance or aim for what is not "
                    "drawn (see above)"),
    (r"mass f[lr]_(upper|lower)_link", "Derived from the drawn hind leg: its parts with the front's lengths and the "
                                       "X6. The front leg itself is not drawn"),
    (r"mass (fl|fr|rl|rr)_", "The drawn leg in the place of December's tubes: plates, walls, screws, bearings, stops, "
                             "guards"),
    (r"mass head$", "Half of the neck's hub moved on to `head_yaw`"),
    (r"mass head_yaw", "Only the middle stage of the neck. The skull hangs on the new `head_roll`"),
    (r"mass head_roll", "New: the skull with horns and frill, which hung on `head_yaw` before"),
    (r"mass (left|right)_brow", "New: moving brows (D78). The ridge only"),
    (r"mass reserve_", "New: 0 until somebody sets it. The most it may carry stands above"),
    (r"joint (fl|fr|rl|rr)_roll stops", "At -18° left and right feet could meet (A9 in the decision log)"),
    (r"joint (fl|fr|rl|rr)_\w+ commands$", "The software limit: the firmware refuses more"),
    (r"joint \w+ commands$", "The most that a program may ask for (`range_deg` in expression.yaml)"),
    (r"joint (fl|fr|rl|rr)_\w+ torque at", "The rubber of the stops, as calculated in cad/leg/strength.py"),
    (r"joint (fl|fr|rl|rr)_(roll|pitch|flexion) (armature|torque)$",
     "Another drive, or another torque limit ([robot.yaml](../robot/robot.yaml))"),
    (r"joint (fl|fr|rl|rr)_ankle damping", "The December review's advice. Nobody has measured it"),
    (r"joint neck_roll", "New: the head tilts (D77)"),
    (r"joint (left|right)_brow", "New: moving brows (D78)"),
    (r"joint \w+ stops", "Planned range of head and tail ([expression.yaml](../robot/expression.yaml))"),
    (r"joint \w+ (friction|spring)", "What keeps head and tail in place without power (`balance` in expression.yaml)"),
    (r"joint (left|right)_lid torque", "Another servo, limited to 0.6 A"),
    (r"joint \w+ torque", "What the slip clutch lets through (`ports.clutch` in expression.yaml)"),
    (r"shape \w+_roll_stator", "As drawn: the drive sits further out on the hip module"),
    (r"shape \w+_pitch_stator", "As drawn: closer to the roll axis"),
    (r"shape \w+_flexion_stator", "Outside the thigh (D76), with its bumper"),
    (r"shape \w+_(upper|lower)_strut", "The real width of the drawn link instead of a thin tube"),
    (r"shape \w+_hip_carrier", "New: spine, bulkhead and plate of the hip module"),
    (r"shape \w+_shoulder_yoke", "New: the yoke can be touched"),
    (r"shape \w+_sole", "Another sole (`rubber` in [bodies.yaml](../robot/bodies.yaml))"),
    (r"place oak_d_lite_rgb", "On the trunk the neck was in its way. Now it has its place in the chest"),
]
LEGS = {"fl": "front", "fr": "front", "rl": "hind", "rr": "hind"}


def why(what: str) -> str:
    for pattern, reason in WHY:
        if re.match(pattern, what):
            return reason
    raise SystemExit(f"Nobody has said why this is different from the training model: {what}\n"
                     "Is it meant? Then add a line to WHY in simulation/changes.py.")


def table(head: str, rows: list[tuple[str, ...]]) -> str:
    """Markdown. Rows that differ only in their first column become one."""
    merged: dict[tuple[str, ...], list[str]] = {}
    for name, *rest in rows:
        merged.setdefault(tuple(rest), []).append(f"`{name}`")
    return "\n".join([head, "|" + " --- |" * (head.count("|") - 1)]
                     + [f"| {', '.join(names)} | {' | '.join(rest)} |" for rest, names in merged.items()])


def short(names: list[str]) -> str:
    """fl_roll, fr_roll, neck_yaw -> front legs: roll; neck_yaw"""
    where: dict[str, set[str]] = {}
    for n in names:
        leg, _, kind = n.partition("_")
        where.setdefault(kind if leg in ("fl", "fr", "rl", "rr") else "", set()).add(leg if kind and leg in LEGS else n)
    words = [f"{'all' if len(legs) == 4 else LEGS[min(legs)]} legs: {kind}" for kind, legs in where.items() if kind]
    return "; ".join(words + sorted(where.get("", ())))


def few(values, digits: int = 1) -> str:
    return ", ".join(f"{round(float(v), digits) + 0.0:g}" for v in np.atleast_1d(values))


class Side:
    """One of the two models, with everything by name and the right side told as if it were the left one."""

    def __init__(self, model: mj.MjModel, rubber: dict | None = None):
        self.m, self.rubber = model, rubber
        m = model
        self.bodies = {m.body(i).name: i for i in range(1, m.nbody)}
        self.joints = {m.joint(i).name: i for i in range(m.njnt) if m.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE}
        self.geoms = {m.geom(i).name: i for i in range(m.ngeom)}
        self.sensors = [m.sensor(i).name for i in range(m.nsensor)]
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        self.places = {get(i).name: at[i] - d.qpos[:3] for get, at, count in
                       ((m.site, d.site_xpos, m.nsite), (m.camera, d.cam_xpos, m.ncam)) for i in range(count)}

    @staticmethod
    def left(name: str, place: np.ndarray) -> np.ndarray:
        return place * [1, -1 if name.startswith(("fr_", "rr_", "right_")) else 1, 1]

    def body(self, name: str) -> tuple[str, str]:
        if name not in self.bodies:
            return "", ""
        i = self.bodies[name]
        return f"{self.m.body_mass[i]:.3f}", few(1000 * self.left(name, self.m.body_ipos[i]))

    def joint(self, name: str) -> dict[str, str]:
        """What can be read off one joint, in words. Angles in degrees."""
        if name not in self.joints:
            return {}
        m, i = self.m, self.joints[name]
        dof, spring = m.jnt_dofadr[i], m.qpos_spring[m.jnt_qposadr[i]]
        out = {"stops": f"{few(np.degrees(m.jnt_range[i]))}", "friction": f"{m.dof_frictionloss[dof]:.3g} N·m",
               "damping": f"{m.dof_damping[dof]:.3g} N·m·s/rad", "armature": f"{m.dof_armature[dof]:.4g} kg·m²"}
        if m.jnt_stiffness[i]:
            out["spring"] = f"{m.jnt_stiffness[i] * spring:+.3g} N·m at zero, {-m.jnt_stiffness[i]:.3g} N·m per rad"
            if name.endswith("_ankle"):
                out["spring"] = f"{m.jnt_stiffness[i]:.4g} N·m/rad"
        if m.jnt_solref[i][0] < 0:
            out["torque at 3.5 to 4° beyond the stop"] = f"{self.rubber[name[3:]]:g} N·m"
        for k in range(m.nu):
            if m.actuator_trnid[k][0] == i:
                out |= {"commands": few(np.degrees(m.actuator_ctrlrange[k])),
                        "torque": f"{m.actuator_forcerange[k][1]:.3g} N·m",
                        "gains": f"{m.actuator_gainprm[k][0]:g} N·m/rad, {-m.actuator_biasprm[k][2]:g} N·m·s/rad"}
        return out

    def shape(self, name: str) -> str:
        """A contact shape in words, millimeters, from the origin of its body."""
        i = self.geoms.get(name)
        if i is None or not self.m.geom_contype[i]:
            return ""
        size, at = 1000 * self.m.geom_size[i], few(1000 * self.left(name, self.m.geom_pos[i]), 0)
        kind = mj.mjtGeom(self.m.geom_type[i])
        if kind in (mj.mjtGeom.mjGEOM_CAPSULE, mj.mjtGeom.mjGEOM_CYLINDER):
            word = "round" if kind == mj.mjtGeom.mjGEOM_CAPSULE else "cylinder"
            soft = f", contact {few(self.m.geom_solref[i], 4)}; {few(self.m.geom_solimp[i][:3], 4)}"
            return (f"{word} {2 * size[0]:.0f} thick, {2 * size[1]:.0f} long, at {at}"
                    + (soft if name.endswith("_sole") else ""))
        if kind == mj.mjtGeom.mjGEOM_MESH:
            return "mesh"
        return f"{' × '.join(f'{2 * v:.0f}' for v in size)}, at {at}"


def balance(b: dict) -> list[str]:
    """Does the center of mass lie where expression.yaml wants it, however full the reserve is?"""
    low, high = EXPRESSION["mass"]["center_ahead"]
    at = {name: 1000 * b[case]["center"][0] for name, case in (
        ("empty", "empty"), ("with the planned parts", "with_planned"), ("with the whole reserve", "with_reserve"))}
    good = [name for name, mm in at.items() if low <= round(mm) <= high]
    off = [f"{name} it lies at {mm:.1f} mm" for name, mm in at.items() if name not in good]
    says = [f"It does {' and '.join(good)}."] * bool(good and off) + ["It does, in all three rows."] * (not off)
    says += [f"**It does not everywhere:** {', '.join(off)}. After every change of parts the battery has to move until the "
             "balance is right again."] * bool(off)
    return textwrap.wrap(f"The center of mass should lie {low:g} to {high:g} mm ahead of the middle between front and "
                         "hind hips (`mass.center_ahead` in [expression.yaml](../robot/expression.yaml)). That is the "
                         f"first number in the third column. {' '.join(says)}", 110)


def chosen(b: dict) -> list[str]:
    """What the robot weighs with the electric parts that are chosen so far, beside what they may weigh."""
    if not b["aim"]:
        return []
    aims = {row["name"]: row["kg"] for row in yaml.safe_load(AIMS.read_text(encoding="utf-8"))}
    rows = yaml.safe_load(TRUNKS.read_text(encoding="utf-8"))["with today's electric parts"]
    more = sum(kg - aims[name] for name, kg in rows.items())
    return [*textwrap.wrap(
        f"**The electric parts that are chosen so far weigh {more:.2f} kg more than their aims** "
        f"([trunks.yaml](to_main/measure/trunks.yaml), calculated). With them the robot weighs "
        f"{b['with_planned']['kg'] + more:.1f} kg with the planned parts for expression and "
        f"{b['with_reserve']['kg'] + more:.1f} kg with the whole reserve. This model does not count them yet.", 110), ""]


def weight(bodies: dict) -> str:
    """The mass budget, from robot/bodies.yaml."""
    b = bodies["budget"]
    places, old, split = EXPRESSION["mass"]["places"], b["training_model"], b["allowance_split"]
    upper = bodies["bodies"]["fl_upper_link"]
    drawn_later = upper["mass"] - sum(p["kg"] for p in upper["parts"] if p.get("id") in load()["drives"])

    def listed(parts: dict[str, float], names) -> str:
        return ", ".join(f"{name.replace('_', ' ')} {parts[name]:.2f}" for name in names if parts[name] > 0.01)

    def line(what: str, case: dict, extra: str = "") -> str:
        return f"| {what} | **{case['kg']:.2f}** | {few(1000 * np.array(case['center'])[::2])} | {extra} |"

    def more(case: dict) -> str:
        ahead = 1000 * (case["center"][0] - old["center"][0])
        return (f"{case['kg'] - old['kg']:+.2f} kg, {100 * (case['kg'] / old['kg'] - 1):+.0f} %, "
                f"{abs(ahead):.1f} mm {'further forward' if ahead > 0 else 'further back'}")
    room = []
    if split:
        low, high = (b["empty"]["kg"] - b["allowance"] + split[end] for end in ("low", "high"))
        room = [
            f"| Allowance | {b['allowance']:.2f} | room for what nobody has drawn: "
            f"{listed(split, ('frame', 'shells', 'wiring', 'small_parts'))} |", "",
            "Frame and shells are the middle of what the review of December 2026 expects. At the ends of its ranges",
            f"\"empty\" weighs {low:.1f} or {high:.1f} kg. December's allowance was {split['december']:.2f} kg. The "
            f"drawn legs used up {split['used_up_by_the_legs']:.2f} kg of it,",
            "and the rest of their extra mass is new."]
    return "\n".join([
        "| | kg | Center of mass, x and z in mm | Against December |", "| --- | --- | --- | --- |",
        line("Training model of December", old), line("Today, empty", b["empty"], more(b["empty"])),
        line("With the planned parts for expression", b["with_planned"], more(b["with_planned"])),
        line("With the whole reserve, planned parts included", b["with_reserve"], more(b["with_reserve"])), "",
        *balance(b), "",
        "What \"empty\" is made of:", "", "| | kg | |", "| --- | --- | --- |",
        f"| Known | {b['known']:.2f} | drawn parts (volume times density) and data of makers and shops. Not weighed |",
        f"| Estimated | {b['estimated']:.2f} | {listed(b['estimated_split'], b['estimated_split'])}. The front legs "
        "follow from the hind legs, the rest is December's, most of it with 21 % added for growth |",
        *([f"| Aim | {b['aim']:.2f} | what the trunk's parts may weigh. Nobody has designed them, or shown yet that "
           "they can weigh so little |"] if b["aim"] else []),
        *room, "", *chosen(b),
        "How sure are the front legs? Hip, yoke, lower link and foot are meant to be the same parts as behind. Only",
        "the upper link with its pushrod will be different: shorter, and for a larger drive. Without that drive it",
        f"weighs {drawn_later:.2f} kg here. If it comes out a quarter heavier or lighter, the robot weighs "
        f"{drawn_later / 2:.2f} kg more or less.", "",
        "On top of \"empty\", not in the model until you ask for it:", "",
        "| | kg | |", "| --- | --- | --- |",
        f"| Planned for the expression | {b['planned']:.2f} | `planned` in [bodies.yaml](../robot/bodies.yaml) |",
        f"| Whole reserve | {b['reserve']:.2f} | "
        + ", ".join(f"{name} {p['most']:.2f}" for name, p in places.items() if p["most"]) + " |"])


def hottest(model: mj.MjModel, rated: dict[str, float], name: str) -> tuple[float, str, mj.MjData]:
    """Which leg drive works hardest in a pose, as a share of the torque that it can hold for long."""
    data = held(model, name)
    share = {n: abs(data.actuator(n).force[0]) / most for n, most in rated.items()}
    most = max(share, key=lambda n: round(share[n], 3))
    return share[most], f"{share[most]:.2f}, {LEGS[most[:2]]} {most[3:].replace('flexion', 'knee')}", data


def standing(cases: dict[str, tuple[mj.MjModel, dict[str, float]]]) -> str:
    """What the drives have to do while the robot stands still, and in the pose that is hardest for them."""
    today = list(cases.values())[1]
    hardest = max((n for n in GESTURES if n in EXPRESSION["poses"]), key=lambda n: hottest(*today, n)[0])
    rows = {"": list(cases), "---": ["---"] * len(cases), "Load on a front and on a hind foot, N": [],
            "Hottest drive, standing": [], f"Hottest drive, pose `{hardest}`, the hardest of them": []}
    feet, *drives = list(rows)[2:]
    for case in cases.values():
        for row, name in zip(drives, ("stand", hardest)):
            _, words, data = hottest(*case, name)
            rows[row].append(words)
            if name == "stand":
                rows[feet].append(" and ".join(f"{data.sensor(f'{leg}_normal_load').data[0]:.0f}"
                                               for leg in ("fl", "rl")))
    return "\n".join(f"| {what} | {' | '.join(row)} |" for what, row in rows.items())


def render(simulate: bool = True) -> str:
    """The whole file. simulate: False leaves out what takes long, for the test."""
    data = yaml.safe_load(december.DATA.read_text(encoding="utf-8"))
    before = mj.MjModel.from_xml_string(mujoco_model.model(data["robot"], data["expression"], data, data["meshes"]))
    bodies = yaml.safe_load((ROOT / "robot" / "bodies.yaml").read_text(encoding="utf-8"))
    old, new = Side(before), Side(load_model(), bodies["rubber"])

    masses = [(n, *old.body(n), *new.body(n), why(f"mass {n}")) for n in new.bodies
              if old.body(n) != new.body(n)]
    joints, same = [], {}
    for n in new.joints:
        a, b = old.joint(n), new.joint(n)
        for field in b:
            if a.get(field) != b[field] and (a or field in ("stops", "commands", "torque")):
                joints.append((n, field, a.get(field, "none"), b[field], why(f"joint {n} {field}")))
            elif a and field in ("armature", "damping", "gains", "torque", "friction"):
                same.setdefault((field, b[field]), []).append(n)
    shapes = [(n, old.shape(n) or "none", new.shape(n) or "none", why(f"shape {n}"))
              for n in {**new.geoms, **old.geoms} if old.shape(n) != new.shape(n)]
    marks = [(n, few(1000 * old.places[n], 0), few(1000 * at, 0), why(f"place {n}")) for n, at in new.places.items()
             if n in old.places and np.abs(at - old.places[n]).max() > 5e-4]
    lost = [n for n in (*old.bodies, *old.joints, *old.sensors) if n not in (*new.bodies, *new.joints, *new.sensors)]
    if lost:
        raise SystemExit(f"the training model has these and today's model does not: {', '.join(lost)}")
    fresh = {what.capitalize(): [n for n in getattr(new, what) if n not in getattr(old, what)]
             for what in ("bodies", "joints", "sensors")}
    rated = {name: j["torque_rms"] for name, j in JOINTS.items()}
    cases = {"December": (before, {j["name"]: j["torque_rms"] for j in data["robot"]["joints"]}),
             "Today, empty": (load_model(), rated), "With the planned parts": (load_model(**planned()), rated),
             "With the whole reserve": (load_model(**whole_reserve()), rated)}
    return HEAD + "\n".join([
        "## Weight", "", weight(bodies), "", "## Standing", "",
        "Simulated, a second after the robot has come to rest. 1 is the torque that a drive can hold for as long as",
        "you like (`torque_rms` in robot.yaml, provisional). Heat grows with the square. If you wait longer, the",
        "numbers creep up, because the simulated feet slide apart by a few millimeters in ten seconds.", "",
        standing(cases) if simulate else "", "", "## Bodies", "",
        "Centers in millimeters from the start of the body: x, y, z. For the right side y is mirrored.", "",
        table("| Body | December, kg | center | Today, kg | center | Why |", masses), "",
        "## Joints", "", "Angles in degrees.", "",
        table("| Joint | What | December | Today | Why |", joints), "",
        "## What can touch something", "", "Sizes and places in millimeters. For the right side y is mirrored.", "",
        table("| Shape | December | Today | Why |", shapes), "",
        "## Sensors and marks that moved", "", "Millimeters from the origin of the chassis: x, y, z.", "",
        table("| Name | December | Today | Why |", marks), "",
        "## New names", "", *(f"- {what}: {', '.join(f'`{n}`' for n in names)}" for what, names in fresh.items()), "",
        "## Left as it was", "",
        "The motor rig has to measure these first. They change in a second step, together with what is not in this",
        "file: the torque per ampere, the delay, and the torque that a drive can hold for long.", "",
        "| What | Value | Joints |", "| --- | --- | --- |",
        *(f"| {field} | {value} | {short(names)} |" for (field, value), names in same.items()), "",
        "Leg lengths, sensors, step size and solver are the same too: `simulation/tests` compares them.", ""])


HEAD = """\
# What is different from the training model

Written by `python -m simulation.changes`. Do not edit. The other side is the model on which the walks of December 2026
were trained, `triceratops_horridus` / `robot` in
[mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs/tree/main/environments/triceratops_horridus).
Nothing here has been built, weighed or measured.

"""


def main() -> int:
    text = render()
    if "--check" in sys.argv[1:]:
        fresh = FILE.exists() and FILE.read_text(encoding="utf-8") == text
        print(f"{FILE.name} is {'up to date' if fresh else 'out of date. Run: python -m simulation.changes'}")
        return 0 if fresh else 1
    FILE.write_text(text, encoding="utf-8")
    print(f"wrote simulation/{FILE.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
