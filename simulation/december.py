# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The training model of December 2026, taken apart: every mass, shape, joint and place in it.

    python -m simulation.december            writes simulation/tests/december.yaml again

Two things need it. The parts of trunk, head and tail that nobody has designed since then keep their December masses
(simulation/bodies.py). And the generator is only trusted because it turns these numbers back into the same model
(simulation/tests/test_december.py). Needs mujoco and numpy.

The source of the training model is a program in this repository. The main repository mesozoic-labs renames a few parts
of its result and calls it environments/triceratops_horridus/robot. Names here are those of the main repository.
"""

from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE / "tests" / "december.yaml"
# derive_robot_model.py in the main repository refuses any other source than the one with this fingerprint.
SHA256 = "758872311e5bca7388833056831b9568a3a202d0a457c8549cf8221bc93a7433"

# N·m that a drive could hold for long, as December had it, and what the knee's rod left of that (trials.py there).
RATED, PUSHROD = {"X4": 7.5, "X6": 12.0}, 0.9

LEGS = {"left_fore_": "fl_", "right_fore_": "fr_", "left_hind_": "rl_", "right_hind_": "rr_"}
PARTS = {
    "6061_left_rail": "left_rail_6061", "6061_right_rail": "right_rail_6061",
    "tray_stay_-0.255_1": "left_tray_stay_rear", "tray_stay_-0.255_-1": "right_tray_stay_rear",
    "tray_stay_0.095_1": "left_tray_stay_front", "tray_stay_0.095_-1": "right_tray_stay_front",
    "gtech_6s_3300_1": "left_gtech_6s_3300", "gtech_6s_3300_2": "right_gtech_6s_3300", "chassis": "torso"}


def renamed(name: str) -> str:
    for old, new in LEGS.items():
        if name.startswith(old):
            return new + name[len(old):]
    return PARTS.get(name, name)


@lru_cache
def source() -> str:
    """The training model as text, before the main repository renames it."""
    from hardware.triceratops_build.validation60.expression import NOMINAL, expressive_xml
    from hardware.triceratops_build.validation60.trials import GAITS
    text = expressive_xml(NOMINAL, GAITS["stand"])
    if hashlib.sha256(text.encode()).hexdigest() != SHA256:
        raise SystemExit("hardware/triceratops_build no longer writes the model that the training uses")
    return text


def numbers(text: str | None) -> list[float]:
    return [float(v) for v in (text or "").split()]


def tensor(principal: np.ndarray, quat: np.ndarray) -> np.ndarray:
    import mujoco
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, quat)
    r = r.reshape(3, 3)
    return r @ np.diag(principal) @ r.T


@lru_cache
def _weighed() -> dict[str, tuple[float, np.ndarray, np.ndarray]]:
    """Each part by itself: kilograms, center and inertia about it, in the frame of its body."""
    import mujoco
    root = ET.fromstring(source())
    scene = ET.Element("mujoco")
    for tag in ("compiler", "default", "asset"):
        scene.append(root.find(tag))
    world = ET.SubElement(scene, "worldbody")
    for geom in root.iter("geom"):
        if float(geom.get("mass", "0")) > 0:
            body = ET.SubElement(world, "body", name=geom.get("name"))
            ET.SubElement(body, "freejoint")
            body.append(geom)
    m = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
    return {m.body(i).name: (float(m.body_mass[i]), m.body_ipos[i].copy(), tensor(m.body_inertia[i], m.body_iquat[i]))
            for i in range(1, m.nbody)}


SHAPE = {"pos": "at", "fromto": "fromto", "size": "size", "xyaxes": "axes", "rgba": "rgba"}


def shape(geom: ET.Element) -> dict:
    """A shape as bodies.yaml writes it: what the thing looks like, and what it can touch."""
    out: dict = {"name": renamed(geom.get("name")), "type": geom.get("type")}
    for theirs, ours in SHAPE.items():
        if geom.get(theirs):
            out[ours] = numbers(geom.get(theirs))
    if "fromto" in out:
        ends = out.pop("fromto")
        out["from"], out["to"] = ends[:3], ends[3:]
    if geom.get("mesh"):
        out["mesh"] = geom.get("mesh")
    if geom.get("class"):
        out["contact"] = geom.get("class").removesuffix("_collision")
    if out.get("rgba") and out["rgba"][3] == 0:
        del out["rgba"]                     # an invisible stand-in for another shape
    elif geom.get("material"):
        out["look"] = geom.get("material")
    return out


@lru_cache
def bodies() -> dict[str, dict]:
    """name -> parent, place, joints, parts (kg, at, inertia as a matrix), shapes and points."""
    root = ET.fromstring(source())
    out: dict[str, dict] = {}

    def visit(element: ET.Element, parent: str | None) -> None:
        name = renamed(element.get("name"))
        out[name] = {"parent": parent, "at": numbers(element.get("pos")),
                     "joints": [renamed(j.get("name")) for j in element.findall("joint")], "parts": [], "shapes": [],
                     "points": []}
        for geom in element.findall("geom"):
            if geom.get("name") in _weighed():
                kg, at, inertia = _weighed()[geom.get("name")]
                out[name]["parts"].append(
                    {"name": renamed(geom.get("name")), "kg": kg, "at": at, "inertia": inertia})
            if not geom.get("name").endswith(("_inertia", "build_allowance")):
                out[name]["shapes"].append(shape(geom))
        for place in (*element.findall("site"), *element.findall("camera")):
            point = {"name": renamed(place.get("name")), "at": numbers(place.get("pos"))}
            if place.get("xyaxes"):
                point["axes"] = numbers(place.get("xyaxes"))
            if place.tag == "camera":
                point["fovy"] = float(place.get("fovy"))
            out[name]["points"].append(point)
        for child in element.findall("body"):
            visit(child, name)

    visit(root.find("worldbody/body"), None)
    return out


def meshes() -> dict[str, dict]:
    """The outlines of head and tail, in meters."""
    out = {}
    for mesh in ET.fromstring(source()).iter("mesh"):
        points = np.array(numbers(mesh.get("vertex"))).reshape(-1, 3) * numbers(mesh.get("scale"))
        out[mesh.get("name")] = {"points": points.tolist(),
                                 "faces": np.array(numbers(mesh.get("face")), int).reshape(-1, 3).tolist()}
    return out


def degrees(radians: str) -> list[float]:
    return [round(math.degrees(v), 3) for v in numbers(radians)]


def definition() -> tuple[dict, dict]:
    """What robot.yaml and expression.yaml would have said in December: only what the generator reads."""
    root, tree = ET.fromstring(source()), bodies()
    joints = {renamed(j.get("name")): j for j in root.iter("joint") if j.get("name")}
    servos = {renamed(a.get("name")): a for a in root.iter("position")}
    limit = {name: numbers(a.get("forcerange"))[1] for name, a in servos.items()}
    begins: dict[str, np.ndarray] = {}
    for name, body in tree.items():
        begins[name] = begins[body["parent"]] + np.array(body["at"]) if body["parent"] else np.zeros(3)

    legs, geometry, own = {}, {}, []
    for leg, end, side in (("fl", "fore", 1), ("fr", "fore", -1), ("rl", "hind", 1), ("rr", "hind", -1)):
        legs[leg] = {"end": end, "side": side, "hip": tree[f"{leg}_roll_yoke"]["at"]}
        geometry[end] = {"knee": tree[f"{leg}_lower_link"]["at"][::2], "ankle": tree[f"{leg}_foot"]["at"][::2]}
        geometry["leg_plane_offset"] = abs(tree[f"{leg}_upper_link"]["at"][1])
        for kind in ("roll", "pitch", "flexion"):
            name = f"{leg}_{kind}"
            span = numbers(joints[name].get("range"))
            drive = "X6" if limit[name] > 30 else "X4"
            own.append({"name": name, "leg": leg, "kind": kind, "drive": drive,
                        "axis": numbers(joints[name].get("axis")), "stop_deg": span,
                        "soft_deg": degrees(servos[name].get("ctrlrange")), "torque_limit": limit[name],
                        "torque_rms": round(RATED[drive] * (PUSHROD if kind == "flexion" else 1), 3)})
    ankle = joints["fl_ankle"]
    sole = next(s for s in tree["fl_foot"]["shapes"] if s["name"] == "fl_sole")
    geometry["foot"] = {
        "sole_radius": sole["size"][0], "sole_straight": sole["to"][0] - sole["from"][0],
        "sole_centre_below_ankle": -sole["to"][2], "ankle_range_deg": numbers(ankle.get("range")),
        "ankle_stiffness": float(ankle.get("stiffness")), "ankle_damping": float(ankle.get("damping"))}
    robot = {"chassis": {"origin_height": tree["torso"]["at"][2]}, "legs": legs, "geometry": geometry, "joints": own,
             "control": {"gains": {"stand": {"kp": float(servos["fl_roll"].get("kp")),
                                             "kd": float(servos["fl_roll"].get("kv"))}}}}

    face, balance = {}, {}
    for name, body in tree.items():
        for joint in body["joints"]:
            if joint[:3] not in LEGS.values():
                j = joints[joint]
                face[joint] = {"at": (1000 * begins[name]).round(6).tolist(), "axis": numbers(j.get("axis")),
                               "stop_deg": numbers(j.get("range")),
                               "range_deg": degrees(servos[joint].get("ctrlrange"))}
                if j.get("stiffness"):
                    pull, rest = float(j.get("stiffness")), float(j.get("springref"))
                    balance[joint] = {"spring": abs(pull * math.radians(rest)), "per_radian": pull}
    expression = {"joints": face, "balance": balance, "ports": {"clutch": {n: limit[n] for n in face}},
                  "mass": {"places": {}}}
    return robot, expression


def data() -> dict:
    """The December model in the format of robot/bodies.yaml, with the definition and the outlines that belong to it."""
    tree = {}
    for name, body in bodies().items():
        built = name.endswith("_foot")      # the generator builds the sole and what measures on it from the definition
        tree[name] = {**body, "shapes": [s for s in body["shapes"] if not (built and s["name"].endswith("_sole"))],
                      "points": [] if built else body["points"]}
    robot, expression = definition()
    return {"robot": robot, "expression": expression, "meshes": meshes(), "bodies": tree}


HEADER = """\
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The training model of December 2026 in the format of robot/bodies.yaml, to prove robot/generators/mujoco_model.py.
# Written by `python -m simulation.december` from hardware/triceratops_build/validation60. Do not edit.
# Every number is as exact as the computer has it, because the test compares them all.
"""


def main() -> None:
    from simulation.bodies import finish, text
    DATA.write_text(text(finish(data(), None), HEADER), encoding="utf-8")
    print(f"wrote {DATA.relative_to(HERE.parent)}")


if __name__ == "__main__":
    main()
