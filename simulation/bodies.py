# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Weighs the robot on paper: every mass that moves with one joint, once. Writes robot/bodies.yaml.

    python -m simulation.bodies            reads the designs and writes the file again (a few minutes)
    python -m simulation.bodies --check    says whether a design has moved on since (seconds, no CAD packages needed)

Writing needs the CAD packages (cad/README.md) and mujoco. Reading robot/bodies.yaml needs nothing but a YAML reader.

The legs come from simulation/leg_parts.py. Trunk, head and tail keep the parts of the December model
(simulation/december.py), except that the hip modules of the CAD replace the December roll drives and what held them.
Trunk and tail are not designed. The head is, in cad/head: expression.yaml has the masses of its parts, and what goes
beyond December's head stands under `planned`. The December model also has an allowance, a mass for what nobody had
designed. It is cut down here: see REVIEW.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import yaml

from robot.definition import load
from robot.generators import mujoco_model
from robot.generators.mujoco_model import joints_of, places

ROOT = Path(__file__).resolve().parents[1]
FILE, MESHES = ROOT / "robot" / "bodies.yaml", Path(__file__).with_name("meshes.json")
EXPRESSION = ROOT / "robot" / "expression.yaml"
LEGS = ("fl", "fr", "rl", "rr")
MIRROR = np.diag([1.0, -1.0, 1.0])          # left to right
SOURCES = {
    "CAD": "volume of the drawn part times the density of its material, or the maker's mass of a bought one",
    "maker": "data sheet or shop page",
    "calculated": "worked out from other numbers here",
    "estimated": "nobody has designed it. A guess with a reason",
    "aim": "nobody has designed it. What the weight budget gives it",
}
# How sure a mass is. An aim is what a part may weigh at most: whoever designs it still has to get there.
BUDGET = ("known", "estimated", "aim", "allowance")

# --- the allowance ----------------------------------------------------------------------------------------------------
# The December model carries 2.047 kg at the middle of the trunk for what nobody had designed. It fills the model up to
# the 15.5 kg that the review of December 2026 expects of the built robot (docs/reviews in the repository mesozoic-labs,
# finding MASS-1). The same review says where it expects growth, in kilograms: [from, to] against what the model carried
# (section 6, frame, links, joints, feet and fasteners; finding SHELL-1). We take the middle and tell the ends.
REVIEW = {"structure": ([2.6, 3.8], 1.840), "shells": ([1.5, 2.1], 0.937)}
SMALL_PARTS = "reserve_small_parts_est"     # an allowance too: connectors, brackets and fasteners. It stays whole
# What entered the December model as parts afterwards, the motor mounts: structure that is paid already.
PAID = re.compile(r"(fl|fr|rl|rr)_(boom|plate|hub)$")
# The review's structure is frame and legs in one. These December parts are the leg's share of its 1.840 kg.
LEG_STRUCTURE = ("_upper_strut", "_lower_strut", "_sole", "_shoulder_yoke", "_ankle_hub", "_offset_motor_mount",
                 "_mount_standoff", "_elbow_axle")

# --- the parts that nobody has designed since December ----------------------------------------------------------------
# From a data sheet or a shop, see hardware/triceratops_build/design/PARTS_60CM.md. Everything else there is an
# estimate, most of them raised by 21 %.
MAKER = {
    "left_gtech_6s_3300", "right_gtech_6s_3300", "jetson_orin_nano_super_kit", "oak_d_lite", "left_vl53l8cx",
    "right_vl53l8cx", "trunk_imu", "xc430_w240_beak_case", "left_xl330_eyelid", "right_xl330_eyelid",
    "xl430_w250_tail_yaw_case", "xl430_w250_tail_pitch_case"}
# The hip modules of the CAD take the place of these.
HIPS = re.compile(r"(fl|fr|rl|rr)_(x4_roll_stator(_collision)?|boom|plate)$")
CAMERA = "oak_d_lite"
# Until somebody has designed the trunk, its weight can be an aim. While this file exists, the groups of parts that it
# lists take the place of December's parts and of the allowance. The CAD's hip modules stay, and these two:
AIMS = Path(__file__).with_name("trunk_aims.yaml")
KEPT = (CAMERA, "xl430_w250_tail_yaw_case")
# December's covers of the legs stay: the CAD has guards for fingers, but no skin.
COVERS = ("_upper_limb_cover", "_lower_limb_cover")
# The neck's middle stage: it turns with neck_yaw and carries the axle of neck_roll. December has hub and carrier in one
# part that only nods. Half of it goes to the middle stage, because a joint cannot carry a body without mass.
YAW_SHARE = 0.5
BROW_RIDGE = 0.005                          # kg: 45 x 11 x 8 mm of nylon with its axle
# The sole as MuJoCo wants it (solref, solimp), and how hard that makes a foot that stands flat: so many N more for each
# millimeter, between 100 and 200 N. It stands for the cast sole of cad/leg. Under 100, 200, 400, 600 and 900 N that one
# gives way by 0.8, 1.4, 2.3, 2.9 and 3.6 mm (finite elements), this contact by 1.0, 1.6, 2.3, 2.7 and 3.3 mm. How hard a
# contact is depends on the robot's mass too.
# For another sole look for numbers with which test_a_foot_is_as_hard_as_it_says passes. The floor counts half: MuJoCo
# takes the mean of both. The training model of December had [0.006, 1] with [0.93, 0.99, 0.002] and impratio 10. That
# makes 415 N/mm, and nobody had derived it from a sole.
# impratio: how much harder friction is than the sole. MuJoCo lets every foot creep while something pushes it sideways,
# and the softer the sole, the faster. A real sole does not. So a softer sole needs a larger number. With 10 this one
# fails the main repository's test of standing still. test_the_feet_hardly_creep notices it.
SOLE = {"newton_per_mm": 157, "solref": [0.012, 1], "solimp": [0.85, 0.93, 0.006], "impratio": 23}

DERIVED = "from the hind leg's parts with the front's lengths, not drawn yet"


def part(name: str, kg: float, at, inertia, source: str, budget: str, note: str | None = None, **more) -> dict:
    return {"name": name, "kg": float(kg), "at": np.asarray(at, float), "inertia": np.asarray(inertia, float),
            "from": source, "budget": budget, **more, **({"note": note} if note else {})}


def summed(parts: list[dict]) -> tuple[float, np.ndarray, np.ndarray]:
    """Mass, center, and inertia about that center."""
    kg = sum(p["kg"] for p in parts)
    center = sum((p["kg"] * p["at"] for p in parts), np.zeros(3)) / kg
    inertia = np.zeros((3, 3))
    for p in parts:
        r = p["at"] - center
        inertia += p["inertia"] + p["kg"] * (r @ r * np.eye(3) - np.outer(r, r))
    return kg, center, inertia


# --- legs -------------------------------------------------------------------------------------------------------------

DRIVE_NAMES = {"roll drive": "{}_{}_roll_stator", "pitch drive": "{}_{}_pitch_stator",
               "knee drive": "{}_{}_flexion_stator"}


def snake(name: str) -> str:
    return re.sub(r"\W+", "_", name.lower()).strip("_")


def leg_bodies(leg: str, pieces: list, start: dict[str, np.ndarray], side: int) -> dict[str, list[dict]]:
    """The parts of one leg, and of its hip module, which belongs to the torso. pieces: of the left leg at that end."""
    from simulation import leg_parts as P
    flip = np.eye(3) if side > 0 else MIRROR
    hind = P.ROBOT["legs"][leg]["end"] == "hind"
    out: dict[str, list[dict]] = {}
    for body, groups in P.BODIES.items():
        parts: list[dict] = []
        gathered: dict[str, list[dict]] = {}
        for p in (p for p in pieces if p.group in groups):
            at, inertia = flip @ (p.at - start[body]), flip @ p.inertia @ flip
            # Hip module, yoke, foot and cranks are the hind leg's own parts. The rest of a foreleg is derived.
            drawn = hind or p.group in ("hip", "yoke", "foot", "crank")
            about = ("CAD", "known", None) if drawn else ("estimated", "estimated", DERIVED)
            if p.kind == "drive":
                name = DRIVE_NAMES[p.name].format(leg, p.number.lower())
                parts.append(part(name, p.kg, at, inertia, "maker", "known", id=p.number))
            elif p.kind == "made":
                parts.append(part(f"{leg}_{snake(p.name)}", p.kg, at, inertia, *about, id=p.number))
            else:
                kind = "bearings" if p.number.startswith(("BUSH-", "IR-", "THRUST-")) else "screws_pins_and_springs"
                gathered.setdefault(f"{leg}_{body}_{kind}", []).append(part("", p.kg, at, inertia, *about))
        for name, few in gathered.items():
            kg, at, inertia = summed(few)
            all_drawn = all(f["from"] == "CAD" for f in few)
            parts.append(part(name, kg, at, inertia, *(("CAD", "known", None) if all_drawn else
                                                       ("estimated", "estimated", DERIVED)), pieces=len(few)))
        out[body] = parts
    return out


# --- shapes of the legs -----------------------------------------------------------------------------------------------

DIRECTIONS = np.array(
    [(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if x or y or z]
    + [(math.cos(a), y, math.sin(a)) for a in np.arange(8) * math.pi / 4 + math.pi / 8 for y in (-1, 1)])


def outline(corners: np.ndarray, every: bool = False) -> tuple[np.ndarray, np.ndarray]:
    """A convex shape with few corners, for the eye: the outermost point in each of 42 directions, and its triangles."""
    from scipy.spatial import ConvexHull
    kept = np.unique(corners.round(9), axis=0) if every else \
        corners[np.unique([int(np.argmax(corners @ d)) for d in DIRECTIONS])]
    hull = ConvexHull(kept)
    faces = [f if np.dot(np.cross(kept[f[1]] - kept[f[0]], kept[f[2]] - kept[f[0]]), n[:3]) > 0 else f[::-1]
             for f, n in zip(hull.simplices, hull.equations)]
    return kept, np.array(faces)


def together(shapes: list[np.ndarray], every: bool = False) -> dict:
    """One mesh of many convex shapes. every: keep every corner."""
    points, faces, count = [], [], 0
    for corners in shapes:
        p, f = outline(corners, every)
        points.append(p)
        faces.append(f + count)
        count += len(p)
    return {"points": np.round(np.vstack(points), 4).tolist(), "faces": np.vstack(faces).tolist()}


def cylinder(name: str, axis: int, ends: tuple[float, float], center, radius: float, **more) -> dict:
    one, two = np.array(center, float), np.array(center, float)
    one[axis], two[axis] = ends
    return {"name": name, "type": "cylinder", "from": one, "to": two, "size": [radius], **more}


def box(name: str, low, high, **more) -> dict:
    low, high = np.array(low, float), np.array(high, float)
    return {"name": name, "type": "box", "at": (low + high) / 2, "size": (high - low) / 2, **more}


def leg_shapes(leg: str, pieces: list, start: dict[str, np.ndarray], meshes: dict) -> dict[str, list[dict]]:
    """What each body of a left leg looks like and what it can touch. Places from the start of each body."""
    from simulation import leg_parts as P
    end, robot = P.ROBOT["legs"][leg]["end"], P.ROBOT
    axes = P.points(end)
    named = {p.name: p for p in pieces}
    radius = {name: d["diameter"] / 2 for name, d in robot["drives"].items()}
    span = lambda *names: (np.min([named[n].corners.min(0) for n in names], 0),                       # noqa: E731
                           np.max([named[n].corners.max(0) for n in names], 0))
    out: dict[str, list[dict]] = {}
    for body, groups in P.BODIES.items():
        shown = [p.corners - start[body] for p in pieces if p.group in groups and p.kind != "drive" and len(p.corners)
                 and p.name not in P.NEEDED["sole"]]
        meshes[f"{end}_{body}"] = together(shown)
        out[body] = [{"name": f"{leg}_{body}_parts", "type": "mesh", "mesh": f"{end}_{body}", "look": "rail"}]

    def drive(name: str, body: str, axis: int, contact: str, far: float | None = None, near: float | None = None,
              wide: float | None = None) -> None:
        """A motor that can be seen, and the same as a contact shape. far, near, wide: with what is around it."""
        p = named[name]
        (low, high), place = (p.corners.min(0), p.corners.max(0)), (p.corners.min(0) + p.corners.max(0)) / 2
        called = DRIVE_NAMES[name].format(leg, p.number.lower())
        center = place - start[body]
        shift = start[body][axis]
        out[body].append(cylinder(called, axis, (low[axis] - shift, high[axis] - shift), center, radius[p.number],
                                  look="rotor"))
        ends = (low[axis] if near is None else near) - shift, (high[axis] if far is None else far) - shift
        out[body].append(cylinder(f"{called}_collision", axis, ends, center, wide or radius[p.number], contact=contact))

    drive("roll drive", "hip", 0, "chassis")
    *carrier, behind = P.NEEDED["carrier"]
    (low, high), rear = span(*carrier), named[behind].corners[:, 0]
    low[0], high[0] = min(low[0], rear.min()), max(high[0], rear.max())
    out["hip"].append(box(f"{leg}_hip_carrier_collision", low - start["hip"], high - start["hip"], contact="chassis"))

    drive("pitch drive", "roll_yoke", 1, "upper")
    low, high = span(*P.NEEDED["yoke"])
    out["roll_yoke"].append(box(f"{leg}_shoulder_yoke_collision", low - start["roll_yoke"], high - start["roll_yoke"],
                                contact="upper"))

    # A box along each link. Its half width in the leg plane is how far the upper link reaches behind the hip axis:
    # there its drive is not in the way. The lower link is a straight bar, so its own width between the axes counts.
    for name, body, of, one, two in (("upper_strut", "upper_link", P.NEEDED["upper"], "hip", "knee"),
                                     ("lower_strut", "lower_link", P.NEEDED["lower"], "knee", "ankle")):
        along = axes[two] - axes[one]
        length = float(np.linalg.norm(along))
        along = along / length
        corners = np.vstack([named[n].corners for n in of]) - axes[one]
        far, beside = corners @ along, np.abs(corners @ np.cross(along, (0.0, 1.0, 0.0)))
        half = float(-far.min() if body == "upper_link" else beside[(far > 0) & (far < length)].max())
        out[body].append({"name": f"{leg}_{name}", "type": "box", "at": along * length / 2,
                          "size": [length / 2 + half, float(np.abs(corners[:, 1]).max()), half],
                          "axes": [*along, 0, 1, 0], "contact": "upper" if body == "upper_link" else "distal"})
    around = named.get(P.BUMPER, named["knee drive"]).corners
    middle = (named["knee drive"].corners.min(0) + named["knee drive"].corners.max(0)) / 2
    wide = float(np.hypot(around[:, 0] - middle[0], around[:, 2] - middle[2]).max())
    drive("knee drive", "upper_link", 1, "upper", far=float(around[:, 1].max()),
          near=min(float(named[n].corners[:, 1].min()) for n in P.NEEDED["upper"]), wide=wide)
    return out


# --- trunk, head and tail ---------------------------------------------------------------------------------------------

def moved(things: list[dict], by) -> list[dict]:
    """Parts, shapes or points of the December model, told from another start."""
    by = np.array(by, float)
    out = []
    for thing in things:
        new = dict(thing)
        for key in ("at", "from", "to"):
            if isinstance(new.get(key), (list, np.ndarray)):
                new[key] = np.array(new[key]) + by
        if new.get("type") == "mesh" and "at" not in new and by.any():
            new["at"] = by
        out.append(new)
    return out


def december_parts(found: list[dict]) -> list[dict]:
    """The same parts with a word on where their mass comes from."""
    return [part(p["name"], p["kg"], p["at"], p["inertia"],
                 *(("maker", "known") if p["name"] in MAKER else
                   ("estimated", "allowance" if p["name"] == SMALL_PARTS else "estimated"))) for p in found]


def allowance(december: dict[str, dict]) -> tuple[list[dict], dict[str, float]]:
    """What is left of the December allowance now that the legs are drawn, and how that was worked out."""
    everything = [p for body in december.values() for p in body["parts"]]
    kg = {p["name"]: p["kg"] for p in everything}
    box = next(p for p in everything if p["name"] == "build_allowance")
    paid = sum(v for name, v in kg.items() if PAID.match(name))
    legs = sum(v for name, v in kg.items() if name.endswith(LEG_STRUCTURE)) / REVIEW["structure"][1]

    def guess(end: float) -> tuple[float, float]:
        """How much structure and shells are still missing. end: 0 and 1 are the ends of the review's ranges."""
        structure, shells = (low + end * (high - low) - had for (low, high), had in REVIEW.values())
        return structure - paid, shells
    structure, shells = guess(0.5)
    left = {"frame": structure * (1 - legs), "shells": shells, "wiring": box["kg"] - structure - shells}
    why = {"frame": "rails, crossmembers, tray, neck cradle: December's are placeholders",
           "shells": "the skin covers only an arch over the trunk so far",
           "wiring": "harness and connectors, the cables along the legs among them"}
    parts = [part(f"allowance_{what}", v, box["at"], box["inertia"] * v / box["kg"], "calculated", "allowance",
                  why[what]) for what, v in left.items()]
    low, high = (s * (1 - legs) + h + left["wiring"] + kg[SMALL_PARTS] for s, h in (guess(0), guess(1)))
    return parts, {"december": box["kg"] + kg[SMALL_PARTS], "used_up_by_the_legs": structure * legs, **left,
                   "small_parts": kg[SMALL_PARTS], "low": low, "high": high}


def aims(rows: list[dict]) -> list[dict]:
    """The rows of trunk_aims.yaml as parts. A row is a box: `at` is its middle, `size` goes from end to end. In mm
    from the chassis origin, x forward, y left, z up. For example:

    - {name: battery, kg: 1.09, at: [69, 0, -59], size: [138, 94, 44], note: "two packs side by side"}
    """
    size = lambda row: np.array(row["size"], float) / 1000                                            # noqa: E731
    return [part(row["name"], row["kg"], np.array(row["at"]) / 1000,
                 np.diag(row["kg"] / 12 * (size(row) @ size(row) - size(row) ** 2)), "aim", "aim", row["note"])
            for row in rows]


def trunk_head_tail(tree: dict[str, dict], room: dict) -> dict[str, float]:
    """Fills everything but the legs. room: from expression.yaml. Returns how the allowance was split ({}: none)."""
    from simulation import december as D
    old = D.bodies()
    left, split = allowance(old)
    keep = lambda things: [t for t in things if not HIPS.match(t["name"])]                            # noqa: E731
    torso = {k: keep(old["torso"][k]) for k in ("parts", "shapes", "points")}
    torso["parts"] = [p for p in torso["parts"] if p["name"] != "build_allowance"]
    # On the trunk the neck would blind the camera, so expression.yaml keeps a place for it in the chest.
    camera = next(p for p in torso["parts"] if p["name"] == CAMERA)
    chest = np.mean(room["camera"]["box"], axis=1) / 1000 - camera["at"]
    for kind, things in torso.items():
        torso[kind] = [moved([t], chest)[0] if t["name"] in (CAMERA, f"{CAMERA}_rgb") else t for t in things]
    if AIMS.exists():
        left, split = aims(yaml.safe_load(AIMS.read_text(encoding="utf-8"))), {}
        torso["parts"] = [p for p in torso["parts"] if p["name"] in KEPT]
    tree["torso"]["parts"] += december_parts(torso["parts"]) + left
    tree["torso"]["shapes"] += torso["shapes"]
    tree["torso"]["points"] += torso["points"]

    # The neck has three joints now: nod, turn and tilt. The skull hangs on the last one.
    nods, skull = december_parts(old["head"]["parts"]), december_parts(old["head_yaw"]["parts"])
    hub = next(p for p in nods if p["name"] == "neck_hub_and_skull_carrier")
    carrier = {**hub, "name": "skull_carrier", "kg": YAW_SHARE * hub["kg"], "inertia": YAW_SHARE * hub["inertia"],
               "note": "half of December's hub and carrier: it turns with the neck but does not tilt"}
    hub.update(kg=hub["kg"] - carrier["kg"], inertia=hub["inertia"] - carrier["inertia"], name="neck_hub")
    tree["head"]["parts"], tree["head"]["shapes"] = nods, old["head"]["shapes"]
    tree["head_yaw"]["parts"] = [carrier]
    down = np.array(tree["head_yaw"]["at"]) - (np.array(tree["head_yaw"]["at"]) + np.array(tree["head_roll"]["at"]))
    tree["head_roll"].update(parts=moved(skull, down), shapes=moved(old["head_yaw"]["shapes"], down),
                             points=moved(old["head_yaw"]["points"], down))
    for name in ("jaw", "left_lid", "right_lid", "tail"):
        tree[name].update({k: old[name][k] for k in ("shapes", "points")}, parts=december_parts(old[name]["parts"]))
    for name in ("left_brow", "right_brow"):
        half = np.array([0.0225, 0.0055, 0.004])                    # an ellipsoid as long and wide as the ridge
        i = BROW_RIDGE / 5 * (half @ half - half ** 2)
        tree[name]["parts"] = [part(f"{name}_ridge", BROW_RIDGE, np.zeros(3), np.diag(i), "estimated", "estimated",
                                    "the ridge only. The rest of `brows` is among the planned parts")]  # face(): where
    for leg in LEGS:                        # no skin is drawn for the legs, so December's covers stay
        for body in ("upper_link", "lower_link"):
            tree[f"{leg}_{body}"]["parts"] += december_parts(
                [p for p in old[f"{leg}_{body}"]["parts"] if p["name"].endswith(COVERS)])
    return split


# --- the face ---------------------------------------------------------------------------------------------------------
# Only for the eye, so that the simulated animal can show a mood: the approved face (D78) in its simplest shapes, placed
# by the joints of lids, brows and jaw. The skull behind it is still December's. Meters and degrees.
EYE, LID = 0.0192, 0.0205                   # radius of the dome over the eye, and of the lid around it
PUPIL = 21                                  # how far the pupil reaches from the middle of the dome
# The brow's ridge: how far out of the eye's middle, where it ends in front (degrees, meters), and its half axes.
RIDGE = {"high": 0.0118, "ends_at": 18, "away": 0.0250, "wide": 0.0056, "thick": 0.004}


def ball(radius: float, forward: np.ndarray, up: np.ndarray, out: np.ndarray, low: float, high: float) -> np.ndarray:
    """Points on a slice of a ball, like the skin of an orange: from low to high about `forward`, 0 looks `out`."""
    turn, along = (np.radians(v)[..., None] for v in np.meshgrid(np.linspace(low, high, 9), np.linspace(-90, 90, 13)))
    around = np.cos(turn) * out + np.sin(turn) * up
    return (radius * (np.cos(along) * around + np.sin(along) * forward)).reshape(-1, 3)


def ridge(back: np.ndarray, forward: np.ndarray, up: np.ndarray, out: np.ndarray) -> list[np.ndarray]:
    """A brow in short pieces, from the middle of the eye: an arch from its axis, `back`, to above the front corner."""
    radius, begins = math.hypot(back @ forward, back @ up), math.degrees(math.atan2(back @ up, back @ forward))
    rings = []
    for s in np.linspace(0, 1, 9):
        a = math.radians(begins + s * (RIDGE["ends_at"] - begins))
        away = math.cos(a) * forward + math.sin(a) * up
        fat = max(0.25, min(1.0, 0.4 + 4 * s, 2.2 * (1 - s)))               # blunt behind, pointed in front
        middle = (radius + s * (RIDGE["away"] - radius)) * away + RIDGE["high"] * out
        rings.append([middle + fat * (RIDGE["wide"] * math.cos(t) * away + RIDGE["thick"] * math.sin(t) * out)
                      for t in np.arange(8) * math.pi / 4])
    return [np.array(one + two) for one, two in zip(rings, rings[1:])]


def face(tree: dict[str, dict], joints: dict[str, dict], meshes: dict) -> None:
    """Eyes, lids, brows and jaw. joints: from joints_of."""
    # December's servos of the lids sit where the eyes are now, and its box for lights stood on the forehead.
    gone = ("_eye", "_xl330_eyelid", "_and_linkage")
    skull = [s for s in tree["head_roll"]["shapes"] if not s["name"].endswith(gone)]
    for side, y in (("left", 1), ("right", -1)):
        lid, brow = f"{side}_lid", f"{side}_brow"
        middle = np.array(tree[lid]["at"])
        look = -y * np.array(joints[brow]["axis"], float)                   # the brow's axis stands square to the eye
        look /= np.linalg.norm(look)
        hinge = -y * np.array(joints[lid]["axis"], float)                   # from the rear corner of the eye forward
        out = look - look @ hinge * hinge
        out /= np.linalg.norm(out)
        up = y * np.cross(hinge, out)
        # The eye is as far open as the lid can close: half of that above the middle, half below, where the skin begins.
        half = joints[lid]["command"][1] / 2
        meshes[lid] = together([ball(LID, hinge, up, out, half, half + 120)], every=True)
        meshes[f"{side}_socket"] = together([ball(LID - 0.0002, hinge, up, out, -half - 120, -half)], every=True)
        r = 0.8 * EYE                                                       # a smaller ball that sticks out of the dome
        reach = math.radians(PUPIL)
        depth = EYE * math.cos(reach) - math.sqrt(r ** 2 - (EYE * math.sin(reach)) ** 2)
        skull += [{"name": f"{side}_eye", "type": "sphere", "size": [EYE], "at": middle, "look": "iris"},
                  {"name": f"{side}_pupil", "type": "sphere", "size": [r], "at": middle + depth * look,
                   "look": "pupil"},
                  {"name": f"{side}_socket", "type": "mesh", "mesh": f"{side}_socket", "at": middle, "look": "socket"}]
        tree[lid]["shapes"] = [{"name": f"{lid}_shell", "type": "mesh", "mesh": lid, "look": "lid"}]
        ahead = np.array([1.0, 0, 0]) - look[0] * look                      # forward in the picture that the eye shows
        ahead /= np.linalg.norm(ahead)
        begins = np.array(tree[brow]["at"]) - middle
        pieces = [p - begins for p in ridge(begins, ahead, y * np.cross(ahead, look), look)]
        meshes[brow] = together(pieces)
        tree[brow]["parts"][0]["at"] = np.mean(np.vstack(pieces), axis=0)
        tree[brow]["shapes"] = [{"name": f"{brow}_ridge", "type": "mesh", "mesh": brow, "look": "brow"}]
    tree["head_roll"]["shapes"] = skull
    jaw = json.loads((ROOT / "cad" / "head" / "shapes.json").read_text(encoding="utf-8"))["pieces"]["jaw"]
    tree["jaw"]["shapes"] = [{"name": "jaw_shell", "type": "ellipsoid", "size": np.array(jaw["half_axes"]) / 1000,
                              "at": np.array(jaw["center"]) / 1000 - joints["jaw"]["at"], "look": "crest"}]


# --- the whole robot --------------------------------------------------------------------------------------------------

def empty_tree() -> dict[str, dict]:
    """Every body in the order of the training model: who carries it and through which joints."""
    head = {"torso": (None, []), "head": ("torso", ["neck_pitch"]), "head_yaw": ("head", ["neck_yaw"]),
            "head_roll": ("head_yaw", ["neck_roll"]), "jaw": ("head_roll", ["jaw"]),
            "left_lid": ("head_roll", ["left_lid"]), "right_lid": ("head_roll", ["right_lid"]),
            "left_brow": ("head_roll", ["left_brow"]), "right_brow": ("head_roll", ["right_brow"]),
            "tail": ("torso", ["tail_yaw", "tail_pitch"])}
    for leg in LEGS:
        above = "torso"
        for body, joint in {"roll_yoke": "roll", "upper_link": "pitch", "lower_link": "flexion",
                            "foot": "ankle"}.items():
            head[f"{leg}_{body}"] = (above, [f"{leg}_{joint}"])
            above = f"{leg}_{body}"
    head |= {"reserve_head": ("head_roll", []), "reserve_front": ("torso", []), "reserve_back": ("torso", []),
             "reserve_tail": ("tail", [])}
    return {name: {"parent": parent, "joints": joints, "parts": [], "shapes": [], "points": []}
            for name, (parent, joints) in head.items()}


def build(legs: dict[str, list]) -> tuple[dict, dict]:
    """The content of robot/bodies.yaml and simulation/meshes.json. legs: pieces of the left "fore" and "hind" leg."""
    from simulation import december as D
    from simulation import leg_parts as P
    robot, expression = load(), yaml.safe_load(EXPRESSION.read_text(encoding="utf-8"))
    tree = empty_tree()
    for name, at in places(robot, expression, tree).items():
        tree[name]["at"] = at
    meshes = D.meshes()
    split = trunk_head_tail(tree, expression["room"])
    for leg in LEGS:
        end, side = robot["legs"][leg]["end"], robot["legs"][leg]["side"]
        axes, hip = P.points(end), np.array(robot["legs"][leg]["hip"]) * [1, side, 1]
        offset = np.array([0.0, -robot["geometry"]["leg_plane_offset"], 0.0])
        start = {"hip": offset - hip, "roll_yoke": offset, "upper_link": axes["hip"], "lower_link": axes["knee"],
                 "foot": axes["ankle"]}
        shapes = leg_shapes(leg, legs[end], start, meshes)
        for body, found in leg_bodies(leg, legs[end], start, side).items():
            target = tree["torso" if body == "hip" else f"{leg}_{body}"]
            target["parts"] = target["parts"] + found if body == "hip" else found + target["parts"]
            target["shapes"] = target["shapes"] + [mirrored(s) if side < 0 else s for s in shapes[body]]
    face(tree, joints_of(robot, expression), meshes)
    planned, reserve = later(expression, tree)
    data = finish({"schema": "triceratops.bodies/v1", "measured": False, "made_from": made_from(),
                   "budget": budget(tree, planned, reserve, split, robot, expression), "bodies": tree,
                   "planned": planned})
    return {**data, "rubber": rubber(),
            "ease": ease(robot, mujoco_model.model(robot, expression, data, meshes))}, meshes


def rubber() -> dict:
    """What gives way when the robot hits something: its sole, and the stops of its leg joints as they are drawn."""
    from cad.leg.strength import bumpers
    kinds: dict[str, list[float]] = {"roll": [], "pitch": [], "flexion": []}
    for stop in bumpers():                                                  # "Knee bent", "Roll, foot inward"
        kinds[{"Roll": "roll", "Pitch": "pitch", "Knee": "flexion"}[re.split(r"\W", stop.joint)[0]]].append(stop.torque)
    return {"sole": SOLE} | {kind: round(sum(both) / len(both)) for kind, both in kinds.items()}


def ease(robot: dict, xml: str) -> dict[str, float]:
    """How easily each leg joint moves, all others free, the robot in the air: 1/(kg·m²), the same left and right.

    MuJoCo makes a stop as strong as its joint is hard to move. With this number the generator turns that into the
    rubber that we have.
    """
    import mujoco as mj
    model = mj.MjModel.from_xml_string(xml)
    found = {j["name"]: model.dof_invweight0[model.joint(j["name"]).dofadr[0]] for j in robot["joints"]}
    other = {"l": "r", "r": "l"}
    return {n: float(f"{(v + found[n[0] + other[n[1]] + n[2:]]) / 2:.3g}") for n, v in found.items()}


def mirrored(shape: dict) -> dict:
    """The same on the right side. Boxes lie in the leg plane or along the axes, so only places change."""
    flip = {k: MIRROR @ np.array(shape[k]) for k in ("at", "from", "to") if k in shape}
    return {**shape, **flip, **({"mirrored": True} if shape["type"] == "mesh" else {})}


PLACED_ON = {"head": "head_roll", "front": "torso", "back": "torso", "tail": "tail", "trunk": "torso"}


def starts(tree: dict[str, dict]) -> dict[str, np.ndarray]:
    """Where each body starts, from the origin of the chassis, all joints at zero."""
    out: dict[str, np.ndarray] = {}
    for name, body in tree.items():
        out[name] = out[body["parent"]] + np.array(body["at"]) if body["parent"] else np.zeros(3)
    return out


def later(expression: dict, tree: dict[str, dict]) -> tuple[list[dict], dict[str, float]]:
    """What is planned for the expression beyond what the December model carries, and how much each place may take."""
    where, begins = expression["mass"]["places"], starts(tree)
    planned = []
    for name, p in expression["parts"].items():
        extra = p["kg"] - p["in_model"] - (2 * BROW_RIDGE if name == "brows" else 0)    # the ridges are bodies already
        if p["status"] != "option" and abs(extra) > 1e-9:
            body = PLACED_ON[p["place"]]
            planned.append({"name": name, "kg": extra, "place": p["place"], "body": body,
                            "at": np.array(where[p["place"]]["at"]) / 1000 - begins[body], "from": p["basis"]})
    return planned, {name: p["most"] for name, p in where.items()}


def budget(tree: dict, planned: list[dict], reserve: dict[str, float], split: dict, robot: dict,
           expression: dict) -> dict:
    """The one table: what is known, what is guessed, what is kept free, and where the middle of it all is."""
    from simulation import december as D
    begins = starts(tree)
    parts = [(p["budget"], p["kg"], begins[name] + p["at"]) for name, body in tree.items() for p in body["parts"]]
    where = {name: np.array(p["at"]) / 1000 for name, p in expression["mass"]["places"].items()}

    def whole(more: list[tuple[float, np.ndarray]]) -> dict:
        everything = [(kg, at) for _, kg, at in parts] + more
        kg = sum(e[0] for e in everything)
        return {"kg": kg, "center": sum(e[0] * e[1] for e in everything) / kg}
    guessed = dict.fromkeys(("front_legs", "hind_legs", "trunk", "head", "tail"), 0.0)
    for name, body in tree.items():
        where_it_is = {"fl_": "front_legs", "fr_": "front_legs", "rl_": "hind_legs", "rr_": "hind_legs"}.get(
            name[:3], {"torso": "trunk", "tail": "tail"}.get(name, "head"))
        guessed[where_it_is] += sum(p["kg"] for p in body["parts"] if p["budget"] == "estimated")
    fill = {f"reserve_{name}": sum(p["kg"] for p in planned if p["place"] == name) for name in PLACED_ON}
    fill["reserve_back"] += fill.pop("reserve_trunk")               # the trunk has no place of its own: the closest one
    old = D.bodies()
    old_begins = starts(old)
    before = [(p["kg"], old_begins[name] + p["at"]) for name, b in old.items() for p in b["parts"]]
    kg = sum(b[0] for b in before)
    return {
        **{kind: sum(kg for k, kg, _ in parts if k == kind) for kind in BUDGET},
        "empty": whole([]),
        "planned": sum(p["kg"] for p in planned),
        "planned_fill": fill,
        "with_planned": whole([(p["kg"], where[p["place"]]) for p in planned]),
        "reserve": sum(reserve.values()),
        "with_reserve": whole([(most, where[name]) for name, most in reserve.items()]),
        "training_model": {"kg": kg, "center": sum(b[0] * b[1] for b in before) / kg},
        "estimated_split": guessed,
        "allowance_split": split,
    }


# --- the file ---------------------------------------------------------------------------------------------------------

HEADER = """\
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# Every mass that moves with one joint of the robot, once.
#
# Written by `python -m simulation.bodies` from the designs. Do not edit: change the design, or simulation/bodies.py.
# Nothing here has been weighed. The front legs are derived from the hind leg. Nobody has designed trunk and tail yet.
# The bodies of the head are still those of the training model, and what the drawn head weighs beyond them stands under
# `planned`. So read `from` and `budget` before you rely on a number.
#
# bodies      every rigid body, in the order of the simulated robot. Names are those of the training model.
#   parent    the body that carries it. null: the torso, which moves freely
#   joints    the joints between the parent and this body, in this order. Axes, limits and signs stand in robot.yaml
#             (legs) and expression.yaml (head and tail). [] is fixed. A body with two joints: nothing with a mass of
#             its own sits between them
#   at        where the body starts, from the start of its parent, with every joint at zero: the place of its joint
#   mass      kilograms, the sum of `parts`
#   center    center of mass, from the start of the body
#   inertia   [xx, yy, zz, xy, xz, yz] in kg·m² about the center of mass. xy, xz and yz as they stand in the matrix,
#             so with the sign that URDF and MuJoCo use
#   parts     what the body is made of. name, kg, at (its own center of mass), inertia (about that center),
#             id       part number or type, if it has one
#             pieces   how many small parts this line holds
#             from     CAD: volume of the drawn part times density, or a catalog mass | maker: data sheet or shop |
#                      calculated: from other numbers here | estimated: a guess, nobody has designed it |
#                      aim: what simulation/trunk_aims.yaml gives it, nobody has designed it
#             budget   known | estimated | aim: what a part may weigh, nobody has shown yet that it can |
#                      allowance: room for what the design does not have yet
#   shapes    what it looks like (look) and what it can touch (contact). box: size is half of each side. cylinder and
#             capsule: from, to and size, the radius. mesh: an outline in simulation/meshes.json, mirrored for the right
#             side. axes: directions of the shape's own x and y. The soles stand in robot.yaml (geometry.foot)
#   points    places with a name: sensors, tips of horns and tail
# planned     parts for the expression beyond what the bodies carry already, not in any sum above
# budget      what the whole robot weighs. empty: as it stands in `bodies`. with_planned: with `planned`.
#             with_reserve: with every place of expression.yaml's mass reserve full, the planned parts are in it then.
#             center from the chassis origin. planned_fill: `planned` told as masses for the four reserve bodies
# rubber      what gives way when the robot hits something. sole: the contact in MuJoCo's numbers, and how hard that
#             makes a foot. roll, pitch, flexion: N·m at which the rubber of these stops is squashed so far that metal
#             meets metal, the mean of both ends, from cad/leg/strength.py
# ease        how easily a leg joint moves, 1/(kg·m²). Only the simulated end stops need it
#
# Axes everywhere: x forward, y to the robot's left, z up, parallel to the chassis with every joint at zero. Meters,
# kilograms.
"""


def packed(m: np.ndarray, digits: int | None) -> list[float]:
    """[xx, yy, zz, xy, xz, yz]. The largest has so many digits that count, and the others end at the same decimal.

    Behind it there is only the dust of the arithmetic, and that is another one each time the CAD weighs the same part.
    """
    values = [float(v) for v in (m[0, 0], m[1, 1], m[2, 2], m[0, 1], m[0, 2], m[1, 2])]
    if digits is None or not max(values):
        return values
    decimals = digits - 1 - math.floor(math.log10(max(values)))
    return [round(v, decimals) + 0.0 for v in values]


def rounded(value, digits: int | None):
    """Plain numbers. digits: decimals for meters and kilograms. None: as they are."""
    if isinstance(value, dict):
        return {k: rounded(v, digits) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [rounded(v, digits) for v in value]
    if isinstance(value, (float, np.floating)):
        return (float(value) if digits is None else round(float(value), digits)) + 0.0
    return value


def finish(data: dict, digits: int | None = 6) -> dict:
    """Rounds everything, then adds up what stands in the file, so that a reader gets the same sums."""
    data = {**data, "bodies": dict(data["bodies"])}
    for name, body in data["bodies"].items():
        parts = [{**rounded({k: v for k, v in p.items() if k != "inertia"}, digits),
                  "inertia": packed(p["inertia"], digits)}
                 for p in body["parts"]]
        order = ("name", "id", "pieces", "kg", "at", "inertia", "from", "budget", "note")
        parts = [{k: p[k] for k in order if k in p} for p in parts]
        new = {k: body[k] for k in ("parent", "joints")} | {"at": rounded(body["at"], 10)}
        if parts:
            matrix = lambda i: np.array([[i[0], i[3], i[4]], [i[3], i[1], i[5]], [i[4], i[5], i[2]]])     # noqa: E731
            kg, center, inertia = summed([{"kg": p["kg"], "at": np.array(p["at"]), "inertia": matrix(p["inertia"])}
                                          for p in parts])
            new |= {"mass": rounded(kg, digits), "center": rounded(center, digits and digits + 2),
                    "inertia": packed(inertia, digits and digits + 1)}
        else:
            new |= {"mass": 0.0, "center": [0.0] * 3, "inertia": [0.0] * 6}
        data["bodies"][name] = new | {"parts": parts, "shapes": rounded(body["shapes"], digits),
                                      "points": rounded(body["points"], digits)}
    for key in ("budget", "planned"):
        if key in data:
            data[key] = rounded(data[key], 4 if key == "budget" else digits)
    return data


def text(data: dict, header: str) -> str:
    """One line for each part, shape and point."""
    line = lambda v: yaml.safe_dump(v, default_flow_style=True, sort_keys=False, width=10**6,               # noqa: E731
                                    allow_unicode=True).replace("\n...", "").strip()
    out = [header.rstrip()]
    for key, value in data.items():
        if key == "bodies":
            out.append("bodies:")
            for name, body in value.items():
                out.append(f"  {name}:")
                for k, v in body.items():
                    if k in ("parts", "shapes", "points"):
                        out += [f"    {k}:"] + [f"      - {line(e)}" for e in v] if v else [f"    {k}: []"]
                    else:
                        out.append(f"    {k}: {line(v)}")
        elif isinstance(value, dict):
            out += [f"{key}:"] + [f"  {k}: {line(v)}" for k, v in value.items()]
        elif isinstance(value, list):
            out += [f"{key}:"] + [f"  - {line(v)}" for v in value]
        else:
            out.append(f"{key}: {line(value)}")
    return "\n".join(out) + "\n"


# --- is it still true? ------------------------------------------------------------------------------------------------

def programs(first: str = "simulation/bodies.py") -> list[str]:
    """This program and everything in cad/, robot/ and simulation/ that it imports, and what that imports."""
    found, left = set(), [first]
    while left:
        file = left.pop()
        if file in found or file.split("/")[0] not in ("cad", "robot", "simulation") or not (ROOT / file).is_file():
            continue
        found.add(file)
        for node in ast.walk(ast.parse((ROOT / file).read_text(encoding="utf-8"))):
            if isinstance(node, ast.Import):
                left += [n.name.replace(".", "/") + ".py" for n in node.names]
            elif isinstance(node, ast.ImportFrom):          # one dot: from the folder of this file. Two: from above it
                folder = Path(file).parts[:-node.level] if node.level else ()
                module = "/".join([*folder, *(node.module.split(".") if node.module else ())])
                left += [f"{module}.py", *(f"{module}/{n.name}.py" for n in node.names)]
    return sorted(found - {"robot/definition.py"})          # what it returns is in made_from already


def fingerprint(value: str) -> str:
    return hashlib.sha256(value.encode()).hexdigest()[:16]


def made_from() -> dict[str, str]:
    """A fingerprint of every input. Comments and spaces in programs do not count, and only the numbers used here."""
    folders: dict[str, str] = {}
    for file in programs():
        folder, code = file.rpartition("/")[0], (ROOT / file).read_text(encoding="utf-8")
        folders[folder] = folders.get(folder, "") + re.sub(r'"""[\s\S]*?"""|(?<!\S)#.*|\s', "", code)
    out = {folder: fingerprint(code) for folder, code in folders.items()}
    out["cad/head"] = fingerprint((ROOT / "cad" / "head" / "shapes.json").read_text(encoding="utf-8"))
    if AIMS.exists():
        out[f"simulation/{AIMS.name}"] = fingerprint(json.dumps(yaml.safe_load(AIMS.read_text(encoding="utf-8"))))
    robot, expression = load(), yaml.safe_load(EXPRESSION.read_text(encoding="utf-8"))
    robot = {k: robot[k] for k in ("legs", "joints", "geometry", "drives", "chassis")}
    expression = {"joints": {n: [j[k] for k in ("at", "axis", "range_deg")] for n, j in expression["joints"].items()},
                  "places": expression["mass"]["places"], "camera": expression["room"]["camera"]["box"],
                  "parts": {n: [p[k] for k in ("place", "kg", "in_model", "status")]
                            for n, p in expression["parts"].items()}}
    out["robot/robot.yaml"] = fingerprint(json.dumps(robot, sort_keys=True))
    out["robot/expression.yaml"] = fingerprint(json.dumps(expression, sort_keys=True))
    return out


def moved_on() -> list[str]:
    """Inputs that have changed since the file was written."""
    written = yaml.safe_load(FILE.read_text(encoding="utf-8"))["made_from"] if FILE.exists() else {}
    now = made_from()
    return [name for name in {**now, **written} if written.get(name) != now.get(name)]


def write(data: dict, meshes: dict) -> None:
    FILE.write_text(text(data, HEADER), encoding="utf-8")
    rows = (f" {json.dumps(k)}: {json.dumps(v, separators=(',', ':'))}" for k, v in meshes.items())
    MESHES.write_text("{\n" + ",\n".join(rows) + "\n}\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="only compare, write nothing")
    if parser.parse_args().check:
        old = moved_on()
        print(f"{FILE.name} is up to date" if not old else
              f"{', '.join(old)} changed since {FILE.name} was written. Run: python -m simulation.bodies")
        return 1 if old else 0
    from simulation import leg_parts as P
    print("reading the hind leg, then the same with the front's drives", flush=True)
    try:
        import mujoco  # noqa: F401  needed only at the end, so better ask for it now
        write(*build({"hind": P.read(**P.drives("hind")), "fore": P.foreleg(P.read(**P.drives("fore")))}))
    except ModuleNotFoundError as missing:
        raise SystemExit(f"{missing.name} is not installed. To weigh the robot, this environment needs two sets of "
                         "packages: python -m pip install -r simulation/requirements.txt -r cad/requirements.txt"
                         ) from None
    print(f"wrote robot/{FILE.name} and simulation/{MESHES.name}. Now run: python robot/generate.py")
    return 0


if __name__ == "__main__":
    sys.exit(main())
