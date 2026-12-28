# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The room the legs need while they move: simple shapes of all four legs, placed at any joint angles.

    python -m cad.body.legs            reads the leg from cad/leg and writes leg_shapes.json again (about a minute)

leg_shapes.json holds one convex shape for each large part, in millimeters, so that a check over hundreds of poses takes
seconds and needs no CAD kernel. The hind leg and the cables on its hip come from cad/leg. **The foreleg is not drawn
yet**: its hip module, yoke and cables are the hind leg's, mirrored front to back, and its links are estimated from
robot/robot.yaml and the outlines of the drives. Shapes are convex, so they are a little larger than the real parts,
which is the safe side.

Frame of a leg: origin on the pitch axis in the leg plane, x forward, y outboard, z up, every joint at zero.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from functools import lru_cache
from itertools import product
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")      # before numpy: with several threads the cables take far longer

import manifold3d
import numpy as np

from robot.definition import load

ROBOT = load()
FILE = Path(__file__).with_name("leg_shapes.json")
JOINTS = {j["name"]: j for j in ROBOT["joints"]}
GEOMETRY = ROBOT["geometry"]
OFFSET = 1000 * GEOMETRY["leg_plane_offset"]
GROUPS = ("hip", "yoke", "thigh", "crank", "rod", "shank", "foot")
Solid = manifold3d.Manifold


# --- shapes -----------------------------------------------------------------------------------------------------------

@lru_cache
def shapes(end: str) -> dict[str, list[tuple[str, Solid]]]:
    """group -> (name, convex solid) of a left leg. end: "fore" or "hind"."""
    data = json.loads(FILE.read_text())[end]
    return {g: [(p["name"], Solid.hull_points(np.array(p["points"], float))) for p in data[g]] for g in GROUPS}


def points_of(end: str) -> dict[str, list[list[float]]]:
    """group -> every corner, for quick boxes."""
    data = json.loads(FILE.read_text())[end]
    return {g: [q for p in data[g] for q in p["points"]] for g in GROUPS}


# --- motion -----------------------------------------------------------------------------------------------------------

def _about(axis: str, at: tuple[float, float, float], degrees: float) -> np.ndarray:
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    out = np.eye(4)
    out[:3, :3] = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]]}[axis]
    p = np.array(at)
    out[:3, 3] = p - out[:3, :3] @ p
    return out


def place(leg: str, group: str, roll: float, pitch: float, flexion: float, ankle: float = 0.0) -> np.ndarray:
    """From a leg's own frame to the chassis frame, in millimeters. For a right leg it is a reflection too."""
    end, side = ROBOT["legs"][leg]["end"], ROBOT["legs"][leg]["side"]
    g = {k: (1000 * v[0], 0.0, 1000 * v[1]) for k, v in GEOMETRY[end].items() if isinstance(v, list)}
    knee, axis = g["knee"], g["drive_axis"]
    foot = (knee[0] + g["ankle"][0], 0.0, knee[2] + g["ankle"][2])
    bend = JOINTS[f"{leg}_flexion"]["axis"][1] * flexion
    move = np.eye(4)
    if group != "hip":
        move = _about("x", (0, -OFFSET, 0), roll)
    if group not in ("hip", "yoke"):
        move = move @ _about("y", (0, 0, 0), pitch)
    if group == "crank":
        move = move @ _about("y", axis, bend)
    if group == "rod":                  # it stays parallel to the upper link and follows the crank pin
        pin = _crank_pin(end)
        slide = np.eye(4)
        slide[:3, 3] = (_about("y", (0, 0, 0), bend)[:3, :3] - np.eye(3)) @ pin
        move = move @ slide
    if group in ("shank", "foot"):
        move = move @ _about("y", knee, bend)
    if group == "foot":
        move = move @ _about("y", foot, ankle)
    hip = [1000 * v for v in ROBOT["legs"][leg]["hip"]]
    to_chassis = np.eye(4)
    to_chassis[:3, 3] = hip[0], abs(hip[1]) + OFFSET, hip[2]
    move = to_chassis @ move
    if side < 0:
        flip = np.diag([1.0, -1.0, 1.0, 1.0])
        move = flip @ move                                  # a reflection: the shape comes out mirrored as well
    return move


def _crank_pin(end: str) -> np.ndarray:
    """From the crank's axis to its pin at zero: square to the line from hip to knee."""
    x, z = GEOMETRY[end]["knee"] if end == "hind" else (GEOMETRY[end]["knee"][0] - GEOMETRY[end]["drive_axis"][0],
                                                       GEOMETRY[end]["knee"][1] - GEOMETRY[end]["drive_axis"][1])
    r = 1000 * GEOMETRY[end]["crank_radius"] / math.hypot(x, z)
    return np.array([-z * r, 0.0, x * r])


def poses(leg: str, steps: tuple[int, int, int] = (4, 4, 4), limit: str = "soft_deg") -> list[tuple[float, ...]]:
    """A grid over the range the software allows, ends included."""
    axes = [np.linspace(*JOINTS[f"{leg}_{k}"][limit], n + 1) for k, n in zip(("roll", "pitch", "flexion"), steps)]
    return [tuple(float(v) for v in q) for q in product(*axes)]


def _depends(group: str, q: tuple[float, float, float]) -> tuple[float, ...]:
    """The joint angles that move a group: poses that agree in these need only one look."""
    return {"hip": (), "yoke": q[:1], "thigh": q[:2]}.get(group, q)


def _box(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    return points.min(0), points.max(0)


def clearance(solid: Solid, legs: tuple[str, ...] = ("fl", "fr", "rl", "rr"), reach: float = 30.0,
              steps: tuple[int, int, int] = (4, 4, 4), skip: tuple[str, ...] = (),
              limit: str = "soft_deg") -> tuple[float, str]:
    """The smallest gap between a solid in the chassis frame and the moving legs, and where. `reach`: at least that."""
    x0, y0, z0, x1, y1, z1 = solid.bounding_box()
    low, high = np.array([x0, y0, z0]) - reach, np.array([x1, y1, z1]) + reach
    best, where = reach, ""
    for leg in legs:
        end = ROBOT["legs"][leg]["end"]
        for group in GROUPS:
            if group in skip:
                continue
            corners = [np.array(p["points"], float) for p in _raw(end)[group]]
            for key in dict.fromkeys(_depends(group, q) for q in poses(leg, steps, limit)):
                q = (*key, 0.0, 0.0, 0.0)[:3]
                move = place(leg, group, *q)
                for (name, body), pts in zip(shapes(end)[group], corners):
                    a, b = _box(pts @ move[:3, :3].T + move[:3, 3])
                    if (a > high).any() or (b < low).any():
                        continue
                    gap = solid.min_gap(body.transform(move[:3, :4]), best) if best > 0 else 0.0
                    if gap < best:
                        best, where = gap, f"{leg} {name} at " + "/".join(f"{v:.0f}" for v in key)
                        if best <= 0:
                            return 0.0, where
    return best, where


@lru_cache
def _raw(end: str) -> dict:
    return json.loads(FILE.read_text())[end]


def swept(leg: str, steps: tuple[int, int, int] = (4, 4, 4), groups: tuple[str, ...] = GROUPS) -> Solid:
    """Everything a leg passes through in the software's range, for pictures: a union of still positions."""
    found = []
    end = ROBOT["legs"][leg]["end"]
    for group in groups:
        for key in dict.fromkeys(_depends(group, q) for q in poses(leg, steps)):
            move = place(leg, group, *(*key, 0.0, 0.0, 0.0)[:3])
            found += [body.transform(move[:3, :4]) for _, body in shapes(end)[group]]
    return Solid.batch_boolean(found, manifold3d.OpType.Add)


# --- reading them from the CAD ----------------------------------------------------------------------------------------

def _hull(points: np.ndarray, digits: int = 1) -> list[list[float]]:
    body = Solid.hull_points(np.asarray(points, float)).simplify(0.4)
    return sorted({tuple(round(float(v), digits) for v in p) for p in body.to_mesh().vert_properties[:, :3]})


def _inside(points: np.ndarray, hull_points: list, slack: float) -> bool:
    from scipy.spatial import ConvexHull
    planes = ConvexHull(np.array(hull_points)).equations
    return bool((points @ planes[:, :3].T + planes[:, 3]).max() <= slack)


def _disc(at: tuple[float, float], r: float, y: tuple[float, float], n: int = 20) -> list[tuple[float, float, float]]:
    """Corners of a round disc across the leg plane, drawn outside the true circle."""
    r = r / math.cos(math.pi / n)
    corners = [math.tau * (k + 0.5) / n for k in range(n)]
    return [(at[0] + r * math.cos(a), v, at[1] + r * math.sin(a)) for v in y for a in corners]


def _cables() -> dict[str, list[tuple[str, np.ndarray]]]:
    """The cables on hip and yoke in short pieces. One that crosses the roll joint takes the room of its whole swing.

    Left out: single wires close to the bracket, and the cable of the knee drive, which stays outside of the leg.
    """
    from cad.leg import cables as C
    from cad.leg import layout as L
    ball = Solid.sphere(1.05 * C.BUNDLE_D / 2, 8).to_mesh().vert_properties[:, :3]
    span = [JOINTS[f"{leg}_roll"]["soft_deg"] for leg in ROBOT["legs"]]
    rolls = np.linspace(min(s[0] for s in span), max(s[1] for s in span), 5)

    def pieces(name: str, *lines: np.ndarray, step: int = 3) -> list[tuple[str, np.ndarray]]:
        return [(f"cable {name}", np.vstack([ball + line[k] for line in lines for k in (n, n + step)]))
                for n in range(0, len(lines[0]) - step, step)]
    hip = []
    for name, loop in C.still().items():
        if not name.endswith(("JP", "JN")):
            hip += pieces(name, C.shape(loop))
    for loop in C.loops():
        if loop.joint == "roll":
            lines = [C.shape(loop, (r, 0, 0, 0)) for r in rolls]
            hip += [p for pair in zip(lines, lines[1:]) for p in pieces(loop.name, *pair)]
    start, middle, end = C.M.guide_path()
    held = [(*p, L.TOP[1] + C.M.SADDLE_H) for p in (C.M.GUIDE_START, start, middle, end, C.M.GUIDE_END)]
    return {"hip": hip, "yoke": pieces("in the guide", np.array(held), step=1)}


def record() -> dict:
    """Reads the leg's CAD. Screws and pins are left out: they are inside other parts or stand out by less than 3 mm."""
    from cad.common.clearance import mesh
    from cad.common.drives import DRIVES, Drive
    from cad.common.fasteners import Screw
    from cad.leg import layout as L
    from cad.leg.assembly import leg as hind_leg

    assembly = hind_leg()
    found: dict[str, list[tuple[str, np.ndarray]]] = {g: [] for g in GROUPS}
    for item in assembly.items:
        if item.group not in found or isinstance(item.thing, Screw) or "dowel" in item.name:
            continue
        found[item.group].append((item.name, mesh(item.shape, 0.4, 0.35).to_mesh().vert_properties[:, :3]))
        if isinstance(item.thing, Drive):
            for n, plug in enumerate(item.thing.plug_space().vals()):
                for k, solid in enumerate(plug.Solids()):
                    corners = np.array([v.toTuple() for v in solid.moved(item.loc).Vertices()])
                    found[item.group].append((f"{item.name} plug {n + k + 1}", corners))
    hind: dict[str, list[dict]] = {}
    for group, bodies in found.items():
        kept: list[dict] = []
        for name, pts in sorted(bodies, key=lambda b: -np.prod(np.ptp(b[1], axis=0))):
            if not any(_inside(pts, k["points"], 1.0) for k in kept):
                kept.append({"name": name, "points": _hull(pts)})
        hind[group] = kept
    for group, bodies in _cables().items():
        hind[group] += [{"name": name, "points": _hull(pts)} for name, pts in bodies]

    # The foreleg: hip and yoke mirrored front to back, foot as it is, links from the robot definition.
    fore = {g: [{"name": p["name"], "points": sorted([round(-x, 1) + 0.0, y, z] for x, y, z in p["points"])}
                for p in hind[g]] for g in ("hip", "yoke")}
    g = {k: tuple(1000 * x for x in v) for k, v in GEOMETRY["fore"].items() if isinstance(v, list)}
    drive = DRIVES["X6"]
    knee, ankle = g["knee"], (g["knee"][0] + g["ankle"][0], g["knee"][1] + g["ankle"][1])
    plates = (L.THIGH_IN[1], L.THIGH_OUT[0])
    x, _, z = _crank_pin("fore")
    r = 1000 * GEOMETRY["fore"]["crank_radius"] + 9.0

    def shape(name: str, *discs: list) -> dict:
        return {"name": f"{name} (estimated)", "points": _hull(np.array([c for d in discs for c in d]))}
    motor, outer = g["drive_axis"], L.THIGH_OUT[0]
    fore["thigh"] = [
        shape("upper link", _disc((0, 0), 25, plates), _disc(motor, 40, plates), _disc(knee, 24, plates)),
        shape("elbow drive X6", _disc(motor, drive.body_d / 2, (outer, outer + drive.back))),
        shape("outer stub axle", _disc((0, 0), 12, (outer, L.ARM[0] + 2)))]
    fore["crank"] = [shape("elbow crank", _disc(motor, r, (L.CRANK_BEARING[1], L.CRANK_HUB[0])))]
    top, bottom, rod = (motor[0] + x, motor[1] + z), (knee[0] + x, knee[1] + z), (-L.ROD_HALF, L.ROD_HALF)
    fore["rod"] = [shape("elbow rod", _disc(top, 9, rod), _disc(bottom, 9, rod))]
    links = (L.LINK_IN[1], L.LINK_OUT[0])
    fore["shank"] = [shape("lower link", _disc(knee, 16, links), _disc(bottom, 9, links), _disc(ankle, 14, links))]
    hip_to_ankle = np.array([ankle[0] - L.ANKLE[0], 0.0, ankle[1] - L.ANKLE[1]])
    fore["foot"] = [{"name": p["name"], "points": sorted([round(float(v), 1) for v in np.array(q) + hip_to_ankle]
                                                         for q in p["points"])} for p in hind["foot"]]
    return {"made_from": made_from(), "hind": hind, "fore": fore}


def made_from() -> str:
    """A fingerprint of the programs that draw the leg and of the robot's sizes that they use.

    test_placeholders.py compares it with the file. If it differs, the test reads the leg again and compares the shapes.
    Comments, explanations and spaces do not count.
    """
    names = ("leg/layout", "leg/shapes", "leg/model", "leg/bought", "leg/cables", "leg/assembly", "common/drives")
    programs = "".join((FILE.parents[1] / f"{name}.py").read_text() for name in names)
    programs = re.sub(r'"""[\s\S]*?"""|(?<!\S)#.*|\s', "", programs)
    sizes = [GEOMETRY, ROBOT["legs"], {n: j["soft_deg"] for n, j in JOINTS.items()}]
    return hashlib.sha256((programs + json.dumps(sizes, sort_keys=True)).encode()).hexdigest()[:16]


def same(a: dict, b: dict, slack: float = 0.3) -> bool:
    """Are these two records of the same leg? Shape by shape: the same names, and the same extent within `slack`."""
    for end, group in product(("hind", "fore"), GROUPS):
        if [p["name"] for p in a[end][group]] != [p["name"] for p in b[end][group]]:
            return False
        for p, q in zip(a[end][group], b[end][group]):
            (low, high), (low_b, high_b) = (_box(np.array(s["points"], float)) for s in (p, q))
            if max(abs(low - low_b).max(), abs(high - high_b).max()) > slack:
                return False
    return True


def main() -> None:
    data = record()
    lines = ["{", f' "made_from": {json.dumps(data["made_from"])},']
    for end in ("hind", "fore"):
        lines.append(f' "{end}": {{')
        for g in GROUPS:
            lines.append(f'  "{g}": [')
            lines.append(",\n".join("   " + json.dumps(p, separators=(",", ":")) for p in data[end][g]))
            lines.append("  ]" + ("," if g != GROUPS[-1] else ""))
        lines.append(" }" + ("," if end == "hind" else ""))
    FILE.write_text("\n".join(lines) + "\n}\n")
    count = sum(len(data[e][g]) for e in ("hind", "fore") for g in GROUPS)
    print(f"{FILE.name}: {count} shapes, {FILE.stat().st_size // 1024} kB")


if __name__ == "__main__":
    main()
