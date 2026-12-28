# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The room that robot/expression.yaml keeps free, as solids, and the head and tail that move in it.

    python -m cad.body.room            prints every gap (about half a minute)
    python -m cad.body.room --record   reads the shapes of head, tail and trunk from the training model again

The shapes of head and tail are placeholders: they come from the training model, and so does the place of everything in
the trunk. Lengths are millimeters in the chassis frame of robot.yaml, with every joint at zero.
"""

from __future__ import annotations

import json
import math
import sys
from collections.abc import Callable, Iterable, Iterator
from functools import lru_cache
from itertools import product
from pathlib import Path

import manifold3d
import numpy as np

from cad.body import legs
from cad.body.posture import expression

HERE = Path(__file__).parent
FILES = {"head": HERE.parent / "head" / "shapes.json", "tail": HERE.parent / "tail" / "shapes.json",
         "trunk": HERE / "trunk_parts.json"}
Solid = manifold3d.Manifold
E = expression()
ROOM, JOINTS, GUARD = E["room"], E["joints"], E["guard"]

# Things of the training model that the reserved room replaces. They are not checked against it.
REPLACED = {
    "neck_cradle": "neck_base, neck_column and neck_pivot",
    "xl430_w250_tail_yaw_case": "tail_base",
    "audio_and_servo_bus_adapter": "supply, voice and the controllers in head and tail",
    "oak_d_lite": "camera, at its new place in the chest",
    "oak_d_usb_c_lock_cable": "the camera's cable goes with it",
    "drop_bracket": "the hip modules of cad/leg", "boom": "the hip modules of cad/leg",
    "fore_plate": "the hip modules of cad/leg", "hind_plate": "the hip modules of cad/leg",
    "roll_stator": "the hip modules of cad/leg",
    "shoulder_crossmember": "a chassis for the hip modules, not drawn yet. The front cables pass where this one is",
    "tof_mount": "thin rods to two distance sensors, to be laid around the voice box",
    "build_allowance": "a mass without a place", "reserve_small_parts_est": "a mass without a place",
}


# --- solids -----------------------------------------------------------------------------------------------------------

def box(spec: list[list[float]]) -> Solid:
    low, high = zip(*spec)
    return Solid.cube([b - a for a, b in zip(low, high)]).translate(low)


# The front rib of the model's body stands where the neck of cad/head has the servo that nods. So the skin of the body has
# to end this much further back, in mm. The frill hides the place.
RIB_BACK = 10.0


@lru_cache
def shapes(where: str) -> dict[str, Solid]:
    """The placeholder's pieces: closed surfaces, and round ones given by center and half axes."""
    out = {}
    for name, piece in json.loads(FILES[where].read_text())["pieces"].items():
        if "faces" in piece:
            mesh = manifold3d.Mesh(np.array(piece["points"], np.float32), np.array(piece["faces"], np.uint32))
            out[name] = Solid(mesh)
        elif "half_axes" in piece:
            out[name] = Solid.sphere(1.0, 32).scale(piece["half_axes"]).translate(piece["center"])
        else:
            back = RIB_BACK if "rib_4" in name else 0.0
            out[name] = box(piece["box"]).translate([-back, 0, 0])
    return out


def ribs() -> dict[float, list[list[float]]]:
    """The body's skin as lines around the robot: x, and the corners y and z of each line."""
    found = {float(x): line for x, line in json.loads(FILES["trunk"].read_text())["ribs"].items()}
    front = max(found)
    return {x - RIB_BACK if x == front else x: line for x, line in found.items()}


def union(solids) -> Solid:
    return Solid.batch_boolean(list(solids), manifold3d.OpType.Add)


@lru_cache
def head_outline() -> Solid:
    """Skull, frill and horns in one piece, without the jaw. The training model's shape, and no hole in it."""
    return union(shapes("head")[n] for n in ("skull", "frill", "left brow horn", "right brow horn", "nose horn"))


@lru_cache
def head_shell() -> Solid:
    """The same with the hole for the neck. The model's skull is narrow, so the hole takes its whole rear half."""
    return head_outline() - box(ROOM["neck_opening"]["box"])


@lru_cache
def neck() -> Solid:
    return union(box(ROOM[n]["box"]) for n in ("neck_port", "neck_base", "neck_column", "neck_pivot"))


# --- motion -----------------------------------------------------------------------------------------------------------

def turn(joint: str, degrees: float) -> np.ndarray:
    """4 x 4 matrix: a turn about one joint of expression.yaml."""
    axis, at = np.array(JOINTS[joint]["axis"], float), np.array(JOINTS[joint]["at"], float)
    a = math.radians(degrees)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    out = np.eye(4)
    out[:3, :3] = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
    out[:3, 3] = at - out[:3, :3] @ at
    return out


def head_move(pitch: float = 0.0, yaw: float = 0.0, roll: float = 0.0) -> np.ndarray:
    return turn("neck_pitch", pitch) @ turn("neck_yaw", yaw) @ turn("neck_roll", roll)


def tail_move(yaw: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    return turn("tail_yaw", yaw) @ turn("tail_pitch", pitch)


def moved(solid: Solid, matrix: np.ndarray) -> Solid:
    return solid.transform(matrix[:3, :4])


def _sums(legs: bool) -> list[tuple[dict[str, float], float]]:
    """The rules of `guard` in expression.yaml: what counts how much, and the most that it may add up to. In a sum the
    first gives way first. legs: with the two rules for a body that has front legs."""
    most = GUARD["with_half_the_turn"]
    always = [({"jaw": 1, "down": 1}, GUARD["nose_down_plus_jaw"]),
              ({"neck_roll": 1, "up": 2}, GUARD["twice_nose_up_plus_tilt"])]
    return always + [({"jaw": 1, "down": 1, "neck_yaw": 0.5}, most["nose_down_plus_jaw"]),
                     ({"neck_roll": 1, "up": 1, "neck_yaw": 0.5}, most["nose_up_plus_tilt"])] * legs


def head_allowed(pitch: float, roll: float = 0.0, jaw: float = 0.0, yaw: float | None = None) -> bool:
    """Does the guard allow these angles? With yaw: beside front legs too. Without: on a desk stand."""
    parts = {"down": max(0.0, pitch), "up": max(0.0, -pitch), "neck_roll": abs(roll), "jaw": jaw,
             "neck_yaw": abs(yaw or 0.0)}
    return all(sum(k * parts[p] for p, k in shares.items()) <= most + 1e-6
               for shares, most in _sums(yaw is not None))


def within(pose: dict[str, float], joint: str, beyond: float = 0.0, legs: bool = False) -> dict[str, float]:
    """The same angles inside the guard: `joint` keeps its angle, the others give way. Takes numbers or whole arrays.
    beyond: degrees that do not count, because a hard stop lies that far behind the range. legs: see _sums()."""
    out = dict(pose)
    for shares, most in _sums(legs):
        size = {}
        for part in shares:
            j = {"down": "neck_pitch", "up": "neck_pitch"}.get(part, part)
            if j in out:
                size[part] = j, np.maximum(0.0, {"down": out[j], "up": -out[j]}.get(part, np.abs(out[j])) - beyond)
        over = sum(shares[part] * q for part, (_, q) in size.items()) - most
        for part, (j, q) in size.items():
            if j != joint:
                less = np.clip(over / shares[part], 0.0, q)
                out[j] = np.where(less > 0, np.sign(out[j]) * (q - less + beyond), out[j])
                over = over - shares[part] * less
    return out


def walk(gap_at: Callable[[dict[str, float], float], float], gap: float, pose: dict[str, float],
         step: dict[str, float], ends: dict[str, tuple[float, float]], beyond: float = 0.0, legs: bool = False
         ) -> tuple[float, dict[str, float]]:
    """From one pose to the smallest gap near it, along the edge of the guard too: some gaps hide between the angles
    that are tried. gap_at: the gap in a pose, looked for up to a distance. step: the first steps in degrees, ends: how
    far each joint may go."""
    part = 1.0
    while part > 0.1:
        for j, (low, high) in ends.items():
            for way in (part, -part):
                trial = within({**pose, j: min(max(pose[j] + way * step[j], low), high)}, j, beyond, legs)
                trial = {k: float(q) for k, q in trial.items()}
                if trial != pose and (new := gap_at(trial, gap)) < gap:
                    gap, pose = new, trial
        part /= 2
    return gap, pose


def _grid(joint: str, n: int) -> list[float]:
    low, high = JOINTS[joint]["range_deg"]
    return sorted({float(v) for v in np.linspace(low, high, n)} | {0.0})


def head_positions(n: tuple[int, int, int] = (5, 5, 5), legs: bool = False) -> Iterator[tuple[float, float, float]]:
    """Pitch, yaw and roll over their whole range. What the guard forbids is taken back to its edge: once the others
    give way to the pitch, once to the yaw. legs: with the rules for front legs."""
    joints, seen = ("neck_pitch", "neck_yaw", "neck_roll"), set()
    for angles in product(*(_grid(j, k) for j, k in zip(joints, n))):
        for kept in joints[:2]:
            pose = within(dict(zip(joints, angles)), kept, legs=legs)
            at = tuple(round(float(pose[j]), 3) for j in joints)
            if at not in seen:
                seen.add(at)
                yield at


def tail_positions(n: tuple[int, int] = (5, 5)) -> Iterator[tuple[float, float]]:
    return product(_grid("tail_yaw", n[0]), _grid("tail_pitch", n[1]))


# --- what may be in the way -------------------------------------------------------------------------------------------

# Where head and tail can get to, from and to along x, y and z. Leg parts outside these boxes need no look.
REACH = {"fore": [[200, 600], [-330, 330], [-160, 300]], "hind": [[-700, -330], [-330, 330], [-160, 200]]}


@lru_cache
def legs_near(end: str, steps: tuple[int, int, int] = (4, 4, 4)) -> Solid:
    """Everything that both legs of one end pass through in the neighborhood of the head or the tail.

    A roll drive has two sockets, one up and one down, and only one of them gets a plug. On the front hips it has to be
    the lower one: the chin passes over them.
    """
    low, high = np.array(REACH[end], float).T
    found = []
    for leg, group in product([n for n, leg in legs.ROBOT["legs"].items() if leg["end"] == end], legs.GROUPS):
        for key in dict.fromkeys(legs._depends(group, q) for q in legs.poses(leg, steps)):
            place = legs.place(leg, group, *(*key, 0.0, 0.0, 0.0)[:3])
            for name, body in legs.shapes(end)[group]:
                here = moved(body, place)
                b = here.bounding_box()
                empty = end == "fore" and name == "roll drive plug 1"
                if (np.array(b[:3]) < high).all() and (np.array(b[3:]) > low).all() and not empty:
                    found.append(here)
    return union(found) ^ box(REACH[end])


@lru_cache
def trunk() -> dict[str, Solid]:
    """What the training model puts into the trunk, without what the reserved room replaces."""
    return {n: s for n, s in shapes("trunk").items() if not any(r in n for r in REPLACED)}


@lru_cache
def camera_view(wide: float = 80.0, high: float = 60.0, far: float = 300.0) -> Solid:
    """What a camera in the chest sees: a pyramid from the front of its box, so many degrees wide and high."""
    x, y, z = ROOM["camera"]["box"]
    lens = np.array([x[1], sum(y) / 2, sum(z) / 2])
    across, up = (far * math.tan(math.radians(a / 2)) for a in (wide, high))
    return Solid.hull_points(np.array([lens, *(lens + [far, s * across, t * up] for s in (-1, 1) for t in (-1, 1))]))


# --- gaps -------------------------------------------------------------------------------------------------------------

Gap = tuple[float, str]


def _least(found: Iterator[tuple[float, str]], reach: float) -> Gap:
    return min(found, key=lambda g: g[0], default=(reach, ""))


def _apart(a: Solid, b: Solid) -> float:
    """Between the boxes around two solids: never more than the true gap, and found at once."""
    p, q = np.array(a.bounding_box()), np.array(b.bounding_box())
    return float(np.linalg.norm(np.maximum(0, np.maximum(p[:3] - q[3:], q[:3] - p[3:]))))


def fixed_boxes() -> dict[str, Solid]:
    return {n: box(r["box"]) for n, r in ROOM.items() if r["with"] == "trunk"}


@lru_cache
def _to_legs(spec: tuple, reach: float, steps: tuple[int, int, int]) -> Gap:
    return legs.clearance(box(spec), reach=reach, steps=steps)


def gap_to_legs(name: str, reach: float = 30.0, steps: tuple[int, int, int] = (4, 4, 4)) -> Gap:
    return _to_legs(tuple(map(tuple, ROOM[name]["box"])), reach, steps)


# Boxes that belong together: they touch, or one lies in the other.
TOGETHER = [{"neck_port", "neck_base", "neck_column", "neck_pivot", "cable_front", "plugs_front"},
            {"tail_port", "tail_base", "tail_servo", "tail_pivot", "cable_rear", "plugs_rear"},
            {"cable_front", "slack_front"}, {"cable_rear", "plugs_rear", "slack_rear"},
            {"cable_front", "cable_chest", "plugs_camera", "camera", "voice"},
            {"back_port", "back_bay"}]


def gap_to_others(name: str, reach: float = 30.0) -> Gap:
    """To every other reserved box and to everything in the trunk of the training model."""
    own = {name}.union(*(group for group in TOGETHER if name in group))
    here = box(ROOM[name]["box"])
    others = {n: s for n, s in (fixed_boxes() | trunk()).items() if n not in own}
    return _least(((here.min_gap(s, reach), n) for n, s in others.items()), reach)


Move = Callable[[dict[str, float]], np.ndarray]


def _closest(solid: Solid, bodies: dict[str, tuple[Solid, Move]], poses: list[dict[str, float]], step: dict[str, float],
             reach: float) -> Gap:
    """The smallest gap of some moving bodies to one that stands still: in the poses of a table, then between them."""
    best: Gap = (reach, "")
    for name, (body, move) in bodies.items():
        def gap_at(pose: dict[str, float], most: float) -> float:
            now = moved(body, move(pose))
            if most <= 0 or _apart(solid, now) >= most:
                return most
            return solid.min_gap(now, most)
        starts: dict[int, tuple[float, dict[str, float]]] = {}      # the best pose per 10 degrees of the first joint
        for pose in poses:
            pose = {j: q for j, q in pose.items() if name == "jaw" or j != "jaw"}
            first = round(next(iter(pose.values())) / 10)
            if (new := gap_at(pose, least := starts.get(first, (reach, {}))[0])) < least:
                starts[first] = new, pose
        for gap, pose in sorted(starts.values(), key=lambda s: s[0])[:4]:
            found, at = walk(gap_at, gap, pose, step, {j: JOINTS[j]["range_deg"] for j in pose}, legs=True)
            if found < best[0]:
                best = found, f"{name} at " + ", ".join(f"{j.split('_')[-1]} {q:.0f}" for j, q in at.items())
    return best


def head_gaps(n: tuple[int, int, int] = (5, 5, 5), reach: float = 40.0) -> dict[str, Gap]:
    """The smallest gap of the moving head to each thing of the robot, over all positions that the guard allows."""
    around = {"front legs": legs_near("fore"), "neck": neck(), "camera's view": camera_view(),
              **{n: box(ROOM[n]["box"]) for n in ("voice", "camera", "cable_chest", "back_bay")},
              "trunk": union(trunk()[n] for n in trunk() if "rib" in n or "seam" in n)}
    poses = []
    for (pitch, yaw, roll), jaw in product(head_positions(n, legs=True), JOINTS["jaw"]["range_deg"]):
        pose = within({"neck_pitch": pitch, "neck_yaw": yaw, "neck_roll": roll, "jaw": jaw}, "neck_pitch", legs=True)
        poses.append({j: float(q) for j, q in pose.items()})

    def head(pose: dict[str, float]) -> np.ndarray:
        return head_move(pose["neck_pitch"], pose["neck_yaw"], pose["neck_roll"])
    bodies = {"head": (head_shell(), head),
              "jaw": (shapes("head")["jaw"], lambda pose: head(pose) @ turn("jaw", pose["jaw"]))}
    step = _half_steps(poses[0], (*n, 3))
    # the jaw's round placeholder reaches into the neck's hole
    return {thing: _closest(solid, bodies if thing != "neck" else {"head": bodies["head"]}, poses, step, reach)
            for thing, solid in around.items()}


def _half_steps(joints: Iterable[str], n: tuple[int, ...]) -> dict[str, float]:
    """Half of what lies between two angles of a table with so many angles for each joint."""
    return {j: (JOINTS[j]["range_deg"][1] - JOINTS[j]["range_deg"][0]) / (2 * k - 2) for j, k in zip(joints, n)}


def tail_gaps(n: tuple[int, int] = (5, 5), reach: float = 40.0) -> dict[str, Gap]:
    body = shapes("tail")["tail"] - box(ROOM["tail_opening"]["box"])
    fixed = union(box(ROOM[n]["box"]) for n in ("tail_port", "tail_base", "tail_servo", "tail_pivot"))
    poses = [{"tail_yaw": yaw, "tail_pitch": pitch} for yaw, pitch in tail_positions(n)]
    move = {"tail": (body, lambda pose: tail_move(*pose.values()))}
    return {thing: _closest(solid, move, poses, _half_steps(poses[0], n), reach)
            for thing, solid in (("hind legs", legs_near("hind")), ("foot of the tail", fixed))}


def sweep(which: str) -> tuple[np.ndarray, np.ndarray]:
    """How far the placeholder of head or tail gets while it moves: lowest and highest x, y and z from its port."""
    ends = []
    for angles in head_positions((9, 9, 7)) if which == "head" else tail_positions((7, 7)):
        move = head_move(*angles) if which == "head" else tail_move(*angles)
        for name, solid in shapes(which).items():
            wide = min(JOINTS["jaw"]["range_deg"][1], GUARD["nose_down_plus_jaw"] - max(0.0, angles[0]))
            ends.append(moved(solid, move @ turn("jaw", wide) if name == "jaw" else move).bounding_box())
    low, high = np.array(ends)[:, :3].min(axis=0), np.array(ends)[:, 3:].max(axis=0)
    port = np.array(E["ports"]["places"]["neck" if which == "head" else "tail"]["at"], float)
    return low - port, high - port


def to_the_skin(solid: Solid, where: str, reach: float = 20.0) -> float:
    """From something inside to the outside of the placeholder. where: head (its skull) or tail. 0: it sticks out."""
    skin = shapes(where)["skull" if where == "head" else "tail"]
    b = skin.bounding_box()
    air = box([[a - 2 * reach, c + 2 * reach] for a, c in zip(b[:3], b[3:])]) - skin
    return solid.min_gap(air, reach)


# --- reading the training model ---------------------------------------------------------------------------------------

def _closed(points: np.ndarray, faces: np.ndarray) -> tuple[list, list]:
    """Corners at the same place become one, and all triangles are turned the same way round."""
    u, inverse = np.unique(np.round(points, 2), axis=0, return_inverse=True)
    tri = [tuple(t) for t in inverse.reshape(-1)[faces]]
    edges: dict[tuple, list] = {}
    for n, t in enumerate(tri):
        for e in zip(t, t[1:] + t[:1]):
            edges.setdefault(tuple(sorted(e)), []).append((n, e))
    flip: dict[int, bool] = {}
    for start in range(len(tri)):
        waiting = [] if start in flip else [start]
        flip.setdefault(start, False)
        while waiting:
            n = waiting.pop()
            for e in zip(tri[n], tri[n][1:] + tri[n][:1]):
                for other, edge in edges[tuple(sorted(e))]:
                    if other not in flip:
                        flip[other] = flip[n] ^ (edge == e)
                        waiting.append(other)
    out = np.array([t[::-1] if flip[n] else t for n, t in enumerate(tri)])
    if np.einsum("ij,ij->i", u[out[:, 0]], np.cross(u[out[:, 1]], u[out[:, 2]])).sum() < 0:
        out = out[:, ::-1]
    return u.tolist(), out.tolist()


NAMES = {"hollow_skull_equivalent": "skull", "frill_pa11_panel": "frill", "left_brow_horn_tpu": "left brow horn",
         "right_brow_horn_tpu": "right brow horn", "nasal_horn_tpu": "nose horn", "jaw_inertia": "jaw",
         "left_eye": "left eye", "right_eye": "right eye", "tail_shell_and_flex_core": "tail"}


def record() -> None:
    """Writes the three files of shapes from the training model as this repository rebuilds it. Needs mujoco."""
    import mujoco as mj

    from cad.body.model import build
    model = build(ours=False)
    data = mj.MjData(model)
    mj.mj_kinematics(model, data)
    origin = data.xpos[model.body("chassis").id].copy()
    pieces: dict[str, dict] = {"head": {}, "tail": {}, "trunk": {}}
    ribs: dict[str, dict[tuple, None]] = {}
    for i in range(model.ngeom):
        name, body, kind = model.geom(i).name, model.body(model.geom_bodyid[i]).name, model.geom_type[i]
        at, turned = 1000 * (data.geom_xpos[i] - origin), data.geom_xmat[i].reshape(3, 3)
        half = 1000 * model.geom_size[i]
        where = {"tail": "tail", "chassis": "trunk"}.get(body, "head")
        if name in NAMES and kind == mj.mjtGeom.mjGEOM_MESH:
            k = model.geom_dataid[i]
            v, f = model.mesh_vertadr[k], model.mesh_faceadr[k]
            points = at + 1000 * model.mesh_vert[v:v + model.mesh_vertnum[k]] @ turned.T
            corners, faces = _closed(points, model.mesh_face[f:f + model.mesh_facenum[k]])
            pieces[where][NAMES[name]] = {"points": corners, "faces": faces}
        elif name in NAMES:
            pieces[where][NAMES[name]] = {"center": np.round(at, 1).tolist(), "half_axes": np.round(half, 1).tolist()}
        elif where == "trunk" and "contact" not in name and "collision" not in name:
            if kind == mj.mjtGeom.mjGEOM_BOX:
                reach = np.abs(turned) @ half
            else:                                               # rods and cylinders: the box around them
                reach = np.abs(turned[:, 2]) * half[1] + half[0] * (
                    1.0 if kind == mj.mjtGeom.mjGEOM_CAPSULE else np.sqrt(1 - turned[:, 2] ** 2))
            pieces["trunk"][name] = {"box": np.round(np.stack([at - reach, at + reach], 1), 1).tolist()}
            if "rib" in name:                                   # its two ends, across the robot and up
                ends = [tuple(np.round((at + s * half[1] * turned[:, 2])[1:], 1) + 0.0) for s in (-1, 1)]
                ribs.setdefault(f"{at[0]:.0f}", {}).update(dict.fromkeys(tuple(map(float, e)) for e in ends))
    # around each rib from the robot's right side over the back to its left
    arcs = {x: sorted(map(list, ends), key=lambda e: math.atan2(-e[0], e[1] - 20))[::-1] for x, ends in ribs.items()}
    for where, found in pieces.items():
        lines = ",\n".join(f"  {json.dumps(n)}: {json.dumps(p, separators=(',', ':'))}" for n, p in found.items())
        extra = f' "ribs": {json.dumps(arcs)},\n' if where == "trunk" else ""
        FILES[where].write_text('{\n "source": "training model, rebuilt by hardware/triceratops_build/validation60",\n'
                                + extra + ' "pieces": {\n' + lines + "\n }\n}\n")
        size = FILES[where].stat().st_size // 1024
        print(f"{FILES[where].relative_to(HERE.parents[1])}: {len(found)} pieces, {size} kB")


def main() -> None:
    if "--record" in sys.argv:
        record()
        return
    print("Room of the trunk: gap to the moving legs | to the next thing in the trunk")
    for name in fixed_boxes():
        (a, leg), (b, other) = gap_to_legs(name), gap_to_others(name)
        print(f"  {name:13s} {a:5.1f} mm  {leg:42s} | {b:5.1f} mm  {other}")
    print("Head, over all allowed positions:")
    for thing, (gap, where) in head_gaps((8, 7, 7)).items():
        print(f"  {thing:18s} {gap:5.1f} mm  {where}")
    print("Tail:")
    for thing, (gap, where) in tail_gaps((7, 7)).items():
        print(f"  {thing:18s} {gap:5.1f} mm  {where}")
    gap, where = legs.clearance(camera_view(), legs=("fl", "fr"), reach=100)
    print(f"The camera's view of 80 x 60 degrees: {gap:.1f} mm to {where or 'the front legs, or more'}")


if __name__ == "__main__":
    main()
