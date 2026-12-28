# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""How near a face comes to what does not move with it: neck, cables, jaw, stand, and the robot's front legs and body.

    python -m cad.head.sweep                writes cad/head/room/skull.stl and jaw.stl, and the table of the lower jaw in
                                            INTERFACE.md (about 20 minutes)
    python -m cad.head.sweep --table        only that table
    python -m cad.head.sweep --skin PATH    then writes cad/head/room/body.stl: what the head sweeps, seen from the body. And the
                                            table of it in INTERFACE.md (about ten minutes)

Both files show what passes by, seen from the skull and seen from the lower jaw. Neck, jaw, stand and the loop of the cables
behind the tube: with every joint up to its hard stops, because a hand can push it there. Body and front legs of the robot,
wherever they may stand: at all angles that the program may use beside them. At the stops a deep chin or a wide frill touches
them, gently, because the clutches slip. Otherwise a face that stays out of both files touches nothing but its own eyes and
brows, and jaw and skull of the face itself. nearest() gives the same for single points of a face, in millimeters.

On the desk there are no legs, and on the robot there is no stand. The room is the same for both, so that one face fits
both. Distances are good to about 1 mm. check.moving() is exact, but it needs solids.

The third file is for whoever designs the body. It takes the head of the living animal, which the skin is to follow, through
all angles that the program may use beside front legs. What reaches into the first two files is cut off before: the skin may
not have it either. PATH is the folder environments/triceratops_horridus/anatomical/assets of
github.com/mesozoic-labs/mesozoic-labs, where the shape of the animal lies. It also needs the package mujoco.
"""

from __future__ import annotations

import math
import sys
from functools import lru_cache
from pathlib import Path
from typing import NamedTuple

import manifold3d
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.spatial import cKDTree

from cad.body import room as body
from cad.common.clearance import mesh

from . import cables, check
from . import layout as L
from . import model
from .calc import fill, table

HERE = Path(__file__).parent
CELL = 2.0                      # mm, for the distances
FAR = 24.0                      # mm. Beyond this it does not matter how far
AIR = 1.5                       # the surface in the files lies this far outside of what sweeps past
OF = {"skull": "neck_roll", "jaw": "jaw", "body": "trunk"}
# From where to where a face may reach, seen from skull and jaw, and how far the head gets, seen from the body: its left half
LIMITS = {"skull": ((190.0, 545.0), (-165.0, 165.0), (-15.0, 290.0)), "jaw": ((330.0, 545.0), (-81.0, 81.0), (-15.0, 99.0)),
          "body": ((102.0, 624.0), (0.0, 252.0), (-90.0, 342.0))}
JAW_FROM = 372.0                # x: the skin of the lower jaw begins there, or it pinches a finger at the port
GRID = 3.0                      # mm, for the surface in the files
COARSE = 0.5                    # mm: flat places of that surface become few triangles, and it moves by no more than this
STILL = ("stand", "robot", "trunk", "port")                 # what does not move with the neck
# Angles to try. Against levers and links, which have a motion of their own: 4 degrees apart. Against all else 7 degrees, for
# legs and stand 5, and then a search between these
ANIMAL = {"face": "neck_roll", "chin": "jaw"}               # head of the living animal in two pieces, and what each moves with
CHAINED = (*STILL, "neck_pitch", "neck_yaw", "neck_roll", *ANIMAL)
JAW = ("jaw", "jaw lever", "jaw link")
FINER = {"neck_pitch": 17, "neck_yaw": 21, "neck_roll": 13, "jaw": 9}
COUNT = {**{g: {"neck_pitch": 9, "neck_yaw": 13, "neck_roll": 9, "jaw": 5} for g in CHAINED}, **{g: {"jaw": 61} for g in ("neck_roll", *JAW)},
         "cables": {"neck_pitch": 9, "neck_yaw": 5, "neck_roll": 9},
         **{g: {"neck_pitch": 13, "neck_yaw": 17, "neck_roll": 13, "jaw": 7} for g in ("robot", "stand", *ANIMAL)}}
STAND = ("port plate", "button panel", "front panel", "rear panel", "left cheek", "right cheek")
ROBOT = ("voice", "camera", "cable_chest", "back_bay")      # reserved boxes of robot/expression.yaml near the head


class Field(NamedTuple):
    """Distance to a body in every cell of a grid, in mm. Negative inside."""
    low: np.ndarray
    mm: np.ndarray

    def at(self, points: np.ndarray, exact: bool = False) -> np.ndarray:
        q = (points - self.low) / CELL - 0.5
        if exact:
            return ndimage.map_coordinates(self.mm, q.T, order=1, mode="constant", cval=FAR, prefilter=False)
        cell = np.rint(q).astype(np.int32)
        ok = ((cell >= 0) & (cell < self.mm.shape)).all(1)
        out = np.full(len(points), FAR, np.float32)
        out[ok] = self.mm[tuple(cell[ok].T)]
        return out


def _field(solid: manifold3d.Manifold) -> Field:
    box = np.array(solid.bounding_box()).reshape(2, 3)
    low = box[0] - FAR
    size = np.ceil((box[1] + FAR - low) / CELL).astype(int)
    full = np.zeros(size, bool)
    for k in range(size[2]):
        polygons = [np.asarray(p) for p in solid.slice(low[2] + (k + 0.5) * CELL).to_polygons()]
        if polygons:
            area = [0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]) for p in polygons]
            picture = Image.new("1", (int(size[0]), int(size[1])))
            draw = ImageDraw.Draw(picture)
            for i in sorted(range(len(polygons)), key=lambda i: -abs(area[i])):                     # holes are painted later
                draw.polygon([tuple(q) for q in (polygons[i] - low[:2]) / CELL - 0.5], fill=int(area[i] > 0))
            full[:, :, k] = np.asarray(picture).T
    away = ndimage.distance_transform_edt(~full) - ndimage.distance_transform_edt(full)
    return Field(low, (CELL * np.where(away > 0, away - 0.5, away + 0.5)).clip(-FAR, FAR).astype(np.float32))


@lru_cache
def fields() -> dict[str, Field]:
    """All that can be in the way, by the group it moves with."""
    every = {g: list(parts.values()) for g, parts in check.bodies().items() if g not in check.ON_SKULL or g in ("neck_roll", *JAW)}
    stand = model.stand()
    boxes, trunk = body.fixed_boxes(), body.trunk()
    every["stand"] = [mesh(stand[name].shape, 0.1) for name in STAND]
    every["robot"] = [body.legs_near("fore"), *(boxes[n] for n in ROBOT), *(s for n, s in trunk.items() if "rib" in n or "seam" in n)]
    return {g: _field(body.union(parts)) for g, parts in every.items()}


SKIN: dict[str, Field] = {}     # main() puts the head of the animal here


def animal(skin: Path) -> dict[str, Field]:
    """Distance to the head of the living animal, a shell without an inside. Without what a skin may not have: what reaches into
    the rooms of skull and jaw, and a lower jaw that begins too far back. skin: the folder with its shape."""
    import mujoco as mj

    from hardware.triceratops_build.validation60 import hide
    hide.source = lambda name: (skin / name).read_bytes()
    model_ = hide.costume()
    data = mj.MjData(model_)
    mj.mj_forward(model_, data)                             # every joint at zero
    found: dict[str, list[np.ndarray]] = {name: [] for name in ANIMAL}
    for i in range(model_.ngeom):
        goes_with = {"head_yaw": "face", "jaw": "chin"}.get(model_.body(model_.geom_bodyid[i]).name)
        if goes_with and model_.geom(i).name.startswith("art_") and model_.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
            net = model_.mesh(model_.geom_dataid[i])
            corners = model_.mesh_vert[net.vertadr[0]:net.vertadr[0] + net.vertnum[0]] @ data.geom_xmat[i].reshape(3, 3).T
            corners = 1000 * (corners + data.geom_xpos[i] - data.body("chassis").xpos)
            found[goes_with].append(_dense(corners[model_.mesh_face[net.faceadr[0]:net.faceadr[0] + net.facenum[0]]]))
    face, chin = (np.vstack(found[name]) for name in ANIMAL)
    face = face[_field(read_stl(HERE / "room/skull.stl")).at(face) > 0]
    chin = chin[(_field(read_stl(HERE / "room/jaw.stl")).at(chin) > 0) & (chin[:, 0] > JAW_FROM)]
    return {"face": _shell(face), "chin": _shell(chin)}


def _dense(triangles: np.ndarray) -> np.ndarray:
    """Points on triangles, no further apart than one cell."""
    pieces = np.ceil(np.linalg.norm(triangles - np.roll(triangles, 1, 1), axis=2).max(axis=1) / CELL).astype(int)
    out = []
    for n in np.unique(pieces):
        share = np.array([(i, j, n - i - j) for i in range(n + 1) for j in range(n + 1 - i)], float) / n
        out.append(np.einsum("pk,tkx->tpx", share, triangles[pieces == n]).reshape(-1, 3))
    return np.vstack(out)


def _shell(points: np.ndarray) -> Field:
    low = points.min(axis=0) - FAR
    full = np.zeros(np.ceil((points.max(axis=0) + FAR - low) / CELL).astype(int), bool)
    full[tuple(((points - low) / CELL).astype(int).T)] = True
    return Field(low, (CELL * (ndimage.distance_transform_edt(~full) - 0.5)).clip(0, FAR).astype(np.float32))


@lru_cache
def loop() -> cKDTree:
    """Middle of the cables between foot and tube, seen from the skull, at many angles of the neck. The tilt does not bend them."""
    ways: dict[tuple[float, float], np.ndarray] = {}
    seen = []
    for pose in check.poses(check.NECK, COUNT["cables"]):
        key = pose["neck_pitch"], pose["neck_yaw"]
        if key not in ways:
            ways[key] = cables.way({**pose, "neck_roll": 0.0})[-1]
        m = np.linalg.inv(L.where("neck_roll", pose))
        seen.append(ways[key] @ m[:3, :3].T + m[:3, 3])
    return cKDTree(np.vstack(seen))


def _place(group: str, pose: dict[str, float]) -> np.ndarray:
    return np.eye(4) if group in ("stand", "robot") else L.where(ANIMAL.get(group, group), pose)


# --- the worst angles for each point ----------------------------------------------------------------------------------

def _turned(points: np.ndarray, joint: str, degrees: np.ndarray) -> np.ndarray:
    """Turns every point by its own angle about a joint."""
    at, axis, _ = L.CHAIN[joint]
    axis = np.array(axis, float) / np.linalg.norm(axis)
    a, p = np.radians(degrees)[:, None], points - at
    return p * np.cos(a) + np.cross(axis, p) * np.sin(a) + axis * (p @ axis)[:, None] * (1 - np.cos(a)) + at


# The joints between a group and the skull, where these are not all three of the neck
BETWEEN = {**dict.fromkeys(("neck_roll", *JAW), ()), "neck_yaw": check.NECK[2:],
           **dict.fromkeys(("neck_pitch", "yaw lever", "left yaw link", "right yaw link"), check.NECK[1:])}


def _against(points: np.ndarray, of: str, group: str) -> np.ndarray:
    """Least distance of every point to one group."""
    if group == "cables":
        return np.minimum(loop().query(points, distance_upper_bound=2 * FAR)[0] - cables.THICK / 2, FAR)
    field = SKIN[group] if group in ANIMAL else fields()[group]
    joints = BETWEEN.get(group, check.NECK) + (("jaw",) if of == "jaw" or group in (*JAW, "chin") else ())
    p = points.astype(np.float32)
    # The best angles for each point, once for the head turned and tilted to either side: a point may come close to more things
    found, which = np.full((4, len(p)), FAR, np.float32), np.zeros((4, len(p), len(joints)), np.float32)
    legs = group in ("robot", *ANIMAL)
    for pose in check.poses(joints, COUNT.get(group, FINER), legs=legs):
        side = 2 * (pose.get("neck_yaw", 0.0) > 0) + (pose.get("neck_roll", 0.0) > 0)
        m = (np.linalg.inv(_place(group, pose)) @ L.where(OF[of], pose)).astype(np.float32)
        d = field.at(p @ m[:3, :3].T + m[:3, 3], exact=group not in CHAINED)
        nearer = d < found[side]
        found[side, nearer] = d[nearer]
        which[side, nearer] = [pose[j] for j in joints]
    out = found.min(axis=0)
    if group not in CHAINED:
        return out
    # Far from the axes a point moves 25 mm from one angle to the next: look between
    least = np.where(out > -4.0, FAR, out)
    for start, angles in zip(found, which):
        near = np.flatnonzero((start < FAR) & (out > -4.0))
        if len(near):
            least[near] = np.minimum(least[near], _between(field, joints, points[near], angles[near].astype(float), legs, of == "body"))
    return least


def _between(field: Field, joints: tuple[str, ...], points: np.ndarray, angles: np.ndarray, legs: bool, still: bool) -> np.ndarray:
    """Walks for each point from its angles to the nearest least distance. still: the points stay and the head moves."""
    ends, beyond = (check.RANGE, 0.0) if legs else (check.STOP, 3.0)

    def far(a: np.ndarray) -> np.ndarray:
        now = points
        for i in range(len(joints)) if still else reversed(range(len(joints))):
            now = _turned(now, joints[i], -a[:, i] if still else a[:, i])
        return field.at(now, exact=True)
    least, step = far(angles), 6.0
    while step > 0.7:
        for i in range(len(joints)):
            for way in (-step, step):
                trial = dict(zip(joints, angles.T))
                trial[joints[i]] = np.clip(angles[:, i] + way, *ends[joints[i]])
                trial = np.column_stack([*body.within(trial, joints[i], beyond, legs).values()])
                d = far(trial)
                better = d < least
                angles[better], least[better] = trial[better], d[better]
        step /= 2
    return least


def _groups(of: str) -> list[str]:
    """What the points can meet. The cables are far behind the lower jaw."""
    return [*ANIMAL] if of == "body" else [g for g in fields() if g != OF[of]] + (["cables"] if of == "skull" else [])


def nearest(points: np.ndarray, of: str = "skull", among: tuple[str, ...] = ()) -> np.ndarray:
    """mm between points of a face, as they lie with all joints at zero, and the nearest thing that passes by them. of: what
    the points move with, skull or jaw. among: look only at these groups. Negative: something goes through there.
    With of="body" the points stand still, and the head of the animal passes by. SKIN has to be filled for that."""
    points = np.asarray(points, float)
    return np.min([_against(points, of, group) for group in among or _groups(of)], axis=0)


def _on_a_grid(of: str) -> tuple[list[np.ndarray], np.ndarray]:
    """nearest() on the fine grid of the files. First on a coarse one: a distance changes by no more than one moves. So most
    points need no second look, and the others only at the groups that come near."""
    axes = [np.arange(a, b + GRID / 2, GRID) for a, b in LIMITS[of]]
    many, step = tuple(len(a) for a in axes), 3
    rough = [np.append(a[1::step], a[-1]) for a in axes]
    pick = [np.abs(r[:, None] - a).argmin(0) for r, a in zip(rough, axes)]
    slack = 1.1 * GRID * step * math.sqrt(3) / 2 + GRID * math.sqrt(3)
    far = {g: _against(np.stack(np.meshgrid(*rough, indexing="ij"), -1).reshape(-1, 3), of, g).reshape([len(r) for r in rough])
           [np.ix_(*pick)].ravel() for g in _groups(of)}
    points = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    least = np.min(list(far.values()), axis=0)
    inside = least < AIR - slack
    out = np.where(inside, least + slack, FAR)
    for group, about in far.items():
        ask = np.flatnonzero(~inside & (about < AIR + slack))
        out[ask] = np.minimum(out[ask], _against(points[ask], of, group))
    return axes, out.reshape(many)


# --- the files --------------------------------------------------------------------------------------------------------

def surface(of: str) -> manifold3d.Manifold:
    """The room that a face has to leave free. of = body: the room that the body has to leave free for the head."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy
    axes, mm = _on_a_grid(of)
    if of == "body":                                        # the right half too, no pits, and no pockets in the middle of the head
        axes[1], mm = np.r_[-axes[1][:0:-1], axes[1]], np.concatenate([mm[:, :0:-1], mm], axis=1)
        mm = ndimage.grey_opening(mm, size=(3, 3, 3))
        mm = np.where(ndimage.binary_fill_holes(mm < AIR), np.minimum(mm, 0.0), mm)
    mm = np.pad(mm, 1, constant_values=FAR)                 # closes the surface at the limits
    mm = np.where(np.abs(mm - AIR) < 0.01, AIR + 0.01, mm)  # a surface through a grid point would have triangles without area
    image = vtk.vtkImageData()
    image.SetDimensions(*mm.shape)
    image.SetSpacing(GRID, GRID, GRID)
    image.SetOrigin(*(a[0] - GRID for a in axes))
    image.GetPointData().SetScalars(numpy_to_vtk(mm.ravel(order="F"), deep=True))
    edges = vtk.vtkFlyingEdges3D()
    edges.SetInputData(image)
    edges.SetValue(0, AIR)
    edges.ComputeNormalsOff()
    edges.Update()
    out = edges.GetOutput()
    points = vtk_to_numpy(out.GetPoints().GetData()).astype(np.float32)
    faces = vtk_to_numpy(out.GetPolys().GetConnectivityArray()).reshape(-1, 3).astype(np.uint32)
    solid = manifold3d.Manifold(manifold3d.Mesh(points, faces))
    if solid.volume() < 0:                                  # inside out
        solid = manifold3d.Manifold(manifold3d.Mesh(points, faces[:, ::-1].copy()))
    crumb = solid.volume() / 100 if of == "body" else 500.0
    parts = [q for q in solid.simplify(COARSE).decompose() if q.volume() > crumb]
    return manifold3d.Manifold.batch_boolean(parts, manifold3d.OpType.Add)


def jaw_table(air: float = 0.5) -> str:
    """From how low to how high the skin of the lower jaw may reach, at each x and y. Seen from the jaw with every joint at zero."""
    ahead, aside, up = range(375, 486, 10), range(0, 71, 10), np.arange(-6.0, 91.0, 2.0)
    points = np.array([(x, y, z) for x in ahead for y in aside for z in up], float)
    # both sides, because the feet are not mirror images at every instant
    mm = np.minimum(nearest(points, "jaw"), nearest(points * (1, -1, 1), "jaw")).reshape(len(ahead), len(aside), len(up))

    def span(free: np.ndarray) -> str:
        """The lowest free piece that is at least 8 high."""
        ends = np.flatnonzero(np.diff(np.r_[False, free, False]))
        for a, b in zip(ends[::2], ends[1::2]):
            if b - a > 4:
                low, high = "" if a == 0 else f"{up[a]:.0f}", "" if b == len(up) else f"{up[b - 1]:.0f}"
                return f"{low} to {high}" if low and high else f"from {low}" if low else f"up to {high}" if high else "free"
        return "none"
    return table(("x", *(f"y {y}" for y in aside)), [(x, *(span(column >= air) for column in line)) for x, line in zip(ahead, mm)])


def body_table(solid: manifold3d.Manifold) -> str:
    """How low the head comes over the body, at each x and y."""
    ahead, aside, rows = range(140, 381, 20), range(0, 201, 25), []
    for x in ahead:
        cuts = [solid ^ manifold3d.Manifold.cube((2.0, 2.0, 900.0), True).translate((x, y, 100.0)) for y in aside]
        rows.append((x, *("free" if cut.is_empty() else f"{cut.bounding_box()[2]:.0f}".replace("-", "−") for cut in cuts)))
    return table(("x", *(f"y {y}" for y in aside)), rows)


STL = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("extra", "<u2")])


def read_stl(path: Path) -> manifold3d.Manifold:
    data = path.read_bytes()
    corners = np.frombuffer(data, STL, int.from_bytes(data[80:84], "little"), 84)["corners"].reshape(-1, 3)
    points, faces = np.unique(corners, axis=0, return_inverse=True)
    return manifold3d.Manifold(manifold3d.Mesh(points.astype(np.float32), faces.reshape(-1, 3).astype(np.uint32)))


def write_stl(path: Path, solid: manifold3d.Manifold, what: str) -> None:
    net = solid.to_mesh()
    corners = np.asarray(net.vert_properties)[:, :3][np.asarray(net.tri_verts)].astype("<f4")
    out = np.zeros(len(corners), STL)
    normal = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    out["normal"] = normal / np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-9)
    out["corners"] = corners
    path.write_bytes(f"Room that {what}, mm. Made by cad/head/sweep.py".encode().ljust(80) + np.uint32(len(corners)).tobytes() + out.tobytes())


def main() -> None:
    (HERE / "room").mkdir(exist_ok=True)
    asked, page = sys.argv[1:], HERE / "INTERFACE.md"
    if "--skin" in asked:
        SKIN.update(animal(Path(asked[asked.index("--skin") + 1])))
    content = ""
    for of in () if "--table" in asked else ("body",) if "--skin" in asked else ("skull", "jaw"):
        solid = surface(of)
        write_stl(HERE / "room" / f"{of}.stl", solid, "the head sweeps over the body" if of == "body" else "a face has to leave free")
        net = solid.to_mesh()
        middle = np.asarray(net.vert_properties)[:, :3][np.asarray(net.tri_verts)].mean(axis=1)
        far = nearest(middle[:: max(1, len(middle) // 3000)], of)
        box = [round(float(q), 1) for q in solid.bounding_box()]
        print(f"{of}: {len(middle)} triangles, {solid.volume() / 1000:.0f} cm3, {far.min():.1f} to {far.max():.1f} mm from what sweeps past, "
              f"from {box[:3]} to {box[3:]}", flush=True)
        content = body_table(solid) if of == "body" else ""
    name = "body" if content else "lower jaw"
    content = content or jaw_table()
    page.write_text(fill(page.read_text(encoding="utf-8"), f"sweep.py: {name}", content), encoding="utf-8")


if __name__ == "__main__":
    main()
