"""The three frames of the leg under load, with finite elements (gmsh and CalculiX): lower link, upper link and yoke.

    python -m cad.leg.stress                     all three, writes cad/leg/stress.json
    python -m cad.leg.stress lower_link          one of them

Only needed after a change to one of these parts. Ubuntu packages: gmsh, calculix-ccx. The tests check that the stored
results belong to the parts as they are now.

How it works: the plates and blocks of a frame count as one piece of aluminium, as if their screwed joints were glued.
`strength.py` checks the joints themselves. One run gives the stress for one newton (or newton meter) at every bearing,
pin and drive. Every load state of `strength.py` is then a sum of these. Points right at a load, a support or the sharp
inner edge between two parts are left out: there the model is not true to life. They are listed in `Frame.leave_out`,
and the results name the highest stress among them as `left_out_mpa`.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import numpy as np


from . import layout as L
from . import model as M
from . import strength as S
from .assembly import as_json, changes, fingerprint, leg

RESULT = Path(__file__).with_name("stress.json")
YOUNG, POISSON = 70e3, 0.33                 # MPa, both aluminium alloys
TEARS = {M.ALU: 310.0, M.HARD_ALU: 572.0}   # MPa, tensile strength (6061-T6 and 7075-T6, usual handbook values)
Spot = Callable[[np.ndarray], np.ndarray]   # from node positions (n x 3) to true or false


@dataclass(frozen=True)
class Frame:
    name: str
    parts: tuple[str, ...]                  # items of the assembly
    size: float                             # mm, largest element edge
    held: tuple[tuple[Spot, tuple[int, ...]], ...]          # where, and in which directions (1 x, 2 y, 3 z)
    loads: tuple[tuple[str, Spot, str], ...]                # name, where, which of Fx Fy Fz Mx My Mz are needed
    state: Callable[[S.State], dict[str, np.ndarray]]       # the loads in one state, in the frame's own zero pose
    leave_out: tuple[Spot, ...]
    check_at: tuple[str, Spot]                              # whose movement to report
    without: tuple[tuple, ...] = ()         # taken out of the link's core: axis, diameter, range of y


# --- places -----------------------------------------------------------------------------------------------------------

def bore(point: tuple[float, float], d: float, y: tuple[float, float], tolerance: float = 0.06) -> Spot:
    """The wall of a hole along y."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 0] - point[0], p[:, 2] - point[1])
        return (abs(r - d / 2) < tolerance) & (p[:, 1] > min(y) - 0.01) & (p[:, 1] < max(y) + 0.01)
    return spot


def disc(point: tuple[float, float], d: tuple[float, float], y: float) -> Spot:
    """A flat ring on a face across y."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 0] - point[0], p[:, 2] - point[1])
        return (abs(p[:, 1] - y) < 0.01) & (r > d[0] / 2) & (r < d[1] / 2)
    return spot


def disc_x(d: tuple[float, float], x: float) -> Spot:
    """A flat ring round the roll axis, on a face across x."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 1] - L.ROLL_Y, p[:, 2])
        return (abs(p[:, 0] - x) < 0.01) & (r > d[0] / 2) & (r < d[1] / 2)
    return spot


def near(point: tuple[float, float], r: float) -> Spot:
    """Everything within r of an axis along y."""
    return lambda p: np.hypot(p[:, 0] - point[0], p[:, 2] - point[1]) < r


def near_x(r: float, x: tuple[float, float]) -> Spot:
    return lambda p: (np.hypot(p[:, 1] - L.ROLL_Y, p[:, 2]) < r) & (p[:, 0] > x[0]) & (p[:, 0] < x[1])


def layer(axis: int, *at: float, half: float = 0.6) -> Spot:
    """Thin layers at the faces where two parts meet."""
    return lambda p: np.min([abs(p[:, axis] - a) for a in at], axis=0) < half


def both(*spots: Spot) -> Spot:
    return lambda p: np.all([s(p) for s in spots], axis=0)


# --- from a state to loads on a frame ---------------------------------------------------------------------------------

def _back(group: str, s: S.State) -> np.ndarray:
    """Turns directions of the leg frame back into the zero pose of a group."""
    return L.place(group, (0.0, s.pitch, s.flexion, 0.0))[:3, :3].T


def _lower(s: S.State) -> dict[str, np.ndarray]:
    turn = _back("shank", s)
    ankle = s.foot + np.array([0.0, 0.0, L.SOLE_DROP + L.SOLE_R])
    push = np.r_[turn @ s.f, turn @ np.cross(s.foot - ankle, s.f)]
    push[4] = 0.0                           # the ankle turns freely about y
    # with the moment about y left out at the ankle, the rod holds a little less than at the joint: use what balances
    return {"ankle": push, "rod": np.r_[turn @ s.rod_on_link, 0, 0, 0], "stop": np.r_[turn @ s.stop_on_link, 0, 0, 0]}


def _knee_loads(s: S.State) -> tuple[np.ndarray, np.ndarray]:
    """Forces of the lower link on the outer and the inner knee bearing, in the leg frame."""
    span = 2 * L.BEARING_IN + M.BRG_W
    joint = s.f + s.rod_on_link + s.stop_on_link
    m = s.moment(s.knee)
    couple = np.cross(np.array([0.0, 1.0, 0.0]), np.array([m[0], 0.0, m[2]])) / span
    flat = np.array([1.0, 0.0, 1.0])
    outer, inner = joint * flat / 2 - couple, joint * flat / 2 + couple
    side = np.array([0.0, s.f[1], 0.0])     # the bearing that the link pushes against takes the sideways force
    return (outer + side, inner) if s.f[1] > 0 else (outer, inner + side)


def _upper(s: S.State) -> dict[str, np.ndarray]:
    turn = _back("thigh", s)
    outer, inner = _knee_loads(s)
    # the crank hands the rod's force to the drive's own bearing and to the one in the inner plate, and its torque to
    # the housing
    face, support = L.KNEE_FACE + S.DRIVE_BEARING, L.BEARING_IN + M.BRG_W / 2
    rod = -s.rod_on_link
    to_drive, to_plate = rod * support / (face + support), rod * face / (face + support)
    torque = np.array([0.0, S.moment_y(s.crank_arm, rod), 0.0])
    # the drive's bearing sits outside the plate
    lever = np.cross(np.array([0.0, face - sum(L.THIGH_OUT) / 2, 0.0]), to_drive)
    out = {"knee outer": turn @ outer, "knee inner": turn @ inner, "crank bearing": turn @ to_plate}
    out = {k: np.r_[v, 0, 0, 0] for k, v in out.items()}
    out["knee drive"] = np.r_[turn @ to_drive, turn @ (torque + lever)]
    # stops: on the face of the block that is pressed
    if s.stop == "flexion":
        out["bent" if s.flexion > 0 else "straight"] = np.r_[turn @ -s.stop_on_link, 0, 0, 0]
    if s.stop == "pitch":
        out["back" if s.pitch > 0 else "front"] = np.r_[turn @ s.stop_on_thigh, 0, 0, 0]
    return out


def _yoke(s: S.State) -> dict[str, np.ndarray]:
    near_arm, near_drive = S.at_arm(s)
    lever = np.cross(np.array([0.0, S.PITCH_Y - sum(L.DRIVE_PLATE) / 2, 0.0]), near_drive)
    side, torque = np.array([0.0, s.f[1], 0.0]), np.array([0.0, s.pitch_t, 0.0])
    out = {"arm": np.r_[-near_arm, 0, 0, 0], "pitch drive": np.r_[-near_drive + side, lever + torque]}
    if s.stop == "pitch":                   # the stop takes the torque, and the drive's own if that is what pushes
        out["pitch drive"][4] = -s.pitch_t if s.by_drive else 0.0
        out["back wall" if s.pitch > 0 else "top"] = np.r_[-s.stop_on_thigh, 0, 0, 0]
    return out


# --- the frames -------------------------------------------------------------------------------------------------------

def _pin(axis: tuple[float, float]) -> tuple[float, float]:
    x, z = L.polar(L.CRANK_R, L.CRANK_A)
    return axis[0] + x, axis[1] + z


HALF = (L.LINK_OUT[0], L.LINK_IN[1])
KNEE_SEATS = (L.THIGH_OUT[1], L.THIGH_OUT[0] - M.LIP), (L.THIGH_IN[0], L.THIGH_IN[1] + M.LIP)
MOUNT = M.X4.housing_screws.circle


def _middle_of_stop() -> Spot:
    """Where the knee stops press on the lower link's block."""
    c, s = L.polar(1.0, L.SHANK_A)
    def spot(p: np.ndarray) -> np.ndarray:
        dx, dz = p[:, 0] - L.KNEE[0], p[:, 2] - L.KNEE[1]
        return (abs(dx * c + dz * s - 34.0) < 7.0) & (abs(dz * c - dx * s + M.LINK_REAR) < 0.02)
    return spot


def _block_face(which: str) -> Spot:
    """The face of a stop block, in the leg frame."""
    (u, n), look, _ = M.thigh_block(which)
    c, s = L.polar(M.BLOCK[1], look)
    x, z = L.from_thigh((u + c, n + s))
    tx, tz = L.polar(1.0, L.THIGH_A + look + 90.0)
    nx, nz = L.polar(1.0, L.THIGH_A + look)
    def spot(p: np.ndarray) -> np.ndarray:
        dx, dz = p[:, 0] - x, p[:, 2] - z
        return (abs(dx * nx + dz * nz) < 0.02) & (abs(dx * tx + dz * tz) < M.BLOCK[0] / 2)
    return spot


HUB_RING = (2 * M.HUB_CIRCLE - 7, 2 * M.HUB_CIRCLE + 7)                     # where the screws press a part on a hub
MOUNT_RING = (MOUNT - 7, MOUNT + 7)                                         # the same round a drive's housing


def _lower_link() -> Frame:
    pin, outer, inner = _pin(L.KNEE), L.BEARING_IN, L.BEARING_IN + M.BRG_W
    return Frame(
        "lower_link", ("outer link plate", "inner link plate", "link core", "knee axle"), 5.0,
        held=((bore(L.KNEE, M.AXLE_D, (outer, inner)), (1, 3)),
              (bore(L.KNEE, M.AXLE_D, (-inner, -outer)), (1, 2, 3))),
        loads=(("ankle", bore(L.ANKLE, M.ANKLE_PIN_D, HALF), "Fx Fy Fz Mx Mz"),
               ("rod", bore(pin, M.PIN_D, HALF), "Fx Fz"),
               ("stop", _middle_of_stop(), "Fx Fz")),
        state=_lower,
        leave_out=(near(L.KNEE, M.AXLE_D / 2 + 1.5), near(L.ANKLE, M.ANKLE_PIN_D / 2 + 1.5),
                   near(pin, M.PIN_D / 2 + 1.5), layer(1, L.ROD_HALF, -L.ROD_HALF)),
        check_at=("ankle", near(L.ANKLE, 6.0)),
        # the core's ring has air round the axle
        without=((L.KNEE, 2 * M.CORE_RING + 0.02, (-L.ROD_HALF, L.ROD_HALF)),))


def _upper_link() -> Frame:
    return Frame(
        "upper_link", ("outer plate", "inner plate", "back stop", "front stop", "bent stop", "straight stop"), 6.0,
        held=((disc((0, 0), HUB_RING, L.THIGH_IN[1]), (1, 2, 3)), (bore((0, 0), M.REGISTER_D, L.THIGH_OUT), (1, 3))),
        loads=(("knee outer", bore(L.KNEE, M.BRG_OUT, KNEE_SEATS[0]), "Fx Fy Fz"),
               ("knee inner", bore(L.KNEE, M.BRG_OUT, KNEE_SEATS[1]), "Fx Fy Fz"),
               ("crank bearing", bore(L.AXIS_K, M.BRG_OUT, KNEE_SEATS[1]), "Fx Fz"),
               ("knee drive", disc(L.AXIS_K, MOUNT_RING, L.THIGH_OUT[0]), "Fx Fz Mx My Mz"),
               *((which, _block_face(which), "Fx Fz") for which in M.BLOCKS)),
        state=_upper,
        leave_out=(near((0, 0), M.HUB_CIRCLE + 5.0), near(L.KNEE, M.BRG_OUT / 2 + 1.0),
                   near(L.AXIS_K, M.BRG_OUT / 2 + 1.0),
                   both(near(L.AXIS_K, MOUNT / 2 + 5.0), lambda p: p[:, 1] > 0),
                   layer(1, L.THIGH_OUT[1], L.THIGH_IN[0])),
        check_at=("knee", near(L.KNEE, 20.0)))


def _yoke_frame() -> Frame:
    def patch(across: int, at: float, along: int, middle: float) -> Spot:
        """Where a stop block presses on a face of the yoke. The block lies along y."""
        return lambda p: ((abs(p[:, across] - at) < 0.02) & (abs(p[:, 1]) < M.BLOCK[2] / 2 + 0.5)
                          & (abs(p[:, along] - middle) < M.BLOCK[0] / 2))
    return Frame(
        "yoke", ("rear wall", "drive plate", "front wall", "top plate", "outer arm"), 6.0,
        held=((disc_x(HUB_RING, L.REAR_WALL[0]), (1, 2, 3)),
              (disc_x((M.REGISTER_D - 1, M.FLANGE_D), L.FRONT_WALL[1]), (2, 3))),
        loads=(("arm", bore((0, 0), M.BRG_OUT, (L.ARM[0], L.ARM[1] + M.LIP)), "Fx Fz"),
               ("pitch drive", disc((0, 0), MOUNT_RING, L.DRIVE_PLATE[1]), "Fx Fy Fz Mx My Mz"),
               ("back wall", patch(0, L.REAR_WALL[1], 2, M.STOP_Z), "Fx"),
               ("top", patch(2, L.TOP[0], 0, S.stop_lever("front")), "Fz")),
        state=_yoke,
        leave_out=(near_x(M.HUB_CIRCLE + 5.0, (-60, -40)), near_x(M.FLANGE_D / 2 + 1.0, (40, 60)),
                   near((0, 0), M.BRG_OUT / 2 + 1.0),
                   both(near((0, 0), MOUNT / 2 + 5.0), lambda p: p[:, 1] < 0),
                   layer(0, L.REAR_WALL[1], L.FRONT_WALL[0]), layer(1, L.DRIVE_PLATE[0], L.ARM[1]), layer(2, *L.TOP)),
        check_at=("outer arm", near((0, 0), 18.0)))


FRAMES = {f.name: f for f in (_lower_link(), _upper_link(), _yoke_frame())}


# --- the calculation --------------------------------------------------------------------------------------------------

def body(frame: Frame) -> cq.Shape:
    a = leg()
    shapes = [a[name].shape for name in frame.parts]
    for (x, z), d, (y0, y1) in frame.without:
        tool = cq.Solid.makeCylinder(d / 2, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))
        shapes = [s.cut(tool) if name == "link core" else s for name, s in zip(frame.parts, shapes)]
    whole = shapes[0].fuse(*shapes[1:]).clean()
    if len(whole.Solids()) != 1 or not whole.isValid():
        raise ValueError(f"{frame.name}: the parts do not form one piece")
    return cq.Solid.makeSolid(whole.Solids()[0].outerShell())               # closed hollows inside count as filled


def made_for(frame: Frame) -> dict[str, list[float]]:
    """What a run belongs to: the parts of the frame where they sit, and the sum of all loads in every load case."""
    def total(case: str) -> float:
        return sum(np.abs(v).sum() for s in S.states(case) for v in frame.state(s).values())
    parts = {key: v for key, v in fingerprint(leg()).items() if key.rsplit(", ", 1)[0] in frame.parts}
    return parts | {case: [round(float(total(case)))] for case in S.CASES}


def mesh(shape: cq.Shape, size: float, folder: Path) -> tuple[np.ndarray, np.ndarray]:
    """Node positions and the ten nodes of every tetrahedron."""
    step, out = folder / "body.step", folder / "body.inp"
    cq.exporters.export(cq.Workplane(obj=shape), str(step))
    # The mesher sometimes trips over a small hole or leaves flat elements: then the next setting may do. Straight edges
    # (SecondOrderLinear), because curved ones turn inside out on the small holes. Algorithm 10 is HXT, 1 is Delaunay.
    settings = ((10, 8, 1.0), (10, 10, 1.2), (1, 8, 1.0), (10, 12, 1.0), (1, 12, 1.0), (10, 14, 0.8))
    for volume, per_turn, smallest in settings:
        options = {"Mesh.SecondOrderLinear": 1, "Mesh.Algorithm3D": volume, "Mesh.MeshSizeFromCurvature": per_turn}
        numbers = [w for k, v in options.items() for w in ("-setnumber", k, v)]
        command = ["gmsh", "-3", "-order", 2, *numbers, "-clmax", size, "-clmin", smallest, "-optimize",
                   "-format", "inp", "-o", out, step]
        done = subprocess.run([str(word) for word in command], capture_output=True, timeout=600)
        if done.returncode:
            continue
        nodes, tets, mode = {}, [], ""
        for line in out.read_text().splitlines():
            if line.startswith("*"):
                words = line.replace(" ", "").upper()
                mode = "node" if words.startswith("*NODE") else "tet" if "TYPE=C3D10" in words else ""
            elif mode == "node":
                number, *xyz = line.split(",")
                nodes[int(number)] = [float(v) for v in xyz]
            elif mode == "tet":
                tets.append([int(v) for v in line.split(",") if v.strip()][1:])
        used = sorted({n for t in tets for n in t})
        new = {n: k for k, n in enumerate(used)}
        p, t = np.array([nodes[n] for n in used]), np.array([[new[n] for n in t] for t in tets])
        if np.linalg.det(p[t[:, 1:4]] - p[t[:, :1]]).min() > 1e-4:
            return p, t
    raise RuntimeError("gmsh found no good mesh")


def spread(p: np.ndarray, load: np.ndarray) -> np.ndarray:
    """Forces on some nodes that together make a force and a moment about their middle."""
    r = p - p.mean(0)
    inertia = (r ** 2).sum() * np.eye(3) - r.T @ r
    turn = np.linalg.lstsq(inertia, load[3:], rcond=1e-9)[0]
    return load[:3] / len(p) + np.cross(turn, r)


def solve(frame: Frame, folder: Path) -> tuple[np.ndarray, dict[tuple[str, str], tuple[np.ndarray, np.ndarray]]]:
    """Node positions and, for every unit load, the stress (n x 6: xx yy zz xy yz zx) and the movement of all nodes."""
    p, tets = mesh(body(frame), frame.size, folder)
    text = ["*NODE, NSET=ALL", *(f"{n}, {x:.6f}, {y:.6f}, {z:.6f}" for n, (x, y, z) in enumerate(p, 1)),
            "*ELEMENT, TYPE=C3D10, ELSET=BODY", *(", ".join(str(v + 1) for v in (k, *t)) for k, t in enumerate(tets)),
            "*MATERIAL, NAME=ALU", "*ELASTIC", f"{YOUNG}, {POISSON}",
            "*SOLID SECTION, ELSET=BODY, MATERIAL=ALU", "*BOUNDARY"]
    for spot, directions in frame.held:
        nodes = np.flatnonzero(spot(p))
        if not len(nodes):
            raise ValueError(f"{frame.name}: a support has no nodes")
        text += [f"{n + 1}, {d}, {d}" for n in nodes for d in directions]
    units = []
    for name, spot, which in frame.loads:
        nodes = np.flatnonzero(spot(p))
        if which and not len(nodes):
            raise ValueError(f"{frame.name}: load {name} has no nodes")
        for word in which.split():
            load = np.zeros(6)
            load[("Fx", "Fy", "Fz", "Mx", "My", "Mz").index(word)] = 1.0 if word[0] == "F" else 1000.0
            forces = spread(p[nodes], load)
            units.append((name, word))
            text += ["*STEP", "*STATIC", "*CLOAD, OP=NEW"]
            text += [f"{n + 1}, {d + 1}, {f[d]:.8e}"
                     for n, f in zip(nodes, forces) for d in range(3) if abs(f[d]) > 1e-12]
            text += ["*NODE FILE", "U", "*EL FILE", "S", "*END STEP"]
    (folder / "run.inp").write_text("\n".join(text) + "\n")
    done = subprocess.run(["ccx", "-i", "run"], cwd=folder, capture_output=True, text=True, timeout=1500)
    if done.returncode or "ERROR" in done.stdout:
        raise RuntimeError(f"{frame.name}: CalculiX failed: " + "".join(done.stdout.splitlines(True)[-8:]))
    moves, stresses, target = [], [], None
    for line in (folder / "run.frd").read_text().splitlines():
        if line.startswith(" -4"):
            word = line.split()[1]
            target = {"DISP": (moves, 3), "STRESS": (stresses, 6)}.get(word)
            if target:
                target[0].append(np.zeros((len(p), target[1])))
        elif line.startswith(" -1") and target:
            n = int(line[3:13]) - 1
            target[0][-1][n] = [float(line[13 + 12 * k:25 + 12 * k]) for k in range(target[1])]
        elif line.startswith(" -3"):
            target = None
    return p, {u: (s, m) for u, s, m in zip(units, stresses, moves, strict=True)}


def mises(s: np.ndarray) -> np.ndarray:
    xx, yy, zz, xy, yz, zx = np.moveaxis(s, -1, 0)
    return np.sqrt(0.5 * ((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) + 3 * (xy ** 2 + yz ** 2 + zx ** 2))


def weights(frame: Frame, s: S.State, keys: list[tuple[str, str]]) -> np.ndarray:
    """How much of every unit load a state holds."""
    loads = frame.state(s)
    def share(name: str, word: str) -> float:
        if name not in loads:
            return 0.0
        force, moment = np.split(loads[name], 2)
        axis = "xyz".index(word[1])
        return moment[axis] / 1000.0 if word[0] == "M" else force[axis]         # the unit moment is 1 N·m
    return np.array([share(*key) for key in keys])


def alternating(states: tuple[S.State, ...], of: Callable[[S.State], np.ndarray], fields: np.ndarray,
                tears: float) -> tuple:
    """The highest alternating stress between any two states in the same pose, or between one of them and a foot in the
    air.

    Half the difference of the two is what alternates. Their mean counts too (Goodman): the result is the fully reversed
    stress that would tire the metal as much. Returns it with the number of the node and the two states."""
    poses: dict[tuple[float, float], list] = {}
    for s in states:
        poses.setdefault((s.pitch, s.flexion), []).append(s)
    groups = [([None, *group], np.stack([np.zeros(len(fields)), *(of(s) for s in group)])) for group in poses.values()]
    single = np.zeros(fields.shape[1])
    for _, loads in groups:
        for one in loads:
            single = np.maximum(single, mises(np.tensordot(one, fields, 1)))
    order, best = np.argsort(-single), (0.0, 0, None, None)
    for start in range(0, len(order), 300):
        nodes = order[start:start + 300]
        if 1.3 * single[nodes[0]] < best[0]:                # no pair can be much worse than its two states alone
            break
        for group, loads in groups:
            each = np.tensordot(loads, fields[:, nodes], 1)
            i, j = np.triu_indices(len(group), 1)
            value = mises((each[i] - each[j]) / 2) / (1 - np.minimum(mises((each[i] + each[j]) / 2) / tears, 0.95))
            pair, node = np.unravel_index(value.argmax(), value.shape)
            if value[pair, node] > best[0]:
                best = (float(value[pair, node]), int(nodes[node]), group[i[pair]], group[j[pair]])
    return best


def evaluate(frame: Frame, p: np.ndarray, units: dict) -> dict:
    """The highest stress of every load case, and where it is. For the reversed case see `alternating`."""
    good = ~np.any([spot(p) for spot in frame.leave_out], axis=0)
    keys = list(units)
    fields = np.stack([units[k][0] for k in keys])                          # loads x nodes x 6
    moves = np.stack([units[k][1] for k in keys])
    watch = frame.check_at[1](p)
    out = {}
    for case in S.CASES:
        best, left_out = (0.0, None, None, 0.0), 0.0
        for s in S.states(case):
            factors = weights(frame, s, keys)
            stress = mises(np.tensordot(factors, fields, 1))
            left_out = max(left_out, float(stress[~good].max()))
            top = int(np.where(good, stress, -1.0).argmax())
            if stress[top] > best[0]:
                move = np.linalg.norm(np.tensordot(factors, moves, 1)[watch].mean(0))
                best = (float(stress[top]), p[top], s, float(move))
        if best[1] is None:
            continue
        value, at, state, move = best
        foot = [round(float(v)) for v in state.f]
        if case == "reversed":
            value, top, *pair = alternating(S.states(case), lambda s: weights(frame, s, keys), fields[:, good],
                                            TEARS[S.FRAMES[frame.name][1]])
            at, state = p[good][top], next(s for s in pair if s)
            foot = [[round(float(v)) for v in s.f] if s else [0, 0, 0] for s in pair]
        out[case] = {"mpa": round(value, 1), "at": [round(float(v), 1) for v in at],
                     "pitch": state.pitch, "flexion": state.flexion, "foot_n": foot,
                     f"{frame.check_at[0]}_moves_mm": round(move, 3), "left_out_mpa": round(left_out, 1)}
    return out


def stored() -> dict:
    return json.loads(RESULT.read_text()) if RESULT.exists() else {}


def outdated() -> list[str]:
    """Parts and loads that are not the ones the last run was made for."""
    old = stored()
    return [f"{what} in {name}: changed since the last run of python -m cad.leg.stress"
            for name, frame in FRAMES.items()
            for what in changes(old.get(name, {}).get("made_for", {}), made_for(frame))]


def main(names: list[str]) -> None:
    result = stored()
    for name in names or list(FRAMES):
        frame = FRAMES[name]
        with tempfile.TemporaryDirectory() as folder:
            p, units = solve(frame, Path(folder))
        result[name] = {"made_for": made_for(frame), "nodes": len(p), "cases": evaluate(frame, p, units)}
        for case, r in result[name]["cases"].items():
            limit = (S.ENDURES if case == "reversed" else S.YIELD)[S.FRAMES[name][1]]
            print(f"{name:11s} {case:10s} {r['mpa']:6.1f} MPa  factor {limit / r['mpa']:5.2f} "
                  f"(needs {S.NEED[case]:g})  {r}", flush=True)
        RESULT.write_text(as_json(result))


if __name__ == "__main__":
    main(sys.argv[1:])
