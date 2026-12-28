# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The frames of the leg under load, with finite elements: foot, lower link, crank, upper link, yoke and hip module.

    python -m cad.leg.stress                     all of them, writes cad/leg/stress.json
    python -m cad.leg.stress lower_link          one of them

Only needed after a change to one of these parts. It needs `gmsh` (Ubuntu package) and `pypardiso` (from pip). The tests
check that the stored results belong to the parts as they are now.

How it works: the parts of a frame count as one piece of metal, as if their screwed joints were glued. That is the
stiffest that the joints can be. The same frame is worked out a second time with joints that slide wherever nothing but
the friction of screws would hold them, and the worse of the two counts. Both runs also tell how hard the screws of the
yoke and of the hip module are pulled. `strength.py` checks what else the joints carry.

Every neighbor of a frame pushes on a patch of its skin. One run gives the stress for a force of one newton along x, y
and z and for a moment of one newton meter about each of them, on every patch. Every load state of `strength.py` is then
a sum of these. After the first run the mesh gets fine where the metal is closest to its limit, until the highest stress
no longer changes. Points right at a load, a support or the sharp inner edge between two parts are left out: there the
model is not true to life. They are listed in `Frame.leave_out` and `Frame.seams`, and the results name the highest
stress among them as `left_out_mpa`.
"""

from __future__ import annotations

import json
import sys
import tempfile
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field, replace
from functools import cached_property, lru_cache
from itertools import permutations
from pathlib import Path

import cadquery as cq
import manifold3d
import numpy as np

from cad.common.clearance import mesh as skin_mesh
from cad.common.part import Part

from . import layout as L
from . import model as M
from . import strength as S
from .assembly import as_json, changes, fingerprint, leg
from .solver import Fine, Hold, Mesh, Metal, Spot, across, mesh, mises, patch, skin, slippery, solve, spread, within

RESULT = Path(__file__).with_name("stress.json")
ALUMINIUM, STEEL, PA12 = Metal(70e3, 0.33), Metal(205e3, 0.3), Metal(1700.0, 0.39)      # printed nylon: makers' sheets
TEARS = {M.ALU: 310.0, M.HARD_ALU: 572.0, M.NYLON: 48.0}   # MPa, tensile strength (usual handbook values)
FORCES = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
FINEST, NEAR = 0.6, 2.5                     # mm: length of the edges where the stress is high, and how far around
SETTLED = 0.05                              # the mesh is fine enough when no result changes by more than this
ROUNDS, LARGE = (7, 3), 100_000             # but no more rounds than that. With more nodes than LARGE it is the second
#                                             number: a fourth round of the yoke needs more than 6 GB of memory
CHUNK = 40                                  # states that are added up at once


# --- loads ------------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Push:
    """What a neighbor does to a frame in one state: a force at a point and a moment, in N, mm and N·mm of the leg
    frame."""

    at: np.ndarray
    force: np.ndarray
    moment: np.ndarray | float = 0.0


Pushes = dict[str, Push]


def wrench(group: str, s: S.State, push: Push) -> np.ndarray:
    """Force and moment about the origin as the frame feels them at rest, in its own zero pose."""
    turn = L.place(group, (0.0, s.pitch, s.flexion, 0.0))
    back = turn[:3, :3].T
    at, force = back @ (push.at - turn[:3, 3]), back @ push.force
    return np.r_[force, back @ (np.zeros(3) + push.moment) + np.cross(at, force)]


def floor(s: S.State) -> Push:
    return Push(s.foot, s.f)


def at_y(point: np.ndarray, y: float) -> np.ndarray:
    return np.array([point[0], y, point[2]])


def moved(s: S.State, group: str, point: tuple[float, float], y: float = 0.0) -> np.ndarray:
    """Where a point (x, z) of the zero pose is in a state."""
    return (L.place(group, (0.0, s.pitch, s.flexion, 0.0)) @ np.array([point[0], y, point[1], 1.0]))[:3]


def crank_pin(s: S.State) -> np.ndarray:
    return moved(s, "thigh", L.AXIS_K) + s.crank_arm


def knee_stop_at(s: S.State) -> np.ndarray:
    """Where a knee stop presses on the lower link."""
    return moved(s, "shank", _on_link("bent" if s.flexion > 0 else "straight"))


def _on_link(which: str) -> tuple[float, float]:
    """The middle of the place on the lower link that a knee stop meets, at the zero pose."""
    side = -M.LINK_REAR if which == "bent" else M.LINK_FRONT
    along, out = L.polar(M.stop_lever(which), L.SHANK_A), L.polar(side, L.SHANK_A + 90.0)
    return L.KNEE[0] + along[0] + out[0], L.KNEE[1] + along[1] + out[1]


def pitch_stop_at(s: S.State) -> np.ndarray:
    """Where a pitch stop presses on the yoke."""
    return np.array([-L.WALL_X, 0.0, M.STOP_Z]) if s.pitch > 0 else np.array([M.stop_lever("front"), 0.0, L.TOP[0]])


def roll_stop_at() -> np.ndarray:
    y, z = L.polar(M.ROLL_LEVER, M.NOSE_A)
    return np.array([(L.ROLL_PLATE[1] + L.REAR_WALL[0]) / 2, L.ROLL_Y + y, z])


TILT = M.ANKLE_STOP                         # degrees between foot and lower link when the tongue meets its slot


def _slot(side: int) -> tuple[np.ndarray, np.ndarray]:
    """In the foot, when the floor pushes under its front (side = 1) or rear end: where the tongue presses, from the
    ankle, and in which direction. As (x, z)."""
    (tx, tz), (nx, nz) = L.polar(1.0, -90.0 - side * TILT), L.polar(1.0, -90.0 - side * (TILT + 90.0))
    n = np.array([nx, nz])
    return (M.TONGUE_R + M.STOP_AIR) * n + S.TONGUE_ARM * np.array([tx, tz]), n


def on_foot(s: S.State) -> Pushes:
    """The floor pushes under the sole. The ankle turns freely: what would turn the foot is carried by the tongue of the
    lower link, which leans against the wall of its slot."""
    ankle = np.array([L.ANKLE[0], 0.0, L.ANKLE[1]])
    arm, push, *_ = S.ankle_forces(s)
    side = 1 if S.moment_y(arm, s.f) < 0 else -1
    at, n = _slot(side)
    size = float(np.linalg.norm(push))      # the ankle is held as a whole: a push square to the slot turns it alike
    return {"sole": Push(ankle + arm, s.f),
            "rear wall" if side > 0 else "front wall":
                Push(ankle + [at[0], 0.0, at[1]], size * np.array([n[0], 0.0, n[1]]))}


def on_lower_link(s: S.State) -> Pushes:
    """Foot, rod and knee stop."""
    ankle = moved(s, "shank", L.ANKLE)
    arm, push, both, couple = S.ankle_forces(s)
    side = 1 if S.moment_y(arm, s.f) < 0 else -1
    x, z = L.ANKLE
    out = {"ankle outer": Push(at_y(ankle, S.EAR_Y), both / 2 - couple),
           "ankle inner": Push(at_y(ankle, -S.EAR_Y), both / 2 + couple),
           "ear outer" if s.f[1] < 0 else "ear inner":
               Push(at_y(ankle, L.LINK_OUT[0] if s.f[1] < 0 else L.LINK_IN[1]), np.array([0.0, s.f[1], 0.0])),
           "tongue rear" if side > 0 else "tongue front":
               Push(moved(s, "shank", (x - side * M.TONGUE_R, z - S.TONGUE_ARM)), push),
           "rod": Push(s.knee + s.crank_arm, s.rod_on_link)}
    if s.stop == "flexion":
        out["bent stop" if s.flexion > 0 else "straight stop"] = Push(knee_stop_at(s), s.stop_on_link)
    return out


def on_crank(s: S.State) -> Pushes:
    """The rod pulls at its pin and the crank's bushing answers. The drive's hub holds the rest."""
    rod = -s.rod_on_link
    share = S.CRANK_SHARE                   # of the rod's force: what the bushing takes, the drive's own takes the rest
    return {"rod pin": Push(crank_pin(s), rod),
            "journal": Push(moved(s, "thigh", L.AXIS_K, -M.CRANK_BUSH_Y), -share * rod)}


def on_upper_link(s: S.State) -> Pushes:
    if s.lands_at:
        return {"bumper": floor(s)}
    joint, couple = S.knee_forces(s)
    face = L.THIGH_OUT[1] if s.f[1] > 0 else L.THIGH_IN[0]                  # the plate that the link leans against
    rod, axis = -s.rod_on_link, moved(s, "thigh", L.AXIS_K)
    out = {"knee outer": Push(at_y(s.knee, M.KNEE_BUSH_Y), joint / 2 - couple),
           "knee inner": Push(at_y(s.knee, -M.KNEE_BUSH_Y), joint / 2 + couple),
           "washer outer" if s.f[1] > 0 else "washer inner": Push(at_y(s.knee, face), np.array([0.0, s.f[1], 0.0])),
           "crank bearing": Push(at_y(axis, -M.CRANK_BUSH_Y), S.CRANK_SHARE * rod),
           "knee drive": Push(at_y(axis, L.KNEE_FACE + S.DRIVE_BEARING), (1 - S.CRANK_SHARE) * rod,
                              np.array([0.0, S.moment_y(s.crank_arm, rod), 0.0]))}
    if s.stop == "flexion":
        out["bent" if s.flexion > 0 else "straight"] = Push(knee_stop_at(s), -s.stop_on_link)
    if s.stop == "pitch":
        out["back" if s.pitch > 0 else "front"] = Push(pitch_stop_at(s), s.stop_on_thigh)
    return out


def on_yoke(s: S.State) -> Pushes:
    arm, drive = S.at_arm(s)
    torque = s.pitch_t if s.stop != "pitch" else -s.pitch_t if s.by_drive else 0.0
    out = {"arm": Push(np.array([0.0, S.ARM_Y, 0.0]), -arm),
           "pitch drive": Push(np.array([0.0, S.PITCH_Y, 0.0]), np.array([0.0, s.f[1], 0.0]) - drive,
                               np.array([0.0, torque, 0.0]))}
    if s.stop == "pitch":
        out["back wall" if s.pitch > 0 else "top"] = Push(pitch_stop_at(s), -s.stop_on_thigh)
    if s.stop == "roll":
        out["nose"] = Push(roll_stop_at(), s.stop_on_yoke)
    return out


def on_hip(s: S.State) -> Pushes:
    front, drive = S.at_front(s)
    torque = s.roll_t if s.stop != "roll" else -s.roll_t if s.by_drive else 0.0
    out = {"front bearing": Push(np.array([S.FRONT_X, L.ROLL_Y, 0.0]), -front),
           "roll drive": Push(np.array([S.ROLL_X, L.ROLL_Y, 0.0]), np.array([s.f[0], 0.0, 0.0]) - drive,
                              np.array([torque, 0.0, 0.0]))}
    if s.stop == "roll":                    # the yoke has turned to this stop: turn its push with it
        end = "out" if s.roll_t > 0 else "in"
        turn = L.place("yoke", (M.roll_end(end)[0], 0.0, 0.0, 0.0))
        out[f"{end} stop"] = Push((turn @ np.r_[roll_stop_at(), 1.0])[:3], turn[:3, :3] @ -s.stop_on_yoke)
    return out


# --- places -----------------------------------------------------------------------------------------------------------

def bore(point: tuple[float, float], d: float, y: tuple[float, float], tolerance: float = 0.06) -> Spot:
    """The wall of a hole along y, or of a pin."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 0] - point[0], p[:, 2] - point[1])
        return (abs(r - d / 2) < tolerance) & (p[:, 1] > min(y) - 0.01) & (p[:, 1] < max(y) + 0.01)
    return spot


def disc(point: tuple[float, float], d: tuple[float, float], y: float) -> Spot:
    """A flat ring on a face across y."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 0] - point[0], p[:, 2] - point[1])
        return (abs(p[:, 1] - y) < 0.01) & (r > d[0] / 2 - 0.01) & (r < d[1] / 2 + 0.01)
    return spot


def disc_x(d: tuple[float, float], x: float) -> Spot:
    """A flat ring round the roll axis, on a face across x."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 1] - L.ROLL_Y, p[:, 2])
        return (abs(p[:, 0] - x) < 0.01) & (r > d[0] / 2 - 0.01) & (r < d[1] / 2 + 0.01)
    return spot


def bore_x(d: float, x: tuple[float, float], tolerance: float = 0.06) -> Spot:
    """The wall of a hole round the roll axis."""
    def spot(p: np.ndarray) -> np.ndarray:
        r = np.hypot(p[:, 1] - L.ROLL_Y, p[:, 2])
        return (abs(r - d / 2) < tolerance) & (p[:, 0] > min(x) - 0.01) & (p[:, 0] < max(x) + 0.01)
    return spot


def near(point: tuple[float, float], r: float) -> Spot:
    """Everything within r of an axis along y."""
    return lambda p: np.hypot(p[:, 0] - point[0], p[:, 2] - point[1]) < r


def near_x(r: float, x: tuple[float, float]) -> Spot:
    return lambda p: (np.hypot(p[:, 1] - L.ROLL_Y, p[:, 2]) < r) & (p[:, 0] > x[0]) & (p[:, 0] < x[1])


def layer(axis: int, *at: float, half: float = 0.6) -> Spot:
    """Thin layers at the faces where two parts meet."""
    return lambda p: np.min([abs(p[:, axis] - a) for a in at], axis=0) < half


def round_points(axis: int, points: Iterable[tuple[float, float]], r: float) -> Spot:
    """Within r of some axes along x, y or z. points: their other two coordinates, in the order x, y, z."""
    rest = [k for k in range(3) if k != axis]
    return lambda p: np.min([np.hypot(p[:, rest[0]] - a, p[:, rest[1]] - b) for a, b in points], axis=0) < r


def both(*spots: Spot) -> Spot:
    return lambda p: np.all([s(p) for s in spots], axis=0)


def either(*spots: Spot) -> Spot:
    return lambda p: np.any([s(p) for s in spots], axis=0)


def flat(at: tuple[float, float], angle: float, half: float, y: tuple[float, float] = (-50.0, 50.0)) -> Spot:
    """A strip on a flat face in the leg plane that looks along `angle`: `half` to both sides of a point."""
    (nx, nz), (tx, tz) = L.polar(1.0, angle), L.polar(1.0, angle + 90.0)
    def spot(p: np.ndarray) -> np.ndarray:
        dx, dz = p[:, 0] - at[0], p[:, 2] - at[1]
        return ((abs(dx * nx + dz * nz) < 0.02) & (abs(dx * tx + dz * tz) < half + 0.01) & (p[:, 1] > y[0])
                & (p[:, 1] < y[1]))
    return spot


# --- the frames -------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Slide:
    """A joint that only the friction of its screws holds. A thin layer of metal beside it passes pressure across the
    joint, but gives way sideways. Dowels, or the screws themselves after a short way, hold it in the spots `fixed`.
    Where the walls of a recess hold it, the layer ends before them."""

    axis: int
    layer: Callable[[], cq.Shape]
    fixed: Spot


@dataclass(frozen=True)
class Screws:
    """A line of screws that holds two parts of a frame together at a flat face."""

    size: str
    axis: int                               # across the face, which is at `at`
    at: float
    side: int                               # -1: add up what acts on the part below the face, 1: on the part above it
    along: int                              # direction of the line, the ends of the face, the screws
    ends: tuple[float, float]
    places: tuple[float, ...]
    line: float                             # where the line is in the third direction
    half: float                             # from there to the edge about which the joint would open

    def pulls(self, m: Mesh, elastic: np.ndarray, moves: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """What pulls straight at every screw (case x screw), and what the moment adds that wants to open the joint
        about its edge. Each screw holds its joint up to halfway to the next one."""
        z, out = m.p[:, self.along], m.p[:, 3 - self.axis - self.along] - self.line
        on = ((abs(m.p[:, self.axis] - self.at) < 1e-4) & (abs(out) < self.half + 1e-3)
              & (z > self.ends[0] - 1e-3) & (z < self.ends[1] + 1e-3))
        beside = np.flatnonzero(on[m.t].any(1) & ((m.middles[:, self.axis] - self.at) * self.side > 0))
        face = np.flatnonzero(on)
        pull = -self.side * across(m, elastic, moves, face, beside)[:, :, self.axis]
        its = abs(z[face, None] - np.array(self.places)).argmin(1)[:, None] == np.arange(len(self.places))
        return pull @ its, (pull * out[face] / self.half) @ its


@dataclass(frozen=True)
class Frame:
    name: str
    group: str                              # what it moves with, see layout.place
    parts: tuple[str, ...]                  # items of the assembly
    size: float                             # mm, longest edge of an element
    held: tuple[Hold, ...]
    loads: dict[str, Spot]                  # name of a neighbor and where it pushes
    pushes: Callable[[S.State], Pushes]
    leave_out: tuple[Spot, ...]
    check_at: tuple[str, Spot]              # whose movement to report
    steel: Spot | None = None               # elements with their middle here are steel: a pin in the frame
    seams: tuple[tuple[int, float], ...] = ()               # flat faces where two parts meet: across which axis, where
    sunk: float = 0.0                       # so deep a part stands in the other one there
    fill: Callable[[], list[cq.Shape]] = list               # metal that closes the narrow gaps round fitted parts
    slides: tuple[Slide, ...] = ()
    screws: dict[str, Screws] = field(default_factory=dict)
    metal: Metal = ALUMINIUM
    knee: str = "X4"                        # the drive at the knee
    cases: tuple[str, ...] = S.CASES

    @cached_property
    def material(self) -> str:
        return S.FRAMES[self.name][1]

    @cached_property
    def beside_seams(self) -> Spot:
        return _beside_seams(self)

    def states(self, case: str) -> tuple[S.State, ...]:
        return S.states(case, self.group in ("yoke", "hip"))


def _pin(axis: tuple[float, float]) -> tuple[float, float]:
    x, z = L.polar(L.CRANK_R, L.CRANK_A)
    return axis[0] + x, axis[1] + z


def press_ring(circle: float) -> tuple[float, float]:
    """Inner and outer diameter of the ring where a circle of screws presses a part on a drive."""
    return circle - 7.0, circle + 7.0


HUB_RING = press_ring(2 * M.HUB_CIRCLE)
XYZ, IN_PLANE, UPRIGHT = (0, 1, 2), (0, 2), (1, 2)


def _beside_spring(p: np.ndarray) -> np.ndarray:
    return abs(p[:, 1]) > M.SPRING_BORE / 2 - 0.01                          # there the tongue meets the foot


def _knee_stop(which: str) -> Spot:
    """Where a knee stop presses on the lower link."""
    return flat(_on_link(which), L.SHANK_A + (-90.0 if which == "bent" else 90.0), M.BLOCK[0] / 2)


def _block_face(which: str) -> Spot:
    """The face of a stop block, in the leg frame."""
    (u, n), look = M.thigh_block(which)
    c, s = L.polar(M.BLOCK[1], look)
    return flat(L.from_thigh((u + c, n + s)), L.THIGH_A + look, M.BLOCK[0] / 2)


def _roll_face(end: str) -> Spot:
    """The face of a roll stop block."""
    t = (L.across(L.ROLL_PLATE[1]) * M.roll_block_loc(end)).wrapped.Transformation()
    m = np.array([[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)])
    (low, high), deep = M.roll_sides(end), M.ROLL_BLOCK[2]
    def spot(p: np.ndarray) -> np.ndarray:
        q = (p - m[:, 3]) @ m[:, :3]
        return (abs(q[:, 1] - deep) < 0.02) & (q[:, 0] > low) & (q[:, 0] < high)
    return spot


def _box(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> cq.Workplane:
    (x0, x1), (y0, y1), (z0, z1) = sorted(x), sorted(y), sorted(z)
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(x1 - x0, y1 - y0, z1 - z0, centered=False)


def _part_of(thing: Part, loc: cq.Location, room: cq.Workplane) -> cq.Shape:
    """What of a part lies in a room."""
    return thing.solid.val().moved(loc).intersect(room.val())


THIN = 0.8                                  # mm, thickness of the layers beside the joints that may slide
# mm round a joint that are left out. The model has a sharp inner edge there, where the stress grows with every finer
# mesh. The usual rule for welded corners is to read it from 0.4 times the plate's thickness on, here 2.0 to 2.4 mm.
SEAM = 2 * THIN
HEAD_R = 2.75                               # mm, radius of the head of an M3: so far a screw holds a joint at least


@lru_cache
def surface(knee: str, name: str) -> manifold3d.Manifold:
    """A part of the leg as a mesh of its surface."""
    return skin_mesh(leg(knee=knee)[name].shape)


def section(body: manifold3d.Manifold, axis: int, at: float) -> manifold3d.CrossSection:
    """A cut through a body across an axis. Its first coordinate is the axis that follows in the row x, y, z, x, y."""
    turn = np.eye(3)[[(axis + 1) % 3, (axis + 2) % 3, axis]]
    return body.transform(np.c_[turn, np.zeros(3)]).slice(at)


def contact(frame: Frame, axis: int, at: float) -> manifold3d.CrossSection:
    """Where two parts of a frame touch at a flat face."""
    below, above = ({name: section(surface(frame.knee, name), axis, at + side) for name in frame.parts}
                    for side in (-0.05, 0.05))
    return manifold3d.CrossSection.batch_boolean([below[one] ^ above[two] for one, two in permutations(frame.parts, 2)],
                                                 manifold3d.OpType.Add)


def _beside_seams(frame: Frame) -> Spot:
    """Closer than SEAM to a joint between two parts."""
    areas = [(axis, at, contact(frame, axis, at).offset(SEAM)) for axis, at in frame.seams]
    def spot(p: np.ndarray) -> np.ndarray:
        out = np.zeros(len(p), bool)
        for axis, at, area in areas:
            flat_ = p[:, [(axis + 1) % 3, (axis + 2) % 3]]
            out |= (abs(p[:, axis] - at) < SEAM + frame.sunk) & (np.array(area.winding_number(flat_)) > 0)
        return out
    return spot


def _block_ends(inner: bool, more: float) -> list[cq.Shape]:
    """The ends of the four stop blocks in the recesses of a plate of the upper link, so much larger all round."""
    y, z = (L.THIGH_IN[0], (0.0, M.SEAT)) if inner else (L.THIGH_OUT[0], (L.PLATE - M.SEAT, L.PLATE))
    return [M.block_end(which, z, more).val().moved(L.thigh(y)) for which in M.BLOCKS]


def nowhere(p: np.ndarray) -> np.ndarray:
    return np.zeros(len(p), bool)


def _foot_frame() -> Frame:
    (x0, z0), d, long = L.ANKLE, M.ANKLE_BUSH[1], M.ANKLE_BUSH[2]
    def under(p: np.ndarray) -> np.ndarray:             # the rubber spreads the push of the floor
        return (abs(p[:, 2] - z0 - M.FOOT_LOW) < 0.02) & (abs(p[:, 1]) < 14.0)
    def wall(side: int) -> Spot:            # of the slot. side: the end of the sole that is pushed up
        at, n = _slot(side)
        return both(flat((x0 + at[0], z0 + at[1]), float(np.degrees(np.arctan2(n[1], n[0]))),
                         (S.SLOT[1] - S.SLOT[0]) / 2 + 0.2), _beside_spring, lambda p: abs(p[:, 1]) < M.EAR_IN + 0.01)
    outer, inner = bore(L.ANKLE, d, (M.EAR_IN, M.EAR_IN + long)), bore(L.ANKLE, d, (-M.EAR_IN - long, -M.EAR_IN))
    side_ = disc(L.ANKLE, (d, 2 * M.EAR_R - 1.0), M.EAR_IN)
    tip = both(under, lambda p: p[:, 0] > x0 + 20.0)
    loads = {"sole": under, "rear wall": wall(1), "front wall": wall(-1)}
    return Frame(
        "foot", "hip", ("foot core",), 3.0,             # it stands flat on the floor, whatever the leg does
        # The last one gets nothing: the loads are in balance. It only stops the foot from turning about the ankle.
        held=(Hold(outer, IN_PLANE, on_average=True), Hold(inner, IN_PLANE, on_average=True),
              Hold(side_, (1,), on_average=True), Hold(tip, (2,), on_average=True)),
        loads=loads, pushes=on_foot, metal=PA12, cases=S.IN_LEG,
        leave_out=(near(L.ANKLE, d / 2 + 0.8), *loads.values()), check_at=("front end", tip))


def _crank_frame(knee: str = "X4") -> Frame:
    pin, start, d = _pin(L.AXIS_K), L.CRANK_HUB[0], M.BUSH[0]
    half = M.BUSH[2] / 2 - 1.0
    on_pin, on_journal = near(pin, M.PIN_D / 2), near(L.AXIS_K, d / 2)
    return Frame(
        "crank" if knee == "X4" else "crank_x6", "crank", ("crank", "crank journal", "crank rod pin"), 3.0,
        held=(Hold(disc(L.AXIS_K, press_ring(M.DRIVES[knee].hub_screws.circle), start), XYZ),),
        loads={"rod pin": bore(pin, M.PIN_D, (-M.ROD_BUSH[2] / 2, M.ROD_BUSH[2] / 2)),
               "journal": bore(L.AXIS_K, d, (-M.CRANK_BUSH_Y - half, -M.CRANK_BUSH_Y + half))},
        pushes=on_crank, knee=knee, cases=S.IN_LEG,
        leave_out=(near(pin, M.PIN_D / 2 + 0.6),
                   both(near(L.AXIS_K, press_ring(M.DRIVES[knee].hub_screws.circle)[1] / 2 + SEAM),
                        layer(1, start, half=SEAM)),
                   both(near(L.AXIS_K, d / 2 + 0.6), lambda p: p[:, 1] < L.CRANK_BEARING[1] + 0.6)),
        check_at=("pin", near(pin, 4.0)),
        steel=either(on_pin, both(on_journal, lambda p: p[:, 1] < L.CRANK_BEARING[1] + M.JOURNAL_IN)))


def _lower_link() -> Frame:
    pin, y, d = _pin(L.KNEE), M.KNEE_BUSH_Y, M.BUSH[0]
    (x0, z0), half, far = L.ANKLE, M.ROD_BUSH[2] / 2, M.ANKLE_PIN_L / 2
    # the bushings hold the pin, but they do not keep it straight
    out, inside = bore(L.KNEE, d, (y - 3.0, y + 3.0)), bore(L.KNEE, d, (-y - 3.0, -y + 3.0))
    ankle = bore(L.ANKLE, M.PIN_D, (M.EAR_IN, far)), bore(L.ANKLE, M.PIN_D, (-far, -M.EAR_IN))
    def tongue(side: int) -> Spot:          # its front (1) or rear side, below the ankle
        return both(flat((x0 + side * M.TONGUE_R, z0 - S.TONGUE_ARM), 0.0 if side > 0 else 180.0,
                         (S.SLOT[1] - S.SLOT[0]) / 2), _beside_spring)
    ear = (M.PIN_D, 2 * M.ANKLE_R)          # the whole face round the pin: a narrower ring may meet no triangle
    square = L.polar(1.0, L.SHANK_A + 90.0)
    screws = [(L.KNEE[0] + a, L.KNEE[1] + b) for a, b in (_turned(at, L.SHANK_A) for at in M.COVER_BOLTS)]
    joint = L.LINK_IN[0]
    return Frame(
        "lower_link", "shank", ("link box", "link cover", "knee pin", "ankle pin", "link rod pin"), 4.0,
        # The third one gets nothing as long as the loads are in balance. Where a drive works against inertia alone, it
        # stands for the weight of the foot.
        held=(Hold(out, IN_PLANE, on_average=True), Hold(inside, XYZ, on_average=True),
              Hold(ankle[0], ((square[0], 0.0, square[1]),), on_average=True)),
        loads={"ankle outer": ankle[0], "ankle inner": ankle[1], "rod": bore(pin, M.PIN_D, (-half, half)),
               "ear outer": disc(L.ANKLE, ear, L.LINK_OUT[0]), "ear inner": disc(L.ANKLE, ear, L.LINK_IN[1]),
               "tongue front": tongue(1), "tongue rear": tongue(-1), "bent stop": _knee_stop("bent"),
               "straight stop": _knee_stop("straight")},
        pushes=on_lower_link, cases=S.IN_LEG,
        leave_out=(near(L.KNEE, d / 2 + 0.6), near(L.ANKLE, M.PIN_D / 2 + 0.6), near(pin, M.PIN_D / 2 + 0.6), tongue(1),
                   tongue(-1)), seams=((1, joint),),
        check_at=("ankle", near(L.ANKLE, 6.0)),
        steel=either(near(L.KNEE, d / 2), near(L.ANKLE, M.PIN_D / 2), near(pin, M.PIN_D / 2)),
        slides=(Slide(1, lambda: _part_of(M.link_box(), L.shank(L.LINK_OUT[0]),
                                          _box((-300, 300), (joint, joint + THIN), (-400, 100))),
                      either(round_points(1, screws, M.COVER_BOSS), near(L.KNEE, d / 2 + 0.1),
                             near(L.ANKLE, M.PIN_D / 2 + 0.1))),))


def _turned(point: tuple[float, float], degrees: float) -> tuple[float, float]:
    c, s = L.polar(1.0, degrees)
    return c * point[0] - s * point[1], s * point[0] + c * point[1]


def _upper_link(knee: str = "X4") -> Frame:
    d, mount = M.BUSH[1], M.DRIVES[knee].housing_screws.circle
    axle = bore((0, 0), M.AXLE[1], (S.ARM_Y - M.AXLE_BUSH[2] / 2, S.ARM_Y + M.AXLE_BUSH[2] / 2))
    return Frame(
        "upper_link" if knee == "X4" else "upper_link_x6", "thigh",
        ("outer plate", "inner plate", "link frame", "straight stop", "outer axle"), 5.0,
        held=(Hold(disc((0, 0), HUB_RING, L.THIGH_IN[1]), XYZ), Hold(axle, IN_PLANE, on_average=True)),
        loads={"knee outer": bore(L.KNEE, d, L.THIGH_OUT), "knee inner": bore(L.KNEE, d, L.THIGH_IN),
               "washer outer": disc(L.KNEE, (d, M.WASHER[1]), L.THIGH_OUT[1]),
               "washer inner": disc(L.KNEE, (d, M.WASHER[1]), L.THIGH_IN[0]),
               "crank bearing": bore(L.AXIS_K, d, L.THIGH_IN),
               "knee drive": disc(L.AXIS_K, press_ring(mount), L.THIGH_OUT[0]),
               "bumper": disc(L.AXIS_K, (M.DRIVES[knee].body_d - 2.0, 2 * mount), L.THIGH_OUT[0]),
               **{which: _block_face(which) for which in M.BLOCKS}},
        pushes=on_upper_link, knee=knee,
        leave_out=(both(near((0, 0), M.HUB_CIRCLE + 5.0), lambda p: p[:, 1] < 0),
                   both(near((0, 0), M.AXLE[1] / 2 + 0.6), lambda p: p[:, 1] > 0),
                   near(L.KNEE, d / 2 + 1.0), near(L.AXIS_K, d / 2 + 1.0),
                   both(near(L.AXIS_K, mount / 2 + 5.0), lambda p: p[:, 1] > 0)),
        seams=((1, L.THIGH_OUT[1] + M.SEAT), (1, L.THIGH_IN[0] - M.SEAT)), sunk=M.SEAT,
        # 0.05 mm of air are round the ends of the blocks: the mesher trips over it
        check_at=("knee", near(L.KNEE, 20.0)), fill=lambda: [*_block_ends(False, 0.06), *_block_ends(True, 0.06)],
        steel=both(near((0, 0), M.AXLE[1] / 2 + 0.01), lambda p: p[:, 1] > L.THIGH_OUT[0] - L.AXLE_SUNK),
        # A block that slips leans against the walls of its recess after 0.05 mm: a rim of metal stands for them. Under
        # its end nothing holds it
        slides=tuple(Slide(1, lambda inner=inner: cq.Compound.makeCompound(_block_ends(inner, -THIN)), nowhere)
                     for inner in (False, True)))


def _yoke_frame() -> Frame:
    y, w, mount = L.DRIVE_PLATE, L.WALL_X, M.X4.housing_screws.circle
    middle, edge = M.DRIVE_Y, L.ARM[1]
    drive_plate = lambda room: _part_of(M.drive_plate(), L.leg(y[0]), room)
    top_plate = lambda room: _part_of(M.top_plate(), cq.Location(cq.Vector(0, 0, L.TOP[0])), room)
    front = near_x(M.AXLE[1] / 2 + 0.01, (L.FRONT_WALL[1] - L.AXLE_SUNK, 100.0))
    all_, half = (-200.0, 200.0), L.PLATE / 2
    return Frame(
        "yoke", "yoke",
        ("rear wall", "stop pad", "drive plate", "front wall", "top plate", "outer arm", "front axle"), 6.0,
        held=(Hold(disc_x(HUB_RING, L.REAR_WALL[0]), XYZ),
              Hold(bore_x(M.AXLE[1], (S.FRONT_X - M.AXLE_BUSH[2] / 2, S.FRONT_X + M.AXLE_BUSH[2] / 2)), UPRIGHT,
                   on_average=True)),
        loads={"arm": bore((0, 0), M.AXLE_BUSH[1], L.ARM),
               "pitch drive": disc((0, 0), press_ring(mount), y[1]),
               "back wall": both(layer(0, -w, half=0.02), lambda p: (abs(p[:, 1]) < M.BLOCK[2] / 2 + 0.5)
                                 & (abs(p[:, 2] - M.STOP_Z) < M.BLOCK[0] / 2)),
               "top": both(layer(2, L.TOP[0], half=0.02), lambda p: (abs(p[:, 1]) < M.BLOCK[2] / 2 + 0.5)
                           & (abs(p[:, 0] - M.stop_lever("front")) < M.BLOCK[0] / 2)),
               "nose": _nose},
        pushes=on_yoke, steel=front,
        leave_out=(near_x(M.HUB_CIRCLE + 5.0, (L.REAR_WALL[0] - 10, L.REAR_WALL[1] - 1)),
                   near_x(M.AXLE[1] / 2 + 0.6, (L.FRONT_WALL[0] + 1, L.FRONT_WALL[1] + 30)),
                   near((0, 0), M.AXLE_BUSH[1] / 2 + 1.0),
                   both(near((0, 0), mount / 2 + 5.0), lambda p: p[:, 1] < 0)),
        seams=((0, -w), (0, w), (1, y[0]), (1, edge)),
        check_at=("outer arm", near((0, 0), 18.0)),
        screws={
            "rear wall to drive plate": Screws("M3", 0, -w, -1, 2, (-60.0, L.TOP[1]), M.REAR_JOINT, middle, half),
            "front wall to drive plate": Screws("M3", 0, w, 1, 2, (-60.0, L.TOP[1]), M.FRONT_JOINT, middle, half),
            "drive plate to top plate": Screws("M3", 1, y[0], -1, 0, (-w, w), M.TOP_JOINT, M.TOP_Z, half),
            "rear wall to top plate": Screws("M3", 0, -w, -1, 1, (y[0], edge), M.TOP_REAR, M.TOP_Z, half),
            "outer arm to top plate": Screws("M3", 1, edge, 1, 0, (-w, 60.0), M.ARM_TOP, M.TOP_Z, half),
            "outer arm to rear wall": Screws("M3", 1, edge, 1, 2, (-60.0, L.TOP[1]), M.ARM_REAR, M.REAR_X, half)},
        slides=(
            Slide(0, lambda: drive_plate(_box((-w, -w + THIN), all_, all_)),
                  round_points(0, [(middle, z) for z in M.REAR_JOINT_PIN], 2.0)),
            Slide(0, lambda: drive_plate(_box((w - THIN, w), all_, all_)),
                  round_points(0, [(middle, z) for z in M.FRONT_JOINT_PIN], 2.0)),
            Slide(1, lambda: top_plate(_box((-w + THIN, w), (y[0], y[0] + THIN), all_)),
                  round_points(1, [(x, M.TOP_Z) for x in M.TOP_JOINT], HEAD_R)),
            Slide(0, lambda: top_plate(_box((-w, -w + THIN), all_, all_)),
                  round_points(0, [(at, M.TOP_Z) for at in M.TOP_REAR], HEAD_R)),
            Slide(1, lambda: _part_of(M.outer_arm(), L.leg(L.ARM[0]), _box(all_, (edge, edge + THIN), all_)).intersect(
                      cq.Workplane(obj=_box((-w - L.PLATE, 45.0), (edge, edge + THIN), L.TOP).val().fuse(
                          _box((-w - L.PLATE, -w), (edge, edge + THIN), (-60.0, L.TOP[0])).val())).val()),
                  round_points(1, S.ARM_SCREWS, HEAD_R))))


def _nose(p: np.ndarray) -> np.ndarray:
    """The two edges of the rear wall's nose, where a roll stop presses."""
    c, s = L.polar(1.0, M.NOSE_A)
    dy, dz = p[:, 1] - L.ROLL_Y, p[:, 2]
    return ((abs(abs(dz * c - dy * s) - M.NOSE_HALF) < 0.02) & (abs(dy * c + dz * s - M.ROLL_LEVER) < 4.0)
            & (p[:, 0] < L.REAR_WALL[1] + 0.01))


def _hip_frame() -> Frame:
    (x0, x1), mount, all_ = M.SPINE_X, M.X4.housing_screws.circle, (-200.0, 200.0)
    pins = round_points(0, [(M.SPINE_Y, z) for z in M.SPINE_PIN], 2.5)
    def spine(x: tuple[float, float]) -> Callable[[], cq.Shape]:
        return lambda: leg()["spine"].shape.intersect(_box(x, all_, all_).val())
    def screw(at: tuple[float, float]) -> Spot:         # where one of the four M6 presses the spine against the robot
        return both(layer(1, L.SPINE[0], half=0.01), near(at, 8.0))
    return Frame(
        "hip", "hip", ("spine", "roll plate", "front bulkhead", "roll out stop", "roll in stop"), 5.0,
        # Each screw spreads its hold evenly. A stiff spot would give endless stress at its rim.
        held=tuple(Hold(screw(at), XYZ, on_average=True) for at in L.INTERFACE),
        loads={"front bearing": bore_x(M.AXLE_BUSH[1], L.BULKHEAD),
               "roll drive": disc_x(press_ring(mount), L.ROLL_PLATE[0]),
               "out stop": _roll_face("out"), "in stop": _roll_face("in")},
        pushes=on_hip,
        leave_out=(*(screw(at) for at in L.INTERFACE),
                   near_x(M.AXLE_BUSH[1] / 2 + 1.0, (L.BULKHEAD[0] - 1, L.BULKHEAD[1] + 1)),
                   near_x(mount / 2 + 5.0, (L.ROLL_PLATE[0] - 1, L.ROLL_PLATE[1] + 1))), seams=((0, x0), (0, x1)),
        check_at=("front bearing", near_x(18.0, L.BULKHEAD)),
        screws={name: Screws("M4", 0, x, side, 2, all_, M.SPINE_JOINT, M.SPINE_Y, (L.SPINE[1] - L.SPINE[0]) / 2)
                for name, x, side in (("roll plate to spine", x0, -1), ("front bulkhead to spine", x1, 1))},
        slides=(Slide(0, spine((x0, x0 + THIN)), pins), Slide(0, spine((x1 - THIN, x1)), pins)))


FRAMES = {f.name: f for f in (_foot_frame(), _lower_link(), _crank_frame(), _upper_link(), _yoke_frame(), _hip_frame(),
                              _crank_frame("X6"), _upper_link("X6"))}


# --- the calculation --------------------------------------------------------------------------------------------------

def body(frame: Frame) -> cq.Shape:
    a = leg(knee=frame.knee)
    shapes = [a[name].shape for name in frame.parts] + frame.fill()
    whole = (shapes[0].fuse(*shapes[1:]) if len(shapes) > 1 else shapes[0]).clean()
    if len(whole.Solids()) != 1 or not whole.isValid():
        raise ValueError(f"{frame.name}: the parts do not form one piece")
    solid = whole.Solids()[0]
    out = cq.Solid.makeSolid(solid.outerShell())                            # closed hollows inside count as filled,
    holes = [cq.Solid.makeSolid(shell) for shell in solid.innerShells()]    # but only the small ones
    large = [h for h in holes if abs(h.Volume()) > 50.0]
    return out.cut(*large) if large else out


def loads_of(frame: Frame, s: S.State) -> dict[str, np.ndarray]:
    """The wrenches of all neighbors, without those that do nothing."""
    out = {name: wrench(frame.group, s, push) for name, push in frame.pushes(s).items()}
    return {name: w for name, w in out.items() if np.abs(w).max() > 1e-6}


def made_for(frame: Frame) -> dict[str, list[float]]:
    """What a run belongs to: the parts of the frame where they sit, and the sum of all loads in every load case."""
    def total(case: str) -> float:
        return sum(np.abs(w).sum() for s in frame.states(case) for w in loads_of(frame, s).values())
    parts = {key: v for key, v in fingerprint(leg(knee=frame.knee)).items() if key.rsplit(", ", 1)[0] in frame.parts}
    return parts | {case: [round(float(total(case)))] for case in frame.cases}


@dataclass(frozen=True)
class Run:
    """One solution: what every unit load does to the skin."""

    m: Mesh
    outer: np.ndarray                       # nodes of the skin
    good: np.ndarray                        # which of them count
    units: list[tuple[str, int]]            # neighbor, and which of FORCES
    middles: dict[str, np.ndarray]
    stress: np.ndarray                      # unit x node x 6
    moves: np.ndarray                       # unit x node x 3, all nodes
    pulls: dict[str, tuple[np.ndarray, np.ndarray]]         # see Screws.pulls

    def weights(self, loads: dict[str, np.ndarray]) -> np.ndarray:
        """How much of every unit load a state holds. The unit loads turn about the middles of their patches."""
        about = {name: np.r_[w[:3], (w[3:] - np.cross(self.middles[name], w[:3])) / 1000.0]
                 for name, w in loads.items()}
        return np.array([about[name][k] if name in about else 0.0 for name, k in self.units])


def run(frame: Frame, shape: cq.Shape, folder: Path, fine: list[Fine], used: dict[str, set[int]], slide: bool) -> Run:
    """used: which of the six unit loads any state needs, by neighbor."""
    layers = [joint.layer() for joint in frame.slides] if slide else []
    m = mesh(shape, frame.size, folder, fine, layers=layers)
    skin_ = skin(m)
    patches = {name: patch(m, skin_, spot) for name, spot in frame.loads.items() if used.get(name)}
    units = [(name, k) for name in patches for k in sorted(used[name])]
    loads = []
    for name, k in units:
        one = np.eye(6)[k] * (1.0 if k < 3 else 1000.0)     # 1 N or 1 N·m
        loads.append((patches[name].nodes, spread(patches[name], one[:3], one[3:])))
    middles = m.middles
    elastic = np.broadcast_to(frame.metal.matrix, (len(m.t), 6, 6)).copy()
    if frame.steel:
        elastic[frame.steel(middles)] = STEEL.matrix
    for joint, layer_ in zip(frame.slides, layers):
        elastic[within(layer_, middles) & ~joint.fixed(middles)] = slippery(frame.metal.young, joint.axis)
    nodes = np.unique(skin_)
    moves, stress = solve(m, elastic, frame.held, loads, nodes)
    good = ~np.any([spot(m.p[nodes]) for spot in (*frame.leave_out, frame.beside_seams)], axis=0)
    pulls = {name: line.pulls(m, elastic, moves) for name, line in frame.screws.items()}
    return Run(m, nodes, good, units, {name: p.middle for name, p in patches.items()}, stress, moves, pulls)


def alternating(states: tuple[S.State, ...], weights: np.ndarray, fields: np.ndarray, tears: float) -> tuple:
    """The highest alternating stress between any two states in the same pose, or between one of them and a foot in the
    air. weights: state x unit. fields: unit x node x 6.

    Half the difference of the two is what alternates. Their mean counts too (Goodman): the result is the fully reversed
    stress that would tire the metal as much. Returns it with the number of the node, the two states, and the highest
    value at every node that was looked at."""
    poses: dict[tuple[float, float], list[int]] = {}
    for k, s in enumerate(states):
        poses.setdefault((s.pitch, s.flexion), []).append(k)
    groups = [([None, *(states[k] for k in group)], np.r_[np.zeros((1, weights.shape[1])), weights[group]])
              for group in poses.values()]
    single = np.zeros(fields.shape[1], np.float32)
    for _, loads in groups:
        for one in np.tensordot(loads.astype(np.float32), fields, 1):
            single = np.maximum(single, mises(one))
    order, best, each_node = np.argsort(-single), (0.0, 0, None, None), np.zeros(len(single))
    for start in range(0, len(order), 300):
        nodes = order[start:start + 300]
        if 1.3 * single[nodes[0]] < 0.7 * best[0]:          # no pair can be much worse than its two states alone
            break
        for group, loads in groups:
            each = np.tensordot(loads, fields[:, nodes], 1)
            i, j = np.triu_indices(len(group), 1)
            value = mises((each[i] - each[j]) / 2) / (1 - np.minimum(mises((each[i] + each[j]) / 2) / tears, 0.95))
            each_node[nodes] = np.maximum(each_node[nodes], value.max(0))
            pair, node = np.unravel_index(value.argmax(), value.shape)
            if value[pair, node] > best[0]:
                best = (float(value[pair, node]), int(nodes[node]), group[i[pair]], group[j[pair]])
    return *best, each_node


def evaluate(frame: Frame, r: Run, loads: dict[str, list[dict[str, np.ndarray]]]) -> tuple[dict, np.ndarray]:
    """The highest stress of every load case and where it is, and how much of its limit every node of the skin uses."""
    p, watch = r.m.p[r.outer], frame.check_at[1](r.m.p)
    follows = r.moves[:, watch].mean(1)                                     # movement of the watched place
    out, use = {}, np.zeros(len(p))
    for case, all_loads in loads.items():
        states, weights = frame.states(case), np.array([r.weights(one) for one in all_loads])
        moved_ = np.linalg.norm(weights @ follows, axis=1)
        limit = (S.ENDURES if case == "reversed" else S.YIELD)[frame.material] / S.NEED[case]
        best, left_out = (0.0, 0, None), 0.0
        if case == "reversed":
            value, top, one, two, each = alternating(states, weights, r.stress[:, r.good], TEARS[frame.material])
            best, use[r.good] = (value, np.flatnonzero(r.good)[top], (one, two)), np.maximum(use[r.good], each / limit)
        else:
            for a in range(0, len(states), CHUNK):
                each = mises(np.tensordot(weights[a:a + CHUNK].astype(np.float32), r.stress, 1))
                left_out = max(left_out, float(each[:, ~r.good].max(initial=0.0)))
                each[:, ~r.good] = 0.0
                use = np.maximum(use, each.max(0) / limit)
                k, top = np.unravel_index(each.argmax(), each.shape)
                if each[k, top] > best[0]:
                    best = (float(each[k, top]), int(top), (states[a + k],))
        value, top, found = best
        shown = next(s for s in found if s)
        push = [[round(float(v)) for v in s.f] if s else [0, 0, 0] for s in found]
        out[case] = {"mpa": round(value, 1), "at": [round(float(v), 1) for v in p[top]], "pitch": shown.pitch,
                     "flexion": shown.flexion, "foot_n": push if len(push) > 1 else push[0],
                     f"{frame.check_at[0]}_moves_mm": round(float(moved_.max()), 3)}
        if case != "reversed":
            out[case]["left_out_mpa"] = round(left_out, 1)
            out[case]["screws_n"] = {name: round(float((weights @ straight + abs(weights @ turn)).max()))
                                     for name, (straight, turn) in r.pulls.items()}
    return out, use


def hot_spots(p: np.ndarray, use: np.ndarray, fine: list[Fine], most: int = 6) -> list[Fine]:
    """Where to make the mesh finer next: the places closest to their limit, some distance from each other."""
    out = []
    for n in np.argsort(-use):
        if use[n] < 0.75 * use.max() or len(out) == most:
            break
        if all(np.linalg.norm(p[n] - f.at) > 0.75 * NEAR for f in fine + out):
            out.append(Fine(tuple(float(v) for v in p[n]), FINEST, NEAR))
    return out


def work_out(frame: Frame, slide: bool = False, say: Callable[[str], None] = print) -> dict:
    loads = {case: [loads_of(frame, s) for s in frame.states(case)] for case in frame.cases}
    used: dict[str, set[int]] = {}
    for one in (w for each in loads.values() for w in each):
        for name in one:
            used.setdefault(name, set()).update(range(6))
    shape, fine, before = body(frame), [], {}
    for turn in range(max(ROUNDS)):
        with tempfile.TemporaryDirectory() as folder:
            r = run(frame, shape, Path(folder), fine, used, slide)
        found, use = evaluate(frame, r, loads)
        change = max((abs(found[c]["mpa"] / before[c]["mpa"] - 1) for c in before), default=1.0)
        say(f"{frame.name}{', sliding' if slide else ''}: {len(r.m.p)} nodes, " + ", ".join(
            f"{c} {v['mpa']:.0f}" for c, v in found.items()) + f" MPa, changed by {change:.0%}")
        if change < SETTLED or turn == ROUNDS[len(r.m.p) > LARGE] - 1:
            break
        more, before = hot_spots(r.m.p[r.outer], use, fine), found
        fine = fine + more if more else [replace(f, size=0.6 * f.size) for f in fine]       # no new place: finer still
    return {"nodes": len(r.m.p), "last_change": round(change, 3), "cases": found}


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
        result[name] = {"made_for": made_for(frame), "glued": work_out(frame)}
        if frame.slides:
            result[name]["sliding"] = work_out(frame, slide=True)
        for how in ("glued", "sliding") if frame.slides else ("glued",):
            for case, r in result[name][how]["cases"].items():
                limit = (S.ENDURES if case == "reversed" else S.YIELD)[frame.material]
                print(f"{name:11s} {how:8s} {case:10s} {r['mpa']:6.1f} MPa  factor {limit / r['mpa']:5.2f} "
                      f"(needs {S.NEED[case]:g})  {r}", flush=True)
        RESULT.write_text(as_json(result))


if __name__ == "__main__":
    main(sys.argv[1:])
