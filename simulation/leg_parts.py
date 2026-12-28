# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Every piece of a leg with its mass, place and inertia: the hind leg from its CAD, the foreleg derived from it.

simulation/bodies.py puts them together. Needs the CAD packages. Everything is calculated, nothing has been weighed.

The foreleg is not drawn yet. It gets the hind leg's pieces in the places that robot/robot.yaml gives it:
  - hip module and yoke: mirrored front to back, nothing else changes. The two hips are meant to be the same parts.
  - foot: as it is.
  - lower link: mirrored and turned. Its length is the same.
  - crank and rod: turned to the front's drive axis. The rod is shorter by the difference of the two.
  - upper link: the front's drives and what a leg with these drives has beside them (cad/leg can draw that). Plates get
    the mass of the outline that the front's three axes need. Bearings, stops and screws move with their axis.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, replace

import numpy as np

from robot.definition import load

ROBOT = load()
GEOMETRY = ROBOT["geometry"]
# Which groups of the CAD move together. The training model counts crank and rod with the upper link, so do we.
BODIES = {"hip": ("hip",), "roll_yoke": ("yoke",), "upper_link": ("thigh", "crank", "rod"),
          "lower_link": ("shank", "springs"), "foot": ("foot",)}
# Pieces of cad/leg that are needed by name. If the leg is built in another way, say here what does the same job now.
NEEDED = {
    "carrier": ("spine", "front bulkhead", "roll plate"),       # hold the roll drive on the trunk. The last one: its x
    "yoke": ("drive plate", "top plate", "outer arm"),          # the box around the hip's pitch axis
    "upper": ("outer plate", "inner plate"),                    # flat, and reach from the hip to the knee
    "lower": ("link box", "link cover"),                        # the lower link, from side to side
    "drives": ("roll drive", "pitch drive", "knee drive"),
    "sole": ("sole",),
}
# They run along the edge of the upper link or between its plates, so they get shorter with it. Anything else as long as
# that is a plate.
EDGES = ("guard", "link frame")
BUMPER = "knee bumper"                      # keeps fingers off the knee drive. A leg may do without it


@dataclass(frozen=True)
class Piece:
    """Kilograms, meters, kg·m² about its own center.

    x forward, y outboard, z up, from the pitch axis in the leg plane.
    """

    group: str
    name: str
    number: str                             # TR-L-..., X4, or the ID of a bought part
    kind: str                               # made, bought or drive
    kg: float
    at: np.ndarray
    inertia: np.ndarray
    corners: np.ndarray                     # of its convex hull. Empty for screws, pins and the like

    def moved(self, turn: np.ndarray, fixed: np.ndarray, to: np.ndarray) -> Piece:
        """Turned (or mirrored) about the point `fixed`, which then lies at `to`."""
        return replace(self, at=turn @ (self.at - fixed) + to, inertia=turn @ self.inertia @ turn.T,
                       corners=(self.corners - fixed) @ turn.T + to)


def drives(end: str) -> dict[str, str]:
    """The types at hip pitch and knee that robot.yaml asks for, in the words of cad/leg."""
    kinds = {j["kind"]: j["drive"] for j in ROBOT["joints"] if ROBOT["legs"][j["leg"]]["end"] == end}
    return {"pitch": kinds["pitch"], "knee": kinds["flexion"]}


def known(pieces: list[Piece]) -> list[Piece]:
    """The same pieces, after a look whether everything that is needed by name is there."""
    names = {p.name for p in pieces}
    missing = [name for wanted in NEEDED.values() for name in wanted if name not in names]
    new = {p.group for p in pieces} - {group for groups in BODIES.values() for group in groups}
    long = [p.name for p in pieces if p.group == "thigh" and p.kind == "made" and len(p.corners)
            and np.ptp(p.corners @ HIND["knee"]) > 0.8 * GEOMETRY["hind"]["upper_length"] ** 2
            and p.name not in NEEDED["upper"] and not any(word in p.name for word in EDGES)]
    if missing or long or new:
        raise SystemExit("cad/leg is built in another way than simulation/leg_parts.py thinks. "
                         "Look at BODIES and NEEDED there.\n"
                         f"No longer in the leg: {', '.join(missing) or 'none'}\n"
                         f"As long as the upper link, but not known as one of its plates: {', '.join(long) or 'none'}\n"
                         f"Groups that belong to no body: {', '.join(sorted(new)) or 'none'}")
    return pieces


def read(pitch: str, knee: str) -> list[Piece]:
    """The left hind leg as cad/leg draws it with these drives. Takes a minute."""
    import cadquery as cq
    import manifold3d

    from cad.common.clearance import mesh
    from cad.common.fasteners import Screw
    from cad.leg.assembly import leg
    from cad.leg.masses import grams

    out = []
    for item in leg(pitch=pitch, knee=knee).items:
        kind, mass = grams(item)
        volume = item.shape.Volume()
        corners = np.zeros((0, 3))
        if not isinstance(item.thing, Screw) and volume > 900:
            points = mesh(item.shape, 0.4, 0.35).to_mesh().vert_properties[:, :3]
            hull = manifold3d.Manifold.hull_points(np.asarray(points, float)).simplify(0.6)
            corners = np.asarray(hull.to_mesh().vert_properties[:, :3], float) / 1000
        number = getattr(item.thing, "number", None) or getattr(item.thing, "id", None) or item.thing.name
        out.append(Piece(item.group, item.name, number, "drive" if kind == "drives" else kind, mass / 1000,
                         np.array(item.shape.Center().toTuple()) / 1000,
                         np.array(cq.Shape.matrixOfInertia(item.shape)) * mass / volume * 1e-9, corners))
    return known(out)


# --- the foreleg ------------------------------------------------------------------------------------------------------

MIRROR = np.diag([-1.0, 1.0, 1.0])          # front to back


def points(end: str) -> dict[str, np.ndarray]:
    """The axes and pins of a leg in its plane."""
    g = GEOMETRY[end]
    knee, drive = np.array(g["knee"]), np.array(g["drive_axis"])
    along = (knee - drive) / np.linalg.norm(knee - drive)
    pin = g["crank_radius"] * np.array([-along[1], along[0]])               # cranks stand square to the rod at zero
    flat = {"hip": np.zeros(2), "drive": drive, "knee": knee, "ankle": knee + np.array(g["ankle"]),
            "upper pin": drive + pin, "lower pin": knee + pin}
    return {name: np.array([p[0], 0.0, p[1]]) for name, p in flat.items()}


HIND, FORE = points("hind"), points("fore")


def turn(before: np.ndarray, after: np.ndarray) -> np.ndarray:
    """The rotation in the leg plane that brings one direction to another."""
    angle = math.atan2(after[2], after[0]) - math.atan2(before[2], before[0])
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def nearest(at: np.ndarray, names: tuple[str, ...]) -> str:
    return min(names, key=lambda n: math.hypot(at[0] - HIND[n][0], at[2] - HIND[n][2]))


def outline(corners: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Area of a flat piece seen from the side, its center, and its second moments about that: xx, xz, zz."""
    from scipy.spatial import ConvexHull
    flat = corners[:, [0, 2]]
    ring = flat[ConvexHull(flat).vertices]
    p, q = ring, np.roll(ring, -1, axis=0)
    cross = p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]
    area = cross.sum() / 2
    center = ((p + q) * cross[:, None]).sum(0) / (6 * area)
    p, q = p - center, q - center
    cross = p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]
    moments = np.array([[((p[:, i] * p[:, j] + q[:, i] * q[:, j]) * 2 + p[:, i] * q[:, j] + q[:, i] * p[:, j]) @ cross
                         for i in (0, 1)] for j in (0, 1)]) / 24
    return area, center, moments


def plate(piece: Piece, corner_to: Callable[[np.ndarray], np.ndarray]) -> Piece:
    """A flat plate whose outline moves corner by corner. As heavy for its area as before."""
    corners = np.array([corner_to(c) for c in piece.corners])
    area, center, moments = outline(corners)
    kg = float(piece.kg * area / outline(piece.corners)[0])
    (xx, xz), (_, zz) = moments / area
    thin = np.ptp(corners[:, 1]) ** 2 / 12
    inertia = kg * np.array([[zz + thin, 0, -xz], [0, xx + zz, 0], [-xz, 0, xx + thin]])
    return replace(piece, kg=kg, at=np.array([center[0], piece.at[1], center[1]]), inertia=inertia, corners=corners)


def foreleg(hind: list[Piece]) -> list[Piece]:
    """The left foreleg from the pieces of a hind leg that has the front's drives."""
    upper = turn(MIRROR @ HIND["knee"], FORE["knee"]) @ MIRROR
    lower = turn(MIRROR @ (HIND["ankle"] - HIND["knee"]), FORE["ankle"] - FORE["knee"]) @ MIRROR
    link = turn(HIND["knee"] - HIND["drive"], FORE["knee"] - FORE["drive"])
    crank = turn(HIND["upper pin"] - HIND["drive"], FORE["upper pin"] - FORE["drive"])
    shorter = GEOMETRY["hind"]["rod_length"] - GEOMETRY["fore"]["rod_length"]
    axes = ("hip", "drive", "knee")

    def beside(at: np.ndarray, way: np.ndarray, names: tuple[str, ...] = axes) -> np.ndarray:
        name = nearest(at, names)
        return way @ (at - HIND[name]) + FORE[name]

    def placed(p: Piece) -> Piece:
        if p.group in ("hip", "yoke"):
            return p.moved(MIRROR, HIND["hip"], FORE["hip"])
        if p.group == "foot":
            return p.moved(np.eye(3), HIND["ankle"], FORE["ankle"])
        if p.group in ("shank", "springs"):
            if math.dist(p.at[[0, 2]], HIND["lower pin"][[0, 2]]) < 0.010:
                return p.moved(link, HIND["lower pin"], FORE["lower pin"])
            return p.moved(lower, HIND["knee"], FORE["knee"])
        if p.group == "crank":
            return p.moved(crank, HIND["drive"], FORE["drive"])
        if p.group == "rod":
            if p.kind == "made":                                            # the bar with its two eyes
                middle = lambda x: (x["upper pin"] + x["lower pin"]) / 2    # noqa: E731
                length = np.ptp(p.corners @ (HIND["knee"] - HIND["drive"])) / GEOMETRY["hind"]["rod_length"]
                part = 1 - shorter / length
                bar = replace(p, kg=p.kg * part, inertia=p.inertia * part ** 3,
                              corners=p.at + (p.corners - p.at) * part)
                return bar.moved(link, middle(HIND), middle(FORE))
            pin = nearest(p.at, ("upper pin", "lower pin"))
            return p.moved(link, HIND[pin], FORE[pin])
        if p.kind == "drive" or p.name == BUMPER:
            return p.moved(np.eye(3), HIND["drive"], FORE["drive"])
        if p.name in NEEDED["upper"]:
            return plate(p, lambda c: beside(c, upper))
        if any(word in p.name for word in EDGES):
            part = GEOMETRY["fore"]["upper_length"] / GEOMETRY["hind"]["upper_length"]
            short = replace(p, kg=p.kg * part, inertia=p.inertia * part ** 3, corners=p.at + (p.corners - p.at) * part)
            return short.moved(upper, HIND["knee"] / 2, FORE["knee"] / 2)
        name = nearest(p.at, axes)
        return p.moved(upper, HIND[name], FORE[name])

    return [placed(p) for p in hind]
