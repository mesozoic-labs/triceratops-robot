# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""How close moving parts come to each other. Meshes of the real parts, moved by `layout.place` through many poses."""

from __future__ import annotations

import re
from collections.abc import Iterable
from dataclasses import dataclass

import manifold3d
import numpy as np

from cad.common.assembly import Assembly
from cad.common.clearance import mesh

from . import layout as L

Pose = tuple[float, float, float, float]                    # roll, pitch, flexion, ankle


@dataclass
class Body:
    group: str
    name: str
    mesh: manifold3d.Manifold
    corners: np.ndarray                     # of its bounding box, 8 x 4
    step: int


@dataclass
class Gap:
    distance: float
    pose: Pose
    overlap: float = 0.0


def family(name: str) -> str:
    """Screws and pins of one kind in one part count as one body: "rear wall/hub/3" and "roll hub dowel 2" lose their
    number."""
    return re.sub(r"[/ ]\d+$", "", name) if "/" in name or "dowel" in name else name


def body(group: str, name: str, solid: manifold3d.Manifold, step: int = 0) -> Body:
    x0, y0, z0, x1, y1, z1 = solid.bounding_box()
    corners = np.array([(x, y, z, 1.0) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    return Body(group, name, solid, corners, step)


def bodies(a: Assembly, tolerance: float = 0.05, skip_groups: tuple[str, ...] = ("springs",),
           angle: float = 0.3) -> list[Body]:
    """The parts of an assembly at the zero pose."""
    found: dict[tuple[str, str], list] = {}
    steps: dict[tuple[str, str], int] = {}
    for item in a.items:
        if item.group in skip_groups:
            continue
        key = (item.group, family(item.name))
        found.setdefault(key, []).append(mesh(item.shape, tolerance, angle))
        steps[key] = item.step
    return [body(*key, manifold3d.Manifold.batch_boolean(m, manifold3d.OpType.Add), steps[key])
            for key, m in found.items()]


def _apart(a: np.ndarray, b: np.ndarray) -> float:
    """At least this far apart: distance between two axis-aligned boxes given by their corners."""
    gap = np.maximum(np.maximum(b[:, :3].min(0) - a[:, :3].max(0), a[:, :3].min(0) - b[:, :3].max(0)), 0.0)
    return float(np.linalg.norm(gap))


def gaps(all_bodies: list[Body], pairs: Iterable[tuple[str, str, list[Pose]]], *, reach: float = 6.0,
         skip: Iterable[tuple[str, str]] = (), place=L.place) -> dict[tuple[str, str], Gap]:
    """The smallest gap of every pair of bodies that comes closer than `reach`, over the poses given for its two
    groups."""
    best: dict[tuple[str, str], Gap] = {}
    skipped = {frozenset(p) for p in skip}
    for one, two, poses in pairs:
        first, second = [b for b in all_bodies if b.group == one], [b for b in all_bodies if b.group == two]
        for pose in poses:
            relative = np.linalg.inv(place(one, pose)) @ place(two, pose)
            for b in second:
                corners = b.corners @ relative.T
                moved = None
                for a in first:
                    old = best.get((a.name, b.name))
                    limit = min(reach, old.distance if old else reach)
                    if frozenset((a.name, b.name)) in skipped or _apart(a.corners, corners) >= limit:
                        if not (old and old.distance <= 0.0):
                            continue
                        if frozenset((a.name, b.name)) in skipped or _apart(a.corners, corners) > 0:
                            continue
                    moved = moved or b.mesh.transform(relative[:3, :4])
                    distance = a.mesh.min_gap(moved, max(limit, 0.01))
                    if distance <= 0.0:
                        shared = (a.mesh ^ moved).volume()
                        if not old or shared > old.overlap:
                            best[(a.name, b.name)] = Gap(0.0, pose, max(shared, 0.0))
                    elif distance < limit:
                        best[(a.name, b.name)] = Gap(distance, pose)
    return best


def closest(a: Assembly, pair: tuple[str, str], pose: Pose) -> Gap:
    """The gap between two bodies in one pose, with much finer meshes than usual: true to 0.02 mm."""
    some = Assembly(a.name)
    some.items = [i for i in a.items if family(i.name) in pair]
    one, two = bodies(some, 0.01, angle=0.1)
    moved = two.mesh.transform((np.linalg.inv(L.place(one.group, pose)) @ L.place(two.group, pose))[:3, :4])
    return Gap(one.mesh.min_gap(moved, 6.0), pose)
