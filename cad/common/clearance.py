# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Smallest gaps between moving groups, over any set of joint angles. Fast enough to sweep thousands of poses."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass

import cadquery as cq
import manifold3d
import numpy as np

Pose = tuple[float, ...]


def mesh(shape: cq.Shape, tolerance: float = 0.05, angle: float = 0.25) -> manifold3d.Manifold:
    """A watertight mesh of a solid. A cylinder lies up to angle² / 32 of its radius inside the true surface, 0.06 mm at
    a radius of 30 mm. A ball or a rounded edge lies up to angle² / 4 of it inside, 0.2 mm at a radius of 12 mm.
    `tolerance` counts for other curves, as a part of the length of each edge."""
    try:
        return _mesh(shape, tolerance, angle)
    except manifold3d.ManifoldError:                            # now and then a face gets no triangles: try finer
        try:
            return _mesh(shape.copy(), 0.6 * tolerance, 0.8 * angle)
        except manifold3d.ManifoldError as error:
            raise ValueError("no watertight mesh") from error


def _mesh(shape: cq.Shape, tolerance: float, angle: float) -> manifold3d.Manifold:
    solids = shape.Solids()
    if not solids:
        raise ValueError("not a solid")
    out = []
    for solid in solids:
        points, triangles = solid.tessellate(tolerance, angle)
        xyz = np.array([p.toTuple() for p in points])
        rounded, inverse = np.unique(np.round(xyz, 5), axis=0, return_inverse=True)
        tri = inverse.reshape(-1)[np.array(triangles)]
        tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
        body = manifold3d.Manifold(manifold3d.Mesh(rounded.astype(np.float32), tri.astype(np.uint32)))
        if body.status() != manifold3d.Error.NoError or body.volume() <= 0:
            raise ValueError(f"meshing failed: {body.status()}")
        out.append(body)
    return out[0] if len(out) == 1 else manifold3d.Manifold.compose(out) if hasattr(
        manifold3d.Manifold, "compose") else manifold3d.Manifold.batch_boolean(out, manifold3d.OpType.Add)


@dataclass
class Gap:
    distance: float                 # mm, 0 if they touch
    overlap: float                  # mm3 shared
    pose: Pose

    def __str__(self) -> str:
        where = ", ".join(f"{q:g}" for q in self.pose)
        overlap = f", OVERLAP {self.overlap:.1f} mm3" if self.overlap else ""
        return f"{self.distance:.2f} mm{overlap} at ({where})"


def smallest_gaps(bodies: dict[str, dict[str, manifold3d.Manifold]], place: Callable[[str, Pose], np.ndarray],
                  pairs: Iterable[tuple[str, str, Iterable[Pose]]], reach: float = 40.0) -> dict[tuple[str, str], Gap]:
    """The smallest gap of every pair of bodies.

    bodies: group -> name -> mesh, all drawn at the zero pose. place(group, pose) returns that group's 4 x 4 transform.
    pairs: (group, group, poses to try). Gaps above `reach` are reported as `reach`.
    """
    best: dict[tuple[str, str], Gap] = {}
    for one, two, poses in pairs:
        for pose in poses:
            relative = np.linalg.inv(place(one, pose)) @ place(two, pose)
            for b_name, b in bodies[two].items():
                moved = b.transform(relative[:3, :4])
                for a_name, a in bodies[one].items():
                    distance = a.min_gap(moved, reach)
                    overlap = 0.0
                    if distance <= 0.0:
                        overlap = max(0.0, (a ^ moved).volume())
                    key = (a_name, b_name)
                    old = best.get(key)
                    if old is None or distance < old.distance or overlap > old.overlap:
                        best[key] = Gap(distance, overlap, pose)
    return best
