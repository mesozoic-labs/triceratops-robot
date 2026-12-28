# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Finds what the geometry kernel has lost. A cut, a join or a sweep along a path sometimes fails without an error. Then
a channel, a hole or a rib that is drawn is missing in the model, and with it in every file for the workshop."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import cadquery as cq
import manifold3d

from .clearance import mesh

LEFT = 0.15             # share of a tool that may stay in the part: round faces become flat triangles


@dataclass(frozen=True)
class Step:
    """One cut or join: what was there before, what was taken away or added, and what came out."""

    kind: str
    before: cq.Shape
    others: tuple[cq.Shape, ...]
    after: cq.Shape


def _size(shape: cq.Shape) -> str:
    b = shape.BoundingBox()
    return (f"{b.xlen:.1f} × {b.ylen:.1f} × {b.zlen:.1f} mm at ({b.center.x:.1f}, {b.center.y:.1f}, "
            f"{b.center.z:.1f})")


def _watch(make: Callable[[], object]) -> tuple[list[Step], list[str]]:
    """Runs `make`. Returns every cut and every join of solid bodies in it, and what is wrong with its sweeps."""
    found, short = [], []
    plain = {(c, kind): vars(c)[kind] for c in (cq.Shape, cq.Compound) for kind in ("cut", "fuse")}
    plain[cq.Solid, "sweep"], sweep = vars(cq.Solid)["sweep"], cq.Solid.sweep
    def noted(kind: str, old: Callable) -> Callable:
        def do(self: cq.Shape, *others: cq.Shape, **more) -> cq.Shape:
            out = old(self, *others, **more)
            if self.Solids():
                found.append(Step(kind, self, others, out))
            return out
        return do
    def swept(*what, **more) -> cq.Shape:
        out = sweep(*what, **more)
        face, path = (what[0], what[1]) if isinstance(what[0], cq.Face) else (cq.Face.makeFromWires(*what[:2]), what[2])
        share = out.Volume() / (face.Area() * path.Length())
        if abs(share - 1) > 0.05:
            short.append(f"a sweep has {100 * share:.0f} % of its volume: {_size(out)}")
        return out
    for (c, kind), old in plain.items():
        setattr(c, kind, staticmethod(swept) if kind == "sweep" else noted(kind, old))
    try:
        make()
    finally:
        for (c, kind), old in plain.items():
            setattr(c, kind, old)
    return found, short


def lost(make: Callable[[], object]) -> list[str]:
    """What gets lost while `make` runs. A second program measures every cut and every join again, with meshes.

    When the same body goes through another step later on that works, the failed one does not count: some programs try
    again with other tools."""
    steps, out = _watch(make)
    meshes: dict[int, manifold3d.Manifold] = {}                 # by id: `steps` keeps the shapes, so no id comes twice
    def body(shape: cq.Shape) -> manifold3d.Manifold:
        if id(shape) not in meshes:
            meshes[id(shape)] = mesh(shape)
        return meshes[id(shape)]
    def wrong(s: Step) -> list[str]:
        bad = []
        for one in (solid for other in s.others for solid in other.Solids()):
            try:
                tool, before, after = mesh(one), body(s.before), body(s.after)
            except ValueError as error:
                bad.append(f"{error}: {_size(one)}")
                continue
            held = (before ^ tool).volume()
            if s.kind == "fuse":
                if (tool - after).volume() > LEFT * tool.volume():
                    bad.append(f"a join has lost {_size(one)}")
            elif held < 1e-3 * min(tool.volume(), 10.0):
                bad.append(f"a cut takes nothing away: {_size(one)}")
            elif (after ^ tool).volume() > LEFT * held:
                bad.append(f"a cut is missing: {_size(one)}")
        return bad
    bad = [wrong(s) for s in steps]
    return out + [text for n, s in enumerate(steps) for text in bad[n] if not any(
        later.before is s.before and not bad[k] for k, later in enumerate(steps[n + 1:], n + 1))]
