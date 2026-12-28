# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Plate outlines made of true arcs and straight lines, so a workshop gets clean surfaces."""

from __future__ import annotations

import itertools
import math
from copy import copy
from functools import lru_cache

import cadquery as cq
import numpy as np
from OCP.BRepTools import BRepTools_WireExplorer
from OCP.TopAbs import TopAbs_Orientation

Circle = tuple[float, float, float]         # x, y, radius


@lru_cache
def _plane(name: str, origin: tuple[float, float, float]) -> cq.Plane:
    return cq.Plane.named(name, origin)


class Workplane(cq.Workplane):
    """CadQuery works out a new plane for every single step, which takes a fifth of the time. This one keeps them."""

    def __init__(self, inPlane="XY", origin=(0, 0, 0), obj=None) -> None:
        super().__init__(copy(_plane(inPlane, tuple(origin))) if isinstance(inPlane, str) else inPlane, origin, obj)


_COS, _SIN = (np.array([f(math.tau * step / 1440) for step in range(1441)]) for f in (math.cos, math.sin))


def _supports(circles: list[Circle]) -> list[int]:
    """Which circles the outline of the hull touches, counterclockwise from direction 0."""
    x, y, r = np.array(circles, dtype=float).T[:, :, None]
    order: list[int] = []
    for best in np.argmax(x * _COS + y * _SIN + r, axis=0).tolist():       # the farthest circle in each direction
        if not order or order[-1] != best:
            order.append(best)
    if len(order) > 1 and order[0] == order[-1]:
        order.pop()
    return order


def hull(*circles: Circle, start: float = 0.0, height: float = 1.0) -> Workplane:
    """The rubber band around some circles, extruded from z = start by `height`. A radius may be 0 for a sharp
    corner."""
    chain = _supports(list(circles))
    work = Workplane("XY").workplane(offset=start)
    if len(chain) == 1:
        x, y, r = circles[chain[0]]
        return work.center(x, y).circle(r).extrude(height)
    turns = []
    for i, j in zip(chain, chain[1:] + chain[:1]):
        (xi, yi, ri), (xj, yj, rj) = circles[i], circles[j]
        distance, direction = math.hypot(xj - xi, yj - yi), math.atan2(yj - yi, xj - xi)
        turns.append(direction - math.acos(max(-1.0, min(1.0, (ri - rj) / distance))))
    def at(i: int, a: float) -> tuple[float, float]:
        x, y, r = circles[i]
        return x + r * math.cos(a), y + r * math.sin(a)
    first = at(chain[0], turns[-1])
    work = work.moveTo(*first)
    for n, i in enumerate(chain):
        a0, a1 = turns[n - 1], turns[n]
        while a1 < a0 - 1e-9:
            a1 += math.tau
        if circles[i][2] > 0 and a1 - a0 > 1e-6:
            work = work.threePointArc(at(i, (a0 + a1) / 2), at(i, a1))
        j = chain[(n + 1) % len(chain)]
        target = at(j, a1)
        work = work.close() if n == len(chain) - 1 else work.lineTo(*target)
    return work.extrude(height)


def join(*bodies: Workplane) -> Workplane:
    """One body from several, all fused in one go."""
    first, *others = bodies
    return Workplane(obj=first.val().fuse(*[b.val() for b in others]).clean()) if others else first


def _sharp_inner(face: cq.Face) -> list[cq.Vertex]:
    """Corners of a flat face where the material turns inward: an end mill cannot leave these sharp."""
    out = []
    for wire, hole in [(face.outerWire(), False), *((w, True) for w in face.innerWires())]:
        path = BRepTools_WireExplorer(wire.wrapped)
        steps = []  # start point, direction at the start, direction at the end, in walking order
        while path.More():
            edge = cq.Edge(path.Current())
            backward = path.Current().Orientation() == TopAbs_Orientation.TopAbs_REVERSED
            first, last = (edge.tangentAt(k, mode="length") for k in (0.0, 1.0))
            begin = cq.Vertex(path.CurrentVertex())
            steps.append((begin, last * -1.0, first * -1.0) if backward else (begin, first, last))
            path.Next()
        points = [(v.X, v.Y) for v, _, _ in steps]
        area = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]))
        for n, (vertex, start, _) in enumerate(steps):
            before = steps[n - 1][2]
            turn = before.x * start.y - before.y * start.x
            if turn * (1 if area > 0 else -1) * (-1 if hole else 1) < -0.02:
                out.append(vertex)
    return out


def _closed(wire: cq.Wire, radius: float) -> cq.Wire:
    """Grows an outline by `radius` and shrinks it again: that rounds the inner corners and fills slots a cutter cannot
    enter."""
    grown = wire.offset2D(radius, "arc")
    if len(grown) != 1:
        raise ValueError("the outline fell apart")
    back = grown[0].offset2D(-radius, "arc")
    if len(back) != 1:
        raise ValueError("the outline fell apart")
    return back[0]


def rounded(face: cq.Face, radius: float, smallest: float = 3.0) -> cq.Face:
    """Rounds the inner corners of an outline, with a smaller radius where there is no room, but never below
    `smallest`."""
    if not _sharp_inner(face):
        return face
    if face.innerWires():
        raise ValueError("cut windows afterward")
    for r in (radius, 0.8 * radius, 0.65 * radius, smallest):
        try:
            tried = cq.Face.makeFromWires(_closed(face.outerWire(), max(r, smallest)))
        except Exception:                   # OCC raises its own error types when an offset does not work out
            continue
        if tried.isValid() and not _sharp_inner(tried) and tried.Area() >= face.Area() - 0.01:
            return tried
    corner = _sharp_inner(face)[0]
    raise ValueError(f"no room for a {smallest} mm inner corner, first at ({corner.X:.1f}, {corner.Y:.1f})")


def _flat(bodies: list[Workplane]) -> list[cq.Face]:
    """The lower faces of 1 mm high outlines. Joining and cutting faces is several times faster than doing the same with
    bodies."""
    return [f for b in bodies for f in b.faces("<Z").vals()]


def _joined(faces: list[cq.Face]) -> cq.Shape:
    return faces[0].fuse(*faces[1:]).clean() if len(faces) > 1 else faces[0]


def stretched(face: cq.Face, height: float, start: float = 0.0) -> Workplane:
    """A flat outline on z = 0 with its windows, as a body from z = start upward."""
    solid = cq.Solid.extrudeLinear(face.outerWire(), face.innerWires(), cq.Vector(0, 0, height))
    return Workplane(obj=solid.translate(cq.Vector(0, 0, start)) if start else solid)


def plate(parts: list[Workplane], thickness: float, inner: float = 5.0) -> Workplane:
    """Joins 1 mm high outlines, rounds the inner corners and stretches the result to a plate on z = 0."""
    whole = _joined(_flat(parts)).Faces()
    if len(whole) != 1:
        raise ValueError(f"the outline is in {len(whole)} pieces")
    return stretched(rounded(whole[0], inner), thickness)


def less(body: Workplane, tools: list[Workplane]) -> Workplane:
    """Takes many bodies away in one go: much faster than one after the other."""
    return Workplane(obj=body.val().cut(*[s for t in tools for s in t.solids().vals()])) if tools else body


def moved_edge(wire: cq.Wire, by: float) -> list[cq.Wire]:
    """A closed outline made larger (by > 0) or smaller, whichever way round it runs. Empty if nothing is left."""
    def area(wires: list[cq.Wire]) -> float:
        return sum(abs(cq.Face.makeFromWires(w).Area()) for w in wires)
    before = area([wire])
    for sign in (1, -1):
        try:
            out = wire.offset2D(sign * by, "arc")
        except Exception:                   # OCC raises its own error types when nothing is left
            continue
        if (area(out) > before) == (by > 0):
            return out
    return []


def _shifted(face: cq.Face, by: float) -> list[cq.Face]:
    """An outline with its islands, made larger (by > 0) or smaller. It may fall into pieces or vanish."""
    outside = [cq.Face.makeFromWires(w) for w in moved_edge(face.outerWire(), by)]
    islands = [cq.Face.makeFromWires(w) for i in face.innerWires() for w in moved_edge(i, -by)]
    if not outside:
        return []
    whole = _joined(outside)
    return (whole.cut(*islands) if islands else whole).Faces()


def open_areas(face: cq.Face, keep: list[Workplane], rim: float, corner: float, smallest: float) -> list[cq.Face]:
    """What may be milled away inside an outline on z = 0: `rim` stays at its edge and `keep` (1 mm high bodies) stays
    too.

    Every corner gets the radius `corner`, areas under `smallest` mm² are left alone."""
    stay, out = _flat(keep), []
    for area in _shifted(face, -rim):
        for piece in area.cut(*stay).Faces():
            if piece.Area() < smallest:
                continue
            # the offset sometimes fails on an outline with short edges: then smaller steps or another radius do it
            for r, steps in itertools.product((corner, 0.95 * corner, 1.05 * corner, 0.88 * corner), (1, 2, 3, 5)):
                cores = [piece]
                for _ in range(steps):
                    cores = [c for core in cores for c in _shifted(core, -r / steps)]
                found = [f for core in cores for f in _shifted(core, r) if f.Area() >= smallest]
                # an island whose offset failed is lost: the pocket would run right through what has to stay
                lost = sum(f.cut(piece).Area() for f in found)
                if lost < 0.1 and sum(f.Area() for f in found) > 0.6 * piece.Area():
                    break
            if lost > 0.1:
                raise ValueError("a pocket lost an island: change the radius or join the island to the rim")
            out += found
    return out


def box(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> Workplane:
    return (Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate((x[0], y[0], z[0])))


def ring(outside: float, inside: float, z: tuple[float, float], at: tuple[float, float] = (0.0, 0.0)) -> Workplane:
    body = Workplane("XY").workplane(offset=z[0]).center(*at).circle(outside / 2)
    return (body.circle(inside / 2) if inside else body).extrude(z[1] - z[0])
