# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Small helpers for drawing the head: boxes by their limits, cylinders along an axis, hulls, seats for nuts and bearings.

All lengths are millimeters. Most parts are drawn where they sit in the head: x forward, y to the robot's left, z up.
"""

from __future__ import annotations

import math
from typing import NamedTuple

import cadquery as cq

from cad.common import part as common
from cad.common.part import CLEARANCE, Feature, Vec

from .bought import HEX_NUT

WAY = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}


class Part(common.Part):
    """A part that cuts all its holes at once, as soon as somebody asks for its solid. One by one takes ten times as long."""

    _body: cq.Workplane | None = None

    @property
    def solid(self) -> cq.Workplane:
        if self._tools:
            tools, self._tools = self._tools, []
            self._body = cq.Workplane(obj=self._body.val().cut(*tools))
        return self._body

    @solid.setter
    def solid(self, body: cq.Workplane) -> None:
        self._body, self._tools = body, []

    def _cut(self, at: Vec, into: Vec, d: float, start: float, end: float) -> None:
        origin = tuple(a + start * i for a, i in zip(at, into))
        self._tools.append(cq.Solid.makeCylinder(d / 2, end - start, cq.Vector(*origin), cq.Vector(*into)))

    def take(self, *solids: cq.Workplane) -> None:
        """Cuts these solids away."""
        for solid in solids:
            self._tools.extend(solid.val().Solids())


def box(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float], r: float = 0.0,
        along: str = "z") -> cq.Workplane:
    """A box from its limits. r rounds the four edges that run along `along`."""
    (x0, x1), (y0, y1), (z0, z1) = sorted(x), sorted(y), sorted(z)
    solid = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    return solid.edges(f"|{along.upper()}").fillet(r) if r else solid


def cyl(axis: str | Vec, d: float, start: Vec, length: float) -> cq.Workplane:
    """A cylinder that begins at `start` and runs `length` along the axis. A negative length runs the other way."""
    way = cq.Vector(*(WAY[axis] if isinstance(axis, str) else axis)).normalized() * (1 if length > 0 else -1)
    return cq.Workplane(obj=cq.Solid.makeCylinder(d / 2, abs(length), cq.Vector(*start), way))


def cone(axis: str | Vec, d0: float, d1: float, start: Vec, length: float) -> cq.Workplane:
    way = cq.Vector(*(WAY[axis] if isinstance(axis, str) else axis)).normalized() * (1 if length > 0 else -1)
    return cq.Workplane(obj=cq.Solid.makeCone(d0 / 2, d1 / 2, abs(length), cq.Vector(*start), way))


def ball(d: float, at: Vec) -> cq.Workplane:
    return cq.Workplane("XY").sphere(d / 2).translate(at)


def union(*solids: cq.Workplane) -> cq.Workplane:
    """All of them in one piece, in one go."""
    first, *rest = [part for solid in solids for part in solid.vals()]
    return cq.Workplane(obj=first.fuse(*rest).clean()) if rest else cq.Workplane(obj=first)


def largest(part: Part, crumbs: float = 5.0) -> Part:
    """Cuts can leave splinters. This drops them, and complains when a piece is too big to be one."""
    pieces = sorted(part.solid.val().Solids(), key=lambda s: -s.Volume())
    if len(pieces) > 1 and pieces[1].Volume() > crumbs:
        raise ValueError(f"{part.number} falls into pieces: {[round(p.Volume()) for p in pieces]} mm3")
    part.solid = cq.Workplane(obj=pieces[0])
    return part


def plane(axis: str, at: float) -> cq.Workplane:
    """Drawing plane across an axis. For x the paper is (y, z), for y it is (x, z), for z it is (x, y)."""
    where = {"x": cq.Plane((at, 0, 0), (0, 1, 0), (1, 0, 0)), "y": cq.Plane((0, at, 0), (1, 0, 0), (0, -1, 0)),
             "z": cq.Plane((0, 0, at), (1, 0, 0), (0, 0, 1))}[axis]
    return cq.Workplane(where)


def slab(axis: str, points: list[tuple[float, float]], a: float, b: float, r: float = 0.0) -> cq.Workplane:
    """A flat piece with this outline between two heights along an axis. r rounds its corners."""
    a, b = sorted((a, b))
    solid = plane(axis, a if axis != "y" else b).polyline(points).close().extrude(b - a)
    return solid.edges(f"|{axis.upper()}").fillet(r) if r else solid


def _hull_points(circles: list[tuple[float, float, float]]) -> list:
    """Edges of the outline around circles (x, y, radius): lines and arcs, counterclockwise."""
    n = 720
    best = []
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        best.append(max(range(len(circles)), key=lambda i: circles[i][0] * c + circles[i][1] * s + circles[i][2]))
    order = [best[0]]
    for i in best:
        if i != order[-1]:
            order.append(i)
    if len(order) > 1 and order[0] == order[-1]:
        order.pop()
    return order


def hull(axis: str, circles: list[tuple[float, float, float]], a: float, b: float) -> cq.Workplane:
    """The flat piece that a rubber band around these circles (x, y, radius) would enclose."""
    order = _hull_points(circles)
    a, b = sorted((a, b))
    paper = plane(axis, a if axis != "y" else b)
    if len(order) == 1:
        x, y, r = circles[order[0]]
        return paper.center(x, y).circle(r).extrude(b - a)
    lines = []
    for i, j in zip(order, order[1:] + order[:1]):
        (x0, y0, r0), (x1, y1, r1) = circles[i], circles[j]
        d = math.hypot(x1 - x0, y1 - y0)
        turn = math.atan2(y1 - y0, x1 - x0) - math.pi / 2 + math.asin((r1 - r0) / d) * -1
        # the outside normal of the common tangent, for a band that runs counterclockwise
        nx, ny = math.cos(turn), math.sin(turn)
        lines.append((((x0 + r0 * nx), (y0 + r0 * ny)), ((x1 + r1 * nx), (y1 + r1 * ny)), j))
    pen = paper.moveTo(*lines[0][0])
    for k, (p, q, j) in enumerate(lines):
        pen = pen.lineTo(*q)
        nxt = lines[(k + 1) % len(lines)][0]
        cx, cy, r = circles[j]
        if r > 1e-6 and math.dist(q, nxt) > 1e-6:
            a0, a1 = math.atan2(q[1] - cy, q[0] - cx), math.atan2(nxt[1] - cy, nxt[0] - cx)
            while a1 < a0:
                a1 += 2 * math.pi
            mid = (a0 + a1) / 2
            pen = pen.threePointArc((cx + r * math.cos(mid), cy + r * math.sin(mid)), nxt)
    return pen.close().extrude(b - a)


def _across(into: Vec) -> tuple[cq.Vector, cq.Vector]:
    way = cq.Vector(*into).normalized()
    side = cq.Vector(0, 0, 1) if abs(way.z) < 0.9 else cq.Vector(1, 0, 0)
    side = (side - way * side.dot(way)).normalized()
    return side, way.cross(side)


class Seat(NamedTuple):
    """Where a nut lies: the face it is pulled against, the way from there into the nut, and where one of its corners points."""
    at: Vec
    into: Vec
    corner: Vec
    size: str
    tag: str

    @property
    def loc(self) -> cq.Location:
        return cq.Plane(origin=self.at, xDir=self.corner, normal=self.into).location


def nut_seat(part: Part, at: Vec, into: Vec, size: str, *, slot: Vec | None = None, reach: float = 0.0, corner: Vec | None = None,
             tag: str = "") -> None:
    """A pocket for a hexagon nut. `at` is the middle of the face that the nut is pulled against and `into` the way from
    there into the nut. With `slot` the nut slides in from that side, `reach` long; else from the end of `into`.

    The pocket is 0.3 wider than the nut: tight enough that the nut cannot turn, wide enough for a print."""
    across, high = HEX_NUT[size]
    wide, high = across + 0.3, high + 0.3
    way = cq.Vector(*into).normalized()
    side = cq.Vector(*slot).normalized() if slot else cq.Vector(*corner).normalized() if corner else _across(into)[0]
    seat = Seat(tuple(map(float, at)), way.toTuple(), side.toTuple(), size, tag)
    frame = cq.Plane(origin=at, xDir=side.toTuple(), normal=way.toTuple())
    deep = high if slot else max(high, reach)
    tool = cq.Workplane(frame).polygon(6, wide / math.cos(math.pi / 6)).extrude(deep)
    if slot:
        tool = tool.union(cq.Workplane(frame).center(reach / 2, 0).rect(reach, wide).extrude(deep))
    part.take(tool)
    part.__dict__.setdefault("nuts", []).append(seat)


def screw_hole(part: Part, at: Vec, into: Vec | str, size: str, depth: float, *, sink: float = 0.0, tag: str = "",
               note: str = "") -> Feature:
    """A hole that a screw passes through. sink: how deep its head disappears, straight down."""
    return part.clearance(at, into, size, depth, head="socket" if sink else "", head_depth=sink, tag=tag, note=note)


def ribs(part: Part, axis: str, d: float, start: Vec, length: float, count: int = 6, high: float = 0.25) -> None:
    """Small ridges along a round seat. They give way when a bearing is pressed in, so a print need not be exact."""
    way = cq.Vector(*WAY[axis])
    side, other = _across(way.toTuple())
    tools = []
    for k in range(count):
        a = 2 * math.pi * (k + 0.5) / count
        foot = cq.Vector(*start) + (side * math.cos(a) + other * math.sin(a)) * (d / 2 + 0.9 - high)
        tools.append(cyl(axis, 1.8, foot.toTuple(), length))
    part.solid = part.solid.union(union(*tools))


def mirrored(part: Part, number: str, name: str, *, quantity: int = 1, notes: tuple[str, ...] | None = None) -> Part:
    """The same part for the other side of the head: mirrored at y = 0, holes and all."""
    def flip(v: Vec) -> Vec:
        return (v[0], -v[1], v[2])
    out = Part(number, name, part.solid.mirror("XZ"), material=part.material, process=part.process, quantity=quantity,
               finish=part.finish, stock=part.stock, notes=part.notes if notes is None else notes)
    out.features = [Feature(f.kind, flip(f.at), flip(f.into), f.d, f.depth, f.through, f.thread, f.fit, f.counterbore,
                            f.countersink, f.note, f.tag) for f in part.features]
    out.nuts = [Seat(flip(n.at), flip(n.into), flip(n.corner), n.size, n.tag) for n in getattr(part, "nuts", ())]
    return out


def clearance_d(size: str) -> float:
    return CLEARANCE[size]


def arc_slot(axis: str, middle: tuple[float, float], r: float, wide: float, start: float, end: float, a: float,
             b: float) -> cq.Workplane:
    """A slot along an arc, as a solid to cut with. Angles in degrees, counterclockwise on the paper of `plane(axis)`."""
    start, end = sorted((start, end))
    a, b = sorted((a, b))

    def at(radius: float, degrees: float) -> tuple[float, float]:
        return (middle[0] + radius * math.cos(math.radians(degrees)), middle[1] + radius * math.sin(math.radians(degrees)))
    half, mid, more = wide / 2, (start + end) / 2, math.degrees(wide / 2 / r)
    return (plane(axis, a if axis != "y" else b).moveTo(*at(r + half, start))
            .threePointArc(at(r + half, mid), at(r + half, end)).threePointArc(at(r, end + more), at(r - half, end))
            .threePointArc(at(r - half, mid), at(r - half, start)).threePointArc(at(r, start - more), at(r + half, start))
            .close().extrude(b - a))
