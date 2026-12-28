# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The two MyActuator drives, reduced to what our parts touch.

These are our own simplified outlines. Every number was measured in the maker's STEP files and agrees with the maker's
drawings; `check_against_maker.py` repeats the comparison. The maker's files are not in this repository because the
maker has not allowed copies: `fetch_maker_files.py` downloads them.

Frame of a drive: the origin is on the axis, at the housing's mounting face. +z leaves the output hub. Angles run
anticlockwise as seen from the output side. Place a drive and the holes that hold it with the same Location, and the
two can never be mirrored against each other.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cadquery as cq

from .part import TAP_DRILL, Feature, Part

# Fit of the 3 mm dowels (m6) between a drive and the plate on it: they go in by hand, because nobody may hammer on a
# drive. Threadlocker takes the play that is left.
BY_HAND = "+0.03/+0.01"


@dataclass(frozen=True)
class Ring:
    """Equal holes on a circle."""

    circle: float                   # bolt circle diameter
    angles: tuple[float, ...]       # degrees
    size: str                       # thread, or "" for a plain hole
    d: float                        # diameter
    depth: float                    # of the thread or the hole
    lead: float = 0.0               # plain hole above the thread, so the thread starts this deep
    lead_d: float = 0.0
    post: bool = False              # a pin that stands out of the drive, instead of a hole

    def points(self) -> list[tuple[float, float]]:
        r = self.circle / 2
        return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in self.angles]


def spread(first: float, step: float) -> tuple[float, ...]:
    return tuple(first + step * i for i in range(round(360 / step)))


@dataclass(frozen=True)
class Drive:
    name: str
    sku: str
    body_d: float
    back: float                     # from the mounting face to the driver end
    hub_d: float
    hub_h: float                    # how far the hub stands out of the mounting face
    recess: tuple[float, float, float]      # recess in the hub face: inner d, outer d, depth
    bore: float                     # hole right through, 0 if none
    housing_screws: Ring
    housing_pins: Ring
    hub_screws: Ring
    hub_pins: Ring | None
    rear_screws: Ring | None
    connector_angles: tuple[float, float]
    connector_z: tuple[float, float]
    mass: float

    def solid(self) -> cq.Workplane:
        body = cq.Workplane("XY").circle(self.body_d / 2).extrude(-self.back)
        body = body.union(cq.Workplane("XY").circle(self.hub_d / 2).extrude(self.hub_h))
        inner, outer, depth = self.recess
        cut = cq.Workplane("XY").workplane(offset=self.hub_h).circle(outer / 2)
        body = body.cut((cut.circle(inner / 2) if inner else cut).extrude(-depth))
        if self.bore:
            body = body.cut(cq.Workplane("XY").workplane(offset=self.hub_h).circle(self.bore / 2)
                            .extrude(-(self.back + self.hub_h)))
        for ring, face in ((self.housing_screws, 0.0), (self.housing_pins, 0.0), (self.hub_screws, self.hub_h),
                           (self.hub_pins, self.hub_h)):
            if ring is None:
                continue
            pins = cq.Workplane("XY").workplane(offset=face).pushPoints(ring.points())
            if ring.post:
                body = body.union(pins.circle(ring.d / 2).extrude(ring.depth))
            else:
                body = body.cut(pins.circle(TAP_DRILL.get(ring.size, ring.d) / 2).extrude(-(ring.lead + ring.depth)))
                if ring.lead:
                    body = body.cut(cq.Workplane("XY").workplane(offset=face).pushPoints(ring.points())
                                    .circle(ring.lead_d / 2).extrude(-ring.lead))
        if self.rear_screws:
            ring = self.rear_screws
            rear = cq.Workplane("XY").workplane(offset=-self.back).pushPoints(ring.points())
            body = body.cut(rear.circle(TAP_DRILL[ring.size] / 2).extrude(ring.lead + ring.depth))
            body = body.cut(cq.Workplane("XY").workplane(offset=-self.back).pushPoints(ring.points())
                            .circle(ring.lead_d / 2).extrude(ring.lead))
        return body

    def features(self) -> list[Feature]:
        """The threads and pin holes, for the check that every screw meets a thread."""
        out = []
        for ring, face, into, tag in ((self.housing_screws, 0.0, -1, "housing"), (self.hub_screws, self.hub_h, -1, "output"),
                                      (self.rear_screws, -self.back, 1, "rear"), (self.housing_pins, 0.0, -1, "pin"),
                                      (self.hub_pins, self.hub_h, -1, "output_pin")):
            if ring is None or ring.post:
                continue
            for x, y in ring.points():
                kind = "tap" if ring.size else "hole"
                out.append(Feature(kind, (x, y, face + into * ring.lead), (0.0, 0.0, float(into)), ring.d, ring.depth,
                                   thread=ring.size, tag=tag))
        return out

    def plug_space(self, length: float = 32.0, width: float = 24.0) -> cq.Workplane:
        """Room for the two plugs and the start of their cables. Position read from the maker's model, not measured."""
        low, high = self.connector_z
        out = cq.Workplane("XY")
        for angle in self.connector_angles:
            box = (cq.Workplane("XY").box(length, width, high - low, centered=(False, True, False))
                   .translate((self.body_d / 2 - 2.0, 0, low)).rotate((0, 0, 0), (0, 0, 1), angle))
            out = out.add(box)
        return out.combine()


X4 = Drive(
    name="X4", sku="RMD-X4-P36-36-E-L", body_d=55.0, back=58.0, hub_d=35.0, hub_h=3.0, recess=(0.0, 18.0, 1.7), bore=0.0,
    housing_screws=Ring(48.0, spread(10, 60), "M3", 3.0, 6.0),
    housing_pins=Ring(48.0, (115.0, 295.0), "", 3.0, 4.0),
    hub_screws=Ring(26.0, spread(16, 60), "M3", 3.0, 6.0),
    hub_pins=Ring(26.0, (46.0, 166.0, 286.0), "", 3.0, 3.0),
    rear_screws=Ring(48.0, (25.0, 115.0, 205.0, 295.0), "M2.5", 2.5, 5.0, lead=11.0, lead_d=2.7),
    connector_angles=(70.0, 250.0), connector_z=(-56.0, -45.0), mass=0.36,
)
X6 = Drive(
    name="X6", sku="RMD-X6-P20-60-E", body_d=80.0, back=64.5, hub_d=53.0, hub_h=3.0, recess=(18.0, 32.0, 3.2), bore=8.6,
    housing_screws=Ring(72.5, (22.5, 45.0, 67.5, 112.5, 135.0, 202.5, 225.0, 247.5, 292.5, 315.0), "M3", 3.0, 6.0,
                        lead=3.0, lead_d=3.4),
    housing_pins=Ring(72.5, (157.5, 337.5), "", 5.0, 2.0, post=True),
    hub_screws=Ring(44.0, spread(29.62, 30), "M4", 4.0, 5.0),
    hub_pins=None, rear_screws=None,
    connector_angles=(132.0, 312.0), connector_z=(-56.0, -45.5), mass=0.82,
)
DRIVES = {"X4": X4, "X6": X6}


def _place(loc: cq.Location, point: tuple[float, float, float]) -> tuple[float, float, float]:
    return cq.Vector(*point).transform(cq.Matrix(loc.wrapped.Transformation())).toTuple()


def _turn(loc: cq.Location, direction: tuple[float, float, float]) -> tuple[float, float, float]:
    start = cq.Vector(*_place(loc, (0, 0, 0)))
    return (cq.Vector(*_place(loc, direction)) - start).normalized().toTuple()


def cut_housing_mount(part: Part, drive: Drive, loc: cq.Location, thickness: float, *, head: str = "socket",
                      head_depth: float = 0.0, hub_gap: float = 0.75) -> None:
    """Holes in a plate that carries the drive's housing.

    `loc` puts the drive's frame into the part's frame. The plate covers z 0 to `thickness` in the drive's frame and the
    screws come from the output side. Two pins set the position: on the X4 they are loose 3 mm dowels, on the X6 they
    are part of the drive.
    """
    into = _turn(loc, (0, 0, -1))
    part.hole(_place(loc, (0, 0, thickness)), into, drive.hub_d + 2 * hub_gap, thickness, through=True,
              note=f"{drive.name} hub passes", tag=f"{drive.name}:hub")
    for x, y in drive.housing_screws.points():
        part.clearance(_place(loc, (x, y, thickness)), into, drive.housing_screws.size, thickness, head=head,
                       head_depth=head_depth, note=f"{drive.name} housing", tag=f"{drive.name}:housing")
    pins = drive.housing_pins
    for x, y in pins.points():
        if pins.post:
            part.hole(_place(loc, (x, y, 0)), _turn(loc, (0, 0, 1)), pins.d, min(pins.depth + 1.0, thickness - 0.5),
                      fit="H8", note=f"{drive.name} locating pin", tag=f"{drive.name}:pin")
        else:
            part.hole(_place(loc, (x, y, thickness)), into, pins.d, thickness, through=True, fit=BY_HAND,
                      note=f"{drive.name} dowel", tag=f"{drive.name}:pin")


def cut_hub_mount(part: Part, drive: Drive, loc: cq.Location, near: float, far: float, *, head: str = "socket",
                  head_depth: float = 0.0) -> None:
    """Holes in a part driven by the hub. It covers z `near` to `far` in the drive's frame; screws come from `far`."""
    into = _turn(loc, (0, 0, -1))
    depth = far - near
    for x, y in drive.hub_screws.points():
        part.clearance(_place(loc, (x, y, far)), into, drive.hub_screws.size, depth, head=head, head_depth=head_depth,
                       note=f"{drive.name} output", tag=f"{drive.name}:output")
    if drive.hub_pins:
        for x, y in drive.hub_pins.points():
            part.hole(_place(loc, (x, y, far)), into, drive.hub_pins.d, depth, through=True, fit=BY_HAND,
                      note=f"{drive.name} output dowel", tag=f"{drive.name}:output_pin")
