# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Parts put together, and the checks that they really fit."""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field
from functools import lru_cache

import cadquery as cq

from .drives import Drive, _place, _turn
from .fasteners import Bought, Screw
from .part import CLEARANCE, PITCH, TAP_DRILL, Feature, Part, Vec


def pointing(at: Vec, into: Vec) -> cq.Location:
    """A location at `at` whose -z looks along `into`: a screw placed here goes in that direction."""
    up = cq.Vector(*into).normalized() * -1.0
    side = cq.Vector(1, 0, 0) if abs(up.x) < 0.9 else cq.Vector(0, 1, 0)
    return cq.Plane(origin=at, xDir=side.cross(up).normalized(), normal=up).location


@dataclass
class Item:
    name: str
    thing: Part | Drive | Bought | Screw
    loc: cq.Location
    group: str                      # items of one group move together
    step: int = 0                   # assembly step that adds it
    _shape: cq.Shape | None = field(default=None, repr=False)

    @property
    def shape(self) -> cq.Shape:
        """The solid in the assembly's frame."""
        if self._shape is None:
            whole = _built(self.thing) if isinstance(self.thing, (Screw, Drive)) else _whole(self.thing)
            self._shape = whole.moved(self.loc)
        return self._shape

    def features(self) -> list[Feature]:
        found = self.thing.features if isinstance(self.thing, Part) else (
            self.thing.features() if isinstance(self.thing, Drive) else getattr(self.thing, "holes", ()))
        return [Feature(f.kind, _place(self.loc, f.at), _turn(self.loc, f.into), f.d, f.depth, f.through, f.thread, f.fit,
                        f.counterbore, f.countersink, f.note, f.tag) for f in found]


class Assembly:
    def __init__(self, name: str) -> None:
        self.name = name
        self.items: list[Item] = []

    def add(self, name: str, thing: Part | Drive | Bought | Screw, loc: cq.Location | None = None, *, group: str = "",
            step: int = 0) -> Item:
        if any(i.name == name for i in self.items):
            raise ValueError(f"two items are called {name}")
        item = Item(name, thing, loc or cq.Location(), group, step)
        self.items.append(item)
        return item

    def __getitem__(self, name: str) -> Item:
        return next(i for i in self.items if i.name == name)

    def screws(self, holder: str, tag: str, screw: Screw, *, group: str = "", step: int = 0) -> None:
        """Puts a screw into every hole of `holder` with this tag, seated on its counterbore or surface."""
        item = self[holder]
        found = [f for f in item.features() if f.tag == tag]
        if not found:
            raise KeyError(f"{holder} has no hole tagged {tag!r}")
        for n, f in enumerate(found):
            sink = f.counterbore[1] if f.counterbore else 0.0
            seat = tuple(a + sink * i for a, i in zip(f.at, f.into))
            self.add(f"{holder}/{tag}/{n + 1}", screw, pointing(seat, f.into), group=group or item.group, step=step)

    # What to buy and what to make ------------------------------------------------------------------------------------

    def bought(self) -> Counter[str]:
        return Counter(i.thing.id if isinstance(i.thing, (Bought, Screw)) else i.thing.sku for i in self.items
                       if not isinstance(i.thing, Part))

    def made(self) -> Counter[str]:
        return Counter(i.thing.number for i in self.items if isinstance(i.thing, Part))

    # Checks -----------------------------------------------------------------------------------------------------------

    def check_screws(self, *, grip: float = 1.0, only: frozenset[str] | None = None) -> list[str]:
        """Every screw must pass through clearance holes and end in one thread, `grip` diameters deep or more.

        only: names of the screws to check. The rest was checked before, in an assembly that this one adds to.

        It compares the holes that the parts record, so a hole pattern that is mirrored, turned or left out shows up.
        A locknut only holds when the screw comes out of it by at least one thread, past the nylon ring.
        """
        problems = []
        others = [(i, i.features()) for i in self.items
                  if isinstance(i.thing, (Part, Drive)) or getattr(i.thing, "holes", ())]
        nuts = [i for i in self.items if isinstance(i.thing, Bought) and i.thing.id.startswith("DIN985")]
        for item in self.items:
            if not isinstance(item.thing, Screw) or (only is not None and item.name not in only):
                continue
            screw = item.thing
            seat, into = _place(item.loc, (0, 0, 0)), _turn(item.loc, (0, 0, -1))
            engaged, thread_owner, needed = 0.0, "", grip * screw.d
            for other, features in others:
                crossing = _overlap(item.shape, other.shape)
                for f in features:
                    start = _along(f, seat, into)
                    if start is None:
                        continue
                    if f.kind == "tap" and f.thread == screw.size:
                        length = min(start + f.depth, screw.length) - max(start, 0.0)
                        if length > 0:
                            engaged, thread_owner = engaged + length, other.name
                            ring = math.pi / 4 * (screw.d ** 2 - TAP_DRILL[screw.size] ** 2)
                            crossing -= ring * length
                if crossing > 0.02 * math.pi / 4 * screw.d ** 2 * screw.length:
                    problems.append(f"{item.name}: {screw.id} cuts {crossing:.1f} mm3 out of {other.name}")
            for other in nuts:
                offset = cq.Vector(*_place(other.loc, (0, 0, 0))) - cq.Vector(*seat)
                along = offset.dot(cq.Vector(*into))
                if (offset - cq.Vector(*into) * along).Length > 0.2:
                    continue
                reach = [(cq.Vector(*v.toTuple()) - cq.Vector(*seat)).dot(cq.Vector(*into)) for v in other.shape.Vertices()]
                near, far = min(reach), max(reach)
                if near < screw.length and far > 0:
                    engaged, thread_owner = screw.length - near, other.name
                    needed = far - near + PITCH[screw.size]
            if engaged < needed - 1e-6:
                problems.append(f"{item.name}: {screw.id} holds {engaged:.1f} mm of thread"
                                f"{' in ' + thread_owner if thread_owner else ''}, needs {needed:.1f}")
        return problems

    def check_overlaps(self, *, allow: float = 0.5, skip: tuple[tuple[str, str], ...] = (),
                       only: frozenset[str] | None = None) -> list[str]:
        """No two solids may share space. `allow` is in mm3. Screws in made parts and drives are left to check_screws.

        only: check these items against everything, and leave out the pairs without one of them.
        """
        problems = []
        boxes = [_box(i.shape) for i in self.items]
        for a in range(len(self.items)):
            for b in range(a + 1, len(self.items)):
                one, two = self.items[a], self.items[b]
                if only is not None and one.name not in only and two.name not in only:
                    continue
                pair = (one.thing, two.thing)
                if any(isinstance(t, Screw) for t in pair) and any(isinstance(t, (Part, Drive)) for t in pair):
                    continue
                if (one.name, two.name) in skip or (two.name, one.name) in skip or not _touch(boxes[a], boxes[b]):
                    continue
                volume = _overlap(one.shape, two.shape)
                if volume > allow:
                    problems.append(f"{one.name} and {two.name} share {volume:.1f} mm3")
        return problems


def _whole(thing: Part | Drive | Bought | Screw) -> cq.Shape:
    solid = thing.solid
    values = (solid() if callable(solid) else solid).vals()
    return values[0] if len(values) == 1 else cq.Compound.makeCompound(values)


@lru_cache(maxsize=2000)
def _built(thing: Drive | Screw) -> cq.Shape:
    """Screws and drives draw themselves each time they are asked. An assembly has dozens of the same screw."""
    return _whole(thing)


@lru_cache(maxsize=20000)
def _box(shape: cq.Shape) -> cq.BoundBox:
    """An exact box takes milliseconds, and the checks ask for the same ones thousands of times."""
    return shape.BoundingBox()


def _overlap(a: cq.Shape, b: cq.Shape) -> float:
    if not _touch(_box(a), _box(b)):
        return 0.0
    common = a.intersect(b)
    return common.Volume() if common.isValid() or common.Volume() > 0 else 0.0


def _touch(a: cq.BoundBox, b: cq.BoundBox) -> bool:
    return (a.xmin < b.xmax and b.xmin < a.xmax and a.ymin < b.ymax and b.ymin < a.ymax and a.zmin < b.zmax
            and b.zmin < a.zmax)


def _along(f: Feature, seat: Vec, into: Vec) -> float | None:
    """Where a coaxial hole starts, measured along the screw from its seat. None if it is not coaxial."""
    if sum(a * b for a, b in zip(f.into, into)) < 0.9999:
        if not f.through or sum(a * b for a, b in zip(f.into, into)) > -0.9999:
            return None
    offset = [p - s for p, s in zip(f.at, seat)]
    along = sum(o * i for o, i in zip(offset, into))
    off = math.sqrt(max(0.0, sum(o * o for o in offset) - along * along))
    limit = (CLEARANCE.get(f.thread, 0.0) - f.d) / 2 if f.thread else 0.2
    if off > max(0.15, limit):
        return None
    forward = sum(a * b for a, b in zip(f.into, into)) > 0
    return along if forward else along - f.depth
