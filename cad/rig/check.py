# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks that the rig goes together from metric and from inch sheet, moves freely, can be cut, and is strong enough.

    python -m cad.rig.check             about a minute; prints what is wrong, or "motor rig: all checks passed"
"""

from __future__ import annotations

import math
import multiprocessing
import sys
from dataclasses import replace
from functools import lru_cache

import cadquery as cq

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item, _box, _overlap, _place, _touch, _turn
from cad.common.fasteners import NUT, SOCKET, Screw
from cad.common.part import PITCH, Part

from . import bought as b
from . import calc, prices
from . import model as m
from .bought import INCH, METRIC, MIXED, Stock

AIR = 1.0                               # mm between anything that turns and anything that stands
ROOM = 20.0                             # mm between the turning disc and the board, with the lowest load cell
REACH = 80.0                            # mm from the stop button's box to the guard sheet
IN_SLOT = 5.0                           # mm of the guard sheet that stay in each slot, however it is pushed
KEY_ROOM = 60.0                         # mm in line with a screw, in front of its head, for a hex key or a bit
# Chapter 4 has these tightened on the table, before their part gets to its place. There is no room later.
ON_THE_TABLE = frozenset({"center bolt/nut", "lower screw", "lock nut top", "lock nut low"})


# --- one setup --------------------------------------------------------------------------------------------------------

def threads(a: Assembly) -> list[str]:
    """Set screws and rod ends hold at both ends.

    The shared screw check sees only the sum, or does not see them at all."""
    out = []
    taps = [(i.name, f) for i in a.items if getattr(i.thing, "holes", ()) for f in i.features() if f.kind == "tap"]

    def held(start, along, length: float, d: float) -> list[tuple[str, float]]:
        """How deep a thread that starts at `start` and runs `length` along `along` sits in each tapped hole it meets.
        """
        found = []
        for name, f in taps:
            if abs(sum(p * q for p, q in zip(f.into, along))) < 0.999 or abs(f.d - d) > 0.01:
                continue
            offset = [p - s for p, s in zip(f.at, start)]
            at = sum(o * v for o, v in zip(offset, along))
            if math.sqrt(max(0.0, sum(o * o for o in offset) - at * at)) > 0.15:
                continue
            way = 1 if sum(p * q for p, q in zip(f.into, along)) > 0 else -1
            low, high = sorted((at, at + way * f.depth))
            deep = min(high, length) - max(low, 0.0)
            if deep > 0:
                found.append((name, deep))
        return found

    for item in a.items:
        if isinstance(item.thing, fr.SetScrew):
            d = float(item.thing.size[1:])
            ends = held(_place(item.loc, (0, 0, 0)), _turn(item.loc, (0, 0, -1)), item.thing.length, d)
            if len(ends) != 2 or min(deep for _, deep in ends) < d:
                has = [(n, round(v, 1)) for n, v in ends]
                out.append(f"{item.name}: set screw needs {d:g} mm of thread in two parts, has {has}")
        elif getattr(item.thing, "id", "").startswith("ROD-END"):
            size = fr.ROD_END["M8"]
            tip = _place(item.loc, (0, 0, -size["length"]))
            ends = held(tip, _turn(item.loc, (0, 0, 1)), size["thread"], 8.0)
            if not ends or ends[0][1] < 8.0:
                has = [round(v, 1) for _, v in ends]
                out.append(f"{item.name}: the rod end needs 8 mm of thread in the load cell, has {has}")
    return out


@lru_cache
def profile(shape: cq.Shape, high: float, step: float = 0.5) -> list[tuple[float, float, float]]:
    """The room that a part takes when it turns once about the drive's axis, as cylinders: (radius, from y, to y)."""
    points, triangles = shape.tessellate(0.2, 0.5)
    radius = [math.hypot(p.x, p.z - high) for p in points]
    low = min(p.y for p in points)
    slices: dict[int, float] = {}
    for triangle in triangles:          # no point of a triangle is farther from the axis than its farthest corner
        y0, y1 = min(points[n].y for n in triangle) - low, max(points[n].y for n in triangle) - low
        far = max(radius[n] for n in triangle)
        for k in range(math.floor((y0 + 1e-3) / step), math.ceil((y1 - 1e-3) / step)):
            slices[k] = max(slices.get(k, 0.0), far)
    out: list[tuple[float, float, float]] = []
    for k in sorted(slices):
        y = low + k * step
        if out and abs(out[-1][0] - slices[k]) < 0.05 and abs(out[-1][2] - y) < 1e-6:
            out[-1] = (max(out[-1][0], slices[k]), out[-1][1], y + step)
        else:
            out.append((slices[k], y, y + step))
    return out


def turning_room(a: Assembly, s: Stock, only: frozenset[str]) -> list[str]:
    """What turns must clear what stands still by AIR."""
    out = []
    fixed = [(i, _box(i.shape)) for i in a.items if i.group in ("frame", "guard", "drive", "load line")
             and i.name != "drive"]
    for item in a.items:
        # screws and pins that are sunk into the face plate, which is checked itself
        if item.group != "turns" or "/output " in item.name or "/pin" in item.name:
            continue
        for radius, low, high in profile(item.shape, m.axis(s)):
            room = cq.Solid.makeCylinder(radius + AIR, high - low + 2 * AIR, cq.Vector(0, low - AIR, m.axis(s)),
                                         cq.Vector(0, 1, 0))
            box = _box(room)
            for other, its in fixed:
                if (item.name in only or other.name in only) and _touch(box, its) and _overlap(room, other.shape) > 0.5:
                    out.append(f"{item.name} turns closer than {AIR:g} mm to {other.name}")
    return sorted(set(out))


def tools(item: Item) -> list[cq.Shape]:
    """The room that a key needs in front of a screw, or a flat wrench on a nut in twelve directions. Else nothing."""
    if isinstance(item.thing, Screw) and not isinstance(item.thing, fr.SetScrew):
        _, head, across = SOCKET[item.thing.size]
        start, out = _place(item.loc, (0, 0, head)), _turn(item.loc, (0, 0, 1))
        return [cq.Solid.makeCylinder(0.58 * across + 0.5, KEY_ROOM, cq.Vector(*start), cq.Vector(*out))]
    kind, _, rest = getattr(item.thing, "id", "").partition("-")
    if kind not in ("DIN985", "ISO4035"):
        return []
    across = NUT[rest.split("-")[0]][0]
    flat = cq.Workplane("XY").workplane(offset=0.3).circle(1.1 * across).extrude(0.4 * across)
    flat = flat.union(cq.Workplane("XY").workplane(offset=0.3).rect(8 * across, across, centered=(False, True))
                      .extrude(0.4 * across))
    flat = flat.cut(cq.Workplane("XY").circle(0.6 * across).extrude(across)).val()
    return [flat.moved(item.loc * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), angle)) for angle in range(0, 360, 30)]


def reach(a: Assembly, new: frozenset[str]) -> list[str]:
    """Every screw and every nut can be turned at its step of the guide, with what stands there by then."""
    out = []
    real = [i for i in a.items if not getattr(i.thing, "id", "").startswith("reference")]
    for item in real:
        if item.name not in new or item.name in ON_THE_TABLE:
            continue
        there = [(i, _box(i.shape)) for i in real if i is not item and i.step <= item.step
                 and (i.group != "guard" or item.group == "guard")]     # the sheet is lifted out for every change
        blocked: set[str] = set()
        for tool in tools(item):
            box = _box(tool)
            hits = {i.name for i, its in there if _touch(box, its) and _overlap(tool, i.shape) > 0.5}
            if not hits:
                break
            blocked |= hits
        else:
            if blocked:
                out.append(f"{item.name}: no room for a key or a wrench, {', '.join(sorted(blocked)[:3])} in the way")
    return out


def plugs(a: Assembly) -> list[str]:
    """Both plugs of the drive and the start of their cables have room."""
    drive = a["drive"]
    room = drive.thing.plug_space().val().moved(drive.loc)
    return [f"no room for a plug: {i.name} is in the way" for i in a.items
            if i.name != "drive" and _overlap(room, i.shape) > 0.5]


def cell_room(a: Assembly) -> list[str]:
    """The largest load cell has room where the model has one of the usual size, with AIR all round. Not at its two
    ends: the lock nuts sit there."""
    wide, thick = (size + 2 * AIR for size in b.CELL_MOST)
    room = cq.Workplane("XY").box(wide, thick, METRIC.cell - 0.2).val().moved(a["load cell"].loc)
    box = _box(room)
    return [f"no room for a wide or thick load cell: {i.name} is in the way" for i in a.items
            if not i.name.startswith(("load cell", "rod end")) and _touch(box, _box(i.shape))
            and _overlap(room, i.shape) > 0.5]


class AsBefore:
    """Pairs of things that stand to each other as in a rig that has been checked already: they need no second look.

    A thing counts as the same if it has the same name, type and size and is not turned. Then two things that have both
    moved by the same distance, or not at all, still fit or clash as before."""

    def __init__(self, a: Assembly, before: Assembly | None) -> None:
        old = {i.name: i for i in before.items} if before else {}
        self.moved = {i.name: self._way(old[i.name], i) for i in a.items if i.name in old}
        self.items = [(i.name, _box(i.shape)) for i in a.items]

    @staticmethod
    def _way(old: Item, new: Item) -> tuple[float, ...] | None:
        """How far it has moved, or None if it is not the same thing."""
        def kind(item: Item) -> tuple:
            box = _box(item.shape)
            return (getattr(item.thing, "number", None) or item.thing.id if not hasattr(item.thing, "sku")
                    else item.thing.sku, *(round(v, 4) for v in (box.xlen, box.ylen, box.zlen)))
        (here, turn), (there, turned) = old.loc.toTuple(), new.loc.toTuple()
        if kind(old) != kind(new) or any(abs(p - q) > 1e-6 for p, q in zip(turn, turned)):
            return None
        return tuple(round(q - p, 4) + 0.0 for p, q in zip(here, there))

    def __contains__(self, pair: tuple[str, str]) -> bool:
        one, two = (self.moved.get(name) for name in pair)
        return one is not None and one == two

    def screws(self, new: frozenset[str]) -> frozenset[str]:
        """Those of `new` that touch anything which stood elsewhere before."""
        boxes = dict(self.items)
        return frozenset(name for name in new if any(
            (name, other) not in self and _touch(boxes[name], box) for other, box in self.items if other != name))


def one(a: Assembly, s: Stock, new: frozenset[str], before: Assembly | None = None) -> list[str]:
    """before: a rig that has passed. Only what is different from it is checked."""
    known = AsBefore(a, before)
    return (a.check_screws(only=known.screws(new)) + a.check_overlaps(only=new, skip=known) + turning_room(a, s, new)
            + threads(a))


def setups(drive: str, s: Stock) -> list[str]:
    """Problems of all setups with this drive and this sheet.

    Each setup adds to the free one, and only what it adds is checked against everything."""
    problems: list[str] = []
    seen: set[str] = set()
    if drive != "X4":                   # frame and guard are the same for both: the X4's run checks them
        seen = {i.name for i in m.setup("free", drive, s).items if i.group in ("frame", "guard", "reference")}
    for letter in m.SETUPS:
        a = m.setup(letter, drive, s)
        new = frozenset(i.name for i in a.items) - seen
        before = None if s is METRIC else m.setup(letter, drive, METRIC)
        found = one(a, s, new, before) + (plugs(a) if letter == "free" else [])
        if s is METRIC:
            found += reach(a, new) + (cell_room(a) if letter in "AC" else [])
        problems += [f"setup {letter}, {drive}, {s.name} sheet: {text}" for text in found]
        if letter == "free":
            seen |= new
    return problems


def other_choices() -> list[str]:
    """The lowest and the highest load cell fit as well, because the insulators slide along the posts. And 6 mm plates
    may go with spacers from 3/16 in."""
    out = []
    for drive in m.DRIVES:              # all distances lie between those of METRIC and INCH, but these go deepest
        a = Assembly(f"{drive}, {MIXED.name}")
        m.add_drive(a, drive, MIXED)
        hub = frozenset(i.name for i in a.items if "/output " in i.name)
        out += [f"{drive}, {MIXED.name}: {text}" for text in a.check_screws(only=hub)]
    for cell in b.CELLS:
        s = replace(METRIC, cell=cell)
        a, before = m.setup("A", "X6", s), m.setup("A", "X6", METRIC)
        new = frozenset(i.name for i in a.items)
        out += [f"load cell {cell:g} mm high: {text}" for text in one(a, s, new, before) + plugs(a)]
        nut = m.axis(s) + m.RIM + 11.0                          # upper end of a slot nut
        if nut > m.POST:
            out.append(f"load cell {cell:g} mm high: the upper slot nut ends {nut - m.POST:.1f} mm above the post")
        if (below := m.axis(s) - m.DISC_D / 2 + 40) < ROOM:
            out.append(f"load cell {cell:g} mm high: the disc turns only {below:.0f} mm above the board")
    return out


# --- the rig as a whole -----------------------------------------------------------------------------------------------

def laser(part: Part, thick: float) -> list[str]:
    """What cutting services ask for: no hole, and no metal between two edges, narrower than half the thickness."""
    face = part.solid.faces("<Z").val()
    wires, out = [face.outerWire(), *face.innerWires()], []
    for n, one_wire in enumerate(wires):
        box = one_wire.BoundingBox()
        if min(box.xlen, box.ylen) < thick / 2:
            out.append(f"{part.number}: a hole of {min(box.xlen, box.ylen):.1f} mm in {thick:g} mm")
        for other in wires[n + 1:]:
            if (gap := one_wire.distance(other)) < thick / 2:
                out.append(f"{part.number}: only {gap:.2f} mm of metal between two edges, in {thick:g} mm")
    return out


def numbers() -> list[str]:
    """Limits from the specification, held against the calculations."""
    out = [f"{r.what} ({r.drive}): factor {r.factor:.2f}, needed {r.needed:g}; at its peak {r.peak_factor:.2f}, "
           f"needed {r.at_peak:g}" for r in calc.strength() if not r.ok]
    for s in (METRIC, INCH):
        for name in m.ARM:
            area = calc.plate_area(name, s)
            if not 500 <= area <= 580:
                out.append(f"drive plate {name} has {area:.0f} cm2 of surface: wanted is about 540, as on the leg")
        for part in (m.drive_plate("X4", s), m.drive_plate("X6", s), m.spacer("X4", s), m.spacer("X6", s),
                     m.face_plate(s), m.ring(s), m.arm(s), m.disc(s)):
            out += laser(part, s.spacer if part.name.startswith("Spacer") else s.plate)
        z, low = m.levels(s), b.LARGE_WASHER["M8"][2]
        pile = z.top - z.face + 3 * low + b.THRUST[2] + b.SPRING_L + NUT["M8"][1]
        if m.BOLT_L < pile + PITCH["M8"]:
            out.append(f"{s.name} sheet: the brake's nut does not get onto the bolt before the spring is pressed")
        tip = m.HOUSING_Y - z.face - m.BOLT_L
        if tip < m.GUARD_Y + s.guard[1] / 2 + 10:
            out.append(f"{s.name} sheet: the center bolt ends too close to the guard sheet")
        if b.HEX_HEAD["M8"][1] + 1 > 2 * s.spacer:
            out.append(f"{s.name} sheet: the head of the center bolt does not fit into the spacers")
    first, last = fr.SLOT_NUT_THREAD
    for thick in b.BRACKETS:
        end = 16.0 - thick              # M8 × 16, measured from the surface of the profile
        if end > fr.SLOT_FLOOR or min(end, last) - first < 6.0:
            out.append(f"a bracket {thick:g} mm thick: its M8 × 16 ends {end:g} mm deep in the slot")
    most = b.SPRING_MOST * b.SPRING_RATE
    for name in calc.BRAKE:
        need = calc.brake(name)["high"]
        if need > most or need > calc.THRUST_N / 2:
            out.append(f"the brake may need {need:.0f} N for the {name}: too much for its spring or its bearing")
    swing = max(r for r, _, _ in profile(m.setup("A", "X6")["arm"].shape, m.axis()))
    if swing + 5 > m.GUARD_X - 20:
        out.append(f"an arm that breaks loose (radius {swing:.0f}) would hit the guard posts")
    if m.GUARD_Y - m.STOP[1] - 34 < REACH:
        out.append("the stop button stands too close to the guard sheet")
    for s in (METRIC, INCH):
        for moved in (-1.0, 1.0):       # each post may stand this far off: 10 mm holes for M8 screws
            play = 2 * (m.GUARD_X + moved - 20 + fr.SLOT_FLOOR) - s.guard[0]
            if not 0 < play < fr.SLOT_FLOOR - IN_SLOT:
                out.append(f"{s.name} guard sheet: {play:.1f} mm of play between the posts, wanted is more than 0 and "
                           f"less than {fr.SLOT_FLOOR - IN_SLOT:.1f}")
    for name, rotor in calc.candidates():
        error = calc.inertia_test(rotor, name[:2])["error"]
        if error > 0.05:
            out.append(f"{name}: the inertia comes out no better than {100 * error:.0f} %")
    for name in calc.HOLD:
        error = calc.uncertainty(name, calc.HOLD[name])["all together, one reading"] / calc.HOLD[name]
        if error > 0.02:
            out.append(f"{name}: the torque reading is no better than {100 * error:.1f} %")
    solid, formula = calc.inertias()["disc with ring and screws"], calc.disc_formula()[1]
    if abs(solid / formula - 1) > 0.015:
        out.append(f"the disc's inertia from its shape, {solid:.4f}, and from the formula, {formula:.4f}, differ")
    clamp = calc.tipping(calc.ROBOT["X6"], "X6")["clamp"]
    if clamp > 500:
        out.append(f"the clamps would need {clamp:.0f} N")
    needed = m.bill()["made"]
    out += [f"{p.number}: the drawing says {p.quantity}, the setups need {needed.get(p.number)}" for p in m.made_parts()
            if p.quantity != needed.get(p.number)]
    return out + prices.problems()


JOBS = {"X4 metric": lambda: setups("X4", METRIC), "X6 metric": lambda: setups("X6", METRIC),
        "X4 inch": lambda: setups("X4", INCH), "X6 inch": lambda: setups("X6", INCH),
        "other choices": other_choices, "numbers": numbers}


def job(name: str) -> list[str]:
    return JOBS[name]()


def run() -> list[str]:
    # Fresh processes, not copies of this one: the geometry kernel keeps threads that a copy would wait for in vain.
    with multiprocessing.get_context("spawn").Pool(2) as pool:
        return [text for found in pool.map(job, JOBS, chunksize=1) for text in found]


if __name__ == "__main__":
    result = run()
    print("\n".join(result) if result else "motor rig: all checks passed")
    sys.exit(bool(result))
