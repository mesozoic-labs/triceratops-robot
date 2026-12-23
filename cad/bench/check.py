"""Checks that the bench goes together, moves freely, keeps people away from what moves, and is strong enough.

    python -m cad.bench.check           under a minute; prints what is wrong, or "bench: all checks passed"
"""

from __future__ import annotations

import math
import multiprocessing
import sys

import cadquery as cq

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item, _box, _overlap, _place, _touch, _turn

from . import calc, stiffness
from . import model as m

# What to check, by drive under test. Each setup only adds to those before it, and only what it adds is checked
# against everything.
CASES = {"X4": ("A", "B", "C", "D"), "X6": ("A", "B", "C", "D")}
LOAD = "X4"                             # the drive that brakes in setup D
AIR = 1.0                               # mm between anything that turns and anything that stands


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
            d, need = float(item.thing.size[1:]), 1.0
            ends = held(_place(item.loc, (0, 0, 0)), _turn(item.loc, (0, 0, -1)), item.thing.length, d)
            if len(ends) != 2 or min(deep for _, deep in ends) < need * d:
                has = [(n, round(v, 1)) for n, v in ends]
                out.append(f"{item.name}: set screw needs {need * d:g} mm of thread in two parts, has {has}")
        elif getattr(item.thing, "id", "").startswith("ROD-END"):
            size = fr.ROD_END["M8"]
            tip = _place(item.loc, (0, 0, -size["length"]))
            ends = held(tip, _turn(item.loc, (0, 0, 1)), size["thread"], 8.0)
            if not ends or ends[0][1] < 8.0:
                has = [round(v, 1) for _, v in ends]
                out.append(f"{item.name}: the rod end needs 8 mm of thread in the load cell, has {has}")
    return out


def profile(item: Item, step: float = 0.5) -> list[tuple[float, float, float]]:
    """The room that a part takes when it turns once about the drive axis, as cylinders: (radius, from y, to y)."""
    points, triangles = item.shape.tessellate(0.2, 0.5)
    radius = [math.hypot(p.x, p.z - m.AXIS_H) for p in points]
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


def turning_room(a: Assembly, only: frozenset[str]) -> list[str]:
    """What turns must clear what stands still by AIR. The locked arm does not turn and is left out."""
    out = []
    fixed = [(i, _box(i.shape)) for i in a.items if not i.group.endswith("turns")
             and i.name not in ("back drive", "front drive")]
    for item in a.items:
        # sunk into the flange, which is checked itself
        inside = "/output/" in item.name or "flange/pin" in item.name
        if not item.group.endswith("turns") or inside or item.name == "arm" or item.name.startswith("arm/"):
            continue
        for radius, low, high in profile(item):
            room = cq.Solid.makeCylinder(radius + AIR, high - low + 2 * AIR, cq.Vector(0, low - AIR, m.AXIS_H),
                                         cq.Vector(0, 1, 0))
            box = _box(room)
            for other, its in fixed:
                if (item.name in only or other.name in only) and _touch(box, its) and _overlap(room, other.shape) > 0.5:
                    out.append(f"{item.name} turns closer than {AIR:g} mm to {other.name}")
    return sorted(set(out))


def hood_encloses(a: Assembly) -> list[str]:
    """Everything that turns or presses stays inside the hood."""
    out = []
    y0, y1 = m.HOOD_Y
    for item in a.items:
        if not (item.group.endswith("turns") or item.group == "load line"):
            continue
        box = _box(item.shape)
        if box.xmin < -m.HOOD_X or box.xmax > m.HOOD_X or box.ymin < y0 or box.ymax > y1 or box.zmax > m.HOOD_Z:
            out.append(f"{item.name} reaches out of the hood")
    return out


def setups(drive: str) -> list[str]:
    """Problems of all setups with this drive under test."""
    problems: list[str] = []
    seen: set[str] = set()
    if drive != "X4":                   # frame, hood and load drive are the same for both: the X4's run checks them
        seen = {i.name for i in m.setup("D", drive, LOAD).items
                if not i.name.startswith(("back drive", "back plate", "back flange", "coupling", "shear ring"))}
    for letter in CASES[drive]:
        a = m.setup(letter, drive, LOAD)
        new = frozenset(i.name for i in a.items) - seen
        found = a.check_screws(only=new) + a.check_overlaps(only=new) + turning_room(a, new) + hood_encloses(a)
        found += threads(a) if letter == "C" else []
        problems += [f"setup {letter}, {drive}: {text}" for text in found]
        seen |= new
    return problems


# --- the bench as a whole ---------------------------------------------------------------------------------------------

def hood_lifts_off() -> list[str]:
    """The closed hood comes straight up without catching on anything, the tongue of its switch included."""
    a = m.setup("C", "X6")
    hood = [i for i in a.items if i.group == "hood" or i.name == "guard key"]
    rest = [i for i in a.items if i not in hood]
    out = []
    moving = [i for i in hood if not i.name.startswith("knurled nut")]      # these come off first
    for lift in (5.0, 40.0, 120.0, 250.0):
        for item in moving:
            up = item.shape.moved(cq.Location(cq.Vector(0, 0, lift)))
            for other in rest:
                if _overlap(up, other.shape) > 0.5:
                    out.append(f"the hood catches on {other.name} with {item.name}, lifted by {lift:g} mm")
    return out


def nylon_like_metal() -> list[str]:
    """The nylon plate is the metal one in another material: the same holes, but a little play for the X6's own pins."""
    out = []
    for name in m.ARM:
        metal, nylon = m.drive_plate(name), m.drive_plate(name, True)
        for one, two in zip(metal.features, nylon.features):
            if one.at != two.at or one.into != two.into or not 0 <= two.d - one.d <= 0.3:
                out.append(f"nylon plate {name}: hole at {two.at} is not like the metal plate's at {one.at}")
        if len(metal.features) != len(nylon.features):
            out.append(f"nylon plate {name} has {len(nylon.features)} holes, the metal one {len(metal.features)}")
    return out


def numbers() -> list[str]:
    """Limits from the specification, held against the calculations."""
    out = [f"{r.what} ({r.load}): factor {r.factor:.2f}, needed {r.needed:g}" for r in calc.strength() if not r.ok]
    for name in m.ARM:
        use = calc.force(name) / calc.CELL_N
        if not 0.6 <= use <= 0.8:
            out.append(f"the {name} uses {100 * use:.0f} % of the load cell at its peak torque: 60 to 80 % is wanted")
        area = m.drive_plate(name).solid.val().Area() / 100
        if not 500 <= area <= 580:
            out.append(f"drive plate {name} has {area:.0f} cm2 of surface: about 540 is wanted, like the leg's yoke")
    swing = max(r for r, _, _ in profile(Item("arm", m.arm(), m.BACK * m.turned(0, m.FACE_Z), "")))
    if swing + 5 > min(m.HOOD_Z - m.AXIS_H, m.HOOD_X):
        out.append(f"an arm that breaks loose (radius {swing:.0f}) would hit the hood")
    low, high = calc.shear_torque()
    if not (1.8 * calc.HOLD["X4"] <= low and high <= calc.PEAK["X4"]):
        out.append(f"the shear screws break at {low:.0f} to {high:.0f} N·m: "
                   "that must lie between 1.8 times the holding torque and the peak of an X4")
    for name, rotor in calc.candidates():
        test = calc.inertia_test(rotor, name[:2])
        if test["error"] > 0.05:
            out.append(f"{name}: the inertia comes out no better than {100 * test['error']:.0f} %")
    disc, formula = calc.inertias()["disc with screws"], calc.disc_formula()[1]
    if abs(disc / formula - 1) > 0.01:
        out.append(f"the disc's inertia from its shape, {disc:.4f}, and from the formula, {formula:.4f}, differ")
    needed = m.bill()["made"]
    out += [f"{p.number}: the drawing says {p.quantity}, the setups need {needed.get(p.number)}" for p in m.made_parts()
            if p.quantity != needed.get(p.number)]
    clamp = calc.tipping()["clamp"]
    if clamp > 1000:
        out.append(f"the clamps would need {clamp:.0f} N")
    return out


def job(name: str) -> list[str]:
    if name in CASES:
        return setups(name)
    return stiffness.outdated() + numbers() + nylon_like_metal() + hood_lifts_off()


def run() -> list[str]:
    # Fresh processes, not copies of this one: the geometry kernel keeps threads that a copy would wait for in vain.
    with multiprocessing.get_context("spawn").Pool(2) as pool:
        return [text for found in pool.map(job, ("X4", "X6", "whole bench"), chunksize=1) for text in found]


if __name__ == "__main__":
    result = run()
    print("\n".join(result) if result else "bench: all checks passed")
    sys.exit(bool(result))
