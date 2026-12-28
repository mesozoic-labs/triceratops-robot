# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks that the stand goes together from metric and from inch wood and with every load cell, that a key gets to every
screw, that the leg has room, and that the stand is strong enough.

    python -m cad.stand.check           about two minutes; prints what is wrong, or "leg stand: all checks passed"

How close the leg comes to the stand is checked by `reach.py`, which needs longer. Here its result is read.
"""

from __future__ import annotations

import math
import multiprocessing
import sys
from collections.abc import Iterable
from dataclasses import replace
from functools import lru_cache

import manifold3d
import numpy as np

from cad.common.assembly import Assembly, Item, _box, _place
from cad.common.clearance import mesh
from cad.common.fasteners import NUT, SOCKET, Screw
from cad.common.part import Part
from cad.rig import bought as rb
from cad.rig.bought import INCH, METRIC, Stock
from cad.rig.check import AsBefore, threads
from cad.rig.model import BOARD

from . import calc, prices, reach
from . import model as m

# Hex keys: across the flats, short arm, long arm. ISO 2936 has short arms of 28 and 32 mm, older keys 33 and 38
KEYS = {"M6": (5.0, 33.0, 85.0), "M8": (6.0, 38.0, 96.0)}
SWING, FINE = 60, 15                    # degrees: a key must turn this far before it is put in again; step of the check
BLIND = 0.5                             # mm3 that a tool may share with a part: round faces are drawn as flat pieces
SAW = 4.0                               # mm between two pieces on the plan for the saw
DOOR = 400.0                            # mm that must be free in front of the electronics box
AIR = 50.0                              # mm at least between the leg and whatever stands beside the stand
LOW = 40.0                              # height of what lies on the board and is too low for the leg: rails, cables


# --- does it fit? -----------------------------------------------------------------------------------------------------

def stud(a: Assembly) -> list[str]:
    """In setup D the load cell is off, and only a thin nut holds its stud. The shared check does not count that nut."""
    tip = _place(a["stud"].loc, (0, 0, -a["stud"].thing.length))[2]
    top = _box(a["stud/nut"].shape).zmax
    return [] if tip >= top + 1.25 else [f"stud: its tip is only {tip - top:.1f} mm over the thin nut"]


def fits(a: Assembly, before: Assembly | None = None) -> list[str]:
    """before: a stand that has passed. Only what is different from it is checked."""
    known, every = AsBefore(a, before), frozenset(i.name for i in a.items)
    screws = [text for text in a.check_screws(only=known.screws(every))
              if not (text.startswith("stud: ") and "load cell" not in {i.name for i in a.items})]
    return screws + a.check_overlaps(skip=known) + threads(a) + stud(a)


def whole(letter: str, s: Stock) -> Assembly:
    return m.setup(letter, s, weight=letter == "C", box=letter == "A")


def setups() -> list[str]:
    out, seen = [], None
    for letter in m.SETUPS:             # each setup is compared with the first one, so the frame is checked once
        a = whole(letter, METRIC)
        out += [f"setup {letter}: {text}" for text in fits(a, seen)]
        seen = seen or a
    return out


def other_choices() -> list[str]:
    """Inch wood and sheet, the lowest and the highest load cell. Everything between them lies between them."""
    out = []
    for s in (INCH, *(replace(METRIC, cell=c, name=f"load cell of {c:g} mm") for c in rb.CELLS)):
        for letter in "ACD" if s is INCH else "AC":
            out += [f"setup {letter}, {s.name}: {text}" for text in fits(whole(letter, s), whole(letter, METRIC))]
    return out


# --- does a key get there? --------------------------------------------------------------------------------------------

def _bar(long: float, wide: float, high: float, z: float) -> manifold3d.Manifold:
    """Lies along +x from the axis, its lower face at z."""
    return manifold3d.Manifold.cube([long, wide, high]).translate([0.0, -wide / 2, z])


@lru_cache
def tool(thing) -> tuple[manifold3d.Manifold, int] | None:
    """The key for a screw or the wrench for a nut, in the frame of that thing, with its handle along +x. And how far it
    must be able to swing: an open wrench turns a nut in steps of 30 degrees when it is flipped each time."""
    if isinstance(thing, Screw):
        flat, short, long = KEYS[thing.size]
        z = SOCKET[thing.size][1] / 2 + 0.2
        stick = manifold3d.Manifold.cylinder(short - 1.0, flat * 0.577, quality=6).translate([0, 0, z])
        return stick + _bar(long, flat, flat, z + short - flat), SWING
    if isinstance(thing, Part):
        return None
    kind, _, rest = thing.id.partition("-")
    if kind == "ISO4017":               # the hexagon bolt of the weight: its head lies below z = 0
        return _wrench(rb.HEX_HEAD["M8"][0], -rb.HEX_HEAD["M8"][1] + 0.3), SWING // 2
    if kind in ("DIN985", "ISO4035"):
        return _wrench(NUT[rest.split("-")[0]][0], 0.3), SWING // 2
    return None


def _wrench(across: float, z: float) -> manifold3d.Manifold:
    thick = 0.3 * across
    ring = manifold3d.Manifold.cylinder(thick, 1.1 * across, quality=48).translate([0, 0, z])
    hole = manifold3d.Manifold.cylinder(3 * thick, 0.6 * across, quality=48).translate([0, 0, z - thick])
    return ring + _bar(8 * across, across, thick, z) - hole


def _frame(item: Item) -> np.ndarray:
    corners = [_place(item.loc, p) for p in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))]
    at = np.array(corners[0])
    return np.column_stack([np.array(c) - at for c in corners[1:]] + [at])


def reachable(a: Assembly, steps: range) -> list[str]:
    """Every screw and nut of these steps of the guide can be turned with what stands there by then."""
    real = [i for i in a.items if not getattr(i.thing, "id", "").startswith("reference")]
    bodies, out = {}, []
    for item in real:
        if item.step not in steps or not (found := tool(item.thing)):
            continue
        shape, swing = found
        there = [i for i in real if i is not item and i.step <= item.step]
        free, blocked = [], set()
        for angle in range(0, 360, FINE):
            handle = shape.rotate([0.0, 0.0, float(angle)]).transform(_frame(item))
            x0, y0, z0, x1, y1, z1 = handle.bounding_box()
            hits = set()
            for other in there:
                box = _box(other.shape)
                if (box.xmin < x1 and x0 < box.xmax and box.ymin < y1 and y0 < box.ymax and box.zmin < z1
                        and z0 < box.zmax):
                    body = bodies.setdefault(other.name, mesh(other.shape, 0.2, 0.5))
                    if (handle ^ body).volume() > BLIND:
                        hits.add(other.name)
            free.append(not hits)
            blocked |= hits
        need = swing // FINE + 1
        if not any(all(free[(n + k) % len(free)] for k in range(need)) for n in range(len(free))):
            out.append(f"{item.name}: a key or wrench finds no room, {', '.join(sorted(blocked)[:4])} in the way")
    return out


def keys() -> list[str]:
    first = m.STEP
    out = reachable(m.setup("A"), range(first["base"], first["place"] + 1))
    out += reachable(m.setup("D"), range(first["bar"], first["bar"] + 1))
    out += reachable(m.setup("C"), range(first["stop"], first["stop"] + 1))
    return out + reachable(m.setup("C", weight=True), range(first["weight"], first["weight"] + 1))


# --- what stands beside the stand -------------------------------------------------------------------------------------

def beside() -> list[str]:
    """Box, open door, stop buttons and the person at the computer are out of the leg's reach."""
    x0, x1, y0, y1 = reach.outline()
    door = (m.BOX_X - 250.0, m.BOX_X + 250.0, m.BOX_Y - 200.0, m.BOX_Y + DOOR)
    out = []
    if (gap := door[0] - x1) < AIR:
        out.append(f"the electronics box is only {gap:.0f} mm from where the leg can get")
    for name, (x, y, _) in (("computer and first stop button", calc.PERSON), ("second stop button", calc.OTHER)):
        far = math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)) - 95.0         # half of its wooden foot
        if far < calc.ZONE - 0.5:
            out.append(f"{name}: only {far:.0f} mm from where the leg can get, {calc.ZONE:.0f} are the rule")
    near = max(m.BOX_X - 250.0 - m.POST_X, 0.0)
    if near > 1000.0:
        out.append(f"the electronics box is {near:.0f} mm from the spine, at most 1000 are allowed")
    foot = m.BOX_X + m.BOX_FEET[0] - m.NARROW / 2
    if foot < BOARD / 2 + 10:
        out.append("a foot of the electronics box runs into the board")
    return out


# --- wood -------------------------------------------------------------------------------------------------------------

def sawing() -> list[str]:
    """All new pieces of plywood come out of one panel, and the saw has room between them."""
    out, plan = [], m.CUTS
    count = {}
    for number, x, y, wide, high in plan:
        count[number] = count.get(number, 0) + 1
        box = m.wood_size(number)
        if sorted(box) != sorted((wide, high)):
            out.append(f"plan for the saw: {number} is {wide:g} × {high:g} there, {box[0]:g} × {box[1]:g} in the model")
        if min(x, y) < 0 or max(x + wide, y + high) > m.PANEL:
            out.append(f"plan for the saw: {number} sticks out of the panel")
    for n, (one, x, y, wide, high) in enumerate(plan):
        for two, u, v, w, h in plan[n + 1:]:
            if x < u + w + SAW and u < x + wide + SAW and y < v + h + SAW and v < y + high + SAW:
                out.append(f"plan for the saw: less than {SAW:g} mm between {one} and {two}")
    made = {p.number: p.quantity for p in m.made_parts() if p.number in m.FROM_PANEL}
    return out + ([] if count == made else [f"plan for the saw: it holds {count}, the stand needs {made}"])


def board_holes() -> list[str]:
    """New holes keep away from the rig's old ones and from the battens under the board."""
    part = m.board()
    old, new = ([f.at for f in part.features if (f.tag == "old") == wanted] for wanted in (True, False))
    out = [f"board: two holes are only {math.dist(p, q):.0f} mm apart" for p in new for q in (*old, *new)
           if p != q and math.dist(p, q) < 20.0]
    edge = BOARD / 2 - m.rig.BATTEN
    return out + [f"board: the washer at {p[0]:g}, {p[1]:g} lies on a batten" for p in new if abs(p[1]) + 12 > edge]


def numbers() -> list[str]:
    needed = m.bill()["made"]
    out = [f"{p.number}: the drawing says {p.quantity}, the setups need {needed.get(p.number)}" for p in m.made_parts()
           if p.quantity != needed.get(p.number)]
    # The carriage lands on the stop before the posts end, and it can be lifted off over their tops.
    if (top := m.hip_free(replace(METRIC, cell=rb.CELLS[1])) + m.BAR_Z[1]) > m.RAIL_TOP + m.POST:
        out.append(f"the carriage stands {top - m.RAIL_TOP - m.POST:.0f} mm over the posts")
    if (low := m.hip_sit(replace(METRIC, cell=rb.CELLS[0])) + m.BAR_Z[0] - m.CATCH - m.NARROW) < m.RAIL_TOP + 45:
        out.append(f"with the lowest load cell the stop would hang at {low:.0f} mm, over the brackets of the posts")
    return out + board_holes() + sawing() + beside() + calc.problems() + prices.problems()


JOBS = {"setups": setups, "other choices": other_choices, "keys": keys, "numbers": numbers, "leg": reach.problems}


def job(name: str) -> list[str]:
    return JOBS[name]()


def run(names: Iterable[str] = tuple(JOBS)) -> list[str]:
    # Fresh processes, not copies of this one: the geometry kernel keeps threads that a copy would wait for in vain.
    with multiprocessing.get_context("spawn").Pool(2) as pool:
        return [text for found in pool.map(job, names, chunksize=1) for text in found]


if __name__ == "__main__":
    result = run()
    print("\n".join(result) if result else "leg stand: all checks passed")
    sys.exit(bool(result))
