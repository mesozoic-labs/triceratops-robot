# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""How well the plates of the leg cool a drive, beside the plate of the rig. For the numbers in calc.LEG.

    python -m cad.rig.leg_heat          about five minutes. Keeps the result in cad/leg/heat.json

Not part of the build: run it by hand when the plates of the leg have changed. The build of the leg says when.

Each plate becomes a sheet of small squares. Heat flows from square to square, from plate to plate where an edge stands
on a face, across the air where two plates nearly touch, and from every open face into the room. What the drive's own
case, its output and the screws carry is left out. Nothing here is measured.
"""

from __future__ import annotations

import json
import math

import cadquery as cq
import numpy as np
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from cad.common.drives import DRIVES
from cad.common.part import Part, bounds
from robot.definition import ROOT

from . import calc
from . import model as m

RESULT = ROOT / "cad/leg/heat.json"
STEP = 2.0                              # mm, side of a square
SQUARE = STEP ** 2 * 1e-6               # m2
CONDUCTS = {"6061-T6 aluminium": 167.0, "7075-T6 aluminium": 130.0}     # W/mK
FIRM = 50.0                             # W/K from a drive to each square under it: they are all equally warm
NARROW, STILL = 3.0, 0.026              # between plates up to 3 mm apart the air stands still and conducts: W/mK
SLOT = 30.0                             # mm. Between plates up to so far apart it moves badly
# Assumed, likely and at worst, in W/m2K: two dry faces that screws press together, and the air between such plates
JOINT, IN_SLOT = (4000.0, 1000.0), (5.0, 2.0)

PLATES = ("rear wall", "front wall", "drive plate", "top plate", "outer arm", "outer plate", "inner plate")
THIGH = ("outer plate", "inner plate")
BLOCKS = ("link frame", "straight stop")                # they hold the two plates of the thigh apart
SEATS = {"hip pitch": ("pitch drive", "drive plate"), "hind knee": ("knee drive", "outer plate")}
HIP = ("roll plate", "spine", "front bulkhead")         # these do not swing with the leg. They cool the roll drive
# Thermal paste lies in these two joints and at both ends of the blocks: no friction is needed there, dowels and
# recesses carry the load. 0.1 mm of paste with 1 W/mK would give 10,000 W/m2K. Counted is a careful guess
PASTED, PASTE = ({"rear wall", "drive plate"}, {"front wall", "drive plate"}), 5000.0


def frame(loc: cq.Location) -> tuple[np.ndarray, np.ndarray]:
    """The three axes of a place as columns, and its origin."""
    place = loc.wrapped.Transformation()
    return (np.array([[place.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]),
            np.array([place.Value(i, 4) for i in (1, 2, 3)]))


class Sheet:
    """A plate as squares: where each one is, between which heights it has metal, and its number in the net."""

    def __init__(self, part: Part, loc: cq.Location, first: int = 0) -> None:
        solid = part.solid.val()
        box = bounds(solid)
        self.x = np.arange(box.xmin + STEP / 2, box.xmax, STEP)
        self.y = np.arange(box.ymin + STEP / 2, box.ymax, STEP)
        self.middle, self.deep = (box.zmin + box.zmax) / 2, box.zlen        # all heights count from the middle
        self.conducts = CONDUCTS[part.material]
        rays = IntCurvesFace_ShapeIntersector()
        rays.Load(solid.wrapped, 1e-4)
        found = np.array([[metal(rays, x, y, box) for y in self.y] for x in self.x])
        self.thick, self.low, self.high = np.moveaxis(found, -1, 0)
        self.solid = self.thick > 0.3
        self.count = int(self.solid.sum())
        self.number = np.full(self.solid.shape, -1)
        self.number[self.solid] = first + np.arange(self.count)

        self.turn, self.origin = frame(loc)
        self.normal = self.turn[:, 2]
        x, y = (grid[self.solid] for grid in np.meshgrid(self.x, self.y, indexing="ij"))
        self.at = np.stack([x, y, np.full(self.count, self.middle)], axis=1) @ self.turn.T + self.origin
        self.n, self.t = self.number[self.solid], self.thick[self.solid]
        self.face = {1: self.high[self.solid], -1: self.low[self.solid]}            # on the side of the normal, and not
        self.air = calc.AIR_ANODIZED if "anodized" in part.finish else calc.AIR
        self.gives = {side: np.full(self.count, self.air) for side in self.face}    # W/m2K into the air

    def under(self, points: np.ndarray) -> tuple[np.ndarray, ...]:
        """For points in space: the square of this sheet above or below each (or -1), between which heights it has
        metal, and the height of the point."""
        x, y, z = ((points - self.origin) @ self.turn).T
        i, j = (np.rint((v - grid[0]) / STEP).astype(int) for v, grid in ((x, self.x), (y, self.y)))
        there = (i >= 0) & (i < len(self.x)) & (j >= 0) & (j < len(self.y))
        i, j = np.where(there, i, 0), np.where(there, j, 0)
        return np.where(there, self.number[i, j], -1), self.low[i, j], self.high[i, j], z - self.middle


def metal(rays: IntCurvesFace_ShapeIntersector, x: float, y: float, box: cq.BoundBox) -> tuple[float, float, float]:
    """How much metal there is along z, and where it begins and ends, in mm from the middle of the part. The ray runs a
    little beside the point, so that it does not follow an edge."""
    rays.Perform(gp_Lin(gp_Pnt(x + 0.013, y + 0.017, box.zmin - 1), gp_Dir(0, 0, 1)), 0, box.zlen + 2)
    cuts: list[float] = []
    for height in sorted(rays.WParameter(k) - 1 - box.zlen / 2 for k in range(1, rays.NbPnt() + 1)):
        if not cuts or height - cuts[-1] > 1e-4:
            cuts.append(height)
    if not cuts or len(cuts) % 2:
        return 0.0, 0.0, 0.0
    return sum(b - a for a, b in zip(cuts[::2], cuts[1::2])), cuts[0], cuts[-1]


class Net:
    """All squares, and how many W/K flow between them and into the room."""

    def __init__(self, worst: bool = False) -> None:
        self.joint, self.in_slot = JOINT[worst], IN_SLOT[worst]
        self.sheets: dict[str, Sheet] = {}
        self.feet: dict[str, np.ndarray] = {}
        self.entries: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []          # row, column and value
        self.count = 0

    def add(self, name: str, part: Part, loc: cq.Location) -> None:
        self.sheets[name] = Sheet(part, loc, self.count)
        self.count += self.sheets[name].count

    def put(self, row: np.ndarray, column: np.ndarray, value: np.ndarray | float) -> None:
        self.entries.append((row, column, np.broadcast_to(value, row.shape)))

    def link(self, one: np.ndarray, two: np.ndarray, flows: np.ndarray | float) -> None:
        for row, column, sign in ((one, one, 1), (two, two, 1), (one, two, -1), (two, one, -1)):
            self.put(row, column, sign * flows)

    def seat(self, joint: str, sheet: str, drive: str, loc: cq.Location) -> None:
        """A drive sits here. Its housing covers one face of the sheet and gives its heat to it."""
        s, d = self.sheets[sheet], DRIVES[drive]
        turn, origin = frame(loc)
        axis, away = turn[:, 2], s.at - origin
        away = np.linalg.norm(away - np.outer(away @ axis, axis), axis=1)           # mm from the drive's axis
        side = 1 if s.normal @ axis < 0 else -1                                     # the housing lies at -z
        s.gives[side][away < d.body_d / 2] = 0.0
        self.feet[joint] = s.n[(away > d.hub_d / 2 + 1) & (away < d.body_d / 2)]

    def meet(self, one: Sheet, two: Sheet, joint: float) -> None:
        """What `two` does to `one`. Called for both orders. joint: W/m2K where they touch."""
        square, low, high, height = two.under(one.at)
        over, above, same = square >= 0, height > 0, one.normal @ two.normal
        if abs(same) < 0.99:                                # an edge of `one` that stands on a face of `two`
            gap = np.where(above, height - high, low - height)
            on = over & (gap > -0.1) & (gap < STEP + 0.05)          # the middle of a square is up to STEP away
            self.link(one.n[on], square[on], joint * one.t[on] * STEP * 1e-6)
            return
        apart = abs(height[0]) - (one.deep + two.deep) / 2  # mm. Pockets do not count here: they are part of the plate
        if apart > SLOT:
            return
        side = -1 if above[0] == (same > 0) else 1          # this face of `one` looks at `two`
        if apart > NARROW:
            one.gives[side][over] = np.minimum(one.gives[side][over], self.in_slot)
            return
        one.gives[side][over] = 0.0
        if one.n[0] < two.n[0]:                             # once is enough
            face = height + same * one.face[side]
            gap = np.where(above, face - high, low - face)
            self.link(one.n[over], square[over], STILL / (np.maximum(gap[over], 0.05) * 1e-3) * SQUARE)

    def block(self, part: Part, loc: cq.Location, one: Sheet, two: Sheet) -> None:
        """A piece of metal that is clamped between two sheets. Only where it is solid it leads heat across."""
        b = Sheet(part, loc)
        whole = b.face[1] - b.face[-1] > b.deep - 0.1
        at, thick = b.at[whole], b.t[whole]
        first, second = one.under(at)[0], two.under(at)[0]
        both = (first >= 0) & (second >= 0)
        self.link(first[both], second[both], SQUARE / (thick[both] * 1e-3 / b.conducts + 2 / max(self.joint, PASTE)))

    def inside(self, s: Sheet) -> None:
        """From square to square of one sheet, and from its faces and edges into the air."""
        for number, thick in ((s.number, s.thick), (s.number.T, s.thick.T)):
            one, two, both = number[:-1], number[1:], (number[:-1] >= 0) & (number[1:] >= 0)
            self.link(one[both], two[both], s.conducts * 2e-3 / (1 / thick[:-1][both] + 1 / thick[1:][both]))
        wide = np.pad(s.solid, 1)
        edges = sum(~np.roll(wide, way, axis)[1:-1, 1:-1] for axis in (0, 1) for way in (1, -1))[s.solid]
        self.put(s.n, s.n, (s.gives[1] + s.gives[-1]) * SQUARE + s.air * edges * s.t * STEP * 1e-6)

    def cooling(self) -> dict[str, float]:
        """W/K from the foot of each drive into the room, while all of them give off the same heat."""
        for a, one in self.sheets.items():
            for b, two in self.sheets.items():
                if a != b:
                    self.meet(one, two, max(self.joint, PASTE) if {a, b} in PASTED else self.joint)
        for sheet in self.sheets.values():
            self.inside(sheet)
        for k, foot in enumerate(self.feet.values()):
            self.link(foot, np.full(foot.shape, self.count + k), FIRM)
        row, column, value = (np.concatenate(part) for part in zip(*self.entries))
        size = self.count + len(self.feet)
        heat = np.zeros(size)
        heat[self.count:] = 1.0                             # W from each drive
        warmer = spsolve(coo_matrix((value, (row, column)), shape=(size, size)).tocsr(), heat)
        return {joint: 1 / float(warmer[self.count + k]) for k, joint in enumerate(self.feet)}


def rig(name: str) -> float:
    """W/K of the rig's drive plate. calc.heat_paths() has the same from a formula."""
    net = Net()
    net.add("plate", m.drive_plate(name), cq.Location())
    net.seat("rig", "plate", name, cq.Location())
    return net.cooling()["rig"]


def leg(name: str, worst: bool = False) -> dict[str, float]:
    """W/K of the leg's plates: hip pitch and knee both warm, with this drive at the knee. The roll drive stands on
    plates of its own and is counted alone."""
    from cad.leg.assembly import leg as assembled           # only here: the rig itself does not need the leg

    a, net, hip = assembled("X4", name), Net(worst), Net(worst)
    for of, plates in ((net, PLATES), (hip, HIP)):
        for plate in plates:
            of.add(plate, a[plate].thing, a[plate].loc)
    for joint, (drive, plate) in SEATS.items():
        net.seat(joint, plate, a[drive].thing.name, a[drive].loc)
    for block in BLOCKS:
        net.block(a[block].thing, a[block].loc, *(net.sheets[plate] for plate in THIGH))
    hip.seat("roll", "roll plate", "X4", a["roll drive"].loc)
    return net.cooling() | hip.cooling()


def made_for(name: str) -> dict[str, list[float]]:
    """Numbers that change when one of the plates or drives in here changes its shape or its place."""
    from cad.leg.assembly import fingerprint, leg as assembled

    named = {f"{plate}, " for plate in (*PLATES, *HIP, *BLOCKS)}
    return {key: value for key, value in fingerprint(assembled("X4", name)).items()
            if key.startswith((*named, "RMD-"))}


def stored() -> dict[str, dict[str, list[float]]]:
    """The last result: joint, drive, W/K likely and at worst."""
    return json.loads(RESULT.read_text())["cools"]


def outdated() -> list[str]:
    """Which plates have changed since then."""
    from cad.leg.assembly import changes

    old = json.loads(RESULT.read_text())["made_for"] if RESULT.exists() else {}
    changed = {key for name in m.ARM for key in changes(old.get(name, {}), made_for(name))}
    return [f"cad/leg/heat.json: {key} has changed. Run python -m cad.rig.leg_heat" for key in sorted(changed)]


def holds(name: str, cools: list[float]) -> tuple[float, ...]:
    """What a drive holds for long on such a mount, as a share of what it holds on the rig. As in calc.on_the_leg()."""
    rig, *here = (1 / (away + calc.CASE) for away in (calc.heat_paths()[f"drive plate {name}, painted"], *cools))
    inside = calc.RISE / calc.copper_loss(name, calc.HOLD[name]) - rig
    return tuple(math.sqrt((inside + rig) / (inside + one)) for one in here)


def main() -> None:
    from cad.leg.assembly import as_json

    rows, cools = [], {}
    for name in m.ARM:
        formula = calc.heat_paths()[f"drive plate {name}, painted"]
        rows.append(("the rig", name, f"{rig(name):.3f}", "", f"{formula:.3f} by the formula in calc.py"))
        cases = [leg(name, worst) for worst in (False, True)]
        for joint in cases[0] if name == "X4" else ("hind knee",):      # the hip has an X4 in every leg
            cools.setdefault(joint, {})[name] = [round(case[joint], 3) for case in cases]
            old = calc.LEG.get(joint, {}).get(name)
            rows.append((joint, name, *(f"{case[joint]:.3f}" for case in cases),
                         "{} and {} in calc.LEG".format(*old) if old else "nothing in calc.LEG"))
    RESULT.write_text(as_json({"cools": cools, "made_for": {name: made_for(name) for name in m.ARM}}))
    print(calc.table(("Place", "Drive", "W/K from its foot to the air", "At worst", "Compare with"), rows))


if __name__ == "__main__":
    main()
