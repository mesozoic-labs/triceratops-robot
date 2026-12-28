# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Stress in the printed parts that carry the head, with finite elements. The build does not run it: it needs two programs more.

    sudo apt install gmsh calculix-ccx
    python -m cad.head.stress           all parts, about 20 minutes
    python -m cad.head.stress core      one of: tube, cradle, base, core, jaw

It writes stress.json, from which CALCULATIONS.md takes its table. What it does not calculate stays there as it was.

Somebody pushes with 30 N at the tip of the snout or pulls at the top of the frill, while the joint stands at its hard stop.
Every part is calculated alone, with the forces that its neighbours put on it. Screws, bearings and the tube are taken as
stiff. Nylon is taken as elastic up to any stress: it would give way in a corner before it breaks there, so a peak looks
worse here than it is. Newton, millimeter, megapascal.
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

import cadquery as cq
import numpy as np
from scipy.spatial import cKDTree

from . import calc
from . import jaw as j
from . import layout as L
from . import neck as n
from . import skull as k
from .layout import PX, PZ, RZ
from .shapes import Part

NYLON_E, NYLON_NU = 1700.0, 0.39        # PA12 (MJF): stiffness from the maker's data sheet, the other a usual value for nylon
SNOUT, BEAK, FRILL = (np.array(q) for q in (calc.SNOUT, calc.BEAK, calc.FRILL_TOP))
PUSH = calc.PULL
LIFT = min(PUSH, calc.lift_most())      # up at the snout: with more the foot lets go
PIVOT_Y = 33.4                          # middle of the pivot bearings
OUT = Path(__file__).parent / "stress.json"
ZERO = (0.0, 0.0, 0.0)


@dataclass
class Stiff:
    """These nodes move as one stiff body around `at`. Force and moment act there. held, still: directions 1 to 3 in which
    it cannot move or turn."""
    nodes: np.ndarray
    at: tuple
    force: tuple = ZERO
    moment: tuple = ZERO
    held: tuple[int, ...] = ()
    still: tuple[int, ...] = ()


@dataclass
class Case:
    push: str                                               # in words
    stiff: list[Stiff] = field(default_factory=list)
    held: list[tuple[np.ndarray, tuple[int, ...]]] = field(default_factory=list)        # nodes, directions
    loads: list[tuple[np.ndarray, tuple]] = field(default_factory=list)                 # nodes, force on all together
    at: np.ndarray | None = None                            # nodes that carry the next part
    tip: np.ndarray = field(default_factory=lambda: SNOUT)  # where somebody pushes, far in front of this part


class Body:
    """A mesh of tetrahedra with ten nodes."""

    def __init__(self, name: str, solid: cq.Workplane, parts: tuple[Part, ...], size: float, least: float, curve: int, folder: Path) -> None:
        self.name, self.parts, self.folder = name, parts, folder
        step, geo, out = (folder / f"{name}.{e}" for e in ("step", "geo", "mesh.inp"))
        cq.exporters.export(solid, str(step))
        geo.write_text(f'Merge "{step}";\nMesh.MeshSizeMax = {size}; Mesh.MeshSizeMin = {least}; Mesh.MeshSizeFromCurvature = {curve};\n'
                       "Mesh.ElementOrder = 2; Mesh.SecondOrderLinear = 1; Mesh.Algorithm3D = 1; Mesh.Optimize = 1;\n"
                       'Physical Volume("ALL") = Volume{:};\n', encoding="utf-8")
        done = subprocess.run(["gmsh", str(geo), "-3", "-format", "inp", "-o", str(out), "-v", "2"], capture_output=True, text=True, check=False)
        nodes, self.tets, mode = {}, [], ""
        for line in out.read_text(encoding="utf-8").splitlines() if out.exists() else ():
            if line.startswith("*"):
                mode = "node" if line.upper().startswith("*NODE") else "tet" if "C3D10" in line.upper() else ""
            elif mode:
                q = [v for v in line.replace(" ", "").split(",") if v]
                if mode == "node":
                    nodes[int(q[0])] = tuple(map(float, q[1:4]))
                else:
                    self.tets.append(list(map(int, q)))
        if not self.tets:
            raise RuntimeError(f"gmsh made no mesh of {name}: {done.stdout[-500:]}")
        self.ids = np.array(sorted({i for t in self.tets for i in t[1:]}))
        self.p = np.array([nodes[i] for i in self.ids])
        self.turn = np.eye(3)                               # from the frame of the head into the one that is calculated in
        print(f"{name}: {len(self.ids):,} nodes", flush=True)

    def bore(self, axis: str, d: float, at: tuple[float, float], a: float, b: float, off: float = 0.06) -> np.ndarray:
        """Nodes on a round face about x, y or z, between a and b along it. at: its two other coordinates."""
        i = "xyz".index(axis)
        one, two = (q for q in range(3) if q != i)
        r = np.hypot(self.p[:, one] - at[0], self.p[:, two] - at[1])
        return (abs(r - d / 2) < off) & (self.p[:, i] > min(a, b) - 0.01) & (self.p[:, i] < max(a, b) + 0.01)

    def ring(self, axis: str, level: float, at: tuple[float, float], r: float) -> np.ndarray:
        """Nodes of a flat face at this level, within r of a point."""
        i = "xyz".index(axis)
        one, two = (q for q in range(3) if q != i)
        return (abs(self.p[:, i] - level) < 0.02) & (np.hypot(self.p[:, one] - at[0], self.p[:, two] - at[1]) < r)

    def solve(self, case: Case) -> tuple[np.ndarray, np.ndarray]:
        """Movement of every node, and the highest tension in it."""
        T, ids = self.turn, self.ids
        lines = ["*NODE, NSET=NALL"] + ["%d,%.6f,%.6f,%.6f" % (i, *q) for i, q in zip(ids, self.p @ T.T)]
        first = int(ids.max()) + 1
        ends = [(first + 2 * i, first + 2 * i + 1) for i in range(len(case.stiff))]
        for (a, b), s in zip(ends, case.stiff):
            lines += ["%d,%.6f,%.6f,%.6f" % (q, *(T @ np.array(s.at, float))) for q in (a, b)]
        lines += ["*ELEMENT, TYPE=C3D10, ELSET=EALL"] + [",".join(map(str, t)) for t in self.tets]
        lines += ["*MATERIAL, NAME=NYLON", "*ELASTIC", f"{NYLON_E},{NYLON_NU}", "*SOLID SECTION, ELSET=EALL, MATERIAL=NYLON"]
        for i, s in enumerate(case.stiff):
            own = ids[s.nodes]
            lines += [f"*NSET, NSET=S{i}"] + [",".join(map(str, own[q:q + 12])) for q in range(0, len(own), 12)]
            lines.append(f"*RIGID BODY, NSET=S{i}, REF NODE={ends[i][0]}, ROT NODE={ends[i][1]}")
        lines += ["*STEP", "*STATIC", "*BOUNDARY"]
        for mask, ways in case.held:
            lines += [f"{i},{w},{w},0." for i in ids[mask] for w in ways]
        force: dict[int, np.ndarray] = {}
        for (a, b), s in zip(ends, case.stiff):
            lines += [f"{a},{w},{w},0." for w in s.held] + [f"{b},{w},{w},0." for w in s.still]
            force[a], force[b] = T @ np.array(s.force, float), T @ np.array(s.moment, float)
        for mask, whole in case.loads:
            for i in ids[mask]:
                force[int(i)] = force.get(int(i), np.zeros(3)) + T @ np.array(whole, float) / mask.sum()
        lines += ["*CLOAD"] + [f"{i},{w + 1},{f[w]:.8f}" for i, f in force.items() for w in range(3) if abs(f[w]) > 1e-12]
        lines += ["*NODE FILE", "U", "*EL FILE", "S", "*END STEP", ""]
        job = self.folder / "job"
        job.with_suffix(".inp").write_text("\n".join(lines), encoding="utf-8")
        done = subprocess.run(["ccx", str(job)], capture_output=True, text=True, cwd=self.folder, check=False)
        if "ERROR" in done.stdout or not job.with_suffix(".frd").exists():
            raise RuntimeError(f"CalculiX stopped at {self.name}: {done.stdout[-800:]}")
        found: dict[str, dict[int, list[float]]] = {"DISP": {}, "STRESS": {}}
        into = None
        for line in job.with_suffix(".frd").read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith((" -4", " -3")):
                into = found.get(line.split()[1]) if line.startswith(" -4") else None
            elif line.startswith(" -1") and into is not None:
                into[int(line[3:13])] = [float(line[q:q + 12]) for q in range(13, len(line.rstrip()) - 11, 12)]
        s = np.array([found["STRESS"][i] for i in ids])
        tensor = np.stack([s[:, [0, 3, 5]], s[:, [3, 1, 4]], s[:, [5, 4, 2]]], axis=1)
        return np.array([found["DISP"][i][:3] for i in ids]) @ T, np.linalg.eigvalsh(tensor)[:, -1]

    def run(self, case: Case) -> dict:
        start = time.time()
        moves, tension = self.solve(case)
        touched = np.zeros(len(self.ids), bool)
        for mask in [s.nodes for s in case.stiff] + [m for m, _ in case.held] + [m for m, _ in case.loads]:
            touched |= mask
        # Right beside a stiff face the numbers mean nothing: leave 0.8 mm out
        free = cKDTree(self.p[touched]).query(self.p, distance_upper_bound=0.8)[0] > 0.8
        at = int(np.argmax(np.where(free, tension, -np.inf)))
        near = np.linalg.norm(self.p - self.p[at], axis=1) < 1.2
        out = {"number": " and ".join(p.number for p in self.parts), "name": " and ".join(p.name.lower() for p in self.parts), "push": case.push,
               "highest": round(float(tension[at]), 1), "around": round(float(np.median(tension[near])), 1),
               "most": round(float(np.percentile(tension[free], 99.8)), 1), "where": [round(float(q), 1) for q in self.p[at]],
               "moves": round(float(np.linalg.norm(_carried(self.p[case.at], moves[case.at], case.tip))), 1)}
        print(f"   {case.push}: {out['highest']} MPa at {out['where']}, {out['around']} around it, 99.8 % under {out['most']}, "
              f"the tip gives way by {out['moves']} mm ({time.time() - start:.0f} s)", flush=True)
        return out


def _carried(p: np.ndarray, moves: np.ndarray, tip: np.ndarray) -> np.ndarray:
    """How far `tip` moves if it hangs stiffly on these nodes."""
    middle, mean = p.mean(0), moves.mean(0)
    rows = np.vstack([[[0, z, -y], [-z, 0, x], [y, -x, 0]] for x, y, z in p - middle])
    turn = np.linalg.lstsq(rows, (moves - mean).ravel(), rcond=None)[0]
    return mean + np.cross(turn, tip - middle)


def _moment(at: np.ndarray, force: tuple, about: tuple) -> tuple:
    return tuple(np.cross(np.array(at, float) - np.array(about, float), np.array(force, float)))


# --- The parts and what pushes them -------------------------------------------------------------------------------------

def tube(folder: Path) -> list[dict]:
    """Tube block and cage hold the tube at both ends. The tube is stiff, the plate below them too."""
    block, cage = n.tube_block(), n.cage()
    both = cq.Workplane(obj=cq.Compound.makeCompound([block.solid.val(), cage.solid.val()]))
    b = Body("tube", both, (block, cage), 1.8, 0.5, 10, folder)
    x, y, z = b.p[:, 0] - PX, b.p[:, 1], b.p[:, 2]
    top = PZ + n.YAW_TOP + n.YAW_PLATE_T
    front = x > 45.0
    bore = b.bore("x", n.TUBE_D + 0.1, (0.0, RZ), PX + n.BLOCK_X[0], PX + n.CAGE_X[1])
    foot = np.zeros(len(x), bool)
    for f in (f for f in block.features if f.tag == "foot"):
        foot |= (b.ring("z", top, f.at[:2], 3.6) | b.ring("z", f.at[2], f.at[:2], 3.6)) & ~front
    low = top - n.YAW_PLATE_T
    stands = front & (abs(z - top) < 0.01) & (abs(y) < n.TONGUE[1] - 0.8)
    under = front & (abs(z - low) < 0.01) & (abs(y) > 6.2) & (abs(y) < 7.8)
    right = front & (abs(y + n.TONGUE[1]) < 0.01) & (z < top) & (z > low)
    middle = (PX + 40.0, 0.0, RZ)
    out = []
    for words, force, hold in (("up at the snout", (0, 0, PUSH), (under, (3,))), ("down at the snout", (0, 0, -PUSH), (stands, (3,))),
                               ("sideways at the snout", (0, PUSH, 0), (right, (2,)))):
        turn = np.array(_moment(SNOUT, force, middle))
        turn[0] = np.clip(turn[0], -1000 * L.CLUTCH["roll"][0], 1000 * L.CLUTCH["roll"][0])        # the clutch of the tilt lets go first
        out.append(b.run(Case(words, [Stiff(bore, middle, force, tuple(turn))], [(foot, (1, 2, 3)), hold], at=bore)))
    return out


def cradle(folder: Path) -> list[dict]:
    """Hangs on the two pivots. The stop pin or the nose beside the axle holds against the push."""
    part = n.cradle()
    b = Body("cradle", part.solid, (part,), 2.2, 0.6, 10, folder)
    p = b.p
    axle = b.bore("z", 16.0, (PX, 0.0), PZ - 13.2, PZ - 8.6, 0.15) | b.bore("z", 16.0, (PX, 0.0), PZ - 31.8, PZ - 26.8, 0.15)
    pivots = [Stiff(b.bore("y", 6.1, (PX, PZ), s * 16.9, s * 31.0, 0.12), (PX, s * PIVOT_Y, PZ), held=(1, 2, 3) if s > 0 else (1, 3)) for s in (1, -1)]
    middle = (PX, 0.0, PZ - 20.0)
    low, high = (n.STOP_AT + a for a in L.STOP["neck_pitch"])
    out = []
    for words, force, here, other in (("down at the snout", (0, 0, -PUSH), high, low), ("up at the snout", (0, 0, LIFT), low, high)):
        ex, ez = n.stop_pin(here)
        t = math.radians(here)
        past = np.array([-math.sin(t), math.cos(t)]) * (1 if here > other else -1)            # away from the slot
        end = b.bore("y", n.PIN_SLOT, (ex, ez), *n.SLOT_Y) & ((p[:, 0] - ex) * past[0] + (p[:, 2] - ez) * past[1] > 1.2)
        out.append(b.run(Case(words, [Stiff(axle, middle, force, _moment(SNOUT, force, middle)), *pivots], [(end, (1, 3))], at=axle)))
    # Turned to its stop: the edge of the yaw plate presses on a nose, the links of the nod keep the cradle upright
    a = math.radians(L.STOP["neck_yaw"][1])
    way = np.array([-math.sin(a), math.cos(a), 0.0])
    nose = (abs((p - (PX, 0.0, 0.0)) @ way - n.YAW_NECK) < 0.02) & (p[:, 0] > PX + 5.9) & (p[:, 0] < PX + 9.1) & (p[:, 2] > PZ - 8.1) & (p[:, 2] < PZ - 1.9)
    lever = 7.5 * math.cos(a) + (n.YAW_NECK + 7.5 * math.sin(a)) / math.cos(a) * math.sin(a)
    press = PUSH * (SNOUT[0] - PX) / lever * way
    pins = b.bore("y", 3.4, (PX, PZ + n.CRANK_R), -17.0, -25.0, 0.1) | b.bore("y", 3.4, (PX, PZ - n.CRANK_R), -17.0, -25.0, 0.1)
    side = tuple(np.array((0.0, PUSH, 0.0)) - press)
    out.append(b.run(Case("sideways at the snout", [Stiff(axle, middle, side), *pivots], [(pins, (1,))], [(nose, tuple(press))], at=axle)))
    return out


def base(folder: Path) -> list[dict]:
    """Stands on the foot plate and tips over its edge, while four magnets hold it down."""
    part = n.base()
    b = Body("base", part.solid, (part,), 2.3, 0.7, 10, folder)
    p, z0 = b.p, n.PLATE_TOP
    seats = {s: b.bore("y", 13.0, (PX, PZ), s * 31.9, s * 38.6, 0.2) for s in (1, -1)}
    px, pz = n.stop_pin()
    inner, nut, head, outer = n.STOP_BOSS
    r = np.hypot(p[:, 0] - px, p[:, 2] - pz)
    pin = b.bore("y", 5.5, (px, pz), nut, head, 0.08) | ((r < 4.6) & (p[:, 1] > inner - 0.01) & (p[:, 1] < nut + 0.01)) | (
        (r < 4.9) & (p[:, 1] > head - 0.01) & (p[:, 1] < outer - 0.5))
    magnets = [b.ring("z", z0 + n.MAGNET_H, (L.FOOT[0] + dx, L.FOOT[1] + dy), 8.1) for dx, dy in n.MAGNET_AT]
    rear, front, left, right = magnets
    below, axis = abs(p[:, 2] - z0) < 0.01, np.array((PX, 0.0, PZ))
    middle = sum(n.SLOT_Y) / 2
    out = []
    for words, force, edge, far in (("down at the snout", (0, 0, -PUSH), below & (p[:, 0] > 299.0), rear),
                                    ("up at the snout", (0, 0, LIFT), below & (p[:, 0] < 225.0), front)):
        turn = _moment(SNOUT, force, axis)[1]
        arm = np.array((px, 0.0, pz)) - axis
        on_pin = turn * np.cross((0.0, 1.0, 0.0), arm) / n.STOP_R ** 2          # what the slot of the cradle puts on the pin
        rest = np.array(force, float) - on_pin                                  # and this is left for the two pivots
        more = -middle * on_pin / PIVOT_Y
        body = [Stiff(pin, (px, middle, pz), tuple(on_pin)), *(Stiff(seats[s], (PX, s * PIVOT_Y, PZ), tuple((rest + s * more) / 2)) for s in (1, -1))]
        out.append(b.run(Case(words, body, [(edge, (3,)), (far, (3,)), (left, (1, 2)), (right, (1,))],
                              [(m, (0.0, 0.0, -calc.MAGNET_N)) for m in magnets if m is not far], at=seats[1] | seats[-1])))
    couple, tilt = PUSH * (SNOUT[0] - PX) / (2 * PIVOT_Y), PUSH * (PZ - SNOUT[2]) / (2 * PIVOT_Y)
    body = [Stiff(seats[1], (PX, PIVOT_Y, PZ), (-couple, PUSH, -tilt)), Stiff(seats[-1], (PX, -PIVOT_Y, PZ), (couple, 0.0, tilt))]
    out.append(b.run(Case("sideways at the snout", body, [(rear | front | left | right, (1, 2, 3))], at=seats[1])))
    return out


def core(folder: Path) -> list[dict]:
    """The frame of the skull sits on the two bearings of the tilt, clamped by the cap."""
    part = k.core()
    b = Body("core", part.solid, (part,), 3.2, 1.2, 5, folder)
    x0, x1 = k.HUB
    hub = b.bore("x", k.ROLL_D + 0.1, (0.0, RZ), x0, x1, 0.03) & (b.p[:, 2] > RZ + 0.1)
    for x, y in k.CAP_SCREWS:
        hub |= b.ring("z", RZ + 6.0, (x, y), 3.1) | b.ring("z", RZ + 6.0, (x, -y), 3.1)
    snout, ears = np.zeros(len(b.p), bool), np.zeros(len(b.p), bool)
    for s in (1, -1):
        for y, z in k.FRONT_PADS:
            snout |= b.ring("x", k.FRONT_X[1], (s * y, z), 4.0)
        ears |= b.bore("y", k.FRILL_BORE, k.FRILL_PIVOT, s * k.FRILL_Y[0], s * k.FRILL_Y[1])
        for at in k.FRILL_SCREWS:
            ears |= b.ring("y", s * k.FRILL_Y[1], at, 4.5)
    out = []
    for words, force, nodes, tip in (("down at the snout", (0, 0, -PUSH), snout, SNOUT), ("up at the snout", (0, 0, PUSH), snout, SNOUT),
                                     ("sideways at the snout", (0, PUSH, 0), snout, SNOUT), ("back at the top of the frill", (-PUSH, 0, 0), ears, FRILL),
                                     ("sideways at the top of the frill", (0, PUSH, 0), ears, FRILL)):
        middle = tuple(b.p[nodes].mean(0))
        out.append(b.run(Case(words, [Stiff(nodes, middle, force, _moment(tip, force, middle))], [(hub, (1, 2, 3))], at=nodes, tip=tip)))
    return out


def jaw(folder: Path) -> list[dict]:
    """Hangs on its two hinges. Somebody pulls the open mouth past its stop."""
    part = j.frame()
    b = Body("jaw", part.solid, (part,), 2.4, 0.8, 7, folder)
    p, (y0, y1), (x, _, z), (px, pz) = b.p, j.ARM_Y, L.JAW, j.pin_place()
    a = math.radians(k.JAW_SLOT_AT)
    way = np.array((math.sin(a), 0.0, -math.cos(a)))                            # the way of the stop pin when the mouth opens
    ahead, r = (p - (px, 0.0, pz)) @ way, np.hypot(p[:, 0] - px, p[:, 2] - pz)
    nut, head = y0 + 3.5, y0 + 3.5 + j.PIN_WEB
    # The pin rests on the end of its slot, inside of the arm. So it tilts: its head presses on one half, its nut on the other
    body = []
    for s in (1, -1):
        y = s * p[:, 1]
        pin = ((abs(r - 2.25) < 0.08) & (y > nut - 0.01) & (ahead < 0.3)) | ((abs(y - head) < 0.02) & (r < 3.6) & (ahead > 0.5)) | (
            (abs(y - nut) < 0.02) & (r < 4.0) & (ahead < -0.5))
        body += [Stiff(b.bore("y", 6.15, (x, z), s * y0, s * y1), (x, s * (y0 + y1) / 2, z), held=(1, 2, 3), still=(1, 3)),
                 Stiff(pin, (px, s * sum(k.HINGE_Y) / 2, pz), held=(1,))]
    b.turn = np.array([way, (0.0, 1.0, 0.0), np.cross(way, (0.0, 1.0, 0.0))])   # now direction 1 is the way of the pin
    chin = np.zeros(len(p), bool)
    for cx, cy in j.SKIN_PADS:
        chin |= b.ring("z", j.PAD_Z, (cx, cy), 5.0) | b.ring("z", j.PAD_Z, (cx, -cy), 5.0)
    middle = tuple(p[chin].mean(0))
    return [b.run(Case(words, [Stiff(chin, middle, force, _moment(BEAK, force, middle)), *body], at=chin, tip=BEAK))
            for words, force in (("down at the lower beak, mouth open", (0, 0, -PUSH)), ("sideways at the lower beak", (0, PUSH, 0)))]


PARTS = {"tube": tube, "cradle": cradle, "base": base, "core": core, "jaw": jaw}
MADE = {"tube": (n.tube_block, n.cage), "cradle": (n.cradle,), "base": (n.base,), "core": (k.core,), "jaw": (j.frame,)}


def main() -> int:
    kept = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {"grams": {}, "cases": []}
    names = sys.argv[1:] or list(PARTS)
    found, grams = [], dict(kept["grams"])
    with tempfile.TemporaryDirectory() as folder:
        for name in names:
            found += PARTS[name](Path(folder))
            grams |= {p.number: round(1000 * p.mass_kg, 1) for p in (make() for make in MADE[name])}
    fresh = {c["number"] for c in found}
    cases = sorted([c for c in kept["cases"] if c["number"] not in fresh] + found, key=lambda c: c["number"])
    text = json.dumps({"made by": "python -m cad.head.stress", "grams": dict(sorted(grams.items())), "cases": cases}, indent=1)
    OUT.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
