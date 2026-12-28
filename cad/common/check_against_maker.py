# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Compares our motor outlines in drives.py with the maker's 3D files, hole by hole.

    python -m cad.common.fetch_maker_files
    python -m cad.common.check_against_maker

Takes about half a minute. Every thread and pin that our parts use must sit where the maker's model has it, within
0.05 mm, and must point the same way. A mirrored bolt circle fails.
"""

from __future__ import annotations

import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

from .drives import DRIVES
from .part import TAP_DRILL

MAKER = Path(__file__).resolve().parents[1] / "maker"
# Where the maker's frame lies in ours: x, y, z in our frame from the maker's coordinates.
FRAMES = {
    "X4": ("x4", lambda x, y, z: (x, -y, -(z + 25.5))),         # their hub points along -z, mounting face at z -25.5
    "X6": ("x6_60", lambda x, y, z: (x, -z, y - 64.5)),         # their hub points along +y, mounting face at y 64.5
}


def cylinders(path: Path, turn) -> list[tuple[float, float, float, float, float]]:
    """Every round face along the drive's axis: x, y, diameter, lowest z, highest z, in our frame."""
    out = []
    for shape in cq.importers.importStep(str(path)).vals():
        for face in shape.Faces():
            surface = BRepAdaptor_Surface(face.wrapped)
            if surface.GetType() != GeomAbs_Cylinder:
                continue
            cylinder = surface.Cylinder()
            p, d = cylinder.Axis().Location(), cylinder.Axis().Direction()
            origin = turn(0.0, 0.0, 0.0)
            along = [a - b for a, b in zip(turn(d.X(), d.Y(), d.Z()), origin)]
            if abs(along[2]) < 0.999:
                continue
            x, y, _ = turn(p.X(), p.Y(), p.Z())
            box = face.BoundingBox()
            zs = [turn(a, b, c)[2] for a in (box.xmin, box.xmax) for b in (box.ymin, box.ymax) for c in (box.zmin, box.zmax)]
            out.append((x, y, 2 * cylinder.Radius(), min(zs), max(zs)))
    return out


def compare(name: str) -> tuple[str, int, list[str]]:
    folder, turn = FRAMES[name]
    files = [f for f in (MAKER / folder).iterdir() if f.suffix.lower() in (".step", ".stp")]
    if not files:
        return name, 0, [f"no STEP file in cad/maker/{folder}: run cad.common.fetch_maker_files first"]
    found = cylinders(files[0], turn)
    drive = DRIVES[name]
    problems, count = [], 0
    rings = [("housing screw", drive.housing_screws, 0.0, -1), ("housing pin", drive.housing_pins, 0.0, -1),
             ("output screw", drive.hub_screws, drive.hub_h, -1), ("output pin", drive.hub_pins, drive.hub_h, -1),
             ("rear screw", drive.rear_screws, -drive.back, 1)]
    for label, ring, face, into in rings:
        if ring is None:
            continue
        for angle, (x, y) in zip(ring.angles, ring.points()):
            count += 1
            start = face + (0 if ring.post else into * ring.lead)
            end = start + (ring.depth if ring.post else into * ring.depth)
            low, high = min(start, end), max(start, end)
            sizes = {ring.d, TAP_DRILL.get(ring.size, ring.d)}      # a thread may be drawn at either diameter
            near = [c for c in found if math.hypot(c[0] - x, c[1] - y) < 0.05 and min(abs(c[2] - d) for d in sizes) < 0.12
                    and min(c[4], high) - max(c[3], low) > 0.6 * (high - low)]
            if not near:
                problems.append(f"{label} at {angle:g} degrees: the maker's model has nothing there")
    outside = [("body", drive.body_d, -drive.back, 0.0), ("hub", drive.hub_d, 0.0, drive.hub_h)]
    for label, d, low, high in outside:
        count += 1
        if not any(math.hypot(c[0], c[1]) < 0.05 and abs(c[2] - d) < 0.15 and c[4] > low and c[3] < high for c in found):
            problems.append(f"{label}: no round face of {d:g} mm")
    ends = min(c[3] for c in found), max(c[4] for c in found)
    count += 1
    if abs(ends[0] + drive.back) > 1.6 or abs(ends[1] - drive.hub_h) > 0.6:
        problems.append(f"length: round faces run from {ends[0]:.1f} to {ends[1]:.1f}, expected {-drive.back:g} to {drive.hub_h:g}")
    return name, count, problems


def main() -> int:
    bad = False
    with ProcessPoolExecutor(2) as pool:
        for name, count, problems in pool.map(compare, FRAMES):
            print(f"{name}: {count - len(problems)} of {count} features agree with the maker's model")
            for problem in problems:
                bad = True
                print(f"  {problem}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
