"""How stiff the drive plates are, in aluminium and in nylon: a finite element run with gmsh and CalculiX.

    python -m cad.bench.stiffness       takes about three minutes, writes cad/bench/stiffness.json

Only needed after a change to the drive plates. Ubuntu packages: gmsh, calculix-ccx. The build checks that the stored
results belong to the plates as they are now.

What is modelled: the bare plate, held where the washers of its four corner screws press, and loaded where the drive's
housing screws clamp it. The housing itself is taken as rigid. The insulators and posts are not in it:
cad/bench/calc.py adds those.
"""

from __future__ import annotations

import json
import math
import subprocess
import tempfile
from pathlib import Path

import cadquery as cq
import numpy as np

from cad.common.drives import DRIVES, _place
from cad.common.fasteners import WASHER

from . import model as m

RESULT = Path(__file__).with_name("stiffness.json")
# MPa. PA12 from the printer maker's sheet, at room temperature
MATERIAL = {"aluminium": (69e3, 0.33), "nylon": (1.7e3, 0.39)}
# mm, the largest element edge. With 3 mm the X4 plate comes out 0.5 % softer: fine enough
SIZE = 4.0


def mesh(solid: cq.Workplane, folder: Path) -> tuple[dict[int, np.ndarray], list[list[int]]]:
    step, out = folder / "plate.step", folder / "plate.inp"
    cq.exporters.export(solid, str(step))
    # SecondOrderLinear keeps the elements' edges straight: on the small holes curved ones turn inside out.
    subprocess.run(["gmsh", "-3", "-order", "2", "-setnumber", "Mesh.SecondOrderLinear", "1", "-clmax", str(SIZE),
                    "-clmin", "1.5", "-format", "inp",
                    "-o", str(out), str(step)], check=True, capture_output=True, timeout=300)
    nodes, tets, mode = {}, [], ""
    for line in out.read_text().splitlines():
        if line.startswith("*"):
            words = line.replace(" ", "").upper()
            mode = "node" if words.startswith("*NODE") else "tet" if "TYPE=C3D10" in words else ""
        elif mode == "node":
            number, *xyz = line.split(",")
            nodes[int(number)] = np.array([float(v) for v in xyz])
        elif mode == "tet":
            tets.append([int(v) for v in line.split(",") if v.strip()])
    return nodes, tets


def solve(name: str, folder: Path) -> dict[str, tuple[float, float]]:
    """{material: (N·m/rad about the drive axis, N·m/rad when the drive is tilted)}"""
    drive = DRIVES[name]
    nodes, tets = mesh(m.drive_plate(name).solid, folder)
    used = {n for tet in tets for n in tet[1:]}
    twist = m.turned(m.TWIST[name])
    clamps = [_place(twist, (x, y, 0.0)) for x, y in drive.housing_screws.points()]
    corners = [(sx * m.RIM, sy * m.RIM) for sx in (-1, 1) for sy in (-1, 1)]

    def near(at, centres, radius: float) -> bool:
        return any(math.hypot(at[0] - c[0], at[1] - c[1]) <= radius for c in centres)

    foot = WASHER["M6"][0] / 2
    fixed = sorted(n for n in used if near(nodes[n], corners, foot)
                   and (nodes[n][2] < 0.01 or nodes[n][2] > m.PLATE_T - 0.01))
    held = sorted(n for n in used if nodes[n][2] < 0.01 and near(nodes[n], clamps, 3.5))
    top = max(nodes) + 1
    text = ["*NODE, NSET=ALL"] + [f"{n}, {nodes[n][0]:.6f}, {nodes[n][1]:.6f}, {nodes[n][2]:.6f}" for n in sorted(used)]
    text += [f"{top}, 0, 0, 0", f"{top + 1}, 0, 0, 0", "*ELEMENT, TYPE=C3D10, ELSET=PLATE"]
    for tet in tets:
        text.append(", ".join(str(v) for v in tet[:8]) + ",")
        text.append(", ".join(str(v) for v in tet[8:]))
    for label, group in (("FIXED", fixed), ("DRIVE", held)):
        text.append(f"*NSET, NSET={label}")
        text += [", ".join(str(v) for v in group[k:k + 10]) for k in range(0, len(group), 10)]
    out = {}
    for material, (young, poisson) in MATERIAL.items():
        run = [*text, f"*RIGID BODY, NSET=DRIVE, REF NODE={top}, ROT NODE={top + 1}", "*MATERIAL, NAME=M", "*ELASTIC",
               f"{young}, {poisson}", "*SOLID SECTION, ELSET=PLATE, MATERIAL=M", "*BOUNDARY", "FIXED, 1, 3"]
        for direction in (3, 1):        # 1 N·m about the drive axis, then 1 N·m about an axis across it
            run += ["*STEP", "*STATIC", "*CLOAD, OP=NEW", f"{top + 1}, {direction}, 1000.0", "*NODE PRINT, NSET=TURN",
                    "U", "*END STEP"]
        at = run.index("*STEP")
        run[at:at] = ["*NSET, NSET=TURN", str(top + 1)]
        (folder / "run.inp").write_text("\n".join(run) + "\n")
        subprocess.run(["ccx", "-i", "run"], cwd=folder, check=True, capture_output=True, timeout=600)
        rows = [line.split() for line in (folder / "run.dat").read_text().splitlines()
                if line.split()[:1] == [str(top + 1)]]
        about, tilt = abs(float(rows[0][3])), abs(float(rows[1][1]))
        out[material] = (1 / about, 1 / tilt)
    return out


def shape_of(name: str) -> float:
    """A number that changes when the plate changes."""
    return round(m.drive_plate(name).solid.val().Volume(), 1)


def stored() -> dict:
    """The results of the last run."""
    return json.loads(RESULT.read_text())


def outdated() -> list[str]:
    """Plates that are not the ones the last run was made for."""
    return [f"the {name} drive plate has changed since the stiffness run: python -m cad.bench.stiffness"
            for name in DRIVES if abs(stored()[name]["volume_mm3"] - shape_of(name)) > 1.0]


def main() -> None:
    result = {"note": "N·m/rad, calculated by cad/bench/stiffness.py. axis: about the drive axis. "
                      "tilt: about an axis across it."}
    for name in DRIVES:
        with tempfile.TemporaryDirectory() as folder:
            result[name] = {"volume_mm3": shape_of(name),
                            **{material: {"axis": round(a), "tilt": round(t)} for material,
                               (a, t) in solve(name, Path(folder)).items()}}
        print(name, result[name])
    RESULT.write_text(json.dumps(result, indent=1, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
