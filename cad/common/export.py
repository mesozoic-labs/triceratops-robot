"""Writes the files a workshop or a print service needs, and remembers what they were made from.

machine/<set>/  STEP and PDF drawing for each machined part, DXF too for flat ones
print/<set>/    3MF and STL for each printed part
A `manifest.json` in each folder lists every part with material, quantity, size, mass and a signature of its shape. Files
are only written again when the signature changes, so a rebuild does not touch parts that stayed the same.
"""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

import cadquery as cq

from robot.definition import ROOT, load

from .drawing import draw
from .part import Part


def signature(part: Part) -> str:
    """Changes when the shape, a hole, the material or the notes change."""
    shape = part.solid.val() if len(part.solid.vals()) == 1 else cq.Compound.makeCompound(part.solid.vals())
    box, centre = shape.BoundingBox(), shape.centerOfMass(shape)
    figures = [shape.Volume(), shape.Area(), *(box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax), *centre.toTuple()]
    text = json.dumps([[f"{x:.2f}" for x in figures], len(shape.Faces()), [f.text() for f in part.features],
                       [[f"{c:.2f}" for c in (*f.at, *f.into)] for f in part.features], part.name, part.material,
                       part.process, part.finish, part.stock, part.quantity, list(part.notes)])
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def slug(part: Part) -> str:
    return f"{part.number}_{re.sub(r'[^a-z0-9]+', '_', part.name.lower()).strip('_')}"


def _step(part: Part, path: Path) -> None:
    cq.exporters.export(part.solid, str(path))
    text = path.read_text()
    text = re.sub(r"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d'", "'2026-01-01T00:00:00'", text)       # no false changes in git
    path.write_text(text.replace("Open CASCADE Shape Model", part.number))


def _dxf(part: Part, path: Path) -> None:
    """The outline and through holes of a flat part, seen from +z."""
    box = part.solid.val().BoundingBox()
    middle = part.solid.section((box.zmin + box.zmax) / 2)
    cq.exporters.exportDXF(middle.translate((0, 0, -(box.zmin + box.zmax) / 2)), str(path))


def write(parts: list[Part], group: str, *, check: bool = False, flat: frozenset[str] = frozenset(),
          views: dict[str, tuple[str, ...]] | None = None) -> list[str]:
    """Writes the files of every part. With check=True it only reports what is out of date.

    flat: numbers of the parts that also get a DXF. views: extra drawing views by part number.
    """
    revision = load()["design_revision"]
    stale = []
    for folder, chosen in (("machine", [p for p in parts if p.process != "print"]),
                           ("print", [p for p in parts if p.process == "print"])):
        target = ROOT / folder / group
        manifest_path = target / "manifest.json"
        old = json.loads(manifest_path.read_text()) if manifest_path.exists() else {"parts": {}}
        new: dict = {"design_revision": revision, "parts": {}}
        for part in chosen:
            sign = signature(part)
            files = [f"{slug(part)}.step", f"{slug(part)}.pdf"] + ([f"{slug(part)}.dxf"] if part.number in flat else [])
            if part.process == "print":
                files = [f"{slug(part)}.3mf", f"{slug(part)}.stl", f"{slug(part)}.step"]
            box = part.solid.val().BoundingBox()
            new["parts"][part.number] = {
                "name": part.name, "material": part.material, "process": part.process, "quantity": part.quantity,
                "finish": part.finish, "stock": part.stock, "notes": list(part.notes),
                "size_mm": [round(box.xlen, 1), round(box.ylen, 1), round(box.zlen, 1)],
                "volume_cm3": round(part.volume_cm3, 2), "mass_g": round(part.mass_kg * 1000, 1), "files": files,
                "signature": sign}
            current = old["parts"].get(part.number, {}).get("signature") == sign and all((target / f).exists() for f in files)
            if current and old.get("design_revision") == revision:
                continue
            if check:
                stale.append(f"{folder}/{group}/{part.number}")
                continue
            target.mkdir(parents=True, exist_ok=True)
            for name in files:
                path = target / name
                if name.endswith(".step"):
                    _step(part, path)
                elif name.endswith(".pdf"):
                    draw(part, str(path), revision=revision, extra_views=(views or {}).get(part.number, ()))
                elif name.endswith(".dxf"):
                    _dxf(part, path)
                else:
                    cq.exporters.export(part.solid, str(path), tolerance=0.03, angularTolerance=0.1)
        gone = set(old["parts"]) - set(new["parts"])
        if check:
            stale += [f"{folder}/{group}/{n} is no longer made" for n in gone]
        elif chosen or old["parts"]:
            for n in gone:
                for name in old["parts"][n]["files"]:
                    (target / name).unlink(missing_ok=True)
            target.mkdir(parents=True, exist_ok=True)
            manifest_path.write_text(json.dumps(new, indent=2, ensure_ascii=False) + "\n")
    return stale
