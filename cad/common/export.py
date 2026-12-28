# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Writes the files a workshop or a print service needs, and remembers what they were made from.

machine/<set>/  STEP and PDF drawing for each machined part, DXF too for flat ones
print/<set>/    3MF and STL for each printed part
A `manifest.json` in each folder lists every part with material, quantity, size, mass and a fingerprint of its shape and
holes. Files are only written again when that changes, or when this program writes them in a new way (FILES_VERSION), so
a rebuild does not touch parts that stayed the same.
Every file names its part, the author, the source and the license, so that the credit stays with a part that is passed on.
"""

from __future__ import annotations

import hashlib
import json
import re
import zipfile
from pathlib import Path
from xml.sax.saxutils import escape

import cadquery as cq
import ezdxf
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_Orientation
from OCP.TopLoc import TopLoc_Location

from robot.definition import ROOT, load

from .credit import AUTHOR, CREDIT, LICENSE, ORGANIZATION, SOURCE
from .drawing import draw
from .part import Part, bounds


FILES_VERSION = 2                   # count up when the files of an unchanged part would look different


def signature(part: Part) -> str:
    """Changes when a hole's size, the material, the quantity or a note changes."""
    text = json.dumps([len(part.solid.val().Faces()), [f.text() for f in part.features], part.name, part.material,
                       part.process, part.finish, part.stock, part.quantity, list(part.notes)])
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def shape_figures(part: Part) -> list[float]:
    """Changes when the shape changes or a hole moves. Compared with a tolerance: computers differ in the last digits."""
    shape = part.solid.val() if len(part.solid.vals()) == 1 else cq.Compound.makeCompound(part.solid.vals())
    box, centre = bounds(shape), shape.centerOfMass(shape)
    holes = [sum((i + 1) * f.at[k] for i, f in enumerate(part.features)) for k in range(3)]
    return [round(x, 3) for x in (shape.Volume(), shape.Area(), box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax,
                                  *centre.toTuple(), *holes)]


def unchanged(old: dict, new: dict) -> bool:
    a, b = old.get("shape", []), new["shape"]
    return old.get("signature") == new["signature"] and len(a) == len(b) and all(
        abs(x - y) <= 0.006 + 1e-6 * abs(x) for x, y in zip(a, b))


def slug(part: Part) -> str:
    return f"{part.number}_{re.sub(r'[^a-z0-9]+', '_', part.name.lower()).strip('_')}"


def _shared(text: str) -> str:
    """The same STEP file with every direction, point and vector written once. Engraved letters repeat most of them."""
    for kind in ("DIRECTION", "CARTESIAN_POINT", "VECTOR"):
        first: dict[str, str] = {}
        same: dict[str, str] = {}

        def once(found: re.Match, first=first, same=same) -> str:
            same[found[1]] = first.setdefault(found[2], found[1])
            return found[0] if same[found[1]] == found[1] else ""
        text = re.sub(rf"#(\d+) = ({kind}\([^;]*\));\n", once, text)
        text = re.sub(r"#(\d+)", lambda found, same=same: "#" + same.get(found[1], found[1]), text)
    return text


def _step(part: Part, path: Path, small: bool = False) -> None:
    cq.exporters.export(part.solid, str(path), opt={"write_pcurves": False} if small else None)
    text = _shared(path.read_text()) if small else path.read_text()

    def quoted(words: str) -> str:
        return "'" + words.encode("ascii", "replace").decode().replace("'", "''") + "'"
    header = (f"FILE_DESCRIPTION(({quoted(CREDIT)},\n  {quoted(SOURCE)},\n  {quoted('License ' + LICENSE)}),'2;1');\n"
              f"FILE_NAME({quoted(part.number)},'2026-01-01T00:00:00',\n  ({quoted(AUTHOR)}),({quoted(ORGANIZATION)}),"
              "'Open CASCADE','CadQuery','');\n")            # a fixed date: no false changes in git
    text, changed = re.subn(r"FILE_DESCRIPTION\(.*?(?=FILE_SCHEMA)", lambda _: header, text, count=1, flags=re.S)
    name = quoted(f"{part.number} {part.name}")
    text, named = re.subn(r"'Open CASCADE STEP translator [^']*'", lambda _: name, text)
    if changed != 1 or not named:
        raise RuntimeError(f"{part.number}: the STEP writer has changed, the credit could not be put in")
    path.write_text(text)


def see_through(solid: cq.Workplane) -> cq.Workplane:
    """The flat part as light sees it from +z: its outline, and only the openings that go right through.

    A laser cuts every line of a DXF right through the sheet. A blind hole must not be in it, and of a hole with a
    counterbore only the narrow part.
    The part is cut between its steps and never at one: a cut along the floor of a blind hole returns that floor as a
    piece of its own, and its rim would be cut out."""
    box = bounds(solid.val())
    ends = (box.zmin + 0.004 * box.zlen, box.zmax - 0.004 * box.zlen)
    steps = sorted({ends[0], *(z for z in (f.Center().z for f in solid.faces("|Z").vals()) if ends[0] < z < ends[1]), ends[1]})
    faces = []
    for z in (*ends, *((low + high) / 2 for low, high in zip(steps, steps[1:]) if high - low > 0.01)):
        faces += [face.translate(cq.Vector(0, 0, -z)) for face in solid.section(z).faces().vals()]
    whole = faces[0].fuse(*faces[1:]).clean().Faces()
    if len(whole) != len(solid.solids().vals()):
        raise RuntimeError(f"the cutting file would show {len(whole)} pieces: a line inside the part would cut it apart")
    return cq.Workplane(obj=cq.Compound.makeCompound(whole))


def _dxf(part: Part, path: Path) -> None:
    cq.exporters.exportDXF(see_through(part.solid), str(path))
    drawing = ezdxf.readfile(path)
    for name, text in (("Part", f"{part.number} {part.name}"), ("Credit", CREDIT), ("Source", SOURCE), ("License", LICENSE)):
        drawing.header.custom_vars.append(name, text)
    drawing.saveas(path)


def _triangles(shape: cq.Shape, near: float, turn: float) -> tuple[list[tuple], list[tuple[int, int, int]]]:
    """OpenCASCADE's mesh of each face. CadQuery's own `tessellate` measures its tolerance in shares of an edge: at the
    round end of a mold that was 0.7 mm."""
    shape = shape.copy()                                        # the model keeps no mesh of ours
    BRepMesh_IncrementalMesh(shape.wrapped, near, False, turn)
    points: list[tuple] = []
    triangles: list[tuple[int, int, int]] = []
    for face in shape.Faces():
        place = TopLoc_Location()
        net = BRep_Tool.Triangulation_s(face.wrapped, place)
        first, back = len(points) - 1, face.wrapped.Orientation() == TopAbs_Orientation.TopAbs_REVERSED
        points += [net.Node(i + 1).Transformed(place.Transformation()).Coord() for i in range(net.NbNodes())]
        for i in range(net.NbTriangles()):
            a, b, c = net.Triangle(i + 1).Get()
            triangles.append((first + a, first + c, first + b) if back else (first + a, first + b, first + c))
    return points, triangles


def skin(part: Part, small: bool = False) -> tuple[np.ndarray, np.ndarray]:
    """Corners (mm) and triangles of the printed part, within 0.07 mm, or 0.1 mm if small. Each edge belongs to exactly
    two triangles.

    Where a rounding ends in a tip, two faces lay the same thin triangles back to back. Those go: a print service that
    checks its files would call them an error."""
    points, triangles = _triangles(part.solid.val(), *((0.06, 0.8) if small else (0.03, 0.2)))
    corners, number = np.unique(np.round(points, 4) + 0.0, axis=0, return_inverse=True)
    left: dict[tuple[int, ...], list[int]] = {}
    for triangle in number.reshape(-1)[np.array(triangles)].tolist():
        key = tuple(sorted(triangle))
        if len(set(key)) == 3 and left.pop(key, None) is None:
            left[key] = triangle
    faces = np.array(list(left.values()))
    ways = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    there, back = ({tuple(way) for way in side.tolist()} for side in (ways, ways[:, ::-1]))
    if len(there) != len(ways) or there != back:
        raise RuntimeError(f"{part.number}: the mesh for the printer is not closed")
    used, faces = np.unique(faces, return_inverse=True)
    return corners[used], faces.reshape(-1, 3)


def _3mf(part: Part, path: Path, small: bool = False) -> None:
    cq.exporters.export(part.solid, str(path), tolerance=1.0, angularTolerance=1.0)     # its mesh is replaced below
    with zipfile.ZipFile(path) as archive:
        files = {name: archive.read(name) for name in archive.namelist()}
    model = files["3D/3dmodel.model"].decode()
    corners, faces = skin(part, small)
    rows = {"vertices": [f'<vertex x="{x}" y="{y}" z="{z}"/>' for x, y, z in corners.tolist()],
            "triangles": [f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in faces.tolist()]}
    for tag, lines in rows.items():
        model, found = re.subn(rf"<{tag}>.*?</{tag}>", f"<{tag}>{''.join(lines)}</{tag}>", model, flags=re.S)
        if found != 1:
            raise RuntimeError(f"{part.number}: the 3MF writer has changed, the mesh could not be put in")
    facts = {"Title": f"{part.number} {part.name}", "Designer": f"{AUTHOR}, {ORGANIZATION}", "Copyright": f"{CREDIT}. {SOURCE}",
             "LicenseTerms": LICENSE}
    model = re.sub(r'<metadata name="CreationDate">[^<]*</metadata>', "".join(
        f'<metadata name="{name}">{escape(text)}</metadata>' for name, text in facts.items()), model, count=1)
    # CadQuery counts its objects from 0, the 3MF standard from 1.
    model = re.sub(r'\b((?:object )?id|objectid)="(\d+)"', lambda m: f'{m[1]}="{int(m[2]) + 1}"', model)
    if CREDIT not in model:
        raise RuntimeError(f"{part.number}: the 3MF writer has changed, the credit could not be put in")
    files["3D/3dmodel.model"] = model.encode()
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        for name, data in files.items():
            archive.writestr(zipfile.ZipInfo(name, (2026, 1, 1, 0, 0, 0)), data, zipfile.ZIP_DEFLATED)


def _stl(part: Part, path: Path, small: bool = False) -> None:
    corners, faces = skin(part, small)
    rows = np.zeros(len(faces), dtype=[("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("nothing", "<u2")])
    a, b, c = (corners[faces[:, i]] for i in range(3))
    square = np.cross(b - a, c - a)
    rows["normal"] = square / np.maximum(np.linalg.norm(square, axis=1, keepdims=True), 1e-30)
    rows["corners"] = np.stack([a, b, c], 1)
    head = f"{part.number} {CREDIT} {LICENSE}".encode()[:80].ljust(80, b" ")
    path.write_bytes(head + np.uint32(len(faces)).tobytes() + rows.tobytes())


def write(parts: list[Part], group: str, *, check: bool = False, flat: frozenset[str] = frozenset(),
          views: dict[str, tuple[str, ...]] | None = None, packed: bool = False,
          small: frozenset[str] = frozenset()) -> list[str]:
    """Writes the files of every part. With check=True it only reports what is out of date.

    flat: numbers of the parts that also get a DXF. views: extra drawing views by part number. packed: see drawing.draw.
    small: parts with a lot of engraved text. Their files take a third of the room: small arcs get fewer corners, and
    the STEP file writes each point once and leaves out the curves that every program can work out again.
    """
    revision = load()["design_revision"]
    stale = []
    for folder, chosen in (("machine", [p for p in parts if p.process != "print"]),
                           ("print", [p for p in parts if p.process == "print"])):
        target = ROOT / folder / group
        manifest_path = target / "manifest.json"
        old = json.loads(manifest_path.read_text()) if manifest_path.exists() else {"parts": {}}
        new: dict = {"design_revision": revision, "files_version": FILES_VERSION, "parts": {}}
        for part in chosen:
            files = [f"{slug(part)}.step", f"{slug(part)}.pdf"] + ([f"{slug(part)}.dxf"] if part.number in flat else [])
            if part.process == "print":
                files = [f"{slug(part)}.3mf", f"{slug(part)}.stl", f"{slug(part)}.step"]
            box = bounds(part.solid.val())
            new["parts"][part.number] = {
                "name": part.name, "material": part.material, "process": part.process, "quantity": part.quantity,
                "finish": part.finish, "stock": part.stock, "notes": list(part.notes),
                "size_mm": [round(box.xlen, 1), round(box.ylen, 1), round(box.zlen, 1)],
                "volume_cm3": round(part.volume_cm3, 2), "mass_g": round(part.mass_kg * 1000, 1), "files": files,
                "signature": signature(part), "shape": shape_figures(part)}
            current = unchanged(old["parts"].get(part.number, {}), new["parts"][part.number]) and all(
                (target / f).exists() for f in files)
            if current and old.get("design_revision") == revision and old.get("files_version") == FILES_VERSION:
                continue
            if check:
                stale.append(f"{folder}/{group}/{part.number}")
                continue
            target.mkdir(parents=True, exist_ok=True)
            for name in set(old["parts"].get(part.number, {}).get("files", ())) - set(files):       # its old name
                (target / name).unlink(missing_ok=True)
            for name in files:
                path = target / name
                if name.endswith(".pdf"):
                    draw(part, str(path), revision=revision, extra_views=(views or {}).get(part.number, ()),
                         flat=part.number in flat, packed=packed)
                elif name.endswith(".dxf"):
                    _dxf(part, path)
                else:
                    {".step": _step, ".3mf": _3mf, ".stl": _stl}[path.suffix](part, path, part.number in small)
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
