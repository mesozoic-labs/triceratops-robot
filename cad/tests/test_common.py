# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks of the shared CAD tools. Run from the root of the repository: python -m pytest cad/tests/test_common.py

Most of these tests hand a check something that is wrong. A check that nobody has seen fail proves nothing.
"""

import json
import os
import re
import subprocess
import sys
import zipfile
from collections import Counter
from pathlib import Path

import cadquery as cq
import ezdxf
import numpy as np
import pytest
from matplotlib.axes import Axes
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.common import export, frame  # noqa: E402
from cad.common.assembly import Assembly  # noqa: E402
from cad.common.callouts import _spread, annotate  # noqa: E402
from cad.common.clearance import mesh, smallest_gaps  # noqa: E402
from cad.common.credit import CREDIT  # noqa: E402
from cad.common.drawing import draw  # noqa: E402
from cad.common.drives import DRIVES, X4, cut_housing_mount, cut_hub_mount  # noqa: E402
from cad.common.fasteners import NUT, Screw, nut  # noqa: E402
from cad.common.marking import engrave  # noqa: E402
from cad.common.part import Part  # noqa: E402

ALU, NYLON = "6061-T6 aluminium", "PA12 nylon (MJF)"
HERE = cq.Location()


def plate(t: float = 6.0, *, number: str = "TR-X-001", size: float = 90.0, material: str = ALU) -> Part:
    return Part(number, "Plate", cq.Workplane("XY").rect(size, size).extrude(t), material=material, process="mill")


def on_drive(part: Part, screw: Screw, tag: str = "X4:housing", drive=X4) -> list[str]:
    """What the checks say about a plate that is screwed to a drive."""
    a = Assembly("test")
    a.add("drive", drive)
    a.add("plate", part)
    a.screws("plate", tag, screw)
    return a.check_screws() + a.check_overlaps()


def x4_plate() -> Part:
    part = plate()
    cut_housing_mount(part, X4, HERE, 6.0)          # screw heads sunk by 3.4 mm: 2.6 mm of plate are left under them
    return part


# --- screws -----------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name, screw", [("X4", Screw("M3", 8.0)), ("X6", Screw("M3", 10.0))])
def test_a_plate_that_fits_its_drive_passes(name, screw):
    part = plate()
    cut_housing_mount(part, DRIVES[name], HERE, 6.0)
    assert on_drive(part, screw, f"{name}:housing", DRIVES[name]) == []


@pytest.mark.parametrize("name, screw", [("X4", Screw("M3", 8.0)), ("X6", Screw("M4", 8.0))])
def test_a_flange_that_fits_the_output_passes(name, screw):
    drive, part = DRIVES[name], Part("TR-X-003", "Flange", cq.Workplane("XY").workplane(offset=3).circle(26).extrude(8),
                                     material=ALU, process="turn")
    cut_hub_mount(part, drive, HERE, 3.0, 11.0)
    assert on_drive(part, screw, f"{name}:output", drive) == []


def test_a_mirrored_bolt_circle_is_caught():
    part = plate()
    part.hole((0, 0, 6), "-z", 36.5, 6, through=True)
    for x, y in X4.housing_screws.points():         # the drawing was read from the wrong side
        part.clearance((-x, y, 6), "-z", "M3", 6, head="socket", tag="X4:housing")
    found = on_drive(part, Screw("M3", 8.0))
    assert len([text for text in found if "out of drive" in text]) == 6, found
    assert len([text for text in found if "holds 0.0 mm of thread" in text]) == 6, found


def test_a_missing_hole_is_caught():
    part = plate()
    part.hole((0, 0, 6), "-z", 36.5, 6, through=True)
    a = Assembly("test")
    a.add("drive", X4)
    a.add("plate", part)
    x, y = X4.housing_screws.points()[0]
    a.add("screw", Screw("M3", 10.0), cq.Location(cq.Vector(x, y, 6)))
    assert any("out of plate" in text for text in a.check_screws())


def test_a_screw_that_is_too_long_is_caught():
    found = on_drive(x4_plate(), Screw("M3", 10.0))         # 7.4 mm into a hole of 6 mm
    assert len(found) == 6 and all("out of drive" in text for text in found), found


def test_a_screw_that_is_too_short_is_caught():
    found = on_drive(x4_plate(), Screw("M3", 5.0))          # 2.4 mm of thread for a 3 mm screw
    assert len(found) == 6 and all("holds 2.4 mm of thread in drive, needs 3.0" in text for text in found), found


def test_a_short_screw_in_a_locknut_is_caught():
    def with_nut(length: float) -> list[str]:
        part = plate()
        part.clearance((10, 10, 6), "-z", "M4", 6, tag="nut")
        a = Assembly("test")
        a.add("plate", part)
        a.screws("plate", "nut", Screw("M4", length))
        a.add("nut", nut("M4"), cq.Location(cq.Vector(10, 10, -NUT["M4"][1])))
        return a.check_screws()
    assert with_nut(12.0) == []
    assert len(with_nut(10.0)) == 1                         # ends inside the nylon ring


def test_only_looks_at_the_named_screws():
    a = Assembly("test")
    a.add("drive", X4)
    a.add("plate", x4_plate())
    a.screws("plate", "X4:housing", Screw("M3", 10.0))
    assert len(a.check_screws()) == 6
    assert len(a.check_screws(only=frozenset({"plate/X4:housing/1"}))) == 1


# --- overlaps and gaps ------------------------------------------------------------------------------------------------

def test_parts_that_share_space_are_caught_and_parts_that_touch_are_not():
    a = Assembly("test")
    a.add("one", plate())
    a.add("on top", plate(number="TR-X-002"), cq.Location(cq.Vector(0, 0, 6.0)))
    assert a.check_overlaps() == []
    a.add("sunk in", plate(number="TR-X-003"), cq.Location(cq.Vector(0, 0, 11.9)))
    found = a.check_overlaps()
    assert len(found) == 1 and "on top" in found[0] and "sunk in" in found[0]
    assert a.check_overlaps(only=frozenset({"one"})) == []


def test_gaps_are_measured_right():
    bodies = {"fixed": {"wall": mesh(cq.Workplane("XY").box(10, 10, 10).val())},
              "moving": {"bar": mesh(cq.Workplane("XY").box(20, 2, 2).val())}}

    def place(group, pose):
        out = np.eye(4)
        if group == "moving":
            out[0, 3] = pose[0]
        return out
    gap = smallest_gaps(bodies, place, [("fixed", "moving", [(20.0,), (18.0,), (30.0,)])])["wall", "bar"]
    assert gap.distance == pytest.approx(3.0, abs=1e-3) and gap.pose == (18.0,)
    gap = smallest_gaps(bodies, place, [("fixed", "moving", [(20.0,), (14.0,)])])["wall", "bar"]
    assert gap.overlap == pytest.approx(1.0 * 2 * 2, rel=1e-3) and gap.pose == (14.0,)


# --- the drives and the bought frame parts ----------------------------------------------------------------------------

@pytest.mark.parametrize("name", DRIVES)
def test_every_recorded_hole_of_a_drive_is_really_there(name):
    drive = DRIVES[name]
    solid = drive.solid().val()
    for f in drive.features():
        middle = [a + f.depth / 2 * i for a, i in zip(f.at, f.into)]
        around = [(middle[0] + dx * (f.d / 2 + 0.2), middle[1] + dy * (f.d / 2 + 0.2), middle[2])
                  for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))]
        assert not solid.isInside(cq.Vector(*middle)), f"{name}: no hole at {f.at}"
        assert all(solid.isInside(cq.Vector(*p)) for p in around), f"{name}: the hole at {f.at} is wider than {f.d}"


def test_a_slot_nut_fits_the_profile_and_holds_a_screw():
    part = plate()
    part.clearance((0, 0, 6), "-z", "M8", 6, tag="slot")
    a = Assembly("test")
    a.add("profile", frame.profile(40, 40, 200), cq.Location(cq.Vector(0, 0, -20)))
    a.add("slot nut", frame.slot_nut("M8"))
    a.add("plate", part)
    a.screws("plate", "slot", Screw("M8", 16.0))
    assert a.check_screws() + a.check_overlaps() == []
    a["plate/slot/1"].thing = Screw("M8", 25.0)             # meets the floor of the slot
    a["plate/slot/1"]._shape = None
    assert a.check_overlaps() != []


def test_an_unknown_material_or_process_is_refused():
    with pytest.raises(ValueError, match="unknown material"):
        plate(material="unobtainium")
    with pytest.raises(ValueError, match="process must be"):
        Part("TR-X-001", "Plate", cq.Workplane("XY").box(1, 1, 1), material=ALU, process="forge")


# --- engraved text ----------------------------------------------------------------------------------------------------

def test_engraved_text_is_cut_and_may_not_run_into_a_hole():
    part = plate(number="TR-X-104", material=NYLON)
    part.clearance((0, 0, 6), "-z", "M6", 6)
    before = part.volume_cm3
    engrave(part, "X-104", (-40, -40, 6))
    assert 0.01 < before - part.volume_cm3 < 0.04
    with pytest.raises(ValueError, match="runs into a hole or over an edge"):
        engrave(part, "X-104", (-10, -2, 6))
    with pytest.raises(ValueError, match="runs into a hole or over an edge"):
        engrave(part, "X-104", (35, 30, 6))


# --- drawings ---------------------------------------------------------------------------------------------------------

def sheet(part: Part, folder: Path, monkeypatch) -> tuple[list[tuple[str, ...]], list[str]]:
    """The rows of a drawing's hole table, and every text on the sheet."""
    words: list[str] = []
    real = Axes.text

    def text(self, x, y, s, *more, **how):
        words.append(s)
        return real(self, x, y, s, *more, **how)
    monkeypatch.setattr(Axes, "text", text)
    draw(part, str(folder / "sheet.pdf"), revision="test")
    assert (folder / "sheet.pdf").stat().st_size > 5000
    rows = [tuple(words[i:i + 4]) for i in range(len(words) - 3) if re.fullmatch(r"[A-Z]+\d+", words[i])
            and all(re.fullmatch(r"-?\d+(\.\d+)?", w) for w in words[i + 1:i + 3])]
    return rows, words


def test_the_hole_table_lists_every_hole(tmp_path, monkeypatch):
    part = Part("TR-X-005", "Block", cq.Workplane("XY").box(60, 40, 20), material=ALU, process="mill")
    part.tap((-20, -10, 10), "-z", "M5", 12)
    part.clearance((20, 10, 10), "-z", "M4", 20, head="socket")
    part.clearance((0, -10, 10), "-z", "M3", 20, head="flat")
    part.hole((0, 10, -10), "+z", 6.0, 5, fit="H7", note="dowel")
    part.tap((30, 0, 0), "-x", "M6", 12)
    part.tap((-30, 5, 0), "+x", "M6", 12)
    part.hole((15, -20, 0), "+y", 4.2, 8)
    part.hole((-15, 20, 2), "-y", 4.4, 8)                   # six sides, but a sheet has room for four views
    straight = list(part.features)
    part.hole((0, 0, 10), (0, 0.5, -1), 3.0, 5)
    rows, words = sheet(part, tmp_path, monkeypatch)
    assert len(rows) == len(straight) and len({row[0] for row in rows}) == len(rows)
    for f in straight:
        assert any(row[3].startswith(f.text()) for row in rows), f"{f.text()} is not in the table"
    places = [row[1:] for row in rows]                      # each from the lower left corner of its view
    assert ("10", "10", "M5 × 12 deep") in places
    assert ("45", "10", "Ø4.2 × 8 deep, seen from front (-y), not drawn") in places
    assert ("45", "12", "Ø4.4 × 8 deep, seen from back (+y), not drawn") in places
    assert "1 hole(s) at an angle: see the STEP file" in words
    assert any(CREDIT in w for w in words)


def test_a_long_hole_table_is_complete(tmp_path, monkeypatch):
    part = plate(size=200.0)
    for n in range(80):
        part.hole((-90 + 20 * (n % 10), -90 + 20 * (n // 10), 6), "-z", 4.0 + n % 3, 6, through=True)
    rows, words = sheet(part, tmp_path, monkeypatch)
    assert len(rows) == 80
    assert Counter(row[3] for row in rows) == Counter(f.text() for f in part.features)
    assert "Table continues in the STEP file" not in words


# --- exported files ---------------------------------------------------------------------------------------------------

def test_files_are_written_once_and_go_out_of_date(tmp_path, monkeypatch):
    monkeypatch.setattr(export, "ROOT", tmp_path)

    def parts(x: float = 20.0, material: str = ALU) -> list[Part]:
        one = plate(material=material)
        one.clearance((x, 10, 6), "-z", "M6", 6)
        two = Part("TR-X-002", "Clip", cq.Workplane("XY").box(20, 10, 8), material=NYLON, process="print")
        return [one, two]

    def stale(made: list[Part]) -> list[str]:
        return export.write(made, "demo", check=True, flat=frozenset({"TR-X-001"}))

    assert stale(parts()) == ["machine/demo/TR-X-001", "print/demo/TR-X-002"]
    export.write(parts(), "demo", flat=frozenset({"TR-X-001"}))
    names = {p.name for p in tmp_path.rglob("*") if p.is_file()}
    assert names == {"manifest.json", "TR-X-001_plate.step", "TR-X-001_plate.pdf", "TR-X-001_plate.dxf",
                     "TR-X-002_clip.3mf", "TR-X-002_clip.stl", "TR-X-002_clip.step"}
    assert stale(parts()) == []
    assert stale(parts(x=20.1)) == ["machine/demo/TR-X-001"]                    # a hole that moved by 0.1 mm
    assert stale(parts(material="7075-T6 aluminium")) == ["machine/demo/TR-X-001"]

    step = tmp_path / "machine/demo/TR-X-001_plate.step"
    written = step.stat().st_mtime_ns
    export.write(parts(), "demo", flat=frozenset({"TR-X-001"}))
    assert step.stat().st_mtime_ns == written               # nothing has changed, so nothing is written

    shape = cq.importers.importStep(str(step)).val()        # the file holds the part, holes included
    assert shape.Volume() == pytest.approx(1000 * parts()[0].volume_cm3, rel=1e-6)

    monkeypatch.setattr(export, "FILES_VERSION", export.FILES_VERSION + 1)      # the program writes them in a new way
    assert stale(parts()) == ["machine/demo/TR-X-001", "print/demo/TR-X-002"]
    export.write(parts(), "demo", flat=frozenset({"TR-X-001"}))
    assert stale(parts()) == [] and step.stat().st_mtime_ns > written

    renamed = parts()
    renamed[1].name = "Hook"
    export.write(renamed, "demo", flat=frozenset({"TR-X-001"}))
    assert {p.name for p in tmp_path.glob("print/demo/TR-X-*")} == {"TR-X-002_hook.3mf", "TR-X-002_hook.stl",
                                                                    "TR-X-002_hook.step"}

    export.write(parts()[:1], "demo", flat=frozenset({"TR-X-001"}))
    assert not list(tmp_path.glob("print/demo/TR-X-002*"))  # a part that is no longer made takes its files along
    listed = json.loads((tmp_path / "machine/demo/manifest.json").read_text())["parts"]["TR-X-001"]
    assert listed["quantity"] == 1 and listed["material"] == ALU and listed["size_mm"] == [90.0, 90.0, 6.0]


def test_a_cutting_file_shows_only_what_goes_right_through(tmp_path):
    """A laser cuts every line right through the sheet."""
    part = Part("TR-X-003", "Plate with every kind of hole", cq.Workplane("XY").rect(120, 80).extrude(6)
                .edges("|Z").fillet(6).faces(">Z").edges().chamfer(0.4), material=ALU, process="cut")
    part.clearance((45, 25, 6), "-z", "M5", 6)
    part.clearance((45, -25, 6), "-z", "M5", 6, head="socket", head_depth=4.5)      # deeper than half the sheet
    part.clearance((-45, 25, 6), "-z", "M4", 6, head="flat")
    part.hole((-45, -25, 6), "-z", 5, 5.5)                                          # blind, from above
    part.hole((-30, -25, 0), "+z", 5, 3.8)                                          # blind, from below
    part.tap((0, 25, 6), "-z", "M4", 6, through=True)
    part.tap((0, -25, 6), "-z", "M4", 5)
    part.solid = part.solid.cut(cq.Workplane("XY").slot2D(40, 10).extrude(6))
    export._dxf(part, tmp_path / "p.dxf")
    lines = ezdxf.readfile(tmp_path / "p.dxf").modelspace()
    found = sorted((round(e.dxf.center.x), round(e.dxf.center.y), round(2 * e.dxf.radius, 2)) for e in lines
                   if e.dxftype() == "CIRCLE")
    assert found == [(-45, 25, 4.5), (0, 25, 3.3), (45, -25, 5.5), (45, 25, 5.5)]
    assert sum(e.dxftype() == "ARC" for e in lines) == 4 + 2 and sum(e.dxftype() == "LINE" for e in lines) == 4 + 2


@pytest.mark.parametrize("side", ("+z", "-z"))
@pytest.mark.parametrize("deep", (0.03, 1.5, 3.0, 4.5, 5.97))
def test_a_blind_hole_of_any_depth_stays_out_of_a_cutting_file(tmp_path, side, deep):
    """Pin holes 3 mm deep in a plate of 6 mm once stood in the file, twice each: the program had cut along their floor."""
    part = plate()
    start = 6.0 if side == "-z" else 0.0
    part.hole((20, 20, start), side, 5, deep)
    part.hole((-20, 20, start), side, 5, 6, through=True)
    part.hole((20, -20, start), side, 9, deep)                                      # a step, and a narrow hole below it
    part.hole((20, -20, start), side, 5, 6, through=True)
    export._dxf(part, tmp_path / "p.dxf")
    lines = ezdxf.readfile(tmp_path / "p.dxf").modelspace()
    assert sorted((round(e.dxf.center.x), round(e.dxf.center.y), round(2 * e.dxf.radius, 2)) for e in lines
                  if e.dxftype() == "CIRCLE") == [(-20, 20, 5), (20, -20, 5)]
    assert sum(e.dxftype() == "LINE" for e in lines) == 4


def test_every_kind_of_file_carries_the_credit(tmp_path):
    part = plate()
    for write in (export._step, export._dxf, export._stl, export._3mf):
        write(part, tmp_path / f"p.{write.__name__[1:]}")
    draw(part, str(tmp_path / "p.pdf"), revision="test")
    for name in ("p.step", "p.dxf", "p.stl", "p.pdf"):
        assert CREDIT.encode() in (tmp_path / name).read_bytes(), name
    with zipfile.ZipFile(tmp_path / "p.3mf") as archive:
        assert CREDIT.encode() in archive.read("3D/3dmodel.model")


@pytest.mark.parametrize("small", [False, True])
def test_a_printed_part_is_closed_and_near_the_drawn_one(small, monkeypatch):
    """CadQuery's own mesh lay 0.7 mm beside a ball of this size, the round end of a mold."""
    center = np.array([0.0, 0.0, 15.0])
    bowl = cq.Workplane("XY").box(60, 60, 30).cut(cq.Workplane("XY").sphere(25).translate(tuple(center)))
    part = Part("TR-X-004", "Bowl", bowl, material=NYLON, process="print")
    corners, faces = export.skin(part, small)
    far = np.linalg.norm(corners[faces] - center, axis=2)
    middles = corners[faces[(np.abs(far - 25) < 1e-3).all(axis=1)]].mean(axis=1)
    assert len(middles) > 50 and np.linalg.norm(middles - center, axis=1).min() > 25 - (0.1 if small else 0.07)
    points, triangles = export._triangles(bowl.val(), 0.04, 0.8)
    monkeypatch.setattr(export, "_triangles", lambda *_: (points, triangles[1:]))
    with pytest.raises(RuntimeError, match="not closed"):
        export.skin(part)


# --- labels beside pictures -------------------------------------------------------------------------------------------

def test_labels_do_not_cover_each_other(tmp_path):
    heights = [30.0, 60.0, 30.0]
    tops = _spread([100.0, 101.0, 102.0], heights, 0.0, 400.0, 10.0)
    for (top, high), below in zip(zip(tops, heights), tops[1:]):
        assert below >= top + high + 9.0                    # 10 wanted, half a pixel left over at each end
    assert min(tops) >= 0 and tops[-1] + heights[-1] <= 400

    path = tmp_path / "picture.png"
    Image.new("RGB", (400, 300), "white").save(path)
    notes = [("Left thing", (50, 100, 0)), ("Right thing", (350, 100, 0))]
    annotate(path, lambda at: (at[0], at[1]), notes, margin=200)
    with Image.open(path) as picture:
        assert picture.size == (800, 300)
        rgb = np.asarray(picture.convert("RGB")).astype(int)
    assert tuple(rgb[100, 250]) == (200, 60, 40)            # the dot sits on the named point
    assert (rgb[:, :200].sum(axis=2) < 300).any() and (rgb[:, 600:].sum(axis=2) < 300).any()    # letters on both sides


# --- the README -------------------------------------------------------------------------------------------------------

def test_the_first_part_in_the_readme_works(tmp_path):
    text = (ROOT / "cad/README.md").read_text()
    program = re.search(r"```python\n(.*?)```", text, re.S)[1]
    prints, complains = re.findall(r"```text\n(.*?)```", text, re.S)

    def run(source: str) -> str:
        (tmp_path / "first_part.py").write_text(source)
        done = subprocess.run([sys.executable, "first_part.py"], cwd=tmp_path, capture_output=True, text=True,
                              env={**os.environ, "PYTHONPATH": str(ROOT)})
        assert done.returncode == 0, done.stderr
        return done.stdout
    assert run(program) == prints
    assert (tmp_path / "test_plate.pdf").exists() and (tmp_path / "test_plate.step").exists()
    assert complains in run(program.replace("THICKNESS = 6.0", "THICKNESS = 10.0"))
