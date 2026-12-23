"""Checks of the motor bench. Run from the root of the repository: python -m pytest cad/tests/test_bench.py

It takes about half a minute, most of it for the check that puts all four setups together with both drives.
"""

import json
import math
import re
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cadquery as cq
import ezdxf
import ezdxf.bbox
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.bench import build, calc, check  # noqa: E402
from cad.bench import model as m  # noqa: E402
from cad.common import frame as fr  # noqa: E402
from cad.common.part import bounds  # noqa: E402


@pytest.fixture(scope="module", autouse=True)
def long_check():
    """The long check works in two processes of its own. It starts first and is asked last, to save the waiting."""
    with ThreadPoolExecutor(1) as thread:
        yield thread.submit(check.run)


def test_files_are_up_to_date():
    assert build.files(only_check=True) == []


def test_no_file_is_left_over_from_an_older_part():
    for folder in (ROOT / "machine/bench", ROOT / "print/bench"):
        parts = json.loads((folder / "manifest.json").read_text())["parts"].values()
        assert {p.name for p in folder.iterdir()} == {"manifest.json"}.union(*(part["files"] for part in parts))


def test_the_cutting_files_show_no_blind_hole():
    """A laser cuts every line of a DXF right through the sheet."""
    for part in m.made_parts():
        if part.number not in m.FLAT:
            continue
        name = json.loads((ROOT / "machine/bench/manifest.json").read_text())["parts"][part.number]["files"][2]
        lines = ezdxf.readfile(ROOT / "machine/bench" / name).modelspace()
        # the file has an origin of its own, so both are measured from the lower left corner
        corner, box = ezdxf.bbox.extents(lines).extmin, bounds(part.solid.val())
        drawn = [(e.dxf.center.x - corner.x, e.dxf.center.y - corner.y, 2 * e.dxf.radius) for e in lines
                 if e.dxftype() == "CIRCLE" and 2 * e.dxf.radius not in (m.DISC_D, m.FACE_D)]
        holes = [(f.at[0] - box.xmin, f.at[1] - box.ymin, f.cut_d) for f in part.features if f.through]
        assert sorted(drawn) == [pytest.approx(h, abs=0.01) for h in sorted(holes)], name


# --- wrong benches ----------------------------------------------------------------------------------------------------

def move(a, name: str, *, by=(0.0, 0.0, 0.0), turn: float = 0.0) -> None:
    """Moves one thing in its own frame, and turns it about its own z axis."""
    a[name].loc = a[name].loc * cq.Location(cq.Vector(*by), cq.Vector(0, 0, 1), turn)
    a[name]._shape = None


def swap(a, name: str, thing) -> None:
    a[name].thing, a[name]._shape = thing, None


def test_a_drive_that_is_turned_on_its_plate_is_caught():
    a = m.setup("A", hood=False)
    screws = frozenset(i.name for i in a.items if i.name.startswith("back plate/housing"))
    assert len([n for n in screws if "washer" not in n]) == 6 and a.check_screws(only=screws) == []
    move(a, "back drive", turn=10.0)
    assert len([text for text in a.check_screws(only=screws) if "of thread" in text]) == 6


def test_a_set_screw_that_is_too_short_is_caught():
    a = m.setup("A", hood=False)
    assert check.threads(a) == []
    studs = [i.name for i in a.items if isinstance(i.thing, fr.SetScrew)]
    assert len(studs) == 8                                  # four insulators at each station
    swap(a, studs[0], fr.SetScrew("M6", 10.0))
    found = check.threads(a)
    assert len(found) == 1 and found[0].startswith(studs[0])


def test_a_rod_end_that_is_not_screwed_in_far_enough_is_caught():
    a = m.setup("C", "X6", hood=False)
    ends = [i.name for i in a.items if getattr(i.thing, "id", "").startswith("ROD-END")]
    assert len(ends) == 2 and check.threads(a) == []
    move(a, ends[0], by=(0.0, 0.0, 4.0))
    assert any(ends[0] in text for text in check.threads(a))


def test_a_disc_that_grazes_the_rail_is_caught():
    a = m.setup("B", hood=False)
    assert check.turning_room(a, frozenset({"disc"})) == []
    move(a, "disc", by=(0.0, 0.0, -15.0))                   # 0.2 mm of air to the back rail are left
    assert any("rail" in text for text in check.turning_room(a, frozenset({"disc"})))


def test_a_disc_that_reaches_out_of_the_hood_is_caught():
    a = m.setup("B", hood=False)
    assert check.hood_encloses(a) == []
    move(a, "disc", by=(0.0, 0.0, 200.0))
    assert check.hood_encloses(a) != []


def test_an_overloaded_bench_is_caught(monkeypatch):
    assert check.numbers() == []
    monkeypatch.setitem(calc.PEAK, "X6", 120.0)
    assert any("factor" in text for text in check.numbers())


# --- what other people read -------------------------------------------------------------------------------------------

def test_the_test_programs_get_the_right_numbers():
    data = json.loads((ROOT / "cad/bench/constants.json").read_text())
    assert data == json.loads(json.dumps(calc.constants()))
    assert data["lever"] == {"X4": 0.110, "X6": 0.180}
    # the disc's inertia once more, from the solid itself: mm5 of volume times kg/mm3
    solid = m.disc().solid.val()
    about_z = cq.Shape.matrixOfInertia(solid)[2][2] * 7.85e-6 * 1e-6
    assert data["disc"]["inertia"] == pytest.approx(about_z, rel=0.005)
    assert data["inertia"]["disc_with_screws"] == pytest.approx(about_z + 6 * 0.0095 * 0.032 ** 2, rel=0.005)


@pytest.mark.skipif(not build.GUIDE.exists(), reason="the chapter about the bench is gone")
def test_the_guide_names_the_sizes_of_the_model():
    """The chapter is written by hand, except for its tables. These numbers in it come from the model."""
    text = re.sub(r"\s+", " ", build.GUIDE.read_text())
    side, rail, post = m.SIDE[2], m.RAIL[2], m.POST[2]
    rod_end, cell = fr.ROD_END["M8"], 76.2
    lengths = {
        f"back rail: {m.SIDE_Y[1] - m.RAIL[0]:.0f} mm on both sides": "back rail to the back ends",
        f"Between the two rails: {m.GAP:.0f} mm": "gap",
        f"Each is {math.hypot(rail + 2 * m.SIDE[0], side):.0f} mm": "diagonal",
        f"Set {2 * m.POST_X - m.POST[0]:.0f} mm between the posts, and "
        f"{rail / 2 - m.POST_X - m.POST[0] / 2:.0f} mm from each post": "posts",
        f"until **{m.STUD_OUT:.0f} mm** stick out of the post": "set screw of an insulator",
        f"upper ones is {post - m.AXIS_H - m.RIM:.0f} mm below the top": "upper insulators",
        f"ones is {m.AXIS_H - m.RIM:.0f} mm above the rail": "lower insulators",
        f"Stop when {m.DOWEL_PROUD:.0f} mm still stands out": "dowels, front",
        f"{m.DOWEL_L - m.DOWEL_PROUD - m.PLATE_T:.0f} mm stick out on the flat side": "dowels, back",
        f"back wall is {m.SIDE_Y[1] - m.HOOD_Y[1] - m.PC:.0f} mm in front of": "hood",
        f"About {m.HOOD_STUD - fr.SLOT_FLOOR:.0f} mm stick out": "stud of the hood",
        f"plate is {m.STOP_Y - m.SIDE_Y[0]:.0f} mm from the front end": "stop button",
        f"plate is {m.SIDE_Y[1] - m.SWITCH_Y:.0f} mm from the back end": "guard switch",
        f"side member, {m.SIDE_Y[1] - m.EARTH_Y:.0f} mm from its back end": "earth screw",
        f"screw in the arm: {rail / 2 - m.ARM['X4']:.0f} mm from the right end of the rail for the "
        f"{m.ARM['X4']:.0f} mm hole, {rail / 2 - m.ARM['X6']:.0f} mm for the {m.ARM['X6']:.0f} mm hole": "load line",
        f"must be {m.AXIS_H:.0f} mm above the rail": "arm level",
        f"arm by {math.degrees(1.25 / m.ARM['X4']):.2f}° on": "one turn of a rod end",
        f"gives {m.disc().mass_kg:.2f} kg, {m.DISC_D / 1000:.3f} m and 0.0163 m, which makes "
        f"{calc.disc_formula()[1]:.4f} kg·m²": "disc",
        "Tighten the six screws crosswise to 0.6 N·m, then to **1.2 N·m**": "flange",
    }
    missing = [f"{what}: {words!r}" for words, what in lengths.items() if words not in text.replace("**Stop", "Stop")]
    assert not missing, "\n".join(missing)
    # 140 mm between the balls: enough thread of both rod ends in the cell, and the arm stands level
    balls = float(re.search(r"balls are (\d+) mm apart", text)[1])
    assert (cell + 2 * rod_end["length"] - balls) / 2 == pytest.approx(10.1, abs=0.1)


@pytest.mark.skipif(not build.GUIDE.exists(), reason="the chapter about the bench is gone")
def test_every_part_and_picture_in_the_guide_exists():
    text, bill = build.GUIDE.read_text(), m.bill()
    assert set(re.findall(r"TR-B-\d+", text)) <= set(bill["made"])
    for link in re.findall(r"\]\((?!http)([^)#]+)", text):
        if not link.startswith(("05-", "09-")):             # chapters that other people write
            assert (build.GUIDE.parent / link).exists(), link


def test_the_bill_holds_what_the_specification_asks_for():
    bought = m.bill()["bought"]
    for start in ("PROFILE-S8-40x40x600", "PROFILE-S8-80x40x480", "PROFILE-S8-40x40x200", "BRACKET-", "SLOTNUT-S8-M8",
                  "SLOTNUT-S8-M6", "LOADCELL-S-50KG", "ROD-END-M8", "RMD-X4", "RMD-X6", "CLAMP-"):
        found = [entry for key, entry in bought.items() if key.startswith(start)]
        assert found and all(e["quantity"] > 0 and e["text"] and e["where"] for e in found), start
    assert bought["RMD-X4-P36-36-E-L"]["quantity"] == 3 and bought["RMD-X6-P20-60-E"]["quantity"] == 1


def test_everything_fits_turns_freely_and_is_strong_enough(long_check):
    assert long_check.result() == []
