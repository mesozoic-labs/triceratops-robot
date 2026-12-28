# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks of the leg's stand. Run from the root of the repository: python -m pytest cad/tests/test_stand.py

It takes under a minute on a computer that has nothing else to do. `python -m cad.stand.build --check` does more: it
also puts the stand together with inch wood and with other load cells.
"""

import json
import math
import re
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cadquery as cq
import manifold3d
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.common import frame as fr  # noqa: E402
from cad.common.clearance import mesh  # noqa: E402
from cad.common.fasteners import Screw  # noqa: E402
from cad.leg import layout as leg  # noqa: E402
from cad.rig import calc as rig  # noqa: E402
from cad.rig.bought import METRIC  # noqa: E402
from cad.rig.model import BOARD  # noqa: E402
from cad.stand import build, calc, check, frame, hit, prices, reach  # noqa: E402
from cad.stand import model as m  # noqa: E402
from robot.definition import load  # noqa: E402

README, GUIDE = ROOT / "cad/stand/README.md", ROOT / "cad/stand/BUILD.md"
PICTURES = ROOT / "docs/guide/images/stand"
# Chapters that other people write. A link to one of them may point to a file that is not there yet.
OTHERS = ("10-", "11-", "13-")


@pytest.fixture(scope="module", autouse=True)
def long_check():
    """The long checks work in two processes of their own. They start first and are asked last, to save the waiting."""
    with ThreadPoolExecutor(1) as thread:
        yield thread.submit(check.run, ("setups", "keys", "numbers"))


def plain(path: Path) -> str:
    return re.sub(r"\s+", " ", path.read_text())


def missing(numbers: dict[str, str], path: Path) -> str:
    """Which of these sentences, whose numbers come from the model, do not stand on the page."""
    text = plain(path)
    return "\n".join(f"{path.name}, {what}: {words!r}" for words, what in numbers.items() if words not in text)


# --- files ------------------------------------------------------------------------------------------------------------

def test_files_are_up_to_date():
    assert build.files(only_check=True) == []


def test_no_file_is_left_over_from_an_older_part():
    folder = ROOT / "machine/stand"
    parts = json.loads((folder / "manifest.json").read_text())["parts"]
    assert set(parts) == {p.number for p in m.made_parts()}
    assert {p.name for p in folder.iterdir()} == {"manifest.json"}.union(*(part["files"] for part in parts.values()))


def test_the_leg_was_moved_on_this_stand(monkeypatch):
    assert reach.problems() == []
    monkeypatch.setattr(m, "GUARD_Y", m.GUARD_Y - 5.0)
    assert any("another stand" in text for text in reach.stale())


# --- wrong stands -----------------------------------------------------------------------------------------------------

@pytest.fixture
def stand():
    """A setup whose parts may be spoiled: the real ones are shared by all setups."""
    def make(letter: str, *names: str, **more):
        a = m.setup(letter, **more)
        a.items = [type(i)(i.name, i.thing, i.loc, i.group, i.step) for i in a.items
                   if not names or i.name.startswith(names)]
        return a
    return make


def move(a, name: str, by: tuple[float, float, float]) -> None:
    a[name].loc = cq.Location(cq.Vector(*by)) * a[name].loc
    a[name]._shape = None


def test_a_wrong_screw_is_caught(stand):
    a, name = stand("A", "post toe", "rail toe", "board", "stud"), "post toe foot guard side/screw0"
    assert check.fits(a) == []
    for long in (12, 25):               # too short for the slot nut, and too long for the slot
        a[name].thing, a[name]._shape = Screw("M8", long, grade="8.8"), None
        assert any(name in text for text in check.fits(a)), long


def test_a_stop_that_hangs_too_high_is_caught(stand):
    a = stand("A", "post", "bar", "stop")
    assert a.check_overlaps() == []
    for name in ("stop beam", "stop block 0", "stop block 1"):
        move(a, name, (0.0, 0.0, 3.0))
    assert any("stop block" in text and "hanger" in text for text in a.check_overlaps())


def test_a_screw_that_no_key_reaches_is_caught(stand):
    a = stand("A", "post heel", "bar heel hanger lower", "stop")
    steps = range(m.STEP["carriage"], m.STEP["carriage"] + 1)
    assert check.reachable(a, steps) == []
    for name in ("stop beam", "stop block 0", "stop block 1"):      # a stop that hangs there too early and too high
        a[name].step = m.STEP["posts"]
        move(a, name, (0.0, 0.0, 30.0))
    assert any("bar heel hanger lower/screw1" in text for text in check.reachable(a, steps))


def test_a_stud_that_is_too_short_is_caught(stand):
    a = stand("D", "stud", "board")
    assert check.stud(a) == []
    a["stud"].thing, a["stud"]._shape = Screw("M8", 25, grade="8.8"), None
    assert check.stud(a)


def test_wood_that_stands_in_the_way_is_caught(monkeypatch):
    monkeypatch.setattr(m, "BOX_X", 600.0)                      # the electronics box where the paw can reach it
    assert any("electronics box" in text for text in check.beside())
    monkeypatch.setattr(m, "CUTS", [*m.CUTS[:-1], ("TR-S-107", 460, 479, 76, 60)])
    assert any("less than" in text for text in check.sawing())


def leg_room() -> manifold3d.Manifold:
    """Everything that the leg can reach, as boxes from the hip."""
    boxes = [manifold3d.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
             for x0, x1, y0, y1, z0, z1 in reach.room()]
    return manifold3d.Manifold.batch_boolean(boxes, manifold3d.OpType.Add)


def test_the_room_of_the_leg_is_free(stand):
    """Setup A once more, without the leg's shapes: reach.json also keeps the room that the leg takes, in boxes 20 mm
    wide. No part of the stand is in there, and one that is would be found."""
    free, a = leg_room(), stand("A")

    def inside() -> set[str]:
        shapes = {i.name: mesh(i.shape, 0.2, 0.5).translate([0.0, 0.0, -m.hip_free()]) for i in a.items}
        return {name for name, body in shapes.items() if (free ^ body).volume() > 1.0}
    assert inside() <= {"bar heel", "bar toe"}                  # the boxes are coarse, and these touch the leg's spine
    move(a, "guard sheet", (0.0, -40.0, 0.0))
    assert "guard sheet" in inside()


# --- numbers ----------------------------------------------------------------------------------------------------------

def test_a_beam_bends_as_in_the_textbook():
    s, long, force = frame.Skeleton(), 500.0, 100.0
    metal = frame.AREA, (frame.BEND, frame.BEND), frame.PROFILE_TWIST, frame.E_ALU, frame.G_ALU
    nodes = s.bar([(0.0, 0.0, z) for z in (0.0, 200.0, long)], *metal)
    s.joint("ground", nodes[0.0, 0.0, 0.0], None, (0.0, 0.0, 0.0), (1e12, 1e15))
    tip = nodes[0.0, 0.0, long]
    moves, forces = s.solve({tip: np.array([force, 0, 0, 0, 0, 0])})
    assert moves[tip][0] == pytest.approx(force * long ** 3 / (3 * frame.E_ALU * frame.BEND), rel=1e-3)
    assert forces["ground"][0] == pytest.approx(-force) and forces["ground"][4] == pytest.approx(-force * long)
    assert s.bending(moves, nodes) == pytest.approx(force * long, rel=1e-3)


def test_the_pull_at_a_slot_nut_by_hand():
    """A bracket is lifted at its corner. Its leg turns about its far end, and the screw between them holds."""
    lift, corner = 1000.0, np.zeros(3)
    pull, _ = frame.leg_load(np.array([0.0, 0.0, lift]), corner, (m.HOLE, 0.0, 0.0), (0.0, 0.0, 1.0))
    assert pull == pytest.approx(lift * fr.BRACKET_LEG / (fr.BRACKET_LEG - m.HOLE))
    # pushed along the profile it does not pull at all, and friction holds it
    pull, share = frame.leg_load(np.array([500.0, 0.0, 0.0]), corner, (m.HOLE, 0.0, 0.0), (0.0, 0.0, 1.0))
    assert pull == 0.0 and share == pytest.approx(500.0 / (rig.MU * rig.preload("M8")))


def test_the_brackets_carry_all_of_the_force():
    for case in calc.LOADS[:3]:
        held = sum(f[:3] for name, f in calc.answer(case)["forces"].items() if name.startswith("hanger"))
        assert held == pytest.approx(-np.array(case.force), abs=0.5), case.what


def test_too_much_load_is_caught(monkeypatch):
    assert calc.problems() == []
    monkeypatch.setattr(calc, "SLOT_NUT_N", 1000.0)
    monkeypatch.setattr(calc, "CLAMP_N", 300.0)
    calc.strength.cache_clear()
    found = calc.problems()
    calc.strength.cache_clear()
    assert any("Slot nut" in text for text in found) and any("tips over" in text for text in found)


@pytest.fixture(scope="module")
def hits():
    """The foot hits the bar with 1 m/s, with the light and the heavy rotor."""
    mass, spring = calc.hip_on_stand()
    soft, hard = hit.SOLES["soft"], hit.SOLES["hard"]

    def run(more: float = 0.0, sole: float = soft, losses: bool = True):
        return hit.run([hit.Case(1.0, rotor, sole) for rotor in rig.ROTORS.values()], mass + more, spring, losses)
    return {"base": run(), "a body of 9 kg": run(9.0), "hard": run(sole=hard), "no losses": run(losses=False)}


def test_the_simulated_hit_keeps_its_energy(hits):
    got = hits["no losses"]
    assert got["energy after"] == pytest.approx(got["energy before"], rel=0.005)
    light, heavy = got["energy before"]
    assert light < heavy


def test_what_the_page_says_about_the_hit(hits):
    text, base = plain(README), hits["base"]
    body = max(abs(hits["a body of 9 kg"][k] / base[k] - 1).max() for k in ("knee", "pitch"))
    assert body < 0.10 and "change its peak by 10 % at most" in text
    harder = sorted(100 * (hits["hard"]["knee"] / base["knee"] - 1))
    assert "the knee feels {:.0f} to {:.0f} % more at 1 m/s".format(*harder) in text
    peak = load()["drives"]["X4"]["peak_torque"]
    assert 1.4 < base["knee"].max() / peak < 1.55 and "up to one and a half times its allowed 30 N·m" in text
    assert min(calc.ROBOT_KNEE["soft"]) > 1.9 * peak and "twice the allowed torque and more" in text


def test_the_test_programs_get_the_right_numbers():
    data = json.loads((ROOT / "cad/stand/constants.json").read_text())
    assert data == json.loads(json.dumps(calc.constants()))
    hips, plate, bar = data["hip_height"], data["foot_plate"], data["bar"]
    floor = -leg.FLOOR_Z / 1000
    assert hips["B"] - plate["top"] == pytest.approx(floor, abs=1e-4)                   # all joints at zero
    for name, high in hips["D"].items():
        assert high - bar["top"] == pytest.approx(bar["hip_over_bar"][name], abs=1e-4)
        assert bar["hip_over_bar"][name] + float(name) / 1000 == pytest.approx(bar["walk_hip"], abs=1e-4)
    # the share of the load cell once more, from the balance of a beam on two supports
    cell, strip, foot = m.CELL_AT[1], m.STRIP_Y, 0.0
    assert plate["cell_share"]["0"] == pytest.approx((strip - foot) / (strip - cell), abs=1e-3)


# --- what other people read -------------------------------------------------------------------------------------------

def lower_end(hip: float) -> float:
    """What the guide calls the height of the carriage."""
    return hip + m.BAR_Z[0]


def test_the_guide_names_the_sizes_of_the_model():
    """BUILD.md is written by hand, except for its tables. These numbers in it come from the model."""
    s, half, guard_x = METRIC, BOARD / 2, m.rig.GUARD_X
    heel, post = -half, m.BOARD_Y - half                        # the two edges that everything is measured from
    guard = m.GUARD_Y - m.H
    base, block = (m.BASE_X, *m.BASE_Y), (*m.BLOCK_X, *m.BLOCK_Y)
    wide = 2 * m.POST_X + 2 * m.H
    out = 40.0 - 2 * m.LARGE - s.board - m.THIN
    likely, gauge = prices.total()[1], next(row["price"] for row in prices.lines() if "DIAL" in row["parts"][0])
    kg, moved, disc = calc.stand()[0], calc.sliding()[0], rig.disc_formula(METRIC)[0]
    x0, x1, y0, y1 = reach.outline()
    zone = sorted((round((b - a) / 1000 + 2.05, 1) for a, b in ((x0, x1), (y0, y1))), reverse=True)
    numbers = {
        f"about ${likely - gauge:.0f} for everything": "price",
        f"${gauge:.0f} more for the dial gauge": "price of the gauge",
        f"with {min(a for a, _ in calc.tipping().values()) / rig.G:.0f} kg": "tipping without clamps",
        f"disc weighs {disc:.1f} kg": "disc",
        f"A free floor of {zone[0]} × {zone[1]} m": "zone",
        f"so that you pull 200 mm from the screw, {rig.TIGHTEN['M8'] / 0.2 / rig.G:.0f} kg are enough": "tube on a key",
        "20 mm from both ends, 25 mm from one long edge": "holes of the strip",
        f"{base[0] - m.POST_X:g} mm from the two short edges, {m.BASE_SCREW_Y[0] - base[1]:g} mm from the two long "
        "ones": "holes of the base",
        f"{wide / 2 - m.POST_X:g} mm from both ends, in the middle of the width": "holes of the beam",
        f"sticks out by {(2 * guard_x + 2 * m.H - m.length(m.PLATE_X)) / 2:g} mm at both ends": "strip",
        f"{block[0] + base[0]:g} mm from one short edge of the base, {base[0] - block[1]:g} mm from the other, and "
        f"{block[2] - base[1]:g} mm from both long ones": "bar on its base",
        f"{(wide - m.STOP_WIDE) / 2:g} mm from both ends, the upper edges of all three": "stop",
        f"{-m.PLATE_X[0]:g} mm from the right edge and {m.PLATE_Y[1]:g} mm from the edge with the strip": "cross",
        f"end {m.RAIL_Y - m.RAIL / 2 - post:g} mm from the edge of the post side, and {2 * m.POST_X - 2 * m.H:g} mm "
        "are free": "rails",
        f"{out:g} mm of thread stand out over the nut": "stud",
        f"is {guard - post:g} mm from the edge of the post side": "brackets of the guard",
        f"{2 * m.POST_X - 2 * m.H:g} mm apart, and their brackets are flush": "posts",
        f"two bars of {m.BAR} mm": "carriage",
        f"{leg.INTERFACE[0][1] - m.BAR_Z[0]:g} mm and {leg.INTERFACE[-1][1] - m.BAR_Z[0]:g} mm from the lower end":
            "slot nuts for the leg",
        f"{lower_end(m.hip_free()):.0f} mm over the board with a load cell of {s.cell:.0f} mm": "height A",
        f"guard post of {m.GUARD_POST} mm": "guard posts",
        f"its upper end {m.SHEET_UP:.0f} mm over the board": "sheet",
        f"lower edge is {m.SHEET_UP:.0f} mm over the board": "sheet",
        f"its middle {m.CELL_AT[1] - m.SEAT - m.PLATE_Y[0]:g} mm from the edge on the post side and "
        f"{-m.PLATE_X[0]:g} mm from the edge on the heel side": "washer under the plate",
        f"about {m.plate_top():.0f} mm with a load cell of {s.cell:.0f} mm": "foot plate",
        f"{250 + m.BOX_FEET[0]:g} mm from its left and from its right end": "feet of the box",
        f"reach {m.box_foot_y()[1] - m.BOX_Y:g} mm out in front of the door and "
        f"{m.BOX_Y - 200 - m.box_foot_y()[0]:g} mm out behind the box": "feet of the box",
        f"toe side of the board, {m.BOX_X - 250 - half:g} mm away": "box",
        f"{m.EARTH_Z:g} mm over the board. File the skin": "earth",
        f"outer side of the carriage, {m.EARTH_BAR - m.BAR_Z[0]:g} mm above its lower end": "earth",
        f"post on the toe side, {calc.TIE[2]:g} mm over the board": "cable tie",
        f"is {m.POST_X - m.H - m.BLOCK_X[0]:g} mm toward the heel side from the inner face of the post": "bar",
        f"bar on the toe side, {m.WEIGHT_Z - m.BAR_Z[0]:g} mm above its lower end": "extra weight",
        f"leg and carriage weigh about {moved:.0f} kg": "leg and carriage",
        f"it weighs {kg:.0f} kg with the leg": "stand",
        f"hangs about {calc.rests() - m.SIT + m.CATCH:.0f} mm above the wooden stop": "leg at rest in setup C",
        " mm, ".join(f"{lower_end(m.hip_bar(b)) - m.bar_top():g} mm for {what}" for b, what in (
            (45.0, "a bar of 45"), (30.0, "one of 30 mm"))): "heights D, from the bar",
    }
    for spot, x, y in ((f.note, f.at[0], f.at[1]) for f in m.board().features if f.tag != "old"):
        assert x - heel > 0 and y + m.BOARD_Y - post > 0, spot
    assert not missing(numbers, GUIDE)


def test_the_page_names_the_numbers_of_the_model():
    """The same for the sentences between the tables of README.md."""
    drive = load()["drives"]["X4"]
    limit, stall, first = calc.JOINTS["flexion"]["torque_limit"], drive["stall_torque"], calc.FIRST_NM
    top, sit, catch = m.plate_top(), m.hip_sit() - m.CATCH, m.SIT - m.CATCH
    knee = m.GUARD_Y - 2.0 - max(y1 for _, _, _, y1, z0, _ in reach.room() if z0 >= -220.0)
    share, high = m.cell_share(), calc.HIGH_LOAD
    fast = math.radians(drive["rated_speed_rpm"] * 6.0) * calc.stretched() / 1000
    push = min(force for force, _ in calc.tipping().values())
    kg, heavy = calc.sliding()[0], calc.sliding(True)[0]
    dry, waxed = (calc.lifts(calc.SLIDE_MU[k], True) for k in ("dry", "waxed"))
    lever = {joint: math.degrees(math.atan(1.0 / long)) for joint, (_, long) in calc.levers().items()}
    hip = calc.answer(calc.LOADS[0])["hip"]
    up = [r.factor for r in calc.strength() if r.when == calc.LOADS[1].what and "can read" not in r.what]
    numbers = {
        f"about {m.hip_free() - m.lowest_sole() - top:.0f} mm over the plate": "air under the limp leg",
        f"presses with up to {calc.presses(stall, 390.0):.0f} N when the knee": "all that an X4 can do",
        f"{stall:g} N·m are {1000 * stall / 30:,.0f} N at 30 mm": "torque as a force",
        f"{first:g} N·m are {1000 * first / 30:g} N at 30 mm": "torque as a force",
        f"{push:.0f} N at the top of the posts are enough without clamps": "tipping",
        f"{kg:.0f} kg with the carriage, {heavy:.0f} kg with the extra weight": "what falls",
        f"| A, free | {m.hip_free():.0f} mm | {m.hip_free() - top:.0f} mm |": "setup A",
        f"| B, loaded | {m.hip_loaded():.0f} mm, or {m.hip_loaded() - 320 + high:.0f} mm for forces above 150 N | "
        f"320 or {high:.0f} mm |": "setup B",
        f"slides from {sit:.0f} mm up to about 540 mm | {catch:.0f} to about 390 mm": "setup C",
        f"{m.hip_bar(45.0):.0f} or {m.hip_bar(30.0):.0f} mm, for a bar of 45 or 30 mm": "setup D",
        f"at least {m.FREE_AIR:.0f} mm of air": "setup A",
        f"press with {calc.presses(limit, 320.0):.0f} N at its limit of {limit:g} N·m": "setup B",
        f"and {calc.presses(limit, high):.0f} N are possible": "setup B",
        f"feels {100 * share:.0f} % of a force under the hip": "load cell",
        f"at most {round(rig.CELL_N / share, -1):.0f} N on the foot": "load cell",
        f"spoiled at about {round(rig.CELL_N * rig.CELL_SAFE / share, -1):,.0f} N": "load cell",
        f"carries itself and the carriage, {kg:.1f} kg together": "setup C",
        f"steel disc on the carriage the leg carries {heavy:.1f} kg": "setup C",
        f"presses with {heavy * calc.G * calc.rubbing(calc.SLIDE_MU['waxed'], True)[1]:.0f} N while the leg stands up":
            "setup C",
        f"needs {dry:.1f} of its {limit:g} N·m to stand up, with wax {waxed:.1f} N·m": "setup C",
        f"rests about {calc.rests():.0f} mm over the plate": "setup C",
        f"wooden stop is {calc.rests() - m.SIT + m.CATCH:.0f} mm lower": "setup C",
        f"by more than {reach.stored()['free_pitch']}° while the leg sits": "setup C",
        f"the hip is {m.WALK_HIP:.0f} mm over the floor": "setup D",
        f"holds the leg {hit.BACK:.0f} mm behind the bar": "play",
        f"{reach.OVER_KNEE:.0f} mm above the pin of the knee": "play",
        f"{reach.FROM_ANKLE:.0f} mm from the pin of the ankle": "play",
        f"place 1 is {lever['hip pitch']:.2f}° of the hip pitch, at place 2 it is {lever['knee']:.2f}° of the knee":
            "play",
        f"posts and the leg's spine {m.FACE - m.POST_Y - m.H:.0f} mm are free": "place for a slide",
        f"It holds {round(calc.stop_holds(), -1):,.0f} N (calculated)": "stop",
        f"covers {m.SHEET_UP:.0f} to {m.SHEET_UP + 405:.0f} mm over the board": "clear sheet",
        f"{m.EARTH_Z:.0f} mm over the board, on a spot filed down": "earth",
        f"up to about {load()['temperature_c']['limit']} °C after `warm`": "hot drives",
        f"leave a factor of {math.floor(10 * min(up)) / 10:g} or more in every part": "limits",
        f"carriage should move {-hip[1]:.1f} mm toward the post side": "stiffness to look for",
        f"The knee has room as well: around it the leg stays at least {math.floor(knee)} mm away from the clear sheet":
            "clear sheet",
    }
    assert fast > 3.0 and "swings with 3 m/s and more" in plain(README)
    assert not missing(numbers, README)


def test_links_and_anchors_lead_somewhere():
    def anchors(path: Path) -> set[str]:
        heads = re.findall(r"^#+ (.+)$", path.read_text(), re.M)
        return {re.sub(r"[^\w\- ]", "", h.lower()).replace(" ", "-") for h in heads}
    for page in (README, GUIDE):
        for link in re.findall(r"\]\((?!http)([^)]+)\)", page.read_text()):
            target, _, anchor = link.partition("#")
            path = (page.parent / target).resolve() if target else page
            if not path.exists() and path.parent == ROOT / "docs/guide" and path.name.startswith(OTHERS):
                continue
            assert path.exists(), f"{page.name}: {link}"
            assert not anchor or anchor in anchors(path), f"{page.name}: {link}"


def test_the_test_programs_have_the_names_on_the_page():
    """Another team writes the programs. If they rename one, this page is wrong."""
    text, src = README.read_text(), ROOT / "ros2_ws/src"
    tools, motions = src / "trike_bench/trike_bench/cli.py", src / "trike_motion/trike_motion/move.py"
    if not (tools.exists() and motions.exists()):
        pytest.skip("the test programs are not in the repository yet")
    rows = re.findall(r"^\| .*\|$", text[:text.index("## Nobody in the yellow zone")], re.M)
    known = set(re.findall(r'^    "([a-z-]+)": Command', tools.read_text(), re.M))
    moves = set(re.findall(r'\bkind\("([a-z]+)"', motions.read_text()))
    assert "stumble" in known and "circle" in moves
    for words in re.findall(r"`([^`]+)`", " ".join(rows)):
        name = words.replace("python -m trike_bench ", "").replace("ros2 run trike_motion move ", "").split()[0]
        assert name in known | moves, words


def test_everything_is_shown_and_named():
    guide, both = GUIDE.read_text(), README.read_text() + GUIDE.read_text()
    for part in m.made_parts():
        assert f"`{part.number}`" in guide, part.number
        assert f"machine/stand/{part.number}_" in both, part.number
    assert [key for key in m.bill()["bought"] if f"`{key}`" not in guide] == []
    assert [p.name for p in PICTURES.glob("*.png") if p.name not in both] == []


def test_a_step_takes_no_more_than_there_is():
    """The setups share their parts: no step may use more of one than the bill has."""
    bill = m.bill()
    have = bill["made"] | {key: entry["quantity"] for key, entry in bill["bought"].items()}
    for step, parts in m.by_step().items():
        for key, (n, _) in parts.items():
            assert n <= have[key], f"step {step}: {key}"


def test_nothing_points_to_the_large_bench():
    """It leaves the repository. The stand must live without it."""
    files = [*(ROOT / "cad/stand").glob("*.*"), Path(__file__)]
    found = [p.name for p in files if re.search("cad[./]" + "bench|TR-" + "B-", p.read_text())]
    assert found == []


def test_long_check(long_check):
    assert long_check.result() == []
