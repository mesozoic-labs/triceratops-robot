# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks of the motor rig. Run from the root of the repository: python -m pytest cad/tests/test_rig.py

It takes under a minute, most of it for the check that puts all setups together with both drives and both kinds of
sheet.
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
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.common import frame as fr  # noqa: E402
from cad.common.assembly import Assembly  # noqa: E402
from cad.common.drives import DRIVES  # noqa: E402
from cad.common.part import bounds  # noqa: E402
from cad.rig import bought, build, calc, check, leg_heat, prices  # noqa: E402
from cad.rig import model as m  # noqa: E402
from cad.rig.bought import INCH, METRIC, Stock  # noqa: E402
from robot.definition import load  # noqa: E402

README = ROOT / "cad/rig/README.md"
# Chapters that other people write. A link to one of them may point to a file that is not there yet.
OTHERS = ("02-", "03-", "05-", "06-", "07-", "08-", "09-")


@pytest.fixture(scope="module", autouse=True)
def long_check():
    """The long check works in two processes of its own. It starts first and is asked last, to save the waiting."""
    with ThreadPoolExecutor(1) as thread:
        yield thread.submit(check.run)


# --- files ------------------------------------------------------------------------------------------------------------

def test_files_are_up_to_date():
    assert build.files(only_check=True) == []


def test_no_file_is_left_over_from_an_older_part():
    folder = ROOT / "machine/rig"
    parts = json.loads((folder / "manifest.json").read_text())["parts"].values()
    assert {p.name for p in folder.iterdir()} == {"manifest.json"}.union(*(part["files"] for part in parts))


def test_the_cutting_files_show_every_hole_that_goes_through():
    files = json.loads((ROOT / "machine/rig/manifest.json").read_text())["parts"]
    for part in m.made_parts():
        if part.number not in m.FLAT:
            continue
        name = next(f for f in files[part.number]["files"] if f.endswith(".dxf"))
        lines = ezdxf.readfile(ROOT / "machine/rig" / name).modelspace()
        # the file has an origin of its own, so both are measured from the lower left corner
        corner, box = ezdxf.bbox.extents(lines).extmin, bounds(part.solid.val())
        drawn = [(e.dxf.center.x - corner.x, e.dxf.center.y - corner.y, 2 * e.dxf.radius) for e in lines
                 if e.dxftype() == "CIRCLE"]
        for f in part.features:
            hole = (f.at[0] - box.xmin, f.at[1] - box.ymin, f.cut_d)
            assert f.through and any(d == pytest.approx(hole, abs=0.01) for d in drawn), f"{name}: {f.note}"


def test_metric_and_us_sheet_need_the_same_cutting_files():
    for make in (*(lambda s, n=n: m.drive_plate(n, s) for n in m.ARM), *(lambda s, n=n: m.spacer(n, s) for n in m.ARM),
                 m.face_plate, m.ring, m.arm, m.disc):
        one, two = (sorted((round(w.Length(), 3), *(round(v, 3) for v in w.Center().toTuple()[:2]))
                           for w in make(s).solid.faces("<Z").val().Wires()) for s in (METRIC, INCH))
        assert one == two, make(METRIC).number


# --- wrong rigs -------------------------------------------------------------------------------------------------------

@pytest.fixture
def rig():
    """A setup whose parts may be spoiled: the real ones are shared by all setups."""
    def make(*which):
        a = m.setup(*which)
        a.items = [type(i)(i.name, i.thing, i.loc, i.group, i.step) for i in a.items]
        return a
    return make


def move(a, name: str, *, by=(0.0, 0.0, 0.0), turn: float = 0.0) -> None:
    """Moves one thing in its own frame, and turns it about its own z axis."""
    a[name].loc = a[name].loc * cq.Location(cq.Vector(*by), cq.Vector(0, 0, 1), turn)
    a[name]._shape = None


def test_a_drive_that_is_turned_on_its_plate_is_caught(rig):
    a = rig("free", "X4")
    screws = frozenset(i.name for i in a.items if i.name.startswith("plate/housing"))
    assert len([n for n in screws if "washer" not in n]) == 6 and a.check_screws(only=screws) == []
    move(a, "drive", turn=10.0)
    assert len([text for text in a.check_screws(only=screws) if "of thread" in text]) == 6


def test_five_millimeter_spacers_with_quarter_inch_plates_are_caught():
    """The README and the drawing forbid this pair: the X6's screws would hold too little."""
    wrong = Stock("1/4 in with 5 mm", 6.35, 5.0, 18.0, (405.0, 4.0))
    for drive, count in (("X4", 0), ("X6", 12)):
        a = Assembly(drive)
        m.add_drive(a, drive, wrong)
        screws = frozenset(i.name for i in a.items if "/output " in i.name)
        assert len(a.check_screws(only=screws)) == count, drive


def test_a_set_screw_that_is_too_short_is_caught(rig):
    a = rig("free", "X4")
    assert check.threads(a) == []
    studs = [i.name for i in a.items if isinstance(i.thing, fr.SetScrew)]
    assert len(studs) == 4
    a[studs[0]].thing, a[studs[0]]._shape = fr.SetScrew("M8", 14.0), None
    found = check.threads(a)
    assert len(found) == 1 and found[0].startswith(studs[0])


def test_a_rod_end_that_is_not_screwed_in_far_enough_is_caught(rig):
    a = rig("A", "X6")
    ends = [i.name for i in a.items if getattr(i.thing, "id", "").startswith("ROD-END")]
    assert len(ends) == 2 and check.threads(a) == []
    move(a, ends[0], by=(0.0, 0.0, 4.0))
    assert any(ends[0] in text for text in check.threads(a))


def test_a_disc_that_grazes_the_rail_is_caught(rig):
    a, disc = rig("B", "X4"), frozenset({"disc"})
    assert check.turning_room(a, METRIC, disc) == []
    # 0.2 mm in front of a bracket that nobody took off the front rail
    m.add_bracket(a, "forgotten", (0.0, -m.HOUSING_Y - 14.8, 0.0), m.BACK, m.UP, slots=(None, None), group="frame")
    assert any("forgotten" in text for text in check.turning_room(a, METRIC, disc))


def test_a_screw_that_no_key_reaches_is_caught(rig):
    a, name = rig("free", "X4"), "plate/sensor/0/screw"
    assert check.reach(a, frozenset({name})) == []
    a[name].loc = cq.Location(cq.Vector(0, 0, 8)) * a[name].loc     # up, behind the rim of the face plate
    a[name]._shape = None
    assert any("face plate" in text for text in check.reach(a, frozenset({name})))


def test_the_short_check_of_us_sheet_misses_nothing(rig):
    """The second sheet is only checked where the rig differs from the first one. That must find the same mistakes."""
    a = rig("A", "X6", INCH)
    a.items = [i for i in a.items if i.group == "load line" or i.name in ("arm", "ring", "front rail", "plate")]
    for spoil in (lambda: None, lambda: move(a, "load cell", by=(0.0, 12.0, 0.0)),
                  lambda: move(a, "arm", by=(3.0, 0.0, 0.0))):
        spoil()
        names = frozenset(i.name for i in a.items)
        full, short = (check.one(a, INCH, names, before) for before in (None, m.setup("A", "X6", METRIC)))
        assert short == full
    assert any("load cell" in text for text in full) and any("upper screw" in text for text in full)


def test_too_much_load_and_a_loose_guard_are_caught(monkeypatch):
    monkeypatch.setitem(calc.PEAK, "X6", 120.0)
    monkeypatch.setattr(m, "GUARD_X", 216.0)
    found = check.numbers()
    assert any("factor" in text for text in found) and any("guard sheet" in text for text in found)


# --- what other people read -------------------------------------------------------------------------------------------

def plain(path: Path) -> str:
    return re.sub(r"\s+", " ", path.read_text())


def test_the_test_programs_get_the_right_numbers():
    data = json.loads((ROOT / "cad/rig/constants.json").read_text())
    assert data == json.loads(json.dumps(calc.constants()))
    air = data["mount_to_air"]
    assert air["roll"]["X4"] < air["hind_knee"]["X4"] < air["hip_pitch"]["X4"] < air["rig"]["X4"]
    assert air["hind_knee"]["X6"] < air["rig"]["X6"] and set(air["hip_pitch"]) == set(air["roll"]) == {"X4"}
    assert data["lever"] == {"X4": 0.110, "X6": 0.160, "brake": 0.110}
    for name, most in data["most_torque"].items():      # the arm swings on after a jump, by as much again at most
        assert data["most_jump"]["from"] + 2 * data["most_jump"][name] <= most
    for s, sheet in ((METRIC, data["sheet"]["metric"]), (INCH, data["sheet"]["inch"])):
        # the disc's inertia once more, from the solid itself: mm5 of volume times kg/mm3
        solid = m.disc(s).solid.val()
        about_z = cq.Shape.matrixOfInertia(solid)[2][2] * 7.85e-6 * 1e-6
        assert sheet["disc"]["inertia"] == pytest.approx(about_z, rel=0.005)
        # six M6 x 20 weigh about 6.5 g each and sit 40 mm from the axis; the ring is an aluminium tube
        ring = m.ring(s).mass_kg * (0.05 ** 2 + 0.028 ** 2) / 2
        whole = about_z + ring + 6 * 0.0065 * 0.040 ** 2
        assert sheet["added_inertia"]["disc_with_ring_and_screws"] == pytest.approx(whole, rel=0.005)


def test_what_the_hold_test_decides_by_hand():
    """What an X4 has to hold on the rig: the torque of the walk, more because the leg cools less well, and more because
    the motor may get less warm there. The page and the numbers for the test programs must say the same."""
    text, data = plain(README), json.loads((ROOT / "cad/rig/constants.json").read_text())["needed"]
    leg = calc.on_the_leg("hind knee", "X4")[0]
    assert 0.92 < leg < 0.95                                                    # "6 % less torque there"
    for walk, rotor in ((calc.WALK[calc.PLANNED]["hind knee"], "light"), (calc.WALK_HEAVY["hind knee"], "heavy")):
        cool, least = (round(walk / leg / math.sqrt((motor - 30) / 71), 1) for motor in (75, 85))
        assert data[f"{rotor}_rotor"]["hind_knee"] == {"cool": cool, "least": least}
        assert f"{cool} N·m or more" in text and f"{least} to {cool} N·m" in text
    assert calc.both(calc.WALK_TODAY, "hind knee")[0] == 9.3 and "hold 9.3 N·m, more than the maker promises" in text
    assert data["X6_at_hind_knee"] == {"cool": 9.1, "least": 8.2} and "hold 9.1 N·m, 8.2 at the very least" in text
    price = {row["parts"][0]: row["price"] for group in prices.lines().values() for row in group}
    dearer = 2 * (price["RMD-X6-P20-60-E"] - price["RMD-X4-P36-36-E-L"])
    # a leg with an X6 at the knee: the drive itself, and the three parts that change
    grams = dict(re.findall(r"^\| \[(TR-L-\d+)\].*? \| ([\d.]+) g \|", (ROOT / "cad/leg/README.md").read_text(), re.M))
    others = json.loads((ROOT / "cad/leg/bill.json").read_text())["option_x6"]["made"]
    parts = sum(n * float(grams[part]) for part, n in others.items()) / 1000
    heavier = 2 * (DRIVES["X6"].mass - DRIVES["X4"].mass + parts)
    assert f"add {heavier:.1f} kg, about ${round(dearer, -1):.0f} and" in text
    # heavier robots and heavier rotors never need less
    for joint in calc.JOINTS:
        assert sorted(calc.WALK.values(), key=lambda walk: walk[joint]) == list(calc.WALK.values()), joint
    assert all(calc.WALK_HEAVY[joint] > calc.WALK[calc.PLANNED][joint] for joint in calc.WALK_HEAVY)
    assert calc.HOLD["X4"] == 8.5 and calc.DATA["X4"]["continuous_torque_by_rpm"][10] == 8.0     # "no margin"


def test_both_holes_of_the_arm_show_what_the_gear_gives():
    """The page says 2 b - a, because the rig itself gives twice as much with the short lever as with the long one."""
    text, short, long = plain(README), calc.locked_stiffness(110), calc.locked_stiffness(160)
    assert long / short == pytest.approx(2, rel=0.02)
    assert f"({short / 1000:.1f} and {long / 1000:.1f} kN·m/rad" in text
    for gear in (3000.0, 8600.0, 20000.0):
        a, b = 1 / gear + 1 / short, 1 / gear + 1 / long
        assert 2 * b - a == pytest.approx(1 / gear, rel=0.01)
    assert f"it is {math.degrees(1 / 8600):.4f}° for each" in text.replace("that is", "it is")
    assert f"about {math.degrees(1 / long):.4f}°" in text
    assert f"which is {math.degrees(21 / 8600):.2f}° at 21 N·m" in text


FIRST = load()["control"]["bringup_limits"]
RIG_FIRST = load()["profiles"]["bench"]["limits"]["first_torque"]
BEFORE = f"it allows an X4 {RIG_FIRST['X4']:g} N·m, an X6 {RIG_FIRST['X6']:g} N·m, and both {FIRST['speed_rpm']} rpm"
SIZE_OF_CELL = "{:g} to {:g} mm high, at most {:g} mm wide and {:g} mm thick".format(*bought.CELLS, *bought.CELL_MOST)


def slowest() -> float:
    """s that the disc keeps turning after the controller has switched a drive off that was too fast."""
    return max(calc.coast(rotor, name[:2], calc.speeds(name[:2])["the controller switches the drive off"])
               for name, rotor in calc.candidates())


def test_the_guide_names_the_sizes_of_the_model():
    """The chapter is written by hand, except for its tables. These numbers in it come from the model."""
    text, s, half = plain(build.GUIDE), METRIC, m.BOARD / 2
    z, bracket = m.levels(s), m.RAIL_X + m.RAIL / 2
    mass, inertia = calc.disc_formula(METRIC)
    mass_inch, inertia_inch = calc.disc_formula(INCH)
    lengths = {
        f"Both begin {m.RAIL_X - m.RAIL / 2 + half:.0f} mm from the left edge": "rails",
        f"front rail is {half:.0f} mm away from the front edge": "rails",
        f"left post {m.RAIL / 2 - m.RAIL_X - m.POST_X - 20:.0f} mm from the left end": "left post",
        f"Leave {2 * m.POST_X - 40:.0f} mm between the two posts": "posts",
        f"| 76 mm | {m.axis(s) - m.RIM:.0f} mm | {m.axis(s) + m.RIM:.0f} mm |": "insulators",
        f"its height + {m.axis(s) - m.RIM - s.cell:.0f} mm | {2 * m.RIM:.0f} mm higher": "insulators",
        f"until **{m.STUD_OUT:.0f} mm** stick out of the post": "set screw of an insulator",
        f"They go {m.DRIVES['X4'].hub_pins.depth:.0f} mm deep, {20 - m.DRIVES['X4'].hub_pins.depth:.0f} mm stick out":
            "pins",
        f"stand out of the face plate by about {20 - z.front:.0f} mm": "pins, front",
        f"Leave {2 * m.GUARD_X - 40:.0f} mm between the posts": "guard posts",
        f"the middle {m.STOP[0] + half:.0f} mm from the left edge and {m.STOP[1] + half:.0f} mm from the front": "stop",
        f"Set it {half - m.STOP[0]:.0f} mm from the left edge instead": "stop, left-handed",
        f"back rail, {m.EARTH_X - m.RAIL_X + m.RAIL / 2:.0f} mm from its left end": "earth screw",
        f"gives {mass:.2f} kg, {m.DISC_D / 1000:.3f} m and {m.LEVER_HOLE / 1000:.4f} m, which makes {inertia:.4f}":
            "disc",
        f"With 1/4 in steel it is {mass_inch:.2f} kg and {inertia_inch:.4f} kg·m²": "disc, US sheet",
        f"the two balls are {m.balls(s) - s.cell:.0f} mm farther apart than the load cell is high: {m.balls(s):.0f} mm "
        f"with a cell of {s.cell:.0f} mm": "load line",
        f"**{m.ARM['X4']:.0f} mm** for an X4, **{m.ARM['X6']:.0f} mm** for an X6": "arm",
        f"{bracket - m.ARM['X4']:.0f} mm from the right end of the rail for the {m.ARM['X4']:.0f} mm hole, "
        f"{bracket - m.ARM['X6']:.0f} mm for the {m.ARM['X6']:.0f} mm hole": "bracket of the load line",
        f"inner hole, {m.RING_BORE:.0f} mm": "cork ring",
        f"{m.DRIVES['X4'].body_d + 5:.0f} mm for the X4, {m.DRIVES['X6'].body_d + 5:.0f} mm for the X6": "bare spot",
        f"can press with up to {calc.PEAK['X6'] / m.ARM['X4'] * 1000:.0f} N": "force, an X6 in the short hole",
        f"body is {SIZE_OF_CELL}, with a thread": "load cell",
        f"{bought.BRACKETS[0]:g} to {bought.BRACKETS[1]:g} mm thick where the screws go through": "brackets",
        f"circle of small holes, **{calc.TIGHTEN['M4']:g} N·m**": "output of the X6",
        f"on turning for {slowest():.0f} seconds or longer": "disc after a stop",
        BEFORE: "before the calibration",
        f"can be up to {load()['temperature_c']['limit']} °C hot": "hot drive",
    }
    missing = [f"{what}: {words!r}" for words, what in lengths.items() if words not in text]
    assert not missing, "\n".join(missing)
    low, high = map(float, re.search(r"\*\*(\S+) to (\S+) mm\*\* of it must stick out", text).groups())
    assert f"{low} to {high} mm of them must stick out behind the spacers" in text          # the same for the X6
    assert f"laid on each other, are {20 - high:.1f} to {20 - low:.1f} mm thick" in text    # and measured before that
    for s in (METRIC, INCH, bought.MIXED):                  # the hub screws are 20 mm long; the X6's threads end at 5
        assert low < 20 - 2 * s.spacer - s.plate < high < 5
    assert 20 - 2 * METRIC.spacer - INCH.plate < low        # the pair that the README forbids
    for n, bar in enumerate(m.BARS, 1):
        assert f"| {n} | {bar[0]}, {bar[1]} and {bar[2]} mm |" in text and sum(bar) + 3 * 3 < 1000
    profiles = [i.thing.id for i in m.setup("free").items if getattr(i.thing, "id", "").startswith("PROFILE")]
    assert sorted(p for bar in m.BARS for p in bar) == sorted(int(name.split("x")[-1]) for name in profiles)
    turn = 1.25 * bought.SPRING_RATE * calc.CORK_MU[1] * calc.friction_radius() / 1000
    assert f"One turn more makes about {turn:.1f} N·m" in text
    assert 6 * 1.25 <= bought.SPRING_MOST and "Never go beyond six" in text


def test_the_readme_names_the_sizes_of_the_model():
    text, half, z = plain(README), m.BOARD / 2, m.levels(METRIC)
    sheet = m.GUARD_Y + METRIC.guard[1] / 2                 # its back
    tape = half - m.TAPE
    tip = m.ARM["X6"] + 15.0
    force = {n: calc.ROBOT[n] / m.ARM[n] * 1000 for n in m.ARM}
    holds = {f"{r.what}, {r.drive}": r.limit for r in calc.strength() if r.what.startswith("Spacers on the output")}
    trip, free = ({n: calc.speeds(n)[why] for n in m.ARM} for why in ("the controller switches the drive off",
                                                                      "nothing holds the drive back"))
    joules = {why: max(calc.energy(r, n[:2], rpm[n[:2]]) for n, r in calc.candidates())
              for why, rpm in (("trip", trip), ("free", free))}
    swings = [calc.swing(drive, rotor, lever) for name, rotor in calc.candidates() for drive, lever in
              calc.LOCKED.values() if drive == name[:2]]
    late = f"{min(ms for _, ms in swings):.1f} to {max(ms for _, ms in swings):.1f} ms"
    heavy = [calc.swing("X4", dict(calc.candidates())["X4, maker's figure"], lever)[0] for lever in (160.0, 110.0)]
    joints = ("hip pitch", "X4"), ("hind knee", "X4"), ("roll", "X4"), ("hind knee", "X6")
    hip, knee, roll, knee_x6 = ([100 - round(100 * share) for share in calc.on_the_leg(*one)] for one in joints)
    air = calc.constants()["mount_to_air"]
    cooler = {joint: 100 * (1 - air[joint]["X4"] / air["rig"]["X4"]) for joint in ("hip_pitch", "hind_knee", "roll")}
    limit, hot = ({n: calc.speeds(n)["the controller's limit"] for n in m.ARM}, load()["temperature_c"])
    small = math.hypot(calc.CELL_ERROR, calc.CELL_DRIFT) * calc.CELL_N * m.ARM["X4"] / 1000
    cool, least = calc.both(calc.WALK[calc.PLANNED]["hind knee"], "hind knee")
    apart = round(100 * (1 - least / cool))
    numbers = {
        BEFORE: "before the calibration",
        f"warns at {hot['warn']} °C and stops the drive at {hot['limit']} °C": "too hot",
        f"The robot's own limits, {hot['warn']} and {hot['limit']} °C in a warm room, are already in": "hold on the robot",
        f"limit, {limit['X4']:g} rpm with an X4 and {limit['X6']:g} rpm with an X6": "braking",
        f"errs by {small:.2f} N·m in the {m.ARM['X4']:.0f} mm hole": "small motors",
        f"At {trip['X4']:g} rpm (X4) or {trip['X6']:g} rpm (X6) the controller": "speed at which it switches off",
        f"moves at {max(trip.values()) * calc.RPM * m.DISC_D / 2000:.1f} m/s, and disc and rotor hold "
        f"{joules['trip']:.0f} J": "disc at that speed",
        f"an X4 could reach {free['X4']:.0f} rpm and {joules['free']:.0f} J": "disc without the controller",
        f"keep turning for {slowest():.0f} seconds": "disc after a stop",
        f"swings at {min(hz for hz, _ in swings):.0f} to {max(hz for hz, _ in swings):.0f} Hz and delays the reading "
        f"by {late}": "swing of the locked arm",
        f"the rig adds {late}": "delay",
        "the arm then swings at {:.0f} Hz and not at {:.0f}".format(*heavy): "longer lever for the heavy rotor",
        f"it cools about {cooler['hip_pitch']:.0f} % less than the rig, and a drive holds {hip[0]} % less": "hip pitch",
        f"cool it about {cooler['hind_knee']:.0f} % less than the rig, and a drive holds {knee[0]} % less": "hind knee",
        f"An X6 at the knee holds {knee_x6[0]} % less": "hind knee, X6",
        f"it cools about {cooler['roll']:.0f} % less, and a drive holds {roll[0]} % less torque there": "roll",
        f"{cool} N·m and {least} N·m must be told apart, and they are {apart} % apart": "table of questions",
        f"hardly moves, it is {hip[1]} % at the hip pitch and {knee[1]} % at the knee": "the leg's plates at their worst",
        f"without any resistance would lose {hip[2]} % and {knee[2]} %": "the same, and all heat reaches the plate",
        f"the {cool} and {least} N·m between which the rig has to [decide](#what-the-answers-decide) are {apart} % apart":
            "the same, below",
        f"| {SIZE_OF_CELL}, M8 threads |": "load cell",
        f"| {bought.BRACKETS[0]:g} to {bought.BRACKETS[1]:g} mm thick at the screw |": "brackets",
        f"{m.HOUSING_Y - z.top - sheet:.0f} mm in front of the disc": "sheet to disc",
        f"{m.HOUSING_Y - z.face - m.BOLT_L - sheet:.0f} mm in front of the center bolt": "sheet to bolt",
        f"stands {m.GUARD_Y - METRIC.guard[1] / 2 - m.STOP[1] - 34:.0f} mm in front of the sheet": "stop button",
        f"it is {tape - m.DISC_D / 2:.0f} mm to the disc and {tape - tip:.0f} mm to the tip of the arm": "tape",
        f"is {METRIC.guard[0]:.0f} mm wide and high, the disc {m.DISC_D:.0f} mm": "sheet",
        f"{calc.plate_area('X4'):.0f} cm² (X4) or {calc.plate_area('X6'):.0f} cm² (X6)": "drive plates",
        f"press with {force['X4']:.0f} N and {force['X6']:.0f} N": "forces",
        f"{calc.ROBOT['X4']:g} N·m from an X4 and {calc.ROBOT['X6']:g} N·m from an X6": "torque a program may ask for",
        f"jump by {calc.JUMP['X4']:g} N·m at most with an X4 and by {calc.JUMP['X6']:g} N·m with an X6": "jump",
        f"on the X4 by friction up to {holds['Spacers on the output, friction alone, X4']:.0f} N·m": "output of the X4",
        f"all together hold about {holds['Spacers on the output after a slip, X4']:.0f} N·m": "after a slip",
        f"twelve M4 screws hold {holds['Spacers on the output, friction, X6']:.0f} N·m": "output of the X6",
        f"{calc.weight_torque('X4'):.2f} N·m with the 110 mm hole, {calc.weight_torque('X6'):.2f} N·m with the 160 mm":
            "weight of the arm",
        f"corrected by {calc.weight_torque('brake'):.2f} N·m": "weight, brake",
        f"each clamp has to hold {calc.tipping(calc.ROBOT['X6'], 'X6')['clamp']:.0f} N": "clamps",
        f"X6's peak of {calc.PEAK['X6']:g} N·m it is {calc.tipping(calc.PEAK['X6'], 'X6')['clamp']:.0f} N":
            "clamps, peak",
        "can heat one winding by {:.0f} % more at most, which is {:.0f} % of the torque".format(
            *(share * max(calc.rotor_steps(n)[2] for n in m.ARM) for share in (100, 50))): "three positions",
        "by {:.2f}° at 110 mm, which is {:.0f}° at the X4's rotor".format(*calc.rotor_steps("X4")): "one turn, X4",
        "160 mm it is {:.2f}°, or {:.0f}° at the X6's rotor".format(*calc.rotor_steps("X6")): "one turn, X6",
        f"plus {calc.inertias()['disc with ring and screws'] - calc.disc_formula(METRIC)[1]:.5f} kg·m²":
            "ring and screws",
        f"extra for about ${prices.sums()['brake'][1]:.0f}": "price of the brake",
        f"{calc.disc_formula(METRIC)[0] / METRIC.plate:.3f} kg for each millimeter": "what the disc says about the scale",
    }
    arm = Assembly("arm")
    m.add_arm(arm, "X4", METRIC)
    bare = sum(calc.weight(i) * cq.Shape.centerOfMass(i.shape).x for i in arm.items if i.group == "held")
    numbers[f"the friction is less than {bare * calc.G / 1000:.1f} N·m"] = "arm without the load line"
    missing = [f"{what}: {words!r}" for words, what in numbers.items() if words not in text]
    assert not missing, "\n".join(missing)


def anchors(path: Path) -> set[str]:
    """The names that GitHub gives to the headings of a page."""
    heads = re.findall(r"^#+ (.+)$", path.read_text(), re.M)
    return {re.sub(r"[^\w\- ]", "", h.lower()).replace(" ", "-") for h in heads}


def test_every_link_leads_somewhere():
    for page in (build.GUIDE, README):
        for link in re.findall(r"\]\((?!http)([^)]+)\)", page.read_text()):
            path, _, anchor = link.partition("#")
            target = (page.parent / path).resolve() if path else page
            if target.parent == build.GUIDE.parent and target.name.startswith(OTHERS) and not target.exists():
                continue
            assert target.exists(), f"{page.name}: {link}"
            assert not anchor or anchor in anchors(target), f"{page.name}: {link}"


def test_the_guide_shows_every_part_and_every_picture():
    text, bill = build.GUIDE.read_text(), m.bill()
    assert set(re.findall(r"TR-R-\d+", text)) == set(bill["made"])
    pictures = {p.name for p in (build.GUIDE.parent / "images/rig").iterdir()}
    used = set(re.findall(r"images/rig/([\w-]+\.png)", text + README.read_text()))
    assert used == pictures
    # what only the X6 needs stands in the text, not in a table
    missing = [key for key in bill["bought"] if f"`{key}`" not in text and key not in (
        "RMD-X6-P20-60-E", "ISO4762-M3x14-12.9")]
    assert missing == [] and "M3 × 14" in text


def test_the_steps_of_the_guide_use_no_more_than_the_bill_has():
    bill, used = m.bill()["bought"], {}
    for step, found in m.by_step().items():
        for key, (n, _) in found.items():
            if key in bill and step <= 8:                   # steps 9 to 11 use the same things one after the other
                used[key] = used.get(key, 0) + n
    assert all(n <= bill[key]["quantity"] for key, n in used.items())


def test_the_bill_holds_what_the_specification_asks_for():
    bill = m.bill()["bought"]
    assert all(e["quantity"] > 0 and e["text"] and e["where"] for e in bill.values())
    assert bill["RMD-X4-P36-36-E-L"]["again"] == "leg" and bill["RMD-X6-P20-60-E"]["again"] == "robot"
    assert bill["LOADCELL-S-50KG"]["again"] == "leg"
    assert {k for k, e in bill.items() if e.get("only_for")} == {
        "CORK-COASTER-100x6", "F8-16M", "DIESPRING-20x10x25-RED", "TAPE-DOUBLE-SIDED"}


def test_the_prices_stay_within_the_limits():
    found = prices.sums()
    assert found["mechanics"][1] <= prices.MECHANICS_MOST and found["brake"][1] <= prices.BRAKE_MOST
    text = plain(build.GUIDE)
    assert f"about ${round(found['mechanics'][1], -1):.0f} for everything" in text
    assert f"which cost about ${round(found['drives'][1], -2):.0f}" in text
    assert f"The brake of step 11 is an extra for about ${found['brake'][1]:.0f}" in text
    # one shop's example, 4 x 2 in of 1/4 in aluminium: $7.23 as cut, about $13 with its edges and holes finished
    price = prices.laser_price(101.6, 50.8, 2 * (101.6 + 50.8), 6.35, "6061-T6 aluminium")
    assert 7.23 < price < 13


def test_the_readme_says_how_thin_the_margin_is():
    """The likely sum keeps the owner's limit. What the README says about dear offers has to be true as well."""
    left = prices.whole_rig()[prices.LEFT][1]
    rows = {key: row for group in prices.lines().values() for row in group for key in row["parts"]}
    rows |= {row["id"]: row for row in yaml.safe_load(prices.ELECTRICS.read_text())["electrics"]}

    def more(key: str) -> float:
        return (1 + prices.TAX) * (rows[key]["high"] - rows[key]["price"])

    pairs = sorted(more(key) for key in ("RMD-X4-P36-36-E-L", "LOADCELL-S-50KG", "ODRIVE-REGEN-CLAMP", "XALK178F"))
    assert 0 < pairs[-1] < left < min(more("RMD-X6-P20-60-E"), pairs[0] + pairs[1])
    text = plain(README)
    assert f"but only by ${left:.0f}" in text
    for key, name in (("LOADCELL-S-50KG", "load cell"), ("ODRIVE-REGEN-CLAMP", "clamp"), ("XALK178F", "stop button")):
        assert f"a {name} for ${rows[key]['high']:.0f}" in text


def test_a_rig_that_costs_too_much_is_caught(monkeypatch):
    monkeypatch.setattr(prices, "TARGET", prices.whole_rig()[prices.EVERYTHING][1] - 1)
    assert [x for x in prices.problems() if x.startswith("the whole rig")]


def test_nothing_points_to_the_larger_bench():
    """That bench is not built, and its files will go."""
    for page in (build.GUIDE, *(ROOT / "cad/rig").glob("*.*")):
        assert not re.search(r"cad/bench|cad\.bench|build-the-bench|wire-the-bench|TR-B-", page.read_text()), page.name


def test_everything_fits_turns_freely_and_is_strong_enough(long_check):
    assert long_check.result() == []


def test_a_plate_on_a_grid_cools_like_the_formula_says():
    """leg_heat.py is made for the leg, whose plates no formula can describe. On the rig's plate both must agree."""
    for name in m.ARM:
        assert leg_heat.rig(name) == pytest.approx(calc.heat_paths()[f"drive plate {name}, painted"], rel=0.02)


def test_the_swing_of_the_locked_arm_by_hand():
    """Rotor on a spring: the frequency from the stiffness, and the delay that the README tells to subtract."""
    for name, rotor in calc.candidates():
        drive = name[:2]
        stiff = calc.locked_stiffness(m.ARM[drive])
        inertia = rotor + calc.inertias()[f"adapter {drive}"] + calc.inertias()["arm with ring and screws"]
        hertz, late = calc.swing(drive, rotor, m.ARM[drive])
        assert hertz == pytest.approx(math.sqrt(stiff / inertia) / (2 * math.pi), rel=0.05)
        assert late == pytest.approx(1000 * 0.072 / hertz, rel=0.05)
