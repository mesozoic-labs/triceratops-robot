"""Checks of the hind leg. Run from the root of the repository: python -m pytest cad/tests/test_leg.py

They take one to two minutes. The full check and the stress calculation take three quarters of an hour together, so
this file only asks whether their stored results belong to today's leg.
"""

import json
import math
import re
import sys
from collections import Counter
from dataclasses import replace
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.common.assembly import Assembly  # noqa: E402
from cad.common.export import write  # noqa: E402
from cad.common.fasteners import Screw, pin  # noqa: E402
from cad.common.part import Part  # noqa: E402
from cad.leg import build, cables, check, masses, strength, stress  # noqa: E402
from cad.leg import layout as L  # noqa: E402
from cad.leg import model as M  # noqa: E402
from cad.leg.assembly import EXTRA, bill, changes, fingerprint, leg, needed  # noqa: E402
from cad.leg.steps import JOINTS, STEPS  # noqa: E402
from robot.definition import load  # noqa: E402

README = ROOT / "cad/leg/README.md"
# Chapters that other people write. A link to one of them may point to a file that is not there yet.
OTHERS = ("03-", "10-", "11-", "13-")


@pytest.fixture(scope="module")
def a() -> Assembly:
    return leg()


def part_of(a: Assembly, *names: str) -> Assembly:
    """A leg that has only these things, which may then be spoiled: the real one is shared by all tests."""
    out = Assembly("spoiled")
    out.items = [type(i)(i.name, i.thing, i.loc, i.group, i.step) for i in a.items if i.name.startswith(names)]
    return out


# --- the shape of the leg ---------------------------------------------------------------------------------------------

def test_the_linkage_closes_at_every_knee_angle():
    rod_length = 1000 * load()["geometry"]["hind"]["rod_length"]
    x, z = L.polar(L.CRANK_R, L.CRANK_A)
    crank_pin, link_pin = (np.array([at[0] + x, 0.0, at[1] + z, 1.0]) for at in (L.AXIS_K, L.KNEE))
    for flexion in np.linspace(*check.hard("flexion"), 10):
        q = (0.0, 0.0, float(flexion), 0.0)
        ends = L.place("crank", q) @ crank_pin, L.place("shank", q) @ link_pin
        assert np.linalg.norm(ends[0] - ends[1]) == pytest.approx(rod_length, abs=1e-3)
        # the rod itself moves along with both of its pins
        assert np.allclose(L.place("rod", q) @ crank_pin, ends[0], atol=1e-3)
        assert np.allclose(L.place("rod", q) @ link_pin, ends[1], atol=1e-3)


def test_the_leg_fits_the_robot(a):
    """Foot on the floor, and the hip's plate with its four holes where the stand and the robot expect them."""
    sole, foot = a["sole"].shape.BoundingBox(), load()["geometry"]["foot"]
    assert sole.zmin == pytest.approx(L.FLOOR_Z, abs=0.05)
    assert sole.xlen == pytest.approx(1000 * (foot["sole_straight"] + 2 * foot["sole_radius"]), abs=1.0)
    spine = a["spine"]
    assert spine.shape.BoundingBox().ymin == pytest.approx(-120.0, abs=0.01)
    holes = sorted((round(f.at[0], 2), round(f.at[2], 2)) for f in spine.features() if f.tag == "interface")
    assert holes == [(-20.0, -15.0), (-20.0, 25.0), (20.0, -15.0), (20.0, 25.0)]


# --- everything fits --------------------------------------------------------------------------------------------------

def test_every_dowel_and_one_screw_of_every_joint_holds(a):
    """The full check looks at every screw. These thirty-odd take a third of the time."""
    first = {i.name.rsplit("/", 1)[0]: i.name for i in reversed(a.items) if isinstance(i.thing, Screw)}
    assert check.with_stand(a).check_screws(only=frozenset(first.values())) == []
    assert check.dowels(a) == []


def test_no_two_parts_take_the_same_room(a):
    assert check.overlaps(a) == []


def test_the_leg_moves_from_stop_to_stop(a):
    assert check.stops(a) == []
    assert check.tight(a, check.sweep(a, 1)) == []


def test_the_free_cables_keep_their_bend():
    for name, found in cables.bends(n=5).items():
        assert found["tightest_bend_mm"] >= cables.BEND, name


def test_the_zero_pins_hold_a_joint_within_a_tenth_of_a_degree():
    for joint, (_, likely, worst) in check.zero_error().items():
        assert likely < 0.1 and worst < 0.15, joint


def test_the_lower_link_is_the_same_for_both_legs():
    """Its plates mirror each other in every hole, so the right leg needs no new part there."""
    def holes(which: str) -> list[tuple]:
        flip = which == "inner"
        return sorted((f.tag, f.d, round(f.depth, 3), round(f.at[0], 3), round(f.at[1], 3),
                       round(M.LINK_T - f.at[2] if flip else f.at[2], 3), f.into[2] * (-1 if flip else 1))
                      for f in M.link_plate(which).features)
    assert holes("outer") == holes("inner") and build.right_leg(M.link_plate("outer")) == "same, as inner plate"
    assert L.LINK_OUT == tuple(-y for y in reversed(L.LINK_IN))


# --- wrong legs -------------------------------------------------------------------------------------------------------

def test_a_drive_that_is_turned_on_its_plate_is_caught(a):
    spoiled = part_of(a, "roll plate", "roll drive")
    names = frozenset(i.name for i in spoiled.items if i.name.startswith("roll plate/housing"))
    assert len(names) == 6 and spoiled.check_screws(only=names) == []
    spoiled["roll drive"].loc = spoiled["roll drive"].loc * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), 10.0)
    assert len([text for text in spoiled.check_screws(only=names) if "of thread" in text]) == 6


def test_a_screw_that_is_too_long_is_caught(a):
    spoiled = part_of(a, "roll plate", "roll drive")
    name = "roll plate/housing/1"
    spoiled[name].thing = Screw("M3", 16)
    assert spoiled.check_screws(only=frozenset({name})) != []


def test_a_dowel_with_two_tight_holes_or_none_is_caught(a):
    spoiled = part_of(a, "roll plate", "spine", "rear spine dowel")
    spoiled.items = [i for i in spoiled.items if "/" not in i.name]
    assert check.dowels(spoiled) == []
    plate = spoiled["roll plate"].thing
    copy = Part(plate.number, plate.name, plate.solid, material=plate.material, process=plate.process)
    copy.features = [replace(f, fit="H7") for f in plate.features]
    spoiled["roll plate"].thing = copy
    assert len([text for text in check.dowels(spoiled) if "is tight in" in text]) == 2
    spoiled["roll plate"].thing = plate
    spoiled["rear spine dowel 1"].thing = pin(4, 6)             # too short: hardly anything left in the plate
    assert check.dowels(spoiled) != []


def test_a_lower_link_that_sits_too_far_out_is_caught(a):
    def closest(shift: float) -> float:
        legs = part_of(a, "outer plate", "outer link plate")
        legs.items = [i for i in legs.items if "/" not in i.name]
        legs["outer link plate"].loc = cq.Location(cq.Vector(0, shift, 0)) * legs["outer link plate"].loc
        found = check.gaps(check.bodies(legs), [("thigh", "shank", [(0, 0, 0, 0)])])
        return min(gap.distance for gap in found.values())
    assert closest(0.0) - closest(1.0) == pytest.approx(1.0, abs=0.01) and closest(4.0) == 0.0


# --- strength, and results that belong to this leg --------------------------------------------------------------------

def test_every_factor_of_safety_is_reached():
    assert strength.problems() == []


def test_the_long_calculations_were_made_for_this_leg(a):
    stored = json.loads(check.RESULT.read_text())
    assert changes(stored["made_for"]["pitch X4, knee X4"], fingerprint(a)) == []
    assert stress.outdated() == []
    assert len(stored["variants"]) == 4 and all(v["problems"] == [] for v in stored["variants"].values())


def test_the_files_for_the_workshop_are_up_to_date():
    for group, chosen in build.groups().items():
        assert write(chosen, group, check=True, flat=build.FLAT, packed=True, small=build.SMALL) == []


def test_the_files_for_the_printer_have_no_holes():
    """In a closed mesh each edge belongs to two triangles, which run along it in opposite directions."""
    record = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("spare", "<u2")])
    for path in (ROOT / "print/leg").rglob("*.stl"):
        corners = np.frombuffer(path.read_bytes()[84:], record)["corners"].reshape(-1, 3).round(4) + 0.0    # no -0
        points, index = np.unique(corners, axis=0, return_inverse=True)
        a = index.reshape(-1, 3)
        b = np.roll(a, -1, axis=1)
        there, back = np.sort((a * len(points) + b).ravel()), np.sort((b * len(points) + a).ravel())
        assert np.array_equal(there, back) and np.all(np.diff(there) > 0), path.name


def test_no_file_is_huge():
    """Every version of these files stays in the repository for good. Engraved words need `build.SMALL`."""
    files = [p for folder in ("machine/leg", "print/leg") for p in (ROOT / folder).rglob("*") if p.is_file()]
    assert max(p.stat().st_size for p in files) < 4e6


def test_no_file_is_left_over_from_an_older_part():
    for manifest in (*ROOT.glob("machine/leg/**/manifest.json"), *ROOT.glob("print/leg/**/manifest.json")):
        parts = json.loads(manifest.read_text())["parts"].values()
        assert {p.name for p in manifest.parent.iterdir()
                if p.is_file()} == {"manifest.json"}.union(*(part["files"] for part in parts))


# --- lists and texts --------------------------------------------------------------------------------------------------

def test_the_bill_and_the_masses_are_up_to_date(a):
    stored = json.loads((ROOT / "cad/leg/bill.json").read_text())
    assert {key: stored[key] for key in ("made", "bought")} == bill(a)
    assert json.loads((ROOT / "cad/leg/masses.json").read_text()) == json.loads(build.as_json(masses.data(a)))


def test_the_steps_use_every_part_once(a):
    used = Counter()
    for step in STEPS:
        lines = needed(step.key, a)
        assert lines or step.key in ("zero", "cables"), step.key
        for line in lines:
            used[line.id] += line.quantity
    assert sum(used.values()) == len(a.items) + sum(n for _, n, _ in EXTRA)
    assert {i.step for i in a.items} <= set(range(1, len(STEPS) + 1))
    heads = {(i.name.rsplit("/", 2)[0], i.name.rsplit("/", 2)[1]) for i in a.items if isinstance(i.thing, Screw)}
    assert heads <= set(JOINTS)


def test_the_last_step_does_not_plug_the_drives_in():
    """A plug with two wires swapped destroys a drive. Chapter 12 measures every plug first."""
    text = " ".join(STEPS[-1].do)
    assert "Do not push a plug into a drive" in text and "12-wire-the-leg.md" in text


def test_every_link_leads_somewhere():
    page = README.read_text()
    anchors = {
        re.sub(r"[^\w\- ]", "", h).strip().lower().replace(" ", "-") for h in re.findall(r"^#+ (.*)$", page, re.M)
    }
    for target in re.findall(r"\]\(([^)]+)\)", page):
        if target.startswith("http"):
            continue
        path, _, anchor = target.partition("#")
        assert not path or (README.parent / path).exists() or Path(path).name.startswith(OTHERS), target
        assert not anchor or path or anchor in anchors, target


def test_the_robot_file_knows_how_wide_the_lower_leg_is():
    """robot.yaml keeps the legs apart with this distance, so the lower leg must not grow."""
    far = math.hypot(L.SOLE_STRAIGHT / 2, L.SOLE_DROP) + L.SOLE_R
    assert far < 1000 * load()["leg_clash_guard"]["min_distance"] / 2
