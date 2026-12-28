# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks of the hind leg. Run from the root of the repository: python -m pytest cad/tests/test_leg.py

They take four to five minutes, most of it for drawing the parts of both legs. The full check and the stress calculation
take hours, so this file only asks whether their stored results belong to today's leg.
"""

import itertools
import json
import math
import re
import sys
from collections import Counter
from dataclasses import replace
from pathlib import Path

import cadquery as cq
import manifold3d
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.common.assembly import Assembly  # noqa: E402
from cad.common.clearance import mesh  # noqa: E402
from cad.common.export import slug, write  # noqa: E402
from cad.common.fasteners import Screw, pin  # noqa: E402
from cad.common.lost import lost  # noqa: E402
from cad.common.part import Part  # noqa: E402
from cad.leg import build, cables, check, masses, prices, solver, steps, strength, stress  # noqa: E402
from cad.leg import layout as L  # noqa: E402
from cad.leg import model as M  # noqa: E402
from cad.leg.assembly import EXTRA, bill, changes, fingerprint, leg, needed  # noqa: E402
from cad.leg.steps import JOINTS, STEPS  # noqa: E402
from cad.rig import leg_heat  # noqa: E402
from robot.definition import load  # noqa: E402

README = ROOT / "cad/leg/README.md"
PICTURES = ROOT / "docs/guide/images/leg"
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
    sole, foot = a["sole"].shape, load()["geometry"]["foot"]
    assert sole.BoundingBox().zmin == pytest.approx(L.FLOOR_Z, abs=0.05)
    # it reaches as far from the ankle as the simulated foot
    points = np.array([p.toTuple() for p in sole.tessellate(0.02, 0.05)[0]])[:, [0, 2]]
    reach = math.hypot(foot["sole_straight"] / 2, foot["sole_centre_below_ankle"]) + foot["sole_radius"]
    assert np.linalg.norm(points - L.ANKLE, axis=1).max() == pytest.approx(1000 * reach, abs=0.05)
    spine = a["spine"]
    assert spine.shape.BoundingBox().ymin == pytest.approx(-120.0, abs=0.01)
    holes = sorted((round(f.at[0], 2), round(f.at[2], 2)) for f in spine.features() if f.tag == "interface")
    assert holes == [(-20.0, -15.0), (-20.0, 25.0), (20.0, -15.0), (20.0, 25.0)]


# --- everything fits --------------------------------------------------------------------------------------------------

def test_every_dowel_and_one_screw_of_every_joint_holds(a):
    """The full check looks at every screw. These thirty-odd take a third of the time."""
    first = {i.name.rsplit("/", 1)[0]: i.name for i in reversed(a.items) if isinstance(i.thing, Screw)}
    assert check.with_stand(a).check_screws(only=frozenset(first.values()) - set(check.SHORT_THREADS)) == []
    assert check.dowels(a) == [] and check.shafts(a) == []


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


def test_the_words_on_a_right_part_can_be_read():
    """A mirror image alone would turn them round. Their direction and their upper side look out of the metal."""
    for part in (p for g, chosen in build.groups().items() if g.endswith("right") for p in chosen):
        assert part.number.endswith("R") and all("R" in w.lines[0] or w.size < 3.5 for w in part.words)
        for w in part.words:
            out = cq.Vector(*w.reading).cross(cq.Vector(*w.up))
            ray = [part.solid.val().isInside(cq.Vector(*w.middle) + out * far, 1e-6) for far in (0.2, 1.0)]
            assert not ray[0], f"{part.number}: {w.lines} is cut from inside"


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
    spoiled["rear spine dowel 1"].thing = pin(4, 4)             # too short: 2 mm in each part
    assert check.dowels(spoiled) != []


def test_a_lower_link_that_sits_too_far_out_is_caught(a):
    def closest(shift: float) -> float:
        legs = part_of(a, "outer plate", "link box")
        legs.items = [i for i in legs.items if "/" not in i.name]
        legs["link box"].loc = cq.Location(cq.Vector(0, shift, 0)) * legs["link box"].loc
        found = check.gaps(check.bodies(legs), [("thigh", "shank", [(0, 0, 0, 0)])])
        return min(gap.distance for gap in found.values())
    assert closest(0.0) - closest(1.0) == pytest.approx(1.0, abs=0.01) and closest(4.0) == 0.0


def test_a_channel_that_the_modeler_loses_is_caught():
    """A path of several pieces serves for one sweep. The second sweep takes the last piece alone, without an error. For
    weeks the cable guide had no channel in any file."""
    start, middle, end = M.guide_path()
    def guide():
        path = cq.Workplane("XY").moveTo(*M.GUIDE_START).lineTo(*start).threePointArc(middle, end).lineTo(*M.GUIDE_END)
        solid = cq.Workplane("XZ", origin=(*M.GUIDE_START, 0)).rect(13.0, 2 * M.SADDLE_H).sweep(path)
        solid.cut(cq.Workplane("XZ", origin=(*M.GUIDE_START, M.SADDLE_H)).circle(M.SADDLE_R).sweep(path))
    assert any("a sweep has" in text for text in lost(guide))
    plate, away = M.box((0, 9), (0, 9), (0, 3)), M.ring(3.0, 0, (-1, 4), (30, 0))
    assert any("takes nothing away" in text for text in lost(lambda: plate.cut(away)))
    assert lost(M.cable_guide.__wrapped__) == []


# --- strength ---------------------------------------------------------------------------------------------------------

def bar(*edges: np.ndarray) -> solver.Mesh:
    """A block of tetrahedra with ten nodes, six in every cell of a grid. edges: where the grid has its planes."""
    grid = np.stack(np.meshgrid(*edges, indexing="ij"), -1).reshape(-1, 3)
    number, tets = np.arange(len(grid)).reshape([len(e) for e in edges]), []
    for way in itertools.permutations(np.eye(3, dtype=int)):
        steps = np.cumsum([(0, 0, 0), *way], axis=0)
        corners = [number[tuple(slice(k, n - 1 + k) for k, n in zip(step, number.shape))].ravel() for step in steps]
        order = (0, 1, 2, 3) if np.linalg.det(np.array(way)) > 0 else (0, 2, 1, 3)
        tets.append(np.stack([corners[k] for k in order], 1))
    t = np.concatenate(tets)
    ends, index = np.unique(np.sort(t[:, solver.EDGES].reshape(-1, 2), axis=1), axis=0, return_inverse=True)
    return solver.Mesh(np.r_[grid, grid[ends].mean(1)], np.c_[t, len(grid) + index.reshape(-1, 6)])


def test_the_finite_elements_agree_with_the_formula_for_a_beam():
    long, wide, high, young, push = 100.0, 6.0, 10.0, 70e3, 100.0
    m = bar(np.linspace(0, long, 26), np.linspace(0, wide, 3), np.linspace(0, high, 5))
    end = solver.patch(m, solver.skin(m), lambda p: p[:, 0] > long - 1e-6)
    loads = [(end.nodes, solver.spread(end, *load)) for load in (
        (np.array([0, 0, -push]), np.zeros(3)), (np.zeros(3), np.array([0, 1000.0, 0])))]     # 100 N, 1 N·m
    held = solver.Hold(lambda p: p[:, 0] < 1e-6, (0, 1, 2))
    elastic = np.broadcast_to(solver.Metal(young, 0.33).matrix, (len(m.t), 6, 6))
    moves, stress_ = solver.solve(m, elastic, [held], loads, np.arange(len(m.p)))
    stiff = young * wide * high ** 3 / 12
    down = moves[:, end.nodes, 2].mean(1)
    assert down[0] == pytest.approx(-push * long ** 3 / (3 * stiff), rel=0.02)
    assert abs(down[1]) == pytest.approx(1000.0 * long ** 2 / (2 * stiff), rel=0.02)
    half = np.flatnonzero((abs(m.p[:, 0] - long / 2) < 1e-6) & (m.p[:, 2] > high - 1e-6))
    bend = push * long / 2 / (wide * high ** 2 / 6)
    assert solver.mises(stress_[0, half]).mean() == pytest.approx(bend, rel=0.03)
    # the same through a cut at x = 52, as if two screws held the end there: push, pull and opening moment
    cut = stress.Screws("M3", 0, 52.0, 1, 1, (0.0, wide), (1.5, 4.5), high / 2, high / 2)
    straight, turn = cut.pulls(m, elastic, moves)
    assert np.abs(straight.sum(1)).max() < 0.1 and abs(turn[0]).sum() * high / 2 == pytest.approx(push * 48.0, rel=0.01)
    face, end_ = np.flatnonzero(abs(m.p[:, 0] - 52.0) < 1e-6), np.flatnonzero(m.middles[:, 0] > 52.0)
    beside = end_[np.isin(m.t[end_], face).any(1)]
    assert solver.across(m, elastic, moves, face, beside).sum(1)[0] == pytest.approx([0, 0, push], abs=0.1)


def test_a_finer_mesh_in_one_corner_does_not_move_a_load():
    """Forces are spread by area. Spread evenly over the nodes, they would gather where the mesh is fine."""
    even, crowded = np.linspace(0, 20, 6), np.r_[np.linspace(0, 2, 9), np.linspace(4, 20, 4)]
    force, moment, sums = np.array([30.0, -200.0, 900.0]), np.array([4e3, 7e3, -2e3]), []
    for y in (even, crowded):
        m = bar(np.linspace(0, 6, 3), y, y)
        spot = solver.patch(m, solver.skin(m), lambda p: p[:, 0] < 1e-6)
        each = solver.spread(spot, force, moment)
        sums.append(np.r_[each.sum(0), np.cross(spot.at, each).sum(0)])
        assert spot.area == pytest.approx(400.0)
    assert np.abs(sums[0] - sums[1])[:3].max() < 1e-6 and np.abs(sums[0] - sums[1])[3:].max() < 10.0        # 0.01 N·m


def test_the_loads_on_every_frame_are_in_balance():
    """To 0.01 N and 0.01 N·m. What a joint takes that can turn freely is looked at about its axis."""
    def total(name: str, s: strength.State) -> np.ndarray:
        return sum(stress.loads_of(stress.FRAMES[name], s).values(), np.zeros(6))
    def about(w: np.ndarray, at: tuple[float, float]) -> float:
        return float(w[4] - (at[1] * w[0] - at[0] * w[2]))
    def push(group: str, s: strength.State, at: np.ndarray, force: np.ndarray) -> np.ndarray:
        return stress.wrench(group, s, stress.Push(at, force))
    def same(one: np.ndarray, two: np.ndarray, what: str) -> None:
        assert np.abs(one - two)[:3].max() < 0.01 and np.abs(one - two)[3:].max() < 10.0, what
    for case in strength.CASES:
        for s in strength.states(case)[::5] if case in strength.LEAN else strength.states(case):
            what, floor = f"{case}: {s}", push("thigh", s, s.foot, s.f)
            if case in strength.IN_LEG:
                assert abs(about(total("foot", s), L.ANKLE)) < 10.0, what
                # Foot and lower link get the hardest push at one end of the sole, the drives in its middle. The way
                # between the two is a moment that no rod answers: it is left at the knee.
                arm, *_ = strength.ankle_forces(s)
                left = strength.moment_y(arm - (s.foot - stress.moved(s, "shank", L.ANKLE)), s.f)
                if not any(s.force) and not s.stop:             # the drive works against the lower leg's own inertia
                    left, floor = -s.knee_t, floor + [0, 0, 0, 0, s.knee_t, 0]
                assert abs(about(total("lower_link", s), L.KNEE) - left) < 10.0, what
            if s.stop == "pitch":
                floor = floor + push("thigh", s, stress.pitch_stop_at(s), s.stop_on_thigh)
            same(total("upper_link", s), floor, what)
            if s.stop != "flexion" or s.by_drive:           # else the leg's inertia takes a part
                floor = push("yoke", s, s.foot, s.f)
                if s.stop == "roll":
                    floor = floor + push("yoke", s, stress.roll_stop_at(), s.stop_on_yoke)
                same(total("yoke", s), floor, what)
                if s.stop != "roll":
                    same(total("hip", s), push("hip", s, s.foot, s.f), what)


def test_every_layer_that_may_slide_lies_at_its_joint():
    """A layer beside the joint changes nothing, and no result looks wrong."""
    for name, frame in stress.FRAMES.items():
        touch = {seam: stress.contact(frame, *seam) for seam in frame.seams if frame.slides}
        covered = dict.fromkeys(touch, 0.0)
        for slide in frame.slides:
            layer = slide.layer()
            box = layer.BoundingBox()
            ends = ((box.xmin, box.xmax), (box.ymin, box.ymax), (box.zmin, box.zmax))[slide.axis]
            seams = [s for s in frame.seams if s[0] == slide.axis and min(abs(s[1] - e) for e in ends) < 0.01]
            assert len(seams) == 1, f"{name}: a layer from {ends[0]:.1f} to {ends[1]:.1f} mm lies at no joint"
            covered[seams[0]] += (stress.section(mesh(layer), slide.axis, sum(ends) / 2) ^ touch[seams[0]]).area()
        for seam, area in covered.items():                  # dowels or glue hold what is left of some joints
            assert area > 0.4 * touch[seam].area(), f"{name}: {seam}"


def test_the_leg_stands_what_the_software_allows():
    """An X6 at the knee can give 60 N·m for a moment, more than this leg is made for. Its limit has to stay below."""
    limits = {j["name"]: j["torque_limit"] for j in load()["joints"] if j["leg"] in ("rl", "rr")}
    assert len(limits) == 6 and max(limits.values()) <= strength.STRONG == load()["leg_strength"]["hind"]
    # the table shows a factor of 2 at 30 N·m: that much is left at the highest torque that the leg is made for
    assert strength.NEED["peak"] * min(strength.JOINTS_NM["peak"]) / strength.STRONG > 1.6


def test_every_factor_of_safety_is_reached():
    assert strength.problems() == []


def test_the_crank_needs_all_three_dowels():
    """steps.ALWAYS lets the third dowel stay out at the hub discs. A row of the table shows that two do there."""
    crank = max(strength.two_dowels(s, "flexion", screws=4) for s in strength.states("stumble"))
    assert crank > strength.PIN_6061
    assert [r.place.part for r in strength.rows() if "if the third does not go in" in r.place.what]
    assert any("The crank TR-L-401 needs all three" in rule for rule in steps.ALWAYS)


# --- results and files that belong to this leg ------------------------------------------------------------------------

def test_the_long_calculations_were_made_for_this_leg(a):
    stored = json.loads(check.RESULT.read_text())
    assert changes(stored["made_for"]["pitch X4, knee X4"], fingerprint(a)) == []
    assert stress.outdated() == [] and leg_heat.outdated() == []
    assert len(stored["variants"]) == 2 and all(v["problems"] == [] for v in stored["variants"].values())


def test_the_files_for_the_workshop_are_up_to_date():
    for group, chosen in build.groups().items():
        assert write(chosen, group, check=True, flat=build.FLAT, packed=True, small=build.SMALL) == []


def test_the_files_hold_everything_that_is_drawn():
    """Read back from the disk. A hole or a pocket that is missing in a file shows in volume and surface."""
    for group, part in ((g, p) for g, chosen in build.groups().items() for p in chosen):
        solid = part.solid.val()
        if part.process != "print":
            found = cq.importers.importStep(str(ROOT / "machine" / group / f"{slug(part)}.step")).val()
            # What the modeler sums up for the round sole is 21 mm³ and 2 mm² off after reading. A cell has 490 or more.
            rough = 100 if part.process == "cast" else 1
            assert found.Volume() == pytest.approx(solid.Volume(), abs=0.5 * rough), part.number
            assert found.Area() == pytest.approx(solid.Area(), abs=2.0 + 0.1 * rough), part.number
            continue
        record = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("spare", "<u2")])
        path = ROOT / "print" / group / f"{slug(part)}.stl"
        points, index = np.unique(np.frombuffer(path.read_bytes()[84:], record)["corners"].reshape(-1, 3), axis=0,
                                  return_inverse=True)
        read = manifold3d.Manifold(manifold3d.Mesh(points, index.reshape(-1, 3).astype(np.uint32)))
        drawn = mesh(solid, 0.03, 0.2)
        assert read.genus() == drawn.genus(), f"{part.number}: not the same number of holes"
        apart = [p for half in (read - drawn, drawn - read) for p in half.decompose()]
        assert all(2 * p.volume() / p.surface_area() < 0.15 for p in apart), part.number      # thinner than a pocket


def test_no_part_is_hollow_inside():
    """No mill gets in there, and the powder of a printer never comes out."""
    for part in (p for chosen in build.groups().values() for p in chosen):
        assert len(part.solid.val().Shells()) == 1, part.number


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
    """Every version of these files stays in the repository for good. `build.SMALL` writes them the short way."""
    files = [p for folder in ("machine/leg", "print/leg") for p in (ROOT / folder).rglob("*") if p.is_file()]
    assert max(p.stat().st_size for p in files) < 2e6 and sum(p.stat().st_size for p in files) < 20e6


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


def test_every_bought_part_has_a_price():
    assert prices.problems(bill()["bought"]) == []


def test_every_step_has_its_picture():
    assert {p.name for p in PICTURES.glob("step-*.png")} == {f"step-{n:02d}.png" for n in range(1, len(STEPS) + 1)}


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


def test_every_step_names_its_parts(a):
    """By the number on the drawing. And no step names a part that the builder does not have yet."""
    seen = set()
    for step in STEPS:
        here = {line.id for line in needed(step.key, a) if line.id.startswith("TR-L-")}
        named = set(re.findall(r"TR-L-\d+", " ".join(step.do + step.check)))
        assert here - seen <= named, step.key
        seen |= here
        assert named <= seen, step.key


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
