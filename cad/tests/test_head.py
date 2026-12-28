# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks of the head: neck, skeleton and desk stand. Run from the root of the repository:

    python -m pytest cad/tests/test_head.py

It takes under a minute. It compares the files with each other, spoils things on purpose, and looks at what other people
rely on. The long checks are in cad.head.check: every screw, every gap at every angle. `python -m cad.head.build --check`
draws all parts again and says which file is old.
"""

import json
import math
import os
import re
import sys
from functools import lru_cache
from itertools import product
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")      # before numpy: small matrices are faster with one thread

import cadquery as cq
import manifold3d
import numpy as np
import pytest
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.body import room  # noqa: E402
from cad.common.assembly import Item  # noqa: E402
from cad.common.clearance import mesh  # noqa: E402
from cad.common.credit import CREDIT, SOURCE  # noqa: E402
from cad.head import bought, build, calc, check, jaw, layout as L, model, mounts, neck, order, prices, stand, sweep  # noqa: E402
from firmware.head import generate  # noqa: E402

HEAD = ROOT / "cad/head"
E = L.SPEC
PAGES = [HEAD / name for name in ("README.md", "INTERFACE.md", "PARTS.md", "ASSEMBLY.md", "CALCULATIONS.md")]


# --- the numbers ------------------------------------------------------------------------------------------------------

def test_the_numbers_add_up():
    assert calc.problems() == [] and prices.problems() == []


@pytest.mark.parametrize("spoil, says", [
    (lambda m: m.setitem(L.CLUTCH, "pitch", (1.4, *L.CLUTCH["pitch"][1:])), "clutch of the nod"),
    (lambda m: m.setitem(L.CLUTCH, "yaw", (1.0, 24.0, 6, 0)), "its springs lie flat"),
    (lambda m: m.setitem(L.CLUTCH, "jaw", (0.3, *L.CLUTCH["jaw"][1:])), "corner of the mouth"),
    (lambda m: m.setitem(calc.SKIN, "neck_roll", (0.36, calc.SKIN["neck_roll"][1])), "with everything on it"),
    (lambda m: m.setattr(calc, "PULL", 45.0), "tips at"),
    (lambda m: m.setattr(calc, "NYLON_BREAKS", 24.0), "MPa when somebody pushes"),
    (lambda m: m.setattr(L, "LID_STOP", (-3.0, 130.0)), "the table ends before its stops")])
def test_a_wrong_number_is_caught(monkeypatch, spoil, says):
    spoil(monkeypatch)
    if says == "the table ends before its stops":           # a lid has no table of its own: give it one that is too short
        drive = calc.drives()
        drive["left_lid"] = {"table": [[-3, -3], [125, 125]]}
        monkeypatch.setattr(calc, "drives", lambda: drive)
    assert any(says in text for text in calc.problems()), calc.problems()


def test_the_layout_is_the_one_that_everybody_reads():
    """robot/expression.yaml repeats the axes of lids and brows. The whole chain must bring a point to the same place."""
    assert set(L.CHAIN) == {n for n, j in E["joints"].items() if j["parent"] in {"trunk", *L.CHAIN} and not n.startswith("tail")}
    pose = {name: 0.4 * E["joints"][name]["stop_deg"][k % 2] for k, name in enumerate(L.POSE)}
    for name in L.CHAIN:
        way, link = np.eye(4), name
        while link != "trunk":
            way, link = room.turn(link, pose[link]) @ way, E["joints"][link]["parent"]
        for point in ((400.0, 30.0, 60.0, 1.0), (300.0, -90.0, 190.0, 1.0)):
            assert np.allclose(way @ point, L.where(name, pose) @ point, atol=0.01), name


def test_the_robot_s_list_carries_what_is_drawn():
    """Grams and dollars of the head in robot/expression.yaml against the bill, entry by entry."""
    parts, drawn = E["parts"], prices.bill()["entries"]
    for name, entry in drawn.items():
        cables = calc.EXTRAS["trunk"][0] if name == "neck_foot" else 0.0           # their lower ends
        assert parts[name]["kg"] == pytest.approx(entry["kg"] + cables, abs=0.001), name
        if name != "head_controller":                                             # its price stands in electrical/head
            assert entry["usd"] - 1 <= parts[name]["usd"] <= 1.12 * entry["usd"] + 1, name
    listed = {name: p["kg"] for name, p in parts.items() if p["place"] == "head" and p["status"] != "option"}
    assert set(listed) - set(drawn) == {"head_skin", "neck_cable", "frill_light", "head_touch"}
    assert sum(listed.values()) == pytest.approx(calc.on_robot()["head"], abs=0.003)
    assert calc.on_robot()["head"] + parts["moving_frill"]["kg"] <= calc.most_on_robot()        # D79: it fits later


def test_the_strength_was_calculated_for_the_parts_of_today():
    """cad.head.stress takes long, so its numbers are kept in a file. It notes how heavy each part was."""
    made = prices.bill()["made"]
    for number, grams in calc.stresses()["grams"].items():
        assert made[number]["grams_each"] == pytest.approx(grams, abs=0.5), f"{number} has changed: run python -m cad.head.stress"


def test_no_servo_can_make_its_clutch_slip(monkeypatch):
    """The firmware's own reader compares the force that it allows each servo with the clutches in drive.yaml."""
    joints = {j["name"]: j for j in generate.load(ROOT)["joints"]}
    assert set(joints) == set(L.POSE)
    read = generate.read

    def weaker(path):
        data = read(path)
        if path.name == "drive.yaml":
            data["joints"]["neck_yaw"]["clutch_nm"] = 0.9
        return data
    monkeypatch.setattr(generate, "read", weaker)
    with pytest.raises(Exception, match="neck_yaw.*slip"):
        generate.load(ROOT)


def test_the_face_keeps_what_the_owner_chose():
    """D78: five moods on a picture. Edge of the lid over the middle of the eye, and the angle of each brow, in degrees."""
    chosen = {"CALM": (42, 0, 0), "CURIOUS": (62, -4, 22), "WORRIED": (24, 22, 22), "GRUMPY": (18, -22, -22), "SURPRISED": (64, 22, 22)}
    moods = yaml.safe_load((ROOT / "firmware/head/head.yaml").read_text())["moods"]
    for name, (edge, *brows) in chosen.items():
        assert L.LID_EDGE_OPEN - moods[name]["lids"] * L.LID_RANGE[1] == pytest.approx(edge, abs=2.0), name
        assert moods[name]["brows"] == brows, name
    # the front end goes up with a positive angle: that is what tells worried from grumpy
    front = np.array([*L.eye(20.0, L.BROW_AT[1], 25.0), 1.0])
    for side, s in (("left", 1), ("right", -1)):
        at = front * (1, s, 1, 1)
        up = {q: (np.linalg.inv(L.where("neck_roll", {})) @ L.where(f"{side}_brow", {f"{side}_brow": q}) @ at)[2] for q in (-22.0, 0.0, 22.0)}
        assert up[22.0] > up[0.0] + 10 > up[-22.0] + 20, side


# --- the room that a face leaves free ---------------------------------------------------------------------------------

@lru_cache
def swept(name: str) -> manifold3d.Manifold:
    solid = sweep.read_stl(HEAD / f"room/{name}.stl")
    assert solid.status() == manifold3d.Error.NoError and solid.volume() > 0
    return solid


def inside(name: str, points) -> np.ndarray:
    """mm3 of a small ball around each point that lie in the swept room."""
    ball = manifold3d.Manifold.sphere(0.5, 12)
    return np.array([(swept(name) ^ ball.translate(np.array(p, float))).volume() for p in points])


def test_every_pad_can_be_reached():
    """Nothing sweeps over the place where a skin is screwed on, and there is room for its wall."""
    for m in mounts.mounts():
        if m.nut:
            out = np.array(m.out, float) / np.linalg.norm(m.out)
            assert inside("jaw" if m.group == "jaw" else "skull", [np.array(m.at) + out * h for h in (1.0, 2.5)]).max() == 0, m.name


def test_the_swept_room_holds_neck_and_legs():
    """What must be in it: axle and tube of the neck, foot, port and the loop of the cables, and the hips under the chin."""
    assert inside("skull", [(324, 0, 80), (324, 0, 100), (285, 25, 60), (262, 0, 26), (296, 0, 119)]).min() > 0
    assert inside("jaw", [(345, 0, 60), (405, 0, -10)]).min() > 0
    assert inside("jaw", [(480, 0, 40)]).max() == 0                         # the beak is free


def test_the_room_that_the_head_sweeps_over_the_body():
    """Seen from the body: chin and frill of the animal at rest and in a turn are in it. Port, legs and the reserved boxes are not,
    but for the 3 mm that section 5 of INTERFACE.md names."""
    turned = L.where("neck_roll", {"neck_yaw": 30.0}) @ (230.0, 120.0, 230.0, 1.0)
    assert inside("body", [(430, 30, 12), (230, 0, 268), turned[:3]]).min() > 0
    assert (swept("body") ^ room.legs_near("fore")).volume() < 1.0
    for name, spec in E["room"].items():
        if spec["with"] == "trunk" and name not in ("neck_column", "neck_pivot"):
            less = 3.0 if name in ("cable_front", "cable_chest") else 0.1
            assert (swept("body") ^ room.box([[a + less, b - less] for a, b in spec["box"]])).volume() < 1.0, name


def test_a_weight_can_stand_in_for_the_head():
    """Until the head is built (D82). The two lines about it in INTERFACE.md say what robot/expression.yaml says, and the box fits
    between the front legs."""
    text = " ".join((HEAD / "INTERFACE.md").read_text(encoding="utf-8").split())
    kg, ahead, above = map(float, re.search(r"\*\*([\d.]+) kg, center of mass (\d+) in front of the middle of the port's face and (\d+) above", text).groups())
    x0, x1, aside, z0, z1 = map(float, re.search(r"a box from x = (\d+) to (\d+), (\d+) to each side, z = (\d+) to (\d+)", text).groups())
    whole, port = E["mass"]["neck_port"]["with_skin"], E["ports"]["places"]["neck"]["at"]
    assert (kg, port[0] + ahead, port[2] + above) == (whole["kg"], whole["at"][0], whole["at"][2])
    assert f"{kg:g} kg on the neck port, with its center of mass {ahead:g} mm in front of the middle of the port and {above:g} mm above it" in \
        " ".join((ROOT / "docs/expression.md").read_text(encoding="utf-8").split())
    assert np.allclose([(x0 + x1) / 2, (z0 + z1) / 2], [whole["at"][0], whole["at"][2]], atol=4.0)
    assert room.box([[x0, x1], [-aside, aside], [z0, z1]]).min_gap(room.legs_near("fore"), 30.0) > 15.9


def test_the_neck_stays_in_the_room_that_the_robot_keeps_for_it():
    """All corners of the nodding parts, at both stops."""
    boxes = [np.array(E["room"][n]["box"], float) for n in ("neck_port", "neck_base", "neck_column", "neck_pivot")]
    pivot = neck.cradle().solid.val().BoundingBox()
    for pitch, x, y, z in product(L.STOP["neck_pitch"], (pivot.xmax - 4, L.PX), (-34.0, 34.0), (L.PZ, L.PZ - 40)):
        at = (L.where("neck_pitch", {"neck_pitch": pitch}) @ (x, y, z, 1.0))[:3]
        if abs(at[0] - L.PX) < 26 and 28 < at[2] < 106:
            assert any((b[:, 0] <= at).all() and (at <= b[:, 1]).all() for b in boxes), (pitch, at)


# --- parts that are spoiled -------------------------------------------------------------------------------------------

@lru_cache
def foot() -> model.Head:
    """The first two steps of the neck: enough to show that a mistake is found."""
    a = model.Head("foot")
    a.add("foot plate", neck.foot_plate(), group="port")
    a.add("base", neck.base(), group="trunk")
    a.nuts("base")
    for q, f in enumerate(neck.base().tagged("magnet")):
        a.add(f"magnet {q + 1}", bought.magnet(), model.turned(f.at, (1, 0, 0), (0, 0, 1)), group="trunk")
        a.screw(f"magnet screw {q + 1}", bought.Screw("M3", 10, head="flat"), f.at, (0, 0, 1), "trunk")
    return a


def spoiled(name: str, thing=None, by=(0.0, 0.0, 0.0)) -> model.Head:
    a = model.Head("spoiled")
    a.items = [type(i)(i.name, i.thing, i.loc, i.group, i.step) for i in foot().items]
    if name:
        a[name].thing = thing or a[name].thing
        a[name].loc = cq.Location(cq.Vector(*by)) * a[name].loc
        a[name]._shape = None
    return a


def test_wrong_screws_and_parts_that_overlap_are_caught():
    good = spoiled("")
    assert good.check_screws(grip=model.GRIP) + good.check_overlaps() == []
    short = spoiled("magnet screw 1", bought.Screw("M3", 5, head="flat"))
    assert any("magnet screw 1" in text for text in short.check_screws(grip=model.GRIP))
    low = spoiled("base", by=(0.0, 0.0, -0.4))
    assert any("foot plate" in text for text in low.check_overlaps())


@lru_cache
def jaw_alone() -> model.Head:
    a = model.Head("jaw")
    a.add("jaw frame", jaw.frame(), group="jaw")
    return a


def test_a_skin_in_the_way_of_the_jaw_is_caught(monkeypatch):
    """moving() takes parts of a skin. It must see the block that the jaw runs into, and must not see the one beside it."""
    monkeypatch.setattr(model, "head", jaw_alone)
    monkeypatch.setattr(check, "pairs", lambda: [("neck_roll", "jaw", ("jaw",))])
    block = bought.Bought("block", "a piece of a skin", cq.Workplane().box(8, 8, 8))
    for name, x, z, wrong in (("under the rail", 440.0, 22.0, True), ("over the snout", 440.0, 110.0, False), ("just clear", 440.0, 58.0, False)):
        found = check.moving(extra=(Item(name, block, cq.Location(cq.Vector(x, 27.0, z)), "neck_roll"),))
        assert bool(found) == wrong, found


def test_a_piece_that_cannot_come_out_is_caught(monkeypatch):
    """cad.head.order takes the head apart. Here it gets the foot of the neck: as it is, with a piece that the order forgets, and
    with a plate under the magnets."""
    def wrong(*more: str, extra: tuple[Item, ...] = ()) -> list[str]:
        a = spoiled("")
        a.items += extra
        order._mesh.cache_clear()
        monkeypatch.setattr(model, "neck", lambda: a)
        monkeypatch.setitem(order.ORDER, "neck", order.Do("Foot", ("base", *more, "base/* nut/*", "magnet ?", "magnet screw ?")))
        found = order.goes_together("neck", show=False)
        order._mesh.cache_clear()
        return found
    assert wrong() == ["neck: foot plate is not in the order"]
    x, y, z = L.FOOT
    plate = Item("shelf", bought.Bought("shelf", "a shelf in the way", cq.Workplane().box(90, 90, 3)), cq.Location(cq.Vector(x, y, z - 4)), "trunk")
    found = wrong("foot plate", "shelf", extra=(plate,))
    assert any("magnet 1 does not come out" in text for text in found) and any("no tool reaches magnet screw 1" in text for text in found), found


def test_the_lamp_of_the_servos_is_seen_from_outside():
    """The daily test looks at it. Nothing may stand between it and the hole in the right cheek."""
    x, z = stand.LAMP
    ray = manifold3d.Manifold.cylinder(600, 1.5, quality=16).rotate((90, 0, 0)).translate((x, 300, z))     # along y
    hit = [i.name for i in model.stand().items if (mesh(i.shape, 0.2) ^ ray).volume() > 0.01]
    assert set(hit) <= {"stand board", "left cheek"}, hit


# --- what other people read -------------------------------------------------------------------------------------------

def anchors(text: str) -> set[str]:
    out = set()
    for line in re.sub(r"```.*?```", "", text, flags=re.S).splitlines():
        if m := re.match(r"#+ (.*)", line):
            words = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", m[1]).lower()
            out.add(re.sub(r"[^\w\- ]", "", words).strip().replace(" ", "-"))
    return out


@pytest.mark.parametrize("page", PAGES, ids=lambda p: p.name)
def test_links_lead_somewhere(page):
    text = page.read_text(encoding="utf-8")
    for link in re.findall(r"\]\(([^)\s]+)\)", re.sub(r"```.*?```", "", text, flags=re.S)):
        if link.startswith("http"):
            continue
        path, _, part = link.partition("#")
        target = (page.parent / path).resolve() if path else page
        assert target.exists(), link
        if part:
            assert part in anchors(target.read_text(encoding="utf-8")), link


def test_tables_say_what_the_programs_say():
    """The order of neck and skull needs every part drawn. build --check looks at those two."""
    for name, tables in build.PAGES.items():
        text = (HEAD / name).read_text(encoding="utf-8")
        for marker, content in tables.items():
            if marker not in ("neck", "skull"):
                assert calc.fill(text, f"build.py: {marker}", content()) == text, f"{name}, {marker}: run python -m cad.head.build"


def test_every_file_for_a_workshop_is_there_and_none_is_left_over():
    made = json.loads((HEAD / "bill.json").read_text())["made"]
    seen = set()
    for folder in ("machine/head", f"print/{build.PRINTED}"):
        parts = json.loads((ROOT / folder / "manifest.json").read_text())["parts"]
        assert {p.name for p in (ROOT / folder).iterdir() if p.is_file()} == {"manifest.json"}.union(*(p["files"] for p in parts.values()))
        seen |= set(parts)
    assert seen == set(made) and all((ROOT / p["file"]).exists() for p in made.values())
    assert set(made) >= {"TR-H-101", "TR-H-201", "TR-H-301", "TR-H-401", "TR-H-601"}


def test_pictures_are_small_enough_and_all_are_shown():
    text = "".join(p.read_text(encoding="utf-8") for p in PAGES)
    for path in (HEAD / "pictures").iterdir():
        assert path.name in text, f"{path.name} is on no page"
        assert path.stat().st_size < 400_000 and Image.open(path).width <= 1600, path.name


def test_the_credit_can_be_read_on_the_stand():
    words = (ROOT / "cad/head/stand.py").read_text(encoding="utf-8")
    assert "engrave_credit(" in words and CREDIT and SOURCE.startswith("https://")
