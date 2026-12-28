# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks of the room kept for head, neck, tail and back. Run from the repository's root:

    python -m pytest cad/tests/test_placeholders.py

Is the room free while legs, head and tail move? Do the STEP files show what robot/expression.yaml says? Is
docs/expression.md up to date? Sums of mass and current are checked in robot/tests/test_expression.py, the drawn neck and
head in cad/tests/test_head.py. If a check says that a file is old, its message names the command that writes it again.
"""

import json
import math
import os
import re
import struct
import sys
from itertools import combinations, product
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")      # before numpy: small matrices are faster with one thread

import cadquery as cq
import numpy as np
import pytest
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.body import arrangement, envelopes, legs, room, tables  # noqa: E402
from cad.common.credit import CREDIT, SOURCE  # noqa: E402

E = room.E
ON_TRUNK = list(room.fixed_boxes())
IN_HEAD = ("neck_opening",)


# --- is the room free? ------------------------------------------------------------------------------------------------

def test_the_leg_shapes_belong_to_the_present_leg():
    """If somebody has edited a program of the leg, it is read again, which takes a minute. Only a new shape counts."""
    known = json.loads(legs.FILE.read_text())
    if known["made_from"] != legs.made_from():
        assert legs.same(known, legs.record()), "the leg has changed: run python -m cad.body.legs, then the tests again"


@pytest.mark.parametrize("name", ON_TRUNK)
def test_a_box_stays_clear_of_legs_and_neighbors(name):
    gap, leg = room.gap_to_legs(name)
    assert gap >= 4.0, f"{gap:.1f} mm to {leg}"
    gap, other = room.gap_to_others(name)
    assert gap >= 2.0, f"{gap:.1f} mm to {other}"


def test_head_and_tail_move_freely():
    """Over the whole range that the software allows, at the edge of the guard too."""
    for thing, (gap, where) in (room.head_gaps((4, 5, 5), reach=6) | room.tail_gaps(reach=6)).items():
        assert gap >= 3.5, f"{gap:.1f} mm to the {thing}, {where}"


def test_nothing_touches_the_legs_at_the_hard_stops():
    """With the outlines of the training model. A skin like the animal touches them, as docs/expression.md says."""
    stop = {name: joint["stop_deg"] for name, joint in E["joints"].items()}
    head, tail = room.head_shell(), room.shapes("tail")["tail"]
    for yaw, roll in product(stop["neck_yaw"], (*stop["neck_roll"], 0)):
        assert room.legs_near("fore").min_gap(room.moved(head, room.head_move(stop["neck_pitch"][1], yaw, roll)), 5) > 0
    for yaw, pitch in product(stop["tail_yaw"], stop["tail_pitch"]):
        assert room.legs_near("hind").min_gap(room.moved(tail, room.tail_move(yaw, pitch)), 5) > 0


def test_what_gives_way_ends_inside_the_guard():
    """Any angles, in the range and up to the stops, on a desk and beside front legs. The named joint keeps its angle."""
    rng, joints = np.random.default_rng(5), ("neck_pitch", "neck_yaw", "neck_roll", "jaw")
    for beyond, key in ((0.0, "range_deg"), (3.0, "stop_deg")):
        pose = {j: rng.uniform(*E["joints"][j][key], 500) for j in joints}
        for joint, legs in product(joints, (False, True)):
            now = room.within(pose, joint, beyond, legs)
            assert np.array_equal(now[joint], pose[joint])
            counts = {j: np.sign(q) * np.maximum(0, abs(q) - beyond) for j, q in now.items()}
            for pitch, yaw, roll, jaw in zip(*(counts[j] for j in joints)):
                assert room.head_allowed(pitch, roll, jaw, yaw if legs else None)


def test_the_guard_is_needed():
    """In both corners that it forbids, the head touches something."""
    def gap(pitch: float, yaw: float, roll: float, jaw: float) -> float:
        move = room.head_move(pitch, yaw, roll)
        chin = room.moved(room.shapes("head")["jaw"], move @ room.turn("jaw", jaw))
        around = room.union([room.legs_near("fore"), room.neck()])
        return min(around.min_gap(room.moved(room.head_shell(), move), 5), room.legs_near("fore").min_gap(chin, 5))
    (up, down), roll, jaw = (E["joints"]["neck_pitch"]["range_deg"], E["joints"]["neck_roll"]["range_deg"][1],
                             E["joints"]["jaw"]["range_deg"][1])
    assert not room.head_allowed(down, jaw=jaw) and gap(down, 35, 25, jaw) < 0.1
    assert not room.head_allowed(up, roll) and gap(up, 35, -roll, 0) < 0.1
    assert room.head_allowed(down) and room.head_allowed(0, roll, jaw) and room.head_allowed(up, 15)
    assert not room.head_allowed(down, yaw=35) and not room.head_allowed(-15, roll, yaw=35)     # beside front legs


def test_the_upper_sockets_of_the_front_hips_stay_empty():
    """The rule beside `room`: a plug in the upper socket of a front roll drive would be in the way of the chin."""
    plugs = [room.moved(body, legs.place(leg, "hip", 0, 0, 0)) for leg in ("fl", "fr")
             for name, body in legs.shapes("fore")["hip"] if name == "roll drive plug 1"]
    assert len(plugs) == 2
    head = room.moved(room.head_shell(), room.head_move(15, 35, 0))
    assert min(p.min_gap(head, 5) for p in plugs) < 3.5        # what the head keeps from everything else, see above


def test_nothing_enters_the_view_of_the_camera():
    view = room.camera_view()                                           # 80 by 60 degrees
    assert legs.clearance(view, legs=("fl", "fr"), reach=20)[0] >= 20         # the head: test_head_and_tail_move_freely
    assert view.min_gap(room.box(E["room"]["voice"]["box"]), 20) >= 20


def test_the_hole_for_the_neck_is_the_only_box_in_the_head():
    """What else moves in there is the business of cad/head. The hole takes the rear of the skull, not its snout."""
    assert {n for n, r in E["room"].items() if r.get("in") == "head"} == set(IN_HEAD)
    hole = room.box(E["room"]["neck_opening"]["box"])
    assert hole.min_gap(room.shapes("head")["nose horn"], 100) >= 30


# --- do the parts of the tail fit into it? ----------------------------------------------------------------------------

def test_bearings_stops_clutches_and_servos_fit_and_move():
    """In the one arrangement that cad/body/arrangement.py describes, up to the hard stops."""
    assert arrangement.clashes() == [] and arrangement.outside() == []
    for stop in (False, True):
        found = arrangement.gaps(arrangement.ends(stop), reach=0.5)
        assert not [f"{a} and {b} at {at}" for (a, b), (gap, at) in found.items() if gap < 0]


@pytest.mark.parametrize("joint", arrangement.ORDER)
def test_a_hard_stop_holds_where_it_should(joint):
    """Free at both ends of the software's range, touching at stop_deg."""
    fixed, moving = {"tail_yaw": ("yaw stop", "yaw crank"), "tail_pitch": ("pitch stop, fixed", "pitch stop")}[joint]
    for kind, low, high in (("range_deg", 0.3, 5), ("stop_deg", 0, 0.05)):
        for angle in E["joints"][joint][kind]:
            angles = tuple(angle if n == joint else 0.0 for n in arrangement.ORDER)
            parts = {n: s for group in arrangement.placed(angles).values() for n, s in group.items()}
            assert low <= parts[fixed].min_gap(parts[moving], 10) <= high, f"{kind} {angle}"


def test_the_balance_spring_can_be_made():
    """A coil spring of steel wire: not overloaded, never without force, and when it is pushed it never closes."""
    s, ends = arrangement.SPRING, [arrangement.spring(angle) for angle in E["joints"]["tail_pitch"]["stop_deg"]]
    assert all(e["stress"] < 800 and e["force"] > 10 for e in ends)
    assert (s["coils"] + 2) * s["wire"] + 10 < min(e["long"] for e in ends), "no room for the coils and both ends"


def test_the_magnets_of_the_foot_let_go_as_planned():
    b = E["ports"]["breakaway"]
    assert all(abs(torque - b["torque"]) <= b["tolerance"] for torque in arrangement.lets_go())


def test_a_part_that_does_not_fit_is_noticed(monkeypatch):
    parts = {group: dict(found) for group, found in arrangement.PARTS.items()}
    parts["trunk"]["yaw servo"] = parts["trunk"]["yaw servo"].translate([-6, 0, 0])
    monkeypatch.setattr(arrangement, "PARTS", parts)
    assert arrangement.clashes() == ["yaw servo and lower arm"] and arrangement.outside() == ["yaw servo"]


# One way to lay bought parts into the boxes of the trunk: size, box, and from and to along x, y and z. Sizes from
# makers and shops. Estimated: the fuses with their holders, how high the voice's board is, and 12 mm for its plug.
IN_BOXES = {
    "converter 12 V, 9 A": ((9, 32, 43), "supply", [[-120, -77], [-44, -12], [26, 35]]),
    "converter 5 V, 6 A": ((9, 25.4, 25.4), "supply", [[-120, -94.6], [-10, 15.4], [26, 35]]),
    "USB hub": ((4.8, 20.4, 31.6), "supply", [[-120, -88.4], [18, 38.4], [26, 30.8]]),
    "eight fuses": ((13, 40, 60), "supply", [[-120, -60], [-43, -3], [36.5, 49.5]]),
    "camera OAK-D W": ((22.9, 29.5, 97), "camera", [[374, 396.9], [-48.5, 48.5], [-109.75, -80.25]]),
    "board of the voice with its plug": ((12, 35, 98), "voice", [[217, 315], [-36, -1], [-111, -99]]),
}


def test_bought_parts_fit_into_the_boxes_of_the_trunk():
    for name, (size, where, spec) in IN_BOXES.items():
        assert sorted(b - a for a, b in spec) == pytest.approx(size), name
        assert (room.box(spec) - room.box(E["room"][where]["box"])).volume() < 1e-3, name
    for a, b in combinations(IN_BOXES, 2):
        assert (room.box(IN_BOXES[a][2]) ^ room.box(IN_BOXES[b][2])).volume() == 0, f"{a} and {b}"
    along, across, up = (b - a - 6 for a, b in E["room"]["voice"]["box"])       # inside walls of 3 mm
    board = along * (35 + 2) * (12 + 2)                                         # with a wall of 2 mm around it
    assert along * across * up - board >= 0.3e6                                 # 0.3 liters for the loudspeaker


def test_the_cables_reach_camera_and_voice():
    way = "plugs_front", "cable_front", "cable_chest", "plugs_camera", "camera"
    for a, b in (*zip(way, way[1:]), ("cable_chest", "voice")):
        assert room.box(E["room"][a]["box"]).min_gap(room.box(E["room"][b]["box"]), 5) == 0, f"{a} and {b}"
    for name in ("cable_front", "cable_chest", "plugs_camera"):
        assert min(b - a for a, b in E["room"][name]["box"]) >= E["cables"]["free_way"], name


def test_the_chassis_can_hold_the_hips():
    """A plate of 7 mm behind the face of each hip, 10 mm larger than its screws, meets none of the boxes."""
    from cad.leg import layout
    for leg, spec in legs.ROBOT["legs"].items():
        x, y, z = (1000 * v for v in spec["hip"])
        face = abs(y) + 1000 * legs.ROBOT["geometry"]["leg_plane_offset"] + layout.SPINE[0]     # from the middle
        (back, front), (low, high) = ((min(at) - 10, max(at) + 10) for at in zip(*layout.INTERFACE))
        across = sorted(spec["side"] * a for a in (face - 7, face))
        plate = room.box([[x + back, x + front], across, [z + low, z + high]])
        assert not [n for n, solid in room.fixed_boxes().items() if (solid ^ plate).volume() > 1e-3], leg


@pytest.mark.parametrize("slack, path", [("slack_front", "cable_front"), ("slack_rear", "plugs_rear")])
def test_the_slack_for_the_breakaway_finds_room(slack, path):
    """One flat turn that crosses itself once. What is left of it when the slack is out must not be a kink."""
    d, needed = E["cables"]["bundle_d"], E["ports"]["breakaway"]["cable_slack"]
    turn, way = (E["room"][name]["box"] for name in (slack, path))
    high, across, _ = sorted(b - a for a, b in turn)
    assert high >= 2 * d
    assert math.tau * (across - d) / 2 - needed >= math.tau * d, "a bend tighter than the bundle is thick"
    assert room.box(turn).min_gap(room.box(way), 5) == 0, "the turn does not reach the path"


@pytest.mark.parametrize("cable, plugs, place", [("cable_front", "plugs_front", "neck"),
                                                 ("cable_rear", "plugs_rear", "tail")])
def test_the_cables_reach_their_port(cable, plugs, place):
    c, port = E["cables"], E["ports"]["places"][place]
    boxes = [E["room"][n]["box"] for n in (cable, plugs, port["room"])]
    spans = sorted(b - a for a, b in boxes[0])
    assert spans[0] >= c["bundle_d"] + 5 and spans[1] >= 2 * c["bundle_d"], "too narrow for the bundle"
    assert c["free_way"] >= c["bundle_d"] + 4
    path, room_of_plugs, plate = map(room.box, boxes)
    assert (path ^ room_of_plugs).volume() > 0 and room_of_plugs.min_gap(plate, 5) == 0
    for k in range(3):                                          # the plugs lie in front of the opening
        assert port["normal"][k] or boxes[1][k][0] <= port["at"][k] <= boxes[1][k][1]


# --- the STEP files ---------------------------------------------------------------------------------------------------

def holes(path: Path, d: float) -> list[tuple[np.ndarray, np.ndarray]]:
    """Middle and direction of every round hole of this diameter in a STEP file."""
    found = []
    for face in cq.importers.importStep(str(path)).faces("%CYLINDER").vals():
        cylinder = face._geomAdaptor().Cylinder()
        if abs(2 * cylinder.Radius() - d) < 1e-3:
            along = cylinder.Axis().Direction()
            found.append((np.array(face.Center().toTuple()), np.array([along.X(), along.Y(), along.Z()])))
    return found


@pytest.fixture(scope="module")
def threads():
    return holes(envelopes.OUT["body"] / "envelope.step", 4.2)


@pytest.mark.parametrize("place", E["ports"]["places"])
def test_a_port_has_its_four_holes(threads, place):
    port, hole = E["ports"]["places"][place], E["ports"]["hole"]
    at, normal = np.array(port["at"], float), np.array(port["normal"], float)
    along = np.array([1.0, 0, 0]) if normal[2] else np.array([0, 0, 1.0])
    corners = [at + s * hole["along"] / 2 * along + t * hole["across"] / 2 * np.array([0, 1.0, 0])
               for s in (-1, 1) for t in (-1, 1)]

    def hit(found, corner) -> bool:
        return any(abs(abs(way @ normal) - 1) < 1e-6 and np.linalg.norm(np.cross(middle - corner, normal)) < 0.01
                   and abs((middle - corner) @ normal) < 40 for middle, way in found)
    assert all(hit(threads, c) for c in corners)
    if place != "back":                                                     # the module's foot matches
        module = {"neck": "head", "tail": "tail"}[place]
        clearance = holes(envelopes.OUT[module] / "envelope.step", 5.5)
        assert len(clearance) == 4 and all(hit(clearance, c) for c in corners)
    low, high = np.array(E["room"][port["room"]]["box"], float).T
    edge = hole["along"] / 2 + 6, hole["across"] / 2 + 6                    # the threads have flesh around them
    assert (high - low)[along > 0] >= 2 * edge[0] and (high - low)[1] >= 2 * edge[1]
    assert abs(normal @ (high - low)) >= hole["thread_depth"]


@pytest.mark.parametrize("name", envelopes.FILES)
def test_a_step_file_is_up_to_date_and_carries_the_credit(name):
    text = (envelopes.OUT[name] / "envelope.step").read_text()
    assert envelopes.up_to_date(name), "run python -m cad.body.envelopes"
    assert CREDIT in text[:2000] and SOURCE in text[:2000] and "Placeholder, not a design" in text[:2000]
    labels = " ".join(re.findall(r"PRODUCT\('([^']*)'", text))
    wanted = {"body": [n for n in ON_TRUNK if n.split("_")[0] not in ("neck", "tail") and n != "back_port"],
              "head": [*(n for n in E["room"] if n.startswith("neck_") and not n.endswith(("port", "opening"))),
                       *(f"axis {j}" for j, spec in E["joints"].items() if not j.startswith("tail"))],
              "tail": ["tail_base", "tail_servo", "tail_pivot", "axis tail_yaw", "axis tail_pitch"]}[name]
    assert not [n for n in wanted if n not in labels]


def test_the_placeholders_stay_out_of_the_orders():
    for folder in ("machine", "print"):
        assert not [p for p in (ROOT / folder).rglob("*") if "PLACEHOLDER" in p.name.upper()]


def test_the_name_plate_can_be_printed():
    data = (room.HERE / "name_plate.stl").read_bytes()
    count, = struct.unpack("<I", data[80:84])
    assert data[:80].decode().startswith(CREDIT) and len(data) == 84 + 50 * count
    corners = np.frombuffer(data, np.dtype([("n", "<f4", 3), ("p", "<f4", (3, 3)), ("a", "<u2")]), offset=84)["p"]
    size = corners.reshape(-1, 3).max(0) - corners.reshape(-1, 3).min(0)
    assert corners[:, :, 2].min() == pytest.approx(0, abs=1e-3) and (np.sort(size) < [10, 40, 90]).all()
    volume = np.einsum("ij,ij->i", corners[:, 0], np.cross(corners[:, 1], corners[:, 2])).sum() / 6
    assert 0.9 < volume / envelopes.name_plate(engraved=False).solid.val().Volume() < 1     # closed, and engraved


# --- the document -----------------------------------------------------------------------------------------------------

def test_the_tables_are_up_to_date():
    text = tables.DOC.read_text()
    assert set(re.findall(r"<!-- table: ([\w-]+) -->", text)) == set(tables.TABLES)
    assert tables.write(check=True) == [], "run python -m cad.body.tables"


def test_every_link_and_picture_of_the_document_exists():
    for doc in (tables.DOC, *(ROOT / "cad" / n / "README.md" for n in ("body", "head", "tail"))):
        text = doc.read_text()
        heads = {re.sub(r"[^\w\- ]", "", h.lower()).replace(" ", "-") for h in re.findall(r"^#+ (.+)$", text, re.M)}
        for target in re.findall(r"\]\(([^)\s]+)\)", text):
            if target.startswith("#"):
                assert target[1:] in heads, f"{doc.name}: {target}"
            elif not target.startswith("http"):
                assert (doc.parent / target.split("#")[0]).exists(), f"{doc.name}: {target}"
    for picture in (ROOT / "docs" / "images" / "expression").iterdir():
        assert Image.open(picture).width <= 1600 and picture.stat().st_size < 310_000, picture.name


# --- the study --------------------------------------------------------------------------------------------------------

def test_the_study_can_be_repeated():
    """One pose and one gesture again. The rest takes minutes: python -m cad.body.study"""
    pytest.importorskip("mujoco")
    from cad.body import model as M
    from cad.body import study as S
    known = json.loads(S.FILE.read_text())
    model, data = S.loaded()
    pose = E["poses"]["look_up"]
    torque, _, _ = M.best_split(model, data, M.posture_of(pose), pose["joints"])
    assert S.share(torque) == pytest.approx(known["poses"]["look_up"]["torque"], abs=0.02)
    worst = M.play(model, data, M.gestures()["bow"])
    assert worst["torque"] == pytest.approx(known["gestures"]["bow"]["torque"], abs=0.03)
    assert S.tipping() == known["feet"]["tipping"]


def test_the_grams_of_the_training_models_head_are_right():
    """What the drawn head weighs is held against this number in robot/expression.yaml."""
    pytest.importorskip("mujoco")
    from cad.body import study as S
    model, _ = S.loaded()
    head = [i for i in range(model.nbody) if model.body(i).name == "head"]
    assert len(head) == 1 and model.body_subtreemass[head[0]] == pytest.approx(E["mass"]["model_head"], abs=0.001)
