# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures for the build guide and the rig's README, drawn from the model.

    xvfb-run -a python -m cad.rig.pictures            all of them, about two minutes
    xvfb-run -a python -m cad.rig.pictures step-07    only those whose name starts like this
"""

from __future__ import annotations

import sys
from collections.abc import Callable
from pathlib import Path

import cadquery as cq
import numpy as np
from PIL import Image, ImageChops

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item
from cad.common.callouts import annotate
from cad.common.drives import DRIVES, Drive
from cad.common.fasteners import Bought, Screw
from cad.common.part import Part
from cad.common.render import render
from robot.definition import ROOT

from . import model as m
from .bought import METRIC as S

OUT = ROOT / "docs/guide/images/rig"
FRONT, SIDE = (0.32, -1.35, 0.62), (-1.5, -0.75, 0.5)
SAW = 3                                 # mm that each cut through a profile eats
STEP, HIGH = m.STEP, m.axis(S)
PICTURES: dict[str, Callable[[], None]] = {}
COLORS: dict[str, str] = {}             # of things that only a picture has
Move = tuple[float, float, float]


def picture(function: Callable[[], None]) -> Callable[[], None]:
    PICTURES[function.__name__.replace("_", "-")] = function
    return function


def natural(item: Item) -> str:
    if item.name in COLORS:
        return COLORS[item.name]
    if isinstance(item.thing, Drive):
        return "drive"
    if isinstance(item.thing, Screw):
        return "screw"
    if item.name == "plate":
        return "#5a626b"                                        # painted matte black, drawn lighter to show its edges
    if isinstance(item.thing, Part):
        return item.thing.process
    return getattr(item.thing, "color", None) or {"stop button": "#cc2b1d", "stop button box": "#f2c500",
                                                   "cork ring": "#b98a5a", "spring": "#c8352b"}.get(
        item.name.split("/")[-1], "#f2c500" if item.name.startswith("tape") else "bought")


def shot(name: str, items: list[Item], notes: list[tuple], *, new: Callable[[Item], bool] | None = None, eye=FRONT,
         up=(0, 0, 1), zoom: float = 1.12, size: tuple[int, int] = (1080, 900), glass: float = 0.14, title: str = "",
         margin: int = 250) -> None:
    """One labeled picture.

    notes: (text, target) or (text, target, side). A target is a point, the name of an item (its middle), or
    (name, move from there).
    new: which items this step adds; they turn blue and the rest pale.
    """
    shapes, opacity = [], {}
    for n, item in enumerate(items):
        shapes.append((item.shape, natural(item) if new is None else "new" if new(item) else "old"))
        if item.name == "guard sheet":
            opacity[n] = glass if new is None or not new(item) else 0.3
    where = {i.name: i.shape for i in items}

    def point(target) -> Move:
        if isinstance(target, str):
            target = (target, (0.0, 0.0, 0.0))
        if isinstance(target[0], str):
            middle = where[target[0]].BoundingBox().center
            return tuple(a + b for a, b in zip(middle.toTuple(), target[1]))
        return target

    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{name}.png"
    pixel = render(shapes, path, eye=eye, up=up, size=size, zoom=zoom, opacity=opacity, tolerance=0.25)
    top = trim(path)
    annotate(path, lambda at: (pixel(at)[0], pixel(at)[1] - top), [(text, point(target), *side) for text, target, *side
                                                                  in notes], title=title, margin=margin)
    print(f"{name}: {path.stat().st_size // 1000} kB")


def trim(path: Path, air: int = 24) -> int:
    """Cuts the empty strips off the top and the bottom of a picture. Returns how much went at the top."""
    picture = Image.open(path).convert("RGB")
    drawn = ImageChops.difference(picture, Image.new("RGB", picture.size, "white")).getbbox()
    top, bottom = max(0, drawn[1] - air), min(picture.height, drawn[3] + air)
    picture.crop((0, top, picture.width, bottom)).save(path)
    return top


def without(items: list[Item], *prefixes: str) -> list[Item]:
    return [i for i in items if not i.name.startswith(prefixes)]


def pulled(items: list[Item], moves: dict[str, Move]) -> list[Item]:
    """An exploded view: items whose name starts with a key are moved by that much. The longest key that fits counts."""
    out = []
    for i in items:
        keys = sorted((k for k in moves if i.name.startswith(k)), key=len)
        out.append(Item(i.name, i.thing, cq.Location(cq.Vector(*moves[keys[-1]])) * i.loc, i.group, i.step) if keys
                   else i)
    return out


def up_to(step: int, letter: str = "free", drive: str = "X4") -> list[Item]:
    """The rig as it stands after this step of the guide."""
    test = {"A": "arm", "B": "disc", "C": "brake"}.get(letter)
    return [i for i in m.setup(letter, drive).items if i.step <= step or (test and i.step == STEP[test])]


# --- setups -----------------------------------------------------------------------------------------------------------

def clamps() -> list[Item]:
    """Two F-clamps at the front corners, and a piece of table under them. Only for pictures."""
    under = -40 - 2 * S.board
    out = []
    for side in (-1, 1):
        # its middle is 40 mm from the edge, over the batten
        bar = cq.Workplane("XY").box(16, 7, 150).translate((0, -40, -30))
        jaws = cq.Workplane("XY").box(14, 90, 12).translate((0, 0, 14)).union(
            cq.Workplane("XY").box(14, 90, 12).translate((0, 0, -88)))
        screw = cq.Workplane("XY").circle(5).extrude(62).translate((0, 36, -138)).union(
            cq.Workplane("XY").circle(12).extrude(6).translate((0, 36, -76)))
        pad = cq.Workplane("XY").circle(11).extrude(8).translate((0, 36, 0))
        shape = bar.union(jaws).union(screw).union(pad)
        place = cq.Location(cq.Vector(side * (m.BOARD / 2 - 35), -m.BOARD / 2 - 2, -40))
        out.append(Item(f"clamp {'left' if side < 0 else 'right'}", Bought("clamp", "", shape), place, "clamps",
                        STEP["stop button"]))
    top = cq.Workplane("XY").box(700, 640, 30).translate((0, 18, under - 15))
    out.append(Item("table", Bought("table", "", top), cq.Location(), "table", 0))
    return out


def plugs(items: list[Item]) -> list[Item]:
    """The two connectors of the drive in `items`, only drawn roughly. The first one is the upper one."""
    drive = next(i for i in items if i.name == "drive")
    low, high = drive.thing.connector_z
    out = []
    for n, angle in enumerate(drive.thing.connector_angles):
        shape = cq.Workplane("XY").box(8, 16, high - low, centered=(False, True, False))
        shape = shape.translate((drive.thing.body_d / 2 - 0.5, 0, low)).rotate((0, 0, 0), (0, 0, 1), angle)
        out.append(Item(f"plug {n}", Bought("plug", "", shape), drive.loc, "plugs", drive.step))
    return out


def cap(plug: Item) -> Item:
    """The cover over a plug."""
    box = plug.shape.BoundingBox()
    shape = cq.Workplane("XY").box(box.xlen + 5, box.ylen + 5, 15).translate((box.center.x, box.center.y, box.zmin + 3))
    return Item("cap", Bought("cap", "", shape), cq.Location(), "cap", plug.step)


class Tube:
    """A cable along some points, with round corners, as a net of triangles. A swept solid fails at tight corners."""

    def __init__(self, points: list[Move], d: float, sides: int = 16) -> None:
        way = np.array(points, dtype=float)
        for _ in range(4):                                      # cut each corner a little, four times
            one, two = way[:-1], way[1:]
            between = np.stack([0.75 * one + 0.25 * two, 0.25 * one + 0.75 * two], axis=1).reshape(-1, 3)
            way = np.vstack([way[:1], between[1:-1], way[-1:]])
        along = np.gradient(way, axis=0)
        along /= np.linalg.norm(along, axis=1)[:, None]
        across = np.cross(along[0], (0.3, 0.5, 0.8))
        turns = np.linspace(0, 2 * np.pi, sides, endpoint=False)
        rings = []
        for at, forward in zip(way, along):
            across = across - (across @ forward) * forward      # follows the way without twisting
            across /= np.linalg.norm(across)
            rings.append(at + d / 2 * (np.outer(np.cos(turns), across)
                                       + np.outer(np.sin(turns), np.cross(forward, across))))
        self.points = [cq.Vector(*p) for p in np.vstack([*rings, way[:1], way[-1:]])]
        last, nodes = len(way) - 1, len(way) * sides
        self.triangles = []
        for k in range(sides):
            j = (k + 1) % sides
            self.triangles += [(nodes, j, k), (nodes + 1, last * sides + k, last * sides + j)]
            for r in range(0, last * sides, sides):
                self.triangles += [(r + k, r + j, r + sides + k), (r + j, r + sides + j, r + sides + k)]

    def tessellate(self, *_) -> tuple[list[cq.Vector], list[tuple[int, int, int]]]:
        return self.points, self.triangles


def cable(name: str, color: str, points: list[Move], d: float = 6.0) -> Item:
    """Only for pictures."""
    item = Item(name, Bought(name, "", cq.Workplane("XY")), cq.Location(), "cables", STEP["stop button"])
    item._shape, COLORS[name] = Tube(points, d), color
    return item


HOLE_X6 = (m.ARM["X6"], -26.0, HIGH)


@picture
def overview() -> None:
    shot("overview", m.setup("free").items + clamps(), [
        ("clear sheet in the slots of two posts, lifts out", (-120, m.GUARD_Y, 290)),
        ("drive X4 behind its plate", (45, 1, HIGH + 62)),
        ("face plate: turns freely", (-28, -14, HIGH + 25)),
        ("stop button, in front of the sheet", "stop button"),
        ("yellow tape: no hand goes past it", (276, 100, -39)),
        ("clamp at each front corner", ("clamp left", (0, 0, 40))),
    ], zoom=1.35, title="The motor rig with an X4, output free")


@picture
def setup_a() -> None:
    shot("setup-a", m.setup("A", "X4").items, [
        ("lever arm", (60, -26, HIGH + 22)),
        ("load cell between two rod ends", ("load cell", (-14, -6, 6))),
        ("outer hole, for the X6", HOLE_X6),
        ("drive plate on four insulators", (-60, 1, HIGH + 66)),
        ("bracket on the front rail", ("anchor", (0, -8, -12))),
    ], zoom=1.3, title="Setup A: the arm presses on the load cell")


@picture
def setup_a_x6() -> None:
    shot("setup-a-x6", m.setup("A", "X6").items, [
        ("the same arm, outer hole", HOLE_X6),
        ("load line moved 50 mm to the right", ("load cell", (-14, -6, 6))),
        ("X6 on its own plate", (-60, 1, HIGH + 66)),
    ], zoom=1.3, title="Setup A with an X6")


@picture
def setup_b() -> None:
    shot("setup-b", m.setup("B", "X4").items, [
        ("steel disc, 3.8 kg: the known inertia", (90, -26, HIGH + 80)),
        ("the clear sheet stays in its place", (-150, m.GUARD_Y, 320)),
        ("this hole is only for setup C", (m.BRAKE, -26, HIGH)),
    ], zoom=1.3, title="Setup B: the disc turns with the output")


@picture
def setup_c() -> None:
    shot("setup-c", m.setup("C", "X4").items, [
        ("the disc stands still", (-90, -26, HIGH + 80)),
        ("nut and spring press the disc on the cork ring behind it", "brake/spring"),
        ("the load cell behind the disc holds it", (m.BRAKE, -30, HIGH)),
        ("bracket on the front rail", ("anchor", (0, -8, -12))),
    ], zoom=1.3, title="Setup C: the brake")


# --- steps of the guide -----------------------------------------------------------------------------------------------

@picture
def cut_profiles() -> None:
    """Two bars of 1 m, cut into the six pieces of the frame."""
    color = {m.GUARD_POST: "#7fa6cf", m.RAIL: "#d8d0b8", m.POST: "#d9a566"}
    items = []
    for row, pieces in enumerate(m.BARS):
        at = -500.0
        for n, length in enumerate((*pieces, 1000 - sum(pieces) - 3 * SAW)):
            name = f"bar {row} piece {n}"
            items.append(Item(name, fr.profile(40, 40, length), m.plane((at + length / 2, -90.0 * row, 0), m.X, m.UP),
                              "frame"))
            COLORS[name] = color.get(length, "#9aa1a7")
            at += length + 10                                   # wider than the saw, to be seen
    shot("cut-profiles", items, [
        (f"two guard posts, {m.GUARD_POST} mm", ("bar 0 piece 0", (-60, 0, 20))),
        (f"two rails, {m.RAIL} mm", ("bar 1 piece 0", (-60, 0, 20))),
        (f"two posts, {m.POST} mm", ("bar 0 piece 2", (40, 0, 20))),
        ("rest", ("bar 1 piece 3", (0, 0, 20))),
    ], eye=(0, -0.8, 1), size=(1080, 420), zoom=1.9, title="Two bars of 1 m, six pieces")


@picture
def step_00() -> None:
    """Both faces of a drive plate after painting, with the tape still on, seen from above."""
    part, items, apart = m.drive_plate("X4"), [], 0.6 * m.PLATE_W
    round_spot = cq.Workplane("XY").circle(DRIVES["X4"].body_d / 2 + 2.5).extrude(0.4)
    corners = cq.Workplane("XY").rect(2 * m.RIM, 2 * m.RIM, forConstruction=True).vertices().rect(20, 20).extrude(0.4)
    places = {"back": cq.Location(cq.Vector(-apart, 0, S.plate), cq.Vector(0, 1, 0), 180),      # drive's face up
              "front": cq.Location(cq.Vector(apart, 0, 0))}
    for side, place in places.items():
        items.append(Item(f"plate {side}", part, place, "drive"))
        COLORS[f"plate {side}"] = "#5a626b"
        for n, tape in enumerate([round_spot] if side == "back" else [round_spot, corners]):
            items.append(Item(f"tape {side} {n}", Bought("tape", "", tape),
                              cq.Location(cq.Vector(place.toTuple()[0][0], 0, S.plate)), "drive"))
            COLORS[f"tape {side} {n}"] = "#ead9a0"
    shot("step-00", items, [
        ("the face marked \"drive\"", (-apart - 60, 40, S.plate)),
        ("round spot: 60 mm for the X4, 85 mm for the X6", (-apart - 15, -10, S.plate)),
        ("the other face: the same round spot", (apart + 15, 10, S.plate)),
        ("20 mm of tape over each corner hole", (apart + m.RIM, -m.RIM, S.plate)),
        ("small hole for thermistor 2: may be painted", (apart, m.SENSOR[1], S.plate)),
    ], eye=(0, 0, 1), up=(0, 1, 0), size=(1080, 620), zoom=1.66, title="Painted, with the tape still on")


@picture
def step_01() -> None:
    """The holes in the board, seen from above."""
    left, front = m.BOARD / 2, m.BOARD / 2
    items = [i for i in up_to(STEP["board"]) if i.name == "board"]
    notes = []
    for f in items[0].features():
        x, y = f.at[0], f.at[1]
        what = "guard post" if f.tag == "guard" else "rail"
        notes.append((f"{what}\n{x + left:.0f} from the left\n{y + front:.0f} from the front", (x, y, -40),
                      "left" if x < 0 else "right"))
    shot("step-01", items, notes + [("front edge", (0, -front + 6, -40), "left")], eye=(0, 0, 1), up=(0, 1, 0),
         zoom=1.2, size=(820, 820), title="Six holes of 10 mm in the board (mm)")


@picture
def step_01b() -> None:
    shot("step-01b", up_to(STEP["board"]), [
        ("batten along the left and the right edge, four wood screws each", ("batten left", (0, -120, -9))),
        ("large washer M8 and M8 × 30, once for each end of each rail", "front rail/screw0"),
        ("tee nut M8 for each guard post, hammered in", "guard post right bracket/tee nut"),
        ("front edge", (0, -300, -50)),
    ], eye=(0.6, -1.0, -1.0), zoom=1.12, title="The board from below. The two rails are on the other side")


@picture
def step_02() -> None:
    shot("step-02", up_to(STEP["posts"]), [
        ("post, 250 mm, on the back rail", (-m.POST_X, 40, 200)),
        ("bracket on both sides of each post", ("post right bracket outside", (6, -10, 6))),
        ("back rail", (m.RAIL_X + 150, 45, 0)),
        ("front rail, stays free", (-90, 0, -20)),
    ], new=lambda i: i.step == STEP["posts"], zoom=1.45)


@picture
def step_03() -> None:
    shot("step-03", up_to(STEP["insulators"]), [
        ("insulator, 35 mm high", ("insulator 1", (0, -10, 0))),
        ("upper pair, 130 mm above the lower pair", ("insulator 3", (0, -10, 0))),
        ("lower pair: its height comes from your load cell", ("insulator 2", (0, -10, 0))),
    ], new=lambda i: i.step == STEP["insulators"], zoom=1.45)


@picture
def step_03b() -> None:
    """One insulator pulled apart, seen from the side."""
    items = {i.name: i for i in up_to(STEP["on the posts"])}
    post, plate = items["post left"], items["plate"]
    high = HIGH + m.RIM
    cut = Item("post", post.thing, cq.Location(), "frame")
    cut._shape = post.shape.intersect(cq.Workplane("XY").box(60, 60, 64).translate((-m.POST_X, 60, high - 6)).val())
    piece = Item("plate", plate.thing, cq.Location(), "")
    corner = cq.Workplane("XY").box(70, 60, 64).translate((-m.POST_X + 5, 0, high - 6)).val()
    piece._shape = plate.shape.intersect(corner).moved(cq.Location(cq.Vector(0, -56, 0)))
    small = [i for name, i in items.items() if name.startswith(("insulator 1", "plate/corner/1"))]
    shown = [cut, piece] + pulled(small, {
        "insulator 1": (0, -26, 0), "insulator 1/nut": (0, 0, 0), "insulator 1/stud": (0, -11, 0),
        "plate/corner/1/washer0": (0, -68, 0), "plate/corner/1/screw": (0, -80, 0)})
    shot("step-03b", shown, [
        ("post", (-m.POST_X, 45, high + 20)),
        ("slot nut M8 in the slot", ("insulator 1/nut", (0, -3, 0))),
        (f"set screw M8 × 20: {m.STUD_OUT:.0f} mm must stick out", "insulator 1/stud"),
        ("insulator", ("insulator 1", (0, 0, 13))),
        ("drive plate, comes in step 6", ("plate", (25, 0, -20))),
        ("washer M8", "plate/corner/1/washer0"),
        ("screw M8 × 16", "plate/corner/1/screw"),
    ], eye=(1.6, -0.7, 0.55), size=(1080, 760))


HOUSING_APART = {"drive": (0, 70, 0), "plate/housing": (0, -40, 0)} | {
    f"plate/housing/{n}/washer": (0, -26, 0) for n in range(10)}


@picture
def step_04() -> None:
    items = pulled([i for i in m.setup("free").items if i.step == STEP["drive"]], HOUSING_APART)
    items += plugs(items)
    items[-1] = cap(items[-1])
    shot("step-04", items, [
        ("X4: turn it so that one pair of plugs points up and the other one down", "plug 0"),
        ("cap on the lower large plug: it carries 48 V as soon as the upper one does", "cap"),
        ("drive plate TR-R-101", (-80, 1, HIGH + 40)),
        ("six washers M3", "plate/housing/1/washer0"),
        ("six M3 × 12", "plate/housing/1/screw"),
        ("small hole for thermistor 2: below the drive", (0, -1, HIGH + m.SENSOR[1])),
    ], new=lambda i: i.name not in ("drive", "plate", "plug 0"), eye=SIDE, size=(1080, 800))


ADAPTER_APART = {"face plate/pin": (0, -20, 0), "spacer 0": (0, -46, 0), "spacer 1": (0, -60, 0),
                 "center bolt": (0, -84, 0), "face plate": (0, -166, 0), "center bolt/nut": (0, -190, 0),
                 "face plate/output": (0, -196, 0)}


@picture
def step_05() -> None:
    items = pulled([i for i in m.setup("free").items if i.step in (STEP["drive"], STEP["adapter"])], ADAPTER_APART)
    shot("step-05", items, [
        ("X4 on its plate", (-80, 1, HIGH + 40)),
        ("three pins 3 × 20 in the drive's output", "face plate/pin1"),
        ("two spacers TR-R-111", ("spacer 0", (-8, 0, -15))),
        ("bolt M8 × 70: its head goes into the six-sided holes", ("center bolt", (0, 30, 0))),
        ("face plate TR-R-113", ("face plate", (-30, 0, 34))),
        ("thin nut M8", "center bolt/nut"),
        ("six M3 × 20", "face plate/output X4/1/screw"),
    ], new=lambda i: i.step == STEP["adapter"], eye=SIDE, size=(1080, 800))


@picture
def step_06() -> None:
    shot("step-06", up_to(STEP["on the posts"]), [
        ("four M8 × 16 with washers, into the insulators", "plate/corner/3/screw"),
        ("the upper edge lies level", (-20, 1, HIGH + 82)),
        ("the face plate turns by hand", (-28, -14, HIGH + 25)),
        ("screw for thermistor 2", "plate/sensor/0/screw"),
    ], new=lambda i: i.step in (STEP["drive"], STEP["adapter"], STEP["on the posts"]), zoom=1.45)


@picture
def step_06b() -> None:
    """Where the temperature sensors sit, seen from behind."""
    upper = cq.Workplane("XY").box(600, 400, 400).translate((0, 0, 260)).val()
    items = []
    for i in up_to(STEP["guard"]):
        if i.name in ("post left", "post right", "guard post left"):
            piece = Item(i.name, i.thing, cq.Location(), i.group, i.step)
            piece._shape = i.shape.intersect(upper)
            items.append(piece)
        elif i.name.startswith(("insulator", "plate", "drive")):
            items.append(i)
    items += plugs(items)
    items[-1] = cap(items[-1])                                  # the lower one
    y, r = m.HOUSING_Y + 14, DRIVES["X4"].body_d / 2

    def lug(lead: float) -> cq.Workplane:
        """Lies on the x-z plane, its hole at the origin, its two wires upwards."""
        flat = cq.Workplane("XZ").circle(4.2).extrude(-1.0).union(
            cq.Workplane("XY").box(5, 1.0, 9, centered=(True, False, False)).translate((0, 0, 3)))
        wires = cq.Workplane("XY").pushPoints([(-1.1, 1.4), (1.1, 1.4)]).circle(1.0).extrude(lead)
        return flat.union(wires.translate((0, 0, 9))).cut(cq.Workplane("XZ").circle(2.2).extrude(-1.0))

    def on_case(shape: cq.Workplane) -> cq.Workplane:
        """From the left side of the case, as the operator sees it, up to where one can see it from behind."""
        return shape.rotate((0, 0, 0), (0, 1, 0), 58).translate((0, 0, HIGH))

    down = lug(30).rotate((0, 0, 0), (0, 1, 0), 180)
    flat = lug(26).rotate((0, 0, 0), (1, 0, 0), -90).rotate((0, 0, 0), (0, 1, 0), -90).translate((-r, y, 0))
    tape = cq.Workplane("XZ", origin=(0, y - 7, 0)).circle(r + 2.9).circle(r + 2.5).extrude(-14)
    tape = tape.intersect(cq.Workplane("XY").box(40, 40, 24).translate((-r, y, 0)))
    in_air = lug(60).rotate((0, 0, 0), (0, 1, 0), 0).translate((-m.GUARD_X, m.GUARD_Y + 21, HIGH + 30))
    strip = cq.Workplane("XY").box(30, 1.0, 14).translate((-m.GUARD_X, m.GUARD_Y + 24, HIGH + 62))
    for name, shape in (("sensor 1", on_case(flat)), ("tape 1", on_case(tape)), ("sensor 3", in_air),
                        ("strip 3", strip),
                        ("sensor 2", down.translate((m.SENSOR[0], m.HOUSING_Y, HIGH + m.SENSOR[1])))):
        items.append(Item(name, Bought(name, name, shape), cq.Location(), "sensors", STEP["on the posts"]))
    shot("step-06b", items, [
        ("1: on the round side of the case, 14 mm behind the plate, under polyimide tape", "tape 1", "right"),
        ("2: on the plate, with the M4 × 20 from the front, two washers and a locknut", ("sensor 2", (0, 2, 12)),
         "left"),
        ("3: in the air. Tape its wires to a guard post, the ring hangs free", ("sensor 3", (0, 0, -26)), "right"),
        ("upper plug: takes the motor lead in chapter 5", "plug 0", "left"),
        ("cap on the lower plug: it carries 48 V as soon as the upper one does", "cap", "left"),
    ], new=lambda i: i.group in ("sensors", "cap"), eye=(-0.34, 1.2, 0.44), zoom=1.35, size=(1080, 860))


@picture
def step_07() -> None:
    items = pulled(up_to(STEP["guard"]), {"guard sheet": (0, 0, 190)})
    shot("step-07", items, [
        ("clear sheet, slides down in the slots", ("guard sheet", (-100, 0, 80))),
        ("guard post, 345 mm", (-m.GUARD_X, m.GUARD_Y - 20, 180)),
        ("bracket behind the post: M8 × 30 from above into the tee nut", ("guard post right bracket", (6, 0, 8))),
        ("384 mm (15-1/8 in) between the two posts", (0, m.GUARD_Y, -38)),
    ], new=lambda i: i.step == STEP["guard"], zoom=1.35, size=(1080, 1000))


@picture
def step_08() -> None:
    shot("step-08", m.setup("free").items + clamps(), [
        ("stop button: four wood screws through the bottom of its box", ("stop button box", (0, -30, 0))),
        ("clamp on both front corners", ("clamp left", (0, 0, 40))),
        ("yellow tape on the left, the back and the right edge", (276, 100, -39)),
        ("electronics box of chapter 5: on this side, outside the tape", (-335, 60, -76)),
        ("room for your hand between sheet and button", (m.STOP[0] - 80, (m.GUARD_Y + m.STOP[1]) / 2, -40), "left"),
    ], new=lambda i: i.step == STEP["stop button"] and i.name != "table", zoom=1.35)


@picture
def step_08b() -> None:
    """The earth screw, seen from behind."""
    near = cq.Workplane("XY").box(150, 120, 60).translate((m.EARTH_X + 30, 60, -20)).val()
    items = []
    for i in m.setup("free").items:
        if i.name.startswith(("earth screw", "front rail screw")):
            items.append(i)
        elif i.name in ("back rail", "front rail"):
            piece = Item(i.name, i.thing, cq.Location(), i.group, i.step)
            piece._shape = i.shape.intersect(near)
            items.append(piece)
    apart = {"earth screw/tooth in": (0, 14, 0), "earth screw/lug": (0, 24, 0), "earth screw/tooth out": (0, 36, 0),
             "earth screw": (0, 58, 0), "earth screw/nut": (0, 0, 0)}
    names = sorted(i.name for i in items if i.name.startswith("earth screw/") and i.name.split("/")[1].isdigit())
    items = pulled(items, apart | {name: (0, 46, 0) for name in names})
    shot("step-08b", items, [
        ("back rail, seen from behind", (m.EARTH_X + 70, 80, -8)),
        ("slot nut M8", ("earth screw/nut", (0, 2, 0))),
        ("toothed washer M8", "earth screw/tooth in"),
        ("ring lug M8 of the earth wire", ("earth screw/lug", (4, 0, 0))),
        ("toothed washer M8", "earth screw/tooth out"),
        ("washer M8", names[0]),
        ("screw M8 × 16", "earth screw"),
        ("the same again on top of the front rail", "front rail screw"),
    ], new=lambda i: i.name.startswith(("earth screw", "front rail screw")), eye=(-1.1, 1.0, 0.7), size=(1080, 760))


@picture
def step_08c() -> None:
    """The ways of the cables, seen from the left and from behind."""
    a = m.setup("A", "X4")
    items = without(a.items, "clamp")
    items += plugs(items)
    left, low = -m.BOARD / 2 - 26, -36.0                        # they come from the left, on the board
    top = HIGH + DRIVES["X4"].body_d / 2 + 8
    cell = a["load cell"].shape.BoundingBox()
    colors = {"motor lead": "#d3222a", "sensors": "#1f9a48", "load cell cable": "#2f7fd1", "stop cable": "#8d3fb0",
              "earth wire": "#a3bf00"}
    post = -m.POST_X
    items += [
        cable("motor lead", colors["motor lead"], [
            (left, 150, low), (post - 40, 150, low), (post - 8, 92, -10), (post - 8, 90, 40), (post - 8, 90, 200),
            (post + 10, 92, 262), (-8, 62, 262), (0, m.HOUSING_Y + 50, top)], 9.0),
        cable("sensor 1 wire", colors["sensors"], [
            (-26, m.HOUSING_Y + 14, HIGH + 12), (-36, 60, HIGH), (post + 8, 90, HIGH - 30), (post + 8, 88, 40),
            (post + 4, 100, low), (post - 40, 128, low), (left, 128, low)], 4.0),
        cable("sensor 2 wire", colors["sensors"], [
            (0, m.HOUSING_Y + 4, HIGH + m.SENSOR[1] - 8), (-6, 40, 52), (-34, 86, 44), (post + 12, 92, 30),
            (post + 8, 106, low), (post - 40, 122, low), (left, 122, low)], 4.0),
        cable("sensor 3 wire", colors["sensors"], [
            (-m.GUARD_X, m.GUARD_Y + 23, HIGH + 60), (-m.GUARD_X, m.GUARD_Y + 23, 60), (-m.GUARD_X - 30, -40, low),
            (left, -20, low)], 4.0),
        cable("load cell cable", colors["load cell cable"], [
            (cell.xmax, cell.center.y, cell.zmin + 12), (cell.xmax + 22, -30, 30), (cell.xmax + 6, -52, low),
            (60, -56, low), (left, -56, low)], 5.0),
        cable("stop cable", colors["stop cable"], [
            (left, -200, low), (m.STOP[0] - 70, -200, low), (m.STOP[0] - 10, -190, low), (m.STOP[0], -204, -18)], 8.0),
        cable("earth wire", colors["earth wire"], [
            (left, 172, low), (m.EARTH_X - 60, 172, low), (m.EARTH_X, 130, low), (m.EARTH_X, 90, -20)], 5.0),
        cable("wire of the front rail", colors["earth wire"], [
            (m.EARTH_X + 10, 87, -14), (m.EARTH_X - 24, 92, -8), (m.EARTH_X - 38, 60, 4), (m.EARTH_X - 32, 24, 8),
            (m.EARTH_X - 12, m.RAIL_Y[0], 4)], 4.0),
    ]
    for n, z in enumerate((70, 185)):                           # cable ties around post and cables
        band = cq.Workplane("XY").rect(45, 60).rect(42, 57).extrude(5).translate((post, m.POST_Y + 9, z))
        COLORS[f"tie {n}"] = "#1b1f24"
        items.append(Item(f"tie {n}", Bought("tie", "", band), cq.Location(), "cables", STEP["stop button"]))
    shot("step-08c", items, [
        ("motor lead: up the back of the left post, then to the upper plug", (post - 8, 94, 130)),
        ("two cable ties around post and cables", ("tie 0", (0, 26, 0))),
        ("sensors 1 and 2: the same way", (post - 80, 128, low)),
        ("sensor 3: down the guard post", (-m.GUARD_X, m.GUARD_Y + 25, 40)),
        ("load cell (setups A and C): in front of the rails, far from the motor lead", (-220, -56, low)),
        ("stop button: in front of the clear sheet", (-250, -200, low)),
        ("earth wire", (-220, 172, low)),
        ("short earth wire of the front rail", (m.EARTH_X - 38, 60, 4)),
    ], eye=(-1.15, 0.8, 1.05), zoom=1.2, size=(1080, 960), title="The cables, seen from behind and from the left")


@picture
def step_09() -> None:
    items = without(up_to(STEP["on the posts"], "B"), "guard")
    items = pulled(items, {"ring": (0, -40, 0), "disc": (0, -104, 0), "disc/face": (0, -140, 0)})
    shot("step-09", items, [
        ("face plate", (-28, -14, HIGH + 25), "left"),
        ("ring TR-R-114", ("ring", (-36, 0, 26)), "left"),
        ("disc TR-R-122", ("disc", (-100, 0, 60))),
        ("six M6 × 20", "disc/face/2/screw"),
    ], new=lambda i: i.step == STEP["disc"], eye=(-1.4, -0.5, 0.4), zoom=1.3)


@picture
def step_10() -> None:
    items = without(up_to(STEP["on the posts"], "A"), "guard")
    shot("step-10", items, [
        ("ring TR-R-114 behind the arm", ("ring", (-40, 0, 28))),
        ("lever arm TR-R-121, six M6 × 20", "arm/face/1/screw"),
        ("inner hole for the X4", ("upper screw", (0, -8, 0))),
        ("load cell", ("load cell", (16, -6, 6))),
        ("bracket in the upper slot of the front rail", ("anchor", (0, -8, -12))),
    ], new=lambda i: i.step == STEP["arm"], zoom=1.5)


@picture
def step_10b() -> None:
    """The load line pulled apart, seen from the right."""
    a = Assembly("line")
    m.add_frame(a, S)
    m.add_drive(a, "X4", S)
    m.add_arm(a, "X4", S)
    items = [i for i in a.items if i.group == "load line" or i.name == "arm"]
    items = pulled(items, {
        "arm": (0, -74, 58), "upper screw": (0, -118, 58), "upper screw/1": (0, -96, 58),
        "upper screw/behind": (0, -30, 58), "upper screw/behind/4": (0, 22, 58), "upper screw/behind/nut": (0, 34, 58),
        "rod end top": (0, 0, 58), "lock nut top": (0, 0, 32), "lock nut low": (0, 0, -14),
        "rod end low": (0, 0, -44),
        "lower screw": (0, 72, -44), "lower screw/behind": (0, 50, -44), "anchor": (0, 36, -44),
        "lower screw/1": (0, 18, -44), "lower screw/2": (0, -18, -44), "lower screw/nut": (0, -30, -44)})
    shot("step-10b", items, [
        ("M8 × 40 with a washer", "upper screw"),
        ("lever arm", (60, -94, HIGH + 60)),
        ("three washers between arm and ball", "upper screw/behind/2"),
        ("rod end M8", ("rod end top", (0, 0, 8))),
        ("washer and locknut M8", "upper screw/behind/nut"),
        ("thin nut M8 locks the rod end", "lock nut top"),
        ("load cell", ("load cell", (20, -6, 10))),
        ("thin nut M8", "lock nut low"),
        ("bracket", ("anchor", (0, -4, 2))),
        ("M8 × 40 with a washer, from behind", ("lower screw", (0, 14, 0))),
        ("one washer between bracket and ball", "lower screw/1"),
        ("washer and locknut M8", "lower screw/nut"),
    ], eye=(1.5, -0.7, 0.35), size=(1080, 1080), zoom=1.2)


@picture
def step_11() -> None:
    items = without(up_to(STEP["on the posts"], "C"), "guard")
    shot("step-11", items, [
        ("the disc must not turn: no M6 screws here. Behind it the cork ring sticks to the face plate",
         (-20, -26, HIGH + 34)),
        ("nut on the center bolt sets the torque", "brake/nut"),
        ("the disc hangs on the load line", ("upper screw", (0, -6, 0))),
    ], new=lambda i: i.step == STEP["brake"], zoom=1.35)


@picture
def step_11b() -> None:
    """The brake pulled apart, seen from the left."""
    items = [i for i in m.setup("C").items if i.name.startswith((
        "plate", "face plate", "center bolt", "cork ring", "disc", "brake", "upper screw", "rod end top"))]
    items = pulled(items, {
        "cork ring": (0, -40, 0), "disc": (0, -106, 0), "upper screw": (0, -106, 0), "rod end top": (0, -106, 0),
        "brake/washer that stands still": (0, -130, 0), "brake/thrust bearing": (0, -142, 0),
        "brake/washer that turns": (0, -152, 0), "brake/spring": (0, -164, 0),
        "brake/washer under the nut": (0, -178, 0), "brake/nut": (0, -190, 0)})
    shot("step-11b", items, [
        ("face plate with its bolt", (-30, -14, HIGH + 32)),
        ("cork ring, 100 × 56 mm, 6 mm thick", ("cork ring", (-36, 0, 26)), "left"),
        ("disc TR-R-122", ("disc", (60, 0, 130)), "right"),
        ("large washer", "brake/washer that stands still"),
        ("thrust bearing 8 × 16 × 5", "brake/thrust bearing"),
        ("large washer", "brake/washer that turns"),
        ("red die spring", "brake/spring"),
        ("large washer", "brake/washer under the nut"),
        ("locknut M8", "brake/nut"),
    ], eye=(-1.4, -0.52, 0.4), size=(1080, 860), zoom=1.15)


@picture
def change_x6() -> None:
    """What is different with an X6, pulled apart."""
    items = pulled([i for i in m.setup("free", "X6").items if i.step in (STEP["drive"], STEP["adapter"])],
                   HOUSING_APART | ADAPTER_APART | {"plate/housing": (0, -34, 0)} | {
                       f"plate/housing/{n}/washer": (0, -22, 0) for n in range(10)})
    items += plugs(items)
    items[-1] = cap(items[-1])
    shot("change-x6", items, [
        ("the cap moves to the X6's lower large plug", "cap"),
        ("X6: its two own pins go through the plate", ("drive", (-30, 10, 0))),
        ("drive plate TR-R-102", (-80, 1, HIGH + 40)),
        ("ten M3 × 14 with washers", "plate/housing/3/screw"),
        ("two spacers TR-R-112, no loose pins", ("spacer 1", (-16, 0, 16))),
        ("the same bolt, face plate and thin nut as before", ("face plate", (-30, 0, 34))),
        ("twelve M4 × 20", "face plate/output X6/3/screw"),
    ], eye=SIDE, size=(1080, 800))


def main(chosen: list[str]) -> None:
    for name, draw in PICTURES.items():
        if not chosen or any(name.startswith(c) for c in chosen):
            draw()


if __name__ == "__main__":
    main(sys.argv[1:])
