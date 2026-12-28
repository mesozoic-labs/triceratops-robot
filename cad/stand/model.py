# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The leg's stand: every made part, how each setup goes together, and what to take from the rig or to buy.

Frame of the stand: x forward and y outboard as on the leg, z up. The leg's plane is y = 0, the hip pitch axis is over
x = 0, and the top of the base board is z = 0. `hip` is the height of that axis over the board. The guide names the four
sides after what is there: toe side (+x), heel side (-x), guard side (+y) and post side (-y).

The stand is made from the motor rig after the rig's tests: its board, rails, bars, brackets, guard and load cell. All
metal joints are of one kind: a corner bracket with two screws M8 × 16 in slot nuts.

`s` says which board, which clear sheet and which load cell the builder has (cad.rig.bought.Stock).
"""

from __future__ import annotations

import math
from collections import Counter
from functools import lru_cache

import cadquery as cq

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item, pointing
from cad.common.fasteners import WASHER, Bought, Screw
from cad.common.part import Part, Vec, bounds
from cad.leg import layout as leg
from cad.rig import bought as rb
from cad.rig import model as rig
from cad.rig.bought import METRIC, Stock
from cad.rig.model import BACK, DOWN, FRONT, UP, X, Pile, add_bracket, made, plane

from . import bought as b

LEFT: Vec = (-1.0, 0.0, 0.0)
H = 20.0                                # half of a 40 mm profile
HOLE, LEG_T = fr.BRACKET_HOLE, fr.BRACKET_THICKNESS     # of a corner bracket
LARGE, W8, THIN = rb.LARGE_WASHER["M8"][2], WASHER["M8"][1], 4.0        # thickness of large washer, washer, thin nut

# --- frame ------------------------------------------------------------------------------------------------------------
RAIL, POST, BAR, GUARD_POST = rig.RAIL, 1000, rig.POST, rig.GUARD_POST  # all of them bars of the rig, none is cut
FACE = leg.SPINE[0]                     # the leg's spine lies on this face of the carriage
BAR_X, BAR_Y = 20.0, FACE - H           # the two upright bars of the carriage: their front slots are the hip interface
BAR_Z = (-60.0, BAR - 60.0)             # their ends, seen from the hip. Below -60 the leg needs the room
CORNER = (BAR_X + HOLE, FACE - 2 * H)   # where bar and post meet, in the corner of a bracket
POST_X, POST_Y = CORNER[0] + H, CORNER[1] - HOLE
HANGERS = (BAR_Z[0] + 19.0, BAR_Z[1] - 19.0)            # middle of the carriage's lower and upper brackets
RAIL_TOP, RAIL_Y = 40.0, POST_Y - 60.0 + RAIL / 2       # the rails end with the brackets behind the posts
RAIL_SCREW_Y = (-190.0, 60.0)
BOARD_Y = -40.0                         # middle of the board. It is the rig's, turned by 90 degrees

# --- foot plate, load cell, guard -------------------------------------------------------------------------------------
CELL_AT = (0.0, -90.0)                  # between the rails
CELL_WASHERS = 2                        # M8 washers between the thin nut and the cell
SEAT = 8.0                              # rod end under a large washer: this far beside the washer's hole
ROD_THREAD = rig.ROD_THREAD             # how deep the rod end sits in the load cell
GUARD_X, GUARD_Y = 20.0, 222.0          # middle of the clear sheet. The posts keep the distance they have on the rig
STRIP_Y = GUARD_Y - H - 9.0             # middle of the strip under the outer edge of the foot plate
PLATE_X, PLATE_Y = (-160.0, 200.0), (-142.0, GUARD_Y - H)
NARROW = 60.0                           # width of all narrow pieces of plywood
SHEET_UP = 150.0                        # the sheet's lower edge in the setups A, B and C. In D it stands on the board

# --- the bar that the foot hits ---------------------------------------------------------------------------------------
BLOCK_X, BLOCK_Y, LAYERS = (30.0, 30.0 + NARROW), (-64.0, 52.0), 3
BASE_X, BASE_Y = 100.0, (-100.0, 88.0)
BASE_SCREW_Y = (-80.0, 68.0)            # beside the ends of the bar
BARS = (30.0, 45.0)                     # heights that it stands for: the hip changes, not the bar
WALK_HIP = 316.0                        # height of the hip over the floor in the simulated walk

# --- the rest ---------------------------------------------------------------------------------------------------------
WEIGHT_Z = 106.0                        # bolt of the extra weight over the hip: the disc must pass over the stop
EARTH_Z, EARTH_BAR = 300.0, 100.0       # earth screws: on the toe side's post, and on the carriage over the hip
FREE_AIR = 25.0                         # at least this much under the lowest point the sole can reach, in setup A
SIT = 222.0                             # lowest height of the hip over the floor: metal meets metal in the knee's stop
CATCH = 8.0                             # the carriage may sink this much below the sit before the stop holds it
BOX_X, BOX_Y = 700.0, -100.0            # middle of the electronics box, and its door
BOX_FEET = (-190.0, 190.0)              # its two feet, from its middle. They are as long as the board is deep

# The step of cad/stand/BUILD.md that adds a thing.
STEP = {"base": 1, "posts": 2, "carriage": 3, "stop": 4, "guard": 5, "plate": 6, "place": 7, "bar": 8, "weight": 9}


# --- heights ----------------------------------------------------------------------------------------------------------

def cell_seat() -> float:
    """The load cell stands on a large washer, a thin nut and two washers."""
    return LARGE + THIN + CELL_WASHERS * W8


def under_plate(s: Stock = METRIC) -> float:
    r = fr.ROD_END["M8"]
    return cell_seat() + s.cell + r["length"] - ROD_THREAD + r["head_d"] / 2 + LARGE


def plate_top(s: Stock = METRIC) -> float:
    return under_plate(s) + s.board


def bar_top(s: Stock = METRIC) -> float:
    return RAIL_TOP + (1 + LAYERS) * s.board


@lru_cache
def lowest_sole() -> float:
    """How far below the hip the sole can reach: the knee as straight as its hard stop allows, a corner of the sole
    turned down, and the whole leg swung out until the sole hangs under the roll axis."""
    straight = leg.limits("flexion")[0][1]
    x, _, z, _ = leg.place("shank", (0.0, 0.0, straight, 0.0)) @ (leg.ANKLE[0], 0.0, leg.ANKLE[1], 1.0)
    down = math.hypot(x, z) + math.hypot(leg.SOLE_STRAIGHT / 2, leg.SOLE_DROP) + leg.SOLE_R
    return math.hypot(down, leg.ROLL_Y)


def hip_free(s: Stock = METRIC) -> float:
    """Setup A. The leg can go through its whole range and touches nothing. Rounded up to 10 mm."""
    return 10.0 * math.ceil((plate_top(s) + lowest_sole() + FREE_AIR) / 10)


def hip_loaded(s: Stock = METRIC) -> float:
    """Setup B. The foot stands on the plate while all joints are at zero."""
    return plate_top(s) - leg.FLOOR_Z


def hip_sit(s: Stock = METRIC) -> float:
    return plate_top(s) + SIT


def hip_bar(bar: float, s: Stock = METRIC) -> float:
    """Setup D. The bar sticks out over the floor of the walk by `bar`. That floor is only thought: nothing is there."""
    return bar_top(s) - bar + WALK_HIP


def cell_share(y: float = 0.0) -> float:
    """Which part of a force on the foot plate the load cell feels, for a foot at y."""
    return (STRIP_Y - y) / (STRIP_Y - CELL_AT[1])


SETUPS = {
    "A": "Free: the leg hangs high and moves through its whole range",
    "B": "Loaded: the hip is locked and the foot presses on the plate",
    "C": "Stand and sit: the carriage slides on the posts, and the leg carries it",
    "D": "Stumble: the hip is locked and the foot runs against a bar",
}


def hip_of(letter: str, s: Stock = METRIC) -> float:
    return {"A": hip_free, "B": hip_loaded, "C": hip_loaded, "D": lambda t: hip_bar(BARS[1], t)}[letter](s)


# --- made parts -------------------------------------------------------------------------------------------------------

WOOD = {"material": "plywood", "process": "hand", "finish": "edges sanded",
        "stock": "18 mm plywood, or 3/4 in, whose real thickness is 23/32 in"}


def slab(wide: float, deep: float, thick: float) -> cq.Workplane:
    """Its upper face is z = 0."""
    return cq.Workplane("XY").rect(wide, deep).extrude(-thick)


def old_holes() -> list[tuple[float, float]]:
    """The rig's holes in its board. On the stand it lies turned by 90 degrees."""
    return [(-f.at[1], f.at[0]) for f in rig.board().features]


@made("board")
def board(s: Stock = METRIC) -> Part:
    """The rig's board TR-R-141 with seven more holes. x and y as on the stand, but its middle is the origin."""
    t = s.board
    part = Part("TR-S-101", "Base board", slab(rig.BOARD, rig.BOARD, t), notes=(
        "This is the rig's board TR-R-141 with seven more holes, and its two battens stay under it. They lie under the "
        "upper and the lower edge of the top view. The upper edge becomes the guard side, the right one the toe side.",
        "The six holes marked \"rig\" are there already and stay empty. If you start with a new board, leave them out.",
        "±1 mm is good enough for the holes."), **WOOD)
    for x, y in old_holes():
        part.hole((x, y, 0), "-z", 10.0, t, through=True, note="rig", tag="old")
    for x in (-POST_X, POST_X):
        for y in RAIL_SCREW_Y:
            part.hole((x, y - BOARD_Y, 0), "-z", 10.0, t, through=True, note="rail", tag="rail")
    part.hole((CELL_AT[0], CELL_AT[1] - BOARD_Y, 0), "-z", 9.0, t, through=True, note="load cell", tag="cell")
    for x in guard_x():
        part.hole((x, GUARD_Y - H - HOLE - BOARD_Y, 0), "-z", 9.0, t, through=True, note="guard post", tag="guard")
    return part


def guard_x() -> tuple[float, float]:
    return GUARD_X - rig.GUARD_X, GUARD_X + rig.GUARD_X


@made("board")
def foot_plate(s: Stock = METRIC) -> Part:
    """The foot stands on it. Its middle is the origin and its top is z = 0."""
    x, y = middle(PLATE_X), middle(PLATE_Y)
    part = Part("TR-S-102", "Foot plate", slab(length(PLATE_X), length(PLATE_Y), s.board), notes=(
        f"Glue its upper edge in the top view, a {length(PLATE_X):g} mm edge, on the narrow edge of the strip "
        "TR-S-103, flush with the strip's outer face, and drive three wood screws 4 × 30 through it. The strip sticks "
        f"out {(2 * rig.GUARD_X + 2 * H - length(PLATE_X)) / 2:g} mm at both ends.",
        f"Draw a cross on top where the foot stands: from the middle of the plate {x:g} mm to the left in the top "
        f"view, toward the heel side, and {y:g} mm down, toward the post side."), **WOOD)
    return part


@made("board")
def strip(s: Stock = METRIC) -> Part:
    """Carries the outer edge of the foot plate. Lies flat with its outer face up; +y is its upper edge."""
    wide = 2 * rig.GUARD_X + 2 * H
    part = Part("TR-S-103", "Strip", slab(wide, NARROW, s.board), notes=(
        f"The edge that is {NARROW - STRIP_HOLE:g} mm from the holes is the upper one: the foot plate TR-S-102 is "
        "glued on it.",), **WOOD)
    for x in (-rig.GUARD_X, rig.GUARD_X):
        part.hole((x, -NARROW / 2 + STRIP_HOLE, 0), "-z", 9.0, s.board, through=True, note="guard post", tag="post")
    return part


STRIP_HOLE = 25.0                       # screws of the strip over its lower edge: the washer stays clear of the plate


@made("board")
def bar_base(s: Stock = METRIC) -> Part:
    part = Part("TR-S-104", "Base of the bar", slab(2 * BASE_X, length(BASE_Y), s.board), notes=(
        f"The three layers TR-S-105 are glued on it: {BLOCK_X[0] + BASE_X:g} mm from the left edge in the top view, "
        f"which is the heel side, {BASE_X - BLOCK_X[1]:g} mm from the right edge and {BLOCK_Y[0] - BASE_Y[0]:g} mm "
        "from both others.",), **WOOD)
    for x in (-POST_X, POST_X):
        for y in BASE_SCREW_Y:
            part.hole((x, y - middle(BASE_Y), 0), "-z", 9.0, s.board, through=True, note="rail", tag="rail")
    return part


@made("board")
def bar_layer(s: Stock = METRIC) -> Part:
    shape = slab(length(BLOCK_X), length(BLOCK_Y), s.board)
    return Part("TR-S-105", "Layer of the bar", shape, quantity=LAYERS, notes=(
        "Glue three of them on the base TR-S-104 and on each other, each with two wood screws 4 × 30, sunk 2 mm.",
        "Of the top layer, round the upper edge on the heel side to a radius of 2 to 3 mm: the sole hits it."), **WOOD)


@made("board")
def stop_beam(s: Stock = METRIC) -> Part:
    """Behind the posts. Lies flat with the face to the posts up."""
    part = Part("TR-S-106", "Stop, beam", slab(2 * POST_X + 2 * H, NARROW, s.board), notes=(
        f"The two blocks TR-S-107 are glued on its middle, {(2 * POST_X + 2 * H - STOP_WIDE) / 2:g} mm from both "
        "ends, all upper edges in one line.",), **WOOD)
    for x in (-POST_X, POST_X):
        part.hole((x, 0, 0), "-z", 9.0, s.board, through=True, note="post", tag="post")
    return part


@made("board")
def stop_block(s: Stock = METRIC) -> Part:
    """Two of them between the posts: the carriage's lower brackets land on their upper edges."""
    return Part("TR-S-107", "Stop, block", slab(STOP_WIDE, NARROW, s.board), quantity=2, notes=(
        "Glue both on each other and on the middle of the beam TR-S-106, all upper edges in one line, with two wood "
        "screws 4 × 30 for each.",), **WOOD)


STOP_WIDE = 76.0                        # the posts leave 82


@made("board")
def spacer(s: Stock = METRIC) -> Part:
    """Between the carriage and the extra weight."""
    part = Part("TR-S-108", "Spacer", slab(36.0, NARROW, s.board), quantity=3, **WOOD)
    part.hole((0, 0, 0), "-z", 9.0, s.board, through=True, note="bolt M8 × 70", tag="bolt")
    return part


@made("board")
def button_foot(s: Stock = METRIC) -> Part:
    return Part("TR-S-109", "Foot of a stop button", slab(190.0, 130.0, s.board), quantity=2, notes=(
        "Screw the button's yellow box on it with two wood screws 4 × 16 through the holes in the box's bottom.",),
        **WOOD)


@made("board")
def box_foot(s: Stock = METRIC) -> Part:
    return Part("TR-S-110", "Foot of the electronics box", slab(NARROW, rig.BOARD, s.board), quantity=2, notes=(
        "Two pieces under the box, at right angles to its door, screwed from inside through the box's bottom.",),
        **WOOD | {"material": "softwood", "stock": "straight wood 60 to 70 mm wide and 18 to 20 mm thick, for example "
                                                   "1 × 3 lumber"})


def box_foot_y() -> tuple[float, float]:
    """The feet of the electronics box end in line with the board, so a clamp at the table's edge holds them."""
    return BOARD_Y - rig.BOARD / 2, BOARD_Y + rig.BOARD / 2


def middle(pair: tuple[float, float]) -> float:
    return (pair[0] + pair[1]) / 2


def length(pair: tuple[float, float]) -> float:
    return pair[1] - pair[0]


# --- putting it together ----------------------------------------------------------------------------------------------

def side_name(x: float) -> str:
    return "heel" if x < 0 else "toe"


def add_base(a: Assembly, s: Stock) -> None:
    """Board with its battens, two rails, and the stud for the load cell. The guard's two brackets join them, so that
    nobody needs to get under the board later."""
    how, under = {"group": "base", "step": STEP["base"]}, -s.board
    a.add("board", board(s), cq.Location(cq.Vector(0, BOARD_Y, 0)), **how)
    for name, sign in (("post side", -1), ("guard side", 1)):
        a.add(f"batten {name}", rig.batten(s), plane((0, BOARD_Y + sign * (rig.BOARD - rig.BATTEN) / 2, under), BACK,
                                                     UP), **how)
    for x in (-POST_X, POST_X):
        name = f"rail {side_name(x)}"
        a.add(name, fr.profile(40, 40, RAIL), plane((x, RAIL_Y, H), BACK, UP), **how)
        for n, y in enumerate(RAIL_SCREW_Y):
            a.add(f"{name}/nut{n}", fr.slot_nut("M8"), plane((x, y, 0), BACK, DOWN), **how)
            head = Pile(a, f"{name}/screw{n}", (x, y, under), DOWN, **how).large("washer").at
            a.add(f"{name}/screw{n}", Screw("M8", 30, grade="8.8"), pointing(head, UP), **how)
    head = Pile(a, "stud", (*CELL_AT, under), DOWN, **how).large("washer below").at
    a.add("stud", Screw("M8", 40, grade="8.8"), pointing(head, UP), **how)
    Pile(a, "stud", (*CELL_AT, 0.0), UP, **how).large("washer above").put(fr.thin_nut("M8"), THIN, "nut")


def add_posts(a: Assembly) -> None:
    how = {"group": "posts", "step": STEP["posts"]}
    for x in (-POST_X, POST_X):
        name = f"post {side_name(x)}"
        a.add(name, fr.profile(40, 40, POST), plane((x, POST_Y, RAIL_TOP + POST / 2), UP, BACK), **how)
        for where, sign in (("guard side", 1.0), ("post side", -1.0)):
            add_bracket(a, f"{name} foot {where}", (x, POST_Y + sign * H, RAIL_TOP), (0.0, sign, 0.0), UP,
                        slots=(BACK, UP), **how)


def add_carriage(a: Assembly, hip: float) -> None:
    """Two upright bars. Each hangs on its own post with two brackets; the leg's spine joins them in front."""
    how = {"group": "carriage", "step": STEP["carriage"]}
    for x in (-BAR_X, BAR_X):
        sign, name = 1.0 if x > 0 else -1.0, f"bar {side_name(x)}"
        a.add(name, fr.profile(40, 40, BAR), plane((x, BAR_Y, hip + middle(BAR_Z)), UP, BACK), **how)
        for where, z in zip(("lower", "upper"), HANGERS):
            add_bracket(a, f"{name} hanger {where}", (sign * CORNER[0], CORNER[1], hip + z), (-sign, 0.0, 0.0), FRONT,
                        slots=(UP, UP), **how)
        for n, z in enumerate(z for ix, z in leg.INTERFACE if ix == x):     # the screws belong to the leg
            a.add(f"{name}/hip nut{n}", fr.slot_nut("M6"), plane((x, FACE, hip + z), UP, BACK), **how)


def add_stop(a: Assembly, top: float, s: Stock) -> None:
    """The hard catch: the carriage cannot sink below it. It slides on the posts before anything breaks."""
    how, y = {"group": "stop", "step": STEP["stop"]}, POST_Y - H
    a.add("stop beam", stop_beam(s), plane((0, y, top - NARROW / 2), X, BACK), **how)
    for n in range(2):
        a.add(f"stop block {n}", stop_block(s), plane((0, y + (n + 1) * s.board, top - NARROW / 2), X, BACK), **how)
    for n, x in enumerate((-POST_X, POST_X)):
        a.add(f"stop/nut{n}", fr.slot_nut("M8"), plane((x, y, top - NARROW / 2), UP, FRONT), **how)
        head = Pile(a, f"stop/screw{n}", (x, y - s.board, top - NARROW / 2), FRONT, **how).large("washer").at
        a.add(f"stop/screw{n}", Screw("M8", 30, grade="8.8"), pointing(head, BACK), **how)


def add_guard(a: Assembly, s: Stock, up: float) -> None:
    """The rig's guard. Its sheet stands on the board, or `up` higher on two slot nuts."""
    how, inner = {"group": "guard", "step": STEP["guard"]}, GUARD_Y - H
    for x in guard_x():
        name, way = f"guard post {side_name(x)}", 1.0 if x < GUARD_X else -1.0
        a.add(name, fr.profile(40, 40, GUARD_POST), plane((x, GUARD_Y, GUARD_POST / 2), UP, BACK), **how)
        foot, hole = f"{name} foot", (x, inner - HOLE)
        add_bracket(a, foot, (x, inner, 0), FRONT, UP, slots=(None, UP), **how)
        # Its screw goes down through the board. From below, its tip would stand in the way of the key for the post
        first = how | {"step": STEP["base"]}
        a[foot].step = STEP["base"]
        head = Pile(a, f"{foot}/down", (*hole, LEG_T), UP, **first).washers().at
        a.add(f"{foot}/down", Screw("M8", 40, grade="8.8"), pointing(head, DOWN), **first)
        Pile(a, f"{foot}/down", (*hole, -s.board), DOWN, **first).large("washer below").nut()
        if up:                                  # the sheet stands on the upper ends of two slot nuts, 22 mm long
            at, out = (x + way * H, GUARD_Y, up - 11.0), (way, 0.0, 0.0)
            a.add(f"{name}/rest nut", fr.slot_nut("M8"), plane(at, UP, out), **how)
            head = Pile(a, f"{name}/rest", at, out, **how).washers(3).at
            a.add(f"{name}/rest", Screw("M8", 16, grade="8.8"), pointing(head, tuple(-c for c in out)), **how)
    a.add("guard sheet", rb.guard_sheet(*s.guard), cq.Location(cq.Vector(GUARD_X, GUARD_Y, up)), **how)


def add_plate(a: Assembly, s: Stock) -> None:
    """The foot plate: its outer edge on the strip between the guard posts, its inner end on the load cell."""
    how, low = {"group": "plate", "step": STEP["plate"]}, under_plate(s)
    a.add("foot plate", foot_plate(s), cq.Location(cq.Vector(middle(PLATE_X), middle(PLATE_Y), low + s.board)), **how)
    z = low - NARROW / 2
    a.add("strip", strip(s), plane((GUARD_X, GUARD_Y - H, z), LEFT, BACK), **how)
    for n, x in enumerate(guard_x()):
        at = (x, GUARD_Y - H, low - NARROW + STRIP_HOLE)
        a.add(f"strip/nut{n}", fr.slot_nut("M8"), plane(at, UP, FRONT), **how)
        head = Pile(a, f"strip/screw{n}", (x, at[1] - s.board, at[2]), FRONT, **how).large("washer").at
        a.add(f"strip/screw{n}", Screw("M8", 30, grade="8.8"), pointing(head, BACK), **how)
    a.add("seat washer", rb.large_washer(), cq.Location(cq.Vector(CELL_AT[0], CELL_AT[1] - SEAT, low - LARGE)), **how)
    Pile(a, "load cell", (*CELL_AT, LARGE + THIN), UP, **how).washers(CELL_WASHERS)
    seat = cell_seat()
    a.add("load cell", fr.load_cell(s.cell), cq.Location(cq.Vector(*CELL_AT, seat + s.cell / 2)), **how)
    a.add("load cell/lock nut", fr.thin_nut("M8"), cq.Location(cq.Vector(*CELL_AT, seat + s.cell)), **how)
    ball = seat + s.cell + fr.ROD_END["M8"]["length"] - ROD_THREAD
    a.add("rod end", rb.rod_end(), plane((*CELL_AT, ball), BACK, UP), **how)        # its round edge lies along x


def add_bar(a: Assembly, s: Stock) -> None:
    """Instead of the foot plate: a bar on both rails, for the foot to run against."""
    how, top = {"group": "bar", "step": STEP["bar"]}, RAIL_TOP + s.board
    a.add("bar base", bar_base(s), cq.Location(cq.Vector(0, middle(BASE_Y), top)), **how)
    for n in range(LAYERS):
        a.add(f"bar layer {n}", bar_layer(s), cq.Location(cq.Vector(middle(BLOCK_X), middle(BLOCK_Y),
                                                                    top + (n + 1) * s.board)), **how)
    for n, (x, y) in enumerate((x, y) for x in (-POST_X, POST_X) for y in BASE_SCREW_Y):
        a.add(f"bar/nut{n}", fr.slot_nut("M8"), plane((x, y, RAIL_TOP), BACK, UP), **how)
        head = Pile(a, f"bar/screw{n}", (x, y, top), UP, **how).large("washer").at
        a.add(f"bar/screw{n}", Screw("M8", 30, grade="8.8"), pointing(head, DOWN), **how)


def add_weight(a: Assembly, hip: float, s: Stock) -> None:
    """The rig's steel disc behind the carriage. Its bolt goes between the posts."""
    how, z = {"group": "carriage", "step": STEP["weight"]}, hip + WEIGHT_Z
    back = FACE - 2 * H
    a.add("weight/nut", fr.slot_nut("M8"), plane((BAR_X, back, z), UP, FRONT), **how)
    for n in range(3):
        a.add(f"spacer {n}", spacer(s), plane((BAR_X, back - n * s.board, z), X, BACK), **how)
    face = back - 3 * s.board
    a.add("disc", rig.disc(s), plane((BAR_X, face, z), X, FRONT), **how)
    a.add("weight/bolt", rb.hex_bolt(rig.BOLT_L), plane((BAR_X, face - s.plate, z), X, BACK), **how)


def ring_lug() -> Bought:
    """M6, for the earth wire. Lies on z = 0, its wire goes along -y."""
    tail = cq.Workplane("XY").box(7, 22, 1.5, centered=(True, False, False)).translate((0, -22, 0))
    lug = cq.Workplane("XY").circle(6).extrude(1.5).union(tail).cut(cq.Workplane("XY").circle(3.2).extrude(1.5))
    return b.shown("ring lug M6", lug)


def add_earth(a: Assembly, hip: float) -> None:
    """The earth wire of the box ends on the post of the toe side. A second one goes from there to the carriage."""
    for name, at, lugs, group in (("earth screw post", (POST_X + H, POST_Y, EARTH_Z), 2, "posts"),
                                  ("earth screw carriage", (BAR_X + H, BAR_Y, hip + EARTH_BAR), 1, "carriage")):
        how = {"group": group, "step": STEP["place"]}
        a.add(f"{name}/nut", fr.slot_nut("M6"), plane(at, UP, X), **how)
        pile = Pile(a, name, at, X, **how).put(fr.toothed_washer("M6"), 0.7, "tooth in")
        for n in range(lugs):
            a.add(f"{name}/lug{n}", ring_lug(), plane(pile.at, BACK, X), group="reference", step=STEP["place"])
            pile.skip(1.5)
        pile.put(fr.toothed_washer("M6"), 0.7, "tooth out")
        a.add(name, Screw("M6", 12, grade="12.9"), pointing(pile.at, LEFT), **how)      # the kind the leg needs too


def add_box(a: Assembly, s: Stock, door: float = 0.0) -> None:
    """The electronics box beside the stand, on two feet. The table is as high as the underside of the battens."""
    how, table = {"group": "reference", "step": STEP["place"]}, -2 * s.board
    for n, x in enumerate(BOX_FEET):
        a.add(f"box foot {n}", box_foot(s), cq.Location(cq.Vector(BOX_X + x, middle(box_foot_y()), table + s.board)),
              group="box", step=STEP["place"])
    a.add("electronics box", b.box(door), cq.Location(cq.Vector(BOX_X, BOX_Y, table + s.board)), **how)


def setup(letter: str = "A", s: Stock = METRIC, *, hip: float | None = None, weight: bool = False,
          box: bool = False) -> Assembly:
    """The whole stand without the leg. hip: height of the hip over the board, if not the usual one."""
    if letter not in SETUPS:
        raise ValueError(f"there is no setup {letter!r}: use one of {', '.join(SETUPS)}")
    hip = hip_of(letter, s) if hip is None else hip
    a = Assembly(f"setup {letter}")
    add_base(a, s)
    add_posts(a)
    add_carriage(a, hip)
    under = hip + BAR_Z[0]                      # where the lower brackets end
    add_stop(a, hip_sit(s) + BAR_Z[0] - CATCH if letter == "C" else under, s)
    add_guard(a, s, 0.0 if letter == "D" else SHEET_UP)
    add_bar(a, s) if letter == "D" else add_plate(a, s)
    if weight:
        add_weight(a, hip, s)
    add_earth(a, hip)
    if box:
        add_box(a, s)
    return a


# --- what to make and to buy ------------------------------------------------------------------------------------------

# All new pieces of plywood come from one panel: number, lower left corner, width and height on the panel.
PANEL = 610.0
CUTS = [("TR-S-103", 0, 0, 464, 60), ("TR-S-108", 469, 0, 36, 60), ("TR-S-108", 510, 0, 36, 60),
        ("TR-S-108", 551, 0, 36, 60),
        ("TR-S-102", 0, 65, 360, 344), ("TR-S-104", 365, 65, 200, 188), ("TR-S-109", 365, 258, 190, 130),
        ("TR-S-109", 0, 414, 190, 130), ("TR-S-105", 195, 414, 60, 116), ("TR-S-105", 260, 414, 60, 116),
        ("TR-S-105", 325, 414, 60, 116), ("TR-S-106", 390, 414, 162, 60), ("TR-S-107", 390, 479, 76, 60),
        ("TR-S-107", 471, 479, 76, 60)]
FROM_PANEL = frozenset(number for number, *_ in CUTS)

# Things that no model shows: what for, and how many each step of BUILD.md needs. Step 0 is the wood work.
MORE: dict[str, tuple[str, dict[int, int]]] = {
    "PLYWOOD-18-610x610": ("foot plate, bar, stop, buttons", {0: 1}),
    "GLUE-WOOD": ("foot plate, bar, stop", {0: 1}),
    "WOODSCREW-4x30": ("foot plate 3, bar 6, stop 4", {0: 13}),
    "LUMBER-19x64x1300": ("feet of the electronics box: the other half of the rig's 8 ft board", {0: 1}),
    "WOODSCREW-4x16": ("electronics box 6, stop buttons 4", {STEP["place"]: 10}),
    "CLAMP-F-150": ("stand 2, electronics box 1", {STEP["posts"]: 2, STEP["place"]: 1}),
    "WIRE-14AWG-GREEN-YELLOW": ("earth from the post to the carriage", {STEP["place"]: 1}),
    "LUG-M6": ("both ends of that wire", {STEP["place"]: 2}),
    "TAPE-WARNING-50": ("zone around the leg", {STEP["place"]: 1}),
    "DIAL-GAUGE-MAGNET": ("play of knee and hip pitch", {STEP["bar"]: 1}),
}
USED_UP = frozenset({"PLYWOOD-18-610x610", "WOODSCREW-4x30", "WOODSCREW-4x16"})        # of these the rig leaves nothing
TEXT = rig.TEXT | {
    "GLUE-WOOD": "Wood glue, white or yellow, smallest bottle",
    "WIRE-14AWG-GREEN-YELLOW": "Wire 14 AWG or 2.5 mm², stranded, green and yellow, a piece of 0.8 m",
    "LUG-M6": "Ring lug M6 for wire of 14 AWG, blue",
    "DIAL-GAUGE-MAGNET": "Dial gauge, 0 to 10 mm, 0.01 mm for each line, on a magnetic foot with an arm",
}
PLACE = {"base": "board and rails", "posts": "posts", "carriage": "carriage", "stop": "stop", "guard": "guard",
         "plate": "foot plate and load cell", "place": "earth", "bar": "bar", "weight": "weight (extra)"}


def describe(thing: Bought | Screw) -> tuple[str, str]:
    """ID and plain text of a bought part."""
    if isinstance(thing, Bought):
        return thing.id, TEXT.get(thing.id, thing.text)
    return rig.describe(thing)


def bought_items(a: Assembly) -> list[Item]:
    return [i for i in a.items if not isinstance(i.thing, Part)
            and not getattr(i.thing, "id", "").startswith("reference")]


def bill() -> dict:
    """Parts to make by number, bought parts by ID with quantity, text and place.

    The setups use the same things one after the other. So the most that any one of them needs is enough."""
    place = {step: PLACE[name] for name, step in STEP.items()}
    made_: Counter[str] = Counter()
    count: Counter[str] = Counter()
    text: dict[str, str] = {}
    where: dict[str, dict[str, int]] = {}
    for letter in SETUPS:
        a = setup(letter, weight=letter == "C", box=letter == "A")
        made_ |= Counter(a.made())      # the larger number of each
        here: dict[str, Counter[str]] = {}
        for item in bought_items(a):
            key, text[key] = describe(item.thing)
            here.setdefault(key, Counter())[place[item.step]] += 1
        count |= Counter({key: places.total() for key, places in here.items()})
        for key, places in here.items():
            for name, n in places.items():
                where.setdefault(key, {})[name] = max(n, where.get(key, {}).get(name, 0))
    made_["TR-S-109"] = 2               # the feet of the two stop buttons stand far away, no setup shows them
    out = {key: {"quantity": count[key], "text": text[key],
                 "where": ", ".join(f"{name} {n}" for name, n in where[key].items())} for key in count}
    out |= {key: {"quantity": sum(steps.values()), "text": TEXT[key], "where": what}
            for key, (what, steps) in MORE.items()}
    return {"made": dict(sorted(made_.items())), "bought": dict(sorted(out.items()))}


def by_step() -> dict[int, dict[str, tuple[int, str]]]:
    """What each step of BUILD.md needs: {step: {number or ID: (quantity, text)}}. Made parts first."""
    out: dict[int, dict[str, tuple[int, str]]] = {n: {} for n in (0, *STEP.values())}
    for number, *_ in CUTS:
        part = next(p for p in made_parts() if p.number == number)
        out[0][number] = (part.quantity, part.name)
    out[0]["TR-S-110"] = (2, box_foot().name)
    for a, steps in ((setup("A", box=True), range(1, 8)), (setup("D"), (STEP["bar"],)),
                     (setup("C", weight=True), (STEP["weight"],))):
        for item in sorted((i for i in a.items if i.step in steps and not getattr(i.thing, "id", "")
                            .startswith("reference")), key=lambda i: not isinstance(i.thing, Part)):
            key, text = (item.thing.number, item.thing.name) if isinstance(item.thing, Part) else describe(item.thing)
            out[item.step][key] = (out[item.step].get(key, (0, ""))[0] + 1, text)
    out[STEP["place"]] = {"TR-S-109": (2, button_foot().name)} | out[STEP["place"]]
    for key, (_, steps) in MORE.items():
        for step, n in steps.items():
            out[step][key] = (n, TEXT[key])
    return out


def made_parts() -> list[Part]:
    return [board(), foot_plate(), strip(), bar_base(), bar_layer(), stop_beam(), stop_block(), spacer(), button_foot(),
            box_foot()]


@lru_cache
def wood_size(number: str) -> tuple[float, float]:
    box = bounds(next(p for p in made_parts() if p.number == number).solid.val())
    return round(box.xlen, 1), round(box.ylen, 1)
