# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The motor rig: every made part, how each test setup goes together, and what to buy.

Frame of the rig: x to the right, y away from the operator, z up. The top of the two rails is z = 0. The drive turns
about the line x = 0, z = axis(s), and its output faces the operator.

What sits on the drive is modeled in the drive's own frame, the one of cad/common/drives.py: origin on the axis at the
housing's mounting face, +z out of the output. So no part can be mirrored against the drive.

`s` says which sheet and which load cell the builder got (bought.Stock). METRIC and INCH both fit: check.py proves it.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass, replace
from functools import lru_cache, wraps

import cadquery as cq

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item, pointing
from cad.common.drives import DRIVES, Drive, _place
from cad.common.fasteners import NUT, WASHER, Bought, Screw, nut, pin, washer
from cad.common.part import Part, Vec

from . import bought as b
from .bought import METRIC, Stock

# --- main dimensions (mm) ---------------------------------------------------------------------------------------------
RAIL, POST, GUARD_POST = 320, 250, 345  # lengths of 40 × 40 profile, two of each
BARS = ((GUARD_POST, GUARD_POST, POST), (RAIL, RAIL, POST))     # what is cut from each of two bars of 1 m
RAIL_X, RAIL_Y = 35.0, (20.0, 60.0)     # middle of both rails; front rail, back rail. They touch each other.
POST_X, POST_Y = 65.0, 60.0
BOARD = 600.0                           # square; the drive's axis is over its middle line, the rails' front over y = 0
BATTEN = 60.0
RAIL_SCREW_X = (-105.0, 175.0)
ROD_THREAD = 10.1                       # how deep each rod end sits in the load cell

HOUSING_Y = 40.0 - b.INSULATOR_H        # the mounting face of the drive
PLATE_W, RIM = 165.0, 65.0              # drive plate; its four holes for the insulators
STUD_L, STUD_OUT = 20.0, 9.0            # set screw between slot nut and insulator: length, and how much sticks out
TWIST = {"X4": 20.0, "X6": -42.0}       # turns the drives so that their plugs point straight up and down
SENSOR = (0.0, -60.0)                   # screw for thermistor 2, on an M4 ring lug: outside the face plate, for the key
OWN_PIN = 5.6                           # the X6 has two pins of 5 mm of its own: loose holes for them
HOUSING_SCREW = {"X4": ("M3", 12.0), "X6": ("M3", 14.0)}
HUB_SCREW = {"X4": ("M3", 20.0), "X6": ("M4", 20.0)}

# 3 mm of metal or more stays between a screw hole and the edge: laser cutting wants half the sheet's thickness.
SPACER_D = {"X4": 35.5, "X6": 55.5}
HUB_AIR = 1.0                           # all round, between the spacers and the drive plate
HEX = 13.3                              # six-sided hole in the spacers for the head of the center bolt
FACE_D, FACE_CIRCLE, RING_BORE = 100.0, 80.0, 56.0
HUB_AT = {"X4": 30.0, "X6": 15.0}       # angle of the first hub screw on the face plate, whose M6 threads start at 0
PIN_HOLE = 3.4                          # for the 3 mm pins: a stop, not a fit
BOLT_L = 70.0                           # center bolt

ARM = {"X4": 110.0, "X6": 160.0}        # lever lengths
ARM_END = 15.0                          # radius of the arm's outer end
LEVER_HOLE = 8.4
DISC_D = 320.0
BRAKE = ARM["X4"]                       # the brake holds the disc at this radius, in line with the arm's inner hole
BALL, W8 = fr.ROD_END["M8"]["ball_width"], WASHER["M8"][1]
TOP_WASHERS, LOW_WASHERS = 3, 1         # M8 washers between arm and upper ball, between bracket and lower ball
SPRING_PRESSED = 21.0                   # length of the brake's spring in the pictures

GUARD_X, GUARD_Y = 212.0, -100.0        # middle of the guard posts. The sheet stands in the slots that face each other
STOP = (165.0, -240.0)                  # middle of the stop button's box: the board's corner stays free for a clamp
EARTH_X = -105.0                        # earth screw, at the back of the back rail, and the one on top of the front rail
TAPE = 50.0                             # width of the marking tape along the left, the back and the right edge

# The step of docs/guide/04-build-the-rig.md that adds a thing. Its pictures color what is new by this number.
STEP = {"board": 1, "posts": 2, "insulators": 3, "drive": 4, "adapter": 5, "on the posts": 6, "guard": 7,
        "stop button": 8, "disc": 9, "arm": 10, "brake": 11}


# --- places -----------------------------------------------------------------------------------------------------------

def balls(s: Stock) -> float:
    """From the middle of the lower ball to the middle of the upper one."""
    return s.cell + 2 * (fr.ROD_END["M8"]["length"] - ROD_THREAD)


def axis(s: Stock = METRIC) -> float:
    """Height of the drive's axis. The lever arm lies level when the load line stands on its bracket."""
    return fr.BRACKET_HOLE + balls(s)


def plane(origin: Vec, x: Vec, normal: Vec) -> cq.Location:
    return cq.Plane(origin=origin, xDir=x, normal=normal).location


def drive_at(s: Stock) -> cq.Location:
    """The drive's frame in the rig, but not twisted."""
    return plane((0, HOUSING_Y, axis(s)), (1, 0, 0), (0, -1, 0))


def turned(angle: float, z: float = 0.0) -> cq.Location:
    return cq.Location(cq.Vector(0, 0, z), cq.Vector(0, 0, 1), angle)


def polar(r: float, degrees: float) -> tuple[float, float]:
    return r * math.cos(math.radians(degrees)), r * math.sin(math.radians(degrees))


def step_by(at: Vec, direction: Vec, distance: float) -> Vec:
    return tuple(a + distance * d for a, d in zip(at, direction))


@dataclass(frozen=True)
class Levels:
    """Where the parts on the output start and end, along the drive's axis from its mounting face."""

    hub: float                          # face of the drive's hub
    face: float                         # back of the face plate
    front: float                        # its front: the ring lies on it
    seat: float                         # front of the ring: arm or disc lies on it
    top: float                          # front of arm or disc


def levels(s: Stock) -> Levels:
    hub = DRIVES["X4"].hub_h
    assert hub == DRIVES["X6"].hub_h
    face = hub + 2 * s.spacer
    return Levels(hub, face, face + s.plate, face + 2 * s.plate, face + 3 * s.plate)


@lru_cache
def mounted(name: str) -> Drive:
    """The drive with its output turned so that the face plate stands square, however the housing is turned."""
    drive = DRIVES[name]
    back = HUB_AT[name] - drive.hub_screws.angles[0] - TWIST[name]

    def turn(ring):
        return ring and replace(ring, angles=tuple(a + back for a in ring.angles))
    return replace(drive, hub_screws=turn(drive.hub_screws), hub_pins=turn(drive.hub_pins))


# --- made parts -------------------------------------------------------------------------------------------------------

ALU = {"material": "6061-T6 aluminium", "process": "cut", "finish": "as cut, both faces flat, all edges deburred"}


def sheet(mm: str, inch: str) -> str:
    return f"{mm} mm plate, or {inch} in"


def made(field: str) -> Callable:
    """A made part depends only on this field of Stock, the thickness of its own sheet. It is drawn once for each."""
    def wrap(draw: Callable[..., Part]) -> Callable[..., Part]:
        keep = lru_cache(draw)

        @wraps(draw)
        def part(*args) -> Part:
            *name, s = args if args and isinstance(args[-1], Stock) else (*args, METRIC)
            return keep(*name, replace(METRIC, **{field: getattr(s, field)}))
        return part
    return wrap


@made("plate")
def drive_plate(name: str, s: Stock = METRIC) -> Part:
    """Carries the drive's housing the way the leg's yoke does: 6 mm thick. z = 0 touches the housing."""
    drive, t = DRIVES[name], s.plate
    solid = cq.Workplane("XY").rect(PLATE_W, PLATE_W).extrude(t).edges("|Z").fillet(8)
    part = Part({"X4": "TR-R-101", "X6": "TR-R-102"}[name], f"Drive plate {name}", solid, stock=sheet("6", "1/4"),
                notes=(f"Later the builder paints both faces matte black. Ø{drive.body_d + 5:g} in the middle of both "
                       "faces and 20 × 20 at the corner holes of the front stay bare: drive and screws press there. "
                       "The shop may anodize it instead, in any color.",), **ALU)
    twist = turned(TWIST[name])
    part.hole((0, 0, t), "-z", SPACER_D[name] + 2 * HUB_AIR, t, through=True, note=f"{name} hub passes", tag="hub")
    for x, y in drive.housing_screws.points():
        part.clearance(_place(twist, (x, y, t)), "-z", "M3", t, note="housing screw", tag="housing")
    if drive.housing_pins.post:
        for x, y in drive.housing_pins.points():
            part.hole(_place(twist, (x, y, t)), "-z", OWN_PIN, t, through=True, note="drive's own pin", tag="pin")
    for x, y in ((sx * RIM, sy * RIM) for sx in (-1, 1) for sy in (-1, 1)):
        part.clearance((x, y, t), "-z", "M8", t, note="insulator", tag="corner")
    part.clearance((*SENSOR, t), "-z", "M4", t, note="thermistor", tag="sensor")
    return part


def _hub_holes(part: Part, name: str, thickness: float) -> None:
    """The holes for the drive's output: its screws and, on the X4, three pins between them."""
    drive = DRIVES[name]
    for k in range(len(drive.hub_screws.angles)):
        x, y = polar(drive.hub_screws.circle / 2, HUB_AT[name] + 360 / len(drive.hub_screws.angles) * k)
        part.clearance((x, y, thickness), "-z", drive.hub_screws.size, thickness, note=f"{name} output",
                       tag=f"output {name}")
    if drive.hub_pins:
        lead = drive.hub_pins.angles[0] - drive.hub_screws.angles[0]
        for k in range(len(drive.hub_pins.angles)):
            x, y = polar(drive.hub_pins.circle / 2, HUB_AT[name] + lead + 120 * k)
            part.hole((x, y, thickness), "-z", PIN_HOLE, thickness, through=True, note=f"3 mm pin, {name}",
                      tag=f"pin {name}")


@made("spacer")
def spacer(name: str, s: Stock = METRIC) -> Part:
    """Fills the gap from the drive's hub to the face plate, two on top of each other."""
    t = s.spacer
    solid = cq.Workplane("XY").circle(SPACER_D[name] / 2).polygon(6, HEX / math.cos(math.pi / 6)).extrude(t)
    part = Part({"X4": "TR-R-111", "X6": "TR-R-112"}[name], f"Spacer {name}", solid, quantity=2,
                stock=sheet("5", "3/16"), notes=(
                    f"The hole in the middle is six-sided, {HEX:g} across the flats.",
                    "If the face plate is 1/4 in thick, take 3/16 in: with 5 mm the screws hold too little."), **ALU)
    _hub_holes(part, name, t)
    return part


@made("plate")
def face_plate(s: Stock = METRIC) -> Part:
    """Sits on the spacers and fits both drives. Its six M6 threads carry ring, arm and disc."""
    t = s.plate
    part = Part("TR-R-113", "Face plate", cq.Workplane("XY").circle(FACE_D / 2).extrude(t), stock=sheet("6", "1/4"),
                notes=("The six M6 threads come after the cutting, from the shop or by hand. Cut their holes 5.0 mm.",),
                **ALU)
    part.hole((0, 0, t), "-z", LEVER_HOLE, t, through=True, note="center bolt M8", tag="center")
    for name in DRIVES:
        _hub_holes(part, name, t)
    for k in range(6):
        part.tap((*polar(FACE_CIRCLE / 2, 60 * k), t), "-z", "M6", t, through=True, note="ring, arm, disc", tag="face")
    return part


def _face_holes(part: Part, thickness: float) -> None:
    for k in range(6):
        part.clearance((*polar(FACE_CIRCLE / 2, 60 * k), thickness), "-z", "M6", thickness, note="face plate",
                       tag="face")


@made("plate")
def ring(s: Stock = METRIC) -> Part:
    """Keeps arm and disc off the screw heads on the face plate. Also the pattern for the brake's cork ring."""
    t = s.plate
    solid = cq.Workplane("XY").circle(FACE_D / 2).circle(RING_BORE / 2).extrude(t)
    part = Part("TR-R-114", "Ring", solid, stock=sheet("6", "1/4"),
                notes=(f"Hole in the middle {RING_BORE:g} mm, on the same center as the outside.",), **ALU)
    _face_holes(part, t)
    return part


@made("plate")
def arm(s: Stock = METRIC) -> Part:
    """Lever arm. Lies along +x, z = 0 touches the ring."""
    t, far, r0, r1 = s.plate, ARM["X6"], FACE_D / 2, ARM_END
    lean = math.asin((r0 - r1) / far)
    sin, cos = math.sin(lean), math.cos(lean)
    edge = [(r0 * sin, r0 * cos), (far + r1 * sin, r1 * cos), (far + r1 * sin, -r1 * cos), (r0 * sin, -r0 * cos)]
    solid = (cq.Workplane("XY").circle(r0).extrude(t).union(cq.Workplane("XY").center(far, 0).circle(r1).extrude(t))
             .union(cq.Workplane("XY").polyline(edge).close().extrude(t)))
    part = Part("TR-R-121", "Lever arm", solid, stock=sheet("6", "1/4"),
                notes=(f"Lever lengths {ARM['X4']:g} and {ARM['X6']:g} from the middle of the six holes, each ±0.15.",),
                **ALU)
    _face_holes(part, t)
    part.clearance((0, 0, t), "-z", "M8", t, note="center bolt passes", tag="center")
    for name, length in ARM.items():
        part.hole((length, 0, t), "-z", LEVER_HOLE, t, through=True, note=f"rod end, {length:g} mm lever",
                  tag=f"lever {name}")
    return part


@made("plate")
def disc(s: Stock = METRIC) -> Part:
    """Known inertia, and later the brake's standing half and its heat sink."""
    t = s.plate
    part = Part("TR-R-122", "Disc", cq.Workplane("XY").circle(DISC_D / 2).extrude(t), material="S235 steel",
                process="cut", stock="6 mm plate, or 1/4 in, any mild steel",
                finish="as cut, all edges deburred, thinly oiled",
                notes=("Outside diameter ±0.3. Flat within 1 mm.",))
    _face_holes(part, t)
    part.hole((0, 0, t), "-z", LEVER_HOLE, t, through=True, note="center bolt", tag="center")
    part.hole((BRAKE, 0, t), "-z", LEVER_HOLE, t, through=True, note="rod end, for the brake", tag="brake")
    return part


@made("board")
def board(s: Stock = METRIC) -> Part:
    """Everything stands on it. x and y as on the rig, z = 0 is its top."""
    t = s.board
    part = Part("TR-R-141", "Base board", cq.Workplane("XY").rect(BOARD, BOARD).extrude(-t), material="plywood",
                process="hand", stock="18 mm plywood, or 3/4 in, whose real thickness is 23/32 in",
                finish="edges sanded", notes=("The front is the lower edge of the top view.",
                                              "17 to 18.5 mm thick: in a thicker one the rail screws hold too little.",
                                              "±1 mm is good enough for the holes."))
    for y in RAIL_Y:
        for x in RAIL_SCREW_X:
            part.hole((x, y, 0), "-z", 10.0, t, through=True, note="rail", tag="rail")
    for side in (-1, 1):
        part.hole((side * GUARD_X, GUARD_Y + 20 + fr.BRACKET_HOLE, 0), "-z", 10.0, t, through=True, note="guard post",
                  tag="guard")
    return part


@made("board")
def batten(s: Stock = METRIC) -> Part:
    """Under the left and the right edge of the board: room for the screw heads, and a firm place for a clamp."""
    return Part("TR-R-142", "Batten", cq.Workplane("XY").rect(BATTEN, BOARD).extrude(-s.board), material="softwood",
                process="hand", quantity=2, finish="edges sanded",
                stock="straight wood 60 to 70 mm wide and 18 to 20 mm thick, for example 1 × 3 lumber")


# --- putting it together ----------------------------------------------------------------------------------------------

def fasten(a: Assembly, holder: str, tag: str, screw: Screw, *, washers: tuple[str, ...] = (), step: int = 0) -> None:
    """A screw, with washers under its head, into each hole of `holder` that carries this tag."""
    item = a[holder]
    found = [f for f in item.features() if f.tag == tag]
    if not found:
        raise KeyError(f"{holder} has no hole tagged {tag!r}")
    for n, f in enumerate(found):
        seat, out = f.at, tuple(-c for c in f.into)
        for k, size in enumerate(washers):
            a.add(f"{holder}/{tag}/{n}/washer{k}", washer(size), pointing(seat, f.into), group=item.group, step=step)
            seat = step_by(seat, out, WASHER[size][1])
        a.add(f"{holder}/{tag}/{n}/screw", screw, pointing(seat, f.into), group=item.group, step=step)


class Pile:
    """Washers, nuts and the like, one after the other along a screw.

    It starts at `at` and grows along `along`. Every thing is drawn standing on its own z = 0."""

    def __init__(self, a: Assembly, name: str, at: Vec, along: Vec, **how) -> None:
        self.a, self.name, self.at, self.along, self.how, self.count = a, name, at, along, how, 0

    def skip(self, distance: float) -> Pile:
        self.at = step_by(self.at, self.along, distance)
        return self

    def put(self, thing: Bought, height: float, name: str = "") -> Pile:
        self.count += 1
        place = pointing(self.at, tuple(-c for c in self.along))
        self.a.add(f"{self.name}/{name or self.count}", thing, place, **self.how)
        return self.skip(height)

    def washers(self, count: int = 1) -> Pile:
        for _ in range(count):
            self.put(washer("M8"), W8)
        return self

    def large(self, name: str = "") -> Pile:
        return self.put(b.large_washer(), b.LARGE_WASHER["M8"][2], name)

    def nut(self, name: str = "nut") -> Pile:
        return self.put(nut("M8"), NUT["M8"][1], name)


def add_bracket(a: Assembly, name: str, corner: Vec, one: Vec, two: Vec, *, slots: tuple[Vec | None, Vec | None],
                **how) -> None:
    """A corner bracket with a screw and a slot nut in each leg. `one` and `two` point along the legs.

    slots: which way the slot behind each leg runs. None: the leg does not lie on a profile."""
    a.add(name, fr.bracket(), plane(corner, one, two), **how)
    for n, (along, out) in enumerate(((one, two), (two, one))):
        if slots[n] is None:
            continue
        base = step_by(corner, along, fr.BRACKET_HOLE)
        a.add(f"{name}/nut{n}", fr.slot_nut("M8"), plane(base, slots[n], out), **how)
        a.add(f"{name}/screw{n}", Screw("M8", 16, grade="8.8"),
              pointing(step_by(base, out, fr.BRACKET_THICKNESS), tuple(-c for c in out)), **how)


X, UP, DOWN, BACK, FRONT = (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)


def add_frame(a: Assembly, s: Stock) -> None:
    """Board, rails, posts and insulators."""
    under, how = -40.0 - s.board, {"group": "frame", "step": STEP["board"]}
    a.add("board", board(s), cq.Location(cq.Vector(0, 0, -40)), **how)
    for side, name in ((-1, "left"), (1, "right")):
        a.add(f"batten {name}", batten(s), cq.Location(cq.Vector(side * (BOARD - BATTEN) / 2, 0, under)), **how)
    for name, y in zip(("front rail", "back rail"), RAIL_Y):
        a.add(name, fr.profile(40, 40, RAIL), plane((RAIL_X, y, -20), X, UP), **how)
        for n, x in enumerate(RAIL_SCREW_X):
            a.add(f"{name}/nut{n}", fr.slot_nut("M8"), plane((x, y, -40), X, DOWN), **how)
            head = Pile(a, f"{name}/screw{n}", (x, y, under), DOWN, **how).large("washer").at
            a.add(f"{name}/screw{n}", Screw("M8", 30, grade="8.8"), pointing(head, UP), **how)
    how["step"] = STEP["posts"]
    for side, name in ((-1, "left"), (1, "right")):
        a.add(f"post {name}", fr.profile(40, 40, POST), plane((side * POST_X, POST_Y, POST / 2), UP, BACK), **how)
        for way in (-1.0, 1.0):
            corner, where = (side * POST_X + way * 20, POST_Y, 0), "inside" if way == -side else "outside"
            add_bracket(a, f"post {name} bracket {where}", corner, (way, 0.0, 0.0), UP, slots=(X, UP), **how)
    how["step"] = STEP["insulators"]
    for n, (x, y) in enumerate((sx * RIM, sy * RIM) for sx in (-1, 1) for sy in (-1, 1)):
        foot = drive_at(s) * plane((x, y, -b.INSULATOR_H), (0, 1, 0), (0, 0, 1))
        a.add(f"insulator {n}", b.insulator(), foot, **how)
        a.add(f"insulator {n}/nut", fr.slot_nut("M8"), foot, **how)
        a.add(f"insulator {n}/stud", fr.SetScrew("M8", STUD_L), foot * cq.Location(cq.Vector(0, 0, STUD_OUT)), **how)


def add_drive(a: Assembly, name: str, s: Stock) -> None:
    """The drive on its plate, and what turns with its output in every test."""
    drive, z, here = mounted(name), levels(s), drive_at(s)
    fixed = {"group": "drive", "step": STEP["drive"]}
    a.add("drive", drive, here * turned(TWIST[name]), **fixed)
    a.add("plate", drive_plate(name, s), here, **fixed)
    fasten(a, "plate", "housing", Screw(*HOUSING_SCREW[name]), washers=("M3",), step=STEP["drive"])
    fixed["step"] = STEP["on the posts"]
    fasten(a, "plate", "sensor", Screw(*HUB_SCREW["X6"]), washers=("M4",), step=fixed["step"])
    (Pile(a, "plate/sensor/0", _place(here, (*SENSOR, 0.0)), BACK, **fixed)
     .skip(1.0)                         # the lug of the thermistor
     .put(washer("M4"), WASHER["M4"][1], "washer back").put(nut("M4"), NUT["M4"][1], "nut"))
    turns = {"group": "turns", "step": STEP["adapter"]}
    for n in (0, 1):
        a.add(f"spacer {n}", spacer(name, s), here * turned(0, z.hub + n * s.spacer), **turns)
    a.add("face plate", face_plate(s), here * turned(0, z.face), **turns)
    # The flats of the bolt's head stand like those of the spacers' hole.
    a.add("center bolt", b.hex_bolt(BOLT_L), here * turned(0, z.face), **turns)
    a.add("center bolt/nut", fr.thin_nut("M8"), here * turned(0, z.front), **turns)
    fasten(a, "face plate", f"output {name}", Screw(*HUB_SCREW[name]), step=STEP["adapter"])
    if drive.hub_pins:
        for n, f in enumerate(f for f in a["face plate"].features() if f.tag == f"pin {name}"):
            middle = step_by(f.at, f.into, z.front - 10.0)          # they stand on the bottom of the hub's holes
            a.add(f"face plate/pin{n}", pin(3, 20), pointing(middle, f.into), **turns)
    fasten(a, "plate", "corner", Screw("M8", 16, grade="8.8"), washers=("M8",), step=STEP["on the posts"])


def add_guard(a: Assembly, s: Stock) -> None:
    """The clear sheet stands on the board, in the slots of two posts. Nothing holds it: it lifts out by hand."""
    how = {"group": "guard", "step": STEP["guard"]}
    for side, name in ((-1, "left"), (1, "right")):
        x, back = side * GUARD_X, GUARD_Y + 20
        a.add(f"guard post {name}", fr.profile(40, 40, GUARD_POST), plane((x, GUARD_Y, GUARD_POST / 2 - 40), UP, BACK),
              **how)
        foot, hole = f"guard post {name} bracket", (x, back + fr.BRACKET_HOLE)
        add_bracket(a, foot, (x, back, -40), BACK, UP, slots=(None, UP), **how)
        a.add(f"{foot}/tee nut", b.tee_nut(), cq.Location(cq.Vector(*hole, -40 - s.board)), group="frame",
              step=STEP["board"])       # it must go in while the board is still bare
        head = Pile(a, f"{foot}/down", (*hole, -40 + fr.BRACKET_THICKNESS), UP, **how).washers().at
        a.add(f"{foot}/down", Screw("M8", 30, grade="8.8"), pointing(head, DOWN), **how)
    a.add("guard sheet", b.guard_sheet(*s.guard), cq.Location(cq.Vector(0, GUARD_Y, -40)), **how)


def add_places(a: Assembly) -> None:
    """The earth screw at the back of the back rail, the same again on top of the front rail, which touches no other metal,
    and as a reference what chapter 5 brings: stop button, ring lugs."""
    how = {"group": "frame", "step": STEP["stop button"]}
    shown = {"group": "reference", "step": STEP["stop button"]}
    tail = cq.Workplane("XY").box(8, 24, 1.5, centered=(True, False, False))
    lug = cq.Workplane("XY").circle(7.5).extrude(1.5).union(tail).cut(cq.Workplane("XY").circle(4.2).extrude(1.5))
    for name, at, out, back, side in (("earth screw", (EARTH_X, RAIL_Y[1] + 20, -20.0), BACK, FRONT, UP),
                                      ("front rail screw", (EARTH_X, RAIL_Y[0], 0.0), UP, DOWN, BACK)):
        a.add(f"{name}/nut", fr.slot_nut("M8"), plane(at, X, out), **how)
        pile = Pile(a, name, at, out, **how).put(b.toothed_washer(), 0.8, "tooth in")
        a.add(f"{name}/lug", Bought("reference: ring lug", "", lug), plane(pile.at, side, out), **shown)
        pile.skip(1.5).put(b.toothed_washer(), 0.8, "tooth out").washers()
        a.add(name, Screw("M8", 16, grade="8.8"), pointing(pile.at, back), **how)
    # sizes of the box from search results, not verified
    box = cq.Workplane("XY").box(68, 68, 53, centered=(True, True, False)).edges("|Z").fillet(6)
    a.add("stop button box", Bought("reference: stop button box", "", box), cq.Location(cq.Vector(*STOP, -40)), **shown)
    button = cq.Workplane("XY").circle(12).extrude(24.5)
    button = button.union(cq.Workplane("XY").workplane(offset=24.5).circle(20).extrude(14))
    a.add("stop button", Bought("reference: stop button", "", button), cq.Location(cq.Vector(*STOP, 13)), **shown)
    side, back = BOARD / 2 - TAPE / 2, BOARD / 2 - GUARD_Y
    for name, wide, deep, x, y in (("left", TAPE, back, -side, (GUARD_Y + BOARD / 2) / 2),
                                   ("right", TAPE, back, side, (GUARD_Y + BOARD / 2) / 2),
                                   ("back", BOARD - 2 * TAPE, TAPE, 0.0, side)):
        strip = cq.Workplane("XY").box(wide, deep, 0.2, centered=(True, True, False))
        a.add(f"tape {name}", Bought(f"reference: tape {name}", "", strip), cq.Location(cq.Vector(x, y, -40)), **shown)


# --- the tests --------------------------------------------------------------------------------------------------------

def add_ring(a: Assembly, s: Stock, step: int) -> None:
    a.add("ring", ring(s), drive_at(s) * turned(0, levels(s).front), group="turns", step=step)


def add_disc(a: Assembly, s: Stock) -> None:
    """Setup B: the disc turns with the output."""
    add_ring(a, s, STEP["disc"])
    a.add("disc", disc(s), drive_at(s) * turned(0, levels(s).seat), group="turns", step=STEP["disc"])
    fasten(a, "disc", "face", Screw("M6", 20, grade="8.8"), step=STEP["disc"])


def add_arm(a: Assembly, name: str, s: Stock) -> None:
    """Setup A: the arm, tied to the front rail through the load cell."""
    add_ring(a, s, STEP["arm"])
    a.add("arm", arm(s), drive_at(s) * turned(0, levels(s).seat), group="held", step=STEP["arm"])
    fasten(a, "arm", "face", Screw("M6", 20, grade="8.8"), step=STEP["arm"])
    add_load_line(a, ARM[name], s, STEP["arm"])


def add_brake(a: Assembly, s: Stock, pressed: float = SPRING_PRESSED) -> None:
    """Setup C: a spring presses the standing disc on a cork ring that turns with the face plate."""
    z, how = levels(s), {"group": "held", "step": STEP["brake"]}
    a.add("cork ring", b.friction_ring(FACE_D, RING_BORE, s.plate), drive_at(s) * turned(0, z.front), group="turns",
          step=STEP["brake"])
    a.add("disc", disc(s), drive_at(s) * turned(0, z.seat), **how)
    pile = Pile(a, "brake", (0.0, HOUSING_Y - z.top, axis(s)), FRONT, **how).large("washer that stands still")
    pile.put(b.thrust_bearing(), b.THRUST[2], "thrust bearing")
    pile.how = {"group": "turns", "step": STEP["brake"]}
    pile.large("washer that turns").put(b.spring(pressed), pressed, "spring").large("washer under the nut").nut()
    add_load_line(a, BRAKE, s, STEP["brake"])


def line_ends(s: Stock) -> tuple[float, float]:
    """y of the upper and of the lower ball. The upper one hangs behind the arm, or behind the disc."""
    top = HOUSING_Y - (levels(s).seat - TOP_WASHERS * W8 - BALL / 2)
    return top, RAIL_Y[0] - fr.BRACKET_HOLE - LOW_WASHERS * W8 - BALL / 2


def add_load_line(a: Assembly, lever: float, s: Stock, step: int) -> None:
    """Rod end, load cell, rod end: from the arm, or the disc, down to a bracket on the front rail."""
    how = {"group": "load line", "step": step}
    (y_top, y_low), high = line_ends(s), axis(s)
    top, low = cq.Vector(lever, y_top, high), cq.Vector(lever, y_low, fr.BRACKET_HOLE)
    along, middle = (top - low).normalized(), (top + low) * 0.5
    lean = math.degrees(math.atan2(y_top - y_low, balls(s)))
    a.add("rod end top", b.rod_end(lean), plane(top.toTuple(), X, along.toTuple()), **how)
    # The lower one stands on its head, so its bore leans the same way.
    a.add("rod end low", b.rod_end(lean), plane(low.toTuple(), X, (along * -1).toTuple()), **how)
    a.add("load cell", fr.load_cell(s.cell), plane(middle.toTuple(), X, along.toTuple()), **how)
    for name, sign in (("top", 1.0), ("low", -1.0)):
        a.add(f"lock nut {name}", fr.thin_nut("M8"),
              plane((middle + along * (sign * s.cell / 2)).toTuple(), X, (along * sign).toTuple()), **how)
    # Upper screw: from the front through arm or disc, washers and ball. Its nut is behind.
    face = HOUSING_Y - levels(s).top
    head = Pile(a, "upper screw", (lever, face, high), FRONT, **how).washers().at
    a.add("upper screw", Screw("M8", 40, grade="8.8"), pointing(head, BACK), **how)
    behind = Pile(a, "upper screw/behind", (lever, face + s.plate, high), BACK, **how)
    behind.washers(TOP_WASHERS).skip(BALL).washers().nut()
    # Lower screw: from behind through the bracket on the front rail. Its nut is in front.
    foot, z = RAIL_Y[0] - fr.BRACKET_HOLE, fr.BRACKET_HOLE
    add_bracket(a, "anchor", (lever, foot, 0.0), BACK, UP, slots=(X, None), **how)
    head = Pile(a, "lower screw/behind", (lever, foot + fr.BRACKET_THICKNESS, z), BACK, **how).washers().at
    a.add("lower screw", Screw("M8", 40, grade="8.8"), pointing(head, FRONT), **how)
    Pile(a, "lower screw", (lever, foot, z), FRONT, **how).washers(LOW_WASHERS).skip(BALL).washers().nut()


SETUPS = {
    "free": "The output turns freely, with nothing on the face plate",
    "A": "Locked arm: the output presses on the load cell through the lever arm",
    "B": "Disc: the output turns freely and speeds up a known inertia",
    "C": "Brake: the output turns slowly against a cork ring, and the load cell feels the torque",
}


@lru_cache
def _standing(drive: str, s: Stock) -> tuple[Item, ...]:
    """What stays in place in every test. Built once and shared by all setups, so nobody may change these items."""
    a = Assembly("standing")
    add_frame(a, s)
    add_drive(a, drive, s)
    add_guard(a, s)
    add_places(a)
    return tuple(a.items)


def setup(letter: str = "free", drive: str = "X4", s: Stock = METRIC) -> Assembly:
    a = Assembly(f"setup {letter}, {drive}")
    a.items = list(_standing(drive, s))
    if letter == "A":
        add_arm(a, drive, s)
    elif letter == "B":
        add_disc(a, s)
    elif letter == "C":
        add_brake(a, s)
    elif letter != "free":
        raise ValueError(f"there is no setup {letter!r}: use one of {', '.join(SETUPS)}")
    return a


# --- what to make and to buy ------------------------------------------------------------------------------------------

# Things that no model shows: quantity, what for, and the step of the guide that needs them.
EXTRA_BOUGHT = {
    "PLYWOOD-18-610x610": (1, "board", 1),
    "LUMBER-19x64x1300": (1, "battens", 1),
    "WOODSCREW-4x30": (8, "battens", 1),
    "PAINT-MATTE-BLACK": (1, "both drive plates", 0),
    "CLAMP-F-150": (2, "board to table", 8),
    "WOODSCREW-4x16": (4, "box of the stop button", 8),
    "TAPE-WARNING-50": (1, "keep-out zone", 8),
    "THREADLOCK-MEDIUM": (1, "screws in the drives' outputs", 5),
    "TAPE-POLYIMIDE-12": (1, "thermistor on the drive", 6),
    "TAPE-DOUBLE-SIDED": (1, "cork ring", 11),
}
TEXT = {
    "LOADCELL-S-50KG": f"S-beam load cell, 50 kg, tension and compression, M8 × 1.25 threads, {b.CELLS[0]:g} to "
                       f"{b.CELLS[1]:g} mm high, at most {b.CELL_MOST[0]:g} mm wide and {b.CELL_MOST[1]:g} mm thick, "
                       "2 mV/V, error 0.1 % of full scale or better, safe overload 150 %",
    "RMD-X4-P36-36-E-L": "Drive MyActuator RMD-X4-P36-36-E-L",
    "RMD-X6-P20-60-E": "Drive MyActuator RMD-X6-P20-60-E",
    "PLYWOOD-18-610x610": "Plywood 18 mm (3/4 in), 610 × 610 mm (2 × 2 ft), birch or another flat kind",
    "LUMBER-19x64x1300": "Straight board, about 19 × 64 mm (1 × 3 lumber), 1.3 m or longer",
    "WOODSCREW-4x30": "Countersunk wood screw 4 × 30 mm (No. 8 × 1-1/4 in)",
    "WOODSCREW-4x16": "Round-head wood screw 4 × 16 mm (No. 8 × 5/8 in)",
    "PAINT-MATTE-BLACK": "Spray paint for metal, matte black, heat-proof to 100 °C or more, 1 can",
    "CLAMP-F-150": "F-clamp that opens 150 mm (6 in) and reaches 60 mm (2-1/2 in)",
    "TAPE-WARNING-50": "Floor marking tape, yellow and black, 50 mm wide",
    "THREADLOCK-MEDIUM": "Threadlocker, medium strength (undone with hand tools), smallest bottle",
    "TAPE-POLYIMIDE-12": "Polyimide tape, 12 mm wide or more, heat-proof",
    "TAPE-DOUBLE-SIDED": "Double-sided tape, thin (0.1 to 0.2 mm), 12 mm wide or more",
}
# What the project uses again after the motor tests. Rod ends and lock nuts go with the load cell to the leg's stand.
AGAIN = {"RMD-X4-P36-36-E-L": "leg", "RMD-X6-P20-60-E": "robot", "LOADCELL-S-50KG": "leg", "ROD-END-M8-MALE": "leg",
         "ISO4035-M8-04": "leg", "THREADLOCK-MEDIUM": "leg"}
BRAKE_ONLY = "setup C (extra)"


def describe(thing: Bought | Screw | Drive) -> tuple[str, str]:
    """ID and plain text of a bought part."""
    if isinstance(thing, Drive):
        return thing.sku, TEXT[thing.sku]
    if isinstance(thing, Bought):
        return thing.id, TEXT.get(thing.id, thing.text)
    kind = "Set screw" if isinstance(thing, fr.SetScrew) else "Socket head screw"
    grade = f"flat point, {thing.grade}" if isinstance(thing, fr.SetScrew) else f"class {thing.grade}"
    return thing.id, f"{kind} {thing.size} × {thing.length:g}, {grade}"


PLACE = {"board": "board and rails", "posts": "posts", "insulators": "insulators", "drive": "drive on its plate",
         "adapter": "spacers and face plate", "on the posts": "plate and thermistor", "guard": "guard",
         "stop button": "earth screws", "disc": "disc", "arm": "arm and load line", "brake": BRAKE_ONLY}


def bill() -> dict:
    """What cad/rig/bill.json holds: parts to make by number, bought parts by ID with quantity, text and place.

    The setups are built one after the other from the same parts. So the most that any one of them needs is enough."""
    place = {step: PLACE[name] for name, step in STEP.items()}
    made: Counter[str] = Counter()
    count: Counter[str] = Counter()
    text: dict[str, str] = {}
    where: dict[str, dict[str, int]] = {}
    for drive in DRIVES:
        for letter in SETUPS:
            a = setup(letter, drive)
            made |= Counter(a.made())   # the larger number of each
            here: dict[str, Counter[str]] = {}
            for item in a.items:
                if isinstance(item.thing, Part) or getattr(item.thing, "id", "").startswith("reference"):
                    continue
                key, text[key] = describe(item.thing)
                here.setdefault(key, Counter())[place[item.step]] += 1
            count |= Counter({key: sum(places.values()) for key, places in here.items()})
            for key, places in here.items():
                for name, n in places.items():
                    where.setdefault(key, {})[name] = max(n, where.get(key, {}).get(name, 0))
    for key, (n, name, _) in EXTRA_BOUGHT.items():
        count[key], text[key], where[key] = n, TEXT[key], {name: n}
    washers = "ISO7089-M3-200HV"        # a drive stays on its plate when the other one takes its place, and keeps them
    count[washers] = where[washers][PLACE["drive"]] = sum(len(d.housing_screws.angles) for d in DRIVES.values())
    bought = {}
    for key in sorted(count):
        places = where[key]
        entry = {"quantity": count[key], "text": text[key],
                 "where": ", ".join(f"{name} {n}" for name, n in places.items())}
        if set(places) == {BRAKE_ONLY} or key == "TAPE-DOUBLE-SIDED":
            entry["only_for"] = BRAKE_ONLY
        if key in AGAIN:
            entry["again"] = AGAIN[key]
        bought[key] = entry
    return {"made": dict(sorted(made.items())), "bought": bought}


def by_step() -> dict[int, dict[str, tuple[int, str]]]:
    """What each step of the guide needs, for the X4: {step: {number or ID: (quantity, text)}}. Made parts first."""
    out: dict[int, dict[str, tuple[int, str]]] = {}
    for letter, steps in (("free", set(range(1, 9))), ("B", {9}), ("A", {10}), ("C", {11})):
        items = [i for i in setup(letter).items if i.step in steps
                 and not getattr(i.thing, "id", "").startswith("reference")]
        for item in sorted(items, key=lambda i: not isinstance(i.thing, Part)):
            key, text = (item.thing.number, item.thing.name) if isinstance(item.thing, Part) else describe(item.thing)
            found = out.setdefault(item.step, {})
            found[key] = (found.get(key, (0, ""))[0] + 1, text)
    out[0] = {part.number: (1, part.name) for part in (drive_plate("X4"), drive_plate("X6"))}   # the day before: paint
    for key, (n, _, step) in EXTRA_BOUGHT.items():
        out[step][key] = (n, TEXT[key])
    return dict(sorted(out.items()))


def made_parts() -> list[Part]:
    return [drive_plate("X4"), drive_plate("X6"), spacer("X4"), spacer("X6"), face_plate(), ring(), arm(), disc(),
            board(), batten()]


FLAT = frozenset(p.number for p in made_parts() if p.process == "cut")
