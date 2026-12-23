"""The motor test bench: every made part, and how each test setup goes together.

Frame of the bench: x to the right, y away from the operator, z up. The top of the two rails is z = 0, the drives turn
about the line x = 0, z = AXIS_H. The drive under test sits on the back rail and its output faces the operator. The
front rail carries the second drive, the load, facing the first one.

Every station has its own frame, the drive's frame of cad/common/drives.py: origin on the axis at the housing's mounting
face, +z out of the output. A part that is made for a drive is modelled in that frame, so it cannot be mirrored against
the drive.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import replace
from functools import lru_cache

import cadquery as cq

from cad.common import frame as fr
from cad.common.assembly import Assembly, pointing
from cad.common.drives import DRIVES, Drive, _place, _turn
from cad.common.fasteners import WASHER, Bought, Screw, nut, pin, washer
from cad.common.marking import engrave
from cad.common.part import CLEARANCE, Feature, Part, Vec

# --- main dimensions (mm) ---------------------------------------------------------------------------------------------
AXIS_H = 120.0                          # drive axis above the rails
RAIL, SIDE, POST = (80, 40, 480), (40, 40, 600), (40, 40, 200)
SIDE_Y = (-450.0, 150.0)                # front and back end of the side members
GAP = 58.0                              # between the two rails
POST_X = 65.0
PLATE_W, PLATE_T, RIM, GUSSET_X, GUSSET_Y = 160.0, 6.0, 65.0, 20.0, 25.0
HOUSING_Y = 40.0 - fr.INSULATOR_HEIGHT  # the mounting face of the drive under test
SINK_D, SINK = 8.0, 2.0                 # the housing screws and their washers sit in these counterbores
# The dowels stand proud of the plate's front by this much. Pushed in level, they would meet the bottom of the X4's
# holes, which are 4 mm deep, and hold the drive off its plate.
DOWEL_L, DOWEL_PROUD = 10.0, 1.0
SENSOR = (0.0, -52.0)                   # M3 thread for a ring-lug thermistor
# set screw between slot nut and insulator: length, and how much sticks out of the profile
STUD_L, STUD_OUT = 16.0, 7.0
TWIST = {"X4": 20.0, "X6": -42.0}       # turns the drives so that their plugs point straight up and down

SPIGOT_D, SPIGOT_H = 16.0, 8.0          # centres arm, disc and ring on the flange
FACE_CIRCLE, FACE_D, NECK_H = 64.0, 80.0, 6.0
NECK_D = {"X4": 34.0, "X6": 52.0}
HUB_SCREW = {"X4": ("M3", 10.0, 5.0), "X6": ("M4", 10.0, 5.5)}          # size, length, material under the head
HOUSING_SCREW = {"X4": ("M3", 10.0), "X6": ("M3", 12.0)}
BALL = fr.ROD_END["M8"]["ball_width"]
W8 = WASHER["M8"][1]
FLANGE_L = HOUSING_Y - 3.0 + 2 * W8 + BALL      # puts the arm's upper ball in one line with the lower one on the rail
FACE_Z = 3.0 + FLANGE_L                 # front face of the flange, in the station's frame

ARM = {"X4": 110.0, "X6": 180.0}        # lever lengths
ARM_T = 12.0
DISC_D, DISC_T = 300.0, 10.0
# coupling: ring; rubber disc, its flats, which leave room for a ruler across both flanges; length of the six pins
RING_T, PAD_D, PAD_FLATS, PAD_T, PIN_L = 10.0, 86.0, 78.0, 10.0, 16.0

PC = 4.0                                # polycarbonate sheet
HOOD_X, HOOD_Y, HOOD_Z = 240.0, (-182.0, 124.0), 325.0  # inside faces
HOOD_MID = sum(HOOD_Y) / 2
CORNER, CORNER_T, CORNER_HOLE, NUT_POCKET = 32.0, 7.0, 18.0, 3.0
STOP_Y, SWITCH_Y, EARTH_Y = -270.0, -100.0, 90.0
# foot: from the wall's middle, height and half distance of its screws, base
FOOT_X, FOOT_HOLE_Z, FOOT_TAB, FOOT_T = 85.0, 30.0, 24.0, 9.0
HOOD_STUD = 30.0                        # set screw that stands on the floor of the slot and guides the foot
# guard switch: its lower end above the rails; its slit from its back face, estimated: half its thickness
SWITCH_Z, SWITCH_SLIT = 10.0, 15.0
# its key: height of the two screws, thickness; the arm that carries it
KEY_Z, KEY_T, KEY_WALL, KEY_HOLES = 132.0, 2.0, 4.0, 14.0
# from the hood's side wall to the key, less two washers
KEY_ARM = SIDE[0] + PC + SWITCH_SLIT - KEY_T / 2 - PC - 2 * WASHER["M4"][1]


# The step of docs/guide/04-build-the-bench.md that adds a thing. Its pictures colour what is new by this number.
STEP = {"frame": 1, "back posts": 2, "insulators": 3, "drive": 4, "flange": 5, "on the posts": 6, "hood": 7,
        "stop button": 8, "disc": 9, "arm": 10, "front station": 11, "load drive": 12}


# --- places -----------------------------------------------------------------------------------------------------------

def plane(origin: Vec, x: Vec, normal: Vec) -> cq.Location:
    return cq.Plane(origin=origin, xDir=x, normal=normal).location


BACK = plane((0, HOUSING_Y, AXIS_H), (1, 0, 0), (0, -1, 0))
FRONT = plane((0, -GAP - HOUSING_Y, AXIS_H), (-1, 0, 0), (0, 1, 0))
STATIONS = {"back": BACK, "front": FRONT}


def turned(angle: float, z: float = 0.0) -> cq.Location:
    return cq.Location(cq.Vector(0, 0, z), cq.Vector(0, 0, 1), angle)


@lru_cache
def mounted(name: str) -> Drive:
    """The drive with its output turned so that the flange stands square to the bench, however its housing is turned."""
    drive, back = DRIVES[name], -TWIST[name]
    def turn(ring):
        return ring and replace(ring, angles=tuple(a + back for a in ring.angles))
    return replace(drive, hub_screws=turn(drive.hub_screws), hub_pins=turn(drive.hub_pins))


def step_by(at: Vec, direction: Vec, distance: float) -> Vec:
    return tuple(a + distance * d for a, d in zip(at, direction))


# --- made parts: metal and nylon --------------------------------------------------------------------------------------

@lru_cache
def drive_plate(name: str, nylon: bool = False) -> Part:
    """Carries the drive's housing like the leg's yoke does: 6 mm thick. z = 0 touches the housing."""
    drive = DRIVES[name]
    solid = cq.Workplane("XY").rect(PLATE_W, PLATE_W).extrude(PLATE_T).edges("|Z").fillet(8)
    number = {("X4", False): 101, ("X6", False): 102, ("X4", True): 103, ("X6", True): 104}[name, nylon]
    part = Part(
        f"TR-B-{number}", f"Drive plate {name}{', nylon' if nylon else ''}", solid,
        material="PA12 nylon (MJF)" if nylon else "6061-T6 aluminium", process="print" if nylon else "mill",
        quantity=2 if number == 101 else 1, stock="" if nylon else "6 mm plate",
        finish="as printed, bead blasted" if nylon else "as machined, not anodized, all edges broken 0.2 to 0.5 mm",
        notes=("Drill the small pin holes to size by hand after printing.",) if nylon and name == "X4" else
        ("The face without counterbores carries the drive: flat within 0.1 mm.",))
    twist, down = turned(TWIST[name]), (0.0, 0.0, -1.0)
    part.hole((0, 0, PLATE_T), "-z", drive.hub_d + 1.5, PLATE_T, through=True, note=f"{name} hub passes", tag="hub")
    for x, y in drive.housing_screws.points():
        part.add(Feature("hole", _place(twist, (x, y, PLATE_T)), down, CLEARANCE["M3"], PLATE_T, True,
                         counterbore=(SINK_D, SINK), note="housing screw and washer", tag="housing"))
    for x, y in drive.housing_pins.points():
        if drive.housing_pins.post:
            part.hole(_place(twist, (x, y, 0)), "+z", drive.housing_pins.d + (0.3 if nylon else 0.0),
                      drive.housing_pins.depth + 0.8, fit="" if nylon else "H8", note="drive's own pin", tag="pin")
        else:
            part.hole(_place(twist, (x, y, PLATE_T)), "-z", drive.housing_pins.d, PLATE_T, through=True,
                      fit="" if nylon else "H7", note="dowel", tag="pin")
    corners = [(sx * RIM, sy * RIM) for sx in (-1, 1) for sy in (-1, 1)]
    gusset = [(sx * GUSSET_X, sy * RIM) for sx in (-1, 1) for sy in (-1, 1)]
    gusset += [(sx * RIM, sy * GUSSET_Y) for sx in (-1, 1) for sy in (-1, 1)]
    for places, note, tag in ((corners, "insulator", "corner"), (gusset, "spare, for other frames", "gusset")):
        for x, y in places:
            part.clearance((x, y, PLATE_T), "-z", "M6", PLATE_T, note=note, tag=tag)
    part.tap((*SENSOR, PLATE_T), "-z", "M3", PLATE_T, through=True, note="thermistor", tag="sensor")
    if nylon:
        engrave(part, f"B-{number}", (-13.2, 62, PLATE_T), size=6)     # between two rim holes
    return part


@lru_cache
def flange(name: str) -> Part:
    """Sits on the drive's output for good. z = 0 touches the hub; the front face carries arm, disc or coupling."""
    drive, (size, length, under) = DRIVES[name], HUB_SCREW[name]
    solid = cq.Workplane("XY").circle(NECK_D[name] / 2).extrude(NECK_H)
    solid = solid.union(cq.Workplane("XY").workplane(offset=NECK_H).circle(FACE_D / 2).extrude(FLANGE_L - NECK_H)
                        .faces(">Z or <Z").edges().chamfer(0.5))
    spigot = cq.Workplane("XY").workplane(offset=FLANGE_L).circle(SPIGOT_D / 2).extrude(SPIGOT_H)
    solid = solid.union(spigot.faces(">Z").edges().chamfer(0.8))
    part = Part(f"TR-B-{ {'X4': 111, 'X6': 112}[name]}", f"Output flange {name}", solid, material="7075-T6 aluminium",
                process="turn", quantity={"X4": 2, "X6": 1}[name], stock="80 mm round bar",
                notes=(f"Turned, then drilled and tapped from both ends. Spigot Ø{SPIGOT_D:g} h7.",
                       "Spigot, front face and rear face turned in one setting: runout 0.03 mm."))
    for x, y in drive.hub_screws.points():
        part.clearance((x, y, FLANGE_L), "-z", size, FLANGE_L, head="socket", head_depth=FLANGE_L - under,
                       note=f"{name} output", tag="output")
    if drive.hub_pins:
        for x, y in drive.hub_pins.points():
            part.hole((x, y, 0), "+z", drive.hub_pins.d, 7.5, fit="H7", note="dowel", tag="output_pin")
    for n in range(6):
        part.tap((*polar(FACE_CIRCLE / 2, 60 * n), FLANGE_L), "-z", "M6", 14.0, tag="face")
    for n in range(3):
        part.tap((*polar(FACE_CIRCLE / 2, 30 + 120 * n), FLANGE_L), "-z", "M3", 8.0, note="shear screw", tag="shear")
    return part


def polar(r: float, degrees: float) -> tuple[float, float]:
    return r * math.cos(math.radians(degrees)), r * math.sin(math.radians(degrees))


def _face_holes(part: Part, thickness: float, d: float, bore: float, fit: str, *, note: str = "") -> None:
    """The holes that fit the flange: centre bore and six screws."""
    part.hole((0, 0, thickness), "-z", bore, thickness, through=True, fit=fit, note=note or "on the spigot", tag="bore")
    for n in range(6):
        part.hole((*polar(FACE_CIRCLE / 2, 60 * n), thickness), "-z", d, thickness, through=True, note="M6 screw",
                  tag="face")


@lru_cache
def arm() -> Part:
    """Lever arm. Lies along +x, z = 0 touches the flange."""
    far, r0, r1 = ARM["X6"], FACE_D / 2, 15.0
    lean = math.asin((r0 - r1) / far)
    c, s = math.cos(lean), math.sin(lean)
    edge = [(r0 * s, r0 * c), (far + r1 * s, r1 * c), (far + r1 * s, -r1 * c), (r0 * s, -r0 * c)]
    solid = (cq.Workplane("XY").circle(r0).extrude(ARM_T)
             .union(cq.Workplane("XY").center(far, 0).circle(r1).extrude(ARM_T))
             .union(cq.Workplane("XY").polyline(edge).close().extrude(ARM_T)))
    part = Part("TR-B-121", "Lever arm", solid, material="6061-T6 aluminium", process="mill", stock="12 mm plate",
                notes=(f"Lever lengths {ARM['X4']:g} and {ARM['X6']:g}, each ±0.05 from the centre bore.",))
    _face_holes(part, ARM_T, CLEARANCE["M6"], SPIGOT_D, "H7")
    for name, length in ARM.items():
        part.hole((length, 0, ARM_T), "-z", 8.0, ARM_T, through=True, fit="H7", note=f"rod end, {length:g} mm lever",
                  tag=f"lever {name}")
    return part


@lru_cache
def disc() -> Part:
    """Known inertia. Laser cut: it needs no machining because its loose fit does not matter."""
    solid = cq.Workplane("XY").circle(DISC_D / 2).extrude(DISC_T)
    part = Part("TR-B-122", "Inertia disc", solid, material="S235 steel", process="cut", stock="10 mm hot-rolled plate",
                finish="edges deburred, then zinc plated, oiled or painted thinly",
                notes=("Laser cut. Outside diameter 300 ±0.2, centre hole 16.3 +0.2/0.",))
    _face_holes(part, DISC_T, 7.0, SPIGOT_D + 0.3, "", note="loose on the spigot")
    return part


@lru_cache
def ring() -> Part:
    """Shear ring of the coupling. z = 0 touches the load drive's flange. Three nylon screws hold it till they break."""
    solid = cq.Workplane("XY").circle(FACE_D / 2).extrude(RING_T).faces("<Z or >Z").edges().chamfer(0.5)
    part = Part("TR-B-131", "Shear ring", solid, material="6061-T6 aluminium", process="turn", stock="80 mm round bar",
                notes=("The holes for the M3 shear screws keep sharp edges on the plain face: do not chamfer them.",))
    part.hole((0, 0, RING_T), "-z", SPIGOT_D, RING_T, through=True, fit="H8", note="turns on the spigot after a break",
              tag="bore")
    for n in range(3):
        part.tap((*polar(FACE_CIRCLE / 2, 120 * n), RING_T), "-z", "M6", RING_T, through=True, note="pin", tag="pin")
        part.clearance((*polar(FACE_CIRCLE / 2, 30 + 120 * n), RING_T), "-z", "M3", RING_T, head="socket",
                       head_depth=4.0, note="shear screw", tag="shear")
    return part


@lru_cache
def pad() -> Part:
    """Rubber disc of the coupling. Three pins of each side stand in its six holes."""
    six = cq.Workplane("XY").polygon(6, PAD_FLATS / math.cos(math.pi / 6)).extrude(PAD_T)
    solid = cq.Workplane("XY").circle(PAD_D / 2).extrude(PAD_T).intersect(six).faces("<Z or >Z").edges().chamfer(1.0)
    part = Part("TR-B-132", "Coupling disc", solid, material="TPU (MJF)", process="print", quantity=2,
                finish="as printed", notes=("Flexible TPU, Shore 85A to 95A. One is a spare.",))
    part.hole((0, 0, PAD_T), "-z", 26.0, PAD_T, through=True, note="clears the spigot", tag="bore")
    for n in range(6):
        part.hole((*polar(FACE_CIRCLE / 2, 60 * n), PAD_T), "-z", 10.4, PAD_T, through=True, note="pin", tag="pin")
    engrave(part, "B-132", (-8, -20.5, PAD_T), size=5)
    return part


# --- made parts: guard ------------------------------------------------------------------------------------------------

def _sheet(number: int, name: str, solid: cq.Workplane, *, quantity: int = 1, notes: tuple[str, ...] = ()) -> Part:
    return Part(f"TR-B-{number}", name, solid, material="polycarbonate", process="rout", quantity=quantity,
                stock=f"{PC:g} mm clear polycarbonate sheet", finish="edges deburred, protective film left on",
                notes=("Not acrylic: it shatters. A laser chars polycarbonate: rout or saw it.", *notes))


def _rect(x0: float, x1: float, y0: float, y1: float) -> cq.Workplane:
    return cq.Workplane("XY").center((x0 + x1) / 2, (y0 + y1) / 2).rect(x1 - x0, y1 - y0).extrude(PC)


def _corner_holes(part: Part, xs: tuple[float, float], ys: tuple[float, float]) -> None:
    for x in xs:
        for y in ys:
            part.clearance((x, y, PC), "-z", "M4", PC, note="corner block", tag="corner")


WALL_HALF = HOOD_X - 1.0                # front and back wall stand between the side members with 1 mm of air
WALL_LOW = -RAIL[1] + 1.0
VENT = (360.0, 160.0, 18.0)             # notches in the back wall: width at the top and at the bottom, depth


@lru_cache
def front_wall(back: bool = False) -> Part:
    """x as on the bench seen from outside, y is the height above the rails, z = 0 is the inside face."""
    solid = _rect(-WALL_HALF, WALL_HALF, WALL_LOW, HOOD_Z)
    notes: tuple[str, ...] = ()
    if back:
        # air leaves at the top; cables and air come in below
        for y, width in ((HOOD_Z, VENT[0]), (WALL_LOW, VENT[1])):
            solid = solid.cut(cq.Workplane("XY").center(0, y).rect(width, 2 * VENT[2]).extrude(PC))
        notes = (f"Notches in the middle of the edges: top {VENT[0]:g} × {VENT[2]:g}, "
                 f"bottom {VENT[1]:g} × {VENT[2]:g} deep. No deeper.",)
    part = _sheet(142 if back else 141, "Hood back wall" if back else "Hood front wall", solid, notes=notes)
    x = HOOD_X - CORNER_HOLE
    _corner_holes(part, (-x, x), (1.0 + CORNER_HOLE, HOOD_Z - CORNER_HOLE))
    return part


@lru_cache
def side_wall() -> Part:
    """x runs along the wall from its middle, y is the height above the rails, z = 0 is the inside face.

    Both sides are alike."""
    half = (HOOD_Y[1] - HOOD_Y[0]) / 2
    part = _sheet(143, "Hood side wall", _rect(-half - PC, half + PC, 0, HOOD_Z), quantity=2)
    x = half - CORNER_HOLE
    _corner_holes(part, (-x, x), (1.0 + CORNER_HOLE, HOOD_Z - CORNER_HOLE))
    for dx in (-FOOT_TAB, FOOT_TAB):
        part.clearance((-FOOT_X + dx, FOOT_HOLE_Z, PC), "-z", "M4", PC, note="foot", tag="foot")
    for dx in (-64.0, 64.0):
        part.clearance((dx, 262.0, 0), "+z", "M4", PC, note="handle", tag="handle")
    for dz in (-KEY_HOLES, KEY_HOLES):  # used on the left wall only
        part.clearance((HOOD_MID - SWITCH_Y, KEY_Z + dz, PC), "-z", "M4", PC, note="key arm", tag="key arm")
    return part


@lru_cache
def top_wall() -> Part:
    half = (HOOD_Y[1] - HOOD_Y[0]) / 2
    part = _sheet(144, "Hood top", _rect(-HOOD_X - PC, HOOD_X + PC, -half - PC, half + PC))
    _corner_holes(part, (-HOOD_X + CORNER_HOLE, HOOD_X - CORNER_HOLE), (-half + CORNER_HOLE, half - CORNER_HOLE))
    return part


@lru_cache
def stop_plate() -> Part:
    """Carries the box of the emergency stop on the right side member."""
    part = _sheet(145, "Stop button plate", _rect(-60, 60, -40, 40).edges("|Z").fillet(6),
                  notes=("Drill the holes for your stop button's box by hand.",))
    for x in (-50.0, 50.0):
        part.clearance((x, 0, PC), "-z", "M6", PC, note="slot nut", tag="slot")
    return part


@lru_cache
def switch_plate() -> Part:
    """Holds the hood's guard switch upright outside the frame, where its cable can hang down.

    y is the height above the rails."""
    solid = _rect(-35, 35, -36, 100).edges("|Z").fillet(6)
    solid = solid.cut(cq.Workplane("XY").pushPoints([(-10.5, 52.0), (10.5, 52.0)]).slot2D(80, 5.5, 90).extrude(PC))
    part = _sheet(146, "Guard switch plate", solid,
                  notes=("Two upright slots 5.5 × 80, 21 apart, 8 below the top edge: for M4 screws 20 to 22 mm apart.",
                         ))
    for x in (-25.0, 25.0):
        part.clearance((x, -20, PC), "-z", "M6", PC, note="slot nut", tag="slot")
    return part


@lru_cache
def corner_block() -> Part:
    """Joins three walls from inside. The outer corner is the origin; its three walls lie on the planes x, y, z = 0."""
    s, t = CORNER, CORNER_T
    solid = cq.Workplane("XY").box(s, s, t, centered=False).union(cq.Workplane("XY").box(s, t, s, centered=False))
    solid = solid.union(cq.Workplane("XY").box(t, s, s, centered=False))
    part = Part("TR-B-151", "Hood corner block", solid, material="PA12 nylon (MJF)", process="print", quantity=8,
                finish="as printed", notes=("Each six-sided pocket takes an M4 locknut.",))
    h = CORNER_HOLE
    for at, into in (((h, h, 0), "+z"), ((h, 0, h), "+y"), ((0, h, h), "+x")):
        part.clearance(at, into, "M4", t, note="wall screw", tag="wall")
        _nut_pocket(part, at, part.features[-1].into, t)
    engrave(part, "B-151", (8, 26.5, t), size=3.6)
    return part


def _nut_pocket(part: Part, at: Vec, into: Vec, thickness: float) -> None:
    """Six-sided pocket for an M4 locknut on the far side of a wall."""
    seat = step_by(at, into, thickness - NUT_POCKET)
    pocket = cq.Workplane("XY").polygon(6, 7.4 / math.cos(math.pi / 6)).extrude(NUT_POCKET + 1)
    part.solid = part.solid.cut(cq.Workplane(obj=pocket.val().moved(pointing(seat, tuple(-c for c in into)))))


@lru_cache
def foot() -> Part:
    """Stands on the side member, over a stud. x = 0 lies on the outside of the side wall, z = 0 on the side member.

    The knurled nut on the stud needs the room between the two tabs."""
    half, inner = FOOT_TAB + 8.0, FOOT_TAB - 8.0
    solid = cq.Workplane("XY").box(32, 2 * half, FOOT_T, centered=(False, True, False))
    for side in (-1, 1):
        tab = cq.Workplane("XY").box(8, half - inner, 40, centered=(False, True, False))
        tab = tab.translate((0, side * FOOT_TAB, 0))
        rib = cq.Workplane("XZ").polyline([(0, 0), (32, 0), (32, FOOT_T), (8, 40), (0, 40)]).close().extrude(4)
        solid = solid.union(tab).union(rib.translate((0, half if side > 0 else -half + 4, 0)))
    part = Part("TR-B-152", "Hood foot", solid, material="PA12 nylon (MJF)", process="print", quantity=2,
                finish="as printed", notes=("Each six-sided pocket takes an M4 locknut.",))
    for y in (-FOOT_TAB, FOOT_TAB):
        part.clearance((0, y, FOOT_HOLE_Z), "+x", "M4", 8.0, note="side wall", tag="wall")
        _nut_pocket(part, (0, y, FOOT_HOLE_Z), (1.0, 0.0, 0.0), 8.0)
    part.hole((HOOD_FOOT_SLOT, 0, FOOT_T), "-z", 7.0, FOOT_T, through=True, note="stud", tag="hold")
    engrave(part, "B-152", (26, -26, 0), size=3.6, below=True)
    return part


HOOD_FOOT_SLOT = SIDE[0] / 2 - PC       # from the outside of the side wall to the middle of the side member


@lru_cache
def key_arm() -> Part:
    """Holds the key of the guard switch away from the hood's left wall.

    z = 0 lies on the wall, y is up, the tube is open at top and bottom."""
    width, high, inside = 54.0, 44.0, KEY_ARM - 2 * KEY_WALL
    solid = cq.Workplane("XY").box(width, high, KEY_ARM, centered=(True, True, False))
    hollow = cq.Workplane("XY").box(width - 6, high + 1, inside, centered=(True, True, False))
    solid = solid.cut(hollow.translate((0, 0, KEY_WALL)))
    slots = cq.Workplane("XY").workplane(offset=KEY_ARM - KEY_WALL - 1).pushPoints([(-15, 0), (15, 0)])
    slots = slots.slot2D(12.5, 4.5).extrude(KEY_WALL + 2)
    part = Part("TR-B-153", "Guard key arm", solid.cut(slots), material="PA12 nylon (MJF)", process="print",
                finish="as printed",
                notes=("The two slots take M4 screws 22 to 38 mm apart: the key of the guard switch.",))
    for y in (-KEY_HOLES, KEY_HOLES):
        part.clearance((0, y, 0), "+z", "M4", KEY_WALL, note="side wall", tag="wall")
    engrave(part, "B-153", (-11, 12, KEY_ARM), size=5)      # above the key, which covers the middle
    return part


# --- putting it together ----------------------------------------------------------------------------------------------

def fasten(a: Assembly, holder: str, tag: str, screw: Screw, *, washers: tuple[str, ...] = (),
           only: tuple[int, ...] | None = None, group: str = "", step: int = 0) -> None:
    """A screw, with washers under its head, into the holes of `holder` that carry this tag."""
    item = a[holder]
    found = [f for f in item.features() if f.tag == tag]
    if not found:
        raise KeyError(f"{holder} has no hole tagged {tag!r}")
    for n, f in enumerate(found):
        if only is not None and n not in only:
            continue
        seat, out = step_by(f.at, f.into, f.counterbore[1] if f.counterbore else 0.0), tuple(-c for c in f.into)
        for k, size in enumerate(washers):
            a.add(f"{holder}/{tag}/{n}/washer{k}", washer(size), pointing(seat, f.into), group=group or item.group,
                  step=step)
            seat = step_by(seat, out, WASHER[size][1])
        a.add(f"{holder}/{tag}/{n}/screw", screw, pointing(seat, f.into), group=group or item.group, step=step)


def fill_pockets(a: Assembly, holder: str, thickness: float, *, only: tuple[int, ...] = (0, 1, 2),
                 step: int = 0) -> None:
    """An M4 locknut into each six-sided pocket of a printed part."""
    item = a[holder]
    for n, f in enumerate(f for f in item.thing.features if f.tag == "wall"):
        if n in only:
            seat = step_by(f.at, f.into, thickness - NUT_POCKET)
            a.add(f"{holder}/nut{n}", nut("M4"), item.loc * pointing(seat, tuple(-c for c in f.into)), group=item.group,
                  step=step)


def add_nut(a: Assembly, name: str, thing: Bought, at: Vec, along: Vec, **how) -> None:
    """A nut whose bearing face is at `at`; `along` is the way the screw goes."""
    a.add(name, thing, pointing(at, tuple(-c for c in along)), **how)


def add_bracket(a: Assembly, name: str, corner: Vec, one: Vec, two: Vec, step: int) -> None:
    """`one` and `two` point along the legs. The slots of both profiles run along the legs."""
    a.add(name, fr.bracket(), plane(corner, one, two), group="frame", step=step)
    for n, (along, out) in enumerate(((one, two), (two, one))):
        base = step_by(corner, along, fr.BRACKET_HOLE)
        a.add(f"{name}/nut{n}", fr.slot_nut("M8"), plane(base, along, out), group="frame", step=step)
        a.add(f"{name}/screw{n}", Screw("M8", 16, grade="8.8"),
              pointing(step_by(base, out, fr.BRACKET_THICKNESS), tuple(-c for c in out)), group="frame", step=step)


def add_frame(a: Assembly) -> None:
    length, mid = SIDE[2], sum(SIDE_Y) / 2
    side_x = RAIL[2] / 2 + SIDE[0] / 2
    for name, x in (("left", -side_x), ("right", side_x)):
        a.add(f"side member {name}", fr.profile(*SIDE), plane((x, mid, -20), (0, 1, 0), (0, 0, 1)), group="frame",
              step=1)
    assert SIDE_Y[1] - SIDE_Y[0] == length
    for name, y in (("back rail", 40.0), ("front rail", -GAP - 40.0)):
        a.add(name, fr.profile(*RAIL), plane((0, y, -20), (1, 0, 0), (0, 0, 1)), group="frame", step=1)
    x = RAIL[2] / 2
    for sx, side in ((-1, "left"), (1, "right")):
        inward = (-float(sx), 0.0, 0.0)
        add_bracket(a, f"back rail bracket {side} front", (sx * x, 0, -20), inward, (0.0, -1.0, 0.0), 1)
        add_bracket(a, f"back rail bracket {side} back", (sx * x, 80, -20), inward, (0.0, 1.0, 0.0), 1)
        add_bracket(a, f"front rail bracket {side}", (sx * x, -GAP - 80, -20), inward, (0.0, -1.0, 0.0), 1)
    for station, y in (("back", 60.0), ("front", -GAP - 60.0)):
        step = STEP["back posts" if station == "back" else "front station"]
        for sx, side in ((-1, "left"), (1, "right")):
            name = f"{station} post {side}"
            a.add(name, fr.profile(*POST), plane((sx * POST_X, y, POST[2] / 2), (0, 0, 1), (0, 1, 0)), group="frame",
                  step=step)
            for way in (-1.0, 1.0):
                add_bracket(a, f"{name} bracket {'in' if way == -sx else 'out'}", (sx * POST_X + way * 20, y, 0),
                            (way, 0.0, 0.0), (0.0, 0.0, 1.0), step)
        add_insulators(a, station)


def add_insulators(a: Assembly, station: str) -> None:
    at, step = STATIONS[station], STEP["insulators" if station == "back" else "front station"]
    h, sticks_out = fr.INSULATOR_HEIGHT, STUD_OUT
    for n, (x, y) in enumerate((sx * RIM, sy * RIM) for sx in (-1, 1) for sy in (-1, 1)):
        name = f"{station} insulator {n}"
        a.add(name, fr.insulator(), at * plane((x, y, -h), (0, 1, 0), (0, 0, 1)), group="frame", step=step)
        a.add(f"{name}/nut", fr.slot_nut("M6"), at * plane((x, y, -h), (0, 1, 0), (0, 0, 1)), group="frame", step=step)
        a.add(f"{name}/stud", fr.SetScrew("M6", STUD_L), at * plane((x, y, -h + sticks_out), (0, 1, 0), (0, 0, 1)),
              group="frame", step=step)


def add_drive(a: Assembly, station: str, name: str, *, nylon: bool = False, flanged: bool = True) -> None:
    """Drive, its plate and its flange.

    The fixed parts are in the group `<station> fixed`, the turning ones in `<station> turns`."""
    at, drive = STATIONS[station], mounted(name)
    on_plate, on_hub, on_posts = (STEP[w] if station == "back" else STEP["load drive"]
                                  for w in ("drive", "flange", "on the posts"))
    fixed, turns = f"{station} fixed", f"{station} turns"
    plate = f"{station} plate"
    a.add(f"{station} drive", drive, at * turned(TWIST[name]), group=fixed, step=on_plate)
    a.add(plate, drive_plate(name, nylon), at, group=fixed, step=on_plate)
    fasten(a, plate, "housing", Screw(*HOUSING_SCREW[name]), washers=("M3",), step=on_plate)
    if not drive.housing_pins.post:
        for n, (x, y) in enumerate(drive.housing_pins.points()):
            middle = PLATE_T + DOWEL_PROUD - DOWEL_L / 2
            a.add(f"{plate}/pin{n}", pin(3, DOWEL_L),
                  at * turned(TWIST[name]) * plane((x, y, middle), (1, 0, 0), (0, 0, 1)), group=fixed, step=on_plate)
    if flanged:
        size, length, _ = HUB_SCREW[name]
        loc = at * turned(0, drive.hub_h)
        a.add(f"{station} flange", flange(name), loc, group=turns, step=on_hub)
        fasten(a, f"{station} flange", "output", Screw(size, length), step=on_hub)
        if drive.hub_pins:
            for n, (x, y) in enumerate(DRIVES[name].hub_pins.points()):
                a.add(f"{station} flange/pin{n}", pin(3, DOWEL_L), loc * plane((x, y, 2.0), (1, 0, 0), (0, 0, 1)),
                      group=turns, step=on_hub)
    fasten(a, plate, "corner", Screw("M6", 16, grade="8.8"), washers=("M6", "M6"), step=on_posts)


def add_disc(a: Assembly) -> None:
    a.add("disc", disc(), BACK * turned(0, FACE_Z), group="back turns", step=STEP["disc"])
    fasten(a, "disc", "face", Screw("M6", 25, grade="8.8"), washers=("M6",), step=STEP["disc"])


def add_arm(a: Assembly, name: str, cell_height: float = 76.2) -> None:
    """The arm on the lever length for this drive, and the load line from it to the back rail."""
    a.add("arm", arm(), BACK * turned(0, FACE_Z), group="back turns", step=STEP["arm"])
    fasten(a, "arm", "face", Screw("M6", 25, grade="8.8"), washers=("M6",), step=STEP["arm"])
    add_load_line(a, name, cell_height)


def add_load_line(a: Assembly, name: str, cell_height: float) -> None:
    lever, ball_y = ARM[name], -(W8 + BALL / 2)
    top, low = (lever, ball_y, AXIS_H), (lever, ball_y, -20.0)
    eye_to_eye = top[2] - low[2]
    engaged = fr.ROD_END["M8"]["length"] - (eye_to_eye - cell_height) / 2
    if not 8.0 <= engaged <= 13.5:
        raise ValueError(f"a load cell {cell_height} mm high would need {engaged:.1f} mm of thread on each rod end")
    how = {"group": "load line", "step": STEP["arm"]}
    a.add("rod end top", fr.rod_end(), plane(top, (1, 0, 0), (0, 0, 1)), **how)
    a.add("rod end low", fr.rod_end(), plane(low, (1, 0, 0), (0, 0, -1)), **how)
    middle = (top[2] + low[2]) / 2
    a.add("load cell", fr.load_cell(cell_height), plane((lever, ball_y, middle), (1, 0, 0), (0, 0, 1)), **how)
    a.add("jam nut top", fr.thin_nut("M8"), plane((lever, ball_y, middle + cell_height / 2), (1, 0, 0), (0, 0, 1)),
          **how)
    a.add("jam nut low", fr.thin_nut("M8"), plane((lever, ball_y, middle - cell_height / 2), (1, 0, 0), (0, 0, -1)),
          **how)
    # Upper joint: the shoulder screw goes through ball, washer and arm; its nut clamps them because they are
    # longer than its shoulder.
    away, towards = (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)
    face = ball_y + BALL / 2
    a.add("arm screw", fr.ShoulderScrew("M6", 36), pointing((lever, face, AXIS_H), towards), **how)
    a.add("arm screw/washer8", washer("M8"), plane((lever, ball_y - BALL / 2, AXIS_H), (1, 0, 0), towards), **how)
    front = ball_y - BALL / 2 - W8 - ARM_T
    a.add("arm screw/washer6", washer("M6"), plane((lever, front, AXIS_H), (1, 0, 0), towards), **how)
    add_nut(a, "arm screw/nut", nut("M6"), (lever, front - WASHER["M6"][1], AXIS_H), towards, **how)
    # Lower joint: straight into the slot in the front face of the back rail.
    a.add("anchor/washer in", washer("M8"), plane((lever, 0, -20), (1, 0, 0), towards), **how)
    a.add("anchor/washer out", washer("M8"), plane((lever, ball_y - BALL / 2, -20), (1, 0, 0), towards), **how)
    a.add("anchor/screw", Screw("M8", 25, grade="8.8"), pointing((lever, ball_y - BALL / 2 - W8, -20), away), **how)
    a.add("anchor/nut", fr.slot_nut("M8"), plane((lever, 0, -20), (1, 0, 0), towards), **how)


def add_coupling(a: Assembly) -> None:
    """Pins on the back flange, rubber disc, and the shear ring with its pins on the front flange, the load drive's."""
    for station, holder, tag, only in (("back", "back flange", "face", (0, 2, 4)),
                                       ("front", "shear ring", "pin", (0, 1, 2))):
        group = f"{station} turns"
        if station == "front":
            a.add("shear ring", ring(), FRONT * turned(0, FACE_Z), group=group, step=STEP["load drive"])
            fasten(a, "shear ring", "shear", Screw("M3", 12, grade="PA66"), step=STEP["load drive"])
        found = [f for f in a[holder].features() if f.tag == tag]
        for n in only:
            f = found[n]
            a.add(f"{holder}/pin{n}/spacer", fr.sleeve(10, 6.4, 10), pointing(f.at, f.into), group=group,
                  step=STEP["load drive"])
            a.add(f"{holder}/pin{n}/screw", Screw("M6", 20, grade="8.8"),
                  pointing(step_by(f.at, f.into, -10.0), f.into), group=group, step=STEP["load drive"])
    distance = GAP + 2 * HOUSING_Y - 2 * FACE_Z - RING_T        # from the back flange to the shear ring
    a.add("coupling disc", pad(), BACK * turned(0, FACE_Z)
          * plane((0, 0, (distance - PAD_T) / 2), (1, 0, 0), (0, 0, 1)), group="back turns", step=STEP["load drive"])


def add_hood(a: Assembly) -> None:
    y0, y1 = HOOD_Y
    walls = {"hood front": (front_wall(), plane((0, y0, 0), (1, 0, 0), (0, -1, 0))),
             "hood back": (front_wall(True), plane((0, y1, 0), (-1, 0, 0), (0, 1, 0))),
             "hood right": (side_wall(), plane((HOOD_X, HOOD_MID, 0), (0, 1, 0), (1, 0, 0))),
             "hood left": (side_wall(), plane((-HOOD_X, HOOD_MID, 0), (0, -1, 0), (-1, 0, 0))),
             "hood top": (top_wall(), plane((0, HOOD_MID, HOOD_Z), (1, 0, 0), (0, 0, 1)))}
    for name, (part, loc) in walls.items():
        a.add(name, part, loc, group="hood", step=STEP["hood"])
        fasten(a, name, "corner", Screw("M4", 16, grade="8.8"), washers=("M4",), step=STEP["hood"])
    for z, sz in ((1.0, 1.0), (HOOD_Z, -1.0)):
        for x, sx in ((-HOOD_X, 1.0), (HOOD_X, -1.0)):
            for y, sy in ((y0, 1.0), (y1, -1.0)):
                first = (sx, 0.0, 0.0) if sx * sy * sz > 0 else (0.0, sy, 0.0)
                where = "left" if x < 0 else "right", "front" if y == y0 else "back", "low" if z < 9 else "high"
                name = " ".join(("corner", *where))
                a.add(name, corner_block(), plane((x, y, z), first, (0.0, 0.0, sz)), group="hood", step=STEP["hood"])
                fill_pockets(a, name, CORNER_T, only=(1, 2) if z < 9 else (0, 1, 2), step=STEP["hood"])
    for side, sx in (("right", 1.0), ("left", -1.0)):
        name = f"foot {side}"
        a.add(name, foot(), plane((sx * (HOOD_X + PC), HOOD_MID - sx * FOOT_X, 0), (sx, 0, 0), (0, 0, 1)), group="hood",
              step=STEP["hood"])
        for n, f in enumerate(f for f in a[name].features() if f.tag == "wall"):
            inside = step_by(f.at, f.into, -PC)
            a.add(f"{name}/{n}/washer", washer("M4"), pointing(inside, f.into), group="hood", step=STEP["hood"])
            a.add(f"{name}/{n}/screw", Screw("M4", 16, grade="8.8"),
                  pointing(step_by(inside, f.into, -WASHER["M4"][1]), f.into), group="hood", step=STEP["hood"])
        fill_pockets(a, name, 8.0, step=STEP["hood"])
        # The stud is screwed through the slot nut onto the floor of the slot. That locks both, so the hood
        # always comes back to the same place.
        x, y = sx * (HOOD_X + 20), HOOD_MID - sx * FOOT_X
        a.add(f"stud {side}/slot nut", fr.slot_nut("M6"), plane((x, y, 0), (0, 1, 0), (0, 0, 1)), group="frame",
              step=STEP["hood"])
        a.add(f"stud {side}", fr.SetScrew("M6", HOOD_STUD),
              plane((x, y, HOOD_STUD - fr.SLOT_FLOOR), (0, 1, 0), (0, 0, 1)), group="frame", step=STEP["hood"])
        a.add(f"knurled nut {side}", fr.knurled_nut("M6"), plane((x, y, FOOT_T), (0, 1, 0), (0, 0, 1)), group="hood",
              step=STEP["hood"])
        a.add(f"handle {side}", fr.handle(), plane((sx * (HOOD_X + PC), HOOD_MID, 262), (0, 1, 0), (sx, 0, 0)),
              group="hood", step=STEP["hood"])
        fasten(a, f"hood {side}", "handle", Screw("M4", 10, grade="8.8"), washers=("M4",), step=STEP["hood"])


def add_stop_and_switch(a: Assembly, reference: bool = True) -> None:
    """Emergency stop, guard switch and earth screw.

    reference: also show what comes with the electrics, to check the space for it."""
    side_x, out_x = HOOD_X + 20, HOOD_X + SIDE[0]
    how = {"group": "frame", "step": STEP["stop button"]}
    a.add("stop plate", stop_plate(), plane((side_x, STOP_Y, 0), (0, 1, 0), (0, 0, 1)), **how)
    a.add("switch plate", switch_plate(), plane((-out_x, SWITCH_Y, 0), (0, -1, 0), (-1, 0, 0)), **how)
    for name, along, out in (("stop plate", (0, 1, 0), (0, 0, 1)), ("switch plate", (0, 1, 0), (-1, 0, 0))):
        fasten(a, name, "slot", Screw("M6", 16, grade="8.8"), washers=("M6",), step=how["step"])
        for n, f in enumerate(f for f in a[name].features() if f.tag == "slot"):
            a.add(f"{name}/nut{n}", fr.slot_nut("M6"), plane(step_by(f.at, f.into, PC), along, out), **how)

    # Earth screw on the left side member, from the profile outwards: toothed washer, ring lug, toothed washer,
    # washer, screw.
    at, inwards, lug = (-out_x, EARTH_Y, -20.0), (1.0, 0.0, 0.0), 1.2
    a.add("earth screw/nut", fr.slot_nut("M6"), plane(at, (0, 1, 0), (-1, 0, 0)), **how)
    bite = fr.toothed_washer("M6")
    for name, thing, high in (("tooth in", bite, 0.7), ("lug", None, lug), ("tooth out", bite, 0.7),
                              ("washer", washer("M6"), WASHER["M6"][1])):
        if thing:
            a.add(f"earth screw/{name}", thing, pointing(at, inwards), **how)
        elif reference:
            tail = cq.Workplane("XY").box(7, 20, lug, centered=(True, False, False))
            ring_lug = (cq.Workplane("XY").circle(6).extrude(lug).union(tail)
                        .cut(cq.Workplane("XY").circle(3.2).extrude(lug)))
            a.add("earth screw/lug", Bought("reference: ring lug", "", ring_lug), plane(at, (0, -1, 0), (-1, 0, 0)),
                  group="reference", step=how["step"])
        at = step_by(at, inwards, -high)
    a.add("earth screw", Screw("M6", 16, grade="8.8"), pointing(at, inwards), **how)

    # Arm for the key of the guard switch, on the left wall of the hood.
    how = {"group": "hood", "step": STEP["stop button"]}
    wall = -HOOD_X - PC
    a.add("key arm", key_arm(), plane((wall, SWITCH_Y, KEY_Z), (0, -1, 0), (-1, 0, 0)), **how)
    outwards = (-1.0, 0.0, 0.0)
    for n, f in enumerate(f for f in a["key arm"].features() if f.tag == "wall"):
        inside, far = step_by(f.at, outwards, -PC), step_by(f.at, outwards, KEY_WALL)
        a.add(f"key arm/{n}/washer", washer("M4"), pointing(inside, outwards), **how)
        a.add(f"key arm/{n}/screw", Screw("M4", 16, grade="8.8"),
              pointing(step_by(inside, outwards, -WASHER["M4"][1]), outwards), **how)
        a.add(f"key arm/{n}/washer far", washer("M4"), plane(far, (0, 1, 0), outwards), **how)
        add_nut(a, f"key arm/{n}/nut", nut("M4"), step_by(far, outwards, WASHER["M4"][1]), outwards, **how)
    face = wall - KEY_ARM
    # the key: two washers behind it bring it into line with the slit
    for n, y in enumerate((SWITCH_Y - 15, SWITCH_Y + 15)):
        front = (face - 2 * WASHER["M4"][1] - KEY_T, y, KEY_Z)
        for k in (0, 1):
            a.add(f"key/{n}/washer{k}", washer("M4"),
                  plane((face - k * WASHER["M4"][1], y, KEY_Z), (0, 1, 0), outwards), **how)
        a.add(f"key/{n}/screw", Screw("M4", 16, grade="8.8"), pointing(front, inwards), **how)
        back = (face + KEY_WALL, y, KEY_Z)
        a.add(f"key/{n}/washer far", washer("M4"), plane(back, (0, 1, 0), inwards), **how)
        add_nut(a, f"key/{n}/nut", nut("M4"), step_by(back, inwards, WASHER["M4"][1]), inwards, **how)
    if reference:
        add_references(a, side_x, out_x, face - 2 * WASHER["M4"][1])


def add_references(a: Assembly, side_x: float, out_x: float, key_x: float) -> None:
    """Stop button, guard switch and its key: bought with the electrics (electrical/bill.yaml).

    Sizes from search results, not verified. The key's size is estimated."""
    how = {"group": "reference", "step": STEP["stop button"]}
    box = cq.Workplane("XY").box(68, 68, 53, centered=(True, True, False)).edges("|Z").fillet(6)
    a.add("stop button box", Bought("reference: stop button box", "", box),
          plane((side_x, STOP_Y, PC), (1, 0, 0), (0, 0, 1)), **how)
    button = cq.Workplane("XY").circle(12).extrude(24.5)
    button = button.union(cq.Workplane("XY").workplane(offset=24.5).circle(20).extrude(14))
    a.add("stop button", Bought("reference: stop button", "", button),
          plane((side_x, STOP_Y, PC + 53), (1, 0, 0), (0, 0, 1)), **how)
    switch = cq.Workplane("XY").box(31, 96, 30, centered=(True, False, False))
    switch = switch.cut(cq.Workplane("XY").box(16, 24, 4).translate((0, 96, SWITCH_SLIT)))
    gland = cq.Workplane("XZ", origin=(0, 0, SWITCH_SLIT)).polygon(6, 27.7).extrude(24)
    a.add("guard switch", Bought("reference: guard switch", "", switch.union(gland)),
          plane((-out_x - PC, SWITCH_Y, SWITCH_Z), (0, -1, 0), (-1, 0, 0)), **how)
    key = cq.Workplane("XY").box(40, 15, KEY_T, centered=(True, True, False)).union(
        cq.Workplane("XY").box(13, 34, KEY_T, centered=(True, False, False)).translate((0, -34, 0)))
    key = key.cut(cq.Workplane("XY").pushPoints([(-15, 0), (15, 0)]).circle(2.3).extrude(KEY_T))
    a.add("guard key", Bought("reference: key of the guard switch", "", key),
          plane((key_x, SWITCH_Y, KEY_Z), (0, -1, 0), (-1, 0, 0)), **how)


SETUPS = {
    "A": "Free output: the drive turns only its flange",
    "B": "Known inertia: the flange carries the steel disc",
    "C": "Locked arm: the output presses on the load cell",
    "D": "Face to face: the drive under test turns, the second drive brakes",
}


def setup(letter: str, drive: str = "X4", load: str = "X4", *, nylon: bool = False, hood: bool = True) -> Assembly:
    a = Assembly(f"setup {letter}, {drive}")
    add_frame(a)
    add_drive(a, "back", drive, nylon=nylon)
    if letter == "B":
        add_disc(a)
    elif letter == "C":
        add_arm(a, drive)
    elif letter == "D":
        add_drive(a, "front", load)
        add_coupling(a)
    if hood:
        add_hood(a)
        add_stop_and_switch(a)
    return a


# --- what to make and buy for all setups ------------------------------------------------------------------------------

@lru_cache
def modules() -> dict[str, Assembly]:
    """The kit, sorted by where its parts go.

    Counted once each, so moving a part from setup to setup does not count twice."""
    out = {}
    def module(name: str) -> Assembly:
        out[name] = Assembly(name)
        return out[name]

    whole = Assembly("frame")
    add_frame(whole)
    for name, steps in (("frame", ("frame",)), ("back station", ("back posts", "insulators")),
                        ("front station", ("front station",))):
        module(name).items = [i for i in whole.items if i.step in {STEP[s] for s in steps}]
    add_hood(module("hood"))
    add_stop_and_switch(module("stop button, guard switch, earth"), reference=False)
    add_drive(module("X4 under test"), "back", "X4")
    add_drive(module("X6 under test"), "back", "X6")
    add_drive(module("X4 as load"), "front", "X4")
    nylon = module("nylon plates")
    nylon.add("X4", drive_plate("X4", True), BACK)
    nylon.add("X6", drive_plate("X6", True), BACK)
    for name, add in (("disc", add_disc), ("lever arm and load cell", lambda a: add_arm(a, "X6"))):
        whole = Assembly(name)
        add_drive(whole, "back", "X6")
        before = len(whole.items)
        add(whole)
        module(name).items = whole.items[before:]
    pair = Assembly("pair")
    add_drive(pair, "back", "X6")
    add_drive(pair, "front", "X4")
    before = len(pair.items)
    add_coupling(pair)
    module("coupling").items = pair.items[before:]
    return out


# Bought things that no model shows: quantity, what for, and the step of the guide that uses them (0: none, they are
# spares). The third X4 has no plate of its own: it takes turns on the plate of another one.
EXTRA_BOUGHT = {
    "RMD-X4-P36-36-E-L": ((1, "third drive under test", 0),),
    "ISO4762-M3x12-PA66": ((9, "spare shear screws", 0),),
    "ISO4762-M3x6-12.9": ((1, "temperature sensor on the drive plate", 6), (1, "sensor on the load drive's plate", 12)),
    "ISO4762-M4x45-8.8": ((2, "guard switch on its plate", 8),),
    "ISO4762-M4x16-8.8": ((4, "stop button box on its plate", 8),),
    "ISO7089-M4-200HV": ((4, "guard switch on its plate", 8), (8, "stop button box on its plate", 8)),
    "DIN985-M4-8": ((2, "guard switch on its plate", 8), (4, "stop button box on its plate", 8)),
    "CLAMP-F-120": ((2, "frame to table", 1),),
    "MAT-ANTISLIP-3": ((1, "under the side members", 1),),
    "THREADLOCK-MEDIUM": ((1, "screws of the output flanges", 5),),
    "TAPE-POLYIMIDE-12": ((1, "temperature sensor on the drive", 6),),
}
TEXT = {
    "RMD-X4-P36-36-E-L": "Drive MyActuator RMD-X4-P36-36-E-L",
    "RMD-X6-P20-60-E": "Drive MyActuator RMD-X6-P20-60-E",
    "ISO4762-M3x6-12.9": "Socket head screw M3 × 6, class 12.9",
    "ISO4762-M4x45-8.8": "Socket head screw M4 × 45, class 8.8",
    "CLAMP-F-120": "F-clamp or G-clamp that opens 120 mm or more and presses with 1 kN or more",
    "MAT-ANTISLIP-3": "Rubber anti-slip mat, 3 mm, two strips 40 × 600 mm",
    "THREADLOCK-MEDIUM": "Threadlocker, medium strength (undone with hand tools), smallest bottle",
    "TAPE-POLYIMIDE-12": "Polyimide tape, 12 mm wide or more, heat-proof",
}


def describe(thing: Bought | Screw | Drive) -> tuple[str, str]:
    """ID and plain text of a bought part."""
    if isinstance(thing, Drive):
        return thing.sku, TEXT[thing.sku]
    if isinstance(thing, Bought):
        return thing.id, thing.text
    if isinstance(thing, fr.SetScrew):
        text = f"Set screw {thing.size} × {thing.length:g}, flat point, {thing.grade}"
    elif isinstance(thing, fr.ShoulderScrew):
        text = f"Shoulder screw, shoulder {thing.shoulder_d:g} × {thing.shoulder:g}, thread {thing.size}"
    else:
        grade = "nylon (PA66), not glass-filled" if thing.grade == "PA66" else f"class {thing.grade}"
        text = f"Socket head screw {thing.size} × {thing.length:g}, {grade}"
    return thing.id, text


def bill() -> dict:
    """What cad/bench/bill.json holds: parts to make by number, bought parts by ID with quantity, text and place."""
    made: Counter[str] = Counter()
    count: dict[str, Counter[str]] = {}
    text: dict[str, str] = {}
    for where, a in modules().items():
        made.update(a.made())
        for item in a.items:
            if isinstance(item.thing, Part):
                continue
            key, words = describe(item.thing)
            text[key] = words
            count.setdefault(key, Counter())[where] += 1
    made["TR-B-132"] += 1               # a spare rubber disc
    for key, places in EXTRA_BOUGHT.items():
        text.setdefault(key, TEXT.get(key, ""))
        for number, where, _ in places:
            count.setdefault(key, Counter())[where] += number
    return {"made": dict(sorted(made.items())),
            "bought": {key: {"quantity": sum(places.values()), "text": text[key],
                             "where": ", ".join(f"{where} {n}" for where, n in places.items())}
                       for key, places in sorted(count.items())}}


def by_step() -> dict[int, dict[str, tuple[int, str]]]:
    """What each step of the guide needs, for the X4: {step: {number or ID: (quantity, text)}}. Made parts first."""
    out: dict[int, dict[str, tuple[int, str]]] = {}
    for letter, steps in (("D", {1, 2, 3, 4, 5, 6, 7, 8, 11, 12}), ("B", {9}), ("C", {10})):
        items = [i for i in setup(letter).items if i.step in steps
                 and not getattr(i.thing, "id", "").startswith("reference")]
        for item in sorted(items, key=lambda i: not isinstance(i.thing, Part)):
            key, text = (item.thing.number, item.thing.name) if isinstance(item.thing, Part) else describe(item.thing)
            found = out.setdefault(item.step, {})
            found[key] = (found.get(key, (0, ""))[0] + 1, text)
    for key, places in EXTRA_BOUGHT.items():
        for number, _, step in places:
            if step:
                have, text = out[step].get(key, (0, TEXT.get(key, "")))
                out[step][key] = (have + number, text)
    return dict(sorted(out.items()))


def made_parts() -> list[Part]:
    return [drive_plate("X4"), drive_plate("X6"), drive_plate("X4", True), drive_plate("X6", True), flange("X4"),
            flange("X6"), arm(), disc(), ring(), pad(), front_wall(), front_wall(True), side_wall(), top_wall(),
            stop_plate(), switch_plate(), corner_block(), foot(), key_arm()]


FLAT = frozenset(f"TR-B-{n}" for n in (101, 102, 121, 122, 131, 141, 142, 143, 144, 145, 146))
