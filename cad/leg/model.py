"""Every made part of the left hind leg, each in its own frame. `layout.py` says where the layers are, `assembly.py`
puts them together.

Part numbers: TR-L-1xx hip module, 2xx yoke, 3xx upper link, 4xx crank and rod, 5xx lower link, 6xx foot, 7xx guards and
holders for cables. A part made for one kind of drive takes the drive's name, "X4" or "X6".
"""

from __future__ import annotations

import math
from collections.abc import Callable
from copy import copy
from dataclasses import replace
from functools import lru_cache, wraps

import cadquery as cq

from cad.common import part as common
from cad.common.drives import DRIVES, Drive, cut_housing_mount
from cad.common.fasteners import BEARINGS
from cad.common.marking import engrave, engrave_credit, text_width

from . import layout as L
from .shapes import Workplane, box, hull, join, less, moved_edge, open_areas, plate, ring, stretched

ALU, HARD_ALU, STEEL = "6061-T6 aluminium", "7075-T6 aluminium", "4140 steel"
NYLON, RUBBER = "PA12 nylon (MJF)", "TPU (MJF)"
ANODIZED = "clear anodized 8 to 12 µm, edges broken 0.2 to 0.5 mm"
MASK = "Mask holes with a fit or ream them after anodizing: fits hold for the finished part."
RAW = "as machined, edges broken 0.2 to 0.5 mm"
# A dowel (m6) sits tight in one part only, H7, and is pressed in while that part lies alone on the bench. In the others
# it slides: two parts with H7 holes on both sides would only go together if every hole sat within a hundredth of a
# millimeter. The motor maker does the same with its +0.03/0. Threadlocker takes the play and keeps a dowel that slides
# everywhere from walking out.
HAND = "+0.03/+0.01"        # hardly any play: around the drives and in the crank, where the load changes its direction
SLIP = "+0.05/+0.03"        # two plates that are pinned to each other
LOOSE = "+0.10/+0.06"       # the ankle pin's second plate, 184 mm away from the hole that gives the plate its place
STOP_PIN = 4.1              # holes in the stop blocks, which are only pushed one way
CATCH = 0.2                 # so much larger are holes whose dowel only stops a part that has slipped
PLACES = "Hole positions ±0.05. Fitted holes less than 60 mm apart: ±0.02 to each other."
THREAD_EDGE = 7.5                           # M3 threads in the edge of a plate
# of the pockets that make plates lighter: what stays, and the cutter's radius
FLOOR, RIM, WALL, CORNER = 2.5, 3.5, 3.0, 3.2
BRG = "6804"
BRG_BORE, BRG_OUT, BRG_W = BEARINGS[BRG][:3]
LIP = 1.0                                   # left under a bearing
LIP_BORE = 27.5                             # clears the inner ring, holds the outer one


class Part(common.Part):
    """A part that waits with its round holes until its solid is asked for and then cuts them in one go: several times
    faster."""

    @property
    def solid(self) -> cq.Workplane:
        if self._waiting:
            self.solid = Workplane(obj=self._solid.val().cut(*self._waiting).clean())
        return self._solid

    @solid.setter
    def solid(self, body: cq.Workplane) -> None:
        self._solid, self._waiting = body, []

    def _cut(self, at: common.Vec, into: common.Vec, d: float, start: float, end: float) -> None:
        origin = cq.Vector(*at) + cq.Vector(*into) * start
        self._waiting.append(cq.Solid.makeCylinder(d / 2, end - start, origin, cq.Vector(*into)))

    def add(self, f: common.Feature) -> common.Feature:
        super().add(replace(f, countersink=None))
        self.features[-1] = f
        if f.countersink:
            self._waiting.append(
                cq.Solid.makeCone(f.countersink / 2, 0.0, f.countersink / 2, cq.Vector(*f.at), cq.Vector(*f.into)))
        return f


# --- drives on this leg -----------------------------------------------------------------------------------------------

@lru_cache
def drive(name: str, hub_turn: float = 0.0) -> Drive:
    """A drive whose output has been turned by hand, so that its screw holes line up with the part it carries."""
    base = DRIVES[name]
    def turn(holes):
        return holes and replace(holes, angles=tuple(a + hub_turn for a in holes.angles))
    return replace(base, hub_screws=turn(base.hub_screws), hub_pins=turn(base.hub_pins))


def plug_twist(name: str) -> float:
    """Turns a housing so that one of its plugs points along the `up` of `layout.drive_loc`."""
    return -DRIVES[name].connector_angles[0]


X4 = DRIVES["X4"]
HUB_CIRCLE = X4.hub_screws.circle / 2       # the leg's own hub pattern is the X4's: an X6 gets an adapter disc
HUB_SCREWS = X4.hub_screws.angles
HUB_PINS = X4.hub_pins.angles
HUB_MIDDLE = 15.0


def made(function: Callable[..., Part]) -> Callable[..., Part]:
    """Makes every part once. The drawing of a machined part with several holes also says how exactly they have to sit
    and what to mask."""
    @lru_cache
    @wraps(function)
    def once(*args) -> Part:
        part = function(*args)
        if part.process in ("mill", "turn") and len(part.features) > 1:
            fits = sum(bool(f.fit) for f in part.features)
            part.notes += (MASK,) if fits and part.finish == ANODIZED else ()
            part.notes += (PLACES if fits > 1 else "Hole positions ±0.05.",)
        return part
    return once


def bearing_seat(part: Part, at: tuple[float, float, float], into: str, tag: str = "bearing") -> None:
    """A 6804 seat in a 6 mm plate, cut from the open side. A lip of 1 mm stays at the far side."""
    part.hole(at, into, BRG_OUT, L.PLATE - LIP, fit="H7", note=f"bearing {BRG}", tag=tag)
    part.hole(at, into, LIP_BORE, L.PLATE, through=True, note="inside the lip", tag=f"{tag} lip")


def cut_hub_pattern(part: Part, at: tuple[float, float], turn: float, near: float, far: float, *, into: str = "-z",
                    skip: tuple[int, ...] = ()) -> None:
    """Six M3 screws and three 3 mm dowels as on the X4's hub, through material between z = near and far."""
    top = far if into == "-z" else near
    if not skip:
        part.hole((*at, top), into, HUB_MIDDLE, abs(far - near), through=True, note="saves weight", tag="hub middle")
    for n, a in enumerate(HUB_SCREWS):
        if n not in skip:
            x, y = L.polar(HUB_CIRCLE, a + turn)
            part.clearance((at[0] + x, at[1] + y, top), into, "M3", abs(far - near), note="hub screw", tag="hub")
    for a in HUB_PINS:
        x, y = L.polar(HUB_CIRCLE, a + turn)
        part.hole((at[0] + x, at[1] + y, top), into, 3.0, abs(far - near), through=True, fit=HAND, note="hub dowel",
                  tag="hub pin")


def housing_mount(part: Part, d: Drive, loc: cq.Location) -> None:
    """The holes for a drive's housing. Its dowels go in by hand: nobody has to hammer on a drive."""
    cut_housing_mount(part, d, loc, L.PLATE)
    if not d.housing_pins.post:
        part.features = [replace(f, fit=HAND) if f.tag == f"{d.name}:pin" else f for f in part.features]


def sensor(part: Part, at: tuple[float, float], z: float, into: str) -> None:
    """Thread beside a drive. Its short screw holds the ring of a thermistor and nothing else: no tight joint has to be
    opened for it."""
    part.tap((*at, z), into, "M3", L.PLATE, through=True, note="thermistor", tag="sensor")


def lighten(part: Part, side: str, *keep: cq.Workplane, floor: float = FLOOR, rim: float = RIM, corner: float = CORNER,
            smallest: float = 120.0) -> None:
    """Mills pockets into one side of a plate, "+z" or "-z", and leaves a rim, a wall round every hole and the areas in
    `keep`.

    Other parts press on the areas in `keep`, 1 mm high outlines. Pockets instead of windows: no gap for a finger.
    floor=0 makes windows, for a plate behind which nothing moves."""
    top = side == "+z"
    def flat(z: float) -> cq.Face:
        faces = [f for f in part.solid.val().Faces() if f.geomType() == "PLANE"
                 and abs(f.Center().z - z) < 1e-6 and abs(abs(f.normalAt().z) - 1) < 1e-6]
        return max(faces, key=lambda f: f.Area())
    box_ = part.solid.val().BoundingBox()
    low, high = flat(round(box_.zmin, 6)), flat(round(box_.zmax, 6))
    ground = [f.translate(cq.Vector(0, 0, -f.Center().z)) for f in (low, high)]
    stay = list(keep)
    round_: dict[tuple[float, float], float] = {}  # a hole looks different on the two sides: the larger circle counts
    for wire in (w for f in ground for w in f.innerWires()):
        edges = wire.Edges()
        if len(edges) == 1 and edges[0].geomType() == "CIRCLE":
            at = edges[0].arcCenter()
            place = (round(at.x, 3), round(at.y, 3))
            round_[place] = max(edges[0].radius(), round_.get(place, 0.0))
        else:
            stay += [stretched(cq.Face.makeFromWires(w), 1.0) for w in moved_edge(wire, WALL)]
    stay += [hull((*at, r + WALL)) for at, r in round_.items()]
    for f in part.features:                 # threads and dowels in an edge
        if abs(f.into[2]) < 0.5:
            r, end = f.d / 2 + WALL - 0.5, f.depth + WALL
            a, b = f.at[:2], (f.at[0] + end * f.into[0], f.at[1] + end * f.into[1])
            stay.append(box((min(a[0], b[0]) - abs(f.into[1]) * r, max(a[0], b[0]) + abs(f.into[1]) * r),
                            (min(a[1], b[1]) - abs(f.into[0]) * r, max(a[1], b[1]) + abs(f.into[0]) * r), (0, 1)))
    outline = cq.Face.makeFromWires((ground[1] if top else ground[0]).outerWire())
    start = box_.zmin + floor if top else box_.zmin
    part.solid = less(
        part.solid, [stretched(a, box_.zlen - floor, start) for a in open_areas(outline, stay, rim, corner, smallest)])
    part.notes += ((f"Pockets: floor {floor:g} ±0.1, c" if floor else "Windows: c")
                   + f"orner radius {corner:g}, outline from the STEP file ±0.2 mm.",)


def on_side(part: Part, look: int, cut: Callable[[Part], None]) -> None:
    """Engraves a face that looks along +y (look = 1) or -y (look = -1): turned up, cut, turned back. Up there x stays
    and y is -z or z."""
    part.solid = part.solid.rotate((0, 0, 0), (1, 0, 0), look * 90.0)
    cut(part)
    part.solid = part.solid.rotate((0, 0, 0), (1, 0, 0), look * -90.0)


# --- shared small parts -----------------------------------------------------------------------------------------------

@made
def hub_disc() -> Part:
    """Fills the 4.5 mm between an X4's hub and the part it turns. The same at roll, pitch and knee. z = 0 touches the
    hub."""
    solid = ring(X4.hub_d - 0.5, 0, (0, L.DISC_T)).faces("<Z or >Z").edges().chamfer(0.3)
    part = Part("TR-L-206", "Hub disc", solid, material=ALU, process="turn", quantity=3, finish=RAW,
                stock="40 mm round bar", notes=("Both faces parallel within 0.03 mm.",))
    cut_hub_pattern(part, (0, 0), 0.0, 0.0, L.DISC_T)
    return part


X6_RIM = 1.0                                # the X6 disc's rim is lower than its middle, so 8 mm screws reach the hub


@made
def hub_disc_x6() -> Part:
    """Option: turns the X6's hub pattern into the X4's. A ring reaches into the hub's recess to make the threads
    longer."""
    x6 = DRIVES["X6"]
    solid = join(ring(x6.hub_d - 1.0, 0, (0, L.DISC_T - X6_RIM)), ring(X4.hub_d - 0.5, 0, (0, L.DISC_T)),
                 ring(x6.recess[1] - 0.5, x6.recess[0] + 1.0, (-(x6.recess[2] - 0.2), 0)))
    part = Part("TR-L-207", "Hub disc X6", solid, material=HARD_ALU, process="mill", quantity=1, finish=RAW,
                stock="60 mm round bar", notes=("Only for a joint with an X6.", "Both faces parallel within 0.03 mm."))
    deep = L.DISC_T + x6.recess[2] - 0.2
    for a in HUB_SCREWS:
        part.tap((*L.polar(HUB_CIRCLE, a), L.DISC_T), "-z", "M3", deep, through=True, note="hub screw", tag="hub")
    for a in HUB_PINS:
        part.hole((*L.polar(HUB_CIRCLE, a), L.DISC_T), "-z", 3.0, deep, through=True, fit=HAND, note="hub dowel",
                  tag="hub pin")
    for x, y in x6.hub_screws.points():
        part.clearance((x, y, L.DISC_T - X6_RIM), "-z", "M4", L.DISC_T - X6_RIM, head="flat", note="X6 output",
                       tag="X6")
    return part


REGISTER_D, FLANGE_D, FLANGE_CIRCLE, JOURNAL_D, TRUNNION_BORE = 34.0, 48.0, 41.0, 20.0, 15.0


@made
def trunnion() -> Part:
    """The stub axle opposite a drive: in the front wall for roll, in the outer thigh plate for pitch. z = 0 sits on the
    plate."""
    solid = join(ring(REGISTER_D, 0, (-5.5, 0)), ring(FLANGE_D, 0, (0, L.FLANGE_T)),
                 ring(JOURNAL_D, 0, (0, L.FLANGE_T + L.JOURNAL_L)))
    solid = solid.faces("<Z or >Z").edges().chamfer(0.5)
    part = Part("TR-L-208", "Trunnion", solid, material=HARD_ALU, process="turn", quantity=2, finish=RAW,
                stock="50 mm round bar",
                notes=(f"Register Ø{REGISTER_D:g} h6 × 5.5 long, flange {L.FLANGE_T:g} thick, journal "
                       f"Ø{JOURNAL_D:g} g6 × {L.JOURNAL_L:g} long.",
                       "Register and journal turned in one setting: runout 0.02 mm."))
    part.hole((0, 0, L.FLANGE_T + L.JOURNAL_L), "-z", TRUNNION_BORE, L.FLANGE_T + L.JOURNAL_L + 5.5, through=True,
              note="saves weight", tag="bore")
    part.hole((0, 0, -5.5), "+z", 27.0, 6.5, note="saves weight", tag="hollow")
    for n in range(4):
        part.clearance((*L.polar(FLANGE_CIRCLE / 2, 45 + 90 * n), L.FLANGE_T), "-z", "M3", L.FLANGE_T, head="flat",
                       tag="flange")
    return part


def cut_trunnion_seat(part: Part, at: tuple[float, float], face: float, into: str) -> None:
    """Where a trunnion sits: the register is also the window for the key of the hub screws behind it."""
    part.hole((*at, face), into, REGISTER_D, L.PLATE, through=True, fit="H7", note="trunnion", tag="register")
    for n in range(4):
        x, y = L.polar(FLANGE_CIRCLE / 2, 45 + 90 * n)
        part.tap((at[0] + x, at[1] + y, face), into, "M3", L.PLATE, through=True, note="trunnion", tag="flange")


# --- stops ------------------------------------------------------------------------------------------------------------
# A plug of urethane rod stands out of a pocket. The moving part squashes it until metal meets metal, at the joint's
# hard angle.
PLUG_D, PLUG_L, PLUG_PROUD = 10.0, 8.0, 2.25
PLUG_L_SHORT, PLUG_PROUD_SHORT = 5.5, 1.6   # the stop of the straight knee is closest to its joint: a stiffer plug
PLUG_ROOM_D = 14.0                          # urethane keeps its volume: the squashed plug must fit into the pocket
BLOCK = (20.0, 14.25, 25.0)                 # along the lever, depth, length between the thigh plates
BLOCK_BOLT, BLOCK_PIN = (-5.5, 4.4), (5.5, 4.4)  # its screw and its dowel: along the lever, height above the back


def plug_lever(give: float, proud: float, face: float) -> float:
    """Distance from the joint to the plug's middle, measured along the two faces that meet at the hard angle.

    With it the plug's near edge touches `give` degrees earlier. face: how far the two faces lie from the joint."""
    g = math.radians(give)
    return PLUG_D / 2 + ((face + proud) * math.cos(g) - face) / math.sin(g)


@made
def stop_block(proud: float = PLUG_PROUD) -> Part:
    """Between the plates of the upper link. x along the lever, the open face looks along +y. Origin: middle of the back
    edge."""
    w, d, length = BLOCK
    short = proud == PLUG_PROUD_SHORT
    plug = PLUG_L_SHORT if short else PLUG_L
    solid = box((-w / 2, w / 2), (0, d), (0, length)).edges("|Z").chamfer(0.8)
    part = Part("TR-L-304" if short else "TR-L-303", "Stop block, short plug" if short else "Stop block", solid,
                material=ALU, process="mill", quantity=1 if short else 3, finish=ANODIZED, stock="20 mm × 16 mm bar",
                notes=(f"A urethane plug, {PLUG_D:g} mm × {plug:g} mm, stands out {proud:g} mm: pocket depth ±0.1.",))
    part.hole((0, d, length / 2), "-y", PLUG_D + 0.3, plug - proud, note="urethane plug", tag="plug")
    part.hole((0, d, length / 2), "-y", PLUG_ROOM_D, plug - proud - 1.5, note="room for the squashed plug",
              tag="plug room")
    part.clearance((*BLOCK_BOLT, 0), "+z", "M4", length, tag="bolt")
    part.hole((*BLOCK_PIN, 0), "+z", STOP_PIN, length, through=True, note="slides over its dowel", tag="dowel")
    return part


def block_holes(origin: tuple[float, float], angle: float) -> tuple[tuple[float, float], tuple[float, float]]:
    """Screw and dowel positions of a stop block in a plate. `origin` is the middle of its back, `angle` the direction
    it looks."""
    along, out = L.polar(1.0, angle - 90.0), L.polar(1.0, angle)
    def at(a: float, b: float) -> tuple[float, float]:
        return origin[0] + a * along[0] + b * out[0], origin[1] + a * along[1] + b * out[1]
    return at(*BLOCK_BOLT), at(*BLOCK_PIN)


def block_circles(origin: tuple[float, float], angle: float,
                  margin: float = 3.0) -> tuple[tuple[float, float, float], ...]:
    """The part of a plate that covers a stop block."""
    along, out = L.polar(1.0, angle - 90.0), L.polar(1.0, angle)
    r = margin
    return tuple((origin[0] + a * along[0] + b * out[0], origin[1] + a * along[1] + b * out[1], r)
                 for a in (-BLOCK[0] / 2 + r, BLOCK[0] / 2 - r) for b in (r, BLOCK[1] - r - 0.5))


# --- yoke: where its joints are (leg frame) ---------------------------------------------------------------------------
TOP_Z = (L.TOP[0] + L.TOP[1]) / 2
DRIVE_Y = sum(L.DRIVE_PLATE) / 2
REAR_X, FRONT_X = sum(L.REAR_WALL) / 2, sum(L.FRONT_WALL) / 2
TOP_X = (-L.WALL_X, 53.0)                   # rear edge and front edge of the top plate
REAR_JOINT = (-38.0, -19.0, -3.5, 19.0, 34.0)           # z of the screws from the rear wall into the drive plate
REAR_JOINT_PIN = (-28.5, 26.5)
FRONT_JOINT = (-26.0, -10.0, 3.6, 26.0)                 # -3.5, -10 and 3.6: between the screws of an X6
FRONT_JOINT_PIN = (-17.5, 17.5)
TOP_JOINT = (-34.0, -16.0, 16.0, 34.0)      # x of the screws from the drive plate into the top plate
TOP_REAR = (-6.0, 14.0)                     # y of the screws from the rear wall into the top plate
ARM_TOP = (-32.0, -8.0, 16.0, 40.0)         # x of the screws from the arm into the top plate
ARM_REAR = (-39.0, -14.0, 11.0, 32.0)       # z of the screws from the arm into the rear wall
PLUG_A = -70.0  # where the used plug of the pitch drive points, seen from outboard: forward and down
ZERO_D = 6.0
# Where the zero pins sit, about 50 mm from their joints: the farther out, the more exact.
ZERO_ROLL = (48.0, -32.0)                   # seen from the front, from the roll axis: outboard, up
ZERO_THIGH = (44.0, -20.0)                  # in the thigh's frame, beside an X6 at the knee
ZERO_PITCH = L.from_thigh(ZERO_THIGH)       # the same hole in the leg frame, (x, z)
ZERO_KNEE_R = 50.0                          # on the lower link's line, from the knee

# --- cables: threads for the thermistors, the guide on the yoke and the bracket on the hip module ---------------------
SENSOR_ROLL = (-42.0, 13.5)  # beside the drives, in the frames of the three plates. Outside an X6 where one can sit
SENSOR_PITCH = (-33.0, -33.0)
SENSOR_KNEE = (40.0, 5.0)
SADDLE_R, SADDLE_H = 5.2, 11.2              # a bundle of up to 10 mm lies in a saddle; its middle above the plate
GUIDE_START, GUIDE_END = (-20.0, 29.5), (10.0, -18.0)   # ends of the guide on the top plate, x and y in the leg frame
GUIDE_TURN, GUIDE_BEND = -20.0, 28.0        # direction in which the cable leaves it, 0 is forward; radius of its bend
GUIDE_BOLTS = ((-20.0, 18.5), (0.7, -14.6))
BRACKET_H = 24.0                            # the middle of the cables in front of the bulkhead
# Where the two cables end that swing with the yoke, seen from the front, from the roll axis: outboard and up. The first
# one comes from above, the second one from below.
BRACKET_KNEE, BRACKET_PITCH = (24.5, 14.0), (-7.0, -32.0)
BRACKET_FIELD = -45.2                       # middle of the two lever connectors on it
BRACKET_BOLT = (-31.0, 22.5)
BRACKET_AIR = 1.3                           # between the trunnion that turns and the printed lid over it
SADDLE_L = 14.0                             # length of a saddle on the bracket
TIE_HOLE = (-43.0, 28.5)                    # in the roll plate, for a tie round the cable of the roll drive

# --- roll stops: a nose of the rear wall swings between two blocks on the roll plate ----------------------------------
# It points to the spine. In each block lies a piece of the same urethane rod, along the roll axis. A pad on the nose
# makes it as wide as the rod is long. Angles as seen from the front, about the roll axis.
NOSE_HALF, NOSE_R, NOSE_A = 6.5, 44.5, 174.5
PAD_R, PAD_T, PAD_BOLTS = 27.0, 6.0, (31.0, 40.0)
PAD_LOW, PAD_STEP = 3.4, 35.6               # thinner up to this radius: an X6 at the hip pitch slides in past it
ROLL_LEVER, ROLL_ROD_L = 40.0, 13.0         # where the rod lies, and how long it is
ROLL_BLOCK = (8.5, 9.5, 26.0, 14.0)         # half width to and from the roll axis, depth, height above the roll plate
ROLL_BOLTS, ROLL_PIN = ((-3.5, 5.0), (3.5, 14.0)), (4.0, 5.0)
ROLL_RECESS = 6.3                           # half width of the room for the squashed rod


def roll_end(end: str) -> tuple[float, float]:
    """(angle at which the metal meets, degrees of give before) of a roll stop. end: "out" (foot outward) or "in"."""
    low, high = L.limits("roll")
    touch, hard = high if end == "out" else low
    return hard, abs(hard - touch)


def roll_proud(end: str) -> float:
    """How far the lying rod stands out so that the nose touches it at the right angle."""
    r, give = PLUG_D / 2 + NOSE_HALF, math.radians(roll_end(end)[1])
    return r - (r - ROLL_LEVER * math.sin(give)) / math.cos(give)


def roll_block_loc(end: str) -> cq.Location:
    """The block's frame in `across`: x along the lever (inward for "out", outward for "in"), y toward the nose, z
    forward."""
    s = 1.0 if end == "out" else -1.0
    a = NOSE_A + roll_end(end)[0]
    e_r, e_t = L.polar(1.0, a), L.polar(1.0, a + 90.0)
    off = s * (NOSE_HALF + ROLL_BLOCK[2])
    at = cq.Vector(ROLL_LEVER * e_r[0] + off * e_t[0], ROLL_LEVER * e_r[1] + off * e_t[1], 0)
    return cq.Location(at, cq.Vector(0, 0, 1), a - s * 90.0 - 90.0)


def _roll_sides(end: str) -> tuple[float, float]:
    inner, outer = ROLL_BLOCK[:2]
    return (-outer, inner) if end == "out" else (-inner, outer)


def _roll_holes(end: str) -> tuple[list[tuple[float, float]], tuple[float, float]]:
    flip = -1.0 if end == "out" else 1.0
    return [(flip * x, y) for x, y in ROLL_BOLTS], (flip * ROLL_PIN[0], ROLL_PIN[1])


@made
def roll_block(end: str) -> Part:
    """A flat part: outline, recess and holes are cut from one side."""
    (x0, x1), depth, height, proud = _roll_sides(end), ROLL_BLOCK[2], ROLL_BLOCK[3], roll_proud(end)
    solid = hull((x0 + 1.5, 1.5, 1.5), (x1 - 1.5, 1.5, 1.5), (x1 - 0.8, depth - 0.8, 0.8), (x0 + 0.8, depth - 0.8, 0.8),
                 height=height)
    w, r = ROLL_RECESS, 3.0
    floor = depth + proud - PLUG_D + 1.2    # a cradle 1.2 mm deep keeps the rod in the middle
    room = hull((-w + r, floor + r, r), (w - r, floor + r, r), (-w + 0.5, depth + 3, 0.5), (w - 0.5, depth + 3, 0.5),
                height=height)
    solid = solid.cut(room).cut(ring(PLUG_D + 0.2, 0, (0, height), (0, depth + proud - PLUG_D / 2)))
    part = Part("TR-L-104" if end == "out" else "TR-L-105", f"Roll stop block, {end}ward", solid, material=ALU,
                process="mill", finish=ANODIZED, stock="14 or 15 mm plate",
                notes=(f"The {PLUG_D:g} mm urethane rod stands out {proud:.2f} mm: recess depth ±0.1.",))
    bolts, dowel = _roll_holes(end)
    for at in bolts:
        part.clearance((*at, height), "-z", "M4", height, head="flat", tag="bolt")
    part.hole((*dowel, height), "-z", STOP_PIN, height, through=True, note="slides over its dowel", tag="dowel")
    return part


def in_across(end: str, point: tuple[float, float]) -> tuple[float, float]:
    """A point of a roll block as seen in `across`."""
    x, y, _ = cq.Vector(*point, 0).transform(cq.Matrix(roll_block_loc(end).wrapped.Transformation())).toTuple()
    return x, y


# --- hip module -------------------------------------------------------------------------------------------------------
SPINE_Z = (-34.0, 34.0)  # the same above and below the roll axis: then the front bulkhead fits both legs
SPINE_X = (L.ROLL_PLATE[1], L.BULKHEAD[0])
SPINE_JOINT = (-27.0, 0.0, 27.0)            # z of the screws from both end plates into the spine
SPINE_PIN = (-13.5, 13.5)
SPINE_Y = sum(L.SPINE) / 2


@made
def spine() -> Part:
    """The plate that bolts to the robot or the stand. Part x is forward, y up, z inboard; z = 0 is the outboard
    face."""
    t = L.SPINE[1] - L.SPINE[0]
    solid = box(SPINE_X, SPINE_Z, (0, t)).edges("|Z").chamfer(1.0)
    for x0, x1 in ((SPINE_X[0] + 15, -31.0), (31.0, SPINE_X[1] - 15)):
        solid = solid.cut(hull(*[(x, z, 4.0) for x in (x0, x1) for z in (SPINE_Z[0] + 11, SPINE_Z[1] - 11)], height=t))
    solid = solid.cut(hull((-7, -23, 4), (7, -23, 4), (-7, 23, 4), (7, 23, 4), height=t))
    part = Part("TR-L-101", "Hip spine", solid, material=ALU, process="mill", finish=ANODIZED, stock="10 mm plate",
                notes=("The face without counterbores bolts to the robot: flat within 0.1 mm.",))
    for x, z in L.INTERFACE:
        part.clearance((x, z, 0), "+z", "M6", t, head="socket", note="to the robot or the stand", tag="interface")
    for x, into in ((SPINE_X[0], "+x"), (SPINE_X[1], "-x")):
        end = "rear" if into == "+x" else "front"
        for z in SPINE_JOINT:
            part.tap((x, z, t / 2), into, "M4", 10.0, note=f"{end} plate", tag=end)
        for z in SPINE_PIN:
            part.hole((x, z, t / 2), into, 4.0, 8.0, fit="H7", note="dowel", tag=f"{end} pin")
    return part


def _spine_side(part: Part, face: float, into: str, *, catch: float = 0.0) -> None:
    """Where an end plate is screwed and pinned to the spine. The screws go in at `face`. catch: so much larger are the
    dowel holes."""
    x = SPINE_Y - L.ROLL_Y
    for z in SPINE_JOINT:
        part.clearance((x, z, face), into, "M4", L.PLATE, note="spine", tag="spine")
    for z in SPINE_PIN:
        part.hole((x, z, face), into, 4.0 + catch, L.PLATE, through=True, fit="" if catch else SLIP, note="dowel",
                  tag="spine pin")


ROLL_TWIST = cq.Location(cq.Vector(), cq.Vector(0, 0, 1), 90.0 + plug_twist("X4"))      # one plug points up


@made
def roll_plate() -> Part:
    """Carries the roll drive, both roll stops and one half of the roll zero hole. Frame `across`; z = 0 touches the
    drive."""
    x_in = L.SPINE[0] - L.ROLL_Y
    parts = [
        hull((0, 0, 30), (x_in + 3, SPINE_Z[1] - 3, 3), (x_in + 3, SPINE_Z[0] + 3, 3)),
        hull((0, 0, 26), (*ZERO_ROLL, 7))
    ]
    for end in ("out", "in"):
        (x0, x1), depth, m = _roll_sides(end), ROLL_BLOCK[2], 2.5
        parts.append(
            hull((0, 0, 22), *[(*in_across(end, at), m)
                               for at in ((x0 + m, m), (x1 - m, m), (x0 + m, depth - m), (x1 - m, depth - m))]))
    solid = plate(parts, L.PLATE)
    part = Part("TR-L-102", "Roll plate", solid, material=ALU, process="mill", finish=ANODIZED, stock="6 mm plate",
                notes=("The face without counterbores carries the drive: flat within 0.05 mm.",))
    housing_mount(part, X4, ROLL_TWIST)
    _spine_side(part, 0.0, "+z")
    for end in ("out", "in"):
        bolts, dowel = _roll_holes(end)
        for at in bolts:
            part.tap((*in_across(end, at), L.PLATE), "-z", "M4", L.PLATE, through=True, note="roll stop", tag="stops")
        part.hole((*in_across(end, dowel), L.PLATE), "-z", 4.0, L.PLATE, through=True, fit="H7", note="roll stop dowel",
                  tag="stops pin")
    part.hole((*ZERO_ROLL, L.PLATE), "-z", ZERO_D, L.PLATE, through=True, fit="H7", note="zero pin", tag="zero")
    sensor(part, SENSOR_ROLL, 0.0, "+z")
    for z in (-TIE_HOLE[1], TIE_HOLE[1]):
        part.hole((TIE_HOLE[0], z, 0), "+z", 4.0, L.PLATE, through=True, note="cable tie", tag="tie")
    seats = []
    for end in ("out", "in"):
        (x0, x1), depth = _roll_sides(end), ROLL_BLOCK[2]
        seats.append(hull(*[(*in_across(end, at), 1.0) for at in ((x0, 0), (x1, 0), (x0, depth), (x1, depth))]))
    lighten(part, "+z", *seats, box((x_in - 1, L.SPINE[1] - L.ROLL_Y + 1), (SPINE_Z[0] - 1, SPINE_Z[1] + 1), (0, 1)))
    return part


@made
def bulkhead() -> Part:
    """Carries the front roll bearing. Frame `across`, z = 0 faces the yoke. The bearing goes in from the front.

    The bearing finds its place on the trunnion, so the two dowels get room."""
    x_in = L.SPINE[0] - L.ROLL_Y
    parts = [hull((0, 0, 22), (x_in + 3, SPINE_Z[1] - 3, 3), (x_in + 3, SPINE_Z[0] + 3, 3))]
    solid = plate(parts, L.PLATE)
    solid = solid.cut(hull((-41, 17, 3), (-41, -17, 3), (-29, 10, 3), (-29, -10, 3), height=L.PLATE))
    part = Part("TR-L-103", "Front bulkhead", solid, material=ALU, process="mill", finish=ANODIZED, stock="6 mm plate")
    bearing_seat(part, (0, 0, L.PLATE), "-z")
    _spine_side(part, L.PLATE, "-z", catch=CATCH)
    for z in (BRACKET_BOLT[1], -BRACKET_BOLT[1]):  # the lower one of the right leg is the upper one of the left leg
        part.tap((BRACKET_BOLT[0], z, L.PLATE), "-z", "M3", L.PLATE, through=True, note="cable bracket", tag="cables")
    lighten(part, "+z")
    return part


# --- yoke: it rolls, and carries the pitch drive and the bearing opposite ---------------------------------------------

def _y(y: float) -> float:
    """From the leg frame's y to part x of a plate that stands across the leg."""
    return y - L.ROLL_Y


EDGE_Y = L.ARM[1]                           # outboard edge of rear wall and top plate: the arm lies against it
# where the thigh meets the rear wall
STOP_Z = -plug_lever(L.limits("pitch")[1][1] - L.limits("pitch")[1][0], PLUG_PROUD, L.WALL_X)


@made
def rear_wall() -> Part:
    """Driven by the roll drive. Frame `across`; z = 0 looks at the roll drive, z = 6 into the yoke."""
    x0, x1, t = _y(L.DRIVE_PLATE[1]) - 3.0, _y(EDGE_Y), L.PLATE
    low, high = STOP_Z - BLOCK[0] / 2 - 0.3, L.TOP[1]
    body = hull((x0 + 3, low + 3, 3), (x1 - 3, low + 3, 3), (x1 - 3, high - 3, 3), (x0 + 3, high - 3, 3))
    beams = hull((0, 0, 21), (x0 + 6, 33, 9), (x0 + 6, -26, 9))
    c, s = L.polar(1.0, NOSE_A)
    corners = [(r, w) for r in (0.0, NOSE_R - 1.0) for w in (1.0 - NOSE_HALF, NOSE_HALF - 1.0)]
    nose = hull(*[(r * c - w * s, r * s + w * c, 1.0) for r, w in corners])
    solid = plate([body, beams, nose], t)
    solid = solid.cut(hull(*[(x, z, 4) for x in (_y(-13.5), _y(10.5)) for z in (-20.0, 29.0)], height=t))
    solid = solid.cut(hull((27.5, 18, 3.5), (27.5, -14, 3.5), (30.5, 21, 3.5), (30.5, -17, 3.5), height=t))
    part = Part("TR-L-201", "Yoke rear wall", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate",
                notes=("The outboard edge carries the outer arm: straight and square within 0.05 mm.",))
    cut_hub_pattern(part, (0, 0), 0.0, 0.0, t)
    for z in REAR_JOINT:
        part.clearance((_y(DRIVE_Y), z, 0), "+z", "M3", t, head="socket", note="drive plate", tag="drive plate")
    for z in REAR_JOINT_PIN:
        part.hole((_y(DRIVE_Y), z, 0), "+z", 3.0, t, through=True, fit=SLIP, note="dowel, drive plate",
                  tag="drive plate pin")
    for y in TOP_REAR:
        part.clearance((_y(y), TOP_Z, 0), "+z", "M3", t, head="socket", note="top plate", tag="top plate")
    for z in ARM_REAR:
        part.tap((x1, z, t / 2), "-x", "M3", THREAD_EDGE, note="outer arm", tag="arm")
    for r in PAD_BOLTS:
        part.tap((*L.polar(r, NOSE_A), t), "-z", "M4", t, through=True, note="stop pad", tag="pad")
    part.hole((*ZERO_ROLL, 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin", tag="zero")
    lighten(part, "+z",                     # stays thick at drive plate, top plate, stop pad, and where the thigh stops
            box((_y(L.DRIVE_PLATE[1]) - 1, _y(L.DRIVE_PLATE[0]) + 1), (low, high), (0, 1)),
            box((x0, x1), (L.TOP[0] - 1, high), (0, 1)),
            hull(*[(*L.polar(r, NOSE_A), NOSE_HALF + 1) for r in (PAD_R + 2, NOSE_R)]),
            box((_y(-13.5), _y(13.5)), (STOP_Z - BLOCK[0] / 2 - 1, STOP_Z + BLOCK[0] / 2 + 1), (0, 1)))
    return part


@made
def stop_pad() -> Part:
    """Lies on the nose of the rear wall. Part x points away from the roll axis; z = 0 touches the wall."""
    solid = box((PAD_R, NOSE_R), (-NOSE_HALF, NOSE_HALF), (0, PAD_T)).edges("|Z").chamfer(1.0)
    solid = solid.cut(box((PAD_R - 1, PAD_STEP), (-NOSE_HALF - 1, NOSE_HALF + 1), (PAD_LOW, PAD_T + 1)))
    part = Part("TR-L-209", "Roll stop pad", solid, material=ALU, process="mill", finish=ANODIZED, stock="6 mm plate")
    for r in PAD_BOLTS:
        top = PAD_LOW if r < PAD_STEP else PAD_T
        part.clearance((r, 0, top), "-z", "M4", top, head="flat", note="rear wall", tag="pad")
    return part


@made
def front_wall() -> Part:
    """Holds the front trunnion. Frame `across`; z = 0 looks into the yoke. Its large hole gives access to the roll
    hub's screws."""
    x1, t = _y(L.DRIVE_PLATE[0]), L.PLATE
    solid = plate([hull((0, 0, 25), (x1 - 4, 34, 4), (x1 - 4, -30, 4))], t)
    solid = solid.cut(hull((29.5, 16, 3.5), (29.5, -14, 3.5), (31.5, 18, 3.5), (31.5, -16, 3.5), height=t))
    part = Part("TR-L-202", "Yoke front wall", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate")
    cut_trunnion_seat(part, (0, 0), t, "-z")
    for z in FRONT_JOINT:
        part.clearance((_y(DRIVE_Y), z, t), "-z", "M3", t, note="drive plate", tag="drive plate")
    for z in FRONT_JOINT_PIN:
        part.hole((_y(DRIVE_Y), z, t), "-z", 3.0, t, through=True, fit=SLIP, note="dowel, drive plate",
                  tag="drive plate pin")
    lighten(part, "+z", ring(FLANGE_D + 1, 0, (0, 1)))
    return part


def pitch_drive_loc(name: str) -> cq.Location:
    """The pitch drive in the leg frame. One plug points forward and down, the other one back and up."""
    c, s = L.polar(1.0, PLUG_A)
    return L.drive_loc((0, L.PITCH_FACE, 0), (0, 1, 0), (c, 0, s), plug_twist(name))


@made
def drive_plate(name: str = "X4") -> Part:
    """Carries the pitch drive. Part x is forward, y up, z inboard; the drive touches z = 6."""
    d, t, w = DRIVES[name], L.PLATE, L.WALL_X
    rim = d.housing_screws.circle / 2 + DRIVE_RIM
    parts = [
        hull((0, 0, rim), (-w + 3, 43, 3), (w - 3, 43, 3)),
        hull((-w + 3, 43, 3), (-w + 3, -42.5, 3), (-w + 9, -42.5, 3), (-w + 9, 43, 3)),
        hull((w - 3, 43, 3), (w - 3, -29, 3), (w - 9, -29, 3), (w - 9, 43, 3)),
        hull((0, 0, rim), (-w + 3, -39, 3), (-w + 3, 0, 3)),
        hull((0, 0, rim), (w - 3, -27, 3), (w - 3, 0, 3)),
        hull((0, 0, rim), (*ZERO_PITCH, 7.0))
    ]
    solid = plate(parts, t)
    if name == "X4":
        for s, low in ((-1, -21), (1, -19)):
            solid = solid.cut(hull((s * 33, 31.5, 3.2), (s * 33, 18, 3.2), (s * 20, 31.5, 3.2), height=t))
            solid = solid.cut(hull((s * 33, -8, 3.2), (s * 33, -19, 3.2), (s * 30, low, 3.2), height=t))
    only = ("Only for a pitch joint with an X6.",) if name == "X6" else ()
    part = Part("TR-L-203" if name == "X4" else "TR-L-204", f"Pitch drive plate {name}", solid, material=HARD_ALU,
                process="mill", finish=ANODIZED, stock="6 mm plate",
                notes=(*only, "The face without counterbores carries the drive: flat within 0.05 mm."))
    housing_mount(part, d, L.leg(L.DRIVE_PLATE[0]).inverse * pitch_drive_loc(name))
    for x, into, joint, pins, end in ((-w, "+x", REAR_JOINT, REAR_JOINT_PIN, "rear"),
                                      (w, "-x", FRONT_JOINT, FRONT_JOINT_PIN, "front")):
        for z in joint:
            part.tap((x, z, t / 2), into, "M3", THREAD_EDGE, note=f"{end} wall", tag=end)
        for z in pins:
            part.hole((x, z, t / 2), into, 3.0, 6.0, fit="H7", note="dowel", tag=f"{end} pin")
    for x in TOP_JOINT:
        part.clearance((x, TOP_Z, t), "-z", "M3", t, note="top plate", tag="top plate")
    part.hole((*ZERO_PITCH, 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin", tag="zero")
    sensor(part, SENSOR_PITCH, t, "-z")
    lighten(part, "-z", box((-w, w), (L.TOP[0] - 1, L.TOP[1]), (0, 1)))
    return part


@made
def top_plate() -> Part:
    """Ties the drive plate, the rear wall and the outer arm together. The thigh meets its lower face at the forward
    stop."""
    x0, x1 = TOP_X
    y0, y1, t = L.DRIVE_PLATE[0], EDGE_Y, L.TOP[1] - L.TOP[0]
    solid = box((x0, x1), (y0, y1), (0, t)).edges("|Z").chamfer(1.0)
    solid = solid.cut(hull(*[(x, y, 4) for x in (-31.5, 17.5) for y in (y0 + 20.0, y1 - 14.0)], height=t))
    part = Part("TR-L-205", "Yoke top plate", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate",
                notes=("The outboard edge carries the outer arm: straight and square within 0.05 mm.",))
    for x in TOP_JOINT:
        part.tap((x, y0, t / 2), "+y", "M3", THREAD_EDGE, note="drive plate", tag="drive plate")
    for y in TOP_REAR:
        part.tap((x0, y, t / 2), "+x", "M3", THREAD_EDGE, note="rear wall", tag="rear")
    for x in ARM_TOP:
        part.tap((x, y1, t / 2), "-y", "M3", THREAD_EDGE, note="outer arm", tag="arm")
    for at in GUIDE_BOLTS:
        part.tap((*at, t), "-z", "M3", t, through=True, note="cable guide", tag="cables")
    lighten(part, "+z", *[box((x - 6, x + 6), (y - 6, y + 6), (0, 1)) for x, y in GUIDE_BOLTS])
    return part


@made
def outer_arm() -> Part:
    """Bearing opposite the pitch drive. Part x is forward, y up, z inboard; every hole is cut from the outboard face z
    = 0."""
    t = L.PLATE
    parts = [
        hull((-46, 40, 4), (46, 40, 4)),
        hull((0, 0, 21), (-46, 40, 4), (28, 40, 4)),
        hull((0, 0, 21), (-46, 40, 4), (-46, -40, 4))
    ]
    solid = plate(parts, t)
    solid = solid.cut(hull((-37.5, 31.5, 3), (-37.5, 8, 3), (-28, 8, 3), (-15.5, 25, 3), (-15.5, 31.5, 3), height=t))
    solid = solid.cut(hull((-38, -3, 3), (-38, -23, 3), (-27.5, -3, 3), (-25.5, -13, 3), height=t))
    solid = solid.cut(hull((-6.5, 31.5, 3), (13, 31.5, 3), (0, 27.5, 3), (6, 27.5, 3), height=t))
    part = Part("TR-L-210", "Yoke outer arm", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate")
    bearing_seat(part, (0, 0, 0), "+z")
    for x in ARM_TOP:
        part.clearance((x, TOP_Z, 0), "+z", "M3", t, note="top plate", tag="top plate")
    for z in ARM_REAR:
        part.clearance((REAR_X, z, 0), "+z", "M3", t, note="rear wall", tag="rear wall")
    lighten(part, "-z")
    return part


# --- upper link: where the four stop blocks sit. They also hold its two plates apart ----------------------------------
LINK_REAR, LINK_FRONT = 13.0, 12.0          # half widths of the lower link where it meets the knee stops
# from the joint to the faces that meet
STOP_FACE = {"back": L.WALL_X, "front": L.TOP[0], "bent": LINK_REAR, "straight": LINK_FRONT}


def thigh_block(which: str) -> tuple[tuple[float, float], float, float]:
    """Back middle, viewing direction and plug height of a stop block, in the thigh's frame (along the thigh, forward).

    "back" and "front" end the pitch swing, at the rear wall and under the top plate. "bent" and "straight" end the
    knee's. Each is placed so that its face lies flat on its counterpart at the joint's hard angle.
    """
    proud = PLUG_PROUD_SHORT if which == "straight" else PLUG_PROUD
    kind, end = {"back": ("pitch", 1), "front": ("pitch", 0), "bent": ("flexion", 1), "straight": ("flexion", 0)}[which]
    touch, hard = L.limits(kind)[end]
    r, deep = plug_lever(abs(hard - touch), proud, STOP_FACE[which]), BLOCK[1]
    if kind == "pitch":                     # points in the leg frame at that angle, then turned back into the thigh
        at, look = ((-L.WALL_X + deep, -r), 180.0) if which == "back" else ((r, L.TOP[0] - deep), 90.0)
        turn = -(L.THIGH_A - hard)
        base = (0.0, 0.0)
    else:                                   # points in the lower link's frame
        at, look = ((r, -LINK_REAR - deep), 90.0) if which == "bent" else ((r, LINK_FRONT + deep), -90.0)
        turn = L.SHANK_A - hard - L.THIGH_A
        base = (L.THIGH_L, 0.0)
    c, s = L.polar(1.0, turn)
    return (base[0] + c * at[0] - s * at[1], base[1] + s * at[0] + c * at[1]), look + turn, proud


def zero_knee() -> tuple[float, float]:
    """The knee's zero hole in the thigh's frame."""
    x, y = L.polar(ZERO_KNEE_R, L.SHANK_A - L.THIGH_A)
    return L.THIGH_L + x, y


BLOCKS = ("back", "front", "bent", "straight")
KNEE_RING, CRANK_RING = 21.0, 23.5          # outline of the plates round the bearings of the knee and of the crank
DRIVE_RIM = 5.8                             # from the circle of a drive's screws to the edge of the plate
THIGH_RIM = 4.0
# Two screws hold the front guard and the rear strip. In the thigh's frame, clear of an X6.
GUARD_BOLTS = ((54.5, -33.5), (135.0, -7.0))


def knee_drive_loc(name: str) -> cq.Location:
    """The knee drive in the leg frame. One plug points to the hip, the other to the knee."""
    x, z = L.AXIS_K
    return L.drive_loc((x, L.KNEE_FACE, z), (0, -1, 0), (-x, 0, -z), plug_twist(name))


def _thigh_outline(station: float) -> list[cq.Workplane]:
    """The parts of the outline that both plates share. `station`: radius around the knee drive's axis."""
    u, knee = L.AXIS_U, L.THIGH_L
    back, front, bent, straight = (block_circles(*thigh_block(w)[:2]) for w in BLOCKS)
    # wide all the way: a sideways push on the foot bends the two plates in opposite directions, each in its own plane
    return [
        hull((0, 0, 25), (u, 0, station)),
        hull((0, 0, 25), *back),
        hull((0, 0, 25), *front),
        hull((u, 0, station), (knee, 0, KNEE_RING)),
        hull((knee, -6, 13), *bent, (u + 25, -8, 8)),
        hull((knee, 0, KNEE_RING), *straight),
        # an ear for the guard's screw, so its hole weakens nothing
        hull((*GUARD_BOLTS[0], 6.0), (GUARD_BOLTS[0][0] - 9, -17, 8), (GUARD_BOLTS[0][0] + 14, -17, 8)),
    ]


def _block_seats() -> list[cq.Workplane]:
    """What stays thick on both plates: where the stop blocks press, and the rear edge around the guard's screw, which
    is highly loaded."""
    (u, n), _ = GUARD_BOLTS
    seats = [hull(*[(x, y, r + 0.7) for x, y, r in block_circles(*thigh_block(w)[:2])]) for w in BLOCKS]
    return [*seats, hull((u - 10, n + 6, 8), (u, n + 5, 9), (L.AXIS_U - 14, -24, 6))]


def _thigh_common(part: Part, *, bolts: str) -> None:
    """Screws and dowels of the four stop blocks. The dowels sit tight in the outer plate. The inner plate, which has
    the threads, finds its place on the knee axle and the crank, so there they get room."""
    face, into = (0.0, "+z")
    for which in BLOCKS:
        origin, angle, _ = thigh_block(which)
        at, dowel = block_holes(origin, angle)
        if bolts == "tap":
            part.tap((*at, face), into, "M4", L.PLATE, through=True, note="stop block", tag=f"block {which}")
        else:
            part.clearance((*at, face), into, "M4", L.PLATE, note="stop block", tag=f"block {which}")
        room = {"d": 4.0 + CATCH} if bolts == "tap" else {"d": 4.0, "fit": "H7"}
        part.hole((*dowel, face), into, depth=L.PLATE, through=True, note="dowel, stop block", tag=f"block {which} pin",
                  **room)
    for at in GUARD_BOLTS:
        if bolts == "tap":
            part.tap((*at, face), into, "M4", L.PLATE, through=True, note="guard", tag="guards")
        else:
            part.clearance((*at, face), into, "M4", L.PLATE, note="guard", tag="guards")


@made
def thigh_outer(name: str = "X4") -> Part:
    """Outer plate of the upper link; it carries the knee drive. Part x runs hip to knee, y forward, z inboard; z = 0 is
    the outside."""
    d, t = DRIVES[name], L.PLATE
    parts = [*_thigh_outline(d.housing_screws.circle / 2 + DRIVE_RIM), hull((L.THIGH_L, 0, 14), (*zero_knee(), 7.0))]
    solid = plate(parts, t)
    only = ("Only for a knee with an X6.",) if name == "X6" else ()
    part = Part("TR-L-301" if name == "X4" else "TR-L-305", f"Upper link outer plate {name}", solid, material=HARD_ALU,
                process="mill", finish=ANODIZED, stock="6 mm plate",
                notes=(*only, "The outside carries the drive: flat within 0.05 mm.",
                       f"Knee bore {L.THIGH_L - L.AXIS_U:g} ±0.02 from the middle of the drive's dowels."))
    cut_trunnion_seat(part, (0, 0), 0.0, "+z")
    housing_mount(part, d, L.thigh(L.THIGH_OUT[0]).inverse * knee_drive_loc(name))
    bearing_seat(part, (L.THIGH_L, 0, t), "-z", "knee bearing")
    _thigh_common(part, bolts="clearance")
    part.hole((*ZERO_THIGH, 0), "+z", ZERO_D + 1.0, t, through=True, note="zero pin passes", tag="zero pitch")
    part.hole((*zero_knee(), 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin, knee", tag="zero knee")
    sensor(part, SENSOR_KNEE, 0.0, "+z")
    lighten(part, "+z", *_block_seats(), rim=THIGH_RIM)
    return part


THIGH_HUB_TURN = 0.0


@made
def thigh_inner() -> Part:
    """Inner plate of the upper link; the pitch drive turns it. Part x runs hip to knee, y forward, z inboard; z = 0 is
    the inside."""
    t, u = L.PLATE, L.AXIS_U
    solid = plate(_thigh_outline(CRANK_RING), t)
    part = Part("TR-L-302", "Upper link inner plate", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate", notes=(f"The two bearing bores {L.THIGH_L - L.AXIS_U:g} ±0.02 from each other.",))
    cut_hub_pattern(part, (0, 0), THIGH_HUB_TURN, 0.0, t, into="+z")
    bearing_seat(part, (u, 0, 0), "+z", "crank bearing")
    bearing_seat(part, (L.THIGH_L, 0, 0), "+z", "knee bearing")
    _thigh_common(part, bolts="tap")
    part.hole((*ZERO_THIGH, 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin, pitch", tag="zero pitch")
    lighten(part, "-z", *_block_seats(), rim=THIGH_RIM)
    return part


# --- knee crank: two halves that hold the rod's pin at both ends ------------------------------------------------------
PIN_D, PIN_L, LINK_PIN_L = 6.0, 20.0, 16.0  # one in the crank, a shorter one in the lower link
PIN_DEEP = PIN_L / 2 - L.ROD_HALF + 0.2     # the pin sits in a blind hole at each end, so it has nowhere to go
CORE_R, CORE_PINS_R = 9.5, 6.3
CRANK_HUB_TURN = 49.0 - 90.0                # turns the hub pattern so that no screw head lies where the rod passes
CRANK_SKIP = (0, 5)                         # these two of the six screws would be in the rod's way: left out
CRANK_UNDER_HEAD = 2.3


def _rod_relief(z: tuple[float, float]) -> cq.Workplane:
    """The thick end of the rod's upper end passes here when the knee is almost straight. In the crank's frame."""
    hard = L.limits("flexion")[0][1]
    spots = []
    for angle, s in ((hard, 24.0), (hard, 31.0), (hard + 16.0, 24.0)):
        a = -90.0 + angle
        dx, dy = L.polar(s, a)
        spots.append((L.CRANK_R + dx, dy, 7.6))
    return hull(*spots, start=z[0], height=z[1] - z[0])


@made
def crank_hub() -> Part:
    """Half of the drive crank that sits on the knee drive. Part x points to the rod's pin, z inboard, z = 0 touches the
    hub disc."""
    t, core = L.CRANK_HUB[0] - L.CRANK_HUB[1], 2 * L.ROD_HALF
    solid = plate([hull((0, 0, X4.hub_d / 2 - 0.25)), hull((0, 0, 11), (L.CRANK_R, 0, 9))], t, 4.0)
    solid = solid.union(ring(2 * CORE_R, 0, (t - 1, t + core))).cut(_rod_relief((t - 1.5, t + core)))
    solid = solid.union(ring(2 * CORE_R, 0, (t - 1, t + core)))
    part = Part("TR-L-401", "Crank, hub half", solid, material=HARD_ALU, process="mill", finish=RAW,
                stock="20 mm plate", notes=(f"Pin hole {L.CRANK_R:g} ±0.02 from the dowels' center.",))
    for n, a in enumerate(HUB_SCREWS):
        if n not in CRANK_SKIP:
            part.clearance((*L.polar(HUB_CIRCLE, a + CRANK_HUB_TURN), t), "-z", "M3", t, head="socket",
                           head_depth=t - CRANK_UNDER_HEAD, note="hub screw", tag="hub")
    for a in HUB_PINS:
        at = L.polar(HUB_CIRCLE, a + CRANK_HUB_TURN)
        part.hole((*at, 0), "+z", 3.0, t - 0.4, fit="H7", note="hub dowel", tag="hub pin")
        part.hole((*at, 0), "+z", 1.6, t, through=True, note="to push the dowel out")
    part.hole((L.CRANK_R, 0, t), "-z", PIN_D, PIN_DEEP, fit=HAND, note="rod pin, flat bottom", tag="pin")
    part.hole((L.CRANK_R, 0, t), "-z", 3.0, t, through=True, note="to push the pin out")
    part.tap((0, 0, t + core), "-z", "M5", 12.0, note="other half", tag="core")
    for n in range(3):
        part.hole((*L.polar(CORE_PINS_R, 60 + 120 * n), t + core), "-z", 4.0, 5.5, fit="H7", note="dowel, other half",
                  tag="core pin")
    return part


@made
def crank_bearing() -> Part:
    """Half of the drive crank with the journal for the bearing in the inner plate. z = 0 faces the rod."""
    thick, thin, shoulder = -(L.CRANK_BEARING[1] - L.CRANK_BEARING[0]), 4.0, L.BEARING_IN - L.ROD_HALF
    end = shoulder + BRG_W
    solid = plate([hull((0, 0, 13), (L.CRANK_R, 0, 9))], thick, 4.0)
    solid = solid.cut(ring(35.6, 0, (thin, thick + 1))).union(ring(24, 0, (thin - 1, shoulder))).union(
        ring(JOURNAL_D, 0, (thin - 1, end)))
    solid = solid.faces(">Z").edges().chamfer(0.5).cut(_rod_relief((-1.0, 1.0)))
    part = Part("TR-L-402", "Crank, bearing half", solid, material=HARD_ALU, process="mill", finish=RAW,
                stock="12 mm plate",
                notes=(f"Journal Ø{JOURNAL_D:g} g6, square to the flat face within 0.02 mm.",
                       f"Pin hole {L.CRANK_R:g} ±0.02 from the journal."))
    part.clearance((0, 0, end), "-z", "M5", end, head="socket", head_depth=end - 6.0, note="other half", tag="core")
    for n in range(3):
        part.hole((*L.polar(CORE_PINS_R, 60 + 120 * n), 0), "+z", 4.0, 5.0, fit=HAND, note="dowel, other half",
                  tag="core pin")
    part.hole((L.CRANK_R, 0, 0), "+z", PIN_D, PIN_DEEP, fit=SLIP, note="rod pin, flat bottom", tag="pin")
    part.hole((L.CRANK_R, 0, 0), "+z", 3.0, thick, through=True, note="to push the pin out")
    return part


# --- rod --------------------------------------------------------------------------------------------------------------
# Female rod end M6, DIN ISO 12240-4 series E: SKF SI 6 E and SIL 6 E (left-hand). Bore 6, ball 6 wide, head 4.5 thick
# and 22 mm at most, 30 mm from the ball to the end, static rating 8.15 kN (SKF). Shank 10 mm as INA gives it for the
# same size. Collar: not verified.
END = {
    "bore": 6.0, "ball": 6.0, "head_t": 4.5, "head_d": 22.0, "h": 30.0, "shank_d": 10.0, "collar_d": 13.0,
    "collar": 6.0, "thread": 11.0, "across": 11.0, "static_n": 8150.0, "tilt_deg": 13.0, "mass": 0.022
}
JAM_T = 3.2                                 # thin nut ISO 4035
STUD_IN = 10.0                              # how deep the stud sits in each rod end


@made
def rod_stud() -> Part:
    """Joins the two rod ends. Right-hand thread at one end and left-hand at the other: turning it changes the
    length."""
    free = L.ROD_L - 2 * END["h"]
    length = free + 2 * STUD_IN
    middle = free - 2 * JAM_T - 2.0         # what is left between the nuts for a wrench
    solid = ring(6.0, 0, (0, length)).faces("<Z or >Z").edges().chamfer(0.6)
    hexagon = cq.Workplane("XY").workplane(offset=(length - middle) / 2).polygon(
        6, 8.0 / math.cos(math.pi / 6)).extrude(middle)
    part = Part("TR-L-403", "Rod stud", solid.union(hexagon), material=STEEL, process="turn",
                finish="black oxide or zinc plated", stock="8 mm hexagon bar",
                notes=("Quenched and tempered to 28 to 34 HRC (as 42CrMo4 +QT, like class 8.8 or better).",
                       f"M6 × 1 right-hand, {(length - middle) / 2:g} mm long, at the end marked with a groove; "
                       "M6 × 1 LEFT-HAND at the other end. 6g both."))
    part.solid = part.solid.cut(
        ring(8.0 / math.cos(math.pi / 6) + 1, 7.0, ((length - middle) / 2 + 1.0, (length - middle) / 2 + 2.0)))
    return part


@made
def ball_spacer() -> Part:
    """Keeps a rod end's ball in the middle of its fork. Carries no load."""
    gap = L.ROD_HALF - END["ball"] / 2 - 0.15
    part = Part("TR-L-404", "Ball spacer", ring(10.0, 6.3, (0, gap)), material=NYLON, process="print", quantity=4,
                finish="as printed")
    return part


# --- lower link: two plates, mirror images of each other, with a flat core between them -------------------------------
LINK_T = L.LINK_OUT[0] - L.LINK_OUT[1]
AXLE_D = 20.0
SHIM_T, SHIMS = 0.5, 3                      # stock shims fill the gap between each plate and its bearing
ANKLE_PIN_D, ANKLE_PIN_L = 8.0, 16.0
SPRING_X = 15.0                             # the two ankle springs stand this far before and behind the ankle
ANKLE_FLOOR = 10.0                          # from the ankle down to the foot's floor, which the plates meet at the stop
ANKLE_STOP = L.ROBOT["geometry"]["foot"]["ankle_range_deg"][1]
TOE = 25.0                                  # half length of the T at the ankle
# A stock spring, DIN 2098 1.25 x 10 x 29.5: 4.51 N/mm, shortest working length 10.8 mm (RS PRO data sheet)
SPRING = {"wire": 1.25, "mean_d": 10.0, "active": 5.5, "free": 29.5, "shortest": 10.8, "rate": 4.51}
SPRING_LONG = 20.0                          # length at the zero pose
SPRING_FOOT = -ANKLE_FLOOR - 1.5            # height of its lower end above the ankle


def to_shank(point: tuple[float, float]) -> tuple[float, float]:
    """A point near the ankle, (forward, up) from the ankle at the zero pose, in the lower link's frame."""
    c, s = L.polar(1.0, -L.SHANK_A)
    return L.SHANK_L + c * point[0] - s * point[1], s * point[0] + c * point[1]


KNEE_PIN = L.polar(L.CRANK_R, L.CRANK_A - L.SHANK_A)
CORE_RING, CORE_WALL = 13.0, 2.6            # radius round the knee axle; width of the two walls along the edges
CORE_PROUD = 0.3                            # the core stands out between the plates, so the knee stops meet it alone
SPRING_BAR_AT = ((-14.0, 13.5), (8.5, 16.5))            # two of the core's screws, forward and up from the ankle
CORE_BOLTS = ((22.0, 6.5), (22.0, -7.5), (41.0, 6.5), (41.0, -7.5),     # round the place where the knee stops press
              (72.0, 5.4), (93.0, -6.8), (114.0, 3.7), (135.0, -6.5), *(to_shank(at) for at in SPRING_BAR_AT))


def _shank_outline(inside: float = 0.0) -> list[cq.Workplane]:
    """The straight part of the lower link: block and what leads down to the ankle. inside: how much smaller than the
    core."""
    r = 1.0 - inside
    corners = [(x, y, r) for x in (17, 56) for y in (-LINK_REAR + 1, LINK_FRONT - 1)]
    return [hull(*corners), hull(*corners[2:], (*to_shank((9, 14)), 10 - inside))]


@made
def link_plate(which: str) -> Part:
    """One side of the lower link. Part x runs knee to ankle, y forward, z inboard. The other plate is its mirror image.
    Rod pin and ankle pin sit tight in the outer plate, which is on the table first."""
    outer, t = which == "outer", LINK_T

    def edge(s: int, d: float, up: float) -> tuple[float, float]:
        """d along one half of the T from the ankle's foot point, `up` above it. It lies on the floor at the stop."""
        n = L.polar(1.0, -90 + s * ANKLE_STOP)
        e = (-n[1] * s, n[0] * s)
        return ANKLE_FLOOR * n[0] + d * e[0] - up * n[0], ANKLE_FLOOR * n[1] + d * e[1] - up * n[1]
    corners = (5.0, 1.5), (TOE - 2.0, 1.5), (TOE - 2.0, 8.5)
    toe = [hull(*[(*to_shank(edge(s, *at)), 1.5) for at in corners], (*to_shank((0, 0)), 8.5)) for s in (-1, 1)]
    parts = [
        hull((0, 0, 15), (*KNEE_PIN, 8.5)),
        hull((0, 0, 14), (18, -LINK_REAR + 2, 1.5), (18, LINK_FRONT - 2, 1.5)), *_shank_outline(CORE_PROUD), *toe,
        hull((*to_shank((9, 14)), 9.7), (*to_shank(SPRING_BAR_AT[0]), 7.0), (*to_shank((-19, 12)), 6.0))
    ]
    solid = plate(parts, t, 4.0)
    out, into, inside, back = (0.0, "+z", t, "-z") if outer else (t, "-z", 0.0, "+z")
    twin = "TR-L-502" if outer else "TR-L-501, but with other fits for the two pins"
    part = Part("TR-L-501" if outer else "TR-L-502", f"Lower link {which} plate", solid, material=HARD_ALU,
                process="mill", finish=ANODIZED, stock=f"{LINK_T:g} mm plate",
                notes=(f"Mirror image of {twin}.", f"Rod pin hole {L.CRANK_R:g} ±0.02 from the knee bore.",
                       f"Ankle hole {L.SHANK_L:.2f} ±0.03 from the knee bore."))
    part.hole((0, 0, out), into, AXLE_D, t, through=True, fit="H7", note="knee axle", tag="axle")
    part.hole((*KNEE_PIN, inside), back, PIN_D, LINK_PIN_L / 2 - L.LINK_OUT[1] + 0.2, fit="H7" if outer else SLIP,
              note="rod pin, flat bottom", tag="pin")
    part.hole((*KNEE_PIN, inside), back, 3.0, t, through=True, note="to push the pin out")
    part.hole((L.SHANK_L, 0, inside), back, ANKLE_PIN_D, ANKLE_PIN_L / 2 - L.LINK_OUT[1] + 0.2,
              fit="H7" if outer else LOOSE, note="ankle pin, flat bottom", tag="ankle")
    part.hole((L.SHANK_L, 0, inside), back, 4.0, t, through=True, note="to push the pin out")
    for at in CORE_BOLTS:
        part.clearance((*at, out), into, "M4", t, head="flat", note="core", tag="core")
    part.hole((ZERO_KNEE_R, 0, out), into, ZERO_D, t, through=True, fit="H7", note="zero pin, knee", tag="zero knee")
    # windows only between block and ankle: at the ankle the insides of the plates guide the foot and the springs
    lighten(part, "+z", box((-60, 57), (-60, 60), (0, 1)), box((151, 260), (-90, 60), (0, 1)), floor=0.0, rim=4.0,
            corner=4.0, smallest=60.0)
    return part


def _spring_bar() -> tuple[list[cq.Workplane], list[cq.Workplane]]:
    """The core's lower end, which holds both ankle springs down: what to add and what to cut, x forward and y up from
    the ankle.

    Each spring sits in a notch, and the two plates keep it from slipping out sideways."""
    top = SPRING_FOOT + SPRING_LONG
    half, wall = (SPRING["mean_d"] + SPRING["wire"] + 0.5) / 2, 1.25
    parts = [hull((-19, 12.5, 5.5), (-10, 14.5, 4.5)), hull((-10, 14.5, 4.5), (8.5, 16.5, 5.5), (16, 14.0, 4.5))]
    for s in (-1, 1):                       # the walls beside each notch
        parts += [hull((x, 7.75, wall), (x, 13.0, wall))
                  for x in (s * SPRING_X + d * (half + wall) for d in (-1, 1))]
    # room for the foot's lug, and no thin tips beside it
    notches = [ring(2 * 10.2, 0, (0, 1)), box((-10, 10), (0, 7.4), (0, 1))]
    for x in (-SPRING_X, SPRING_X):         # relieved corners, so the end of the spring lies flat
        notches += [box((x - half, x + half), (top - 20, top), (0, 1)),
                    *[ring(3.2, 0, (0, 1), (x + d * (half - 1.6), top)) for d in (-1, 1)]]
    return parts, notches


@made
def link_core() -> Part:
    """Everything between the lower link's plates: a ring round the knee axle, the block that meets both knee stops, two
    walls that make the link a closed box, and the bar above the ankle springs. A flat part, all of it cut from one
    side. Frame as the plates."""
    t = 2 * L.ROD_HALF
    def low(body: cq.Workplane) -> cq.Workplane:            # from the ankle's frame into this one
        return body.rotate((0, 0, 0), (0, 0, 1), -L.SHANK_A).translate((L.SHANK_L, 0, 0))
    bar, notches = ([low(b) for b in bodies] for bodies in _spring_bar())
    outline = plate(
        [hull((0, 0, CORE_RING), (17, -LINK_REAR + 2, 2), (17, LINK_FRONT - 2, 2)), *_shank_outline(), *bar], 1.0, 3.2)
    behind_stops = [box((26, 48), (-LINK_REAR, -9), (0, 1)), box((16, 39), (8, LINK_FRONT), (0, 1))]
    keep = [hull((0, 0, CORE_RING)), hull((ZERO_KNEE_R, 0, 6.3)), *bar, *[hull((x, y, 4.7)) for x, y in CORE_BOLTS],
            *behind_stops]
    windows = open_areas(outline.faces("<Z").val(), keep, CORE_WALL, CORNER, 40.0)
    flat = less(outline, [*(stretched(a, 1.0) for a in windows), *notches])
    solid = stretched(max(flat.faces("<Z").vals(), key=lambda f: f.Area()), t)
    part = Part("TR-L-503", "Lower link core", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="12 mm plate",
                notes=("Thickness 12 +0/-0.05 mm, both faces parallel within 0.02 mm.",
                       "M4 threads: right through, or 6 mm deep from each side.",
                       f"Inner corners: radius {CORNER:g} mm. Four small round corners above the ankle: drilled Ø3.2."))
    part.hole((0, 0, t), "-z", AXLE_D + 0.3, t, through=True, note="knee axle passes", tag="axle")
    for at in CORE_BOLTS:
        part.tap((*at, t), "-z", "M4", t, through=True, note="plates, from both sides", tag="core")
    part.hole((ZERO_KNEE_R, 0, t), "-z", ZERO_D + 0.6, t, through=True, note="zero pin passes", tag="zero knee")
    return part


@made
def knee_axle() -> Part:
    """Turns with the lower link inside the two knee bearings. z = 0 is the inner side of its collar, the body points to
    +z."""
    collar, long = 3.0, 2 * (L.BEARING_IN + BRG_W) - 0.4
    solid = join(ring(24.0, 0, (-collar, 0)), ring(AXLE_D, 0, (0, long))).faces("<Z or >Z").edges().chamfer(0.5)
    part = Part("TR-L-504", "Knee axle", solid, material=HARD_ALU, process="turn", finish=RAW, stock="25 mm round bar",
                notes=(f"Collar Ø24 × {collar:g}, body Ø{AXLE_D:g} h6 × {long:g} long.",))
    part.tap((0, 0, long), "-z", "M8", 15.0, note="clamping screw", tag="clamp")
    part.hole((0, 0, -collar), "+z", 12.0, collar + long - 16.0 - 2.5, note="saves weight", tag="bore")
    return part


# --- foot: x forward, y outboard, z up from the ankle -----------------------------------------------------------------
# From top to bottom: core on the ankle pin, load cell or dummy disc in its pocket, carrier plate, sole. The carrier
# hangs on two screws with disc springs and is held sideways by two dowels, so the whole weight goes through the load
# cell's button.
CORE = (-ANKLE_FLOOR, -ANKLE_FLOOR - 8.0)   # upper and lower face of the core
CORE_HALF, CORE_X = 12.0, 21.0              # a stadium: half width, and where its two round ends sit
CELL_D, CELL_H, CELL_POCKET = 20.6, 5.5, 5.0  # TE FX29: 19.7 mm wide, 4.95 to 5.45 high, depending on the source
FLOAT = CELL_H - CELL_POCKET                # air between core and carrier: only the load cell joins them
CARRIER = (CORE[1] - FLOAT, CORE[1] - FLOAT - 4.0)
CARRIER_HALF = 19.5
FOOT_SCREW_X, FOOT_PIN = 28.0, (15.0, 7.5)
BUSH = (8.0, 10.0, 10.0)                    # ankle bushing: bore, outside, length
BUSH_MPA = 250.0                            # static limit of PTFE composite bushings (SKF)
DISC_SPRING = {"outside": 8.0, "inside": 4.2, "thick": 0.4, "free": 0.6, "flat_n": 210.0}  # DIN EN 16983, 8 x 4.2 x 0.4


@made
def foot_core() -> Part:
    top, low = CORE
    solid = hull((CORE_X, 0, CORE_HALF), (-CORE_X, 0, CORE_HALF), start=low, height=top - low)
    w = L.ROD_HALF - 0.2
    lug = hull((0, 0, 8.5), (-7.5, top - 1, 1.0), (7.5, top - 1, 1.0), start=-w, height=2 * w)
    solid = solid.union(cq.Workplane(obj=lug.val().rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)))
    # the load cell's cable leaves here
    slot = box((-2.0, 2.0), (0, 40), (low - 1, low + 3.0)).rotate((0, 0, 0), (0, 0, 1), 60.0)
    part = Part("TR-L-601", "Foot core", solid.cut(slot), material=ALU, process="mill", finish=ANODIZED,
                stock="30 mm × 25 mm bar")
    part.hole((0, w, 0), "-y", BUSH[1], 2 * w, through=True, fit="H7", note="ankle bushing", tag="ankle")
    part.hole((0, 0, low), "+z", CELL_D, CELL_POCKET, note="load cell or dummy disc", tag="cell")
    for s in (-1, 1):
        part.hole((s * SPRING_X, 0, top), "-z", SPRING["mean_d"] + SPRING["wire"] + 0.6, 1.5, note="spring seat",
                  tag="spring")
        part.clearance((s * FOOT_SCREW_X, 0, top), "-z", "M4", top - low, note="carrier screw", tag="screw")
        part.hole((s * FOOT_PIN[0], s * FOOT_PIN[1], low), "+z", 4.0, 5.0, fit="H7", note="dowel", tag="pin")
    return part


@made
def carrier() -> Part:
    """Aluminium plate inside the sole. The load cell's button rests on its middle."""
    top, low = CARRIER
    half = L.SOLE_STRAIGHT / 2
    solid = hull((half, 0, CARRIER_HALF), (-half, 0, CARRIER_HALF), start=low, height=top - low)
    for s in (-1, 1):                       # longer windows where no dowel is
        solid = solid.cut(hull((s * 17.0 - 5, -s * 13.0, 3), (s * 17.0 + 8, -s * 13.0, 3), start=low, height=top - low))
        solid = solid.cut(hull((s * 24.5, s * 12.5, 3), (s * 27, s * 11.5, 3), start=low, height=top - low))
    part = Part("TR-L-602", "Sole carrier", solid, material=ALU, process="mill", finish=ANODIZED, stock="4 mm plate")
    for s in (-1, 1):
        part.clearance((s * FOOT_SCREW_X, 0, low), "+z", "M4", top - low, head="flat", note="to the core", tag="screw")
        part.hole((s * FOOT_PIN[0], s * FOOT_PIN[1], top), "-z", 4.1, top - low, through=True,
                  note="slides on the dowel", tag="pin")
    return part


LIP_T, LIP_IN = 2.5, 3.5                    # the sole's rim grips the carrier like a phone case


@made
def sole() -> Part:
    """The wear part. Outside it is the capsule of the training model, seen from below."""
    half, r, axis = L.SOLE_STRAIGHT / 2, L.SOLE_R, -L.SOLE_DROP
    top, low = CARRIER
    body = cq.Workplane("YZ").workplane(offset=-half).circle(r).extrude(2 * half)
    for s in (-1, 1):       # "XZ" puts the poles of the spheres where they get cut off. A pole leaves a hole in the STL
        body = body.union(cq.Workplane("XZ").sphere(r).translate((s * half, 0, 0)))
    body = body.translate((0, 0, axis)).intersect(box((-60, 60), (-60, 60), (-60, top + LIP_T)))
    room, mouth = CARRIER_HALF + 0.1, CARRIER_HALF - LIP_IN
    body = body.cut(hull((half, 0, room), (-half, 0, room), start=low, height=top - low + 0.05))
    body = body.cut(hull((half, 0, mouth), (-half, 0, mouth), start=low, height=20))
    for s in (-1, 1):
        body = body.cut(ring(10.5, 0, (low - 1.0, low + 1), (s * FOOT_SCREW_X, 0)))
    part = Part("TR-L-603", "Sole", body, material=RUBBER, process="print",
                finish="as printed, vapor smoothed if offered",
                notes=("Wear part: order spares.", "Shore hardness about 88 A."))
    engrave(part, part.number, (-text_width(part.number, 5.0) / 2, -2.5, low), size=5.0)
    return part


@made
def cell_dummy() -> Part:
    """Takes the load cell's place in a leg without one."""
    solid = ring(19.8, 0, (0, CELL_H)).faces("<Z or >Z").edges().chamfer(0.4)
    part = Part("TR-L-604", "Load cell dummy", solid, material=NYLON, process="print", finish="as printed",
                notes=(f"Thickness {CELL_H:g} ±0.15.",))
    engrave(part, ("TR-L", "604"), (-text_width("TR-L", 3.0) / 2, -4.0, CELL_H), size=3.0)
    return part


# --- guards. In the thigh's frame with z = 0 in the leg plane: x hip to knee, y forward, z inboard --------------------
GUARD_R, GUARD_T = 40.8, 2.2                # room for both crank pins with a rod end on them, all the way round
INSIDE, OUTSIDE = 12.3, 14.8                # between the plates, and standing on their front edges


# The front guard's ears reach from here to the plates. The rear strip's tubes fill the middle between them.
EAR = 8.6


def _slab(body: cq.Workplane, z0: float, z1: float) -> cq.Workplane:
    """Stretches a 1 mm high outline."""
    return stretched(body.faces("<Z").val(), z1 - z0, z0)


@made
def front_guard(name: str = "X4", words: bool = True) -> Part:
    """Covers both cranks, the rod and the front of the knee. It goes on from the front, after the leg is closed.

    Its sides end where the plates begin, so the wider outer plate of an X6 needs its own guard. words=False leaves out
    the engraved text, which takes longer than all the rest."""
    u, k, r, t = L.AXIS_U, L.THIGH_L, GUARD_R, GUARD_T
    if words:
        part = copy(front_guard(name, False))
        part.solid = cq.Workplane(obj=part.solid.val().copy())      # guards with shared faces would share their mesh
        wide = text_width("github.com/mesozoic-labs", 3.0)
        def text(p: Part) -> None:
            engrave(p, p.number, (k - 3.0, -2.0, r), size=4.0, below=True)                  # inside
            engrave_credit(p, ((u + k - wide) / 2, -4.1 * 3.0, r + t))  # outside: the leg's largest flat front
        on_side(part, 1, text)
        return part
    outer, inner = hull((u, 0, r + t), (k, 0, r + t)), hull((u, 0, r), (k, 0, r))
    c0, s0 = L.polar(200.0, 160.0)
    c1, s1 = L.polar(200.0, 27.0)
    front = cq.Workplane("XY").polyline(
        [(u, 0), (k, 0), (k + c1, s1), (k + c1, 200), (u + c0, 200), (u + c0, s0)]).close().extrude(1)
    wall = outer.cut(inner).intersect(front)
    solid = _slab(wall, -INSIDE, INSIDE)
    start = (u + (r + t / 2) * math.cos(math.radians(160.0)), (r + t / 2) * math.sin(math.radians(160.0)))
    (u1, n1), (u2, n2) = GUARD_BOLTS
    way = [start, (56.5, 0.0), (u1 + 2.0, n1 + 7.0)]                            # round the zero pin of the pitch joint
    solid = solid.union(
        join(*[hull((*a, t / 2), (*b, t / 2), start=-INSIDE, height=2 * INSIDE) for a, b in zip(way, way[1:])]))
    for sign, part in ((-1, thigh_outer(name)), (1, thigh_inner())):
        plate_face = max((f for f in part.solid.val().Faces() if f.geomType() == "PLANE"), key=lambda f: f.Area())
        grown = cq.Face.makeFromWires(plate_face.outerWire().offset2D(0.6, "arc")[0])
        shadow = cq.Workplane(obj=cq.Solid.extrudeLinear(grown.outerWire(), [], cq.Vector(0, 0, 40))).translate(
            (0, 0, -20))
        side = outer.intersect(front).cut(shadow)
        z0, z1 = sorted((sign * INSIDE, sign * OUTSIDE))
        for piece in side.solids().vals():
            if piece.Volume() > 100.0:
                solid = solid.union(_slab(cq.Workplane(obj=piece), z0, z1))
        ears = join(hull((u1, n1, 4.25), (u1 + 2.0, n1 + 8.0, 2.0)),
                    hull((u2, n2, 4.25), (u2 - 6, r - 0.5, 2), (u2 + 6, r - 0.5, 2)))
        for piece in ears.solids().vals():  # they pass left and right of the rod
            solid = solid.union(_slab(cq.Workplane(obj=piece), *sorted((sign * EAR, sign * INSIDE))))
    for at in GUARD_BOLTS:
        solid = solid.cut(ring(9.5, 0, (-EAR, EAR), at)).cut(ring(4.5, 0, (-20, 20), at))
    return Part("TR-L-701" if name == "X4" else "TR-L-707", f"Front guard {name}", solid, material=NYLON,
                process="print", finish="as printed or dyed black",
                notes=(("Only for a knee with an X6.",) if name == "X6" else ()) + ("Not load-bearing.",))


@made
def rear_strip() -> Part:
    """Closes the back of the upper link between two stop blocks."""
    t = 2.2
    (u1, n1), (u2, n2) = GUARD_BOLTS
    path = [(u1 + 6.2, n1 + 1.4), (74.0, -20.0), (106.0, -20.0), (138.0, -19.0)]
    outer = -10.6                           # it stays clear of the larger hub disc of an X6
    solid = join(*[hull((*a, t / 2), (*b, t / 2), start=outer, height=INSIDE - outer) for a, b in zip(path, path[1:])])
    middle = EAR - 0.1
    for at in GUARD_BOLTS:                  # the ears of the front guard lie beside these tubes
        solid = solid.cut(ring(9.5, 0, (EAR - 0.2, 20), at)).cut(ring(9.5, 0, (-20, 0.2 - EAR), at))
        solid = solid.union(ring(8.5, 0, (-middle, middle), at))
    solid = solid.union(
        hull((u2 - 1.5, -19.0, 1.0), (u2 + 1.5, -19.0, 1.0), (u2, n2, 2.5), start=-middle, height=2 * middle))
    solid = solid.union(hull((u1, n1, t / 2), (u1 + 7.0, n1 + 1.6, t / 2), start=-middle, height=2 * middle))
    for at in GUARD_BOLTS:
        solid = solid.cut(ring(4.5, 0, (-20, 20), at))
    part = Part("TR-L-702", "Rear strip", solid, material=NYLON, process="print", finish="as printed or dyed black",
                notes=("Not load-bearing.",))
    on_side(part, -1, lambda p: engrave(p, p.number,
                                        (90.0 - text_width(p.number, 3.5) / 2, -1.7, 20.0 + t / 2), size=3.5))
    return part


@made
def knee_boot() -> Part:
    """Soft cover of the knee joint, cut flat: wrapped round the knee and closed at the back with hook-and-loop tape."""
    top, low, high = 270.0, 190.0, 150.0
    solid = hull((-top / 2 + 8, high - 8, 8), (top / 2 - 8, high - 8, 8), (-low / 2 + 8, 8, 8), (low / 2 - 8, 8, 8),
                 height=2.0)
    return Part(
        "TR-L-703", "Knee boot", solid, material="neoprene foam with fabric", process="scissors", finish="as cut",
        stock="2 mm wetsuit material",
        notes=(f"Upper edge {top:g} mm, lower edge {low:g} mm, height {high:g} mm: draw it with a ruler.",
               "Worked out from the model, not tried."))


def guide_path() -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
    """Where the bend of the cable guide starts, its middle and its end, x and y in the leg frame. It arrives pointing
    inboard."""
    r = GUIDE_BEND
    c, s = L.polar(1.0, GUIDE_TURN)
    straight = (GUIDE_END[0] - GUIDE_START[0] - r * (s + 1)) / c  # from the end of the bend to the end of the guide
    end = (GUIDE_END[0] - straight * c, GUIDE_END[1] - straight * s)
    start = (GUIDE_START[0], end[1] + r * c)
    middle = (GUIDE_START[0] + r, start[1])
    half = L.polar(r, (180.0 + 270.0 + GUIDE_TURN) / 2)
    return start, (middle[0] + half[0], middle[1] + half[1]), end


def _tie_slot(x: float, z: float, width: float = 3.4, height: float = 2.0) -> cq.Workplane:
    """A slot along y for a 2.5 mm cable tie."""
    return box((x - width / 2, x + width / 2), (-20, 20), (z, z + height))


@made
def cable_guide() -> Part:
    """Channel on the top plate of the yoke. It leads the cable of the knee drive round a bend of 28 mm. x forward, y
    outboard, z = 0 on the plate."""
    start, middle, end = guide_path()
    path = cq.Workplane("XY").moveTo(*GUIDE_START).lineTo(*start).threePointArc(middle, end).lineTo(*GUIDE_END)
    high = SADDLE_H - 1.7
    solid = cq.Workplane("XZ", origin=(*GUIDE_START, 0)).center(0, high / 2).rect(13.0, high).sweep(path)
    solid = solid.cut(cq.Workplane("XZ", origin=(*GUIDE_START, 0)).center(0, SADDLE_H).circle(SADDLE_R).sweep(path))
    # the drive plate stands 2 mm higher than the top plate
    solid = solid.cut(box((-60, 60), (-60, L.DRIVE_PLATE[0] + 0.4), (-1, 2.5)))
    for at, angle, height in ((GUIDE_START, -90.0, 1.6), (GUIDE_END, GUIDE_TURN + 180.0, 2.9)):
        for far in (3.4, 8.2):
            solid = solid.cut(_tie_slot(far, height).rotate((0, 0, 0), (0, 0, 1), angle).translate((*at, 0)))
    part = Part("TR-L-704", "Cable guide", solid, material=NYLON, process="print", finish="as printed",
                notes=("The right leg needs it mirrored.",))
    for x, y in GUIDE_BOLTS:
        part.clearance((x, y, high), "-z", "M3", high, head="socket", head_depth=high - 2.6, note="top plate",
                       tag="guide")
    # the number stands below the bend, square to its middle
    part.solid = part.solid.rotate((0, 0, 0), (0, 0, 1), 55.0)
    x, y = _turned(middle, 55.0)
    engrave(part, part.number, (x + text_width(part.number, 2.8) / 2, y - 1.7, 0), size=2.8, below=True)
    part.solid = part.solid.rotate((0, 0, 0), (0, 0, 1), -55.0)
    return part


def _turned(point: tuple[float, float], degrees: float) -> tuple[float, float]:
    c, s = L.polar(1.0, degrees)
    return c * point[0] - s * point[1], s * point[0] + c * point[1]


@made
def cable_bracket() -> Part:
    """Plate in front of the front bulkhead: here end the cables that swing with the yoke, and here lie the joints JP
    and JN. Frame `across`: x outboard, y up, z forward, z = 0 on the bulkhead."""
    t = 4.0
    bolts = [(BRACKET_BOLT[0], s * BRACKET_BOLT[1]) for s in (1, -1)]
    # middles of the saddles
    knee = BRACKET_KNEE[0], BRACKET_KNEE[1] - SADDLE_L / 2
    pitch = BRACKET_PITCH[0], BRACKET_PITCH[1] + SADDLE_L / 2
    field = box((-55.5, -33.0), (-37.0, 37.0), (0, t)).edges("|Z").fillet(2.0)
    proud = L.FRONT_WALL[1] + L.FLANGE_T + L.JOURNAL_L - L.BULKHEAD[1]  # of the trunnion that turns in the bearing
    lid = proud + BRACKET_AIR + 2.0  # over it: some air, then 2 mm to keep wires out of its bore
    solid = join(field, ring(48.0, 0, (0, lid)), hull((*bolts[0], 6.0), (-14, 14, 8.0), height=t),
                 hull((*bolts[1], 6.0), (*pitch, 7.0), height=t))
    solid = solid.cut(ring(35.0, 0, (-1, proud + BRACKET_AIR)))
    for x, y in (knee, pitch):
        solid = solid.union(box((x - 6.5, x + 6.5), (y - 7, y + 7), (0, BRACKET_H - 1.7)).edges("|Z").fillet(1.5))
    for x, y in (knee, pitch):
        solid = solid.cut(cq.Workplane("XZ", origin=(x, y - 7.5, BRACKET_H)).circle(SADDLE_R).extrude(-15.0))
        for k in (-3.6, 3.6):
            solid = solid.cut(box((x - 10, x + 10), (y + k - 1.7, y + k + 1.7),
                                  (BRACKET_H - SADDLE_R - 4.2, BRACKET_H - SADDLE_R - 2.2)))
    for y in SPINE_JOINT:                   # heads of the bulkhead's screws
        solid = solid.cut(ring(8.6, 0, (-1, t + 1)).translate((SPINE_Y - L.ROLL_Y, y, 0)))
    for x in (-52.8, -43.2, -36.6):
        for y in (-33.6, 33.6) if x != -43.2 else (-33.6, 0.0, 33.6):
            solid = solid.cut(box((x - 1.7, x + 1.7), (y - 1.0, y + 1.0), (-1, t + 1)))
    solid = solid.cut(box((-44.9, -41.5), (-34.6, 34.6), (-1, 1.4)))            # the ties run behind the plate here
    part = Part("TR-L-708", "Cable bracket", solid, material=NYLON, process="print", finish="as printed",
                notes=("The right leg needs it mirrored.",))
    for at in bolts:
        part.clearance((*at, t), "-z", "M3", t, head="flat", note="front bulkhead", tag="bracket")
    engrave(part, part.number, (BRACKET_FIELD - text_width(part.number, 2.5) / 2 + 1.2, 12.0, t), size=2.5)
    return part


@made
def knee_bumper(name: str = "X4") -> Part:
    """Soft cage over the free end of the knee drive, in the drive's frame. It takes the first knock when the robot
    falls on its side."""
    d = DRIVES[name]
    r, back, high = d.body_d / 2, d.back, d.connector_z[1]
    top, thick = high + 9.0, 3.2
    solid = join(ring(2 * (r + thick), 2 * r - 14.0, (-back - 5.0, -back)),
                 ring(2 * (r + thick), 2 * r, (top - 6.0, top)))
    for n in range(8):                      # struts, none of them in front of a plug
        a = d.connector_angles[0] + 45.0 * n
        if n % 4:
            strut = box((r - 1.0, r + thick), (-4, 4), (-back - 1, top - 1)).rotate((0, 0, 0), (0, 0, 1), a)
            solid = solid.union(strut.intersect(ring(2 * (r + thick), 2 * r, (-100, 0))))
    # groove for a 4.8 mm cable tie
    solid = solid.cut(ring(2 * (r + thick) + 1, 2 * (r + thick) - 2.0, (top - 5.5, top - 0.5)))
    only = ("Only for a knee with an X6.",) if name == "X6" else ()
    part = Part("TR-L-705" if name == "X4" else "TR-L-706", f"Knee bumper {name}", solid, material=RUBBER,
                process="print", finish="as printed", notes=(*only, "Shore hardness about 88 A."))
    engrave(part, part.number, (text_width(part.number, 3.0) / 2, r - 4.0, -back - 5.0), size=3.0, below=True)
    return part
