# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Every made part of the left hind leg, each in its own frame. `layout.py` says where the layers are, `assembly.py`
puts them together.

Part numbers: TR-L-1xx hip module, 2xx yoke, 3xx upper link, 4xx crank and rod, 5xx lower link, 6xx foot, 7xx guards and
holders for cables. A part made for one kind of drive takes the drive's name, "X4" or "X6".
"""

from __future__ import annotations

import math
from collections.abc import Callable
from copy import copy
from dataclasses import dataclass, replace
from functools import lru_cache, wraps

import cadquery as cq

from cad.common import part as common
from cad.common.drives import BY_HAND, DRIVES, Drive, cut_housing_mount
from cad.common.fasteners import SOCKET
from cad.common.marking import CREDIT_LINES, engrave, text_width

from . import layout as L
from .shapes import Workplane, box, hull, join, less, moved_edge, open_areas, plate, ring, stretched

ALU, HARD_ALU, STEEL = "6061-T6 aluminium", "7075-T6 aluminium", "4140 steel"
NYLON, TPU, URETHANE = "PA12 nylon (MJF)", "TPU (MJF)", "Polyurethane, 40 Shore A"
common.DENSITY.setdefault(URETHANE, 1.04)   # g/cm³, maker's table for VytaFlex
ANODIZED = "clear anodized 8 to 12 µm, edges broken 0.2 to 0.5 mm"
MASK = "Mask holes with a fit or ream them after anodizing: fits hold for the finished part."
RAW = "as machined, edges broken 0.2 to 0.5 mm"
# A dowel (m6) sits tight in one part only, H7, and is pressed in while that part lies alone on the bench. In the others
# it slides: two parts with H7 holes on both sides would only go together if every hole sat within a hundredth of a
# millimeter. The motor maker does the same with its +0.03/0. Threadlocker takes the play and keeps a dowel that slides
# everywhere from walking out. Around the drives they slide everywhere: `BY_HAND`, with hardly any play.
SLIP = "+0.05/+0.03"        # two plates that are pinned to each other
LOOSE = "+0.10/+0.06"       # the ankle pin's second plate, 184 mm away from the hole that gives the plate its place
BLOCK_PIN = 3.1             # holes in the roll stop blocks, which are only pushed one way
CATCH = 0.2                 # so much larger are holes whose dowel only stops a part that has slipped
PLACES = "Hole positions ±0.05. Fitted holes less than 60 mm apart: ±0.02 to each other."
CALM = "Stress-relieved plate, temper T651"
POCKETED = ": the pockets lie on one side only and would bend any other plate"
FLATNESS = ("{} carries the drive: flat within 0.05 mm over {:.0f} mm round the drive, within 0.2 mm over the whole "
            "face.")
SEATS = "Recesses for the stop blocks: {:g} ±0.05 deep, flat, corner at the floor no rounder than 0.2 mm."
THREAD_EDGE = 7.5                           # M3 threads in the edge of a plate
# of the pockets that make plates lighter: what stays, and the cutter's radius. The plates on which a drive sits keep a
# thicker floor: it leads the heat away.
FLOOR, RIM, WALL, CORNER = 1.5, 2.5, 2.5, 3.2
THIN_RIM, THIN_WALL = 1.8, 2.0              # where less is loaded: rim, and wall round the holes of small screws
THIN = 1.2                                  # floor of the plates that carry no drive
STOP_FLOOR = 2.8                            # floor of the top plate where the thigh meets it
RIB = 2.5                                   # width of a rib across a pocket
FLOOR_R = 1.0                               # radius between floor and wall of a pocket: a sharp corner cracks first
# Lined plain bushings (steel back, sintered bronze with PTFE): bore, outside, length. No ball bearings: a hard knock
# dents them. No needle bearings: the force leaves the bearing's ring through the thin floor on one side of the plate,
# and what that tilts would press on one end of the needles.
BUSH = (8.0, 10.0, 8.0)                     # two at the knee, one at the crank
KNEE_BUSH_Y = L.THIGH_OUT[1] + BUSH[2] / 2  # middle of both: flush with the plates on the inner side
CRANK_BUSH_IN = -L.CRANK_BEARING[1] + 0.8   # inner end of the crank's one: air beside the crank, which its drive holds
CRANK_BUSH_Y = CRANK_BUSH_IN + BUSH[2] / 2
# The stub axle opposite the drives of roll and pitch: the inner ring of a needle bearing, hard and ground (bore,
# outside, width). It sits 1 mm deep in its plate, and one M6 screw through it holds it. It goes in last, from outside.
AXLE = (7.0, 10.0, L.AXLE_L)
AXLE_BUSH = (10.0, 12.0, 8.0)               # the bushing that turns on it
AXLE_SCREW = "M6"
# Its two lengths. In the outer plate the thread is used to its end. A screw of 25 mm in the front wall would touch the
# pitch drive.
AXLE_SCREW_L = {"outer": 25.0, "front": 20.0}
ARM_BUSH_Y, FRONT_BUSH_X = 28.0, 45.5       # middle of this bushing in the outer arm and in the front bulkhead
BUSH_RING = 3.5                             # metal of a thin plate round a bushing


@dataclass(frozen=True)
class Words:
    """Text on a face: its middle, which way it reads, and which way is up."""

    lines: tuple[str, ...]
    middle: common.Vec
    reading: common.Vec
    up: common.Vec
    size: float                             # mm, height of a letter


class Part(common.Part):
    """A part that waits with its round holes until its solid is asked for and then cuts them in one go: several times
    faster. It also remembers its engraved words, so that the mirror image of the part can have readable ones."""

    def __init__(self, *args, **kinds) -> None:
        super().__init__(*args, **kinds)
        self.words: tuple[Words, ...] = ()
        self.plain: cq.Workplane | None = None      # the solid before the words came in

    def engrave(self, w: Words) -> None:
        """Turns the part until the face lies on top, cuts the text, and turns it back."""
        self.plain = self.plain or self.solid
        self.words += (w,)
        wide, high = max(text_width(line, w.size) for line in w.lines), (1.8 * len(w.lines) - 0.8) * w.size
        face = cq.Plane(w.middle, w.reading, cq.Vector(*w.reading).cross(cq.Vector(*w.up))).location
        self.solid = cq.Workplane(obj=self.solid.val().moved(face.inverse))
        engrave(self, w.lines, (-wide / 2, -high / 2, 0.0), size=w.size)
        self.solid = cq.Workplane(obj=self.solid.val().moved(face))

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
HUB_CIRCLE = X4.hub_screws.circle / 2
HUB_SCREWS = X4.hub_screws.angles
HUB_PINS = X4.hub_pins.angles
HUB_MIDDLE = 19.0
HUB_EDGE = 32.5                             # outside diameter of a hub disc and of what lies on it
HUB_SUNK = 3.5                              # the heads of the hub screws lie so deep in a 6 mm plate
X6_COLLAR = 1.5                             # the crank for an X6 reaches round the drive's hub with a wall this thick


MAKERS: dict[tuple, Callable[[], Part]] = {}            # how each part was made, for a check that makes it again


def made(function: Callable[..., Part]) -> Callable[..., Part]:
    """Makes every part once. The drawing of a machined part with several holes also says how exactly they have to sit
    and what to mask."""
    @lru_cache
    @wraps(function)
    def once(*args) -> Part:
        part = function(*args)
        MAKERS[(function.__name__, *args)] = lambda: function(*args)
        if part.material == HARD_ALU and "plate" in part.stock:
            part.notes += (CALM + (POCKETED if any(n.startswith("Pocket") for n in part.notes) else "") + ".",)
        if part.process in ("mill", "turn") and len(part.features) > 1:
            fits = sum(bool(f.fit) for f in part.features)
            part.notes += (MASK,) if fits and part.finish == ANODIZED else ()
            part.notes += (PLACES if fits > 1 else "Hole positions ±0.05.",)
        return part
    return once


def bush_seat(part: Part, at: tuple[float, float, float], into: str, tag: str, size: tuple[float, float, float] = BUSH,
              t: float = L.PLATE) -> None:
    """Bore for a lined bushing through a plate that is `t` thick. The bushing stands out on one side or on both."""
    text = " × ".join(f"{v:g}" for v in size)
    part.hole(at, into, size[1], t, through=True, fit="H7", note=f"lined bushing {text}", tag=tag)


def cut_hub_pattern(part: Part, at: tuple[float, float], turn: float, near: float, far: float, *, into: str = "-z",
                    sunk: float = 0.0) -> None:
    """Six M3 screws and three 3 mm dowels as on the X4's hub, through material between z = near and far.

    sunk: so deep lie the screws' heads, two by two in three pockets that open into the bore. Round the dowels the
    plate keeps its height."""
    top, down = (far, -1.0) if into == "-z" else (near, 1.0)
    part.hole((*at, top), into, HUB_MIDDLE, abs(far - near), through=True, note="saves weight", tag="hub middle")
    for a in HUB_SCREWS if sunk else ():
        if (a + 30.0) % 360.0 not in HUB_PINS:
            heads = [L.polar(HUB_CIRCLE, a + turn + k * 15.0) for k in range(5)]
            part.solid = part.solid.cut(hull(*[(at[0] + x, at[1] + y, 3.3) for x, y in heads], height=sunk + 1.0,
                                             start=top - sunk if down < 0 else top - 1.0))
    for a in HUB_SCREWS:
        x, y = L.polar(HUB_CIRCLE, a + turn)
        part.clearance((at[0] + x, at[1] + y, top + down * sunk), into, "M3", abs(far - near) - sunk, note="hub screw",
                       tag="hub")
    for a in HUB_PINS:
        x, y = L.polar(HUB_CIRCLE, a + turn)
        part.hole((at[0] + x, at[1] + y, top), into, 3.0, abs(far - near), through=True, fit=BY_HAND, note="hub dowel",
                  tag="hub pin")


def housing_mount(part: Part, d: Drive, loc: cq.Location) -> None:
    """The holes for a drive's housing."""
    cut_housing_mount(part, d, loc, L.PLATE, hub_gap=X6_COLLAR + 0.75 if d.name == "X6" else 0.75)


def sensor(part: Part, at: tuple[float, float], z: float, into: str) -> None:
    """Thread beside a drive. Its short screw holds the ring of a thermistor and nothing else: no tight joint has to be
    opened for it."""
    part.tap((*at, z), into, "M3", L.PLATE, through=True, note="thermistor", tag="sensor")


def round_floor(tool: cq.Workplane, z: float) -> cq.Workplane:
    """The body that a mill takes out of a pocket, with the radius of its tool where the floor meets the wall."""
    solid = tool.val() if isinstance(tool.val(), cq.Solid) else tool.solids().val()
    low = [e for e in solid.Edges() if abs(e.BoundingBox().zmin - z) < 1e-6 and abs(e.BoundingBox().zmax - z) < 1e-6]
    return cq.Workplane(obj=solid.fillet(FLOOR_R, low)) if FLOOR_R else tool


def milled(body: cq.Workplane, tools: list[cq.Workplane], z: float) -> cq.Workplane:
    """Takes pockets out of a plate, with a radius round every floor at height z. Where the modeler cannot cut a rounded
    pocket, the pocket stays sharp in the model. The note on the drawing asks for the radius all the same."""
    def cut(solid: cq.Workplane, these: list[cq.Workplane]) -> cq.Workplane | None:
        try:
            out = less(solid, these)
            gone = solid.val().Volume() - out.val().Volume()
            fits = out.val().isValid() and len(out.solids().vals()) == 1 and gone > 0.0
            return out if fits and gone <= sum(t.val().Volume() for t in these) + 1e-3 else None
        except Exception:                                           # the modeler has many ways to fail
            return None
    def rounded(tool: cq.Workplane) -> cq.Workplane | None:
        try:
            return round_floor(tool, z)
        except Exception:
            return None
    soft = [rounded(t) for t in tools]
    if None not in soft and (whole := cut(body, soft)):
        return whole
    for sharp, tool in zip(tools, soft):
        body = (cut(body, [tool]) if tool else None) or less(body, [sharp])
    return body


def lighten(part: Part, side: str, *keep: cq.Workplane, floor: float = FLOOR, rim: float = RIM, corner: float = CORNER,
            smallest: float = 120.0, small: float = WALL) -> None:
    """Mills pockets into one side of a plate, "+z" or "-z", and leaves a rim, a wall round every hole and the areas in
    `keep`.

    Other parts press on the areas in `keep`, 1 mm high outlines. Pockets instead of windows: no gap for a finger.
    floor=0 makes windows, for a plate behind which nothing moves. `small`: the wall round holes up to 5 mm."""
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
    stay += [hull((*at, r + (WALL if r > 2.5 else small))) for at, r in round_.items()]
    for f in part.features:                 # threads and dowels in an edge
        if abs(f.into[2]) < 0.5:
            r, end = f.d / 2 + WALL - 0.5, f.depth + WALL
            a, b = f.at[:2], (f.at[0] + end * f.into[0], f.at[1] + end * f.into[1])
            stay.append(box((min(a[0], b[0]) - abs(f.into[1]) * r, max(a[0], b[0]) + abs(f.into[1]) * r),
                            (min(a[1], b[1]) - abs(f.into[0]) * r, max(a[1], b[1]) + abs(f.into[0]) * r), (0, 1)))
    outline = cq.Face.makeFromWires((ground[1] if top else ground[0]).outerWire())
    start = box_.zmin + floor if top else box_.zmin
    tools = [stretched(a, box_.zlen - floor, start) for a in open_areas(outline, stay, rim, corner, smallest)]
    part.solid = milled(part.solid, tools, start if top else box_.zmax - floor) if floor else less(part.solid, tools)
    what = f"Pockets: floor {floor:g} ±0.1, radius between floor and wall {FLOOR_R:g}, " if floor else "Windows: "
    part.notes += (what + f"corner radius {corner:g}, outline from the STEP file ±0.2 mm.",)


# --- shared small parts -----------------------------------------------------------------------------------------------

@made
def hub_disc() -> Part:
    """Fills the 4.5 mm between an X4's hub and the plate it turns. The same at roll and pitch. z = 0 touches the
    hub."""
    solid = ring(HUB_EDGE, 0, (0, L.DISC_T)).faces("<Z or >Z").edges().chamfer(0.3)
    part = Part("TR-L-206", "Hub disc", solid, material=ALU, process="turn", quantity=2, finish=RAW,
                stock="40 mm round bar", notes=("Both faces parallel within 0.03 mm.",))
    cut_hub_pattern(part, (0, 0), 0.0, 0.0, L.DISC_T)
    return part


KEY_HOLE = 6.5                              # a hub screw and its key pass here


def cut_axle_seat(part: Part, at: tuple[float, float], face: float, into: str, t: float) -> None:
    """Where a stub axle sits, and round it six holes for the screws of the hub behind it and their key."""
    down = -1.0 if into == "-z" else 1.0
    part.hole((*at, face), into, AXLE[1], L.AXLE_SUNK, fit="H7", note="stub axle", tag="register")
    part.tap((*at, face + down * L.AXLE_SUNK), into, AXLE_SCREW, t - L.AXLE_SUNK, through=True, note="stub axle",
             tag="axle")
    for a in HUB_SCREWS:
        x, y = L.polar(HUB_CIRCLE, a)
        part.hole((at[0] + x, at[1] + y, face), into, KEY_HOLE, t, through=True, note="key of a hub screw", tag="key")


# --- stops ------------------------------------------------------------------------------------------------------------
# A piece of urethane rod lies in a groove, along the axis of the joint. The moving part squashes it until metal meets
# metal, at the joint's hard angle. All six stops use the same rod. In the upper link its two ends lie in round seats of
# the plates, 1 mm deep. Their mouths are a little narrower than the rod: it snaps in and out without a tool.
STOP_D, STOP_L = 10.0, 25.5
STOP_AT = {"back": ("pitch", 1), "front": ("pitch", 0), "bent": ("flexion", 1), "straight": ("flexion", 0)}
LINK_REAR, LINK_FRONT = 12.0, 11.0          # half widths of the lower link where it meets the knee stops
STOP_FACE = {"back": L.WALL_X, "front": L.TOP[0], "bent": LINK_REAR, "straight": LINK_FRONT}    # from the joint
STOP_ROOM, STOP_CRADLE = 6.3, 1.2           # half width of the groove: the rod grows sideways. A cradle keeps it
                                            # in the middle
STOP_PROUD = {"back": 2.4, "front": 2.4, "bent": 2.5, "straight": 2.1}    # so far it stands out. More makes a stiffer
                                            # stop farther from its joint
SEAT = 1.0                                  # the blocks of the stops and the rods sit so deep in the two plates
BLOCK = (18.6, 16.0, 26.0)                  # along the lever, depth, length with both ends in their recesses
BLOCK_BACK, BLOCK_R, BLOCK_SIDE = 11.0, 2.2, 8.0        # width of its back, radius there, depth of its straight sides
BLOCK_STEP, BLOCK_AIR = 7.0, 0.15           # only the back of a block reaches into the plates; the rest ends before
BLOCK_BOLT = (0.0, 3.7)                     # its screw: along the lever, height above the back. 3 mm of metal have to
                                            # stay below the groove: the twist of the leg goes through there
BLOCK_HEAD = 1.0                            # the heads of the long screws lie so deep in the outer plate


def stop_lever(which: str) -> float:
    """Distance from the joint to the middle of a lying rod, measured along the two faces that meet at the hard angle.
    With it the rod is touched as many degrees earlier as the rubber gives way."""
    kind, end = STOP_AT[which]
    touch, hard = L.limits(kind)[end]
    # the blocks of the pitch stops stand between the joint and the wall that they meet, those of the knee beyond the
    # link
    g, r = math.radians(abs(hard - touch)), STOP_D / 2 * (-1.0 if kind == "pitch" else 1.0)
    far = STOP_FACE[which] + r
    return abs(far - (far - math.copysign(STOP_PROUD[which], r)) * math.cos(g)) / math.sin(g)


def groove(depth: float, proud: float, height: float) -> cq.Workplane:
    """What a lying rod needs in a block whose face is at y = depth: a cradle, and room beside it."""
    low, r = depth + proud - STOP_D + STOP_CRADLE, 3.0
    room = hull(*[(s * (STOP_ROOM - r), low + r, r) for s in (-1, 1)],
                *[(s * (STOP_ROOM - 0.5), depth + 3.0, 0.5) for s in (-1, 1)], height=height)
    return join(room, ring(STOP_D + 0.2, 0, (0, height), (0, depth + proud - STOP_D / 2)))


def _block_outline(more: float, height: float) -> cq.Workplane:
    """Outline of a stop block, `more` larger all round. x along the lever, y toward its face. Origin: middle of the
    back."""
    w, d, r = BLOCK[0] / 2, BLOCK[1], BLOCK_R
    return hull(*[(s * x, y, q + more) for s in (-1, 1)
                  for x, y, q in ((BLOCK_BACK / 2 - r, r, r), (w - 1.5, d - BLOCK_SIDE, 1.5), (w - 0.5, d - 0.5, 0.5))],
                height=height)


def _block(proud: float) -> cq.Workplane:
    """A stop block with its groove, z from plate to plate. Everything is cut along z."""
    w, d, long = BLOCK
    low = SEAT + BLOCK_AIR
    ends = [box((-w - 1, w + 1), (BLOCK_STEP, d + 1), z) for z in ((-1, low), (long - low, long + 1))]
    return less(_block_outline(0.0, long), [*ends, groove(d, proud, long)])


@made
def stop_block() -> Part:
    """Between the plates of the upper link, in front of the knee: it ends the straight knee. The other three blocks are
    part of the link frame."""
    part = Part("TR-L-304", "Stop block, straight knee", _block(STOP_PROUD["straight"]), material=HARD_ALU,
                process="mill", finish=ANODIZED, stock="20 mm × 30 mm bar",
                notes=(f"The {STOP_D:g} mm urethane rod stands out {STOP_PROUD['straight']:g} mm: depth of the groove "
                       "±0.1.", f"Length {BLOCK[2]:g} ±0.03 mm."))
    part.clearance((*BLOCK_BOLT, 0), "+z", "M3", BLOCK[2], tag="bolt")
    return part


def block_seat(which: str, z: tuple[float, float], more: float = 0.05) -> cq.Workplane:
    """In a plate of the upper link: the recess for the end of a stop block, tight at the back, which takes the push,
    and the round seat for the end of its rubber rod."""
    w, d, r = BLOCK[0] / 2, BLOCK[1], BLOCK_R
    recess = hull(*[(s * x, y, q + more) for s in (-1, 1)
                    for x, y, q in ((BLOCK_BACK / 2 - r, r, r), (w - 1.5, d - BLOCK_SIDE, 1.5))], height=z[1] - z[0])
    rod_ = ring(STOP_D + 0.2, 0, (0, z[1] - z[0]), (0, d + STOP_PROUD[which] - STOP_D / 2))
    return _at_block(which, join(recess, rod_)).translate((0, 0, z[0]))


def block_end(which: str, z: tuple[float, float], more: float) -> cq.Workplane:
    """The end of a stop block that stands in the recess of a plate, `more` larger at its back and at its two sides."""
    long, w = z[1] - z[0], BLOCK[0]
    end = _block_outline(more, long).intersect(box((-w, w), (-1.0, BLOCK_STEP + min(more, 0.0)), (0, long)))
    return _at_block(which, end).translate((0, 0, z[0]))


def block_loc(which: str) -> cq.Location:
    """The frame of a stop block in the frame of the upper link."""
    origin, angle = thigh_block(which)
    return cq.Location(cq.Vector(*origin, 0), cq.Vector(0, 0, 1), angle - 90.0)


def _at_block(which: str, body: cq.Workplane) -> cq.Workplane:
    """From the frame of a stop block to the frame of the upper link."""
    origin, angle = thigh_block(which)
    return body.rotate((0, 0, 0), (0, 0, 1), angle - 90.0).translate((*origin, 0))


def in_block(which: str, point: tuple[float, float]) -> tuple[float, float]:
    """A point of a stop block, (along the lever, above the back), in the frame of the upper link."""
    (u, n), angle = thigh_block(which)
    along, out = L.polar(1.0, angle - 90.0), L.polar(1.0, angle)
    return u + point[0] * along[0] + point[1] * out[0], n + point[0] * along[1] + point[1] * out[1]


def block_circles(which: str, r: float = 2.0) -> tuple[tuple[float, float, float], ...]:
    """The part of a plate that covers a stop block. It ends 0.4 mm behind the block's face."""
    w, d = BLOCK[0] / 2 + 1.0 - r, BLOCK[1] - 0.4 - r
    corners = (w, d), (w, d - BLOCK_SIDE + r), (BLOCK_BACK / 2 + 1.5 - r, r - 1.5)
    return tuple((*in_block(which, (s * x, y)), r) for s in (-1, 1) for x, y in corners)


# --- yoke: where its joints are (leg frame) ---------------------------------------------------------------------------
TOP_Z = (L.TOP[0] + L.TOP[1]) / 2
DRIVE_Y = sum(L.DRIVE_PLATE) / 2
REAR_X, FRONT_X = sum(L.REAR_WALL) / 2, sum(L.FRONT_WALL) / 2
TOP_X = (-L.WALL_X, 45.0) # rear edge and front edge of the top plate
# z of the screws and dowels from the rear wall and from the front wall into the drive plate: between the drive's screws
REAR_JOINT = (-38.0, -21.0, -5.0, 13.5, 28.5)
REAR_JOINT_PIN = (-28.5, 21.0)
# When the robot falls on this side, the front wall pulls hardest at its upper end: two screws stand there
FRONT_JOINT = (-26.0, -12.0, 5.0, 22.0, 29.0)
FRONT_JOINT_PIN = (-19.0, 16.0)
# x of the screws from the drive plate into the top plate
TOP_JOINT = (-22.0, -8.0, 9.0, 26.5)
TOP_REAR = (-6.0, 14.0)                     # y of the screws from the rear wall into the top plate
ARM_TOP = (-12.0, 10.0, 36.0)               # x of the screws from the arm into the top plate
ARM_REAR = (-35.0, -4.0, 25.0)              # z of the screws from the arm into the rear wall
# Holes in the arm for the key of the pitch hub's screws. Each serves two of them, one with the leg swung 30 degrees
# forward and one with 30 degrees backward.
ARM_KEYS = tuple(L.THIGH_A + X4.hub_screws.angles[n] + 30.0 for n in (1, 3))
PLUG_A = -80.0                              # where the used plug of the pitch drive points, seen from outboard: down
ZERO_D = 6.0
# Where the zero pins sit, about 50 mm from their joints: the farther out, the more exact.
ZERO_ROLL = (34.7, -27.9)                   # seen from the front, from the roll axis: outboard, up
ZERO_THIGH = (44.0, -6.0)                   # in the thigh's frame, beside an X6 at the knee
ZERO_PITCH = L.from_thigh(ZERO_THIGH)       # the same hole in the leg frame, (x, z)
ZERO_KNEE_R = 50.0                          # on the lower link's line, from the knee

# --- cables: threads for the thermistors, the guide on the yoke and the bracket on the hip module ---------------------
SENSOR_ROLL = (-42.0, 13.5)  # beside the drives, in the frames of the three plates. Outside an X6 where one can sit
SENSOR_PITCH = (-22.0, -27.0)
SENSOR_KNEE = (40.0, 5.0)
SADDLE_R, SADDLE_H = 5.2, 11.2              # a bundle of up to 10 mm lies in a saddle; its middle above the plate
GUIDE_START, GUIDE_END = (-20.0, 29.5), (10.0, -18.0)   # ends of the guide on the top plate, x and y in the leg frame
GUIDE_TURN, GUIDE_BEND = -20.0, 28.0        # direction in which the cable leaves it, 0 is forward; radius of its bend
GUIDE_BOLTS = ((-20.0, 15.0), (0.7, -14.6))
BRACKET_H = 32.0                            # the middle of the cables in front of the bulkhead
# Where the two cables end that swing with the yoke, seen from the front, from the roll axis: outboard and up. The first
# one comes from above, the second one from below.
BRACKET_KNEE, BRACKET_PITCH = (24.5, 4.0), (-2.0, -26.0)
BRACKET_FIELD = -45.2                       # middle of the two lever connectors on it
BRACKET_BOLT = (-31.0, 22.5)
BRACKET_AIR = 1.3                           # between the axle's screw, which turns, and the printed lid over it
SADDLE_L = 14.0                             # length of a saddle on the bracket
TIE_HOLE = (-43.0, -20.5)                   # in the roll plate, for a tie round the cable of the roll drive

# --- roll stops: a nose of the rear wall swings between two blocks on the roll plate ----------------------------------
# It points to the spine. In each block lies a piece of the same urethane rod, along the roll axis. A pad on the nose
# makes it as wide as the rod is long. Angles as seen from the front, about the roll axis.
NOSE_HALF, NOSE_R, NOSE_A = 6.5, 44.5, 174.5
PAD_R, PAD_T, PAD_BOLTS = 27.0, 6.0, (31.0, 40.0)
PAD_LOW, PAD_STEP = 3.4, 35.6               # thinner up to this radius: an X6 at the hip pitch slides in past it
ROLL_LEVER, ROLL_ROD_L = 40.0, 13.0         # where the rod lies, and how long it is
ROLL_BLOCK = (8.5, 9.5, 19.0, 14.0)         # half width to and from the roll axis, depth, height above the roll plate
ROLL_BOLTS, ROLL_PIN = ((-4.5, 8.3), (4.5, 8.3)), (0.0, 3.8)


def roll_end(end: str) -> tuple[float, float]:
    """(angle at which the metal meets, degrees of give before) of a roll stop. end: "out" (foot outward) or "in"."""
    low, high = L.limits("roll")
    touch, hard = high if end == "out" else low
    return hard, abs(hard - touch)


def roll_proud(end: str) -> float:
    """How far the lying rod stands out so that the nose touches it at the right angle."""
    r, give = STOP_D / 2 + NOSE_HALF, math.radians(roll_end(end)[1])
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


def roll_sides(end: str) -> tuple[float, float]:
    inner, outer = ROLL_BLOCK[:2]
    return (-outer, inner) if end == "out" else (-inner, outer)


def _roll_holes(end: str) -> tuple[list[tuple[float, float]], tuple[float, float]]:
    flip = -1.0 if end == "out" else 1.0
    return [(flip * x, y) for x, y in ROLL_BOLTS], (flip * ROLL_PIN[0], ROLL_PIN[1])


@made
def roll_block(end: str) -> Part:
    """A flat part: outline, recess and holes are cut from one side."""
    (x0, x1), depth, height, proud = roll_sides(end), ROLL_BLOCK[2], ROLL_BLOCK[3], roll_proud(end)
    solid = hull((x0 + 1.5, 1.5, 1.5), (x1 - 1.5, 1.5, 1.5), (x1 - 0.8, depth - 0.8, 0.8), (x0 + 0.8, depth - 0.8, 0.8),
                 height=height)
    solid = solid.cut(groove(depth, proud, height))
    part = Part("TR-L-104" if end == "out" else "TR-L-105", f"Roll stop block, {end}ward", solid, material=HARD_ALU,
                process="mill", finish=ANODIZED, stock="14 or 15 mm plate",
                notes=(f"The {STOP_D:g} mm urethane rod stands out {proud:.2f} mm: depth of the groove ±0.1.",))
    bolts, dowel = _roll_holes(end)
    for at in bolts:
        part.clearance((*at, height), "-z", "M3", height, head="flat", tag="bolt")
    part.hole((*dowel, height), "-z", BLOCK_PIN, height, through=True, note="slides over its dowel", tag="dowel")
    return part


def in_across(end: str, point: tuple[float, float]) -> tuple[float, float]:
    """A point of a roll block as seen in `across`."""
    x, y, _ = cq.Vector(*point, 0).transform(cq.Matrix(roll_block_loc(end).wrapped.Transformation())).toTuple()
    return x, y


# --- hip module -------------------------------------------------------------------------------------------------------
SPINE_Z = (-34.0, 34.0)  # the same above and below the roll axis: then the front bulkhead fits both legs
SPINE_X = (L.ROLL_PLATE[1], L.BULKHEAD[0])
SPINE_TOP = ((24.0, 33.0), (31.0, 31.0))    # it is 2 mm higher over the upper screws, whose heads take metal away there
SPINE_JOINT = (-27.0, 27.0)                 # z of the screws from both end plates into the spine
SPINE_PIN = (-18.0, 18.0)
SPINE_PIN_L = 12.0                          # length of those dowels
SPINE_Y = sum(L.SPINE) / 2


@made
def spine() -> Part:
    """The plate that bolts to the robot or the stand: two rails, tied to each other at the four screws. Part x is
    forward, y up, z inboard; z = 0 is the outboard face."""
    t = L.SPINE[1] - L.SPINE[0]
    solid = join(box(SPINE_X, SPINE_Z, (0, t)).edges("|Z").chamfer(1.0),
                 hull(*[(s * x, z, 3.0) for s in (-1, 1) for x, z in SPINE_TOP], height=t))
    for end, s in zip(SPINE_X, (-1, 1)):        # both ends are open between the rails
        solid = solid.cut(hull(*[(x, z, 4.0) for x in (end + s * 8, s * 32.5) for z in (-9.0, 9.0)], height=t))
    solid = solid.cut(hull(*[(x, z, 4.0) for x in (-8.0, 8.0) for z in (-24.0, 23.5)], height=t))
    part = Part("TR-L-101", "Hip spine", solid, material=HARD_ALU, process="mill", finish=ANODIZED, stock="10 mm plate",
                notes=("The face without counterbores bolts to the robot: flat within 0.1 mm.",))
    for x, z in L.INTERFACE:
        part.clearance((x, z, 0), "+z", "M6", t, head="socket", note="to the robot or the stand", tag="interface")
    for x, into in ((SPINE_X[0], "+x"), (SPINE_X[1], "-x")):
        end = "rear" if into == "+x" else "front"
        for z in SPINE_JOINT:
            part.tap((x, z, t / 2), into, "M4", 8.0, note=f"{end} plate", tag=end)
        for z in SPINE_PIN:                 # a dowel goes through the end plate and fills the rest
            deep = SPINE_PIN_L - (L.PLATE if end == "rear" else L.ARM_T)
            part.hole((x, z, t / 2), into, 4.0, deep, fit="H7", note="dowel", tag=f"{end} pin")
    lighten(part, "-z", smallest=60.0)
    return part


def _spine_side(part: Part, face: float, into: str, *, catch: float = 0.0, t: float = L.PLATE) -> None:
    """Where an end plate is screwed and pinned to the spine. The screws go in at `face`. catch: so much larger are the
    dowel holes."""
    x = SPINE_Y - L.ROLL_Y
    for z in SPINE_JOINT:
        part.clearance((x, z, face), into, "M4", t, note="spine", tag="spine")
    for z in SPINE_PIN:
        part.hole((x, z, face), into, 4.0 + catch, t, through=True, fit="" if catch else SLIP, note="dowel",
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
        (x0, x1), depth, m = roll_sides(end), ROLL_BLOCK[2], 2.5
        parts.append(
            hull((0, 0, 22), *[(*in_across(end, at), m)
                               for at in ((x0 + m, m), (x1 - m, m), (x0 + m, depth - m), (x1 - m, depth - m))]))
    solid = plate(parts, L.PLATE)
    part = Part("TR-L-102", "Roll plate", solid, material=HARD_ALU, process="mill", finish=ANODIZED, stock="6 mm plate",
                notes=(FLATNESS.format("The face without counterbores", X4.body_d),))
    housing_mount(part, X4, ROLL_TWIST)
    _spine_side(part, 0.0, "+z")
    for end in ("out", "in"):
        bolts, dowel = _roll_holes(end)
        for at in bolts:
            part.tap((*in_across(end, at), L.PLATE), "-z", "M3", L.PLATE, through=True, note="roll stop", tag="stops")
        part.hole((*in_across(end, dowel), L.PLATE), "-z", 3.0, L.PLATE, through=True, fit="H7", note="roll stop dowel",
                  tag="stops pin")
    part.hole((*ZERO_ROLL, L.PLATE), "-z", ZERO_D, L.PLATE, through=True, fit="H7", note="zero pin", tag="zero")
    sensor(part, SENSOR_ROLL, 0.0, "+z")
    # not in one of the two rims beside the large pocket: they carry the leg
    part.hole((*TIE_HOLE, 0), "+z", 3.2, L.PLATE, through=True, note="cable tie", tag="tie")
    # wide rims where the ears of the stops meet the ring round the drive
    seats = [hull((-24.0, s * 33.5, 2.5), (-17.0, s * 30.5, 2.5), (-10.0, s * 29.5, 2.5)) for s in (-1, 1)]
    for end in ("out", "in"):
        (x0, x1), depth = roll_sides(end), ROLL_BLOCK[2]
        seats.append(hull(*[(*in_across(end, at), 1.0) for at in ((x0, 0), (x1, 0), (x0, depth), (x1, depth))]))
    lighten(part, "+z", *seats, box((x_in - 1, L.SPINE[1] - L.ROLL_Y + 1), (SPINE_Z[0] - 1, SPINE_Z[1] + 1), (0, 1)),
            smallest=40.0)
    return part


@made
def bulkhead() -> Part:
    """Carries the front roll bushing. Frame `across`, z = 0 faces the yoke.

    The bushing finds its place on the stub axle, so the two dowels get room."""
    x_in, t = L.SPINE[0] - L.ROLL_Y, L.ARM_T
    parts = [hull((0, 0, AXLE_BUSH[1] / 2 + BUSH_RING), (x_in + 3, SPINE_Z[1] - 3, 3), (x_in + 3, SPINE_Z[0] + 3, 3))]
    parts += [hull((-45, s * 26.0, 4.2), (BRACKET_BOLT[0], s * BRACKET_BOLT[1], 4.2), (-20, s * 11.0, 4.2))
              for s in (-1, 1)]
    solid = plate(parts, t)
    solid = solid.cut(hull(*[(x, s * y, 3) for x, y in ((-49.5, 9.5), (-41, 17.0), (-19, 4.0)) for s in (1, -1)],
                           height=t))
    part = Part("TR-L-103", "Front bulkhead", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock=f"{t:g} mm plate")
    bush_seat(part, (0, 0, t), "-z", "bearing", AXLE_BUSH, t)
    _spine_side(part, t, "-z", catch=CATCH, t=t)
    for z in (BRACKET_BOLT[1], -BRACKET_BOLT[1]):  # the lower one of the right leg is the upper one of the left leg
        part.tap((BRACKET_BOLT[0], z, t), "-z", "M3", t, through=True, note="cable bracket", tag="cables")
    lighten(part, "+z", smallest=40.0)
    return part


# --- yoke: it rolls, and carries the pitch drive and the bearing opposite ---------------------------------------------

def _y(y: float) -> float:
    """From the leg frame's y to part x of a plate that stands across the leg."""
    return y - L.ROLL_Y


EDGE_Y = L.ARM[1]                           # outboard edge of rear wall and top plate: the arm lies against it
# where the thigh meets the rear wall
STOP_Z = -stop_lever("back")


@made
def rear_wall() -> Part:
    """Driven by the roll drive. Frame `across`; z = 0 looks at the roll drive, z = 6 into the yoke."""
    x0, x1, t = _y(L.DRIVE_PLATE[1]) - 3.0, _y(EDGE_Y), L.PLATE
    low, high = STOP_Z - BLOCK[0] / 2 - 1.0, L.TOP[1]
    body = hull((x0 + 3, low + 3, 3), (x1 - 3, low + 3, 3), (x1 - 3, high - 3, 3), (x0 + 3, high - 3, 3))
    beams = hull((0, 0, 21), (x0 + 6, high - 11, 9), (x0 + 6, -26, 9))
    c, s = L.polar(1.0, NOSE_A)
    corners = [(r, w) for r in (0.0, NOSE_R - 1.0) for w in (1.0 - NOSE_HALF, NOSE_HALF - 1.0)]
    nose = hull(*[(r * c - w * s, r * s + w * c, 1.0) for r, w in corners])
    solid = plate([body, beams, nose], t)
    part = Part("TR-L-201", "Yoke rear wall", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate",
                notes=("The outboard edge carries the outer arm: straight and square within 0.05 mm.",))
    cut_hub_pattern(part, (0, 0), 0.0, 0.0, t, sunk=HUB_SUNK)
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
            box((_y(-13.5), _y(13.5)), (STOP_Z - BLOCK[0] / 2 - 1, STOP_Z + BLOCK[0] / 2 + 1), (0, 1)),
            _rib((12, 7), (34, 13)), _rib((12, -7), (34, -14)),
            # wider where the upper edge meets the drive plate, and rounder where the lower edge does
            _rib((14.0, 24.6), (36.0, 31.6), 4.5), hull((45.5, -29.5, 1.0), (45.5, -23.0, 1.0), (52.0, -29.5, 1.0)),
            # a fall on the side bends the lower edge most, from the hub to the drive plate
            hull((-2.0, -20.5, 2.0), (4.5, -19.0, 2.5), (24.0, -26.5, 2.0), (36.0, -31.5, 1.0)),
            floor=THIN, rim=THIN_RIM, small=THIN_WALL)
    # Where the thigh's rear stop presses on z = 6, the wall is hollow from behind and has a thicker floor. Its lower
    # rim is bent most beside the drive plate: wider there.
    a, b = 13.5 - RIM - CORNER, BLOCK[0] / 2 + 1.0 - RIM - CORNER
    corners = [(s * a, r * b) for s in (-1, 1) for r in (-1, 1) if (s, r) != (-1, -1)] + [(2.0, -b), (-a, 1.5 - b)]
    pocket = hull(*[(_y(u), STOP_Z + v, CORNER) for u, v in corners], height=t - STOP_FLOOR)
    part.solid = milled(part.solid, [pocket], t - STOP_FLOOR)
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


def _rib(a: tuple[float, float], b: tuple[float, float], width: float = RIB) -> cq.Workplane:
    """A rib across a pocket, as an area that `lighten` leaves standing."""
    return hull((*a, width / 2), (*b, width / 2))


@made
def front_wall() -> Part:
    """Holds the front stub axle. Frame `across`; z = 0 looks into the yoke. Six holes give access to the roll hub's
    screws."""
    x1, t = _y(L.DRIVE_PLATE[0]), L.FRONT_WALL[1] - L.FRONT_WALL[0]
    # Its upper corner is round enough to stay clear of the top plate: nothing holds the two together there. It is
    # larger than its ribs need: the thin floor between them cools the pitch drive.
    solid = plate([hull((0, 0, HUB_CIRCLE + KEY_HOLE / 2 + 2.2), (x1 - 9, L.TOP[1] - 9, 9), (0, L.TOP[1] - 8, 8),
                        (x1 - 4, -35.5, 4), (4, -29.5, 10))], t)
    part = Part("TR-L-202", "Yoke front wall", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock=f"{t:g} mm plate")
    cut_axle_seat(part, (0, 0), t, "-z", t)
    for z in FRONT_JOINT:
        part.clearance((_y(DRIVE_Y), z, t), "-z", "M3", t, note="drive plate", tag="drive plate")
    for z in FRONT_JOINT_PIN:
        part.hole((_y(DRIVE_Y), z, t), "-z", 3.0, t, through=True, fit=SLIP, note="dowel, drive plate",
                  tag="drive plate pin")
    # Ribs from the stub axle to the edges, each between two of the holes for the key. The bushing gives way when the
    # axle tilts, so the wall alone holds the axle upright: the ribs towards the drive plate are the widest.
    lighten(part, "+z", ring(AXLE[1] + 5.0, 0, (0, 1)),
            *[_rib((0, 0), L.polar(45.0, a), w) for a, w in ((46.0, 8.0), (-14.0, 7.0), (-74.0, 3.0), (186.0, 2.5))],
            # solid from the upper rib to the upper screw: the wall bends there when the robot falls on this side. The
            # second piece makes one narrow corner below it into two wide ones
            hull((_y(DRIVE_Y), FRONT_JOINT[-1], 4.0), (_y(DRIVE_Y) - 7.0, 30.0, 4.0), (21.0, 20.0, 4.0),
                 (_y(DRIVE_Y), FRONT_JOINT_PIN[1], 4.0)),
            hull((17.5, 6.5, 2.0), (31.0, 13.0, 2.0), (19.0, 16.0, 3.0)), floor=THIN, rim=THIN_RIM, small=THIN_WALL)
    return part


def pitch_drive_loc() -> cq.Location:
    """The pitch drive in the leg frame. One plug points forward and down, the other one back and up."""
    c, s = L.polar(1.0, PLUG_A)
    return L.drive_loc((0, L.PITCH_FACE, 0), (0, 1, 0), (c, 0, s), plug_twist("X4"))


@made
def drive_plate() -> Part:
    """Carries the pitch drive. Part x is forward, y up, z inboard; the drive touches z = 6."""
    d, t, w = X4, L.PLATE, L.WALL_X
    rim = d.housing_screws.circle / 2 + DRIVE_RIM
    up = L.TOP[1] - 1.0
    parts = [
        hull((0, 0, rim), (-w + 3, up, 3), (w - 3, up, 3)),
        hull((-w + 3, up, 3), (-w + 3, -39.5, 3), (-w + 9, -39.5, 3), (-w + 9, up, 3)),
        hull((w - 3, up, 3), (w - 3, -28, 3), (w - 9, -28, 3), (w - 9, up, 3)),
        hull((0, 0, rim), (-w + 3, -39, 3), (-w + 3, 0, 3)),
        hull((0, 0, rim), (w - 3, -27, 3), (w - 3, 0, 3)),
        hull((0, 0, rim), (*ZERO_PITCH, 6.0))
    ]
    solid = plate(parts, t)
    part = Part("TR-L-203", "Pitch drive plate", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate", notes=(FLATNESS.format("The face without counterbores", d.body_d),))
    housing_mount(part, d, L.leg(L.DRIVE_PLATE[0]).inverse * pitch_drive_loc())
    for x, into, joint, pins, end in ((-w, "+x", REAR_JOINT, REAR_JOINT_PIN, "rear"),
                                      (w, "-x", FRONT_JOINT, FRONT_JOINT_PIN, "front")):
        for z in joint:
            part.tap((x, z, t / 2), into, "M3", THREAD_EDGE, note=f"{end} wall", tag=end)
        for z in pins:
            part.hole((x, z, t / 2), into, 3.0, 6.0 if end == "rear" else 7.0, fit="H7", note="dowel", tag=f"{end} pin")
    for x in TOP_JOINT:
        part.clearance((x, TOP_Z, t), "-z", "M3", t, note="top plate", tag="top plate")
    part.hole((*ZERO_PITCH, 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin", tag="zero")
    sensor(part, SENSOR_PITCH, t, "-z")
    # The lower rim is bent most beside the rear wall: 6 mm wide there. No pocket in the upper front corner: the front
    # wall bends it when the robot falls on its side
    lighten(part, "-z", box((-w, w), (L.TOP[0] - 1, L.TOP[1]), (0, 1)), hull((-18.0, -35.5, 3.4), (-6.0, -33.0, 1.8)),
            box((6.0, w), (12.0, L.TOP[0]), (0, 1)))
    return part


@made
def top_plate() -> Part:
    """Ties the drive plate, the rear wall and the outer arm together. The thigh meets its lower face at the forward
    stop."""
    x0, x1 = TOP_X
    y0, y1, t = L.DRIVE_PLATE[0], EDGE_Y, L.TOP[1] - L.TOP[0]
    def area(x: float, y: float) -> cq.Workplane:
        return hull((x0 + 1, y + 1, 1), (x - 1, y + 1, 1), (x - 1, y1 - 1, 1), (x0 + 1, y1 - 1, 1))
    # The front corner at the drive plate would carry nothing. It would only make a sharp notch where that plate ends
    solid = plate([area(L.WALL_X + 0.5, y0), area(x1, y0 + 5.0)], t)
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
    # Where the thigh's front stop meets the lower face the floor is thicker: metal and rubber press there.
    lever, half = stop_lever("front"), BLOCK[0] / 2 + 1.0
    lighten(part, "+z", *[box((x - 4.5, x + 4.5), (y - 4.5, y + 4.5), (0, 1)) for x, y in GUIDE_BOLTS],
            box((lever - half, lever + half), (-BLOCK[2] / 2 - 0.5, BLOCK[2] / 2 + 0.5), (0, 1)),
            floor=THIN, rim=THIN_RIM, small=THIN_WALL)
    a, b = half - 4.0 - CORNER, BLOCK[2] / 2 - 0.5 - CORNER
    pocket = hull(*[(lever + s * a, r * b, CORNER) for s in (-1, 1) for r in (-1, 1)], height=t, start=STOP_FLOOR)
    part.solid = milled(part.solid, [pocket], STOP_FLOOR)
    return part


@made
def outer_arm() -> Part:
    """Bushing opposite the pitch drive. Part x is forward, y up, z inboard; every hole is cut from the outboard face z
    = 0. With the leg swung to the right angle, a key reaches each screw of the pitch hub: through one of the two holes
    beside the bushing, or below the arm."""
    t, r = L.ARM_T, AXLE_BUSH[1] / 2 + BUSH_RING
    back, up, front = -L.WALL_X - 2.0, L.TOP[1] - 4.0, ARM_TOP[-1] + 6.0
    parts = [
        hull((back, up, 4), (front, up, 4)),
        hull((0, 0, r), (back, up, 4), (front - 18, up, 4)),
        hull((0, 0, r)),
        hull((0, 0, r - 2.5), (back, up, 4), (back, -36.5, 4))
    ]
    solid = plate(parts, t)
    part = Part("TR-L-210", "Yoke outer arm", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock=f"{t:g} mm plate")
    bush_seat(part, (0, 0, 0), "+z", "bearing", AXLE_BUSH, t)
    for x in ARM_TOP:
        part.clearance((x, TOP_Z, 0), "+z", "M3", t, note="top plate", tag="top plate")
    for z in ARM_REAR:
        part.clearance((REAR_X, z, 0), "+z", "M3", t, note="rear wall", tag="rear wall")
    for a in ARM_KEYS:
        part.hole((*L.polar(HUB_CIRCLE, a), 0), "+z", KEY_HOLE, t, through=True, note="key of a hub screw", tag="key")
    lighten(part, "-z", rim=3.2, floor=THIN)
    return part


# --- upper link: where the four stop blocks sit. They also hold its two plates apart ----------------------------------
def thigh_block(which: str) -> tuple[tuple[float, float], float]:
    """Back middle and viewing direction of a stop block, in the thigh's frame (along the thigh, forward).

    "back" and "front" end the pitch swing, at the rear wall and under the top plate. "bent" and "straight" end the
    knee's. Each is placed so that its face lies flat on its counterpart at the joint's hard angle.
    """
    kind, end = STOP_AT[which]
    hard, r, deep = L.limits(kind)[end][1], stop_lever(which), BLOCK[1]
    if kind == "pitch":                     # points in the leg frame at that angle, then turned back into the thigh
        at, look = ((-L.WALL_X + deep, -r), 180.0) if which == "back" else ((r, L.TOP[0] - deep), 90.0)
        turn = -(L.THIGH_A - hard)
        base = (0.0, 0.0)
    else:                                   # points in the lower link's frame
        at, look = ((r, -LINK_REAR - deep), 90.0) if which == "bent" else ((r, LINK_FRONT + deep), -90.0)
        turn = L.SHANK_A - hard - L.THIGH_A
        base = (L.THIGH_L, 0.0)
    c, s = L.polar(1.0, turn)
    return (base[0] + c * at[0] - s * at[1], base[1] + s * at[0] + c * at[1]), look + turn


def zero_knee() -> tuple[float, float]:
    """The knee's zero hole in the thigh's frame."""
    x, y = L.polar(ZERO_KNEE_R, L.SHANK_A - L.THIGH_A)
    return L.THIGH_L + x, y


BLOCKS = ("back", "front", "bent", "straight")
KNEE_RING, CRANK_RING = 12.0, 22.0          # outline of the plates round the bearings of the knee and of the crank
DRIVE_RIM = 5.8                             # from the circle of a drive's screws to the edge of the plate
THIGH_RIM = 1.6
THIGH_HIP = 21.5                            # outline of the inner plate round the hip pitch axis
THIGH_HIP_OUT = ((0.0, 0.0, 18.0), (3.5, 0.0, 18.0))        # of the outer one: it only holds the stub axle there
# Three stop blocks and two thin walls are one part, the frame between the plates. Its long wall runs along their rear
# edge, from the block "back" to the block "bent": here is its middle.
TIE_LINE = ((44.5, -25.0), (50.0, -27.0), (92.0, -28.8), (146.0, -21.0))
# Where it starts, beside the groove of the back block, a root leads it to the solid part.
TIE_ROOT = ((42.4, -20.5, 1.2), (43.2, -27.0, 0.8), (50.0, -26.8, 0.8))
TIE_T, TIE_EDGE = 1.6, 1.4                  # its thickness, and from its middle to the edge of the plates
TIED = ("front", "back", "bent")
# Behind that wall the outer plate runs on: thin metal that cools the knee drive. (u, n, radius)
HAUNCH = ((48.0, -24.0, 4.0), (66.0, -40.0, 8.0), (120.0, -40.0, 8.0), (147.0, -14.0, 6.0))
GUARD_R, GUARD_T = L.CRANK_R + 8.2, 1.4      # room for the tips of both cranks, all the way round
# Two screws hold the front guard. In the thigh's frame, clear of an X6. The second one goes through a tube of the
# frame.
GUARD_BOLTS = ((51.0, -20.0), (133.0, -15.0))


def knee_drive_loc(name: str) -> cq.Location:
    """The knee drive in the leg frame. One plug points to the hip, the other to the knee."""
    x, z = L.AXIS_K
    return L.drive_loc((x, L.KNEE_FACE, z), (0, -1, 0), (-x, 0, -z), plug_twist(name))


def in_front(body: cq.Workplane, low: float = 27.0) -> cq.Workplane:
    """What of an outline lies before the crank, the rod and the knee: the part that the guard goes round. It ends
    `low` degrees from the thigh's line, seen from the knee."""
    u, k = L.AXIS_U, L.THIGH_L
    c0, s0 = L.polar(200.0, 160.0)
    c1, s1 = L.polar(200.0, low)
    return body.intersect(cq.Workplane("XY").polyline(
        [(u, 0), (k, 0), (k + c1, s1), (k + c1, 200), (u + c0, 200), (u + c0, s0)]).close().extrude(1))


def _thigh_outline(station: float, hip: tuple[tuple[float, float, float], ...] = ((0.0, 0.0, THIGH_HIP),),
                   ) -> list[cq.Workplane]:
    """The parts of the outline that both plates share. `station`: radius around the knee drive's axis. `hip`: circles
    at the pitch axis."""
    u, knee = L.AXIS_U, L.THIGH_L
    back, front, bent, straight = (block_circles(w) for w in BLOCKS)
    # wide all the way: a sideways push on the foot bends the two plates in opposite directions, each in its own plane
    return [
        # An X6 needs a larger ring, but only the ring itself: the lower edge of the yoke's rear wall is close.
        hull(*hip, (u, 0, min(station, X4.housing_screws.circle / 2 + DRIVE_RIM))),
        hull((u, 0, station)),
        hull(*hip, *back),
        hull(*hip, *front),
        hull((30, 0, 5), *front, (72, 31.0, 3)),                                # no notch where the ear begins
        hull((u, 0, station), (knee, 0, KNEE_RING)),
        hull((knee, -3, 11), *bent, (u + 25, -8, 8)),
        hull((knee, 0, KNEE_RING), *straight),
        hull((0, 0, 10), (u, 0, 10), *[(*at, TIE_EDGE) for at in TIE_LINE[:3]]),
        hull((u, 0, 10), (knee - 15, 0, 8), *[(*at, TIE_EDGE) for at in TIE_LINE[2:]]),
        in_front(hull((u, 0, GUARD_R + GUARD_T + 0.4), (knee, 0, GUARD_R + GUARD_T + 0.4)), 10.0),  # beside the guard
    ]


def _hip_ribs(front: tuple[float, float], back: tuple[float, float],
              rims: tuple[float, float] = (25.6, -23.8)) -> list[cq.Workplane]:
    """Ribs from the pitch axis to the two upper stop blocks, and a wider rim up to there. The bushing at the outer end
    of the axis hardly holds the plate upright, so everything that twists the leg bends the plates here."""
    return [_rib((0, 0), front, 3.0), _rib((0, 0), back, 3.0), _rib((8.4, rims[0]), (25.3, 33.3), 3.5),
            _rib((15.0, rims[1]), (31.3, -28.0), 3.5),
            # The front rim is bent most beside the front stop block and at its waist beside the guard: 5.5 mm wide at
            # the block, 3.5 mm until behind the guard's edge, without a step.
            hull((36.0, 33.4, 3.4), (50.0, 33.7, 2.05)), hull((50.0, 33.7, 2.05), (71.5, 32.4, 1.75)),
            hull((71.5, 32.4, 1.75), (79.0, 35.0, 1.6)), hull((79.0, 35.0, 1.6), (90.0, 37.2, 0.8))]


def _block_seats() -> list[cq.Workplane]:
    """What stays thick on both plates: a rim round the recesses of the stop blocks."""
    return [_at_block(w, _block_outline(RIM, 1.0)) for w in BLOCKS]


def _thigh_common(part: Part, *, bolts: str) -> None:
    """Recesses and screws of the four stop blocks, and the screws of the guards. The inner plate has the threads."""
    t, tap = L.PLATE, bolts == "tap"
    part.solid = less(part.solid, [block_seat(w, (-1, SEAT) if tap else (t - SEAT, t + 1)) for w in BLOCKS])
    for which in BLOCKS:
        at = in_block(which, BLOCK_BOLT)
        if tap:
            part.tap((*at, SEAT), "+z", "M3", t - SEAT, through=True, note="stop block", tag=f"block {which}")
        else:
            part.clearance((*at, 0), "+z", "M3", t - SEAT, head="socket", head_depth=BLOCK_HEAD, note="stop block",
                           tag=f"block {which}")
    for at in GUARD_BOLTS:
        if tap:
            part.tap((*at, 0), "+z", "M3", t, through=True, note="guard", tag="guards")
        else:
            part.clearance((*at, 0), "+z", "M3", t, head="socket", head_depth=BLOCK_HEAD, note="guard", tag="guards")


@made
def link_frame() -> Part:
    """Stands between the two plates of the upper link and holds them together, so that a sideways push on the foot does
    not shift them against each other. Three of the four stop blocks are part of it, and its long wall closes the rear.
    Everything is cut along z."""
    long, low = BLOCK[2], SEAT + BLOCK_AIR
    (u1, n1), (u2, n2) = thigh_block("back")[0], thigh_block("front")[0]
    web = (u1 - 0.8, n1 - 1.0), (u2 + 0.8, n2 + 1.0)
    walls = [hull((*a, TIE_T / 2), (*b, TIE_T / 2)) for a, b in zip(TIE_LINE, TIE_LINE[1:])]
    outline = [*walls, hull((*web[0], TIE_T / 2), (*web[1], TIE_T / 2)), hull(*TIE_ROOT),
               *[_at_block(k, _block_outline(0.0, 1.0)) for k in TIED]]
    backs = _block_outline(0.0, long).intersect(box((-20, 20), (-1, BLOCK_STEP), (0, long)))
    solid = join(plate(outline, long - 2 * low, 3.0).translate((0, 0, low)), *[_at_block(k, backs) for k in TIED])
    (u, n), half = GUARD_BOLTS[1], EAR - 0.1                                    # a tube between the ears of the guard
    tube = plate([*walls, hull((u, n, 3.5), (u + 0.8, n - 8.0, 0.8))], 2 * half, 3.0)
    solid = solid.union(tube.translate((0, 0, long / 2 - half)))
    solid = less(solid, [ring(3.4, 0, (0, long), (u, n)),
                         *[_at_block(k, groove(BLOCK[1], STOP_PROUD[k], long)) for k in TIED]])
    stand = ", ".join(f"{STOP_PROUD[k]:g} mm in the {k} one" for k in TIED)
    part = Part("TR-L-306", "Upper link frame", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="30 mm plate",
                notes=(f"The {STOP_D:g} mm urethane rods stand out of their grooves: {stand}. Depth of the grooves "
                       "±0.1.",
                       f"Height of the three blocks {long:g} ±0.03 mm, walls {TIE_T:g} mm."))
    for which in TIED:
        part.clearance((*in_block(which, BLOCK_BOLT), 0), "+z", "M3", long, tag="bolt")
    return part


@made
def thigh_outer(name: str = "X4") -> Part:
    """Outer plate of the upper link; it carries the knee drive. Part x runs hip to knee, y forward, z inboard; z = 0 is
    the outside."""
    d, t = DRIVES[name], L.PLATE
    parts = [*_thigh_outline(d.housing_screws.circle / 2 + DRIVE_RIM, THIGH_HIP_OUT), hull(*HAUNCH),
             hull((L.THIGH_L, 0, 8.5), (*zero_knee(), 5.4))]
    solid = plate(parts, t)
    only = ("Only for a knee with an X6.",) if name == "X6" else ()
    part = Part("TR-L-301" if name == "X4" else "TR-L-305", f"Upper link outer plate {name}", solid, material=HARD_ALU,
                process="mill", finish=ANODIZED, stock="6 mm plate",
                notes=(*only, FLATNESS.format("The outside", d.body_d),
                       f"Knee bore {L.THIGH_L - L.AXIS_U:g} ±0.02 from the middle of the drive's dowels.",
                       SEATS.format(SEAT)))
    cut_axle_seat(part, (0, 0), 0.0, "+z", t)
    housing_mount(part, d, L.thigh(L.THIGH_OUT[0]).inverse * knee_drive_loc(name))
    bush_seat(part, (L.THIGH_L, 0, t), "-z", "knee bearing")
    _thigh_common(part, bolts="clearance")
    part.hole((*ZERO_THIGH, 0), "+z", ZERO_D + 1.0, t, through=True, note="zero pin passes", tag="zero pitch")
    part.hole((*zero_knee(), 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin, knee", tag="zero knee")
    sensor(part, SENSOR_KNEE, 0.0, "+z")
    # Where a pocket passes a screw so closely that the mill leaves a knife edge, the metal stays.
    # The first two: a push at the foot from the side bends the rib that runs from the drive past the guard's screw to
    # the block behind the knee, and the rim behind that block.
    webs = [hull((*GUARD_BOLTS[1], 6.5), (143.0, -20.0, 5.0)), hull((164.0, -25.6, 1.6), (178.0, -18.2, 1.6)),
            hull((L.THIGH_L + 18.0, -16.0, 8.0)),                               # the corner behind the zero pin's ear
            hull((L.THIGH_L, 0.0, 3.5), (212.0, 2.0, 2.5), (204.0, -8.0, 2.0))]     # a knee stop: bearing to block
    if name == "X4":
        webs.append(hull((76.0, 24.0, 2.5), (72.0, 32.0, 2.0)))
        # Two bridges from the drive to the tubes round the screws of the front guard: when the robot falls on its
        # bumper, the drive leans on the plate, and the short floors between them would bend too sharply.
        webs += [hull((L.AXIS_U + s * 24.0, n, r), (*bolt, r - 0.4)) for s, n, r, bolt in (
            (-1, -13.0, 3.2, GUARD_BOLTS[0]), (1, -2.0, 4.4, GUARD_BOLTS[1]))]
    # In the same fall the plate bends between the drive and the hip: a wider rim in front, and metal behind the hip
    webs += [hull((42.0, 28.5, 2.5), (38.5, 21.0, 2.5), (68.0, 31.5, 2.0)), hull((9.0, -19.0, 3.5), (24.0, -21.5, 3.5))]
    lighten(part, "+z", *_block_seats(), *webs,
            hull(*[(x, y, r - THIGH_RIM) for x, y, r in THIGH_HIP_OUT]),        # solid round the holes for the key
            *_hip_ribs((25.0, 26.0), L.polar(38.0, -14.0), (22.7, -21.9)), rim=THIGH_RIM, small=2.0, smallest=40.0,
            floor=FLOOR if name == "X6" else THIN)
    return part


THIGH_HUB_TURN = 0.0


@made
def thigh_inner() -> Part:
    """Inner plate of the upper link; the pitch drive turns it. Part x runs hip to knee, y forward, z inboard; z = 0 is
    the inside."""
    t, u = L.PLATE, L.AXIS_U
    solid = plate(_thigh_outline(CRANK_RING), t)
    part = Part("TR-L-302", "Upper link inner plate", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="6 mm plate", notes=(f"The two bearing bores {L.THIGH_L - L.AXIS_U:g} ±0.02 from each other.",
                                           SEATS.format(SEAT)))
    cut_hub_pattern(part, (0, 0), THIGH_HUB_TURN, 0.0, t, into="+z", sunk=HUB_SUNK)
    bush_seat(part, (u, 0, 0), "+z", "crank bearing")
    bush_seat(part, (L.THIGH_L, 0, 0), "+z", "knee bearing")
    _thigh_common(part, bolts="tap")
    part.hole((*ZERO_THIGH, 0), "+z", ZERO_D, t, through=True, fit="H7", note="zero pin, pitch", tag="zero pitch")
    # The rod pulls crank and knee together: a rib from bearing to bearing takes that, not the thin floor.
    lighten(part, "-z", *_block_seats(), hull((u, 0, RIB / 2), (L.THIGH_L, 0, RIB / 2)),
            *_hip_ribs((25.0, 26.0), (29.0, -19.0)), hull((L.THIGH_L, -6.0, 6.0), (L.THIGH_L + 14.0, -8.0, 4.5)),
            rim=THIGH_RIM, small=2.0, smallest=40.0, floor=THIN)
    return part


# --- knee crank: one part with a slot for the rod. A hardened pin in its core runs in a lined bushing -----------------
PIN_D, PIN_L, LINK_PIN_L = 6.0, 20.0, 16.0  # hardened pins: one in the crank, a shorter one in the lower link
PIN_MOUTH = 0.5                             # chamfer of the shorter one's two holes: it turns a little under load, and
                                            # a sharp edge would yield
CORE_R, CRANK_TIP = 8.5, 6.8                # radius of the crank's core, and round the rod's pin
CRANK_HUB_TURN = 49.0 - 90.0                # turns the hub pattern of an X4 so that few heads lie under the arm
CRANK_FLANGE, CRANK_PAD = 2.8, 8.2          # thickness under the heads of the hub's screws, height round its dowels
CRANK_FLANGE_X6 = 3.5                       # the same for an X6: M4 × 8 then reaches 4.5 mm into threads of 5 mm
CRANK_DOWEL_IN = 7.2                        # so deep the hub's dowels sit in the crank: 2.8 mm stand out
CRANK_ROUND = 1.6                           # mm, inner corner between flange and arm
SLOT_ROUND = 3.0                            # mm, inner corners of the slot: a 6 mm end mill from the side leaves them,
                                            # and the rod passes them. Sharp corners are weaker
JOURNAL_IN, JOURNAL_LONG = 10.0, 20.0       # the hardened pin: how deep it sits in the core, and its length


def _crank_body(foot: cq.Workplane, inside: float) -> cq.Workplane:
    """The crank above its flange: core, both cheeks and the slot. `inside`: radius of what turns in the hole of the
    outer plate. Everything lower than the plate's inner face has to stay within it."""
    t, gap, end = L.CRANK_HUB[0] - L.CRANK_HUB[1], 2 * L.ROD_HALF, L.CRANK_HUB[0] - L.CRANK_BEARING[1]
    arm, tip = L.CRANK_HUB[0] - L.CRANK_ARM, (L.CRANK_R, 0, CRANK_TIP)
    thick = hull((0, 0, CORE_R + 1.5), tip, height=t).cut(ring(200.0, 2 * inside, (-1.0, arm)))
    slim = hull((0, 0, CORE_R), tip, start=t + gap, height=end - t - gap)
    core = hull((0, 0, CORE_R), tip, start=t - 0.5, height=gap + 1.0).intersect(
        box((-40, CORE_R), (-40, 40), (0, end)))
    # a round inner corner where the arm leaves the flange: it stays inside the hole of the outer plate
    r = CRANK_ROUND
    corner = (cq.Workplane("XZ").moveTo(inside - 1.0, arm).lineTo(inside + r, arm)
              .threePointArc((inside + r * (1 - math.sqrt(0.5)), arm - r * (1 - math.sqrt(0.5))), (inside, arm - r))
              .lineTo(inside - 1.0, arm - r).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    corner = corner.intersect(hull((0, 0, CORE_R + 1.5), tip, height=t))
    q = SLOT_ROUND
    slot = box((CORE_R - 0.5, CORE_R + q), (-40, 40), (t - 0.5, t + gap + 0.5)).cut(
        box((CORE_R, CORE_R + 2 * q), (-40, 40), (t, t + gap)).edges("|Y and <X").fillet(q))
    slot = slot.intersect(hull((0, 0, CORE_R), tip, start=t - 0.5, height=gap + 1.0))
    return join(foot, thick, core, slim, corner, slot)


def _crank_pins(part: Part) -> None:
    """The holes for the rod's pin and for the journal, the same with every drive."""
    t, end = L.CRANK_HUB[0] - L.CRANK_HUB[1], L.CRANK_HUB[0] - L.CRANK_BEARING[1]
    part.hole((L.CRANK_R, 0, end), "-z", PIN_D, end - t - 2 * L.ROD_HALF, through=True, fit="H7", note="rod pin",
              tag="pin")
    part.hole((L.CRANK_R, 0, t), "-z", PIN_D, 4.1, fit="H7", note="rod pin, flat bottom, in one pass with the hole "
              "opposite", tag="pin")
    if t - (L.CRANK_HUB[0] - L.CRANK_ARM) > 4.1:
        part.hole((L.CRANK_R, 0, t), "-z", 3.0, t, through=True, note="to push the pin out")
    part.hole((0, 0, end), "-z", BUSH[0], JOURNAL_IN, fit="H7", note="journal, glued in", tag="journal")
    part.hole((0, 0, 0), "+z", 10.0, end - JOURNAL_IN - 2.0, note="saves weight", tag="hollow")


def crank_turn(name: str) -> float:
    """How far the holes of the drive's hub are turned, so that only two of its screws would lie under the crank's arm.
    They are left out."""
    return CRANK_HUB_TURN if name == "X4" else 15.0 - DRIVES[name].hub_screws.angles[0]


@made
def crank(name: str = "X4") -> Part:
    """Turned by the knee drive. Part x points to the rod's pin, z inboard, z = 0 touches the drive's hub."""
    d, turn = DRIVES[name], crank_turn(name)
    circle, angles = d.hub_screws.circle / 2, [a + turn for a in d.hub_screws.angles]
    if name == "X4":
        pads = [hull((0, 0, 4.5), (*L.polar(HUB_CIRCLE, a + turn), 3.2)) for a in HUB_PINS]
        foot = join(plate([hull((0, 0, HUB_EDGE / 2))], CRANK_FLANGE),
                    plate([hull((0, 0, CORE_R + 0.5)), *pads], CRANK_PAD, 1.6))   # small corners: screw heads
        inside, height, held, only = HUB_EDGE / 2, CRANK_FLANGE, {"size": "M3"}, ()
    else:                                   # no dowels: a collar round the hub holds the crank in the middle
        inside, height, held = d.hub_d / 2 + X6_COLLAR, CRANK_FLANGE_X6, {"size": "M4", "head": "flat"}
        foot = join(ring(2 * inside, 0, (0, height)).faces(">Z").edges().chamfer(1.8),       # clear of the link frame
                    ring(2 * inside, d.hub_d, (0.5 - d.hub_h, 0.5)))
        only = ("Only for a knee with an X6.",
                f"The collar fits over the hub of the drive: bore {d.hub_d:g} +0.03/0 mm.")
    ring_ = "dowels" if name == "X4" else "collar"
    part = Part("TR-L-401" if name == "X4" else "TR-L-402", f"Crank {name}", _crank_body(foot, inside),
                material=HARD_ALU, process="mill", finish=RAW, stock="30 mm plate",
                notes=(*only,
                       f"Pin hole {L.CRANK_R:g} ±0.02 from the middle of the {ring_} and from the journal's bore.",
                       f"The slot is {2 * L.ROD_HALF:g} +0.1/0 mm wide, cut from the side, inner corners "
                       f"R{SLOT_ROUND - 1:g} to R{SLOT_ROUND:g}."))
    for x, y in (L.polar(circle, a) for a in angles):
        if x < 0 or abs(y) > CORE_R + 1.5:  # the others would lie under the arm
            part.clearance((x, y, height), "-z", depth=height, note="hub screw", tag="hub", **held)
    for a in HUB_PINS if name == "X4" else ():
        part.hole((*L.polar(HUB_CIRCLE, a + turn), 0), "+z", 3.0, CRANK_DOWEL_IN, fit="H7", note="hub dowel",
                  tag="hub pin")
    _crank_pins(part)
    return part


# --- rod --------------------------------------------------------------------------------------------------------------
ROD_BAR = (8.0, 6.0)                        # width in the leg plane, thickness
ROD_EYE, ROD_EYE_W = 6.4, 11.6              # radius and width of its two eyes
ROD_BUSH = (6.0, 8.0, 10.0)                 # its lined bushings: bore, outside, length


@made
def rod() -> Part:
    """From the crank to the lower link. Part x runs from the upper to the lower eye, z = 0 is its middle."""
    w, t = ROD_BAR
    long = (L.ROD_L, 0.0)
    flat = plate([hull((0, 0, ROD_EYE - 0.3)), hull((*long, ROD_EYE - 0.3)), hull((0, 0, w / 2), (*long, w / 2))],
                 t, 5.0)
    solid = join(flat.translate((0, 0, -t / 2)),
                 *[ring(2 * ROD_EYE, 0, (-ROD_EYE_W / 2, ROD_EYE_W / 2), at) for at in ((0.0, 0.0), long)])
    part = Part("TR-L-403", "Rod", solid, material=HARD_ALU, process="mill", finish=ANODIZED, stock="12 mm plate",
                notes=(f"The two bores {L.ROD_L:g} ±0.02 from each other and parallel within 0.02 mm.",))
    for at in ((0.0, 0.0), long):
        part.hole((*at, ROD_EYE_W / 2), "-z", ROD_BUSH[1], ROD_EYE_W, through=True, fit="H7", note="plain bushing",
                  tag="bushing")
    return part


# --- lower link: an open box milled from one side, and a cover --------------------------------------------------------
LINK_BASE = L.LINK_OUT[0] - L.LINK_IN[0]    # height of the box
LINK_T = L.LINK_IN[0] - L.LINK_IN[1]        # thickness of the cover
LINK_THICK = L.LINK_OUT[0] - L.LINK_OUT[1]  # floor of the box where pins sit
LINK_SKIN, LINK_WALL = THIN, 1.4            # floor and walls of the box elsewhere
KNEE_PIN_L = 40.0                           # hardened pin of the knee, glued into the box
KNEE_BOSS, KNEE_TUBE = 11.5, 6.8            # radius of the link round it: outline, and the tube inside the box
WASHER = (8.0, 18.0, 1.5)                   # two of them on each side of the knee
ANKLE_STOP = L.ROBOT["geometry"]["foot"]["ankle_range_deg"][1]
# Below the ankle the link ends in a tongue. It stands between the foot's two ears and between its two springs.
ANKLE_PIN_L = 32.0                          # its hardened pin turns in the foot's bushings; a set screw in the link
                                            # holds it
ANKLE_R, TONGUE, TONGUE_R = 7.1, 16.0, 4.3  # radius round the ankle; length of the tongue below it, radius at its end
ANKLE_BOSS = 8.0                            # so high the box is solid round the pin
ANKLE_LOCK = 5.2                            # height of the set screw above the outside of the box
# A stock spring, DIN 2098 1.25 x 10 x 29.5: 4.51 N/mm, shortest working length 10.8 mm (RS PRO data sheet)
SPRING = {"wire": 1.25, "mean_d": 10.0, "active": 5.5, "free": 29.5, "shortest": 10.8, "rate": 4.51}
SPRING_LONG, SPRING_Z = 18.4, -14.8         # their length at zero, and their axis: along x, so far below the ankle
SPRING_BORE = SPRING["mean_d"] + SPRING["wire"] + 0.6      # the trough in the foot, 0.3 mm of air all round
SPRING_MOUTH = 11.0                         # width of the opening above them
SPRING_OPEN = 14.0                          # so far from the middle the trough is as wide as the spring
MOUTH_ROUND = 1.5                           # radius in the four corners of that opening: sharp ones would tear


def to_shank(point: tuple[float, float]) -> tuple[float, float]:
    """A point near the ankle, (forward, up) from the ankle at the zero pose, in the lower link's frame."""
    c, s = L.polar(1.0, -L.SHANK_A)
    return L.SHANK_L + c * point[0] - s * point[1], s * point[0] + c * point[1]


KNEE_PIN = L.polar(L.CRANK_R, L.CRANK_A - L.SHANK_A)                        # where the rod's pin sits
FRONT_WALL_END = (-22.3, 12.2)              # the front wall runs on past the knee and stiffens the crank arm


def _half(x: float, side: int) -> float:
    """Half width of the link's shank at x, on its front (side = 1) or rear side (-1)."""
    start = LINK_FRONT if side > 0 else LINK_REAR
    return start + max(x - 50.0, 0.0) / (L.SHANK_L - 50.0) * (ANKLE_R - start)


# The cover's screws. The first four stand round the place where the knee stops press
COVER_BOLTS = (*((x, s * (_half(x, s) - 4.4)) for x, s in ((23.0, -1), (14.0, 1), (51.5, -1), (42.5, 1), (90.0, -1),
                                                         (71.0, 1), (131.0, -1), (110.0, 1))), (166.0, 0.0))
COVER_BOSS = 3.0                            # radius of the pillars round their threads


def _link_outline() -> list[cq.Workplane]:
    """What box and cover share."""
    rear, front, end = -LINK_REAR + 1.0, LINK_FRONT - 1.0, 50.0
    ankle = (L.SHANK_L, 0.0, ANKLE_R)
    return [
        hull((0, 0, KNEE_BOSS), (*KNEE_PIN, CRANK_TIP), (*FRONT_WALL_END, 1.0), (13, front, 1.0)),
        hull((0, 0, KNEE_BOSS), (13, rear, 1.0), (13, front, 1.0)),
        hull((13, rear, 1.0), (13, front, 1.0), (end, rear, 1.0), (end, front, 1.0)),
        hull((end, rear, 1.0), (end, front, 1.0), ankle),
        hull((*to_shank((0.0, -5.0)), TONGUE_R), (*to_shank((0.0, -TONGUE)), TONGUE_R)),        # sides for the springs
    ]


# Where the knee stops press, the walls are thicker: along the link from and to, on its rear and on its front side.
STOP_PADS = ((26.0, 47.0, -1), (20.5, 41.0, 1))
PAD_WALL = 3.6
# Between the knee and the first two screws of the cover walls of 1.4 mm would be the weakest places of the link: the
# rear one is 3 mm thick, and in front it is solid.
KNEE_WALLS = [hull((12.0, -LINK_REAR + 2.2, 0.8), (23.0, -LINK_REAR + 2.2, 0.8)),
              hull((3.0, 8.0, 1.0), (13.0, 7.5, 1.0), (12.0, 5.0, 1.0), (5.0, 4.0, 1.0))]


def _pads() -> list[cq.Workplane]:
    return [box((a, b), tuple(sorted((s * w, s * (w - PAD_WALL)))), (0, 1))
            for a, b, s in STOP_PADS for w in (LINK_FRONT if s > 0 else LINK_REAR,)]


def _rod_pin_hole(part: Part, z: float, into: str, fit: str, thick: float) -> None:
    part.add(common.Feature("hole", (*KNEE_PIN, z), common.vector(into), PIN_D, 2.2, fit=fit, tag="pin",
                            countersink=PIN_D + 2 * PIN_MOUTH, note="rod pin, flat bottom"))
    part.hole((*KNEE_PIN, z), into, 3.0, thick, through=True, note="to push the pin out")


@made
def link_box() -> Part:
    """The lower link: floor outboard, walls all round, open inboard. Part x runs knee to ankle, y forward, z inboard;
    z = 0 is the outside."""
    face = plate(_link_outline(), 1.0, 3.2).faces("<Z").val()
    pillars = [hull((x, y, COVER_BOSS)) for x, y in COVER_BOLTS]
    tube = [hull((0, 0, KNEE_TUBE)), hull((-1.0, 0, 1.0), (3.0, 9.5, 1.0)), hull((2.0, -3, 1.0), (12.0, -9.0, 1.0)),
            *KNEE_WALLS]
    # the arm is open to the rear and at its tip: there the rod swings. A wall closes the box beside this opening
    def arm(wall: float) -> cq.Workplane:
        return hull((*KNEE_PIN, 7.4 + wall), (-60, 4.6, 7.4 + wall), (-60, -40, 5),
                    (-KNEE_TUBE - 3.0, -40, 3.0 + wall), (-KNEE_TUBE - 3.0, -3, 3.0 + wall))
    ankle = hull((L.SHANK_L, 0, ANKLE_R + 1.0))
    pockets = open_areas(face, [*tube, *_pads(), *pillars, ankle, arm(LINK_WALL)], LINK_WALL, CORNER, 25.0)
    solid = milled(stretched(face, LINK_BASE), [stretched(a, LINK_BASE, LINK_SKIN) for a in pockets], LINK_SKIN)
    solid = less(solid, [round_floor(_slab(arm(0.0), LINK_THICK, LINK_BASE + 1), LINK_THICK),
                         _slab(hull((L.SHANK_L, 0, ANKLE_R - LINK_WALL)), ANKLE_BOSS, LINK_BASE + 1)])
    solid = solid.union(ring(11.0, 0, (LINK_SKIN - 0.5, LINK_THICK), (ZERO_KNEE_R, 0.0)))
    part = Part("TR-L-501", "Lower link, box", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock="16 mm plate",
                notes=(f"Rod pin hole {L.CRANK_R:g} ±0.02 and ankle hole {L.SHANK_L:.2f} ±0.03 from the knee bore.",
                       f"Pocket: floor {LINK_SKIN:g} ±0.1, radius between floor and wall {FLOOR_R:g}, walls "
                       f"{LINK_WALL:g}, corner radius {CORNER:g} mm, outline "
                       "from the STEP file ±0.2 mm."))
    part.hole((0, 0, 0), "+z", BUSH[0], LINK_BASE, through=True, fit="H7", note="knee pin, glued in", tag="axle")
    _rod_pin_hole(part, LINK_THICK, "-z", "H7", LINK_THICK)
    part.hole((L.SHANK_L, 0, 0), "+z", PIN_D, ANKLE_BOSS, through=True, fit="H7", note="ankle pin", tag="ankle")
    part.tap((L.SHANK_L, -ANKLE_R, ANKLE_LOCK), "+y", "M3", ANKLE_R - PIN_D / 2, through=True,
             note="set screw on the ankle pin", tag="lock")  # from the rear edge: there a key has room
    for at in COVER_BOLTS:
        part.tap((*at, LINK_BASE), "-z", "M3", 7.5, note="cover", tag="cover")
    part.hole((ZERO_KNEE_R, 0, 0), "+z", ZERO_D, LINK_THICK, through=True, fit="H7", note="zero pin, knee",
              tag="zero knee")
    return part


@made
def link_cover() -> Part:
    """Closes the box and holds the second end of both pins. Frame as the box, z = 0 lies on it."""
    flat = plate(_link_outline(), 1.0, 3.2)
    face, t = flat.faces("<Z").val(), LINK_T
    keep = [hull((0, 0, KNEE_BOSS), (*KNEE_PIN, CRANK_TIP), (*FRONT_WALL_END, 1.0)),
            hull((L.SHANK_L, 0, ANKLE_R + 1.0)), *_pads(), *KNEE_WALLS, *[hull((x, y, 4.6)) for x, y in COVER_BOLTS]]
    high = open_areas(face, keep, LINK_WALL, CORNER, 25.0)
    solid = less(stretched(face, t), [stretched(a, t - LINK_SKIN + 1, -1) for a in high])
    part = Part("TR-L-502", "Lower link, cover", solid, material=HARD_ALU, process="mill", finish=ANODIZED,
                stock=f"{t:g} mm plate",
                notes=(f"Rod pin hole {L.CRANK_R:g} ±0.02 and ankle hole {L.SHANK_L:.2f} ±0.03 from the knee bore.",
                       f"Pockets on the inner side: floor {LINK_SKIN:g} ±0.1, corner radius {CORNER:g} mm, outline "
                       "from the STEP file ±0.2 mm."))
    part.hole((0, 0, 0), "+z", BUSH[0], t, through=True, fit=SLIP, note="knee pin", tag="axle")
    _rod_pin_hole(part, 0.0, "+z", SLIP, t)
    part.hole((L.SHANK_L, 0, 0), "+z", PIN_D, t, through=True, fit=LOOSE, note="ankle pin", tag="ankle")
    for at in COVER_BOLTS:
        part.clearance((*at, t), "-z", "M3", t, head="flat", note="box", tag="cover")
    return part


# --- foot: x forward, y outboard, z up from the ankle -----------------------------------------------------------------
# A printed box with two ears for the ankle. The soft sole goes over it like a shoe: no screw, no glue, no tool.
FOOT_TOP, FOOT_LOW = -14.0, -22.5           # upper and lower face of the box: below it lie 13.5 mm of rubber
FOOT_DECK, FOOT_WALL, FOOT_BASE, FOOT_RIB = 1.5, 1.5, 1.5, 1.3             # its top, sides, bottom and ribs
ANKLE_BUSH = (6.0, 8.0, 8.0)                # lined bushings of the ankle, one in each ear
EAR_IN = L.LINK_OUT[0] + 0.4                # inner face of the ears: 0.2 mm of air beside the link's thicker side
EAR_R, EAR_FOOT = 7.6, 14.0                 # radius of an ear round the ankle, half its length below the deck
EAR_FLAT, ROOF_END = 8.5, -2.0              # half its length outside; how high the roof over ears and blocks ends
JAWS, END_WALL = 2.8, 4.4                   # behind each spring: room for the pliers, and the wall that ties both sides
                                            # of the foot together
STOP_AIR = 0.05                             # mm between the tongue and the wall that stops it, at the end of the swing
# the link above the ankle, with air: radius there (outside the curve between its end and its tongue), so far up, radius
# there
SHANK_ROOM = ANKLE_R + 1.25, 30.0, ANKLE_R + 1.8
SLOT_GROOVE = 2.4                           # radius of the groove where that wall meets an ear: a sharp edge would tear
SLOT_TOP = math.sqrt(SHANK_ROOM[0] ** 2 - (TONGUE_R + STOP_AIR) ** 2)       # so far below the ankle that wall begins
SHOE_SKIN, SHOE_LIP = 2.6, 2.6              # rubber beside the box, and how far the rim reaches over its top
SHOE_TREAD, SHOE_FLAT = 4.5, 7.0            # rubber below the cells, half width of the flat tread
CELL_D, CELL_X, CELL_Y, CELL_R = 11.0, 13.0, 12.5, 13.2     # cells make the sole soft: diameter, distances, how far out
SOLE_TOP = FOOT_TOP + 2.0                   # upper edge of the rim
SOLE_DOWN = L.SOLE_R - math.sqrt(L.SOLE_R ** 2 - SHOE_FLAT ** 2)            # so much lower lies its round part
BUSH_MPA = 250.0                            # static limit of PTFE composite bushings (SKF)
# Holes in the bottom of the box: here the powder of the printer comes out. Two in each room, none of them at a rib
POWDER = tuple((s * x, t * y) for x, y in ((14.5, 14.2), (27.0, 14.2), (33.0, 5.0)) for s in (-1, 1) for t in (-1, 1))


def _upright(body: cq.Workplane, y0: float, y1: float) -> cq.Workplane:
    """A 1 mm high outline whose y is up, stretched from y0 to y1 across the leg."""
    flat = body.faces("<Z").val()
    solid = cq.Solid.extrudeLinear(flat.outerWire(), flat.innerWires(), cq.Vector(0, 0, y1 - y0))
    return cq.Workplane(obj=solid.rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)).translate((0, y1, 0))


def _groove(square: float, way: float, off: float, y: float, start: float, end: float) -> cq.Workplane:
    """A round groove from start to end in the direction `way`, `off` beside the ankle in the direction `square` (both
    in degrees), with a ball at either end."""
    (dx, dz), (nx, nz), r = L.polar(1.0, way), L.polar(off, square), SLOT_GROOVE
    ends = [cq.Vector(nx + t * dx, y, nz + t * dz) for t in (start, end)]
    stem = cq.Solid.makeCylinder(r, end - start, ends[0], cq.Vector(dx, 0, dz))
    balls = [cq.Workplane("XY").sphere(r).val().moved(cq.Location(e)) for e in ends]
    return cq.Workplane(obj=stem.fuse(*balls).clean())


def _capsule(r: float, low: float, high: float, down: float = 0.0) -> cq.Workplane:
    """The capsule of the training model's foot with another radius, `down` lower, between two heights. The lower one is
    a little shorter: it reaches exactly as far from the ankle."""
    z = -L.SOLE_DROP - down
    half = math.sqrt((L.SOLE_STRAIGHT / 2) ** 2 + L.SOLE_DROP ** 2 - z ** 2)
    body = cq.Workplane("YZ").workplane(offset=-half).circle(r).extrude(2 * half)
    for s in (-1, 1):       # "XZ" puts the poles of the spheres where they get cut off. A pole leaves a hole in the STL
        body = body.union(cq.Workplane("XZ").sphere(r).translate((s * half, 0, 0)))
    return body.translate((0, 0, z)).intersect(box((-60, 60), (-60, 60), (low, high)))


def _swing() -> list[cq.Workplane]:
    """The room of the lower link's end in the foot, from stop to stop: its tongue and what stands above the ankle. In
    the tongue's last positions its whole side meets the wall. Everywhere else is air."""
    ends = [side * ANKLE_STOP - 90.0 for side in (-1, 1)]
    out = [hull((0, 0, TONGUE_R + STOP_AIR), (*L.polar(TONGUE, a), TONGUE_R + STOP_AIR)) for a in ends]
    out.append(hull((0, 0, 0), *[(*L.polar(40.0, a), 0) for a in ends]).intersect(
        ring(2 * (TONGUE + TONGUE_R + 0.3), 0, (0, 1))))
    r0, far, r1 = SHANK_ROOM
    out += [hull((0, 0, r0), (*L.polar(far, L.SHANK_A + 180.0 + k / 4 * ANKLE_STOP), r1)) for k in range(-4, 5)]
    return out


@made
def foot_core() -> Part:
    """The box, two ears for the bushings, and between them the room for the link's tongue and the two springs. The ears
    are solid down to the bottom of the box: what they carry never hangs on the deck alone."""
    out = L.SOLE_R - SHOE_SKIN - 0.1
    inside = _capsule(out, FOOT_LOW, FOOT_TOP)
    shell = inside.cut(_capsule(out - FOOT_WALL, FOOT_LOW + FOOT_BASE, FOOT_TOP - FOOT_DECK))
    ear_out = EAR_IN + ANKLE_BUSH[2]
    deep = TONGUE_R + SPRING_LONG + 0.1     # where the springs end
    # one roof over the ears and over the blocks between them
    roof = hull((0, 0, EAR_R), *[(s * (deep + JAWS + END_WALL - 1.0), z, 1.0) for s in (-1, 1)
                                 for z in (ROOF_END - 1.0, FOOT_LOW + 1.0)])
    # An ear is wide where it meets the block and gets narrower outward, without a corner where it could tear.
    plan = hull(*[(s * x, y, 1.5) for s in (-1, 1) for x, y in ((deep + 2.0, EAR_IN), (EAR_FLAT, ear_out - 1.5))],
                start=FOOT_TOP - 0.5, height=40.0)
    high, half = (FOOT_LOW, FOOT_TOP), FOOT_RIB / 2
    ear = _upright(roof, EAR_IN, ear_out).intersect(plan).union(box((-EAR_FOOT, EAR_FOOT), (EAR_IN, ear_out), high))
    ribs = [box((-45, 45), (y - half, y + half), high) for y in (-EAR_IN - 0.9, EAR_IN + 0.9)]
    ribs += [box((x - half, x + half), (-25, 25), high) for x in (-EAR_FOOT + 1.0, EAR_FOOT - 1.0)]
    ribs += [box(x, (-half, half), high) for x in ((-45, -deep), (deep, 45))]
    # Solid nylon between the ears and the walls: a hollow there would have no way out for the powder.
    ribs += [box((-EAR_FOOT, EAR_FOOT), sorted((s * ear_out, s * 25.0)), high) for s in (-1, 1)]
    solid = join(shell, _upright(roof, -EAR_IN - 1.6, EAR_IN + 1.6), ear, ear.mirror("XZ"),
                 join(*ribs).intersect(inside))
    room = [_upright(b, -EAR_IN, EAR_IN) for b in _swing()]
    # Round grooves in the ears, along the walls that stop the tongue and along the top of the front blocks, where the
    # shank leans over them: the ears hold the blocks there, and a sharp corner would tear.
    r0, far, r1 = SHANK_ROOM
    lean = L.SHANK_A + 180.0 - ANKLE_STOP - math.degrees(math.asin((r1 - r0) / far))
    for y in (0.1 - EAR_IN, EAR_IN - 0.1):
        room += [_groove(side * (ANKLE_STOP + 90.0) - 90.0, side * ANKLE_STOP - 90.0, TONGUE_R + STOP_AIR - SLOT_GROOVE,
                         y, 7.2, TONGUE) for side in (-1, 1)]
        room.append(_groove(lean - 90.0, lean, r0 - SLOT_GROOVE, y, 2.0, 8.0))
    # Troughs for the springs, open at the top: squeezed with pliers, a spring goes in from above. Its two ends stay
    # free for the jaws. Far out the mouth is a little narrower than the spring and keeps it from falling out.
    room.append(cq.Workplane("YZ", origin=(-deep, 0, SPRING_Z)).circle(SPRING_BORE / 2).extrude(2 * deep))
    room.append(box((-deep, deep), (-SPRING_MOUTH / 2, SPRING_MOUTH / 2), (SPRING_Z, EAR_R)))
    room.append(box((-SPRING_OPEN, SPRING_OPEN), (-SPRING_BORE / 2, SPRING_BORE / 2), (SPRING_Z, EAR_R)))
    # The mouth's corners are round above the springs. The rounds lie in the walls: a spring's end has to pass here.
    x, y = (v - MOUTH_ROUND * math.sqrt(0.5) for v in (deep, SPRING_MOUTH / 2))
    room += [ring(2 * MOUTH_ROUND, 0, (SPRING_Z + SPRING_BORE / 2, EAR_R), (s * x, t * y))
             for s in (-1, 1) for t in (-1, 1)]
    room.append(hull(*[(s * (deep + JAWS - 3.2), 0, 3.2) for s in (-1, 1)], start=SPRING_Z - 2.0, height=30.0))
    room += [ring(5.5, 0, (FOOT_LOW - 1, FOOT_LOW + FOOT_BASE + 0.5), at) for at in POWDER]
    part = Part("TR-L-601", "Foot", less(solid, room), material=NYLON, process="print",
                finish="as printed or dyed black",
                notes=("Load-bearing: solid nylon, no thinner walls. Blow all powder out of the box and the ears.",))
    for s in (-1, 1):
        part.hole((0, s * ear_out, 0), "-y" if s > 0 else "+y", ANKLE_BUSH[1], ANKLE_BUSH[2], through=True, fit="H8",
                  note="ankle bushing, glued in", tag="ankle")
    return part


def sole_cells() -> list[tuple[float, float]]:
    """Middles of the cells in the sole: three rows, the middle one under the line on which the foot stands."""
    rows = [((n + 0.5) * CELL_X, 0.0) for n in range(-4, 4)]
    rows += [(n * CELL_X, s * CELL_Y) for n in range(-3, 4) for s in (-1, 1)]
    return [(x, y) for x, y in rows if math.hypot(max(abs(x) - L.SOLE_STRAIGHT / 2, 0.0), y) < CELL_R]


def _sole_outside() -> cq.Workplane:
    """The capsule of the training model with a flat tread: a round one would get three times as stiff as the load
    grows."""
    r, floor = L.SOLE_R, -L.SOLE_DROP - L.SOLE_R
    return _capsule(r, floor, SOLE_TOP, SOLE_DOWN)


def _sole_inside() -> list[cq.Workplane]:
    """Room for the foot, the opening between the rims, and the cells."""
    r, low = L.SOLE_R, SHOE_TREAD - L.SOLE_DROP - L.SOLE_R
    skin = _capsule(r - SHOE_TREAD, low, FOOT_LOW + 1.0, SOLE_DOWN)             # an even skin round all cells
    return [_capsule(r - SHOE_SKIN, FOOT_LOW, FOOT_TOP),
            _capsule(r - SHOE_SKIN - SHOE_LIP, FOOT_TOP - 1.0, SOLE_TOP + 1.0),
            *[ring(CELL_D, 0, (-60, FOOT_LOW + 1.0), at).intersect(skin) for at in sole_cells()]]


@made
def sole() -> Part:
    """The wear part. Its rim turns in over the foot and holds it."""
    return Part("TR-L-603", "Sole", less(_sole_outside(), _sole_inside()), material=URETHANE, process="cast",
                finish="as cast, black",
                notes=("Wear part: order spares.", "40 Shore A. No bubbles larger than 1 mm in the tread."))


# Two printed halves in which anybody can cast the sole: the shell gives it its outside, the core its inside. The core
# hangs on a lid. Rubber fills the shell, then the core goes in, one end first, and the rest comes out of four holes.
MOLD_WALL, MOLD_EDGE, MOLD_PEG = 3.0, 7.0, 4.0          # walls, width of the edge under the lid, pegs that center it


def _mold_edge(z0: float, z1: float) -> cq.Workplane:
    x, r = L.SOLE_STRAIGHT / 2 + 4.0, L.SOLE_R + MOLD_EDGE
    return hull((-x, 0, r), (x, 0, r), start=z0, height=z1 - z0)


def _mold_pegs(d: float, z0: float, z1: float) -> list[cq.Workplane]:
    x, y = L.polar(L.SOLE_R + MOLD_EDGE / 2, 50.0)
    return [ring(d, 0, (z0, z1), (s * (L.SOLE_STRAIGHT / 2 + 4.0 + x), t * y)) for s in (-1, 1) for t in (-1, 1)]


def sole_mold() -> tuple[Part, Part]:
    """Shell and core. One pair serves for all soles of the robot."""
    r, floor, top, wall = L.SOLE_R, -L.SOLE_DROP - L.SOLE_R, SOLE_TOP, MOLD_WALL
    stand = box((-32, 32), (-18, 18), (floor - wall, floor))
    shell = join(_capsule(r + wall, floor - wall, top, SOLE_DOWN), _mold_edge(top - wall, top), stand)
    shell = less(shell, [_capsule(r, floor, top + 1.0, SOLE_DOWN), *_mold_pegs(MOLD_PEG + 0.4, top - 10, top + 1)])
    core = join(*_sole_inside(), _mold_edge(top, top + wall), *_mold_pegs(MOLD_PEG, top - wall, top + 1.0))
    hollow = _capsule(r - SHOE_SKIN - SHOE_LIP - 2.2, FOOT_LOW + 2.5, top + wall + 1.0)
    up = top + L.SOLE_DROP                                                      # the holes end over the rim's middle
    middle = (math.sqrt(r ** 2 - (up + SOLE_DOWN) ** 2) + math.sqrt((r - SHOE_SKIN - SHOE_LIP) ** 2 - up ** 2)) / 2
    ends = [(s * (L.SOLE_STRAIGHT / 2 + middle), 0.0) for s in (-1, 1)] + [(0.0, s * middle) for s in (-1, 1)]
    vents = [ring(3.0, 0, (top - 0.01, top + 10.0), at) for at in ends]
    how = {"material": NYLON, "process": "print", "finish": "as printed",
           "notes": ("A tool, not a part of the leg: one pair for all soles.",
                     "Seal both halves with clear varnish and use release spray.")}
    return (Part("TR-L-605", "Sole mold, shell", shell, **how),
            Part("TR-L-606", "Sole mold, core", less(core, [hollow, *vents]), **how))


# --- guards. In the thigh's frame with z = 0 in the leg plane: x hip to knee, y forward, z inboard --------------------
INSIDE = L.THIGH_OUT[1] - 0.2                                                # the guard fits between the plates


# The second pair of the front guard's ears reaches from here to the plates: the rod passes between them when the guard
# goes on. A tube of the upper link's frame fills the middle.
EAR = 8.6


def _slab(body: cq.Workplane, z0: float, z1: float) -> cq.Workplane:
    """Stretches a 1 mm high outline."""
    return stretched(body.faces("<Z").val(), z1 - z0, z0)


@made
def front_guard(words: bool = True) -> Part:
    """Covers crank, rod and the front of the knee. It goes on from the front, after the leg is closed.

    words=False leaves out the engraved text, which takes longer than all the rest."""
    u, k, r, t = L.AXIS_U, L.THIGH_L, GUARD_R, GUARD_T
    if words:
        part = copy(front_guard(False))
        part.solid = cq.Workplane(obj=part.solid.val().copy())      # guards with shared faces would share their mesh
        inside = (k - 3.0 - text_width(part.number, 4.0) / 2, r, 0.0)
        part.engrave(Words((part.number,), inside, (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0), 4.0))
        # outside, on its flat front: four lines in 23.6 mm
        part.engrave(Words((*CREDIT_LINES[:3], GUIDE_ADDRESS), ((u + k) / 2, r + t, 0.0), (1.0, 0.0, 0.0),
                           (0.0, 0.0, -1.0), 3.0))
        return part
    outer, inner = hull((u, 0, r + t), (k, 0, r + t)), hull((u, 0, r), (k, 0, r))
    wall = in_front(outer.cut(inner))
    solid = _slab(wall, -INSIDE, INSIDE)
    start = (u + (r + t / 2) * math.cos(math.radians(160.0)), (r + t / 2) * math.sin(math.radians(160.0)))
    (u1, n1), (u2, n2) = GUARD_BOLTS
    way = [start, (54.0, 0.0), (u1 + 2.0, n1 + 7.0)]                            # round the zero pin of the pitch joint
    solid = solid.union(
        join(*[hull((*a, t / 2), (*b, t / 2), start=-INSIDE, height=2 * INSIDE) for a, b in zip(way, way[1:])]))
    for sign in (-1, 1):                    # left and right of the rod
        ears = hull((u2, n2, 3.5), (u2 - 5, r - 0.5, 1.6), (u2 + 5, r - 0.5, 1.6))
        solid = solid.union(_slab(ears, *sorted((sign * EAR, sign * INSIDE))))
    solid = solid.union(hull((u1, n1, 3.5), (u1 + 2.0, n1 + 8.0, 1.6), start=-INSIDE, height=2 * INSIDE))
    for at in GUARD_BOLTS:
        solid = solid.cut(ring(3.4, 0, (-20, 20), at))
    return Part("TR-L-701", "Front guard", solid, material=NYLON, process="print", finish="as printed or dyed black",
                notes=("Not load-bearing.",))


GUIDE_ADDRESS = "mesozoiclabs.com/builds/triceratops"       # whoever finds a leg finds the guide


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
    # Without wire() the path serves only once: a second sweep takes its last piece alone, without an error.
    path = cq.Workplane("XY").moveTo(*GUIDE_START).lineTo(*start).threePointArc(middle, end).lineTo(*GUIDE_END).wire()
    high = SADDLE_H - 1.7
    solid = cq.Workplane("XZ", origin=(*GUIDE_START, 0)).center(0, high / 2).rect(13.0, high).sweep(path)
    solid = solid.cut(cq.Workplane("XZ", origin=(*GUIDE_START, SADDLE_H)).circle(SADDLE_R).sweep(path))
    # the drive plate stands 2 mm higher than the top plate
    solid = solid.cut(box((-60, 60), (-60, L.DRIVE_PLATE[0] + 0.4), (-1, 2.5)))
    for at, angle, height in ((GUIDE_START, -90.0, 1.6), (GUIDE_END, GUIDE_TURN + 180.0, 2.9)):
        for far in (3.4, 8.2):
            solid = solid.cut(_tie_slot(far, height).rotate((0, 0, 0), (0, 0, 1), angle).translate((*at, 0)))
    part = Part("TR-L-704", "Cable guide", solid, material=NYLON, process="print", finish="as printed")
    for x, y in GUIDE_BOLTS:
        part.clearance((x, y, high), "-z", "M3", high, head="socket", head_depth=high - 2.6, note="top plate",
                       tag="guide")
    # the number stands below the bend, square to its middle
    part.engrave(Words((part.number,), (*middle, 0.0), (*L.polar(1.0, 125.0), 0.0), (*L.polar(1.0, 35.0), 0.0), 2.8))
    return part


@made
def cable_bracket() -> Part:
    """Plate in front of the front bulkhead: here end the cables that swing with the yoke, and here lie the joints JP
    and JN. Frame `across`: x outboard, y up, z forward, z = 0 on the bulkhead."""
    t = 2.4
    bolts = [(BRACKET_BOLT[0], s * BRACKET_BOLT[1]) for s in (1, -1)]
    # middles of the saddles
    knee = BRACKET_KNEE[0], BRACKET_KNEE[1] - SADDLE_L / 2
    pitch = BRACKET_PITCH[0], BRACKET_PITCH[1] + SADDLE_L / 2
    field = box((-55.5, -33.0), (-37.0, 37.0), (0, t)).edges("|Z").fillet(2.0)
    proud = L.FRONT_WALL[1] - L.AXLE_SUNK + L.AXLE_L + SOCKET[AXLE_SCREW][1] - L.BULKHEAD[1]  # of the axle's screw
    lid, room = proud + BRACKET_AIR + 1.2, AXLE_BUSH[1] / 2 + 0.6               # over it: a lid that keeps wires away
    solid = join(field, ring(2 * room + 2.4, 0, (0, lid)), hull((*bolts[0], 6.0), (-6, 6, 7.0), height=t),
                 hull((*bolts[1], 6.0), (*pitch, 7.0), height=t))
    solid = solid.union(hull((*knee, 6.5), (8, 4, 7.0), (8, -2, 7.0), height=t + 1.0))
    solid = solid.cut(ring(2 * room, 0, (-1, proud + BRACKET_AIR)))
    for x, y in (knee, pitch):
        solid = solid.union(box((x - 6.5, x + 6.5), (y - 7, y + 7), (0, BRACKET_H - 1.7)).edges("|Z").fillet(1.5))
    for x, y in (knee, pitch):
        solid = solid.cut(cq.Workplane("XZ", origin=(x, y - 7.5, BRACKET_H)).circle(SADDLE_R).extrude(-15.0))
        solid = solid.cut(box((x - 4.9, x + 4.9), (y - 5.4, y + 5.4), (-1, BRACKET_H - SADDLE_R - 5.9)))    # hollow
        for k in (-3.6, 3.6):
            solid = solid.cut(box((x - 10, x + 10), (y + k - 1.7, y + k + 1.7),
                                  (BRACKET_H - SADDLE_R - 4.2, BRACKET_H - SADDLE_R - 2.2)))
    for y in SPINE_JOINT:                   # heads of the bulkhead's screws
        solid = solid.cut(ring(8.6, 0, (-1, t + 1)).translate((SPINE_Y - L.ROLL_Y, y, 0)))
    for x in (-52.8, -43.2, -36.6):
        for y in (-33.6, 33.6) if x != -43.2 else (-33.6, 0.0, 33.6):
            solid = solid.cut(box((x - 1.7, x + 1.7), (y - 1.0, y + 1.0), (-1, t + 1)))
    solid = solid.cut(box((-44.9, -41.5), (-34.6, 34.6), (-1, t - 1.2)))            # the ties run behind the plate here
    part = Part("TR-L-708", "Cable bracket", solid, material=NYLON, process="print", finish="as printed")
    for at in bolts:
        part.clearance((*at, t), "-z", "M3", t, head="flat", note="front bulkhead", tag="bracket")
    part.engrave(Words((part.number,), (BRACKET_FIELD + 1.2, 13.25, t), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), 2.5))
    return part


@made
def knee_bumper(name: str = "X4") -> Part:
    """Soft ring round the free end of the knee drive, in the drive's frame. When the robot falls on its side it lands
    on it: hollow columns under a round skin fold up and never push much harder than at the start, while the leg comes
    to rest. Ribs lead that push past the drive into the outer plate."""
    d = DRIVES[name]
    r, top, wall = d.body_d / 2 + 0.1, d.back + BUMPER_OVER, BUMPER_WALL[name]
    foot, out = max(d.connector_z) + 2.2, r + BUMPER_WIDE                     # the plugs stay free above its lower ring
    lip = -d.back - 0.5                                                          # and so does the way of the air
    bun = _bun(r + 1.3, out, -top, lip, 9.0, 4.0)
    room = _bun(r + 1.3 + BUMPER_SKIN, out - BUMPER_SKIN, BUMPER_SKIN - top, lip, 9.0 - BUMPER_SKIN, 4.0 - BUMPER_SKIN)
    mid, half = (r + 1.8 + out - 0.4) / 2, (out - r - 2.2) / 2                  # the columns: middle, half their width
    long = 200.0
    columns, holes, ribs = [], [], []
    for a in BUMPER_AT:
        def turned(b: cq.Workplane, a: float = a) -> cq.Workplane:
            return b.rotate((0, 0, 0), (0, 0, 1), d.connector_angles[0] + 90.0 + a)
        columns.append(turned(box((mid - half, mid + half), (-half, half), (-long, foot))))
        holes.append(turned(box((mid - half + wall, mid + half - wall), (wall - half, half - wall), (-long, foot + 5))))
        web = _upright(hull((r + 1.0, -0.5, 0.5), (r + 8.0, -0.5, 0.5), (r + 8.0, foot + 7.0, 0.5),
                            (out - 1.0, foot + 0.5, 0.5), (r + 1.0, foot + 0.5, 0.5)), -1.2, 1.2)
        back = ring(2 * r + 4.6, 2 * r, (foot, 0)).intersect(box((0, 60), (-5, 5), (foot, 0)))
        ribs.append(turned(web.union(back)).cut(ring(80 + 4 * r, 2 * r + 13.0, (foot / 2 - 2.7, foot / 2 + 2.7))))
    # inside, toward the drive, only a lip turns in: below it the columns stand free
    room = room.union(ring(2 * r + 12.0, 0, (-top + BUMPER_LIP, lip + 1.0)).cut(
        ring(2 * r + 2.0, 0, (-top, lip + 2.0))))
    inside = room.union(ring(2 * out + 10, 0, (lip, foot + 5)))
    solid = join(bun.cut(room), join(*columns).intersect(bun.union(ring(2 * out, 2 * r + 2.6, (lip - 0.5, foot)))),
                 ring(2 * mid + 5.0, 2 * r + 2.6, (foot - 1.5, foot)))
    solid = join(less(solid, [h.intersect(inside) for h in holes]), *ribs)
    if name == "X6":        # It covers the thermistor's screw and the way of the zero pin at the hip pitch: one hole
        # for the key and one for the pin, and their mirror images for a right leg
        into = cq.Matrix((L.thigh(L.THIGH_OUT[0]).inverse * knee_drive_loc(name)).inverse.wrapped.Transformation())
        across_ = cq.Vector(*L.polar(1.0, d.connector_angles[0] + 90.0), 0.0)
        for at, bore in ((SENSOR_KNEE, 7.0), (ZERO_THIGH, ZERO_D + 2.0)):
            v = cq.Vector(*at, 0.0).transform(into)
            solid = less(solid, [ring(bore, 0, (-long, foot + 5.0), w.toTuple()[:2])
                                 for w in (v, across_ * (2 * v.dot(across_)) - v)])
    only = ("Only for a knee with an X6.",) if name == "X6" else ()
    part = Part("TR-L-705" if name == "X4" else "TR-L-706", f"Knee bumper {name}", solid, material=TPU,
                process="print", finish="as printed", notes=(*only, "Shore hardness about 88 A.",
                                                             "Blow all powder out of the six columns."))
    # the number stands on the lower ring, toward the plate, halfway between the two front columns
    aside = d.connector_angles[0] + 90.0 + sum(BUMPER_AT[4:]) / 2
    part.engrave(Words((part.number,), (*L.polar(r + 3.7, aside), foot), (*L.polar(1.0, aside + 90.0), 0.0),
                       (*L.polar(1.0, aside + 180.0), 0.0), 3.0))
    return part


def for_right_leg(part: Part) -> Part:
    """The mirror image of a part, with a number of its own and with words that can be read."""
    flip = lambda v: (v[0], -v[1], v[2])                                        # noqa: E731
    out = Part(part.number + "R", f"{part.name}, right leg",
               cq.Workplane(obj=(part.plain or part.solid).val().mirror("XZ")), material=part.material,
               process=part.process, quantity=part.quantity, finish=part.finish, stock=part.stock,
               notes=(*part.notes, f"Mirror image of {part.number}."))
    out.features = [replace(f, at=flip(f.at), into=flip(f.into)) for f in part.features]
    for w in part.words:
        lines = tuple(out.number if line == part.number else line for line in w.lines)
        out.engrave(Words(lines, flip(w.middle), tuple(-v for v in flip(w.reading)), flip(w.up), w.size))
    return out


BUMPER_OVER, BUMPER_WIDE, BUMPER_SKIN = 17.0, 14.4, 1.0     # height over the drive's back, width of the ring, its skin
BUMPER_WALL = {"X4": 1.1, "X6": 1.2}        # of the hollow columns
BUMPER_LIP = 7.0                            # so far the skin turns in round the drive's back
# Where the columns stand, degrees from the rear of the upper link. The robot lands on the four at the rear and below;
# the two in front only keep the ring level. Between them lie the plugs. The same on both sides, so one part fits both.
BUMPER_AT = (-51.0, -17.0, 17.0, 51.0, 146.0, 214.0)


def _bun(r0: float, r1: float, top: float, low: float, big: float, small: float) -> cq.Workplane:
    """A ring round z with a rounded upper edge, `big` outside and `small` inside. top: the lower number."""
    c = math.sqrt(0.5)
    line = (cq.Workplane("XZ").moveTo(r0, low).lineTo(r0, top + small)
            .threePointArc((r0 + small * (1 - c), top + small * (1 - c)), (r0 + small, top)).lineTo(r1 - big, top)
            .threePointArc((r1 - big * (1 - c), top + big * (1 - c)), (r1, top + big)).lineTo(r1, low).close())
    return line.revolve(360, (0, 0, 0), (0, 1, 0))
