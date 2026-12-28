# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Bought parts of the head: servos, small screws, nuts, bearings, displays, springs, magnets.

Each has a simple shape in its own frame and its mass. Makers' models are not in this repository. Where a size comes from
stands next to it. "maker" is the maker's page or drawing, "typical" the usual catalogue value of a standard part, which
nobody has checked against the part that is ordered.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq

from cad.common import part as common
from cad.common.fasteners import Bought, Screw
from cad.common.part import Feature

# Two sizes that only servos need: tapping screws that cut their thread into plastic. Core hole, pitch, clearance hole,
# and the pocket that hides a pan head.
for size, core, pitch, free, pocket in (("M2", 1.6, 0.4, 2.4, (4.6, 2.0)), ("M2.6", 2.1, 0.45, 3.0, (5.6, 2.2))):
    common.TAP_DRILL.setdefault(size, core)
    common.PITCH.setdefault(size, pitch)
    common.CLEARANCE.setdefault(size, free)
    common.COUNTERBORE.setdefault(size, pocket)

# Across the flats and height. M3 to M5: ISO 4032. "thin": ISO 4035. (typical)
HEX_NUT = {"M3": (5.5, 2.4), "M4": (7.0, 3.2), "M5": (8.0, 4.7), "M5 thin": (8.0, 2.7), "M6": (10.0, 5.2)}
# Head diameter and height, key or bit
PAN = {"M2": (4.0, 1.6, "PH1"), "M2.6": (5.0, 2.0, "PH1")}
BUTTON = {"M3": (5.7, 1.65, 2.0), "M4": (7.6, 2.2, 2.5), "M5": (9.5, 2.75, 3.0)}                    # ISO 7380-1
# ISO 7379: shoulder -> head diameter, head height, thread, thread length, key
SHOULDER = {6: (10.0, 4.5, "M5", 9.5, 3.0), 8: (13.0, 5.5, "M6", 11.0, 4.0)}


@dataclass(frozen=True)
class TappingScrew(Screw):
    """Pan head, cuts its own thread into the plastic of a servo."""

    head: str = "pan"

    @property
    def d(self) -> float:
        return float(self.size[1:])

    @property
    def id(self) -> str:
        return f"PT-{self.size}x{self.length:g}"

    @property
    def key(self) -> str:
        return PAN[self.size][2]

    def solid(self) -> cq.Workplane:
        d, h, _ = PAN[self.size]
        return (cq.Workplane("XY").circle(self.d / 2).extrude(-self.length)
                .union(cq.Workplane("XY").circle(d / 2).extrude(h)))


@dataclass(frozen=True)
class ButtonScrew(Screw):
    head: str = "button"

    @property
    def id(self) -> str:
        return f"ISO7380-{self.size}x{self.length:g}-10.9"

    @property
    def key(self) -> float:
        return BUTTON[self.size][2]

    def solid(self) -> cq.Workplane:
        d, h, key = BUTTON[self.size]
        dome = cq.Workplane("XY").circle(d / 2).extrude(h).faces(">Z").edges().chamfer(h * 0.55, d * 0.22)
        dome = dome.cut(cq.Workplane("XY").workplane(offset=h).polygon(6, key / 0.8660254).extrude(-h * 0.6))
        return cq.Workplane("XY").circle(self.d / 2).extrude(-self.length).union(dome)


@dataclass(frozen=True)
class GrubScrew(Screw):
    """No head. z = 0 is its outer end, where the key goes in."""

    head: str = "none"

    @property
    def id(self) -> str:
        return f"ISO4026-{self.size}x{self.length:g}-45H"

    @property
    def key(self) -> float:
        return {"M3": 1.5, "M4": 2.0, "M5": 2.5, "M6": 3.0, "M8": 4.0}[self.size]

    def solid(self) -> cq.Workplane:
        return cq.Workplane("XY").circle(self.d / 2).extrude(-self.length).cut(
            cq.Workplane("XY").polygon(6, self.key / 0.8660254).extrude(-self.length * 0.4))


@dataclass(frozen=True)
class ShoulderScrew(Screw):
    """z = 0 is the end of the ground shoulder, where the thread begins. Shoulder and head stand above it."""

    head: str = "shoulder"
    shoulder: int = 8
    long: float = 12.0              # length of the shoulder

    @property
    def id(self) -> str:
        return f"ISO7379-{self.shoulder}-{self.size}x{self.long:g}-12.9"

    @property
    def key(self) -> float:
        return SHOULDER[self.shoulder][4]

    def solid(self) -> cq.Workplane:
        d, h, _, _, key = SHOULDER[self.shoulder]
        top = self.long + h
        head = cq.Workplane("XY").workplane(offset=self.long).circle(d / 2).extrude(h)
        head = head.cut(cq.Workplane("XY").workplane(offset=top).polygon(6, key / 0.8660254).extrude(-h / 2))
        return (cq.Workplane("XY").circle(self.d / 2).extrude(-self.length)
                .union(cq.Workplane("XY").circle(self.shoulder / 2).extrude(self.long)).union(head))


def shoulder_screw(d: int, long: float) -> ShoulderScrew:
    _, _, thread, length, _ = SHOULDER[d]
    return ShoulderScrew(thread, length, shoulder=d, long=long)


@lru_cache
def hex_nut(size: str) -> Bought:
    """A plain nut that lies in a pocket. It sits on z = 0, upwards, and its thread counts in the check of the screws."""
    across, high = HEX_NUT[size]
    thread = size.split()[0]
    shape = cq.Workplane("XY").polygon(6, across / 0.8660254).circle(float(thread[1:]) / 2).extrude(high)
    standard = "ISO4035" if "thin" in size else "ISO4032"
    return Bought(f"{standard}-{thread}-{'04' if 'thin' in size else '8'}",
                  f"{'Thin nut' if 'thin' in size else 'Nut'} {thread}, {standard.replace('ISO', 'ISO ')}", shape,
                  (Feature("tap", (0, 0, 0), (0, 0, 1), float(thread[1:]), high, True, thread=thread),))


# bore, outside, width, flange diameter, flange width, dynamic and static load in N (typical)
BEARINGS = {"693ZZ": (3, 8, 4, 0, 0, 560, 180), "F686ZZ": (6, 13, 5, 15, 1.1, 1080, 440), "688ZZ": (8, 16, 5, 0, 0, 1250, 590),
            "6704-2RS": (20, 27, 4, 0, 0, 1040, 730)}


@lru_cache
def ball_bearing(name: str) -> Bought:
    """Centred on the origin along z. A flange stands at the -z end and counts in the width."""
    bore, outside, width, flange, thick, _, _ = BEARINGS[name]
    shape = cq.Workplane("XY").circle(outside / 2).extrude(width / 2, both=True)
    if flange:
        shape = shape.union(cq.Workplane("XY").workplane(offset=-width / 2).circle(flange / 2).extrude(thick))
    shape = shape.cut(cq.Workplane("XY").circle(bore / 2).extrude(width, both=True))
    text = f"Ball bearing {name}, {bore} × {outside} × {width}" + (f", flange {flange}" if flange else "")
    return Bought(name, text, shape)


DISC = {"outside": 8.0, "bore": 3.2, "rise": 0.25}      # DIN 2093, 0.3 and 0.2 thick: both rise 0.25 before they lie flat (typical)


def disc_force(thick: float, pressed: float) -> float:
    """N that one disc spring needs to give way by so many mm (formula of DIN 2092, calculated)."""
    d = DISC["outside"] / DISC["bore"]
    k = ((d - 1) / d) ** 2 / ((d + 1) / (d - 1) - 2 / math.log(d)) / math.pi
    rise, s = DISC["rise"] / thick, pressed / thick
    return 4 * 206000.0 / (1 - 0.3 ** 2) * thick ** 4 / (k * DISC["outside"] ** 2) * s * ((rise - s) * (rise - s / 2) + 1)


def disc_pressed(thick: float, force: float) -> float:
    """How far one disc spring gives way under this force, 0.25 at most: then it lies flat."""
    lo, hi = 0.0, DISC["rise"]
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if disc_force(thick, mid) < force else (lo, mid)
    return (lo + hi) / 2


@dataclass(frozen=True)
class Stack(Bought):
    """Several equal pieces that lie on each other, drawn as one."""

    pieces: int = 1


@lru_cache
def disc_spring(count: int = 4, thick: float = 0.3, force: float = 80.0) -> Stack:
    """A stack of disc springs on z = 0, each turned against the next, pressed with this force (N)."""
    high = count * (thick + DISC["rise"] - disc_pressed(thick, force))
    return Stack(f"DIN2093-8x3.2x{thick:g}", f"Disc spring 8 × 3.2 × {thick:g}, DIN 2093",
                 cq.Workplane("XY").circle(4.0).circle(1.6).extrude(high), pieces=count)


@lru_cache
def big_washer(size: str = "M3") -> Bought:
    """Large washer ISO 7093, on z = 0."""
    hole, d, h = {"M3": (3.2, 9.0, 0.8), "M4": (4.3, 12.0, 1.0)}[size]
    return Bought(f"ISO7093-{size}-200HV", f"Large washer {size}, ISO 7093",
                  cq.Workplane("XY").circle(d / 2).circle(hole / 2).extrude(h))


def tension_spring(length: float) -> Bought:
    """Balance spring of the nod, drawn as long as it is at zero, without its hooks. They reach to z = 0 and z = length."""
    s = BALANCE_SPRING
    body = cq.Workplane("XY").circle(s["d"] / 2).circle(s["d"] / 2 - s["wire"]).extrude(length - 2 * s["hook"]).translate((0, 0, s["hook"]))
    return Bought("spring-8-51-1", "Tension spring 5/16 × 2 inch, wire 0.041 (7.9 × 50.8 × 1.04), stainless, with hooks", body)


# outside, length without load inside its hooks, wire (listing: Midwest Fastener 38813). N per mm calculated from 36 coils of
# stainless wire; the tension before it opens and the depth of a hook are typical. The screw of the hook evens that out
BALANCE_SPRING = {"d": 7.94, "free": 48.7, "wire": 1.04, "rate": 0.86, "start": 4.5, "hook": 6.0}


@lru_cache
def shim(bore: float, outside: float, thick: float) -> Bought:
    """Fitting washer DIN 988, on z = 0."""
    return Bought(f"DIN988-{bore:g}x{outside:g}x{thick:g}", f"Shim {bore:g} × {outside:g} × {thick:g}, DIN 988",
                  cq.Workplane("XY").circle(outside / 2).circle(bore / 2).extrude(thick))


@lru_cache
def magnet() -> Bought:
    """Pot magnet 16 × 5 with a countersunk hole for M3. The holding face is z = 0, the pot stands above it."""
    pot = cq.Workplane("XY").circle(8.0).circle(1.75).extrude(5.0)
    sink = cq.Workplane(obj=cq.Solid.makeCone(3.5, 1.75, 1.75, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1)))
    return Bought("pot-magnet-16", "Pot magnet, neodymium, 16 × 5, countersunk hole for M3, about 45 to 50 N", pot.cut(sink))


# --- Servos -----------------------------------------------------------------------------------------------------------
# Frame of both kinds: the shaft is z, the horn looks to +z, the face of the case under the horn is z = 0. The long side
# of the case runs to +x. Sizes: read from the maker's published models, kept here as plain numbers.
SMALL = {"wide": 20.0, "long": 34.0, "deep": 23.0, "shaft": 9.5, "horn_d": 16.0, "horn": 3.0, "circle": 6.0,
         "corner": ((-7.5, 8.0), (-7.5, -8.0), (22.5, 8.0), (22.5, -8.0))}
BIG = {"wide": 28.5, "long": 46.5, "deep": 34.0, "shaft": 11.25, "horn_d": 20.5, "horn": 2.0, "circle": 8.0,
       "boss": (8.0, 1.6), "side": ((4.0, -11.0), (28.0, -11.0), (4.0, -23.0), (28.0, -23.0)),
       "end": ((8.0, -11.0), (-8.0, -11.0), (8.0, -23.0), (-8.0, -23.0))}
SERVO = {                           # mass in kg, N·m at standstill, turns per minute without load, amperes, volts (maker)
    "XC430-W240-T": {"mass": 0.065, "stall": 1.9, "free": 70, "amps": 1.4, "volts": 12.0},
    "XC330-M288-T": {"mass": 0.023, "stall": 0.93, "free": 81, "amps": 1.8, "volts": 5.0},
    "XL330-M288-T": {"mass": 0.018, "stall": 0.52, "free": 103, "amps": 1.47, "volts": 5.0},
    "XL330-M077-T": {"mass": 0.018, "stall": 0.215, "free": 383, "amps": 1.47, "volts": 5.0},
}


@lru_cache
def small_servo(name: str, horn: float = 0.0) -> Bought:
    """horn: how far its horn has turned (degrees) from the place where two of its holes lie on the long axis."""
    s = SMALL
    x0, x1 = -s["shaft"], s["long"] - s["shaft"]
    body = cq.Workplane("XY").box(s["long"], s["wide"], s["deep"], centered=False).translate((x0, -s["wide"] / 2, -s["deep"]))
    body = body.edges("|Z").chamfer(1.0)
    for side in (1, -1):            # the sockets, open to the back and to the side
        body = body.cut(cq.Workplane("XY").box(10.4, 4.0, 9.2, centered=False).translate(
            (3.8, 6.0 if side > 0 else -10.0, -s["deep"])))
    shape = body.union(cq.Workplane("XY").circle(s["horn_d"] / 2).extrude(s["horn"]))
    holes = [Feature("tap", (x, y, -3.5), (0, 0, -1), 2.0, 15.0, thread="M2", tag="front") for x, y in s["corner"]]
    holes += [Feature("tap", (x, y, -18.5), (0, 0, 1), 2.0, 15.0, thread="M2", tag="back") for x, y in s["corner"]]
    turns = [math.radians(horn + 90.0 * k) for k in range(4)]
    circle = [(s["circle"] * math.cos(t), s["circle"] * math.sin(t)) for t in turns]
    holes += [Feature("tap", (x, y, s["horn"]), (0, 0, -1), 2.0, 2.9, thread="M2", tag="horn") for x, y in circle]
    for x, y in s["corner"]:
        shape = shape.cut(cq.Workplane("XY").center(x, y).circle(1.0).extrude(-s["deep"]))
    for x, y in circle:
        shape = shape.cut(cq.Workplane("XY").workplane(offset=s["horn"]).center(x, y).circle(0.8).extrude(-2.9))
    return Bought(name, f"Servo ROBOTIS {name}", shape, tuple(holes))


@lru_cache
def big_servo(name: str) -> Bought:
    s = BIG
    x0 = -s["shaft"]
    body = cq.Workplane("XY").box(s["long"], s["wide"], s["deep"], centered=False).translate((x0, -s["wide"] / 2, -s["deep"]))
    body = body.edges("|Z").chamfer(1.0)
    horn = cq.Workplane("XY").circle(s["horn_d"] / 2).extrude(s["horn"])
    horn = horn.union(cq.Workplane("XY").circle(s["boss"][0] / 2).extrude(s["horn"] + s["boss"][1]))
    shape, holes = body.union(horn), []
    for side in (1, -1):
        for x, z in s["side"]:
            holes.append(Feature("tap", (x, side * s["wide"] / 2, z), (0, -side, 0), 2.6, 3.0, thread="M2.6",
                                 tag="left" if side > 0 else "right"))
    holes += [Feature("tap", (x0 + s["long"], y, z), (-1, 0, 0), 2.6, 3.0, thread="M2.6", tag="end") for y, z in s["end"]]
    r = s["circle"]
    holes += [Feature("tap", (x, y, s["horn"]), (0, 0, -1), 2.6, 3.0, thread="M2.6", tag="horn")
              for x, y in ((r, 0), (0, r), (-r, 0), (0, -r))]
    for f in holes:
        tool = cq.Solid.makeCylinder(common.TAP_DRILL["M2.6"] / 2, f.depth, cq.Vector(*f.at), cq.Vector(*f.into))
        shape = shape.cut(cq.Workplane(obj=tool))
    return Bought(name, f"Servo ROBOTIS {name}", shape, tuple(holes))


# --- Eyes -------------------------------------------------------------------------------------------------------------
@lru_cache
def lens() -> Bought:
    """Half ball of clear acrylic, 1 1/2 inch. The flat face is z = 0, the dome stands above it."""
    shape = cq.Workplane("XY").sphere(19.05).cut(cq.Workplane("XY").box(50, 50, 30, centered=(True, True, False)).translate((0, 0, -30)))
    return Bought("half-ball-38", "Half ball, clear acrylic, Ø38.1 (1 1/2 inch), flat side polished", shape)


@lru_cache
def display() -> Bought:
    """Round display with its board. The glass is z = 0 and looks to +z, the tab points to -y. Board 40.4 x 37.5 and picture
    32.4 (maker). Thickness 4.4, width of the tab and place of the plug are estimated: the maker gives no drawing we could read."""
    glass = cq.Workplane("XY").circle(17.8).extrude(-2.8)
    board = cq.Workplane("XY").workplane(offset=-2.8).circle(18.75).extrude(-1.6)
    tab = cq.Workplane("XY").box(20.0, 12.0, 1.6, centered=(True, False, False)).translate((0, -21.65, -4.4))
    plug = cq.Workplane("XY").box(20.0, 6.0, 7.0, centered=(True, False, False)).translate((0, -20.5, -11.4))
    return Bought("waveshare-1.28-lcd", "Round display 1.28 inch, 240 x 240, GC9A01, with board (Waveshare 1.28inch LCD Module)",
                  glass.union(board).union(tab).union(plug))


BOARD_T = 1.2                               # both circuit boards (electrical/head)


@lru_cache
def head_board() -> Bought:
    """Room of the head board, lower face on z = 0, middle of its outline at the origin, front edge to +x. Outline, holes and
    heights over its upper face: electrical/head/INTERFACE.md, version 4."""
    shape = cq.Workplane("XY").box(80.0, 50.0, BOARD_T, centered=(True, True, False))
    for x0, long, wide, high in ((-39.5, 79.0, 49.0, 11.0), (-39.5, 79.0, 24.0, 15.0), (-8.0, 47.5, 16.0, 18.0)):
        shape = shape.union(cq.Workplane("XY").box(long, wide, high, centered=(False, True, False)).translate((x0, 0, BOARD_T)))
    for x in (-36.0, 36.0):
        for y in (-21.0, 21.0):
            shape = shape.cut(cq.Workplane("XY").center(x, y).circle(1.6).extrude(30.0))
            shape = shape.cut(cq.Workplane("XY").workplane(offset=BOARD_T).center(x, y).rect(7.9, 7.9).extrude(30.0))
    return Bought("TR-H-703", "Head board", shape)


# outside, length without load over the hooks, wire, N per mm, tension before it opens (typical of an assortment, not verified)
JAW_SPRING = {"d": 5.0, "free": 22.0, "wire": 0.4, "rate": 0.05, "start": 0.3, "hook": 4.5}


def jaw_spring(length: float) -> Bought:
    s = JAW_SPRING
    body = cq.Workplane("XY").circle(s["d"] / 2).circle(s["d"] / 2 - s["wire"]).extrude(length - 2 * s["hook"]).translate((0, 0, s["hook"]))
    return Bought("spring-5-22-0.4", f"Tension spring {s['d']:g} × {s['free']:g} × {s['wire']:g} with hooks", body)


# --- Stand ------------------------------------------------------------------------------------------------------------
@lru_cache
def rubber_foot() -> Bought:
    """Hangs under z = 0."""
    return Bought("rubber-foot-22x10", "Rubber foot, self-adhesive, Ø22 × 10",
                  cq.Workplane("XY").circle(11.0).workplane(offset=-10.0).circle(9.5).loft())


@lru_cache
def stand_board() -> Bought:
    """Room of the stand board: x forward, y to the left, lower face on z = 0, middle at the origin. electrical/head/circuit.yaml."""
    shape = cq.Workplane("XY").box(100.0, 70.0, BOARD_T, centered=(True, True, False))

    def add(x0: float, x1: float, y0: float, y1: float, high: float) -> None:           # as on paper: y runs to the right
        nonlocal shape
        shape = shape.union(cq.Workplane("XY").box(x1 - x0, y1 - y0, high, centered=False).translate((x0 - 50.0, 35.0 - y1, BOARD_T)))
    add(0.2, 14.4, 47.5, 56.5, 11.0)                        # round plug
    for x in (27.5, 45.5, 63.5):                            # terminals of the buttons
        add(x - 5.1, x + 5.1, 0.4, 9.0, 10.5)
    for x in (22.4, 44.4):                                  # fuses
        add(x - 10.5, x + 10.5, 34.0, 43.0, 24.8)
    add(86.5, 99.8, 12.0, 36.5, 6.5)                        # plug of the port
    add(56.0, 80.0, 14.0, 32.0, 16.0)                       # relay
    for x in (4.0, 96.0):
        for y in (4.0, 66.0):
            shape = shape.cut(cq.Workplane("XY").center(x - 50.0, 35.0 - y).circle(1.6).extrude(5.0))
    return Bought("TR-H-713", "Stand board", shape)


def _button(ident: str, text: str, head: tuple[float, float], wide: tuple[float, float], deep: float) -> Bought:
    """A push button in a hole of 22.3. z = 0 is the face of the panel."""
    shape = cq.Workplane("XY").circle(head[0] / 2).extrude(head[1]).edges(">Z").fillet(2.0)
    shape = shape.union(cq.Workplane("XY").circle(11.0).extrude(-12.0))
    shape = shape.union(cq.Workplane("XY").box(*wide, deep - 12.0, centered=(True, True, False)).translate((0, 0, -deep)))
    return Bought(ident, text, shape)


@lru_cache
def stop_button() -> Bought:
    return _button("YW1B-V4E02R", "Stop button, red mushroom 40, latches, two breaking contacts (IDEC YW1B-V4E02R)", (40.0, 27.0), (41.4, 30.0), 60.0)


@lru_cache
def start_button() -> Bought:
    return _button("YW1B-M1E10G", "Start button, green, one closing contact (IDEC YW1B-M1E10G)", (29.0, 9.0), (30.0, 30.0), 50.0)


@lru_cache
def loudspeaker() -> Bought:
    """Front face of the flange on z = 0, looks to +z."""
    shape = cq.Workplane("XY").rect(46.0, 46.0).extrude(-3.0).edges("|Z").fillet(3.0)
    shape = shape.union(cq.Workplane("XY").workplane(offset=-3.0).circle(19.8).extrude(-23.0))
    return Bought("DMA45-4", "Loudspeaker Dayton Audio DMA45-4, 1.5 inch, 4 ohm, flange 46 × 46", shape)


@lru_cache
def voice_board() -> Bought:
    """Lower face on z = 0, long side along y. Outline: maker. Height of its parts: estimated."""
    shape = cq.Workplane("XY").box(35.0, 86.0, 1.6, centered=(True, True, False))
    return Bought("respeaker-lite", "Voice board Seeed ReSpeaker Lite (USB, two microphones, amplifier)",
                  shape.union(cq.Workplane("XY").box(26.0, 78.0, 8.0, centered=(True, True, False)).translate((0, 0, 1.6))))


@lru_cache
def usb_hub() -> Bought:
    return Bought("usb-hub", "Small USB hub with a cable, three sockets or more, at most 100 × 40 × 20",
                  cq.Workplane("XY").box(95.0, 32.0, 14.0, centered=(True, True, False)).edges("|Z").fillet(4.0))


# --- Mass, and what is not drawn ---------------------------------------------------------------------------------------
# kg for one piece. "maker", "listing": read there. The others are estimated from the size of the part. What is not in
# this table is a screw, nut, washer or disc spring: steel, weighed by its volume
MASS = {
    "693ZZ": 0.0008, "F686ZZ": 0.0029, "688ZZ": 0.0037, "6704-2RS": 0.0065, "pot-magnet-16": 0.0055, "spring-8-51-1": 0.0055,
    "spring-5-22-0.4": 0.0004, "half-ball-38": 0.0172, "waveshare-1.28-lcd": 0.012, "TR-H-703": 0.035, "TR-H-713": 0.054,
    "YW1B-V4E02R": 0.060, "YW1B-M1E10G": 0.040, "DMA45-4": 0.068, "respeaker-lite": 0.015, "usb-hub": 0.040, "rubber-foot-22x10": 0.004,
} | {name: s["mass"] for name, s in SERVO.items()}
STEEL = 7.85e-6                                             # kg per mm3


def mass(thing: Bought | Screw) -> float:
    """kg of what one item of the drawing stands for."""
    if thing.id in MASS:
        return MASS[thing.id]
    return STEEL * (thing.solid() if isinstance(thing, Screw) else thing.shape).val().Volume()


# Nobody draws a strip of tape. What it is, how many, kg together, and where: `head` moves with the head on the robot,
# `foot` stays at the port, `stand` belongs to the desk unit
LOOSE = {
    "display-glue-uv": ("Clear glue for displays (LOCA), cures under UV light, a tube of 5 ml or more", 1, 0.002, "head"),
    "foam-tape-10x1": ("Foam tape, one side sticky, 10 mm wide, about 1 mm thick, 1 m", 1, 0.001, "head"),
    "cable-tie-2.5x100": ("Cable tie 2.5 × 100", 16, 0.004, "head"),
    "cord-2": ("Cord, polyester or nylon, 2 mm, 0.3 m: the lanyard", 1, 0.002, "foot"),
    "cord-shock-3": ("Elastic cord 3 mm, 0.5 m: holds the collar in its groove", 1, 0.003, "foot"),
}
