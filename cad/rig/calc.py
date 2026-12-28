# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What the rig can take, how exact it is, and the numbers that the test programs need.

    python -m cad.rig.calc              print all tables

Everything here is calculated, nothing is measured. An assumption stands next to the number it belongs to.
"""

from __future__ import annotations

import json
import math
import re
import textwrap
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq
from scipy.special import i0, i1, k0, k1

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item
from cad.common.drives import DRIVES
from cad.common.fasteners import SOCKET
from cad.common.part import DENSITY, Part
from robot.definition import LINK_SOURCE, ROOT, RPM, load

from . import bought as b
from . import model as m
from .bought import INCH, METRIC, Stock

G = 9.81
STEEL = 7.85e-6                         # kg/mm3, also used for bought brackets and nuts
DATA = load()["drives"]
# N·m that the robot asks of each drive at most. The rig holds twice as much.
ROBOT = {name: max(j["torque_limit"] for j in load()["joints"] if j["drive"] == name) for name in DRIVES}
PEAK = {name: DATA[name]["stall_torque"] for name in DRIVES}        # what the drive can do for seconds: must not break
HOLD = {name: DATA[name]["continuous_torque_by_rpm"][0] for name in DRIVES}     # for good, at 0 rpm
FACTOR = 2.0

# The maker's "moment of inertia", kg·m2. X4: data sheet of 8 Aug 2026, 0.000082 kg·m2, and catalog 2026, 0.82 kg·cm2,
# which is the same number. X6: motor table of 3 Sep 2026 and the 2D drawing ("rotor inertia"), 0.66 kg·cm2. Neither
# sheet says on which side of the gear it was taken.
ROTOR = {"X4": 0.82e-4, "X6": 0.66e-4}
BACK_DRIVE = {"X4": 0.2, "X6": 1.6}     # N·m to turn the output of a drive without power (maker)
# N·m by which the torque on the locked arm may jump at once. The arm swings on by as much again: 2 + 2 × 8 is less than
# the X4's 21 N·m, and 2 + 2 × 15 less than the X6's 37.8. Every step starts from 2 N·m, so that all play is closed.
JUMP_FROM, JUMP = 2.0, {"X4": 8.0, "X6": 15.0}
POLE_PAIRS = {"X4": 11, "X6": 10}       # maker: motor tables of both, data sheet of the X4, 2D drawing of the X6
# Maker's radial load (N), and the pitch circle of the crossed rollers (mm). The X4's bearing is an XRBT 305: a slim
# one of 30 × 41 × 5 by its name, so 35.5. The X6's is not named: 55 is estimated.
BEARING = {"X4": (1300.0, 35.5), "X6": (2000.0, 55.0)}
SUPPLY = 48.0                           # V
# The controller switches a drive off that turns faster than this many times its speed limit.
OVERSPEED = float(re.search(r"faster than (\S+) x its speed limit", LINK_SOURCE.read_text()).group(1))

CELL_N = 50 * G                         # rated load of the load cell
CELL_SAFE = 1.5                         # its safe overload, times rated (two makers' data sheets)
CELL_DEFLECTION = 0.35                  # mm at rated load. Makers name 0.08 to 0.6: assumed
CELL_ERROR = 0.001                      # of full scale: non-linearity, hysteresis, repeatability, 25 g each (Phidgets)
CELL_DRIFT = 0.0005                     # of full scale for 10 K: zero drift, assumed from typical data sheets
CELL_CREEP = 0.05 * G                   # N that it reads wrong after an hour under load (Phidgets, 50 kg, class C3)
BALL_FRICTION = 0.10                    # PTFE-lined rod end, high estimate
PLAY = 0.4                              # mm: how far the arm may sit off the axis. Root of 0.2² + 0.3² + 0.2² (screws
                                        # in their holes: M3 or M4 at the hub, M6 at the face plate, M8 at the rod end)
MU = 0.15                               # friction between dry aluminium faces under a screw joint
NUT_FACTOR = 0.2                        # preload = torque / (0.2 × diameter)
# N·m, in metal. The M4 screws sit in the X6's output, whose threads are only 5 mm deep. If that is aluminium, they give
# way at 4.2 to 5.2 kN. 2 N·m pull with 2.0 to 3.4 kN, depending on the friction.
TIGHTEN = {"M3": 1.2, "M4": 2.0, "M6": 6.0, "M8": 20.0}
TIGHTEN_INSULATOR = 10.0                # N·m, M8. Makers allow 27 (Tobins, SM-35)
BY_HAND = 3.0                           # N·m that a hand puts on a smooth insulator of 28 mm, assumed
# N·m, M8 through the board. The large washer presses with 8 MPa then: birch plywood takes about 10, softwood 5.
TIGHTEN_WOOD = 5.0
SLOT_NUT_N = 2500.0                     # permitted pull on the slot of a light profile 8 40 × 40 (item)
INSULATOR_NM = 45.0                     # bending strength of a smaller insulator, 25 mm with M6: 400 inch-pounds
ALUMINIUM_YIELD, CAST_YIELD, SCREW_YIELD = 240.0, 140.0, 640.0      # MPa: 6061-T6; die-cast bracket; class 8.8
HARD_SCREW_YIELD = 1080.0               # MPa, class 12.9
E_ALU, G_ALU, E_PLY = 69e3, 26e3, 6e3   # MPa. Plywood: 5 to 9 thousand, assumed
PROFILE_TWIST = 1.36e4                  # mm4 against twisting, light profile 8 40 × 40 (item)
M8_CORE = 6.47                          # mm, at the bottom of the thread

# W/m2K that a plate gives off, assumed. Air that rises along it takes about 5 W, 25 K above the room. Radiation adds
# about 6 W if the plate is painted matte black (emissivity 0.95), 5 W if it is clear anodized like the leg's (0.77),
# but only 0.6 W if it is bare (0.09). Up to 2 W are taken off for posts and neighbors that stand in the way.
AIR, AIR_ANODIZED, AIR_BARE = 9.0, 8.0, 5.5
CASE = 0.2                              # W/K that the drive's own case gives off (December 2026 review)
# W/K from the foot of a drive through the leg's plates to the air, likely and at worst. Its own case is not counted.
# leg_heat.py works it out for the leg as it is drawn, with all its drives warm, and keeps it beside the leg.
LEG = {joint: {name: tuple(cools) for name, cools in drives.items()} for joint, drives in
       json.loads((ROOT / "cad" / "leg" / "heat.json").read_text())["cools"].items()}
RISE = 71.0                             # K, from the room to the X4's own sensor after 90 minutes at 8.5 N·m (maker)
K_ALU, K_STEEL, K_POLYESTER, K_CORK = 167.0, 50.0, 0.3, 0.07    # W/mK. The last two assumed

# N·m that a drive gives for long while the robot walks: root mean square over the worst of many simulated walks, by the
# weight of the robot (kg, everything on board). Worked out on 24 December 2026 for the guided walk on a flat floor,
# with the center of mass 26 mm ahead of the middle between front and hind hips, a light rotor in the X4 and 10 % of
# the torque lost in a knee's rod (assumed).
WALK = {16.5: {"hind knee": 5.16, "hind hip pitch": 4.38, "front hip pitch": 3.61, "front knee": 5.09},
        17.5: {"hind knee": 5.56, "hind hip pitch": 4.64, "front hip pitch": 3.73, "front knee": 5.43},
        18.5: {"hind knee": 5.96, "hind hip pitch": 4.89, "front hip pitch": 3.86, "front knee": 5.77},
        20.0: {"hind knee": 6.55, "hind hip pitch": 5.27, "front hip pitch": 4.06, "front knee": 6.28}}
PLANNED = 18.5                          # kg that the robot is planned to weigh
WALK_HEAVY = {"hind knee": 6.53, "hind hip pitch": 5.25, "front hip pitch": 4.89}   # the same at 18.5 kg, heavy rotor
WALK_X6 = 6.77                          # an X6 at the hind knee of a robot that weighs 19.4 kg because of it
WALK_TODAY = 7.02                       # hind knee at 18.5 kg with the center of mass only 20 mm ahead
ROTORS = {"light": 0.039, "heavy": 0.106}                           # kg·m2 at the output, as in those walks
# Where the leg's cooling was worked out for that joint, and its drive. Nobody has drawn the front leg: as a hind knee.
JOINTS = {"hind knee": ("hind knee", "X4"), "hind hip pitch": ("hip pitch", "X4"),
          "front hip pitch": ("hip pitch", "X4"), "front knee": ("hind knee", "X6")}
ROOM = 30.0                             # °C, a warm room
WARN, STOP = (float(load()["temperature_c"][name]) for name in ("warn", "limit"))

# Cork on steel, dry. One table gives 0.35 for standing contact; the range is an estimate.
CORK_MU = (0.25, 0.35, 0.50)
BRAKE = {"X4": DATA["X4"]["continuous_torque_by_rpm"][30], "X6": HOLD["X6"]}        # N·m wanted at 30 rpm
THRUST_N = 3000.0                       # static load of the thrust bearing, lowest value found


def preload(size: str, torque: float | None = None) -> float:
    return (torque or TIGHTEN[size]) / (NUT_FACTOR * float(size[1:]) / 1000)


# --- masses and inertias from the model -------------------------------------------------------------------------------

def weight(item: Item) -> float:
    """kg"""
    thing = item.thing
    if isinstance(thing, Part):
        return item.shape.Volume() * DENSITY[thing.material] * 1e-6
    kind = getattr(thing, "id", "")
    if kind.startswith("PROFILE"):
        return fr.PROFILES[40, 40]["kg_per_m"] * float(kind.split("x")[-1]) / 1000
    light = {"BRACKET": 0.35, "INSULATOR": 0.25, "SHEET-PC": 0.153, "CORK": 0.03}      # of the weight in steel
    return item.shape.Volume() * STEEL * next((f for start, f in light.items() if kind.startswith(start)), 1.0)


def inertia(items: list[Item]) -> float:
    """kg·m2 about the drive's axis."""
    total = 0.0
    for item in items:
        mass, volume = weight(item), item.shape.Volume()
        center = cq.Shape.centerOfMass(item.shape)
        own = cq.Shape.matrixOfInertia(item.shape)[1][1] * mass / volume        # the drive's axis runs along y
        total += (own + mass * (center.x ** 2 + (center.z - m.axis()) ** 2)) * 1e-6
    return total


@lru_cache
def inertias(s: Stock = METRIC) -> dict[str, float]:
    """kg·m2 of what the rig adds to a drive's output, screws included."""
    out = {}
    for name in DRIVES:
        a = Assembly(name)
        m.add_drive(a, name, s)
        out[f"adapter {name}"] = inertia([i for i in a.items if i.group == "turns"])
    for what, add in (("disc with ring and screws", m.add_disc), ("arm with ring and screws", m.add_arm)):
        a = Assembly(what)
        add(a, *(("X4", s) if add is m.add_arm else (s,)))
        out[what] = inertia([i for i in a.items if i.group in ("turns", "held")])
    return out


def disc_formula(s: Stock = METRIC) -> tuple[float, float]:
    """Mass of the bare disc and its inertia from m (D² + d²) / 8, the way a builder checks it.

    The seven small holes take 0.1 % off."""
    mass = m.disc(s).mass_kg
    return mass, mass * (m.DISC_D ** 2 + m.LEVER_HOLE ** 2) / 8 * 1e-6


@lru_cache
def rig_mass(drive: str = "X6") -> float:
    """kg, without disc and arm. Light on purpose: that is the safe side for tipping."""
    a = m.setup("free", drive)
    return sum(DRIVES[drive].mass if i.name == "drive" else weight(i) for i in a.items if i.group != "reference")


# --- strength ---------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Row:
    what: str
    drive: str
    value: float                        # at the torque that the robot asks of this drive at most
    limit: float
    unit: str
    note: str = ""
    needed: float = FACTOR              # factor that must be left at that torque
    at_peak: float = 1.0                # and at the most that the drive can do. 0: something else holds then

    @property
    def factor(self) -> float:
        return self.limit / self.value

    @property
    def peak_factor(self) -> float:
        return self.factor * ROBOT[self.drive] / PEAK[self.drive]

    @property
    def ok(self) -> bool:
        return self.factor >= self.needed and self.peak_factor >= self.at_peak


def force(drive: str, torque: float | None = None) -> float:
    """N in the load line."""
    return (torque or ROBOT[drive]) / m.ARM[drive] * 1000


def grip(ring, size: str) -> float:
    """N·m that the screws on this circle hold by friction."""
    return len(ring.angles) * preload(size) * MU * ring.circle / 2000


def strength() -> list[Row]:
    rows = []
    for name, drive in DRIVES.items():
        torque, f = ROBOT[name], force(name)
        reach = m.HOUSING_Y - m.line_ends(METRIC)[0]            # from the mounting face to the upper ball
        rows += [
            Row("Load cell, rated load", name, f, CELL_N, "N", "at more it reads wrong"),
            Row("Load cell, safe overload", name, f, CELL_SAFE * CELL_N, "N", "at more it is spoiled"),
            Row("Drive's output bearing", name, on_bearing(name, f, reach), BEARING[name][0], "N",
                "maker's radial load; side force and tilting together"),
            Row("Drive on its plate, friction", name, torque, grip(drive.housing_screws, "M3"), "N·m",
                f"{len(drive.housing_screws.angles)} × M3"),
        ]
        size = m.HUB_SCREW[name][0]
        holds = grip(drive.hub_screws, size)
        if drive.hub_pins:
            rows += [Row("Spacers on the output, friction alone", name, torque, holds, "N·m",
                         f"{len(drive.hub_screws.angles)} × {size}; above it they may slip by up to 0.4 mm", 1.0, 0.0),
                     Row("Spacers on the output after a slip", name, torque, after_a_slip(drive), "N·m",
                         "friction, pins and bent screws together; the output taken as 6061 aluminium")]
        else:
            rows.append(Row("Spacers on the output, friction", name, torque, holds, "N·m",
                            f"{len(drive.hub_screws.angles)} × {size}"))
    name, torque, f = "X6", ROBOT["X6"], force("X6")
    hole, core = 2 * m.W8 + m.BALL, math.pi / 32 * M8_CORE ** 3
    tilt = f * (m.POST_Y - m.line_ends(METRIC)[0])                          # N·mm: the line pulls in front of the posts
    up = f * (m.BALL / 2 + m.W8 + fr.BRACKET_LEG) / (fr.BRACKET_LEG - fr.BRACKET_HOLE)
    strip = 200.0 * METRIC.board ** 2 / 6
    rows += [
        Row("Arm or disc on the face plate, friction", name, torque,
            6 * preload("M6") * MU * m.FACE_CIRCLE / 2000, "N·m", "6 × M6"),
        Row("Lever arm, bent and twisted", name, arm_stress(f), ALUMINIUM_YIELD, "MPa", "worst beside the outer hole"),
        Row("Upper M8 screw, bending", name, f * (hole / 2 + 2 * m.W8) / core, SCREW_YIELD, "MPa",
            "as if the washers did not help"),
        Row("Rod end", name, f, fr.ROD_END["M8"]["static_n"], "N", "lowest static load found for this size"),
        Row("Lower bracket, bending", name, f * (m.BALL / 2 + m.W8 + fr.BRACKET_HOLE) / (29 * 6.0 ** 2 / 6), CAST_YIELD,
            "MPa", "its ribs left out"),
        Row("Slot nut of the lower bracket", name, up, SLOT_NUT_N, "N", "the bracket tips over its heel"),
        Row("Insulator, bending", name, insulator_force(torque, f) * b.INSULATOR_H / 1000, INSULATOR_NM, "N·m",
            "strength of a smaller kind; that of SM-35 was not found"),
        Row("Insulators on their posts, friction", name, insulator_force(torque, f), 2 * MU * preload("M8", BY_HAND),
            "N", f"tightened by hand, {BY_HAND:g} N·m assumed. The insulator and the slot nut both hold"),
        Row("Slot nut under a post", name, post_bracket(torque) + tilt / 2 / 20 / 2, SLOT_NUT_N, "N",
            "two brackets on each post"),
        Row("Rail screw in the board", name, torque * 1000 / (m.RAIL_SCREW_X[1] - m.RAIL_SCREW_X[0]) + tilt / 2 / 20,
            preload("M8", TIGHTEN_WOOD), "N", f"against its preload at {TIGHTEN_WOOD:g} N·m"),
        Row("Base board, bending between the rails", name, tilt / strip, 20.0, "MPa", "a strip 200 mm wide carries it"),
        Row("Face plate, bent by the brake's spring", name, face_bending(), ALUMINIUM_YIELD, "MPa",
            "setup C at 12 N·m with slippery cork", at_peak=0.0),
        Row("Center bolt, bent by the load line and pulled by the spring", name, bolt_stress(), SCREW_YIELD, "MPa",
            "the same", at_peak=0.0),
    ]
    return rows


def arm_stress(line: float) -> float:
    """MPa at the worst place of the lever arm. The load line bends it, and twists it because it pulls behind it."""
    t, far, r0 = METRIC.plate, m.ARM["X6"], m.FACE_D / 2
    lean, behind = math.asin((r0 - m.ARM_END) / far), t / 2 + m.TOP_WASHERS * m.W8 + m.BALL / 2
    worst = 0.0
    for x in range(round(r0), round(far - m.LEVER_HOLE)):
        wide = 2 * (r0 - x * math.sin(lean)) / math.cos(lean)
        bend, twist = 6 * line * (far - x) / (t * wide ** 2), 3 * line * behind / (wide * t ** 2)
        worst = max(worst, math.hypot(bend, math.sqrt(3) * twist))
    return worst


def bolt_stress() -> float:
    """MPa in the center bolt when the brake runs as in face_bending. The disc sits loose on it and pushes sideways."""
    levels, run = m.levels(METRIC), brake("X6")
    bent = run["line"] * ((levels.seat + levels.top) / 2 - levels.front)
    return bent / (math.pi / 32 * M8_CORE ** 3) + run["high"] / (math.pi / 4 * M8_CORE ** 2)


def after_a_slip(drive) -> float:
    """N·m that the plates on the output of the X4 hold once they have slipped until pins and screws stop them.

    The worst case: both spacers are loose too, so only the face plate pushes, 10 mm above the output. A pin then acts
    like a short post in the ground. It presses on one side of its hole near the face and on the other side near the
    bottom, as hard as the metal bears. A screw bends like an S between its thread and its head. That stretches it a
    little for good, and it keeps about 0.6 of its pull (estimated)."""
    screws, pins, high = drive.hub_screws, drive.hub_pins, 2 * METRIC.spacer
    pin = 1.4 * ALUMINIUM_YIELD * pins.d * (math.hypot(2 * high + pins.depth, pins.depth) - 2 * high - pins.depth)
    core, pull = 2.39, 0.6 * preload("M3")                                  # M3 at the bottom of its thread
    share = pull / (math.pi / 4 * core ** 2 * HARD_SCREW_YIELD)
    screw = 2 * (1 - share ** 2) * HARD_SCREW_YIELD * core ** 3 / 6 / (high + METRIC.plate)
    return (0.6 * grip(screws, "M3")
            + (len(pins.angles) * pin * pins.circle + len(screws.angles) * screw * screws.circle) / 2000)


def on_bearing(drive: str, side: float, offset: float) -> float:
    """N on the drive's crossed roller bearing from a side force this far in front of the mounting face (mm).

    The force tilts the output too: that counts as a pair of radial forces on the roller circle, 5 mm behind the face
    (estimated)."""
    return side + 2 * side * (offset + 5.0) / BEARING[drive][1]


def face_bending() -> float:
    """MPa in the face plate when the brake is pressed as hard as the X6's 12 N·m may need.

    The cork ring pushes the plate back, and the plate bends over the edge of the spacers: most over the small ones of
    the X4. The rows of screw holes near that edge triple the stress. The spring's force runs back through the center
    bolt, so nothing of it reaches the drive's bearing."""
    edge = m.SPACER_D["X4"] / 2
    return 3 * 6 / METRIC.plate ** 2 * brake("X6")["high"] * (friction_radius() - edge) / (2 * math.pi * edge)


def insulator_force(torque: float, line: float) -> float:
    """N across one of the four insulators, in the worst corner: the torque's share and a quarter of the load line."""
    share = torque * 1000 / (4 * m.RIM * math.sqrt(2)) / math.sqrt(2)
    return math.hypot(share, share + line / 4)


def post_bracket(torque: float) -> float:
    """N on one slot nut: half the torque pulls the posts up and down as a couple, the other half bends them."""
    couple = torque * 1000 / 2 / (2 * m.POST_X)
    return couple / 2 + torque * 1000 / 4 / (2 * (20 + fr.BRACKET_HOLE))


# --- error of the torque reading --------------------------------------------------------------------------------------

def uncertainty(drive: str, torque: float) -> dict[str, float]:
    """Error of the torque reading in N·m, one term at a time, and their root sum of squares."""
    lever = m.ARM[drive] / 1000
    friction = BALL_FRICTION * torque / lever * fr.ROD_END["M8"]["ball_d"] / 2000
    terms = {
        "load cell, 0.1 % of its range": CELL_ERROR * CELL_N * lever,
        "its zero, 10 K warmer than when it was zeroed": CELL_DRIFT * CELL_N * lever,
        "calibration with known weights, 0.2 %": 0.002 * torque,
        f"lever length, {PLAY:g} mm of play in the screw holes": PLAY / m.ARM[drive] * torque,
        "load line 2° out of square": (1 - math.cos(math.radians(2))) * torque,
        "weight of the arm, corrected to 5 %": 0.05 * weight_torque(drive),
        "friction in the upper rod end": friction,
    }
    once = math.sqrt(sum(v * v for v in terms.values()))
    # a quarter of the friction is left after averaging loading and unloading: estimated
    mean = math.sqrt(once ** 2 - friction ** 2 + (friction / 4) ** 2)
    return terms | {"all together, one reading": once, "all together, mean of loading and unloading": mean}


@lru_cache
def weight_torque(case: str) -> float:
    """N·m that the arm's own weight and the upper half of the load line put on the output. case: X4, X6 or brake."""
    a = Assembly(case)
    if case == "brake":
        m.add_brake(a, METRIC)
    else:
        m.add_arm(a, case, METRIC)
    total, middle = 0.0, (m.axis() + fr.BRACKET_HOLE) / 2
    for item in a.items:
        center = cq.Shape.centerOfMass(item.shape)
        if item.name == "load cell":
            total += weight(item) / 2 * center.x
        elif item.group != "load line" or center.z > middle:
            total += weight(item) * center.x
    return total * G / 1000


# --- inertia of the rotor ---------------------------------------------------------------------------------------------

def candidates() -> list[tuple[str, float]]:
    """What the rotor may weigh in at the output, kg·m2: the maker's figure times the gear ratio squared, and for the X4
    a tenth of it as well.

    The December 2026 review gives both readings, because the maker mixes up units elsewhere. The rig decides."""
    at_output = {name: ROTOR[name] * DATA[name]["gear_ratio"] ** 2 for name in ROTOR}
    return [("X4, a tenth of the maker's figure", at_output["X4"] / 10), ("X4, maker's figure", at_output["X4"]),
            ("X6, maker's figure", at_output["X6"])]


def with_disc(rotor: float, drive: str) -> float:
    return rotor + inertias()[f"adapter {drive}"] + inertias()["disc with ring and screws"]


def inertia_test(rotor: float, drive: str, rpm: float = 60.0, error: float = 0.01) -> dict[str, float]:
    """Two runs with the same torque, with and without the disc. error: relative error of each acceleration.

    The torque is 3 N·m, or half of that if the drive alone would reach `rpm` in less than 40 ms. Delays and filters in
    the drive take a few milliseconds, and the run has to be much longer than they are."""
    alone, loaded = rotor + inertias()[f"adapter {drive}"], with_disc(rotor, drive)
    torque = 3.0 if rpm * RPM * alone / 3.0 > 0.04 else 1.5
    gain = loaded / inertias()["disc with ring and screws"]         # how much an error of the accelerations grows
    return {"torque": torque, "a1": torque / alone, "a2": torque / loaded, "t1": rpm * RPM * alone / torque,
            "t2": rpm * RPM * loaded / torque, "gain": gain,
            "error": math.hypot(gain * error * math.sqrt(2), disc_error())}


def disc_error(mass_g: float = 10.0, diameter: float = 0.3, uneven: float = 0.003) -> float:
    """Relative: scale ±10 g, diameter ±0.3 mm, and a plate whose thickness changes from the middle to the edge."""
    mass, _ = disc_formula()
    return math.sqrt((mass_g / 1000 / mass) ** 2 + (2 * diameter / m.DISC_D) ** 2 + uneven ** 2)


def speeds(drive: str) -> dict[str, float]:
    """rpm of the disc in setup B."""
    data = DATA[drive]
    return {"the controller's limit": data["speed_limit_rpm"],
            "the controller switches the drive off": OVERSPEED * data["speed_limit_rpm"],
            "nothing holds the drive back": data["no_load_speed_rpm"] * SUPPLY / data["rated_voltage"]}


def energy(rotor: float, drive: str, rpm: float) -> float:
    return 0.5 * with_disc(rotor, drive) * (rpm * RPM) ** 2


def coast(rotor: float, drive: str, rpm: float) -> float:
    """s until the disc stands still after a stop. Only the friction in the drive brakes it."""
    return with_disc(rotor, drive) * rpm * RPM / BACK_DRIVE[drive]


# --- tipping ----------------------------------------------------------------------------------------------------------

def tipping(torque: float, drive: str) -> dict[str, float]:
    """Only a drive that speeds something up pushes against the table. In all other tests the forces stay inside."""
    half = m.BOARD / 2 / 1000
    holds = rig_mass(drive) * G * half
    lever = (m.BOARD - m.BATTEN / 2) / 1000         # from the edge it would tip over to the clamp on the other side
    return {"holds": holds, "factor": holds / torque, "clamp": max(0.0, FACTOR * torque - holds) / lever}


# --- heat -------------------------------------------------------------------------------------------------------------

def fin(conductivity: float, thick: float, inner: float, outer: float, air: float) -> float:
    """How well a round plate (mm) works as a cooling fin: 1 if all of it were as warm as its foot in the middle."""
    inner, outer = inner / 1000, outer / 1000
    k = math.sqrt(2 * air / (conductivity * thick / 1000))
    top = k1(k * inner) * i1(k * outer) - i1(k * inner) * k1(k * outer)
    low = i0(k * inner) * k1(k * outer) + k0(k * inner) * i1(k * outer)
    return 2 * inner / (k * (outer ** 2 - inner ** 2)) * top / low


def plate_area(name: str, s: Stock = METRIC) -> float:
    """cm2 of the drive plate that air touches. The ring under the drive does not count."""
    covered = math.pi / 4 * (DRIVES[name].body_d ** 2 - (m.SPACER_D[name] + 2 * m.HUB_AIR) ** 2)
    return (m.drive_plate(name, s).solid.val().Area() - covered) / 100


def heat_paths() -> dict[str, float]:
    """W/K away from the drive by each path."""
    out = {}
    for name, drive in DRIVES.items():
        for air, how in ((AIR, "painted"), (AIR_BARE, "if it were bare")):
            works = fin(K_ALU, METRIC.plate, drive.body_d / 2, m.PLATE_W / math.sqrt(math.pi), air)
            out[f"drive plate {name}, {how}"] = air * plate_area(name) * 1e-4 * works
    gap = (b.INSULATOR_H - 2 * b.INSULATOR_THREAD) / 1000
    out["four insulators together"] = 4 * K_POLYESTER * math.pi / 4 * 0.022 ** 2 / gap
    face = (m.face_plate().solid.val().Area() + m.ring().solid.val().Area() + m.arm().solid.val().Area()) * 1e-6
    # 0.7: some faces lie on each other
    out["face plate, ring and arm, bare, if they were as warm as the drive"] = AIR_BARE * face * 0.7
    return out


def copper_loss(drive: str, torque: float, warm: float = 1.3) -> float:
    """W in the windings. warm: copper at about 100 °C against 20 °C."""
    amps = torque / DATA[drive]["torque_per_phase_arms"]
    return 1.5 * DATA[drive]["line_resistance"] * amps ** 2 * warm


def settle(name: str, how: str = "painted") -> tuple[float, float]:
    """K above the room at the end of the hold at 0 rpm, and minutes until 63 % of it are reached."""
    away = heat_paths()[f"drive plate {name}, {how}"] + CASE
    store = m.drive_plate(name).mass_kg * 900 + DRIVES[name].mass * 500        # J/K, aluminium; copper and steel
    return copper_loss(name, HOLD[name]) / away, store / away / 60


def on_the_leg(joint: str, name: str) -> tuple[float, float, float]:
    """What a drive holds on this joint of the leg, as a share of what it holds on the rig: likely, with the plates at
    their worst, and with a drive as well that hands its heat to the plate without any resistance.

    The heat flows from the winding to the plate, and from there to the air. The first part goes with the drive, and
    setup A measures it. Until then it is estimated from the maker's end temperature."""
    rig, likely, worst = (1 / (away + CASE) for away in (heat_paths()[f"drive plate {name}, painted"],
                                                         *LEG[joint][name]))
    inside = RISE / copper_loss(name, HOLD[name]) - rig
    return tuple(math.sqrt((drive + rig) / (drive + leg)) for drive, leg in (
        (inside, likely), (inside, worst), (0.0, worst)))


def needed(torque: float, joint: str, motor: float, drive: str | None = None) -> float:
    """N·m that a drive has to hold on this rig, RISE warmer than the room, so that its motor gets no warmer than
    `motor` °C when it gives `torque` for long on the leg, in a warm room. The leg's poorer cooling is in it."""
    place, planned = JOINTS[joint]
    return torque / on_the_leg(place, drive or planned)[0] / math.sqrt((motor - ROOM) / RISE)


def both(torque: float, joint: str, drive: str | None = None) -> tuple[float, float]:
    """The same for the temperature at which the controller warns, and for the one at which it stops the drive."""
    return tuple(round(needed(torque, joint, motor, drive), 1) for motor in (WARN, STOP))


GETS = ("X4 on all six joints, as planned", "X4 on all six, but the robot rests in between",
        "X6 on the two hind knees", "X6 on the two hind hips as well, or a robot that only crawls")


def limits(walk: dict[str, float]) -> tuple[str, ...]:
    """What the X4 holds, for each line of GETS."""
    safe, limit = both(walk["hind knee"], "hind knee")
    hips = both(walk["hind hip pitch"], "hind hip pitch")[1]
    return f"{safe} N·m or more", f"{limit} to {safe} N·m", f"{hips} to {limit} N·m", "less"


def answers() -> str:
    """The table in chapter 9 of the guide. For the heaviest robot nobody has worked out a heavy rotor."""
    heaviest = max(WALK)
    walks = {f"{PLANNED:g} kg, light rotor": WALK[PLANNED], f"{PLANNED:g} kg, heavy rotor": WALK_HEAVY,
             f"{heaviest:g} kg, light rotor": WALK[heaviest]}
    return table(("The robot gets", *walks), list(zip(GETS, *map(limits, walks.values()))))


def decision() -> str:
    """The two tables of the README that say what the hold test decides."""
    lighter = max(kg for kg in WALK if kg < PLANNED)
    gets = (GETS[0], f"{GETS[1]}, or it weighs {lighter:g} kg at most", *GETS[2:])
    first = table(("The robot gets", f"if the X4's rotor is light ({ROTORS['light']} kg·m² at the output, or less) and "
                   "the X4 holds", f"or if it is heavy (near {ROTORS['heavy']} kg·m²) and the X4 holds"),
                  list(zip(gets, limits(WALK[PLANNED]), limits(WALK_HEAVY))))
    names = [f"{joint[0].upper()}{joint[1:]}, {drive}" for joint, (_, drive) in JOINTS.items()]
    second = table(("The robot weighs", *names),
                   [(f"{kg:g} kg", *("{} / {}".format(*both(walk[joint], joint)) for joint in JOINTS))
                    for kg, walk in WALK.items()])
    return f"{first}\n\nFor other weights, in N·m, to stay cool / at the very least (light rotor):\n\n{second}"


# --- brake ------------------------------------------------------------------------------------------------------------

def friction_radius() -> float:
    """mm. Where the friction of a ring that is pressed on evenly may be thought to act."""
    outer, inner = m.FACE_D / 2, m.RING_BORE / 2
    return 2 / 3 * (outer ** 3 - inner ** 3) / (outer ** 2 - inner ** 2)


def spring_force(torque: float, mu: float) -> float:
    return torque * 1000 / (mu * friction_radius())


def disc_cooling() -> float:
    """W/K that the standing disc gives off when the cork ring heats it. Taken as bare, which is the hot side."""
    inner, outer = m.FACE_D / 2, m.DISC_D / 2
    rim = 2 * math.pi * (outer ** 2 - inner ** 2) * 1e-6
    return AIR_BARE * (rim * fin(K_STEEL, METRIC.plate, inner, outer, AIR_BARE) + math.pi * inner ** 2 * 1e-6)


def brake(drive: str, rpm: float = 30.0) -> dict[str, float]:
    torque = BRAKE[drive]
    watts = torque * rpm * RPM
    ring = math.pi / 4 * (m.FACE_D ** 2 - m.RING_BORE ** 2)
    return {"torque": torque, "watts": watts, "line": torque / m.BRAKE * 1000,
            "low": spring_force(torque, CORK_MU[2]), "likely": spring_force(torque, CORK_MU[1]),
            "high": spring_force(torque, CORK_MU[0]), "pressure": spring_force(torque, CORK_MU[0]) / ring,
            "rise": watts / disc_cooling(), "through cork": K_CORK * ring * 1e-6 / (METRIC.plate / 1000)}


# --- stiffness and delay ----------------------------------------------------------------------------------------------

LOCKED = {"X4, 110 mm lever": ("X4", 110.0), "X6, 160 mm lever": ("X6", 160.0), "X4, 160 mm lever": ("X4", 160.0)}


def give(lever: float) -> dict[str, float]:
    """mm that the load line's end moves for each newton in it, by what gives way. Simple beams, hand formulas.

    Slot joints and screws are taken as rigid, so the real rig gives more. That is why the guide reads the swing from
    the test itself instead of trusting this."""
    bar = fr.PROFILES[40, 40]["i_weak"] * 1e4
    offset = m.POST_Y - m.line_ends(METRIC)[0]                          # the line pulls this far in front of the posts
    near = m.RAIL_Y[0] - m.line_ends(METRIC)[1]                         # and in front of the front rail
    t = METRIC.plate
    free, twist = lever - m.FACE_D / 2, t / 2 + m.TOP_WASHERS * m.W8 + m.BALL / 2
    lift = m.RAIL_SCREW_X[1] - m.RAIL_SCREW_X[0]
    out, inside = lever - m.RAIL_SCREW_X[0], m.RAIL_SCREW_X[1] - lever
    strip = 200.0 * METRIC.board ** 3 / 12                              # a strip of board 200 mm wide takes part
    apart = m.RAIL_Y[1] - m.RAIL_Y[0]
    # The rails twist too: the front one where the bracket pulls, the back one at the feet of both posts.
    left, right = (side * m.POST_X - m.RAIL_SCREW_X[0] for side in (-1, 1))
    feet = (left * (lift - left) + right * (lift - right) + 2 * left * (lift - right)) / (4 * lift)
    return {
        "load cell": CELL_DEFLECTION / CELL_N,
        "base board, bent between the rails": offset * (offset + near) / 2 * apart / (E_PLY * strip),
        "posts, bent forward": offset ** 2 * m.axis() / (E_ALU * 2 * bar),
        "rails, bent": (out * inside) ** 2 / (3 * E_ALU * bar * lift) + lever ** 2 * lift / (12 * E_ALU * bar),
        "rails, twisted": (near ** 2 * out * inside / lift + offset ** 2 * feet) / (G_ALU * PROFILE_TWIST),
        "insulators": lever ** 2 / (4 * 1.0e4 * 2 * m.RIM ** 2) + 1 / (4 * 1.0e4),      # 10 kN/mm each, estimated
        "lever arm": free ** 3 / (3 * E_ALU * t * 60.0 ** 3 / 12) + twist ** 2 * free / (G_ALU * 60.0 * t ** 3 / 3),
    }


def locked_stiffness(lever: float) -> float:
    """N·m/rad at the output."""
    return lever ** 2 / sum(give(lever).values()) / 1000


def swing(drive: str, rotor: float, lever: float) -> tuple[float, float]:
    """Hz of the rotor swinging against the load line, and ms until the load cell sees 10 % of a torque step."""
    mass = rotor + inertias()[f"adapter {drive}"] + inertias()["arm with ring and screws"]
    omega = math.sqrt(locked_stiffness(lever) / mass)
    return omega / math.tau, math.acos(0.9) / omega * 1000


def rotor_steps(drive: str) -> tuple[float, float, float]:
    """The hold test runs in three positions: as built, and with the upper rod end one turn farther out and in.

    Returns the degrees that one such turn moves the arm, the degrees that it moves the rotor, and by how much a winding
    can get more heat in a worse position than in the hottest of the three. At standstill each of the three phases
    carries I × cos(a) with its own a, 120 degrees apart, and its heat goes with cos²(a). So the hottest phase has
    between 3/4 and all of the largest possible heat, and this repeats every 60 degrees of a."""
    arm = math.degrees(1.25 / m.ARM[drive])
    rotor = arm * DATA[drive]["gear_ratio"]
    step = rotor * POLE_PAIRS[drive] % 60
    tried = sorted((0.0, step, 60 - step))
    gap = max(two - one for one, two in zip(tried, (*tried[1:], 60.0)))
    return arm, rotor, 1 / math.cos(math.radians(gap / 2)) ** 2 - 1


# --- output -----------------------------------------------------------------------------------------------------------

def table(head: tuple[str, ...], rows: list[tuple]) -> str:
    lines = ["| " + " | ".join(head) + " |", "|" + " --- |" * len(head)]
    return "\n".join(lines + ["| " + " | ".join(str(c) for c in row) + " |" for row in rows])


def number(value: float) -> str:
    return f"{value:,.0f}" if value >= 100 else f"{value:.3g}"


def tightening() -> str:
    """The table of torques for the build guide."""
    def key(size: str) -> str:
        return f"{SOCKET[size][2]:g} mm"
    return table(("Screw", "Where", "Tool", "Tighten to"), [
        ("M3 × 12, M3 × 14", "drive to its plate", key("M3"), f"{TIGHTEN['M3']:g} N·m"),
        ("M3 × 20", "face plate to the X4", key("M3"), f"{TIGHTEN['M3']:g} N·m"),
        ("M4 × 20", "face plate to the X6", key("M4"), f"{TIGHTEN['M4']:g} N·m"),
        ("M4 × 20", "thermistor on the plate", key("M4") + " and 7 mm wrench",
         "by hand, until the lug no longer turns"),
        ("M6 × 20", "arm or disc to the face plate", key("M6"), f"{TIGHTEN['M6']:g} N·m"),
        ("Set screw M8 × 20", "insulators to the posts", "4 mm", f"by hand: {m.STUD_OUT:g} mm must stick out"),
        ("Insulator", "on its set screw", "your hand", "as tight as you can"),
        ("M8 × 16", "brackets, earth screw", key("M8"), f"{TIGHTEN['M8']:g} N·m"),
        ("M8 × 16", "drive plate to the insulators", key("M8"), f"{TIGHTEN_INSULATOR:g} N·m"),
        ("M8 × 30", "in the wooden board", key("M8"), f"{TIGHTEN_WOOD:g} N·m: the washer just starts to sink in"),
        ("M8 × 40", "both ends of the load line", key("M8") + " and 13 mm wrench", f"{TIGHTEN['M8']:g} N·m"),
        ("Thin nut M8", "load cell, center bolt", "13 mm wrench", "10 N·m, or firmly by hand"),
    ])


def constants() -> dict:
    """What a test program must know about the rig. Written to cad/rig/constants.json by the build. SI units."""
    out = {
        "note": "Calculated from the CAD model by cad/rig/calc.py, not measured. "
                "Units: m, kg, kg m2, N, N m, N m/rad, W/K.",
        "most_torque": dict(ROBOT),     # up to here everything holds twice as much
        "most_jump": {"from": JUMP_FROM, **JUMP},
        "lever": {**{name: length / 1000 for name, length in m.ARM.items()}, "brake": m.BRAKE / 1000},
        "weight_torque": {case: round(weight_torque(case), 3) for case in (*m.ARM, "brake")},
        "load_cell": {"rated_load": round(CELL_N, 1), "rated_output_mv_per_v": 2.0, "safe_overload": CELL_SAFE},
        "locked_stiffness": {name: float(round(locked_stiffness(lever), -2)) for name, (_, lever) in LOCKED.items()},
        "mount_to_air": {                                                       # the drive's own case included
            "rig": {name: round(heat_paths()[f"drive plate {name}, painted"] + CASE, 3) for name in DRIVES},
            **{joint.replace(" ", "_"): {name: round(likely + CASE, 3) for name, (likely, _) in cools.items()}
               for joint, cools in LEG.items()}},
        "needed": {     # N·m to hold on this rig, the motor motor_rise K above the room. The leg's cooling is in it
            "robot_mass": PLANNED, "motor_rise": RISE,
            **{f"{name}_rotor": {"inertia": ROTORS[name],
                                 **{joint.replace(" ", "_"): dict(zip(("cool", "least"), both(torque, joint)))
                                    for joint, torque in walk.items()}}
               for name, walk in (("light", WALK[PLANNED]), ("heavy", WALK_HEAVY))},
            "X6_at_hind_knee": dict(zip(("cool", "least"), both(WALK_X6, "hind knee", "X6")))},
        "needed_heavier": {     # the same for the heaviest robot of WALK, because PLANNED is an aim. For that weight
            "robot_mass": max(WALK), "motor_rise": RISE,        # nobody simulated a heavy rotor, or X6 at hind knees
            "light_rotor": {"inertia": ROTORS["light"],
                            **{joint.replace(" ", "_"): dict(zip(("cool", "least"), both(torque, joint)))
                               for joint, torque in WALK[max(WALK)].items()}}},
        "sheet": {},
    }
    for s in (METRIC, INCH):
        mass, formula = disc_formula(s)
        out["sheet"][s.name] = {
            "added_inertia": {key.replace(" ", "_"): float(f"{value:.4g}") for key, value in inertias(s).items()},
            "disc": {"mass": round(mass, 3), "kg_per_mm": round(mass / s.plate, 3), "outer_diameter": m.DISC_D / 1000,
                     "bore": round(m.LEVER_HOLE / 1000, 6), "inertia": float(f"{formula:.4g}")}}
    return out


def report() -> str:
    """All tables in Markdown. cad/rig/README.md carries this text between two markers."""
    out = ["**Forces and strength**", ""]
    out.append("At the most torque that the robot asks of a drive (" + ", ".join(
        f"{name} {ROBOT[name]:g} N·m" for name in DRIVES) + ") a factor of 2 must be left. At the most that the drive "
        "itself can do for seconds (" + ", ".join(f"{name} {PEAK[name]:g} N·m" for name in DRIVES)
        + ") nothing may break.")
    out.append("")
    out.append(table(("What", "Drive", "Value", "Limit", "Factor", "Factor at the drive's peak", "Note"), [
        (r.what, r.drive, f"{number(r.value)} {r.unit}", f"{number(r.limit)} {r.unit}", f"{min(r.factor, 99):.1f}",
         f"{min(r.peak_factor, 99):.1f}" if r.at_peak else "does not count", r.note) for r in strength()]))
    out += ["", "**Error of the torque reading** (N·m)", ""]
    cases = [("X4", HOLD["X4"]), ("X4", ROBOT["X4"]), ("X6", HOLD["X6"]), ("X6", ROBOT["X6"])]
    columns = [uncertainty(*c) for c in cases]
    out.append(table(("Source", *(f"{d} at {t:g} N·m" for d, t in cases)),
                     [(key, *(f"{c[key]:.3f}" for c in columns)) for key in columns[0]]))
    one, mean = "all together, one reading", "all together, mean of loading and unloading"
    out += ["", "One reading is good to " + ", ".join(
        f"{100 * c[one] / t:.1f} % ({d}, {t:g} N·m)" for (d, t), c in zip(cases, columns))
        + ". The mean of loading and unloading is good to " + ", ".join(
        f"{100 * c[mean] / t:.1f} %" for (d, t), c in zip(cases, columns)) + "."]
    out += ["", "In the long hold the load cell creeps as well, by up to 50 g an hour (maker). That adds "
            + " and ".join(f"{CELL_CREEP * m.ARM[name] / 1000:.2f} N·m with an {name}" for name in DRIVES)
            + ". Read the zero again after the hold: the difference shows it."]
    out += ["", "**Known inertia and what the test makes of it**", ""]
    rows = []
    for what in inertias():
        rows.append((what, *(f"{inertias(s)[what]:.6f}" for s in (METRIC, INCH))))
    rows.append(("bare disc, by m (D² + d²) / 8", *(
        f"{disc_formula(s)[1]:.4f} ({disc_formula(s)[0]:.2f} kg)" for s in (METRIC, INCH))))
    out.append(table(("What turns with the output", "6 mm sheet (kg·m²)", "1/4 in sheet (kg·m²)"), rows))
    out += ["", f"With your own scale and tape measure the disc's inertia is good to {100 * disc_error():.1f} %.", ""]
    rows = []
    for name, rotor in candidates():
        r = inertia_test(rotor, name[:2])
        rows.append((name, f"{rotor:.4f}", f"{r['torque']:g} N·m", f"{r['a1']:.0f}", f"{r['a2']:.0f}",
                     f"{1000 * r['t1']:.0f} and {1000 * r['t2']:.0f}", f"× {r['gain']:.1f}",
                     f"{100 * r['error']:.1f} %"))
    out.append(table(("Rotor", "Inertia at the output (kg·m²)", "Torque", "rad/s² without disc", "with disc",
                      "ms to 60 rpm", "Errors of the accelerations count", "Error of the result"), rows))
    out += ["", "Each acceleration is taken as known to 1 % (assumed). With 3 % the error of the result is three times "
            "as large. The maker's figure for the X4 can be read in two ways, as it stands or as a tenth of it. This "
            "test decides even then."]
    out += ["", "**The disc at speed, and after a stop**", ""]
    out.append(table(("Rotor", "Speed", "How it gets there", "Energy (J)", "Keeps turning after a stop (s)"), [
        (n, f"{rpm:.4g} rpm", why, f"{energy(rotor, n[:2], rpm):.1f}", f"{coast(rotor, n[:2], rpm):.1f}")
        for n, rotor in candidates() for why, rpm in speeds(n[:2]).items()]))
    trip, most = (max(speeds(name)[why] for name in DRIVES) * RPM * m.DISC_D / 2000
                  for why in ("the controller switches the drive off", "nothing holds the drive back"))
    out += ["", f"The rim moves at {trip:.1f} m/s when the controller switches off, and at {most:.1f} m/s if nothing "
            f"holds the drive back. After a stop only the drive's own friction brakes the disc ({BACK_DRIVE['X4']:g} "
            f"N·m in an X4, {BACK_DRIVE['X6']:g} N·m in an X6, maker). The last speed is calculated: the maker's speed "
            f"without load times {SUPPLY:g} V over the drive's rated voltage."]
    out += ["", "**Tipping**", ""]
    six, four = (tipping(ROBOT[name], name) for name in ("X6", "X4"))
    out.append(f"The rig weighs about {rig_mass('X6'):.0f} kg with an X6, without disc and arm. Only a drive that "
               f"speeds up the disc pushes against the table. The weight alone holds {six['holds']:.0f} N·m. At "
               f"{ROBOT['X6']:g} N·m each side needs a clamp that holds {six['clamp']:.0f} N or more, factor 2 included"
               f" ({four['clamp']:.0f} N at {ROBOT['X4']:g} N·m with an X4). At the X6's peak of {PEAK['X6']:g} N·m it "
               f"would be {tipping(PEAK['X6'], 'X6')['clamp']:.0f} N.")
    out += ["", "**Heat**", ""]
    out.append(table(("Path away from the drive", "W/K"), [(k, f"{v:.2f}") for k, v in heat_paths().items()]))
    out.append("")
    out.append(f"Assumed: for each degree that it is warmer than the room, a square meter of painted plate gives off "
               f"{AIR:g} W, one of clear anodized plate, as on the leg, {AIR_ANODIZED:g} W and one of bare metal "
               f"{AIR_BARE:g} W. The spots that stay without paint count as painted, "
               f"which is 3 % too much at most. The drive's own case adds about {CASE:g} W/K.")
    out.append("")
    out.append(table(("Hold at 0 rpm", "Heat in the copper", "Plate warmer than the room", "63 % of that after",
                      "If the plate were bare"), [
        (f"{name}, {HOLD[name]:g} N·m", f"{copper_loss(name, HOLD[name]):.0f} W", f"{settle(name)[0]:.0f} K",
         f"{settle(name)[1]:.0f} min", f"{settle(name, 'if it were bare')[0]:.0f} K") for name in DRIVES]))
    out += ["", "The same drive on the leg:", ""]
    rows = [("the rig", name, f"{heat_paths()[f'drive plate {name}, painted'] + CASE:.2f}", *3 * ("100 %",))
            for name in DRIVES]
    rows += [(joint, name, "{:.2f}, at worst {:.2f}".format(*(away + CASE for away in LEG[joint][name])),
              *(f"{100 * share:.0f} %" for share in on_the_leg(joint, name))) for joint in LEG for name in LEG[joint]]
    out.append(table(("Place", "Drive", "Mount to air, case included (W/K)", "Torque that it holds",
                      "With the plates at their worst", "With no resistance in the drive as well"), rows))
    out += ["", "**Three positions in the hold test**", ""]
    rows = [(name, f"{arm:.2f}°", f"{rotor:.0f}°", f"{60 / POLE_PAIRS[name]:.1f}°", f"{100 * more:.0f} %",
             f"{50 * more:.0f} %") for name in DRIVES for arm, rotor, more in (rotor_steps(name),)]
    out.append(table(("Drive", "One turn of the rod end moves the arm by", "and the rotor by",
                      "The pattern of the three windings repeats every",
                      "A worse position can heat a winding more by", "In torque"), rows))
    out += ["", "**Brake (setup C)**", ""]
    both = {name: brake(name) for name in DRIVES}
    out.append(table(("", *(f"{name}, {both[name]['torque']:g} N·m at 30 rpm" for name in DRIVES)), [
        ("Heat in the friction ring", *(f"{r['watts']:.0f} W" for r in both.values())),
        ("Force of the spring, friction 0.35", *(f"{r['likely']:.0f} N" for r in both.values())),
        ("the same, friction 0.50 and 0.25", *(f"{r['low']:.0f} and {r['high']:.0f} N" for r in both.values())),
        ("Spring pressed together by", *(f"{r['low'] / b.SPRING_RATE:.1f} to {r['high'] / b.SPRING_RATE:.1f} mm"
                                         for r in both.values())),
        ("Pressure on the cork, at most", *(f"{r['pressure']:.2f} MPa" for r in both.values())),
        ("Force in the load line", *(f"{r['line']:.0f} N" for r in both.values())),
        ("Disc warmer than the room, near the cork", *(f"{r['rise']:.0f} K" for r in both.values()))]))
    turn = 1.25 * b.SPRING_RATE * CORK_MU[1] * friction_radius() / 1000
    out += ["", f"One turn of the nut changes the torque by about {turn:.1f} N·m. The cork lets "
            f"{both['X4']['through cork']:.2f} W/K through, so the drive feels little of the brake's heat. Spring and "
            f"thrust bearing carry {b.SPRING_MOST * b.SPRING_RATE:,.0f} N and {THRUST_N:,.0f} N."]
    out += ["", "**The locked arm gives way, and that delays the reading**", ""]
    parts = [give(lever) for _, lever in LOCKED.values()]
    rows = [(what, *(f"{1000 * p[what]:.2f}" for p in parts)) for what in parts[0]]
    rows.append(("all together", *(f"{1000 * sum(p.values()):.2f}" for p in parts)))
    rows.append(("as stiffness at the output (kN·m/rad)", *(f"{locked_stiffness(lever) / 1000:.0f}"
                                                            for _, lever in LOCKED.values())))
    out.append(table(("µm for each newton in the load line", *LOCKED), rows))
    out.append("")
    rows = []
    for name, rotor in candidates():
        for case, (drive, lever) in LOCKED.items():
            if drive == name[:2]:
                hertz, late = swing(drive, rotor, lever)
                rows.append((name, f"{lever:g} mm", f"{hertz:.0f}", f"{late:.1f}"))
    out.append(table(("Rotor on the locked arm", "Lever", "Swings at (Hz)",
                      "10 % of a step reaches the cell after (ms)"), rows))
    return "\n".join(line if line.startswith(("|", "**")) else textwrap.fill(line, 120) for line in out)


if __name__ == "__main__":
    print(report())
