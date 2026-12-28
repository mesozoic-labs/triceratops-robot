# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""How high does the hip stand, is the stand stiff and strong enough, does it tip, and do the cables reach?

    python -m cad.stand.calc            prints all tables that stand in cad/stand/README.md

Everything is calculated from the model and from the leg's masses. Where a number is an estimate or an assumption, its
line says so.
"""

from __future__ import annotations

import json
import math
import textwrap
from dataclasses import dataclass, replace
from functools import lru_cache

import cadquery as cq
import numpy as np

from cad.common import frame as fr
from cad.common.assembly import Item
from cad.leg import layout as leg
from cad.leg.strength import bumpers
from cad.rig import bought as rb
from cad.rig import calc as rig
from cad.rig.bought import INCH, METRIC, Stock
from cad.rig.calc import CELL_N, CELL_SAFE, ROTORS, SLOT_NUT_N, TIGHTEN_WOOD, G, preload, table
from cad.rig.model import BOARD
from cad.rig.model import GUARD_X as GUARD_HALF
from robot.definition import load

from . import bought, frame, hit, reach
from . import model as m

PROFILE_YIELD = 160.0                   # MPa, assumed. Makers of profiles name about 200
WOOD_MU = 0.25                          # wood on anodized aluminium: assumed, 0.2 to 0.4 are usual
WOOD_MPA = 20.0                         # plywood in bending: assumed, on the low side
SLIDE_MU = {"waxed": 0.10, "dry": 0.20}                 # carriage on the posts: assumed
RIB = 898.0                             # mm3, section modulus of a bracket's leg with its ribs, beside the screw hole
CLAMP_N = 1000.0                        # N that one F-clamp holds, tightened by hand: assumed
BOX_KG = 10.0                           # electronics box with what is in it: estimated from its steel sheet
JOINTS, X4 = leg.JOINTS, load()["drives"]["X4"]
FIRST_NM, FIRST_RPM = 3.0, 20.0         # what the board allows as long as a drive is not calibrated
SPEEDS = (0.25, 0.5, 0.75, 1.0, 1.5, 2.0)               # m/s, of the foot when it hits
ROBOT_KNEE = {"soft": (58, 69), "hard": (80, 89)}       # N·m, mean and highest of six simulated stumbles of the robot
STANDING_N, TROT_N = 41.0, 91.0         # what a hind foot of the robot of 18.5 kg carries: calculated


# --- masses -----------------------------------------------------------------------------------------------------------

@lru_cache
def leg_masses() -> list[tuple[str, float, np.ndarray]]:
    """Name, kg and center (mm, frame of the leg at zero) of each part of the leg that moves as one."""
    data = json.loads(hit.MASSES.read_text())
    return [(name, body["mass_kg"], 1000 * (np.array(data["joint_m"][name]) + body["center_from_joint_m"]))
            for name, body in data["bodies"].items()]


def leg_kg() -> float:
    return sum(kg for _, kg, _ in leg_masses())


def real(items: list[Item]) -> list[Item]:
    """Without what is only drawn, like the lugs, and without the electronics box."""
    return [i for i in items if i.group not in ("reference", "box")]


def mass_and_center(items: list[Item]) -> tuple[float, np.ndarray]:
    """kg, and the center in mm."""
    kg = np.array([rig.weight(i) for i in items])
    at = np.array([cq.Shape.centerOfMass(i.shape).toTuple() for i in items])
    return float(kg.sum()), (kg[:, None] * at).sum(0) / kg.sum()


@lru_cache
def carriage(weight: bool = False) -> tuple[float, np.ndarray]:
    """What slides on the posts, without the leg: kg, and its center seen from the hip."""
    kg, at = mass_and_center([i for i in real(m.setup("A", weight=weight).items) if i.group == "carriage"])
    return kg, at - np.array([0.0, 0.0, m.hip_free()])


def sliding(weight: bool = False) -> tuple[float, float]:
    """kg that slide on the posts with the leg, and how far their center is in front of the middle of the posts, mm."""
    kg, at = carriage(weight)
    total = kg + leg_kg()
    y = (kg * at[1] + sum(k * c[1] for _, k, c in leg_masses())) / total
    return total, y - m.POST_Y


@lru_cache
def stand(letter: str = "A") -> tuple[float, np.ndarray]:
    """The whole stand with the leg: kg and center."""
    kg, at = mass_and_center(real(m.setup(letter).items))
    ours, hip = leg_kg(), np.array([0.0, 0.0, m.hip_of(letter)])
    return kg + ours, (kg * at + sum(k * (c + hip) for _, k, c in leg_masses())) / (kg + ours)


# --- what the leg can do ----------------------------------------------------------------------------------------------

def knee_lever(high: float) -> float:
    """How far (mm) the knee is beside the line from the hip to the foot, the hip `high` over the plate."""
    far = high - leg.SOLE_DROP - leg.SOLE_R
    cosine = (leg.THIGH_L ** 2 + leg.SHANK_L ** 2 - far ** 2) / (2 * leg.THIGH_L * leg.SHANK_L)
    return leg.THIGH_L * leg.SHANK_L * math.sqrt(max(0.0, 1 - cosine ** 2)) / far


def over_foot(flexion: float) -> float:
    """Height of the hip over the floor with the foot right under it and the knee at this angle (degrees)."""
    x, _, z, _ = leg.place("shank", (0.0, 0.0, flexion, 0.0)) @ (leg.ANKLE[0], 0.0, leg.ANKLE[1], 1.0)
    return math.hypot(x, z) + leg.SOLE_DROP + leg.SOLE_R


def stretched() -> float:
    """Largest height of the hip over the floor with the foot under it, at the soft limit of the knee."""
    return over_foot(JOINTS["flexion"]["soft_deg"][0])


def rests(weight: bool = False) -> float:
    """Setup C without power: how high over the plate the hip comes to rest. The foot stands right under it, and the
    rubber stop of the knee carries leg and carriage. That plug pushes back in proportion to the angle."""
    plug = next(b for b in bumpers() if b.joint == "Knee bent")
    touches, bent = plug.hard - plug.early, 0.0
    for _ in range(20):
        high = over_foot(touches + bent)
        bent = sliding(weight)[0] * G * knee_lever(high) / 1000 / plug.torque * plug.early
    return high


def presses(torque: float, high: float) -> float:
    """N of the foot on the plate when the knee drive gives `torque` (N·m) and the foot is right under the hip."""
    return 1000 * torque / knee_lever(high)


HIGH_LOAD = 380.0                       # hip over the plate for the largest forces in setup B, knee nearly straight


# --- the frame under load ---------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Load:
    what: str
    force: tuple[float, float, float]   # N on the leg: forward, outboard, up
    on: str                             # what the foot pushes against
    factor: float                       # that has to be left. 0: only to see what would happen


LOADS = (Load("normal test, 250 N up", (0.0, 0.0, 250.0), "plate", 2.0),
         Load("580 N up, three times the weight of the robot", (0.0, 0.0, 580.0), "plate", 1.5),
         Load("580 N up and 174 N sideways", (0.0, 174.0, 580.0), "plate", 1.2),
         Load("stumble of the whole robot, 960 N up and 290 N sideways", (0.0, 290.0, 960.0), "bar", 1.0),
         Load("stumble of the whole robot, 840 N up and 290 N backward", (-290.0, 0.0, 840.0), "bar", 1.0),
         Load("stumble with a front leg, 600 N backward and 400 N up", (-600.0, 0.0, 400.0), "bar", 0.0))


@lru_cache
def answer(case: Load, soft: float = 1.0) -> dict:
    if case.on == "plate":
        return frame.push(m.plate_top() + HIGH_LOAD, (0.0, 0.0, m.plate_top()), case.force, "plate", soft)
    return frame.push(m.hip_bar(m.BARS[0]), (m.BLOCK_X[0], 0.0, m.bar_top()), case.force, "bar", soft)


def gives(case: Load, soft: float = 1.0) -> tuple[float, float]:
    """How far (mm) the foot moves against what it pushes on, along the force; and N for each mm of that."""
    got, force = answer(case, soft), np.array(case.force)
    way = float((got["foot"] - got["against"]) @ force / np.linalg.norm(force))
    return way, float(np.linalg.norm(force)) / way


def bracket_needs(case: Load) -> tuple[float, float]:
    """The hardest pull on a slot nut (N), and the largest share of its friction that a bracket needs."""
    pulls, shares = zip(*answer(case)["brackets"].values())
    return max(pulls), max(shares)


def spine_pull(case: Load) -> float:
    """N, the hardest pull on one of the four slot nuts that hold the leg."""
    return max(-float(f[1]) for name, f in answer(case)["forces"].items() if name.startswith("spine"))


@dataclass(frozen=True)
class Row:
    what: str
    when: str
    value: float
    limit: float
    unit: str
    needed: float
    note: str = ""

    @property
    def factor(self) -> float:
        return self.limit / self.value if self.value else math.inf

    @property
    def ok(self) -> bool:
        return self.factor >= self.needed


def hardest(case: Load, joints: str) -> float:
    """N, the largest force in one of these joints."""
    return max(float(np.linalg.norm(f[:3])) for name, f in answer(case)["forces"].items() if name.startswith(joints))


@lru_cache
def strength() -> tuple[Row, ...]:
    rows, profile, wood = [], fr.PROFILES[40, 40]["i_weak"] * 1e4 / 20, preload("M8", TIGHTEN_WOOD)
    for case in (c for c in LOADS if c.factor):
        pull, share = bracket_needs(case)
        rows += [
            Row("Slot nut M8 at a bracket, pull", case.what, pull, SLOT_NUT_N, "N", case.factor, "item, light profile"),
            Row("Slot nut M6 at the leg, pull", case.what, spine_pull(case), SLOT_NUT_N, "N", case.factor,
                "taken like M8: the lips of the slot give first"),
            Row("Bracket, bent", case.what, pull * (m.HOLE - m.LEG_T) / RIB, rig.CAST_YIELD, "MPa", case.factor),
            Row("Post, bent", case.what, answer(case)["post"] / profile, PROFILE_YIELD, "MPa", case.factor),
            Row("Screw between rail and board", case.what, hardest(case, "rail screw"), wood, "N", case.factor,
                "against its preload at 5 N·m")]
        if case.on == "plate":          # a stumble may turn a bracket by a hair: frame.py follows that
            rows.append(Row("Bracket, friction", case.what, share, 1.0, "of what it holds", case.factor,
                            "M8 at 20 N·m"))
        else:
            rows.append(Row("Screw between bar and rail", case.what, hardest(case, "bar screw"), wood, "N", case.factor,
                            "against its preload at 5 N·m"))
    thick, share, wide = METRIC.board, m.cell_share(), 200.0
    inner, outer = 0.0 - m.CELL_AT[1], m.STRIP_Y
    for case in LOADS[:2]:
        up = case.force[2]
        rows += [
            Row("Load cell, what it can read", case.what, share * up, CELL_N, "N", 1.0),
            Row("Load cell, before it is spoiled", case.what, share * up, CELL_SAFE * CELL_N, "N", 1.5, "maker: 150 %"),
            Row("Foot plate, bent", case.what, 6 * up * inner * outer / (inner + outer) / (wide * thick ** 2), WOOD_MPA,
                "MPa", 2.0, f"a piece {wide:.0f} mm wide carries it"),
            Row("Strip, bent", case.what, 6 * (1 - share) * up * 2 * GUARD_HALF / 4 / (thick * m.NARROW ** 2), WOOD_MPA,
                "MPa", 2.0),
            Row("Strip, friction of a screw", case.what, (1 - share) * up / 2, WOOD_MU * wood, "N", case.factor,
                "wood on aluminium")]
    rows.append(Row("Stop, resting load", "leg, carriage and steel disc", sliding(True)[0] * G, stop_holds(), "N", 2.0,
                    "two M8 at 5 N·m"))
    return tuple(rows)


def stop_holds() -> float:
    """N at which the wooden stop starts to slide down the posts."""
    return 2 * WOOD_MU * preload("M8", TIGHTEN_WOOD)


def stop_slides(fall: float, weight: bool) -> float:
    """mm that the stop is pushed down when leg and carriage fall `fall` mm on it."""
    own = sliding(weight)[0] * G
    return own * fall / (stop_holds() - own)


# --- the foot hits the bar --------------------------------------------------------------------------------------------

@lru_cache
def hip_on_stand() -> tuple[float, tuple[float, float]]:
    """kg that move with the hip but do not swing with the leg; stiffness of the stand there, fore-aft and up, N/m."""
    swings = float(hit.leg()[0].sum())
    high, spring = m.hip_bar(m.BARS[1]), []
    for axis in (0, 2):
        force = [0.0, 0.0, 0.0]
        force[axis] = 100.0
        moves = frame.push(high, (0.0, 0.0, high), force, "bar")
        spring.append(100.0 / (moves["hip"][axis] / 1000))
    return carriage()[0] + leg_kg() - swings, (spring[0], spring[1])


@lru_cache
def hits(speeds: tuple[float, ...] = SPEEDS, **more) -> dict[str, dict[str, np.ndarray]]:
    """What a hit does at these speeds, for both readings of the X4's rotor."""
    mass, spring = hip_on_stand()
    more = {"sole": hit.SOLES["soft"]} | more
    return {name: hit.run([hit.Case(v, rotor, **more) for v in speeds], mass, spring) for name, rotor in ROTORS.items()}


# --- tipping ----------------------------------------------------------------------------------------------------------

CLAMPS = ((276.0, 230.0), (-270.0, -310.0))             # x and y: two corners across from each other, both on a batten
SIDES = {"toe side": (0, 1.0), "heel side": (0, -1.0), "guard side": (1, 1.0), "post side": (1, -1.0)}


def tipping(letter: str = "A") -> dict[str, tuple[float, float]]:
    """N at the top of the posts that tip the stand over each edge: by its own weight, and with both clamps."""
    kg, at = stand(letter)
    high = m.RAIL_TOP + m.POST + 2 * METRIC.board
    out = {}
    for side, (axis, sign) in SIDES.items():
        edge = (0.0, m.BOARD_Y)[axis] + sign * BOARD / 2
        own = kg * G * sign * (edge - at[axis])
        out[side] = own / high, (own + CLAMP_N * sum(sign * (edge - c[axis]) for c in CLAMPS)) / high
    return out


PULLS = {"where the cable enters the box, 300 mm over the table": 300.0, "tied to a foot, 20 mm over the table": 20.0}


def box_tips(high: float) -> float:
    """N of pull at a cable, `high` mm over the table, that tip the electronics box on its two feet. No clamp counts."""
    low, up = m.box_foot_y()
    center = m.BOX_Y - bought.BOX[1] / 2
    return BOX_KG * G * min(up - center, center - low, m.BOX_FEET[1] + m.NARROW / 2) / high


# --- sliding in setup C -----------------------------------------------------------------------------------------------

def rubbing(mu: float, weight: bool = False) -> tuple[float, float]:
    """Force under the foot over the weight that slides: while the leg sits down, and while it stands up.

    The foot pushes in front of the posts, and the weight hangs a little nearer to them. The difference tilts the
    carriage, and its brackets press on the posts with their distance as the lever."""
    ahead, guide, foot = sliding(weight)[1], m.HANGERS[1] - m.HANGERS[0], -m.POST_Y
    tilt = 2 * mu / guide               # F = 1 ± tilt (foot F - ahead)
    return (1 + tilt * ahead) / (1 + tilt * foot), (1 - tilt * ahead) / (1 - tilt * foot)


# --- measuring the play -----------------------------------------------------------------------------------------------

GAUGES = {"dial gauge": 0.02, "caliper": 0.1, "pointer on millimeter paper": 0.3}       # mm that one can tell apart


def levers(bar: float = m.BARS[1]) -> dict[str, tuple[str, float]]:
    """Where to read, and how far (mm) that is from the joint, while the leg waits behind the bar."""
    pitch, _ = hit.at_the_bar(hit.BACK, bar)
    knee = -1000 * float(hit.turned(np.array(pitch), hit.KNEE)[1])
    return {"hip pitch": (f"thigh, {reach.OVER_KNEE:.0f} mm above the pin of the knee", knee - reach.OVER_KNEE),
            "knee": (f"lower leg, {reach.FROM_ANKLE:.0f} mm from the pin of the ankle",
                     1000 * float(np.linalg.norm(hit.SHANK)) - reach.FROM_ANKLE)}


# --- where the cables go ----------------------------------------------------------------------------------------------

TABLE_Z = -2 * METRIC.board             # top of the table
TIE = (m.POST_X + m.H, m.POST_Y, 540.0)                 # cable tie around the post on the toe side
BOX_NEAR = (m.BOX_X - 250.0, m.BOX_Y - 100.0, 150.0)    # cable holes of the box, in the wall toward the leg
BOX_FAR = (m.BOX_X + 250.0, m.BOX_Y - 100.0, 150.0)
PERSON, OTHER = (420.0, 1300.0, 0.0), (-1350.0, 100.0, 0.0)     # the two stop buttons; the computer is at the first
ZONE = 1000.0                           # mm around the leg's reach where nobody may be while the power is on
PLUGS = (75.0, -100.0)                  # plugs of the leg, x and y: on its cable bracket
SPARE = 0.3                             # m of each cable that lie in the box or in a loop


def cables() -> list[tuple[str, float, tuple]]:
    """Name, the length that chapter 12 gives it (m), and its way: points in mm."""
    hip, back, front = m.hip_free(), m.BOARD_Y - BOARD / 2 - 20, m.BOARD_Y + BOARD / 2 + 60
    leads, earth = ((*PLUGS, hip), TIE, BOX_NEAR), (m.POST_X + m.H, m.POST_Y, m.EARTH_Z)
    return [
        ("Power lead of the leg", 1.5, leads),
        ("CAN lead of the leg", 1.85, leads),
        ("Thermistor on the knee drive", 2.0, ((120.0, 40.0, hip - 100), *leads)),
        ("Load cell", 2.0, ((*m.CELL_AT, 45.0), (m.POST_X, m.CELL_AT[1], 60.0), (320.0, -200.0, 10.0), BOX_NEAR)),
        ("USB to the computer", 2.0, (BOX_NEAR, (430.0, front, TABLE_Z), PERSON)),
        ("Stop button at the computer", 3.0, (BOX_NEAR, (400.0, front, TABLE_Z), PERSON)),
        ("Stop button on the heel side", 3.0, (BOX_NEAR, (400.0, back, TABLE_Z), (-320.0, back, TABLE_Z), OTHER)),
        ("Frame earth", 2.5, (BOX_FAR, (950.0, back, TABLE_Z), (100.0, back, TABLE_Z), earth)),
        ("Both supplies", 1.2, (BOX_FAR, (1150.0, -200.0, TABLE_Z))),
        ("Earth from post to carriage", 0.8, (earth, (m.BAR_X + m.H, m.BAR_Y, hip + m.EARTH_BAR)))]


def cable_length(points: tuple) -> float:
    """m, each piece straight, and SPARE on top."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:])) / 1000 + SPARE


# --- output -----------------------------------------------------------------------------------------------------------

def rounded(value: float) -> str:
    return f"{value:,.0f}" if value >= 100 else f"{value:.3g}"


def height_table() -> str:
    """How far over the board the lower ends of the carriage's bars stand, for every load cell and board."""
    low, high = (replace(METRIC, cell=c) for c in rb.CELLS)
    kinds: list[tuple[str, Stock]] = [("60 mm", low), ("**76 mm, as drawn**", METRIC), ("88 mm", high),
                                      ("76 mm, with 3/4 in plywood", INCH)]
    rows = []
    for name, s in kinds:
        top = m.plate_top(s)
        hips = (m.hip_free(s), m.hip_loaded(s), top + HIGH_LOAD, m.hip_sit(s) - m.CATCH, m.hip_bar(45.0, s),
                m.hip_bar(30.0, s))
        rows.append((name, f"{top:.0f}", *(f"{hip + m.BAR_Z[0]:.0f}" for hip in hips)))
    return table(("Height of your load cell", "Top of the foot plate", "A, free", "B, all joints at zero",
                  "B, more than 150 N", "C, top of the stop", "D, bar as 45 mm", "D, bar as 30 mm"), rows)


def press_table() -> str:
    limit, stall = JOINTS["flexion"]["torque_limit"], X4["stall_torque"]
    rows = [(f"{high:.0f}", f"{knee_lever(high):.0f}", *(f"{presses(t, high):.0f}" for t in (FIRST_NM, limit, stall)))
            for high in (m.SIT, 280.0, -leg.FLOOR_Z, 350.0, HIGH_LOAD, math.floor(stretched()))]
    return table(("Hip over the plate (mm)", "Knee beside the line from hip to foot (mm)",
                  f"N at {FIRST_NM:g} N·m, first tests", f"N at {limit:g} N·m, the limit in robot.yaml",
                  f"N at {stall:g} N·m, all that an X4 can do"), rows)


def frame_table() -> str:
    rows = []
    for case in LOADS:
        way, stiff = gives(case)
        soft, hard = (gives(case, f)[1] for f in (1 / 3, 3.0))
        pull, share = bracket_needs(case)
        rows.append((case.what, f"{np.linalg.norm(answer(case)['hip'][:3]):.1f}", f"{way:.1f}",
                     f"{stiff:.0f} ({soft:.0f} to {hard:.0f})", f"{pull:,.0f} N", f"{100 * share:.0f} %",
                     f"{spine_pull(case):,.0f} N"))
    return table(("Force on the foot", "Hip moves (mm)", "Foot gives way (mm)", "N for each mm (brackets 3 × softer or "
                  "stiffer)", "Pull at a bracket's nut", "Friction used at a bracket", "Pull at one of the leg's four "
                  "nuts"), rows)


def strength_table() -> str:
    """For each part the load that leaves the least."""
    rows = []
    for what in dict.fromkeys(r.what for r in strength()):
        r = min((r for r in strength() if r.what == what), key=lambda r: r.factor / r.needed)
        rows.append((r.what, r.when, f"{rounded(r.value)} {r.unit}", f"{rounded(r.limit)} {r.unit}",
                     f"{min(r.factor, 99):.1f}", f"{r.needed:g}", r.note))
    return table(("Part", "Hardest load", "Value", "Limit", "Factor", "Wanted", "Note"), rows)


def hit_table() -> str:
    light, heavy = hits().values()
    rows = [(f"{v:g}", *(f"{light[k][n]:.0f} to {heavy[k][n]:.0f}" for k in ("knee", "pitch", "back", "up", "hip")))
            for n, v in enumerate(SPEEDS)]
    return table(("Foot (m/s)", "Knee's gear (N·m)", "Hip pitch's gear (N·m)", "Bar on the foot, backward (N)",
                  "upward (N)", "Hip on the stand, fore-aft (N)"), rows)


def knee_table() -> str:
    """The hit on the stand beside the stumble of the whole robot."""
    light, heavy = hits().values()
    soles = {"soft": "with a sole as soft as the leg's", "hard": "with a hard sole of about 88 Shore A"}
    return table(("Knee's gear", "N·m"), [
        ("What the maker allows for a moment", f"{X4['peak_torque']:g}"),
        *((f"This leg on the stand, the foot hits with {v:g} m/s", f"{light['knee'][n]:.0f} to {heavy['knee'][n]:.0f}")
          for n, v in enumerate(SPEEDS) if v >= 0.5),
        *((f"The whole robot stumbles, {soles[name]}", f"{mean} on average, {most} at the most")
          for name, (mean, most) in ROBOT_KNEE.items())])


def lifts(mu: float, weight: bool = False) -> float:
    """N·m that the knee needs to lift leg and carriage out of the sit, where its lever is longest."""
    return sliding(weight)[0] * G * rubbing(mu, weight)[1] * knee_lever(m.SIT) / 1000


def rub_table() -> str:
    rows = []
    for name, weight in (("leg and carriage", False), ("with the rig's steel disc", True)):
        for how, mu in SLIDE_MU.items():
            kg = sliding(weight)[0]
            down, up = (kg * G * f for f in rubbing(mu, weight))
            rows.append((f"{name}, {kg:.1f} kg", f"{how} (friction {mu:g})", f"{kg * G:.0f}", f"{down:.0f}",
                         f"{up:.0f}", f"{lifts(mu, weight):.1f}"))
    return table(("What slides", "Slots of the posts", "Weight (N)", "Foot, while it sits down (N)",
                  "Foot, while it stands up (N)", "Knee, out of the sit (N·m)"), rows)


def fall_table() -> str:
    falls = {"let go 30 mm over the stop": 30.0, "60 mm": 60.0,
             "from standing stretched, with the foot plate gone": math.floor(stretched()) - m.SIT + m.CATCH}
    return table(("Fall", "Leg and carriage", "with the rig's steel disc"), [
        (name, *(f"{sliding(w)[0] * G * fall / 1000:.1f} J, the stop slides {stop_slides(fall, w):.0f} mm"
                 for w in (False, True))) for name, fall in falls.items()])


def play_table() -> str:
    arms = levers()
    return table(("Joint", "Read at the", "Lever", "1 mm there is",
                  *(f"{name} ({mm:g} mm)" for name, mm in GAUGES.items())),
                 [(joint, where, f"{arm:.0f} mm", f"{math.degrees(1 / arm):.2f}°",
                   *(f"{math.degrees(mm / arm):.3f}°" for mm in GAUGES.values()))
                  for joint, (where, arm) in arms.items()])


def zone_table() -> str:
    """Where the tape goes on the floor: ZONE away from everything that the leg can reach."""
    x0, x1, y0, y1 = reach.outline()
    half = BOARD / 2
    over = {"toe side": x1 - half, "heel side": -x0 - half, "guard side": y1 - m.BOARD_Y - half,
            "post side": m.BOARD_Y - half - y0}
    return table(("Side of the board", "Tape, from the board's edge"),
                 [(side, f"{10 * math.ceil((ZONE + more) / 10)} mm") for side, more in over.items()])


def cable_table() -> str:
    return table(("Cable", "Way (m)", "Length (m)"), [(n, f"{cable_length(p):.1f}", f"{h:g}") for n, h, p in cables()])


def report() -> str:
    """All tables in Markdown, for cad/stand/README.md."""
    kg, _ = stand()
    mass, spring = hip_on_stand()
    over = tipping()
    tips = table(("Over the", "without clamps", "with both clamps"),
                 [(side, f"{a:.0f} N", f"{b:.0f} N") for side, (a, b) in over.items()])
    high, least = (m.RAIL_TOP + m.POST - TABLE_Z) / 1000, [min(pair) for pair in zip(*over.values())]
    parts = [
        ("How hard the leg can press", "The foot is right under the hip.", press_table()),
        ("The frame under load", "The forces act on the leg. The stumbles are those of the whole robot, simulated: a "
         "leg that hangs alone pushes much less, see below. They last some milliseconds and are taken as if they "
         f"lasted. A slot nut may be pulled with {SLOT_NUT_N:,.0f} N. The last line is a front leg's and shows where "
         "the stand ends.", frame_table()),
        ("Strength of the other parts", "For each part the load that leaves the least.", strength_table()),
        ("The foot hits the bar", f"Simulated, with a sole that gives way by 1 mm for {hit.SOLES['soft'] / 1000:.0f} "
         "N like the leg's own, the first number for a light rotor in the X4 and the second for a heavy one. "
         f"{mass:.1f} kg hang at the hip beside the swinging leg, and the stand gives way there by 1 mm for "
         f"{spring[0] / 1000:.0f} N fore-aft and {spring[1] / 1000:.0f} N upward.",
         hit_table()),
        ("Tipping", f"The stand weighs {kg:.0f} kg with the leg. So hard must somebody push at the top of the posts, "
         f"{high:.2f} m over the table. Each clamp counts as {CLAMP_N:,.0f} N (assumed). What the foot presses with, "
         "250 N or 580 N, stays inside the frame and cannot tip it. A drive that swings the leg through the air turns "
         f"the stand with {X4['stall_torque']:g} N·m at most. Without clamps {least[0] * high:.0f} N·m tip it, with "
         f"both clamps {least[1] * high:.0f} N·m.", tips),
        ("The electronics box", f"It stands on two feet {BOARD:.0f} mm long and weighs about {BOX_KG:.0f} kg with what "
         "is in it (estimated). So hard must a cable pull to tip it, without the clamp.",
         table(("The cable pulls", "Force"), [(where, f"{box_tips(z):.0f} N") for where, z in PULLS.items()])),
        ("The sliding carriage", "What the foot carries in setup C, and what the knee has to give at the lowest point. "
         f"Its limit is {JOINTS['flexion']['torque_limit']:g} N·m. The friction is assumed.", rub_table()),
        ("The stop", f"It starts to slide at {stop_holds():,.0f} N (friction {WOOD_MU:g}, assumed). Nothing feels more "
         "than that.", fall_table()),
        ("Play of a joint", "The smallest angle that somebody can tell apart with each tool.", play_table()),
        ("Cables", f"Each way in straight pieces, and {SPARE:g} m on top.", cable_table())]
    return "\n\n".join(f"### {title}\n\n{textwrap.fill(text, 120)}\n\n{rows}" for title, text, rows in parts)


def constants() -> dict:
    """What a test program must know about the stand. Written to cad/stand/constants.json by the build. SI units."""
    def meters(*mm: float) -> list[float]:
        return [round(v / 1000, 4) for v in mm]

    over_bar = {f"{bar:.0f}": round((m.WALK_HIP - bar) / 1000, 4) for bar in m.BARS}
    return {
        "note": "Calculated from the CAD model by cad/stand/calc.py, not measured. Units: m, degrees. x goes to the "
                "toe side and y to the guard side, both from the hip. Heights count from the top of the base board and "
                "are true for 18 mm plywood and a load cell 76 mm high: ask the person who built the stand.",
        "hip_height": {"A": meters(m.hip_free())[0], "B": meters(m.hip_loaded())[0],
                       "C": meters(m.hip_sit() - m.CATCH, m.hip_loaded()),
                       "D": {f"{bar:.0f}": meters(m.hip_bar(bar))[0] for bar in m.BARS}},
        "foot_plate": {"top": meters(m.plate_top())[0], "x": meters(*m.PLATE_X), "y": meters(*m.PLATE_Y),
                       # The strip carries the rest: share of a force at y that the load cell feels
                       "cell_share": {f"{y / 1000:g}": round(m.cell_share(y), 3) for y in (-50.0, 0.0, 50.0)}},
        "bar": {"near_side_x": meters(m.BLOCK_X[0])[0], "top": meters(m.bar_top())[0], "y": meters(*m.BLOCK_Y),
                "walk_hip": meters(m.WALK_HIP)[0], "hip_over_bar": over_bar, "roll_deg": reach.ROLL_D},
        # Without power the leg comes to rest on the rubber stop of its knee, higher than the stop of the stand
        "sit": {"hip_over_plate": round(rests() / 1000, 2), "stop_over_plate": meters(m.SIT - m.CATCH)[0],
                "pitch_back_deg": reach.stored()["free_pitch"]},
        "gauge": {"over_knee": meters(reach.OVER_KNEE)[0], "from_ankle": meters(reach.FROM_ANKLE)[0]},
        "zone": ZONE / 1000,
    }


def problems() -> list[str]:
    out = [f"{r.what}, {r.when}: factor {r.factor:.2f}, wanted {r.needed:g}" for r in strength() if not r.ok]
    out += [f"{c.what}: a bracket slips for good" for c in LOADS if bracket_needs(c)[1] > 1.02]
    out += [f"{name}: the way is {cable_length(way):.2f} m, the cable has {has:g} m" for name, has, way in cables()
            if cable_length(way) > has]
    out += [f"the stand tips over the {side} at {force:.0f} N" for side, (_, force) in tipping().items() if force < 400]
    if (need := lifts(SLIDE_MU["waxed"], True)) > 0.9 * JOINTS["flexion"]["torque_limit"]:
        out.append(f"with the disc the knee needs {need:.1f} N·m to stand up: too much")
    return out


if __name__ == "__main__":
    print(height_table() + "\n\n" + report() + "\n")
    print("\n".join(problems()) or "stand: strong enough, does not tip, all cables reach")
