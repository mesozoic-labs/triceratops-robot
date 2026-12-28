# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Is the leg strong enough? Hand calculations that read their sizes from the model.

    python -m cad.leg.strength          prints the tables that README.md shows

Each row of the table is one place in one part. It is worked out for seven load cases and many poses, and the worst pose
counts. Safety factor = what the material or the bearing can take, divided by what it gets. Everything is calculated,
nothing is measured. The frames of the leg are too crooked for hand calculations: their first rows come from finite
elements (`stress.py`). The rows "by hand" beside them are a rough second opinion without holes and corners, so their
stress has to be lower.

Load cases, for a robot of 18.5 kg:
  peak       the floor pushes on the foot in any direction that friction allows, as hard as the drives can hold with
             30 N·m each, in every pose, but never with more than three times the robot's weight: a hard landing
  stumble    the hardest hits of a simulated robot that is pushed and trips over bars of 30 and 45 mm while it walks:
             110 N·m at the knee, 60 at the hip pitch, 30 at the roll joint, 1,003 N on the foot. Nothing may bend
  foot       250 N up, 100 N fore or aft and 75 N sideways on the sole, all joints at zero
  stop       a joint runs into its rubber stop with 29 N·m, driven by the drive's own inertia or by the floor
  hard stop  metal meets metal: 150 N·m at the knee, 48 at the hip pitch, 73 at the roll joint. Nothing may break
  fall       the robot tips over and lands on the bumper round the knee drive, which gives way at 1,200 N. Nothing may
             bend
  reversed   back and forth for millions of steps: 15 N·m at the knee, 12 at the hip pitch, 10 at the roll joint, twice
             what the simulated robot needs when it walks. The floor pushes with up to 1.5 times the robot's weight
"""

from __future__ import annotations

import itertools
import json
import math
import textwrap
from collections.abc import Callable
from dataclasses import dataclass, replace
from functools import cached_property, lru_cache
from pathlib import Path

import numpy as np

from cad.common.clearance import mesh
from cad.common.part import Part

from . import layout as L
from . import model as M
from .steps import F4, JOINTS

STRONG = 36.0                               # N·m, highest `torque_limit` in robot.yaml that this leg is made for: the
                                            # peak of an X4. Nothing bends then, with a factor of 1.6
MASS = 18.5                                 # kg, what the robot is planned to weigh with everything on board
WEIGHT = MASS * 9.81
JOINTS_NM = {"peak": (30.0, 30.0, 30.0), "stumble": (30.0, 60.0, 110.0), "reversed": (10.0, 12.0, 15.0)}
FLOOR = {"peak": 3 * WEIGHT, "stumble": 1003.0, "reversed": 1.5 * WEIGHT}       # N, hardest push on one foot
# How far the push of the floor leans: fore or aft, and sideways. The sole's friction is assumed as 1.0 (the simulation
# uses 0.85). In the simulated stumbles it leant less.
LEAN = {"peak": (1.0, 1.0), "stumble": (0.345, 0.302), "reversed": (1.0, 1.0)}
# In the simulated falls and stumbles metal meets metal at the bent knee only. The rubber of the pitch stops is as
# strong as their 48 N·m: the metal behind it gets no more.
# The ankle passes a moment on only at its stops: then the floor pushes under one end of the sole. In all simulated
# stumbles, hits, falls and power cuts this moment was at most 5.8 N·m, on a walk 1.1. The foot stands twice as much,
# with the factor of the case in it.
ANKLE_NM = {"peak": 6.0, "stumble": 12.0, "foot": 6.0, "stop": 6.0, "hard stop": 12.0, "reversed": 2.2}
STOPS_NM = {"stop": {"roll": 29.0, "pitch": 29.0, "flexion": 29.0},
            "hard stop": {"roll": 73.0, "pitch": 48.0, "flexion": 150.0}}
SPIN_NM = 73.0                              # N·m, the most that a drive itself brings into a stop when its rotor halts
FOOT_N = (100.0, 75.0, 250.0)               # fore-aft, sideways, up
# The robot falls on its side: it lands on the bumper round the knee drive. That one gives way at this push, N, and in
# the simulated falls it never gave more (see KNEE_BUMPER below). The roll stop holds what the hip can hold; the rest
# speeds the leg up.
FALL_N, FALL_LEAN = 1200.0, 0.35
# A heavier robot makes these cases harder, with this power of its weight. In a hard stop the rubber is used up and the
# metal takes the whole rest (calculated). Against a stop the drive pushes as hard as before. In a fall the bumper gives
# way at the same push: simulated with robots up to HEAVIEST, which is what the chosen electric parts lead to.
HEAVIEST = 20.4                             # kg
GROWS = {"peak": 1.0, "stumble": 1.0, "foot": 1.0, "hard stop": 1.5, "reversed": 1.0}
NEED = {"peak": 2.0, "stumble": 1.0, "foot": 2.0, "stop": 2.0, "hard stop": 1.0, "fall": 1.0, "reversed": 1.0}
CASES = tuple(NEED)
IN_LEG = tuple(c for c in CASES if c != "fall")         # a fall on the bumper does nothing to crank, knee and foot

# MPa. Aluminium and class 8.8: from the specification. Hardened dowels and shafts have 550 HV or more, about twice what
# stands here. What steel, dowels, screws and nylon endure is estimated.
YIELD = {M.ALU: 276.0, M.HARD_ALU: 503.0, "dowel": 1000.0, "10.9 screw": 900.0, "12.9 screw": 1080.0, M.NYLON: 40.0}
ENDURES = {M.ALU: 96.5, M.HARD_ALU: 159.0, "dowel": 330.0, "10.9 screw": 200.0, M.NYLON: 10.0}
E_ALU = 71e3
SHEAR = 0.577                               # shear strength as a part of tensile strength
RADIAL = {"X4": 1300.0, "X6": 2000.0}       # N, the maker's ratings of the drives' output bearings, across the axis
PIN_6061 = 386.0                            # MPa, what a hole in 6061-T6 bears beside a pin before it yields (handbook)
MU, NUT_FACTOR = 0.15, 0.2                  # friction of dry aluminium, preload = torque / (0.2 x diameter)
CORE_SHARE = 0.6                            # part of the rod's force that the stiffer half of the crank takes, assumed
DRIVE_BEARING = 5.0                         # mm behind a drive's mounting face, estimated
# The crank lies on two bearings: this part of the rod's force goes to the one in the inner plate, the rest to the knee
# drive's own. By levers, as if the drive's hub could tilt.
CRANK_SHARE = (L.KNEE_FACE + DRIVE_BEARING) / (L.KNEE_FACE + DRIVE_BEARING + M.CRANK_BUSH_Y)
# Where a stub axle pushes on its bushing, and where the drive opposite holds the same axis, in the leg frame
ARM_Y, PITCH_Y = M.ARM_BUSH_Y, L.PITCH_FACE - DRIVE_BEARING
FRONT_X, ROLL_X = M.FRONT_BUSH_X, L.ROLL_FACE - DRIVE_BEARING
EAR_Y = M.EAR_IN + M.ANKLE_BUSH[2] / 2      # middles of the two ankle bushings
# The link's tongue meets the wall of its slot in the foot from here to here, mm below the ankle along the tongue
SLOT = M.SLOT_TOP, M.TONGUE
# and it presses the harder the deeper, like a door on its stop: this is the middle of the push
TONGUE_ARM = 2 / 3 * (SLOT[1] ** 3 - SLOT[0] ** 3) / (SLOT[1] ** 2 - SLOT[0] ** 2)


# --- load cases -------------------------------------------------------------------------------------------------------

def cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The same as np.cross, which takes ten times as long for single vectors."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def moment_y(r: np.ndarray, f: np.ndarray) -> float:
    return float(r[2] * f[0] - r[0] * f[2])


@dataclass(frozen=True)
class State:
    """One load case in one pose. Forces in N, lengths in mm, torques in N·mm, in the leg frame with the roll joint at
    zero."""

    pitch: float
    flexion: float
    force: tuple[float, float, float]       # of the floor on the foot
    roll_t: float                           # torque that each joint has to hold
    pitch_t: float
    knee_t: float
    stop: str = ""                          # the joint whose stop takes its torque
    by_drive: bool = True                   # at a stop: does the drive push into it, or the floor?
    ankle_nm: float = 0.0                   # how much moment the floor can bring about the ankle, N·m
    lands_at: tuple[float, float, float] | None = None      # the floor pushes here, at the bumper, not at the foot

    @cached_property
    def foot(self) -> np.ndarray:
        """Where the floor pushes: under the middle of the sole. A push that comes more from the side than from below is
        a step or a stone. It meets the round end of the sole."""
        if self.lands_at:
            return np.array(self.lands_at)
        x, _, z, _ = L.place("shank", (0, self.pitch, self.flexion, 0)) @ np.array([L.ANKLE[0], 0, L.ANKLE[1], 1])
        fx, _, fz = self.force
        if abs(fx) <= fz + 1e-9 or not fx:
            return np.array([x, 0.0, z - L.SOLE_DROP - L.SOLE_R])
        size = math.hypot(fx, fz)
        return np.array([x - math.copysign(L.SOLE_STRAIGHT / 2, fx) - L.SOLE_R * fx / size, 0.0,
                         z - L.SOLE_DROP - L.SOLE_R * fz / size])

    @cached_property
    def knee(self) -> np.ndarray:
        return (L.place("thigh", (0, self.pitch, 0, 0)) @ np.array([L.KNEE[0], 0, L.KNEE[1], 1]))[:3]

    @cached_property
    def f(self) -> np.ndarray:
        return np.array(self.force)

    @property
    def rod(self) -> float:
        """Force in the rod. Where the floor pushes the knee into its stop, the rod has nothing to do."""
        if self.stop == "flexion" and not self.by_drive:
            return 0.0
        return abs(self.knee_t) / (L.CRANK_R * math.cos(math.radians(self.flexion)))

    @cached_property
    def crank_arm(self) -> np.ndarray:
        """From the knee to the rod's pin. The drive crank stands parallel to it."""
        x, z = L.polar(L.CRANK_R, L.CRANK_A)
        return (L.place("shank", (0, self.pitch, self.flexion, 0)) @ np.array([x, 0, z, 0]))[:3]

    @cached_property
    def rod_on_link(self) -> np.ndarray:
        """The rod's force on the lower link. It holds what the floor does, or pushes the link into its stop."""
        along = self.knee / np.linalg.norm(self.knee)
        wanted = self.knee_t if self.stop == "flexion" else -self.knee_t
        return math.copysign(self.rod, wanted * moment_y(self.crank_arm, along)) * along

    @cached_property
    def stop_on_link(self) -> np.ndarray:
        """A knee stop's force on the lower link, square to the link's edge."""
        if self.stop != "flexion":
            return np.zeros(3)
        (x0, z0), (x1, z1) = L.polar(1.0, L.SHANK_A), L.polar(1.0, L.SHANK_A + 90.0)
        turn = L.place("shank", (0, self.pitch, self.flexion, 0))[:3, :3]
        arm, out = turn @ np.array([x0, 0, z0]), turn @ np.array([x1, 0, z1])
        lever = M.stop_lever("bent" if self.flexion > 0 else "straight")
        size = abs(self.knee_t) / lever
        return math.copysign(size, -self.knee_t * moment_y(arm, out)) * out

    @cached_property
    def stop_on_thigh(self) -> np.ndarray:
        """A pitch stop's force on the upper link: forward from the rear wall, or down from the top plate."""
        if self.stop != "pitch":
            return np.zeros(3)
        which, way = ("back", (1.0, 0.0, 0.0)) if self.pitch > 0 else ("front", (0.0, 0.0, -1.0))
        return np.array(way) * abs(self.pitch_t) / M.stop_lever(which)

    @cached_property
    def stop_on_yoke(self) -> np.ndarray:
        """A roll stop's force on the nose of the rear wall."""
        if self.stop != "roll":
            return np.zeros(3)
        y, z = L.polar(1.0, M.NOSE_A + 90.0)
        return -self.roll_t / M.ROLL_LEVER * np.array([0.0, y, z])

    def moment(self, at: np.ndarray) -> np.ndarray:
        return cross(self.foot - at, self.f)

    def through_drive(self, joint: str) -> float:
        """The torque that really passes a drive. Where the floor pushes a joint into its stop, that one passes none."""
        torque = {"roll": self.roll_t, "pitch": self.pitch_t, "flexion": self.knee_t}[joint]
        return 0.0 if self.stop == joint and not self.by_drive else abs(torque)


def held(pitch: float, flexion: float, force, **more) -> State:
    """The torques that hold a force of the floor."""
    s = State(pitch, flexion, tuple(force), 0.0, 0.0, 0.0)
    hip, knee = s.moment(np.array([0.0, L.ROLL_Y, 0.0])), s.moment(s.knee)
    return State(pitch, flexion, tuple(force), hip[0], s.moment(np.zeros(3))[1], knee[1], **more)


def _pushes(case: str) -> list[State]:
    """In every pose and direction the hardest push of the floor that the drives still hold."""
    limits, (fore, side), ankle, out = [1000.0 * t for t in JOINTS_NM[case]], LEAN[case], ANKLE_NM[case], []
    swing, bend = ([touch for touch, _ in L.limits(kind)] for kind in ("pitch", "flexion"))
    for p, f in itertools.product((*swing, 0.0), (*bend, -25.0, 0.0, 20.0)):
        for lean, step in itertools.product((0.0, 0.5, 1.0), range(12)):
            if lean == 0.0 and step:
                continue
            c, s = L.polar(lean, 30.0 * step)
            way = np.array([fore * c, side * s, 1.0])
            way /= np.linalg.norm(way)
            one = held(p, f, way)
            each = zip(limits, (one.roll_t, one.pitch_t, one.knee_t))
            k = min(FLOOR[case], *(most / max(abs(t), 1e-9) for most, t in each))
            out.append(State(p, f, tuple(k * way), k * one.roll_t, k * one.pitch_t, k * one.knee_t, ankle_nm=ankle))
        for knee in (limits[2], -limits[2]):        # a drive against its own inertia: this loads the rod in every pose
            out.append(State(p, f, (0.0, 0.0, 0.0), 0.0, 0.0, knee))
    return out


def _landings() -> list[State]:
    """On the lower half of the bumper, square to the leg plane or a little slanted. Counted as if everything stood
    still."""
    out, most = [], 1000.0 * STOPS_NM["hard stop"]["roll"]
    y = L.KNEE_FACE + M.X4.back + M.BUMPER_OVER - 8.0
    for around in (-150.0, -110.0, -70.0):
        dx, dz = L.polar(15.0, around)
        at = L.AXIS_K[0] + dx, y, L.AXIS_K[1] + dz
        for lean, step in ((0.0, 0), *((FALL_LEAN, k) for k in range(8))):
            c, s = L.polar(lean, 45.0 * step)
            way = np.array([c, -1.0, s]) / math.hypot(1.0, lean)
            one = State(0.0, 0.0, tuple(FALL_N * way), 0.0, 0.0, 0.0, lands_at=at)
            roll = one.moment(np.array([0.0, L.ROLL_Y, 0.0]))[0]
            out.append(replace(one, roll_t=max(-most, min(most, roll)), pitch_t=one.moment(np.zeros(3))[1],
                               stop="roll", by_drive=False))
    return out


@lru_cache
def states(case: str, hip: bool = False) -> tuple[State, ...]:
    """hip: only those that load yoke and hip module. A push that drives the knee into its hard stop is not one of them:
    the hip pitch cannot hold it, so it sets the leg in motion. By the leg's own inertia 500 to 870 N and 60 N·m are
    left for the hip, less than in a stumble (calculated)."""
    if hip and case == "hard stop":
        return tuple(s for s in states(case) if s.stop != "flexion")
    if case == "foot":
        return tuple(held(0.0, 0.0, (x * FOOT_N[0], y * FOOT_N[1], FOOT_N[2]), ankle_nm=ANKLE_NM[case])
                     for x, y in itertools.product((1, -1), repeat=2))
    if case == "fall":
        return tuple(_landings())
    if case not in STOPS_NM:
        return tuple(_pushes(case))
    out, nothing = [], (0.0, 0.0, 0.0)
    for kind, newton_meters in STOPS_NM[case].items():
        for n, (_, end) in enumerate(L.limits(kind)):
            pitch, flexion = (end if kind == "pitch" else 0.0), (end if kind == "flexion" else 0.0)
            push = 1000.0 * (newton_meters if n else -newton_meters)                # toward the end of the range
            spin = math.copysign(min(newton_meters, SPIN_NM) * 1000.0, push)
            torques = (spin if kind == k else 0.0 for k in ("roll", "pitch", "flexion"))
            out.append(State(pitch, flexion, nothing, *torques, stop=kind))
            s = State(pitch, flexion, nothing, 0.0, 0.0, 0.0)
            if kind == "roll":              # the floor pushes sideways on the foot, square to the leg
                way = np.array([0.0, 1.0, 0.0])
            else:
                arm = s.foot - (s.knee if kind == "flexion" else np.zeros(3))
                way = np.array([arm[2], 0.0, -arm[0]]) / np.linalg.norm(arm)
            for way in (way, -way):         # noqa: B020 (it turns the joint toward this end of its range, or the other)
                one = held(pitch, flexion, way)
                size = push / {"roll": one.roll_t, "pitch": one.pitch_t, "flexion": one.knee_t}[kind]
                if size > 0:
                    break
            one = held(pitch, flexion, size * way, stop=kind, by_drive=False, ankle_nm=ANKLE_NM[case])
            if kind == "flexion":           # what this push asks of the hip beyond a stumble, the leg's inertia holds
                most = 1000.0 * JOINTS_NM["stumble"][1]
                one = replace(one, pitch_t=max(-most, min(most, one.pitch_t)))
            out.append(one)
    return tuple(out)


# --- sections of real parts -------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Section:
    """A cut through a part, across its x axis. y and z are the part's own directions."""

    area: float
    y: float                                # center
    z: float
    i_y: float                              # stiffness against bending that moves y: integral of y squared
    i_z: float
    far_y: float                            # farthest point from the center
    far_z: float


@lru_cache
def _mesh(part: Part):
    return mesh(part.solid.val(), 0.02, 0.2)


@lru_cache
def section(part: Part, x: float, along: str = "x") -> Section:
    across = [[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, -x]] if along == "x" else (
        [[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, -x]])
    loops = [np.asarray(p) for p in _mesh(part).transform(np.array(across, float)).slice(0.0).to_polygons()]
    area, first, second = 0.0, np.zeros(2), np.zeros(2)
    for p in loops:
        q = np.roll(p, -1, axis=0)
        cross = p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]
        area += cross.sum() / 2
        first += ((p + q) * cross[:, None]).sum(0) / 6
        second += ((p * p + p * q + q * q) * cross[:, None]).sum(0) / 12
    if area <= 0:
        raise ValueError(f"{part.number}: nothing to cut at {x}")
    center = first / area
    points = np.concatenate(loops)
    far = np.abs(points - center).max(0)
    inertia = second - area * center ** 2
    return Section(area, *center, *inertia, *far)


# --- the table --------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Place:
    """One place that may give way. `load` works out what it gets in a state, in MPa or in N."""

    part: str
    what: str
    load: Callable[[State], float]
    limit: float
    endures: float = 0.0                    # limit for the reversed case, 0 if that case says nothing new here
    unit: str = "MPa"
    need: dict | None = None                # other factors than NEED
    cases: tuple[str, ...] = IN_LEG
    hip: bool = False                       # a place in the yoke or the hip module


@dataclass(frozen=True)
class Row:
    place: Place
    worst: str                              # the case with the least margin
    value: float
    factors: dict[str, float]

    @property
    def needs(self) -> dict[str, float]:
        return self.place.need or NEED

    @property
    def margin(self) -> float:
        """Smallest factor compared with what is needed. Below 1 is a failure."""
        return min(f / self.needs[c] for c, f in self.factors.items() if self.needs[c])


def of(material: str | Part) -> dict:
    material = getattr(material, "material", material)
    return {"limit": YIELD[material], "endures": ENDURES.get(material, 0.0)}


def shear_of(material: str) -> dict:
    return {"limit": SHEAR * YIELD[material], "endures": SHEAR * ENDURES.get(material, 0.0)}


def circle(d: float) -> float:
    return math.pi * d * d / 4


def tube_bend(outside: float, bore: float = 0.0) -> float:
    """Stress in MPa that a bending moment of 1 N·mm makes in a round bar or a tube."""
    return 32 * outside / (math.pi * (outside ** 4 - bore ** 4))


STATIC = tuple(c for c in IN_LEG if c != "reversed")
HIP_STATIC = (*STATIC, "fall")              # what yoke and hip module get
LINK, THIGH = "TR-L-501, 502 lower link", "TR-L-301, 302 upper link"

# --- plain bushings ---------------------------------------------------------------------------------------------------
# How far beside its middle a bushing in a thin plate is loaded, mm. The force leaves the bushing's ring through the
# floor of the pockets, at one face of the plate, and the pin does not let the ring tilt: found with finite elements and
# a model of pin and bushing (1.6 to 2.45 mm over all load cases).
BUSH_OFF = 2.5


def bush_end(force: float, d: float, plate: float = L.PLATE) -> float:
    """Pressure in MPa at the more loaded end of a bushing that is loaded BUSH_OFF beside its middle. The plate behind
    it carries, and its own wall 1 mm more on each side."""
    long = plate + 2.0
    e = BUSH_OFF / long
    return force / (d * long) * (1 + 6 * e if e < 1 / 6 else 2 / (3 * (0.5 - e)))


# rad, how far the rod's two pins stand askew to each other when the leg twists: estimated from the movements that
# stress.py finds, and from the play of the bushings
ROD_TILT = 0.005


def rod_places() -> list[Place]:
    w, thick = M.ROD_BAR
    inside, outside, long = M.ROD_BUSH
    stiff = E_ALU * w * thick ** 3 / 12     # sideways, where the rod is thinnest
    skew = 4 * stiff / L.ROD_L * ROD_TILT   # N·mm, what the skew pins do to each end of it
    deep = {"crank": M.PIN_L / 2 - L.ROD_HALF, "link": M.LINK_PIN_L / 2 - L.ROD_HALF}
    held = {"crank": deep["crank"], "link": deep["link"] - M.PIN_MOUTH}         # without the chamfer of the hole
    def bend(s: State, end: str) -> float:
        return s.rod / 2 * (L.ROD_HALF + deep[end] / 2 - long / 4) * tube_bend(M.PIN_D)
    def bar(s: State) -> float:             # push or pull, and the bend from the tilt of its two pins
        return s.rod / (w * thick) + skew / (w * thick ** 2 / 6)
    def eye(s: State) -> float:             # pull across the thinnest place beside the bushing
        return s.rod / (2 * (M.ROD_EYE - outside / 2) * M.ROD_EYE_W)
    return [
        Place("TR-L-403 rod", "buckling between the pins", lambda s: s.rod, math.pi ** 2 * stiff / L.ROD_L ** 2,
              unit="N", cases=STATIC),
        Place("TR-L-403 rod", "push or pull, and bending when the leg twists", bar, **of(M.rod())),
        Place("TR-L-403 rod", "pull beside a bushing", eye, **of(M.rod())),
        Place("Rod bushings", "pressure at one end, because the pins stand a little askew",
              lambda s: s.rod / (inside * long) + 6 * skew / (inside * long ** 2), M.BUSH_MPA, cases=STATIC),
        Place("Crank rod pin", "bending", lambda s: bend(s, "crank"), **of("dowel")),
        Place("Link rod pin", "bending", lambda s: bend(s, "link"), **of("dowel")),
        Place("TR-L-401 crank", "pressure beside the rod pin", lambda s: CORE_SHARE * s.rod / (M.PIN_D * held["crank"]),
              **of(M.HARD_ALU)),
        Place(LINK, "pressure beside the rod pin", lambda s: s.rod / 2 / (M.PIN_D * held["link"]), **of(M.HARD_ALU)),
    ]


def crank_places() -> list[Place]:
    p = M.crank()
    cuts = [(x, section(p, x)) for x in np.arange(M.CORE_R + 2.0, L.CRANK_R - 4.0, 2.0)]
    def arms(s: State) -> float:            # both cheeks together, as one beam from the core to the pin
        return max(s.rod * ((L.CRANK_R - x) * c.far_y / c.i_y + 1 / c.area) for x, c in cuts)
    def bearing(s: State) -> float:
        return CRANK_SHARE * s.rod
    d, deep = M.BUSH[0], M.JOURNAL_IN
    lever = M.CRANK_BUSH_Y + L.CRANK_BEARING[1]                                 # from the crank to the bushing's middle
    seat = 1 / (d * deep) + 6 * (lever + deep / 2) / (d * deep ** 2)            # pressure at the mouth of its bore
    return [
        Place("TR-L-401 crank", "bending of its two arms, by hand", arms, **of(p)),
        Place("Crank journal", "bending", lambda s: bearing(s) * lever * tube_bend(d), **of("dowel")),
        Place("TR-L-401 crank", "pressure of the journal at the mouth of its bore", lambda s: bearing(s) * seat,
              **of(p)),
        Place("Crank bushing", "pressure at one end, because its plate tilts", lambda s: bush_end(bearing(s), d),
              M.BUSH_MPA, cases=STATIC),
    ]


HUB_IN_PLATE = 4.6                          # mm of a hub dowel in the plate that the drive turns: 12 - 4.5 - 2.9
HUB_HOLE = 2.8                              # mm of it in the drive's own hub


def two_dowels(s: State, joint: str, screws: int = 6) -> float:
    """Pressure in MPa on the holes in a drive's own hub if only two of its three dowels go in. steps.ALWAYS allows that
    at the hub discs. The friction of the hub's screws counts here."""
    screw = JOINTS["inner plate", "hub"]
    friction = screws * preload(screw.screw.size, screw.torque) * MU * M.HUB_CIRCLE
    return max(0.0, s.through_drive(joint) - friction) / (2 * M.HUB_CIRCLE) / (3 * HUB_HOLE)


def hub_places() -> list[Place]:
    out = []
    for name, label, part, kind, deep in (
            ("roll", "TR-L-201 rear wall", M.rear_wall(), "roll", HUB_IN_PLATE),
            ("pitch", "TR-L-302 upper link, inner plate", M.thigh_inner(), "pitch", HUB_IN_PLATE),
            ("knee", "TR-L-401 crank", M.crank(), "flexion", M.CRANK_DOWEL_IN)):
        def each(s: State, kind=kind) -> float:
            return s.through_drive(kind) / (3 * M.HUB_CIRCLE)
        cases = CASES if name == "pitch" else IN_LEG
        out += [Place(f"Hub dowels, {name}", "shear, if the screws hold nothing",
                      lambda s, each=each: each(s) / circle(3), **shear_of("dowel"), cases=cases),
                Place(label, "pressure beside the hub dowels",
                      lambda s, each=each, deep=deep: each(s) / (3 * deep), **of(part), cases=cases)]
    def most(s: State) -> float:
        return max(s.through_drive(kind) for kind in ("roll", "pitch", "flexion"))
    x6 = M.crank("X6").tagged("hub")
    return out + [
        Place("Hub of an X4", "pressure of three dowels on its own holes, if the screws hold nothing. As if it were "
              "6061: the maker does not say", lambda s: most(s) / (3 * M.HUB_CIRCLE) / (3 * HUB_HOLE), PIN_6061,
              ENDURES[M.ALU]),
        Place("Hub of an X4 at a disc TR-L-206", "pressure of two dowels on its own holes, if the third does not go "
              "in. The friction of the screws helps", lambda s: max(two_dowels(s, j) for j in ("roll", "pitch")),
              PIN_6061, ENDURES[M.ALU], cases=CASES),
        Place("Crank on an X6", f"shear of its {len(x6)} M4 screws, if friction holds nothing",
              lambda s: s.through_drive("flexion") / (M.DRIVES["X6"].hub_screws.circle / 2 * len(x6)) / M4_CORE,
              **shear_of("10.9 screw"))]


# --- the frames, from finite elements ---------------------------------------------------------------------------------
FRAMES = {"foot": ("TR-L-601 foot", M.NYLON),
          "lower_link": (LINK, M.HARD_ALU),
          "crank": ("TR-L-401 crank", M.HARD_ALU),
          "upper_link": (THIGH, M.HARD_ALU),
          "yoke": ("TR-L-201 to 205, 210 yoke", M.HARD_ALU),
          "hip": ("TR-L-101 to 105 hip module", M.HARD_ALU),
          "crank_x6": ("TR-L-402 crank for an X6", M.HARD_ALU),
          "upper_link_x6": ("TR-L-305, 302 upper link with an X6", M.HARD_ALU)}
FRAME_RESULTS = Path(__file__).with_name("stress.json")
M3_CORE, M4_CORE = 5.03, 8.78               # mm2, stressed section of an M3 and of an M4
FRAME_SCREWS = {"yoke": ("M3 screws of the yoke", M3_CORE), "hip": ("M4 screws of the hip module", M4_CORE)}


def frame_rows() -> list[Row]:
    """The stresses that `stress.py` has stored, and how hard it found the screws of a frame pulled. A frame is worked
    out twice, with joints that are glued and with joints that slide: the worse one counts."""
    out = []
    stored = json.loads(FRAME_RESULTS.read_text()) if FRAME_RESULTS.exists() else {}
    def add(place: Place, values: dict[str, float], limit: Callable[[str], float]) -> None:
        factors = {c: limit(c) / v for c, v in values.items()}
        worst = min(factors, key=lambda c: factors[c] / NEED[c])
        out.append(Row(place, worst, values[worst], factors))
    for name, (part, material) in FRAMES.items():
        runs = [stored[name][how]["cases"] for how in ("glued", "sliding") if how in stored.get(name, {})]
        if runs:
            add(Place(part, "highest stress, finite elements", lambda s: 0.0, YIELD[material]),
                {c: max(r[c]["mpa"] for r in runs) for c in NEED if c in runs[0]},
                lambda c: (ENDURES if c == "reversed" else YIELD)[material])
        if runs and name in FRAME_SCREWS:
            screws, area = FRAME_SCREWS[name]
            limit = area * YIELD["12.9 screw"]
            add(Place(screws, "pull on one, if its joint opens about an edge, finite elements", lambda s: 0.0, limit,
                      unit="N"),
                {c: max(max(r[c]["screws_n"].values()) for r in runs) for c in HIP_STATIC}, lambda c: limit)
    return out


def link_places() -> list[Place]:
    reach = M.KNEE_BUSH_Y - L.LINK_OUT[0]                                       # from a bushing's middle to the link
    return [
        Place("Knee bushings", "pressure at one end, because their plates tilt",
              lambda s: bush_end(knee_bearing(s), M.BUSH[0]), M.BUSH_MPA, cases=STATIC),
        Place("Knee pin", "bending beside the lower link", lambda s: knee_bearing(s) * reach * tube_bend(M.BUSH[0]),
              **of("dowel")),
        Place(LINK, "pressure beside the knee pin", pin_pressure, **of(M.HARD_ALU)),
        Place(LINK, "bending and twist halfway down, by hand", lower_link_by_hand, **of(M.HARD_ALU)),
        Place(THIGH, "twist, in the rims beside the large bores, by hand", upper_link_by_hand, **of(M.HARD_ALU)),
        Place("M3 screws of the link's cover", "shear, if friction holds nothing", lambda s: core_screw(s) / M3_CORE,
              **shear_of("10.9 screw")),
        Place("Ankle bushings", "pressure", lambda s: ankle_bearing(s) / (M.ANKLE_BUSH[0] * M.ANKLE_BUSH[2]),
              M.BUSH_MPA, cases=STATIC),
        Place("Ankle pin", "bending beside the lower link",
              lambda s: ankle_bearing(s) * (EAR_Y - L.LINK_OUT[0]) * tube_bend(M.PIN_D), **of("dowel")),
        Place("TR-L-601 foot", "pressure of the ankle bushings on their seats",
              lambda s: ankle_bearing(s) / (M.ANKLE_BUSH[1] * M.ANKLE_BUSH[2]), **of(M.NYLON)),
        Place("TR-L-601 foot", "pressure of the link's tongue on its slot, at the deep end", tongue_pressure,
              **of(M.NYLON)),
    ]


def knee_forces(s: State) -> tuple[np.ndarray, np.ndarray]:
    """All forces in the leg plane at the knee, and the couple that holds the lower link upright: half of the first plus
    or minus the second goes through each bushing. The plastic washers take the sideways force itself."""
    side = s.moment(s.knee)
    couple = np.cross(np.array([0.0, 1.0, 0.0]), np.array([side[0], 0.0, side[2]])) / (2 * M.KNEE_BUSH_Y)
    return np.array([s.f[0], 0.0, s.f[2]]) + s.rod_on_link + s.stop_on_link, couple


def knee_bearing(s: State) -> float:
    """The more loaded of the two."""
    joint, couple = knee_forces(s)
    return max(np.linalg.norm(joint / 2 + couple), np.linalg.norm(joint / 2 - couple))


def ankle_forces(s: State) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """The floor pushes under one end of the sole, or less far out: until the moment about the ankle is `ankle_nm`. A
    push from the side stays where it is. The foot has turned to its stop: the link's tongue leans against the wall of
    its slot.

    Returns where the floor pushes, seen from the ankle, the push on the tongue, and what both ends of the ankle's pin
    get: the sum of their forces and the couple between them. Leg frame."""
    down, half, most = -L.SOLE_DROP - L.SOLE_R, L.SOLE_STRAIGHT / 2, s.ankle_nm * 1000.0
    ankle = L.place("shank", (0, s.pitch, s.flexion, 0)) @ np.array([L.ANKLE[0], 0, L.ANKLE[1], 1])
    still, best = s.foot - ankle[:3], None
    for turn in (-most, most):
        x = max(-half, min(half, (down * s.f[0] - turn) / s.f[2])) if s.f[2] > 1.0 else 0.0
        arm = np.array([x, 0.0, down]) if abs(s.f[0]) <= s.f[2] + 1e-9 else still
        m = cross(arm, s.f)
        forward = L.place("shank", (0.0, s.pitch, s.flexion, 0.0))[:3, 0]       # square to the sides of the tongue
        push = -max(-most, min(most, m[1])) / TONGUE_ARM * forward
        both = np.array([s.f[0], 0.0, s.f[2]]) - push
        if best is None or both @ both > best[2] @ best[2]:                     # the end that loads the pin more
            best = arm, push, both, np.cross([0.0, 1.0, 0.0], [m[0], 0.0, m[2]]) / (2 * EAR_Y)
    return best


def ankle_bearing(s: State) -> float:
    """The more loaded of the two bushings in the foot's ears."""
    *_, both, couple = ankle_forces(s)
    return max(np.linalg.norm(both / 2 + couple), np.linalg.norm(both / 2 - couple))


def tongue_pressure(s: State) -> float:
    """The link's tongue meets the slot left and right of the spring, and presses the harder the deeper."""
    wide, (high, deep) = 2 * M.EAR_IN - M.SPRING_BORE, SLOT
    return float(np.linalg.norm(ankle_forces(s)[1])) * 2 * deep / (wide * (deep ** 2 - high ** 2))


def pin_pressure(s: State) -> float:
    """Highest pressure of the knee pin on the bore of the box, at one of its two ends: an even part from the sum of the
    bushings' forces, and one that rises toward the ends from their couple. The cover's share is left out."""
    joint, couple = knee_forces(s)
    d, long = M.BUSH[0], M.LINK_BASE
    turn = 6 * 2 * M.KNEE_BUSH_Y * couple / (d * long ** 2)
    even = joint / (d * long)
    return max(np.linalg.norm(even + turn), np.linalg.norm(even - turn))


# The screws along each of the two walls of the box
CORE_LINES = tuple([p for p in M.COVER_BOLTS if (p[1] > 0) == front and p[0] < 150] for front in (True, False))
WALLS_APART = M.LINK_REAR + M.LINK_FRONT - M.LINK_WALL                     # mm, middle to middle


def link_cut(s: State, x: float) -> tuple[float, float, float, float]:
    """What the lower link carries in a cut x mm below the knee: pull along it, bending in the leg plane, bending
    sideways, twist."""
    along = (s.foot + np.array([0, 0, L.SOLE_DROP + L.SOLE_R]) - s.knee) / L.SHANK_L
    m, out = s.moment(s.knee + x * along), np.array([0.0, 1.0, 0.0])
    return abs(float(s.f @ along)), abs(float(m @ out)), abs(float(m @ cross(out, along))), abs(float(m @ along))


@dataclass(frozen=True)
class Box:
    """A cut through the closed box of the lower link: box and cover taken as one."""

    area: float
    w_plane: float                          # section moduli: in the leg plane, sideways
    w_side: float
    pull_over: float                        # 1/mm: how much of a sideways force flows from box to cover per mm
    apart: float                            # middle of the floor to middle of the cover


@lru_cache
def link_section(x: float) -> Box:
    box, cover = section(M.link_box(), x), section(M.link_cover(), x)
    area, top = box.area + cover.area, cover.z + M.LINK_BASE
    y = (box.area * box.y + cover.area * cover.y) / area
    z = (box.area * box.z + cover.area * top) / area
    in_plane = box.i_y + box.area * (box.y - y) ** 2 + cover.i_y + cover.area * (cover.y - y) ** 2
    sideways = box.i_z + box.area * (box.z - z) ** 2 + cover.i_z + cover.area * (top - z) ** 2
    return Box(area, in_plane / max(M.LINK_REAR, M.LINK_FRONT), sideways / max(z, M.LINK_BASE + M.LINK_T - z),
               cover.area * (top - z) / sideways, top - M.LINK_SKIN / 2)


def lower_link_by_hand(s: State) -> float:
    x = 79.0                                # between two screws
    pull, flat, side, twist = link_cut(s, x)
    c = link_section(x)
    shear = twist / (2 * WALLS_APART * c.apart * M.LINK_SKIN)
    return math.hypot(pull / c.area + flat / c.w_plane + side / c.w_side, math.sqrt(3) * shear)


def core_screw(s: State) -> float:
    """Force in N along the link on the most loaded of the screws that close the box.

    A sideways bend pulls the cover and pushes the floor, a twist pushes both along the walls. The screws of one wall
    share it."""
    c = link_section(79.0)
    side, twist = abs(s.f[1]), link_cut(s, 0.0)[3]
    flow = side * c.pull_over / 2 + twist / (2 * WALLS_APART * c.apart)         # N per mm of one wall
    return max(flow * L.SHANK_L * 0.8 / len(line) for line in CORE_LINES)


def upper_link_by_hand(s: State) -> float:
    """A sideways push on the foot twists the upper link: one plate is pushed forward, the other one back. Beside its
    large bore each plate is only two narrow rims, and they bend like the rungs of a ladder. As for round openings in
    steel beams (SCI P355), the bore counts as a rectangle 0.45 of its diameter long and 0.9 high. The other half of the
    stress comes from bending in the leg plane."""
    along = s.knee / np.linalg.norm(s.knee)
    m = s.moment(s.knee * L.AXIS_U / L.THIGH_L)
    shear = abs(float(m @ along)) / sum(L.THIGH_OUT)
    outer = M.thigh_outer().tagged("X4:hub")[0].d, M.X4.housing_screws.circle / 2 + M.DRIVE_RIM, L.PLATE
    inner = M.BUSH[1], M.CRANK_RING, L.PLATE
    worst = 0.0
    for bore, edge, thick in (outer, inner):
        rim = edge - 0.45 * bore
        bend = shear / 2 * 0.225 * bore / (thick * rim ** 2 / 6)
        flat = abs(m[1]) / 2 / (2 * edge - rim) / (thick * rim)     # half of it per plate: push and pull in the rims
        worst = max(worst, bend + flat)
    return worst


def stop_places() -> list[Place]:
    """Stops: the torque of one joint presses a block against its counterpart."""
    short = min(M.stop_lever(w) for w in M.BLOCKS)
    knocks, rolls = ("stop", "hard stop"), ("stop", "hard stop", "fall")
    def on(s: State, *kinds: str) -> float:
        t = {"roll": s.roll_t, "pitch": s.pitch_t, "flexion": s.knee_t}
        return max((abs(t[k]) for k in kinds if s.stop == k), default=0.0)
    def block(s: State) -> float:
        return max(on(s, "pitch", "flexion") / short, 0.0)
    def roll(s: State) -> float:
        return on(s, "roll") / M.ROLL_LEVER
    wide = L.LINK_OUT[0] - L.LINK_IN[1]     # the lower link is narrower than a block
    meet = (M.BLOCK[0] - 2 * M.STOP_ROOM) * wide                                # mm² of the face beside the groove
    seat = M.BLOCK_BACK * M.SEAT            # mm² of the back edge in one recess
    span = (M.BLOCK[2] - wide / 2) / 4      # half the force at each plate, taken half way to the middle of the push
    rest = M.BLOCK[1] - (M.STOP_D + 0.1 - max(M.STOP_PROUD.values()))           # what is left behind the groove
    def bent(s: State) -> float:
        return block(s) * span / (M.BLOCK_BACK * rest ** 2 / 6)
    nose = 2 * M.NOSE_HALF                  # the wall alone, without the pad on it
    root = M.ROLL_LEVER - 24.0              # the hub's screws hold the wall out to here
    wall = L.PLATE * nose ** 2 / 6
    return [
        Place("TR-L-304, 306 stop blocks", "pressure of metal on metal", lambda s: block(s) / meet,
              **of(M.stop_block()), cases=knocks),
        Place("TR-L-304, 306 stop blocks", "bending between the two plates, by hand", bent, **of(M.stop_block()),
              cases=knocks),
        Place("TR-L-304, 306 stop blocks", "pressure of the back edge in the two recesses, if the screw holds nothing",
              lambda s: block(s) / 2 / seat, **of(M.stop_block()), cases=knocks),
        Place("M3 screws of the link's cover", "shear of the four beside the knee stops",
              lambda s: on(s, "flexion") / short / 2 / 4 / M3_CORE, **shear_of("10.9 screw"), cases=knocks),
        Place("TR-L-201 rear wall", "bending of the stop nose", lambda s: roll(s) * root / wall, **of(M.rear_wall()),
              cases=rolls),
        Place("Roll stop dowels", "shear, if the screws hold nothing", lambda s: roll(s) / circle(3),
              **shear_of("dowel"), cases=rolls),
        Place("TR-L-102 roll plate", "pressure beside a stop dowel", lambda s: roll(s) / (3 * L.PLATE),
              **of(M.roll_plate()), cases=rolls),
    ]


# --- yoke and hip -----------------------------------------------------------------------------------------------------

def two_bearings(s: State, axis: int, near: float, far: float, extra: np.ndarray,
                 place: float) -> tuple[np.ndarray, np.ndarray]:
    """What two bearings on one axis give to hold the leg: forces at `near` and at `far`. The drive holds the torque
    about the axis.

    extra: another force that acts at `place` on the axis, from a stop."""
    unit = np.eye(3)[axis]
    at = np.zeros(3) if axis == 1 else np.array([0.0, L.ROLL_Y, 0.0])
    f, m = s.f * (1 - unit), s.moment(at)
    first = (far * f - cross(m, unit)) / (near - far)
    share = (place - far) / (near - far)
    return first - share * extra, -f - first - (1 - share) * extra


def at_arm(s: State) -> tuple[np.ndarray, np.ndarray]:
    return two_bearings(s, 1, ARM_Y, PITCH_Y, s.stop_on_thigh, 0.0)


def at_front(s: State) -> tuple[np.ndarray, np.ndarray]:
    return two_bearings(s, 0, FRONT_X, ROLL_X, s.stop_on_yoke, L.REAR_WALL[1])


def bolt_group(points: list[tuple[float, float]], force: np.ndarray, at: tuple[float, float],
               turn: float = 0.0) -> float:
    """Shear on the most loaded of some equal screws: force at a point, plus a torque in their plane."""
    p = np.array(points)
    center = p.mean(0)
    arm = np.array(at) - center
    torque = turn + arm[0] * force[1] - arm[1] * force[0]
    r = p - center
    each = force / len(p) + torque / (r ** 2).sum() * np.c_[-r[:, 1], r[:, 0]]
    return float(np.linalg.norm(each, axis=1).max())


def preload(size: str, torque: float) -> float:
    return torque * 1000 / (NUT_FACTOR * float(size[1:]))


ARM_SCREWS = [(x, M.TOP_Z) for x in M.ARM_TOP] + [(M.REAR_X, z) for z in M.ARM_REAR]


def arm_screw(s: State) -> float:
    force = at_arm(s)[0]
    return bolt_group(ARM_SCREWS, force[[0, 2]], (0.0, 0.0))


def rear_joint(s: State) -> float:
    """Shear on one of the two dowels between rear wall and drive plate, if they alone hold the yoke's frame to the rear
    wall."""
    y = (L.DRIVE_PLATE[0] + L.DRIVE_PLATE[1]) / 2
    m = s.moment(np.array([0.0, y, sum(M.REAR_JOINT_PIN) / 2]))
    apart = M.REAR_JOINT_PIN[1] - M.REAR_JOINT_PIN[0]
    return abs(m[0]) / apart + math.hypot(s.f[1], s.f[2]) / 2


def front_joint(s: State, points: tuple[float, ...]) -> float:
    """Shear on one of some equal screws or dowels between front wall and drive plate, at these heights. They carry the
    front roll bearing."""
    y = (L.DRIVE_PLATE[0] + L.DRIVE_PLATE[1]) / 2
    return bolt_group([(y, z) for z in points], at_front(s)[0][[1, 2]], (L.ROLL_Y, 0.0))


def spine_joint(s: State) -> float:
    """Shear on one of the two dowels between roll plate and spine."""
    _, y, z = at_front(s)[1]
    turn = abs(s.roll_t) + abs(z) * abs(M.SPINE_Y - L.ROLL_Y)
    return turn / (M.SPINE_PIN[1] - M.SPINE_PIN[0]) + math.hypot(y, z) / 2


def bulkhead_joint(s: State) -> float:
    """Shear on one of the two dowels between front bulkhead and spine."""
    return bolt_group([(M.SPINE_Y, z) for z in M.SPINE_PIN], at_front(s)[0][[1, 2]], (L.ROLL_Y, 0.0))


def torn(force: float, d: float, deep: float, thick: float) -> float:
    """Shear in the metal between a dowel and the two faces of a plate, if the dowel sits in the middle of its edge and
    wants out sideways. It tears from 40° beside the push on, as beside a rivet."""
    return force / (2 * deep * (thick / 2 - d / 2 * math.cos(math.radians(40.0))))


def hip_screw(s: State) -> float:
    """Pull on one of the four M6 screws of the hip interface."""
    m = s.moment(np.array([0.0, L.SPINE[0], 5.0]))
    x, z = (max(p[k] for p in L.INTERFACE) - min(p[k] for p in L.INTERFACE) for k in (0, 1))
    return abs(m[0]) / (2 * z) + abs(m[2]) / (2 * x) + abs(s.f[1]) / 4


def seat_moment(screw: float) -> tuple[float, float]:
    """N·mm at the seat of a stub axle, held by a screw that pulls with so many N: here the seat starts to open on one
    side, and here the axle would tilt out of it."""
    inside, outside = M.AXLE[0], M.AXLE[1]
    return screw * (outside ** 2 + inside ** 2) / (8 * outside), screw * outside / 2


# Of the threads of the two stub axles: pitch, least diameter of the screw, largest pitch diameter of the hole (ISO 965,
# 6g and 6H). The tip of the screw and the edge of the hole take 0.8 mm of the thread that the drawing shows.
M6_THREAD, NO_THREAD = (1.0, 5.794, 5.500), 0.8
OILED = 1.4                                 # a wet screw pulls up to so much harder at the same torque


def thread_area(deep: float) -> float:
    """mm2 that an M6 screw would tear out of a thread `deep` mm long. A thin plate gives way sideways: a fifth off."""
    pitch, screw, hole = M6_THREAD
    return 0.8 * math.pi * screw * (deep - NO_THREAD) / pitch * (pitch / 2 + math.tan(math.pi / 6) * (screw - hole))


HOUSE_HOLE = 3.4                            # mm of a housing dowel in the drive: 10 - 6 - 0.6


def housing_dowel(s: State, joint: str) -> float:
    """Shear on one of the two dowels between a drive's housing and its plate, if the screws hold nothing."""
    own = {"roll": lambda: np.linalg.norm(at_front(s)[1]), "pitch": lambda: np.linalg.norm(at_arm(s)[1]),
           "flexion": lambda: (1 - CRANK_SHARE) * s.rod}[joint]()
    return s.through_drive(joint) / M.X4.housing_pins.circle + own / 2


# In a stumble the drives' own bearings get more than their maker allows. No metal changes that. `README.md` says it
# first.
OPEN_RISKS = ("Knee drive", "Knee drive, if it is an X6", "Pitch drive")
DRIVE = {"need": {"peak": 1.0, "stumble": 1.0, "foot": 1.0, "stop": 1.0, "hard stop": 0.0, "fall": 0.0}, "unit": "N"}
BORE = "maker's radial load on its own bearing"


HOUSINGS = (("roll", "roll", CASES), ("pitch", "pitch", CASES), ("knee", "flexion", IN_LEG))


def yoke_places() -> list[Place]:
    arm = [(y, section(M.outer_arm(), y, "y")) for y in (18.0, 21.0, 24.0, 28.0, 32.0)]
    wall = section(M.rear_wall(), 29.0)
    end = section(M.roll_plate(), -46.0)
    norm = np.linalg.norm
    def at_knee_drive(s: State) -> float:
        return (1 - CRANK_SHARE) * s.rod
    def wall_bend(s: State) -> float:
        return abs(s.moment(np.array([0.0, L.ROLL_Y + 29.0, 0.0]))[0]) * wall.far_y / wall.i_y
    def plate_bend(s: State) -> float:
        return (abs(s.roll_t) + abs(at_front(s)[1][2]) * 46.0) * end.far_y / end.i_y
    def outer(s: State) -> float:
        return norm(at_arm(s)[0])
    def front(s: State) -> float:
        return norm(at_front(s)[0])
    pull = {end: preload(M.AXLE_SCREW, JOINTS[f"{end} axle", "clamp"].torque) for end in ("outer", "front")}
    tilts = {end: seat_moment(p)[1] for end, p in pull.items()}
    out, inn = ARM_Y - L.THIGH_OUT[0], FRONT_X - L.FRONT_WALL[1]                # from the plate to the bushing's middle
    room = {"outer": L.PLATE, "front": L.FRONT_WALL[1] - L.FRONT_WALL[0]}       # behind the axle's seat the screw bites
    deep = {end: min(room[end] - L.AXLE_SUNK, M.AXLE_SCREW_L[end] - L.AXLE_L) for end in room}
    need = {"peak": 1.5, "stumble": 1.0, "foot": 1.5, "stop": 1.5, "hard stop": 1.0, "fall": 1.0}
    drive, both = {"limit": RADIAL["X4"], "cases": HIP_STATIC, **DRIVE}, {"cases": CASES}
    return [
        Place("Knee drive", BORE, at_knee_drive, **{**drive, "cases": STATIC}),
        Place("Knee drive, if it is an X6", BORE, at_knee_drive, **{**drive, "limit": RADIAL["X6"], "cases": STATIC}),
        Place("Pitch drive", BORE, lambda s: norm(at_arm(s)[1]), **drive),
        Place("Roll drive", BORE, lambda s: norm(at_front(s)[1]), **drive),
        Place("Outer arm bushing", "pressure at one end", lambda s: bush_end(outer(s), M.AXLE_BUSH[0], L.ARM_T),
              M.BUSH_MPA, cases=HIP_STATIC),
        Place("Front roll bushing", "pressure at one end", lambda s: bush_end(front(s), M.AXLE_BUSH[0], L.ARM_T),
              M.BUSH_MPA, cases=HIP_STATIC),
        Place("Outer stub axle", f"push that would tilt it, held by its M6 with {pull['outer'] / 1000:.1f} kN", outer,
              tilts["outer"] / out, unit="N", need=need, cases=HIP_STATIC),
        Place("Front stub axle", f"push that would tilt it, held by its M6 with {pull['front'] / 1000:.1f} kN", front,
              tilts["front"] / inn, unit="N", need=need, cases=HIP_STATIC),
        Place("Thread of the outer stub axle in TR-L-301", "what its M6 pulls with oil on it, against what tears out",
              lambda s: max(OILED * pull["outer"], 2 * outer(s) * out / M.AXLE[1]) / thread_area(deep["outer"]),
              **shear_of(M.HARD_ALU), cases=("stumble", "fall")),
        Place("Thread of the front stub axle in TR-L-202", "what its M6 pulls with oil on it, against what tears out",
              lambda s: max(OILED * pull["front"], 2 * front(s) * inn / M.AXLE[1]) / thread_area(deep["front"]),
              **shear_of(M.HARD_ALU), cases=("stumble", "fall")),
        *[Place(f"Housing dowels, {name}", "shear, if the screws hold nothing",
                lambda s, j=j: housing_dowel(s, j) / circle(3), **shear_of("dowel"), cases=cases)
          for name, j, cases in HOUSINGS],
        Place("Housing of an X4", "pressure of its two dowels on their holes, if the screws hold nothing. As if it "
              "were 6061", lambda s: max(housing_dowel(s, j) for _, j, _ in HOUSINGS) / (3 * HOUSE_HOLE), PIN_6061,
              ENDURES[M.ALU]),
        Place("TR-L-210 outer arm", "bending, as if only the top plate held it",
              lambda s: outer(s) * max(y * c.far_y / c.i_y for y, c in arm), **of(M.outer_arm()), **both),
        Place("TR-L-201 rear wall", "bending beside the hub, by hand", wall_bend, **of(M.rear_wall()), **both),
        Place("Dowels rear wall to drive plate", "shear, if the screws hold nothing",
              lambda s: rear_joint(s) / circle(3), **shear_of("dowel"), **both),
        Place("TR-L-203 drive plate", "pressure beside these dowels", lambda s: rear_joint(s) / (3 * 6.0),
              **of(M.drive_plate()), **both),
        Place("TR-L-203 drive plate", "shear between these dowels and its two faces",
              lambda s: torn(rear_joint(s), 3.0, 6.0, L.PLATE), **shear_of(M.HARD_ALU), **both),
        Place("Dowels front wall to drive plate", "shear, if the screws hold nothing",
              lambda s: front_joint(s, M.FRONT_JOINT_PIN) / circle(3), **shear_of("dowel"), **both),
        Place("Dowels roll plate to spine", "shear, if the screws hold nothing", lambda s: spine_joint(s) / circle(4),
              **shear_of("dowel"), **both),
        Place("TR-L-102 roll plate", "pressure beside these dowels", lambda s: spine_joint(s) / (4 * L.PLATE),
              **of(M.roll_plate()), **both),
        Place("TR-L-101 spine", "shear between these dowels and its two faces",
              lambda s: torn(spine_joint(s), 4.0, M.SPINE_PIN_L - L.PLATE, L.SPINE[1] - L.SPINE[0]),
              **shear_of(M.HARD_ALU), **both),
        Place("Dowels front bulkhead to spine", "shear, if the screws hold nothing",
              lambda s: bulkhead_joint(s) / circle(4), **shear_of("dowel"), **both),
        Place("TR-L-102 roll plate", "bending beside the spine, by hand", plate_bend, **of(M.roll_plate()), **both),
        Place("M6 screws of the hip interface", "pull on one slot nut", hip_screw, 4000.0, unit="N", cases=HIP_STATIC),
    ]


@lru_cache
def places() -> tuple[Place, ...]:
    return tuple(rod_places() + crank_places() + hub_places() + link_places() + stop_places() + [
        replace(p, hip=True) for p in yoke_places()])


@lru_cache
def rows() -> tuple[Row, ...]:
    out = []
    for p in places():
        factors, values = {}, {}
        for case in p.cases:
            limit = p.endures if case == "reversed" else p.limit
            if not limit:
                continue
            value = max(p.load(s) for s in states(case, p.hip))
            if value > 1e-6:
                values[case], factors[case] = value, limit / value
        need = p.need or NEED
        worst = min(factors, key=lambda c: factors[c] / need[c] if need[c] else math.inf)
        out.append(Row(p, worst, values[worst], factors))
    return tuple(frame_rows() + out)


# --- screwed joints: do they slip? ------------------------------------------------------------------------------------

PASTED = ". Thermal paste lies in this joint: do not count on its friction"


@dataclass(frozen=True)
class Grip:
    joint: str
    screws: str
    torque: float                           # N·m on each screw
    holds: float                            # share of the load at peak that friction alone holds
    dowels: str                             # what holds if friction does not


def grips() -> list[Grip]:
    out = []
    def screw(key: tuple[str, str]) -> tuple[str, float]:
        j = JOINTS[key]
        return j.screw.size, j.torque
    def on_circle(name: str, key, count: int, radius: float, dowels: str) -> None:
        size, t = screw(key)
        holds = count * preload(size, t) * MU * radius / (JOINTS_NM["peak"][0] * 1000)
        out.append(Grip(name, f"{count} × {size}", t, holds, dowels))
    def in_group(name: str, key, count: int, force: Callable[[State], float], dowels: str) -> None:
        size, t = screw(key)
        holds = preload(size, t) * MU / max(force(s) for s in states("peak"))
        out.append(Grip(name, f"{count} × {size}", t, holds, dowels))
    r = M.X4.housing_screws.circle / 2
    for joint, key in (("roll", ("roll plate", "housing")), ("pitch", ("drive plate", "housing")),
                       ("knee", ("outer plate", "housing"))):
        on_circle(f"Housing of the {joint} drive", key, 6, r, "2 × 3 mm")
    for joint, key, n in (("roll", ("rear wall", "hub"), 6), ("pitch", ("inner plate", "hub"), 6),
                          ("knee", ("crank", "hub"), 4)):
        on_circle(f"Hub of the {joint} drive", key, n, M.HUB_CIRCLE, "3 × 3 mm")
    x6, f4 = len(M.crank("X6").tagged("hub")), JOINTS["crank", "hub"].x6
    holds = x6 * preload(f4.size, F4) * MU * M.DRIVES["X6"].hub_screws.circle / 2 / (JOINTS_NM["peak"][2] * 1000)
    out.append(Grip("Crank on an X6", f"{x6} × {f4.size}", F4, holds, "none, but the flat heads sit in cones"))
    y = (L.DRIVE_PLATE[0] + L.DRIVE_PLATE[1]) / 2
    middle = (y, sum(M.REAR_JOINT) / len(M.REAR_JOINT))
    def wall(s: State) -> float:
        return bolt_group([(y, z) for z in M.REAR_JOINT], s.f[[1, 2]], middle, s.moment(np.array([0.0, *middle]))[0])
    in_group("Rear wall to drive plate", ("rear wall", "drive plate"), len(M.REAR_JOINT), wall, "2 × 3 mm" + PASTED)
    in_group("Front wall to drive plate", ("front wall", "drive plate"), len(M.FRONT_JOINT),
             lambda s: front_joint(s, M.FRONT_JOINT), "2 × 3 mm" + PASTED)
    in_group("Outer arm to top plate and rear wall", ("outer arm", "top plate"), len(ARM_SCREWS), arm_screw, "none")
    # the arm's whole force, as if the rear wall gave way: it is thin in that direction
    in_group("Top plate to drive plate", ("drive plate", "top plate"), len(M.TOP_JOINT),
             lambda s: float(np.linalg.norm(at_arm(s)[0])) / len(M.TOP_JOINT), "none")
    def plate_(s: State) -> float:
        rear = at_front(s)[1]
        return bolt_group([(M.SPINE_Y, z) for z in M.SPINE_JOINT], rear[[1, 2]], (L.ROLL_Y, 0.0), abs(s.roll_t))
    in_group("Roll plate to spine", ("roll plate", "spine"), len(M.SPINE_JOINT), plate_, "2 × 4 mm")
    def front(s: State) -> float:
        return bolt_group([(M.SPINE_Y, z) for z in M.SPINE_JOINT], at_front(s)[0][[1, 2]], (L.ROLL_Y, 0.0))
    in_group("Front bulkhead to spine", ("front bulkhead", "spine"), len(M.SPINE_JOINT), front,
             "2 × 4 mm, after 0.1 mm")
    in_group("Cover on the lower link", ("link cover", "cover"), len(M.COVER_BOLTS), core_screw, "the countersinks")
    size, t = screw(("outer plate", "block back"))
    push = STOPS_NM["stop"]["flexion"] * 1000 / min(M.stop_lever(w) for w in M.BLOCKS)
    out.append(Grip(f"Stop block, for {STOPS_NM['stop']['flexion']:g} N·m on a stop", f"1 × {size}, two faces", t,
                    2 * preload(size, t) * MU / push, "two recesses" + PASTED))
    return out


# --- the rubber in the stops ------------------------------------------------------------------------------------------

URETHANE = 36.0                             # MPa, 90 to 95 Shore A squashed by 20 to 30 %. Two makers' tables: 33 to 40


@dataclass(frozen=True)
class Bumper:
    """A stop at the moment when metal meets metal."""

    joint: str
    hard: float                             # degrees, and how many degrees earlier the rubber touches
    early: float
    give: float                             # mm squashed, of so many mm
    high: float
    force: float                            # N
    torque: float                           # N·m
    energy: float                           # J, all that the rubber took on the way


def bumpers() -> list[Bumper]:
    """How hard the six stops push back, worked out for a slow push. At an impact urethane is stiffer: how much is not
    known here. All six are pieces of rod that lie on their side: Lindley's formula for rubber rollers. The lower link
    is narrower than the rods at the knee: only what lies on it counts."""
    d, link = M.STOP_D, L.LINK_OUT[0] - L.LINK_IN[1]
    six = [(joint, *L.limits(M.STOP_AT[w][0])[M.STOP_AT[w][1]], M.STOP_PROUD[w], long, M.stop_lever(w))
           for joint, w, long in (("Pitch, foot back", "back", M.STOP_L), ("Pitch, foot forward", "front", M.STOP_L),
                                  ("Knee bent", "bent", link), ("Knee straight", "straight", link))]
    six = [(joint, hard, abs(hard - touch), give, long, lever) for joint, touch, hard, give, long, lever in six]
    six += [(joint, *M.roll_end(end), M.roll_proud(end), M.ROLL_ROD_L, M.ROLL_LEVER)
            for joint, end in (("Roll, foot outward", "out"), ("Roll, foot inward", "in"))]
    out = []
    for joint, hard, early, give, long, lever in six:
        c, size = give / d, URETHANE * d * long
        force, energy = size * (1.25 * c ** 1.5 + 50 * c ** 6), size * d * (0.5 * c ** 2.5 + 50 / 7 * c ** 7)
        out.append(Bumper(joint, hard, early, give, d, force, force * lever / 1000, energy / 1000))
    return out


def bumper_table() -> str:
    head = "Stop", "Metal meets metal at", "Rubber touches", "Squashed by", "Force", "Torque", "Energy"
    return markdown(head, [(b.joint, f"{b.hard:g}°", f"{b.early:g}° earlier", f"{b.give:.2f} of {b.high:g} mm",
                            f"{b.force:.0f} N", f"{b.torque:.0f} N·m", f"{b.energy:.1f} J") for b in bumpers()])


# --- output -----------------------------------------------------------------------------------------------------------

def wrapped(text: str, mark: str = "") -> str:
    """A paragraph, a point of a list behind its mark, or a box behind ">", in lines that are not too long."""
    return textwrap.fill(text, 120, initial_indent=mark, subsequent_indent=mark if ">" in mark else " " * len(mark),
                         break_long_words=False, break_on_hyphens=False)


def markdown(head: tuple[str, ...], lines: list[tuple]) -> str:
    out = ["| " + " | ".join(head) + " |", "| " + " | ".join("---" for _ in head) + " |"]
    return "\n".join(out + ["| " + " | ".join(str(c) for c in line) + " |" for line in lines])


def factor(r: Row, case: str) -> str:
    """The factor, and behind it in brackets what this row needs if that is not what the head of the column says."""
    if case not in r.factors:
        return ""
    f, need = r.factors[case], r.needs[case]
    other = "" if need == NEED[case] else f" ({need:g})" if need else " (no limit)"
    return ("over 100" if f >= 100 else f"{f:.1f}") + other


def table() -> str:
    lines = []
    for r in rows():
        p = r.place
        value = f"{r.value:,.0f} {p.unit}"
        lines.append((p.part, p.what, value, r.worst, *(factor(r, c) for c in CASES)))
    head = "Part", "What is checked", "Highest load", "in case", *(f"{c} ({NEED[c]:g})" for c in CASES)
    return markdown(head, lines)


def grip_table() -> str:
    head = "Joint", "Screws", "Tighten to", "Friction holds, peak load = 1", "Dowels that carry it alone"
    return markdown(head, [(g.joint, g.screws, f"{g.torque:g} N·m", f"{g.holds:.2f}", g.dowels) for g in grips()])


def missed() -> list[tuple[Row, str]]:
    """Every row that misses its factor, with the case."""
    return [(r, c) for r in rows() for c, f in r.factors.items() if f < r.needs[c]]


def known(r: Row, case: str) -> bool:
    """One of the open risks that everybody knows about."""
    return case == "stumble" and r.place.part in OPEN_RISKS


def too_heavy() -> list[tuple[float, Row, str]]:
    """How heavy a robot may get, in kg, before a row misses its factor in a case. What gives way first comes first."""
    out = [(MASS * (f / r.needs[c]) ** (1 / GROWS[c]), r, c) for r in rows() for c, f in r.factors.items()
           if c in GROWS and r.needs[c] and not known(r, c)]
    return sorted(out, key=lambda one: one[0])


def problems() -> list[str]:
    """What misses its factor, without the open risks."""
    out = [f"{r.place.part}, {r.place.what}: factor {r.factors[c]:.2f} at {c}, needed {r.needs[c]:g}"
           for r, c in missed() if not known(r, c)]
    out += [f"{r.place.part}, {r.place.what}: too weak at {c} for a robot of more than {kg:.1f} kg"
            for kg, r, c in too_heavy() if kg < HEAVIEST]
    return out + [f"{g.joint}: friction holds only {g.holds:.2f} of the peak load, and there are no dowels"
                  for g in grips() if g.holds < 1.0 and g.dowels == "none"]


if __name__ == "__main__":
    print(table(), grip_table(), bumper_table(), "\n".join(problems()) or "leg: strong enough in every row", sep="\n\n")
