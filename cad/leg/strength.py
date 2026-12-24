"""Is the leg strong enough? Hand calculations that read their sizes from the model.

    python -m cad.leg.strength          prints the tables that README.md shows

Each row of the table is one place in one part. It is worked out for six load cases and many poses, and the worst pose
counts. Safety factor = what the material or the bearing can take, divided by what it gets. Everything is calculated,
nothing is measured. The three frames of the leg are too crooked for hand calculations: their first rows come from
finite elements (`stress.py`). The rows "by hand" beside them are a rough second opinion without holes and corners, so
their stress has to be lower.

Load cases. The torques and the foot load come from the specification of the leg, the limits of the floor are
assumptions:
  peak       the floor pushes on the foot in any direction that friction allows, as hard as the drives can hold with
             30 N·m each, in every pose, but never with more than three times the robot's weight: a hard landing
  stall      the same with 36 N·m, the most an X4 gives for a moment
  foot       250 N up, 100 N fore or aft and 75 N sideways on the sole, all joints at zero
  stop       a joint runs into its rubber stop with 29 N·m, driven by the drive's own inertia or by the floor
  hard stop  the same with 73 N·m, as if the stop had no give. Here nothing may break
  reversed   21 N·m back and forth, for millions of times: what the firmware allows for long. The floor pushes with up
             to 1.5 times the robot's weight
"""

from __future__ import annotations

import itertools
import json
import math
from collections.abc import Callable
from dataclasses import dataclass
from functools import cached_property, lru_cache
from pathlib import Path

import numpy as np

from cad.common.clearance import mesh
from cad.common.part import Part

from . import bought as B
from . import layout as L
from . import model as M
from .steps import JOINTS

X4 = L.ROBOT["drives"]["X4"]
TORQUE = {"peak": X4["peak_torque"], "stall": X4["stall_torque"], "stop": 29.0, "hard stop": 73.0,
          "reversed": L.JOINTS["pitch"]["torque_limit"]}
FOOT_N = (100.0, 75.0, 250.0)               # fore-aft, sideways, up
WEIGHT = L.ROBOT["chassis"]["mass_expected"] * 9.81                         # N, the whole robot
FLOOR = {"peak": 3 * WEIGHT, "stall": 3 * WEIGHT, "reversed": 1.5 * WEIGHT}     # hardest push on one foot, assumed
GRIP = 1.0                                  # friction of the sole on the floor, assumed. The simulation uses 0.85
NEED = {"peak": 2.0, "stall": 1.5, "foot": 2.0, "stop": 2.0, "hard stop": 1.0, "reversed": 1.5}
CASES = tuple(NEED)

# MPa. Aluminium and class 8.8: from the specification. Hardened dowels have 550 HV or more, about twice what stands
# here. What steel, dowels, screws and nylon endure is estimated.
YIELD = {M.ALU: 276.0, M.HARD_ALU: 503.0, M.STEEL: 640.0, "dowel": 1000.0, "10.9 screw": 900.0, M.NYLON: 40.0}
ENDURES = {M.ALU: 96.5, M.HARD_ALU: 159.0, M.STEEL: 170.0, "dowel": 330.0, "10.9 screw": 200.0, M.NYLON: 10.0}
E_STEEL = 205e3
SHEAR = 0.577                               # shear strength as a part of tensile strength
C0_6804 = 2320.0                            # N, static load rating of a 6804 (SKF 61804). Other makes name up to 2470
X4_RADIAL, X4_AXIAL = 1300.0, 1000.0        # N, the maker's ratings of the X4's output bearing
MU, NUT_FACTOR = 0.15, 0.2                  # friction of dry aluminium, preload = torque / (0.2 x diameter)
CORE_SHARE = 0.6                            # part of the rod's force that the stiffer half of the crank takes, assumed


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

    @cached_property
    def foot(self) -> np.ndarray:
        x, _, z, _ = L.place("shank", (0, self.pitch, self.flexion, 0)) @ np.array([L.ANKLE[0], 0, L.ANKLE[1], 1])
        return np.array([x, 0.0, z - L.SOLE_DROP - L.SOLE_R])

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
        wanted = self.knee_t if self.stop else -self.knee_t
        return math.copysign(self.rod, wanted * moment_y(self.crank_arm, along)) * along

    @cached_property
    def stop_on_link(self) -> np.ndarray:
        """A knee stop's force on the lower link, square to the link's edge."""
        if self.stop != "flexion":
            return np.zeros(3)
        (x0, z0), (x1, z1) = L.polar(1.0, L.SHANK_A), L.polar(1.0, L.SHANK_A + 90.0)
        turn = L.place("shank", (0, self.pitch, self.flexion, 0))[:3, :3]
        arm, out = turn @ np.array([x0, 0, z0]), turn @ np.array([x1, 0, z1])
        lever = stop_lever("bent" if self.flexion > 0 else "straight")
        size = abs(self.knee_t) / lever
        return math.copysign(size, -self.knee_t * moment_y(arm, out)) * out

    @cached_property
    def stop_on_thigh(self) -> np.ndarray:
        """A pitch stop's force on the upper link: forward from the rear wall, or down from the top plate."""
        if self.stop != "pitch":
            return np.zeros(3)
        which, way = ("back", (1.0, 0.0, 0.0)) if self.pitch > 0 else ("front", (0.0, 0.0, -1.0))
        return np.array(way) * abs(self.pitch_t) / stop_lever(which)

    @cached_property
    def stop_on_yoke(self) -> np.ndarray:
        """A roll stop's force on the nose of the rear wall."""
        if self.stop != "roll":
            return np.zeros(3)
        y, z = L.polar(1.0, M.NOSE_A + 90.0)
        return -self.roll_t / M.ROLL_LEVER * np.array([0.0, y, z])

    def moment(self, at: np.ndarray) -> np.ndarray:
        return cross(self.foot - at, self.f)


@lru_cache
def stop_lever(which: str) -> float:
    kind, end = {"back": ("pitch", 1), "front": ("pitch", 0), "bent": ("flexion", 1), "straight": ("flexion", 0)}[which]
    touch, hard = L.limits(kind)[end]
    return M.plug_lever(abs(hard - touch), M.PLUG_PROUD_SHORT if which == "straight" else M.PLUG_PROUD,
                        M.STOP_FACE[which])


def held(pitch: float, flexion: float, force, **more) -> State:
    """The torques that hold a force of the floor."""
    s = State(pitch, flexion, tuple(force), 0.0, 0.0, 0.0)
    hip, knee = s.moment(np.array([0.0, L.ROLL_Y, 0.0])), s.moment(s.knee)
    return State(pitch, flexion, tuple(force), hip[0], s.moment(np.zeros(3))[1], knee[1], **more)


def _pushes(torque: float, most: float) -> list[State]:
    """In every pose and direction the hardest push of the floor that the drives still hold."""
    out = []
    swing, bend = ([touch for touch, _ in L.limits(kind)] for kind in ("pitch", "flexion"))
    for p, f in itertools.product((*swing, 0.0), (*bend, -25.0, 0.0, 20.0)):
        for lean, step in itertools.product((0.0, 0.5, 1.0), range(12)):
            if lean == 0.0 and step:
                continue
            slope, a = lean * GRIP, math.radians(30.0 * step)
            way = np.array([slope * math.cos(a), slope * math.sin(a), 1.0]) / math.hypot(1.0, slope)
            one = held(p, f, way)
            k = min(most, torque / max(abs(one.roll_t), abs(one.pitch_t), abs(one.knee_t), 1e-9))
            out.append(State(p, f, tuple(k * way), k * one.roll_t, k * one.pitch_t, k * one.knee_t))
        for knee in (torque, -torque):      # a drive against its own inertia: this loads the rod in every pose
            out.append(State(p, f, (0.0, 0.0, 0.0), 0.0, 0.0, knee))
    return out


@lru_cache
def states(case: str) -> tuple[State, ...]:
    if case == "foot":
        return tuple(held(0.0, 0.0, (x * FOOT_N[0], y * FOOT_N[1], FOOT_N[2]))
                     for x, y in itertools.product((1, -1), repeat=2))
    t = TORQUE[case] * 1000.0
    if case not in ("stop", "hard stop"):
        return tuple(_pushes(t, FLOOR[case]))
    out, nothing = [], (0.0, 0.0, 0.0)
    for kind in ("roll", "pitch", "flexion"):
        for n, (_, end) in enumerate(L.limits(kind)):
            pitch, flexion = (end if kind == "pitch" else 0.0), (end if kind == "flexion" else 0.0)
            push = t if n else -t           # toward the end of the range
            torques = (push if kind == k else 0.0 for k in ("roll", "pitch", "flexion"))
            out.append(State(pitch, flexion, nothing, *torques, stop=kind))
            s = State(pitch, flexion, nothing, 0.0, 0.0, 0.0)
            if kind == "roll":              # the floor pushes sideways on the foot, square to the leg
                way = np.array([0.0, 1.0, 0.0])
            else:
                arm = s.foot - (s.knee if kind == "flexion" else np.zeros(3))
                way = np.array([arm[2], 0.0, -arm[0]]) / np.linalg.norm(arm)
            one = held(pitch, flexion, way)
            size = push / {"roll": one.roll_t, "pitch": one.pitch_t, "flexion": one.knee_t}[kind]
            out.append(held(pitch, flexion, size * way, stop=kind, by_drive=False))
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
    cases: tuple[str, ...] = CASES


@dataclass(frozen=True)
class Row:
    place: Place
    worst: str                              # the case with the least margin
    value: float
    factors: dict[str, float]

    @property
    def margin(self) -> float:
        """Smallest factor compared with what is needed. Below 1 is a failure."""
        return min(f / (self.place.need or NEED)[c] for c, f in self.factors.items())


def of(material: str | Part) -> dict:
    material = getattr(material, "material", material)
    return {"limit": YIELD[material], "endures": ENDURES.get(material, 0.0)}


def shear_of(material: str) -> dict:
    return {"limit": SHEAR * YIELD[material], "endures": SHEAR * ENDURES.get(material, 0.0)}


def circle(d: float) -> float:
    return math.pi * d * d / 4


STATIC = tuple(c for c in CASES if c != "reversed")
# The static rating of a ball bearing says when its balls leave dents. After a run into a hard stop there may be some.
BEARING = {"need": {"peak": 1.5, "stall": 1.25, "foot": 1.5, "stop": 1.5, "hard stop": 0.0}, "cases": STATIC,
           "unit": "N"}


def rod_places() -> list[Place]:
    core = 4.773                            # mm, core of an M6
    euler = math.pi ** 2 * E_STEEL * math.pi * core ** 4 / 64 / L.ROD_L ** 2
    stay = {**NEED, "stall": 2.0}
    deep = {"crank": M.PIN_L / 2 - L.ROD_HALF, "link": M.LINK_PIN_L / 2 - L.ROD_HALF}
    def bend(s: State, end: str) -> float:
        return s.rod / 2 * (L.ROD_HALF + deep[end] / 2 - M.END["ball"] / 4) / (math.pi * M.PIN_D ** 3 / 32)

    return [
        Place("Rod ends", "static load rating", lambda s: s.rod, M.END["static_n"], unit="N", need=stay, cases=STATIC),
        Place("TR-L-403 rod stud", "buckling between the pins", lambda s: s.rod, euler, unit="N", need=stay,
              cases=STATIC),
        Place("TR-L-403 rod stud", "tension and pressure in the M6 thread", lambda s: s.rod / 20.1, **of(M.STEEL)),
        Place("Crank rod pin", "bending", lambda s: bend(s, "crank"), **of("dowel")),
        Place("Link rod pin", "bending", lambda s: bend(s, "link"), **of("dowel")),
        Place("TR-L-401, 402 crank", "pressure beside the pin",
              lambda s: CORE_SHARE * s.rod / (M.PIN_D * deep["crank"]), **of(M.HARD_ALU)),
        Place("TR-L-501, 502 link plates", "pressure beside the rod pin",
              lambda s: s.rod / 2 / (M.PIN_D * deep["link"]), **of(M.HARD_ALU)),
    ]


def crank_places() -> list[Place]:
    def arm(part: Part, start: float) -> Callable[[State], float]:
        cuts = [(x, section(part, x)) for x in np.arange(start, L.CRANK_R - 4.0, 2.0)]
        def stress(s: State) -> float:
            return max(CORE_SHARE * s.rod * ((L.CRANK_R - x) * c.far_y / c.i_y + 1 / c.area) for x, c in cuts)
        return stress
    def core(s: State) -> float:            # all torque of the bearing half passes these three dowels
        return CORE_SHARE * abs(s.knee_t) / (3 * M.CORE_PINS_R)
    face, support = L.KNEE_FACE + 5.0, L.BEARING_IN + M.BRG_W / 2
    return [
        Place("TR-L-401 crank, hub half", "bending of the arm", arm(M.crank_hub(), 12.0), **of(M.HARD_ALU)),
        Place("TR-L-402 crank, bearing half", "bending of the arm", arm(M.crank_bearing(), 12.0), **of(M.HARD_ALU)),
        Place("Crank core dowels", "shear", lambda s: core(s) / circle(4), **shear_of("dowel")),
        Place("TR-L-401, 402 crank", "pressure beside the core dowels", lambda s: core(s) / (4 * 5.0),
              **of(M.HARD_ALU)),
        Place("Crank bearing 6804", "static load rating", lambda s: s.rod * face / (face + support), C0_6804,
              **BEARING),
    ]


HUB_PIN_DEEP = 4.5                          # mm of each hub dowel that carry


def hub_places() -> list[Place]:
    out = []
    for name, label, part, pick in (("roll", "TR-L-201 rear wall", M.rear_wall(), lambda s: s.roll_t),
                                    ("pitch", "TR-L-302 upper link, inner plate", M.thigh_inner(), lambda s: s.pitch_t),
                                    ("knee", "TR-L-401 crank, hub half", M.crank_hub(), lambda s: s.knee_t)):
        def each(s: State, pick=pick) -> float:
            return abs(pick(s)) / (3 * M.HUB_CIRCLE)
        out += [Place(f"Hub dowels, {name}", "shear, if the screws hold nothing",
                      lambda s, each=each: each(s) / circle(3), **shear_of("dowel")),
                Place(label, "pressure beside the hub dowels",
                      lambda s, each=each: each(s) / (3 * HUB_PIN_DEEP), **of(part))]
    return out


FRAMES = {"lower_link": ("TR-L-501 to 503 lower link", M.HARD_ALU),
          "upper_link": ("TR-L-301, 302 upper link", M.HARD_ALU),
          "yoke": ("TR-L-201 to 205, 210 yoke", M.HARD_ALU)}
FRAME_RESULTS = Path(__file__).with_name("stress.json")


def frame_rows() -> list[Row]:
    """The three frames: stresses that `stress.py` has stored."""
    out = []
    stored = json.loads(FRAME_RESULTS.read_text()) if FRAME_RESULTS.exists() else {}
    for name, (part, material) in FRAMES.items():
        if name in stored:
            values = {c: r["mpa"] for c, r in stored[name]["cases"].items()}
            factors = {c: (ENDURES if c == "reversed" else YIELD)[material] / v for c, v in values.items()}
            worst = min(factors, key=lambda c: factors[c] / NEED[c])
            place = Place(part, "highest stress, finite elements", lambda s: 0.0, YIELD[material])
            out.append(Row(place, worst, values[worst], factors))
    return out


def tube_bend(outside: float, bore: float) -> float:
    """Stress in MPa that a bending moment of 1 N·mm makes in a tube."""
    return 32 * outside / (math.pi * (outside ** 4 - bore ** 4))


def link_places() -> list[Place]:
    arm = [(d, section(_turned_link(), d)) for d in np.arange(12.0, 22.0, 2.0)]
    reach = L.BEARING_IN + M.BRG_W / 2 - L.LINK_OUT[1] - M.LINK_T / 2          # from a bearing to the link plate
    return [
        Place("TR-L-501, 502 link plates", "bending of the crank arm",
              lambda s: max(s.rod / 2 * ((L.CRANK_R - d) * c.far_y / c.i_y + 1 / c.area) for d, c in arm),
              **of(M.HARD_ALU)),
        Place("Knee bearings 6804 MAX", "static load rating", knee_bearing, B.KNEE_C0, **BEARING),
        Place("TR-L-504 knee axle", "bending", lambda s: knee_bearing(s) * reach * tube_bend(M.AXLE_D, 12.0),
              **of(M.HARD_ALU)),
        Place("TR-L-501 to 503 lower link", "bending and twist halfway down, by hand", lower_link_by_hand,
              **of(M.HARD_ALU)),
        Place("TR-L-301, 302 upper link", "twist, in the rims beside the large bores, by hand", upper_link_by_hand,
              **of(M.HARD_ALU)),
        Place("M4 screws of the link core", "shear, if friction holds nothing", lambda s: core_screw(s) / M4_CORE,
              **shear_of("10.9 screw")),
        Place("Ankle bushing", "pressure, sideways load at one end", ankle_pressure, M.BUSH_MPA,
              cases=("peak", "stall", "foot")),
        Place("TR-L-602 sole carrier", "bending, load at one end of the sole", carrier_bend, **of(M.carrier()),
              cases=("peak", "stall", "foot", "reversed")),
    ]


@lru_cache
def _turned_link() -> Part:
    """A link plate turned so that its crank arm lies along x."""
    import cadquery as cq
    p = M.link_plate("outer")
    out = Part("arm", "arm", p.solid, material=p.material, process="mill")
    out.solid = cq.Workplane(obj=p.solid.val().rotate(cq.Vector(), cq.Vector(0, 0, 1), -(L.CRANK_A - L.SHANK_A)))
    return out


def knee_bearing(s: State) -> float:
    """The more loaded of the two: half of all forces in the leg plane, plus the couple that holds the lower link
    upright."""
    span = 2 * L.BEARING_IN + M.BRG_W
    side = s.moment(s.knee)
    couple = np.cross(np.array([0.0, 1.0, 0.0]), np.array([side[0], 0.0, side[2]])) / span
    joint = np.array([s.f[0], 0.0, s.f[2]]) + s.rod_on_link + s.stop_on_link
    radial = max(np.linalg.norm(joint / 2 + couple), np.linalg.norm(joint / 2 - couple))
    return max(radial, 0.6 * radial + 0.5 * abs(s.f[1]))


M4_CORE = 8.78                              # mm2, stressed section of an M4
# The screws along each of the two walls of the core
CORE_LINES = tuple([p for p in M.CORE_BOLTS if (p[1] > 0) == front] for front in (True, False))
WALLS_APART = M.LINK_REAR + M.LINK_FRONT - M.CORE_WALL                     # mm, middle to middle
PLATES_APART = 2 * L.ROD_HALF + M.LINK_T


def link_cut(s: State, x: float) -> tuple[float, float, float, float]:
    """What the lower link carries in a cut x mm below the knee: pull along it, bending in the leg plane, bending
    sideways, twist."""
    along = (s.foot + np.array([0, 0, L.SOLE_DROP + L.SOLE_R]) - s.knee) / L.SHANK_L
    m, out = s.moment(s.knee + x * along), np.array([0.0, 1.0, 0.0])
    return abs(float(s.f @ along)), abs(float(m @ out)), abs(float(m @ cross(out, along))), abs(float(m @ along))


@lru_cache
def link_section(x: float) -> tuple[float, float, float]:
    """Area and both section moduli of the lower link's closed box, its plates and core taken as one."""
    core, plate_ = section(M.link_core(), x), section(M.link_plate("outer"), x)
    area = core.area + 2 * plate_.area
    middle = (core.area * core.y + 2 * plate_.area * plate_.y) / area
    in_plane = core.i_y + core.area * (core.y - middle) ** 2 + 2 * (plate_.i_y + plate_.area * (plate_.y - middle) ** 2)
    sideways = core.i_z + 2 * (plate_.i_z + plate_.area * (PLATES_APART / 2) ** 2)
    return area, in_plane / max(M.LINK_REAR, M.LINK_FRONT), sideways / (PLATES_APART / 2 + M.LINK_T / 2)


def lower_link_by_hand(s: State) -> float:
    x = 84.0                                # between two screws
    pull, flat, side, twist = link_cut(s, x)
    area, w_flat, w_side = link_section(x)
    shear = twist / (2 * WALLS_APART * PLATES_APART * min(M.CORE_WALL, M.LINK_T))
    return math.hypot(pull / area + flat / w_flat + side / w_side, math.sqrt(3) * shear)


def core_screw(s: State) -> float:
    """Force in N along the link on the most loaded of the screws that make plates and core one box.

    A sideways bend pulls one plate up and the other down, a twist pushes both along the walls. The screws of one wall
    share it."""
    side, twist = abs(s.f[1]), link_cut(s, 0.0)[3]
    flow = side / PLATES_APART / 2 + twist / (2 * WALLS_APART * PLATES_APART)  # N per mm of one wall
    return max(flow * (max(x for x, _ in line) - min(x for x, _ in line)) / len(line) for line in CORE_LINES)


def upper_link_by_hand(s: State) -> float:
    """A sideways push on the foot twists the upper link: one plate is pushed forward, the other one back. Beside its
    large bore each plate is only two narrow rims, and they bend like the rungs of a ladder. As for round openings in
    steel beams (SCI P355), the bore counts as a rectangle 0.45 of its diameter long and 0.9 high. The other half of the
    stress comes from bending in the leg plane."""
    along = s.knee / np.linalg.norm(s.knee)
    m = s.moment(s.knee * L.AXIS_U / L.THIGH_L)
    shear = abs(float(m @ along)) / sum(L.THIGH_OUT)
    outer = M.thigh_outer().tagged("X4:hub")[0].d, M.X4.housing_screws.circle / 2 + M.DRIVE_RIM, L.PLATE
    inner = M.BRG_OUT, M.CRANK_RING, L.PLATE - M.LIP
    worst = 0.0
    for bore, edge, thick in (outer, inner):
        rim = edge - 0.45 * bore
        bend = shear / 2 * 0.225 * bore / (thick * rim ** 2 / 6)
        flat = abs(m[1]) / 2 / (2 * edge - rim) / (thick * rim)     # half of it per plate: push and pull in the rims
        worst = max(worst, bend + flat)
    return worst


def ankle_pressure(s: State) -> float:
    d, _, long = M.BUSH
    long = min(long, 2 * L.ROD_HALF - 0.4)
    return math.hypot(s.f[0], s.f[2]) / (d * long) + 6 * abs(s.f[1]) * (L.SOLE_DROP + L.SOLE_R) / (d * long ** 2)


def carrier_bend(s: State) -> float:
    """The floor touches only one round end of the sole, the load cell's button holds the middle."""
    c = section(M.carrier(), 0.0)
    return abs(s.f[2]) * L.SOLE_STRAIGHT / 2 * c.far_z / c.i_z


def stop_places() -> list[Place]:
    """Stops: the torque of one joint presses a block against its counterpart."""
    short = min(stop_lever(w) for w in M.BLOCKS)
    knocks = ("stop", "hard stop")
    def on(s: State, *kinds: str) -> float:
        t = {"roll": s.roll_t, "pitch": s.pitch_t, "flexion": s.knee_t}
        return max((abs(t[k]) for k in kinds if s.stop == k), default=0.0)
    def block(s: State) -> float:
        return on(s, "pitch", "flexion") / short
    def roll(s: State) -> float:
        return on(s, "roll") / M.ROLL_LEVER
    meet = M.BLOCK[0] * M.BLOCK[2] - circle(M.PLUG_ROOM_D)                     # mm² of the open face
    nose = 2 * M.NOSE_HALF                  # the wall alone, without the pad on it
    root = M.ROLL_LEVER - 24.0              # the hub's screws hold the wall out to here
    wall = 6.0 * nose ** 2 / 6
    return [
        Place("TR-L-303, 304 stop blocks", "pressure of metal on metal", lambda s: block(s) / meet,
              **of(M.stop_block()), cases=knocks),
        # the dowels have room in the inner plate, so the outer one has to carry it all
        Place("Stop block dowels", "shear at the outer plate, if the screws hold nothing",
              lambda s: block(s) / circle(4), **shear_of("dowel"), cases=knocks),
        Place("TR-L-301 upper link, outer plate", "pressure beside a stop dowel", lambda s: block(s) / (4 * L.PLATE),
              **of(M.thigh_outer()), cases=knocks),
        Place("TR-L-503 link core", "shear of the four M4 screws per side beside the knee stops",
              lambda s: on(s, "flexion") / short / 8 / M4_CORE, **shear_of("10.9 screw"), cases=knocks),
        Place("TR-L-201 rear wall", "bending of the stop nose", lambda s: roll(s) * root / wall, **of(M.rear_wall()),
              cases=knocks),
        Place("Roll stop dowels", "shear, if the screws hold nothing", lambda s: roll(s) / circle(4),
              **shear_of("dowel"), cases=knocks),
        Place("TR-L-102 roll plate", "pressure beside a stop dowel", lambda s: roll(s) / (4 * L.PLATE),
              **of(M.roll_plate()), cases=knocks),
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


DRIVE_BEARING = 5.0                         # mm behind a drive's mounting face, estimated
ARM_Y, PITCH_Y = L.ARM[1] + M.LIP + M.BRG_W / 2, L.PITCH_FACE - DRIVE_BEARING
FRONT_X, ROLL_X = L.BULKHEAD[0] + M.LIP + M.BRG_W / 2, L.ROLL_FACE - DRIVE_BEARING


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


def hip_screw(s: State) -> float:
    """Pull on one of the four M6 screws of the hip interface."""
    m = s.moment(np.array([0.0, L.SPINE[0], 5.0]))
    x, z = (max(p[k] for p in L.INTERFACE) - min(p[k] for p in L.INTERFACE) for k in (0, 1))
    return abs(m[0]) / (2 * z) + abs(m[2]) / (2 * x) + abs(s.f[1]) / 4


def yoke_places() -> list[Place]:
    # the maker's figure is what a drive's bearing may carry: a factor of 1 is enough
    drive = {"need": {"peak": 1.0, "stall": 0.0, "foot": 1.0, "stop": 1.0, "hard stop": 0.0}, "cases": STATIC,
             "unit": "N"}
    arm = [(y, section(M.outer_arm(), y, "y")) for y in (22.0, 25.0, 28.0, 31.0, 34.0)]
    wall = section(M.rear_wall(), 29.0)
    end = section(M.roll_plate(), -46.0)
    norm = np.linalg.norm
    def wall_bend(s: State) -> float:
        return abs(s.moment(np.array([0.0, L.ROLL_Y + 29.0, 0.0]))[0]) * wall.far_y / wall.i_y
    def plate_bend(s: State) -> float:
        return (abs(s.roll_t) + abs(at_front(s)[1][2]) * 46.0) * end.far_y / end.i_y
    journal = (L.ARM_GAP + 4.5) * tube_bend(M.JOURNAL_D, M.TRUNNION_BORE)
    return [
        Place("Outer arm bearing 6804", "static load rating", lambda s: norm(at_arm(s)[0]), C0_6804, **BEARING),
        Place("Pitch drive", "maker's radial load on its own bearing", lambda s: norm(at_arm(s)[1]), X4_RADIAL,
              **drive),
        Place("Front roll bearing 6804", "static load rating", lambda s: norm(at_front(s)[0]), C0_6804, **BEARING),
        Place("Roll drive", "maker's radial load on its own bearing", lambda s: norm(at_front(s)[1]), X4_RADIAL,
              **drive),
        Place("TR-L-210 outer arm", "bending, as if only the top plate held it",
              lambda s: norm(at_arm(s)[0]) * max(y * c.far_y / c.i_y for y, c in arm), **of(M.outer_arm())),
        Place("TR-L-208 trunnion", "bending of the journal", lambda s: norm(at_arm(s)[0]) * journal,
              **of(M.HARD_ALU)),
        Place("TR-L-201 rear wall", "bending beside the hub", wall_bend, **of(M.rear_wall())),
        Place("Dowels rear wall to drive plate", "shear, if the screws hold nothing",
              lambda s: rear_joint(s) / circle(3), **shear_of("dowel")),
        Place("TR-L-203 drive plate", "pressure beside these dowels", lambda s: rear_joint(s) / (3 * 6.0),
              **of(M.drive_plate())),
        Place("Dowels front wall to drive plate", "shear, if the screws hold nothing",
              lambda s: front_joint(s, M.FRONT_JOINT_PIN) / circle(3), **shear_of("dowel")),
        Place("Dowels roll plate to spine", "shear, if the screws hold nothing", lambda s: spine_joint(s) / circle(4),
              **shear_of("dowel")),
        Place("TR-L-102 roll plate", "pressure beside these dowels", lambda s: spine_joint(s) / (4 * L.PLATE),
              **of(M.roll_plate())),
        Place("TR-L-102 roll plate", "bending beside the spine", plate_bend, **of(M.roll_plate())),
        Place("M6 screws of the hip interface", "pull on one slot nut", hip_screw, 4000.0, unit="N", cases=STATIC),
    ]


@lru_cache
def places() -> tuple[Place, ...]:
    return tuple(rod_places() + crank_places() + hub_places() + link_places() + stop_places() + yoke_places())


@lru_cache
def rows() -> tuple[Row, ...]:
    out = []
    for p in places():
        factors, values = {}, {}
        for case in p.cases:
            limit = p.endures if case == "reversed" else p.limit
            if not limit:
                continue
            value = max(p.load(s) for s in states(case))
            if value > 1e-6:
                values[case], factors[case] = value, limit / value
        need = p.need or NEED
        worst = min(factors, key=lambda c: factors[c] / need[c] if need[c] else math.inf)
        out.append(Row(p, worst, values[worst], factors))
    return tuple(frame_rows() + out)


# --- screwed joints: do they slip? ------------------------------------------------------------------------------------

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
        holds = count * preload(size, t) * MU * radius / (TORQUE["peak"] * 1000)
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
                          ("knee", ("crank hub half", "hub"), 4)):
        on_circle(f"Hub of the {joint} drive", key, n, M.HUB_CIRCLE, "3 × 3 mm")
    y = (L.DRIVE_PLATE[0] + L.DRIVE_PLATE[1]) / 2
    middle = (y, sum(M.REAR_JOINT) / len(M.REAR_JOINT))
    def wall(s: State) -> float:
        return bolt_group([(y, z) for z in M.REAR_JOINT], s.f[[1, 2]], middle, s.moment(np.array([0.0, *middle]))[0])
    in_group("Rear wall to drive plate", ("rear wall", "drive plate"), len(M.REAR_JOINT), wall, "2 × 3 mm")
    in_group("Front wall to drive plate", ("front wall", "drive plate"), len(M.FRONT_JOINT),
             lambda s: front_joint(s, M.FRONT_JOINT), "2 × 3 mm")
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
    in_group("Lower link plates on their core", ("outer link plate", "core"), len(M.CORE_BOLTS), core_screw,
             "the countersinks")
    size, t = screw(("outer plate", "block back"))
    push = TORQUE["stop"] * 1000 / min(stop_lever(w) for w in M.BLOCKS)
    out.append(Grip(f"Stop block, for {TORQUE['stop']:g} N·m on a stop", f"1 × {size}, two faces", t,
                    2 * preload(size, t) * MU / push, "1 × 4 mm"))
    return out


# --- the rubber in the stops ------------------------------------------------------------------------------------------

URETHANE = 36.0                             # MPa, 90 to 95 Shore A squashed by 20 to 30 %. Two makers' tables: 33 to 40
KNEE_STOP_J = 1.25                          # J, what the review of the design expects one knee stop to take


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
    known here.

    The four plugs stand on their ends: a short cylinder between two plates, stiffer because its ends cannot slide. At
    the roll joint the piece of rod lies on its side: Lindley's formula for rubber rollers."""
    out, d = [], M.PLUG_D
    for joint, which, kind, end in (("Pitch, foot back", "back", "pitch", 1),
                                    ("Pitch, foot forward", "front", "pitch", 0),
                                    ("Knee bent", "bent", "flexion", 1), ("Knee straight", "straight", "flexion", 0)):
        touch, hard = L.limits(kind)[end]
        give, high = (M.PLUG_PROUD_SHORT, M.PLUG_L_SHORT) if which == "straight" else (M.PLUG_PROUD, M.PLUG_L)
        force = URETHANE * (1 + 2 * (d / (4 * high)) ** 2) * circle(d) / high * give
        out.append(Bumper(joint, hard, abs(hard - touch), give, high, force, force * stop_lever(which) / 1000,
                          force * give / 2000))
    for joint, end in (("Roll, foot outward", "out"), ("Roll, foot inward", "in")):
        (hard, early), give = M.roll_end(end), M.roll_proud(end)
        c, size = give / d, URETHANE * d * M.ROLL_ROD_L
        force, energy = size * (1.25 * c ** 1.5 + 50 * c ** 6), size * d * (0.5 * c ** 2.5 + 50 / 7 * c ** 7)
        out.append(Bumper(joint, hard, early, give, d, force, force * M.ROLL_LEVER / 1000, energy / 1000))
    return out


def bumper_table() -> str:
    head = "Stop", "Metal meets metal at", "Rubber touches", "Squashed by", "Force", "Torque", "Energy"
    return markdown(head, [(b.joint, f"{b.hard:g}°", f"{b.early:g}° earlier", f"{b.give:.2f} of {b.high:g} mm",
                            f"{b.force:.0f} N", f"{b.torque:.0f} N·m", f"{b.energy:.1f} J") for b in bumpers()])


# --- output -----------------------------------------------------------------------------------------------------------

def markdown(head: tuple[str, ...], lines: list[tuple]) -> str:
    out = ["| " + " | ".join(head) + " |", "| " + " | ".join("---" for _ in head) + " |"]
    return "\n".join(out + ["| " + " | ".join(str(c) for c in line) + " |" for line in lines])


def factor(r: Row, case: str) -> str:
    """The factor, and behind it in brackets what this row needs if that is not what the head of the column says."""
    if case not in r.factors:
        return ""
    f, need = r.factors[case], (r.place.need or NEED)[case]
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


def problems() -> list[str]:
    """What misses its factor."""
    out = [f"{r.place.part}, {r.place.what}: factor {f:.2f} at {c}, needed {(r.place.need or NEED)[c]:g}"
           for r in rows() for c, f in r.factors.items() if f < (r.place.need or NEED)[c]]
    return out + [f"{g.joint}: friction holds only {g.holds:.2f} of the peak load, and there are no dowels"
                  for g in grips() if g.holds < 1.0 and g.dowels == "none"]


if __name__ == "__main__":
    print(table(), grip_table(), bumper_table(), "\n".join(problems()) or "leg: strong enough in every row", sep="\n\n")
