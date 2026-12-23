"""What the bench can take, how exact it is, and the numbers that the test programs need.

    python -m cad.bench.calc            print all tables

Everything here is calculated, nothing is measured. An assumption stands next to the number it belongs to.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq
import numpy as np

from cad.common import frame as fr
from cad.common.assembly import Assembly
from cad.common.drives import DRIVES
from cad.common.fasteners import SOCKET, Bought, Screw
from cad.common.part import DENSITY, Part
from robot.definition import RPM, load

from . import model as m
from . import stiffness

G = 9.81
STEEL = 7.85e-6                         # kg/mm3, also used for bought brackets and nuts
FACTOR = 2.0                            # the bench must hold this many times the drives' peak torque
PEAK = {name: load()["drives"][name]["stall_torque"] for name in DRIVES}               # N·m, for seconds
HOLD = {name: load()["drives"][name]["continuous_torque_by_rpm"][0] for name in DRIVES}    # N·m, for good, at 0 rpm

# The maker's "moment of inertia", kg·m2. X4: data sheet of 8 Aug 2026, 0.000082 kg·m2, and catalog 2026, 0.82 kg·cm2,
# which is the same number. X6: motor table of 3 Sep 2026 and the 2D drawing ("rotor inertia"), 0.66 kg·cm2. Neither
# sheet says on which side of the gear it was taken.
ROTOR = {"X4": 0.82e-4, "X6": 0.66e-4}

CELL_N = 50 * G                         # rated load of the load cell
CELL_SAFE = 1.5                         # its safe overload, times rated (two makers' data sheets)
CELL_DEFLECTION = 0.35                  # mm at rated load. Makers name 0.08 to 0.6: assumed
CELL_ERROR = 0.0005                     # of full scale: non-linearity, hysteresis and repeatability together
CELL_DRIFT = 0.0005                     # of full scale for 10 K: zero drift, assumed from typical data sheets
BALL_FRICTION = (0.03, 0.10)            # PTFE-lined rod end, low and high estimate
# Maker's radial load (N), and the pitch circle of the crossed rollers (mm). The X4's bearing is an XRBT 305: a slim
# one of 30 × 41 × 5 by its name, so 35.5. The X6's is not named: 55 is estimated.
BEARING = {"X4": (1300.0, 35.5), "X6": (2000.0, 55.0)}
MU = 0.15                               # friction between dry aluminium faces under a screw joint
NUT_FACTOR = 0.2                        # preload = torque / (0.2 × diameter)
TIGHTEN = {"M3": 1.2, "M4": 2.8, "M6": 9.0, "M8": 20.0}         # N·m, class 8.8 or better, in metal
TIGHTEN_NYLON = 0.5                     # N·m, M3 on a nylon plate
# N·m, M6 where something softer than metal is clamped. Two makers allow 7 and 8 N·m in an insulator of this size.
TIGHTEN_M6 = {"insulator": 6.0, "polycarbonate": 2.0, "nylon": 2.5}
NYLON_LIMIT = {"X4": 15.0, "X6": 20.0}  # N·m that may be asked of a drive on its nylon plate
# MPa beside a pin in warm PA12, estimated: 48 MPa is its strength at room temperature
NYLON_BEARING = 20.0
NYLON_RELAXED = 0.5                     # part of the screw preload that is left in creeping nylon, estimated
SLOT_NUT_N = 4000.0                     # permitted pull on one M8 slot nut (lowest value found in a shop's table)
# bending strength of a 25 mm (1 inch) insulator: 400 inch-pounds for a make of this size
INSULATOR_NM = 45.0
ALUMINIUM_YIELD = 240.0                 # 6061-T6, MPa, minimum
NYLON_SCREW = (4.47, 5.03, 50.0, 69.0)  # M3: core and stress area (mm2); shear strength of PA66 damp and dry (MPa)
E_ALU, E_NYLON, G_ALU, G_NYLON = 69e3, 1.7e3, 26e3, 0.61e3      # MPa
# MPa, tensile modulus of printed TPU, Shore A 88 to 90 (BASF Ultrasint TPU01, data sheet V3.0)
E_RUBBER = 85.0
# mm between the two drive axes after the guide's way of lining them up, estimated
OFF_CENTRE = 0.2
AIR = 9.0                               # W/m2K, natural convection and radiation from a plate, assumed
K_ALU, K_NYLON, K_POLYESTER, K_PC = 167.0, 0.28, 0.3, 0.2       # W/mK, nylon and polyester assumed


def preload(size: str, torque: float | None = None) -> float:
    return (torque or TIGHTEN[size]) / (NUT_FACTOR * float(size[1:]) / 1000)


# --- masses and inertias from the model -------------------------------------------------------------------------------

def density(thing) -> float:
    """kg/mm3"""
    return DENSITY[thing.material] * 1e-6 if isinstance(thing, Part) else STEEL


def turning(a: Assembly, group: str = "back turns") -> tuple[float, float]:
    """Mass (kg) and inertia about the drive axis (kg·m2) of everything that turns, without the drive's own rotor."""
    mass = inertia = 0.0
    for item in a.items:
        if item.group != group:
            continue
        own = density(item.thing)
        weight = item.shape.Volume() * own
        centre = cq.Shape.centerOfMass(item.shape)
        about_centre = cq.Shape.matrixOfInertia(item.shape)[1][1] * own         # the drive axis runs along y
        mass += weight
        inertia += (about_centre + weight * (centre.x ** 2 + (centre.z - m.AXIS_H) ** 2)) * 1e-6
    return mass, inertia


@lru_cache
def inertias() -> dict[str, float]:
    """kg·m2 of what the tests add to a drive's output, screws included."""
    out = {}
    for name in DRIVES:
        a = Assembly(name)
        m.add_drive(a, "back", name)
        out[f"flange {name}"] = turning(a)[1]
        before = out[f"flange {name}"]
        if name == "X4":
            m.add_disc(a)
            out["disc with screws"] = turning(a)[1] - before
            b = Assembly("arm")
            m.add_drive(b, "back", name)
            m.add_arm(b, name)
            out["arm with screws"] = turning(b)[1] - before
    return out


def disc_formula() -> tuple[float, float]:
    """Mass of the bare disc and its inertia from m (D² + d²) / 8, the way a builder checks it.

    The six holes take 0.03 % off."""
    disc = m.disc()
    mass = disc.mass_kg
    return mass, mass * (m.DISC_D ** 2 + (m.SPIGOT_D + 0.3) ** 2) / 8 * 1e-6


def bench_mass(drive: str = "X4") -> dict[str, float]:
    """kg. Light on purpose: that is the safe side for tipping."""
    parts = m.modules()
    out = {"profiles": 0.0, "brackets, screws, nuts, insulators": 0.0}
    for item in (i for name in ("frame", "back station", "front station") for i in parts[name].items):
        kind = item.thing.id
        if kind.startswith("PROFILE"):
            width, height, length = (int(x) for x in kind.split("-")[2].split("x"))
            out["profiles"] += fr.PROFILES[width, height]["kg_per_m"] * length / 1000
        else:
            light = 0.35 if kind.startswith(("BRACKET", "INSULATOR")) else 1.0      # die-cast aluminium, polyester
            out["brackets, screws, nuts, insulators"] += item.shape.Volume() * STEEL * light
    out["hood"] = sum(item.shape.Volume() * density(item.thing) for item in parts["hood"].items)
    out[f"{drive} with plate and flange"] = DRIVES[drive].mass + sum(
        item.shape.Volume() * density(item.thing) for item in parts[f"{drive} under test"].items
        if item.name != "back drive")
    return out


# --- the tables -------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Row:
    what: str
    load: str
    value: float
    limit: float
    unit: str
    needed: float = 1.0                 # the factor this row must reach
    note: str = ""

    @property
    def factor(self) -> float:
        return self.limit / self.value

    @property
    def ok(self) -> bool:
        return self.factor >= self.needed


def force(drive: str) -> float:
    return PEAK[drive] / m.ARM[drive] * 1000


def strength() -> list[Row]:
    """Each part at the peak torque of its drive. The needed factor is 2, except where friction and pins share the
    load, and at the drive's bearing, which has the maker's own margin."""
    rows = []
    for name in DRIVES:
        peak, f = PEAK[name], force(name)
        case = f"{name}, {peak:g} N·m"
        rows.append(Row("Load cell, rated load", case, f, CELL_N, "N", 1.0, "for a true reading"))
        rows.append(Row("Load cell, safe overload", case, f, CELL_SAFE * CELL_N, "N", FACTOR, "for survival"))
        offset = m.HOUSING_Y + m.W8 + m.BALL / 2
        rows.append(Row("Drive's output bearing, locked arm", case, on_bearing(name, f, offset), BEARING[name][0], "N",
                        1.2, "maker's radial load; side force and tilting together"))
        size, _, _ = m.HUB_SCREW[name]
        ring = DRIVES[name].hub_screws
        grip = len(ring.angles) * preload(size) * MU * ring.circle / 2000
        if DRIVES[name].hub_pins:
            pins = DRIVES[name].hub_pins
            left = max(0.0, FACTOR * peak - grip) / (pins.circle / 2000) / len(pins.angles) / (pins.d * pins.depth)
            rows.append(Row("Pins in the drive's output", f"{name}, {FACTOR * peak:g} N·m less friction", left,
                            1.4 * ALUMINIUM_YIELD, "MPa", 1.0, "pressure in the hub, taken as 6061 aluminium"))
        else:
            rows.append(Row("Flange on the output, friction", case, peak, grip, "N·m", FACTOR,
                            f"{len(ring.angles)} × {size}"))
        ring = DRIVES[name].housing_screws
        grip = len(ring.angles) * preload("M3") * MU * ring.circle / 2000
        rows.append(Row("Housing on its plate, friction alone", case, peak, grip, "N·m", 1.0,
                        "two pins share the load above it"))
        pins = DRIVES[name].housing_pins
        face = pins.d * (pins.depth if pins.post else m.DOWEL_L - m.PLATE_T - m.DOWEL_PROUD)
        left = max(0.0, FACTOR * peak - grip) / (pins.circle / 2000) / len(pins.angles) / face
        rows.append(Row("Pins between housing and plate", f"{name}, {FACTOR * peak:g} N·m less friction", left,
                        1.4 * ALUMINIUM_YIELD, "MPa", 1.0,
                        "pressure in the plate" if pins.post else "pressure in the housing, taken as aluminium"))
    side = coupling_side_force(OFF_CENTRE)
    rows.append(Row("Drive's output bearing, coupling", f"X4, axes {OFF_CENTRE:g} mm apart",
                    on_bearing("X4", side, m.FACE_Z + m.PIN_L / 2),
                    BEARING["X4"][0], "N", FACTOR, "side force of the rubber disc"))
    peak, f = PEAK["X6"], force("X6")
    case = f"X6, {peak:g} N·m"
    rows.append(Row("Arm, disc or ring on the flange, friction", case, peak,
                    6 * preload("M6") * MU * m.FACE_CIRCLE / 2000, "N·m", FACTOR, "6 × M6"))
    rows.append(Row("Lever arm, bending beside the hub", case, f * (m.ARM["X6"] - 42) / (m.ARM_T * 66.0 ** 2 / 6),
                    ALUMINIUM_YIELD, "MPa", FACTOR))
    rows.append(Row("Arm screw in the upper rod end, bending", case, f * (m.BALL / 2 + m.W8) * 32 / (math.pi * 8 ** 3),
                    900.0, "MPa", FACTOR, "ground shoulder, class 12.9"))
    rows.append(Row("Rod end", case, f, fr.ROD_END["M8"]["static_n"], "N", FACTOR,
                    "lowest static load found for this size"))
    side = insulator_force(peak, f)
    rows.append(Row("Insulator, bending", case, side * fr.INSULATOR_HEIGHT / 2000, INSULATOR_NM, "N·m", FACTOR,
                    "plate and post hold both ends; full height would be twice this"))
    rows.append(Row("Lower rod end on the rail, friction", case, f, preload("M8") * MU, "N", FACTOR,
                    "one M8 screw in the slot"))
    lift = post_bracket(peak)
    rows.append(Row("Slot nut under a post", case, lift, SLOT_NUT_N, "N", FACTOR, "two brackets on each post"))
    for name, limit in NYLON_LIMIT.items():
        screws, pins = DRIVES[name].housing_screws, DRIVES[name].housing_pins
        grip = len(screws.angles) * preload("M3", TIGHTEN_NYLON) * NYLON_RELAXED * MU * screws.circle / 2000
        held = NYLON_BEARING * len(pins.angles) * pins.d * (pins.depth if pins.post else m.PLATE_T) * pins.circle / 2000
        rows.append(Row("Housing on its nylon plate, screws and pins", f"{name}, {limit:g} N·m", limit, grip + held,
                        "N·m", 1.5, "warm and crept: screws and pins together"))
    rail = f * (m.ARM["X6"] - m.POST_X) / 1000 / 8.3e-6 / 1e6
    rows.append(Row("Back rail, bending", case, rail, 160.0, "MPa", FACTOR,
                    "section 80 × 40 lying flat, soft profile alloy"))
    return rows


def on_bearing(drive: str, side: float, offset: float) -> float:
    """N on the drive's crossed roller bearing from a side force this far in front of the mounting face (mm).

    The force tilts the output too: that counts as a pair of radial forces on the roller circle, 5 mm behind the face
    (estimated)."""
    return side + 2 * side * (offset + 5.0) / BEARING[drive][1]


def insulator_force(torque: float, load_line: float) -> float:
    """N across one of the four insulators, in the worst corner: the torque's share and a quarter of the load line."""
    share = torque * 1000 / (4 * m.RIM * math.sqrt(2))
    along = load_line / 4
    return math.hypot(share / math.sqrt(2), share / math.sqrt(2) + along)


def post_bracket(torque: float) -> float:
    """N on one slot nut: the posts pull up and down as a couple, and each post also bends."""
    # half the torque goes as up and down forces, half as bending
    couple = torque * 1000 / 2 / (2 * m.POST_X)
    bend = torque * 1000 / 4 / (2 * (20 + fr.BRACKET_HOLE))
    return couple / 2 + bend


def uncertainty(drive: str, torque: float) -> dict[str, float]:
    """Error of the torque reading in N·m, one term at a time, and their root sum of squares."""
    lever = m.ARM[drive] / 1000
    friction = BALL_FRICTION[1] * torque / lever * fr.ROD_END["M8"]["ball_d"] / 2000
    terms = {
        "load cell, 0.05 % of its range": CELL_ERROR * CELL_N * lever,
        "its zero, 10 K warmer than when it was zeroed": CELL_DRIFT * CELL_N * lever,
        "calibration with known weights, 0.2 %": 0.002 * torque,
        "lever length, 0.07 mm": 0.07 / m.ARM[drive] * torque,
        "load line 2° out of square": (1 - math.cos(math.radians(2))) * torque,
        "weight of the arm, corrected to 5 %": 0.05 * weight_offset(drive),
        "friction in the upper rod end": friction,
    }
    terms["all together, one reading"] = math.sqrt(sum(v * v for v in terms.values()))
    kept = {k: v for k, v in terms.items() if k != "all together, one reading"}
    # what is left after averaging loading and unloading: estimated
    kept["friction in the upper rod end"] = friction / 4
    terms["all together, mean of loading and unloading"] = math.sqrt(sum(v * v for v in kept.values()))
    return terms


@lru_cache
def weight_offset(drive: str) -> float:
    """N·m that the arm's own weight and half of the load line put on the output when the arm lies level."""
    a = Assembly("arm")
    m.add_drive(a, "back", drive)
    m.add_arm(a, drive)
    total = 0.0
    for item in a.items:
        if item.group == "back turns":
            total += item.shape.Volume() * density(item.thing) * cq.Shape.centerOfMass(item.shape).x * 1e-3
        elif item.group == "load line" and cq.Shape.centerOfMass(item.shape).z > (m.AXIS_H - 20) / 2:
            total += item.shape.Volume() * STEEL * m.ARM[drive] * 1e-3
        elif item.name == "load cell":
            total += item.shape.Volume() * STEEL / 2 * m.ARM[drive] * 1e-3
    return total * G


# --- How a rotor's inertia comes out of two runs ----------------------------------------------------------------------

def candidates() -> list[tuple[str, float]]:
    """What the rotor may weigh in at the output, kg·m2: the maker's figure times the gear ratio squared, and for the X4
    a tenth of it as well.

    The December 2026 review gives both readings, because the maker mixes up units elsewhere. The bench decides."""
    drives = load()["drives"]
    at_output = {name: ROTOR[name] * drives[name]["gear_ratio"] ** 2 for name in ROTOR}
    return [("X4, a tenth of the maker's figure", at_output["X4"] / 10), ("X4, maker's figure", at_output["X4"]),
            ("X6, maker's figure", at_output["X6"])]


def inertia_test(rotor: float, drive: str = "X4", torque: float = 3.0, speed_rpm: float = 60.0,
                 error: float = 0.01) -> dict[str, float]:
    """Two runs with the same torque. error: relative error of each acceleration."""
    flange = inertias()[f"flange {drive}"]
    disc = inertias()["disc with screws"]
    alone, loaded = rotor + flange, rotor + flange + disc
    gain = loaded / disc                # how much an error of the accelerations grows
    return {"a1": torque / alone, "a2": torque / loaded, "t1": speed_rpm * RPM * alone / torque,
            "t2": speed_rpm * RPM * loaded / torque,
            "gain": gain, "error": math.hypot(gain * error * math.sqrt(2), disc_error())}


def disc_error(mass_g: float = 10.0, diameter: float = 0.2, uneven: float = 0.003) -> float:
    """Relative: scale ±10 g, calipers ±0.2 mm, and a plate whose thickness changes from the middle to the edge."""
    mass, _ = disc_formula()
    return math.sqrt((mass_g / 1000 / mass) ** 2 + (2 * diameter / m.DISC_D) ** 2 + uneven ** 2)


def energy(rotor: float, drive: str, rpm: float) -> float:
    return 0.5 * (rotor + inertias()[f"flange {drive}"] + inertias()["disc with screws"]) * (rpm * RPM) ** 2


# --- Tipping ----------------------------------------------------------------------------------------------------------

def tipping(torque: float = 60.0, drive: str = "X6") -> dict[str, float]:
    """Only a drive that speeds something up pushes against the table. In all other tests the forces stay inside."""
    half = m.RAIL[2] / 2 + m.SIDE[0]
    weight = sum(bench_mass(drive).values()) * G
    holds = weight * half / 1000
    # from the edge it would tip over to the clamp on the other side
    lever = (2 * half - m.SIDE[0] / 2) / 1000
    return {"mass": weight / G, "restoring": holds, "free": holds / FACTOR,
            "clamp": max(0.0, FACTOR * torque - holds) / lever}


# --- Heat -------------------------------------------------------------------------------------------------------------

def heat_paths() -> dict[str, float]:
    """W/K away from the drive by each path."""
    out = {}
    for name in DRIVES:
        # The face under the drive gives no heat to the air.
        area = (m.drive_plate(name).solid.val().Area() - math.pi / 4
                * (DRIVES[name].body_d ** 2 - DRIVES[name].hub_d ** 2)) * 1e-6
        out[f"aluminium plate {name}"] = AIR * area * fin(K_ALU, name)
        out[f"nylon plate {name}"] = AIR * area * fin(K_NYLON, name)
    gap = (fr.INSULATOR_HEIGHT - 2 * fr.INSULATOR_THREAD) / 1000
    # 0.6: the screws cover part of the section
    out["four insulators"] = 4 * K_POLYESTER * math.pi / 4 * 0.022 ** 2 / gap * 0.6
    return out


def fin(conductivity: float, name: str) -> float:
    """How well the plate works as a cooling fin: 1 if all of it were as warm as the drive's foot.

    Taken as a round plate."""
    from scipy.special import i0, i1, k0, k1

    inner, outer = DRIVES[name].body_d / 2000, m.PLATE_W / 1000 / math.sqrt(math.pi)
    k = math.sqrt(2 * AIR / (conductivity * m.PLATE_T / 1000))
    top = k1(k * inner) * i1(k * outer) - i1(k * inner) * k1(k * outer)
    low = i0(k * inner) * k1(k * outer) + k0(k * inner) * i1(k * outer)
    return 2 * inner / (k * (outer ** 2 - inner ** 2)) * top / low


def hood_air(watts: float) -> float:
    """K that the air under the hood gets warmer, vents not counted."""
    walls = ((m.front_wall(), 1), (m.front_wall(True), 1), (m.side_wall(), 2), (m.top_wall(), 1))
    area = sum(p.solid.val().Volume() / m.PC * 1e-6 * n for p, n in walls)
    passes = 1 / (1 / 8 + m.PC / 1000 / K_PC + 1 / 8)
    return watts / (passes * area)


def copper_loss(drive: str, torque: float, warm: float = 1.3) -> float:
    """W in the windings. warm: copper at about 100 °C against 20 °C."""
    data = load()["drives"][drive]
    amps = torque / data["torque_per_phase_arms"]
    return 1.5 * data["line_resistance"] * amps ** 2 * warm


# --- Coupling ---------------------------------------------------------------------------------------------------------

def shear_torque() -> tuple[float, float]:
    """N·m at which the three nylon screws break: damp and warm, dry and cool."""
    core, stress, damp, dry = NYLON_SCREW
    r = m.FACE_CIRCLE / 2000
    return 3 * core * damp * r, 3 * stress * dry * r


def rubber_pressure(torque: float) -> float:
    return torque * 1000 / 3 / (m.FACE_CIRCLE / 2) / (10.0 * m.PAD_T)


def coupling_side_force(offset: float) -> float:
    """N that the rubber disc puts on both flanges when their axes are `offset` mm apart.

    Three of the six bridges between neighbouring pins carry the torque. Each is taken as a rubber block as wide as
    1.4 pins."""
    # the pins stand 60° apart, so their distance is the circle's radius
    bridge = m.FACE_CIRCLE / 2 - 10.4
    return 1.5 * E_RUBBER * 14.0 * m.PAD_T / bridge * offset


# --- Stiffness and delay ----------------------------------------------------------------------------------------------

LOCKED = {"X4, 110 mm lever": ("X4", 110.0), "X4, 180 mm lever": ("X4", 180.0), "X6, 180 mm lever": ("X6", 180.0)}


def line_stiffness(lever: float, insulator: float = 2.0e4) -> dict[str, float]:
    """N·m/rad of each thing that gives way when the output presses on the load cell.

    The mount comes from a plane beam model of rail, posts and insulators. insulator: N/mm across one insulator with its
    screws, estimated. The slot joints are taken as rigid, so the real bench is softer.
    """
    torque = 1000.0                                         # N·mm, and the load-line force that balances it
    movement = _frame_twist(torque, torque / lever, lever, insulator)
    cell = CELL_N / CELL_DEFLECTION                         # N/mm
    i_arm = m.ARM_T * 45.0 ** 3 / 12
    out = {"mount: insulators, posts, rail": torque / movement / 1000, "load cell": cell * lever ** 2 / 1000,
           "lever arm": 3 * E_ALU * i_arm / (lever - 35) ** 3 * lever ** 2 / 1000}
    out["all together"] = 1 / sum(1 / k for k in out.values())
    return out


def _frame_twist(torque: float, pull: float, lever: float, k: float) -> float:
    """rad. Nodes: the rail, then both posts. Unknowns at each node: x, z, rotation."""
    xs = [-m.RAIL[2] / 2, -m.POST_X, m.POST_X, lever, m.RAIL[2] / 2]
    nodes = [(x, -20.0) for x in xs]
    rail = [(i, i + 1, 3000.0 / 2.7, fr.PROFILES[80, 40]["i_weak"] * 1e4) for i in range(4)]
    beams = list(rail)
    grips = []
    area, i_post = 1500.0 / 2.7, fr.PROFILES[40, 40]["i_weak"] * 1e4
    for foot in (1, 2):
        last = foot
        for z in (m.AXIS_H - m.RIM, m.AXIS_H + m.RIM):
            nodes.append((nodes[foot][0], z))
            beams.append((last, len(nodes) - 1, area, i_post))
            last = len(nodes) - 1
            grips.append(last)
    n = 3 * len(nodes) + 3              # the plate is one stiff body more: x, z, rotation at the drive axis
    stiff = np.zeros((n, n))
    for a, b, section, inertia in beams:
        (xa, za), (xb, zb) = nodes[a], nodes[b]
        length = math.hypot(xb - xa, zb - za)
        c, s = (xb - xa) / length, (zb - za) / length
        ea, ei = E_ALU * section / length, E_ALU * inertia / length ** 3
        local = np.array([[ea, 0, 0, -ea, 0, 0], [0, 12 * ei, 6 * ei * length, 0, -12 * ei, 6 * ei * length],
                          [0, 6 * ei * length, 4 * ei * length ** 2, 0, -6 * ei * length, 2 * ei * length ** 2],
                          [-ea, 0, 0, ea, 0, 0], [0, -12 * ei, -6 * ei * length, 0, 12 * ei, -6 * ei * length],
                          [0, 6 * ei * length, 2 * ei * length ** 2, 0, -6 * ei * length, 4 * ei * length ** 2]])
        turn = np.zeros((6, 6))
        for o in (0, 3):
            turn[o:o + 3, o:o + 3] = [[c, s, 0], [-s, c, 0], [0, 0, 1]]
        where = [3 * a, 3 * a + 1, 3 * a + 2, 3 * b, 3 * b + 1, 3 * b + 2]
        stiff[np.ix_(where, where)] += turn.T @ local @ turn
    plate = n - 3
    for g in grips:                     # an insulator ties the post to the plate in x and z
        dx, dz = nodes[g][0], nodes[g][1] - m.AXIS_H
        for axis, arm_ in ((0, -dz), (1, dx)):
            row = np.zeros(n)
            row[3 * g + axis], row[plate + axis], row[plate + 2] = -1.0, 1.0, arm_
            stiff += k * np.outer(row, row)
    loads = np.zeros(n)
    # The drive turns the arm one way and its own housing the other way. The load line holds the arm: it pulls the
    # housing down, the rail up.
    loads[plate + 2] -= torque
    loads[plate + 1] -= pull
    loads[3 * 3 + 1] += pull
    fixed = [0, 1, 3 * 4 + 1]           # the ends of the rail rest on the side members
    free = [i for i in range(n) if i not in fixed]
    moved = np.zeros(n)
    moved[free] = np.linalg.solve(stiff[np.ix_(free, free)], loads[free])
    # What the arm sees: the turn of the housing plus the way the anchor gives, over the lever.
    return abs(moved[plate + 2]) + abs(moved[plate + 1] - moved[3 * 3 + 1]) / lever


def line_frequency(drive: str, rotor: float, lever: float) -> tuple[float, float]:
    """Hz of the rotor swinging against the load line, and ms until the load cell sees 10 % of a torque step."""
    inertia = rotor + inertias()[f"flange {drive}"] + inertias()["arm with screws"]
    omega = math.sqrt(line_stiffness(lever)["all together"] / inertia)
    return omega / math.tau, math.acos(0.9) / omega * 1000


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
    by_feel = "until the washer stops turning, then a quarter turn"
    return table(("Screw", "Where", "Hex key", "Tighten to"), [
        ("M3", "drive to its aluminium plate, flange to the X4", key("M3"), f"{TIGHTEN['M3']:g} N·m"),
        ("M3", "drive to a nylon plate", key("M3"), f"{TIGHTEN_NYLON:g} N·m"),
        ("M3, nylon", "shear screws of the coupling", key("M3"), "by hand, until the head just touches"),
        ("M4", "flange to the X6", key("M4"), f"{TIGHTEN['M4']:g} N·m"),
        ("M4", "hood, stop button, guard switch: plastic", key("M4"), by_feel),
        ("M6", "arm, disc and coupling pins on a flange, earth screw", key("M6"), f"{TIGHTEN['M6']:g} N·m"),
        ("M6", "aluminium drive plate to the insulators", key("M6"), f"{TIGHTEN_M6['insulator']:g} N·m"),
        ("M6", "nylon drive plate to the insulators", key("M6"), f"{TIGHTEN_M6['nylon']:g} N·m"),
        ("M6", "polycarbonate plate to a slot nut", key("M6"), f"{TIGHTEN_M6['polycarbonate']:g} N·m"),
        ("Shoulder screw, thread M6", "arm to the upper rod end", "4 mm", f"{TIGHTEN['M6']:g} N·m"),
        ("M8", "corner brackets, lower rod end", key("M8"), f"{TIGHTEN['M8']:g} N·m"),
    ])


def constants() -> dict:
    """What a test program must know about the bench. Written to cad/bench/constants.json by the build. SI units."""
    mass, formula = disc_formula()
    inertia = inertias()
    return {
        "note": "Calculated from the CAD model by cad/bench/calc.py, not measured. "
                "Units: m, kg, kg m2, N, N m, N m/rad.",
        "lever": {name: length / 1000 for name, length in m.ARM.items()},
        "arm_weight_torque": {name: round(weight_offset(name), 3) for name in m.ARM},
        "inertia": {key.replace(" ", "_"): float(f"{value:.4g}") for key, value in inertia.items()},
        "disc": {"mass": round(mass, 3), "outer_diameter": m.DISC_D / 1000, "bore": round((m.SPIGOT_D + 0.3) / 1000, 5),
                 "inertia": float(f"{formula:.4g}")},
        "load_cell": {"rated_load": round(CELL_N, 1), "rated_output_mv_per_v": 2.0, "safe_overload": CELL_SAFE},
        "load_line_stiffness": {name: float(round(line_stiffness(lever)["all together"], -2)) for name,
                                (_, lever) in LOCKED.items()},
        "shear_ring_breaks_at": [round(x, 1) for x in shear_torque()],
    }


def report() -> str:
    """All tables in Markdown. cad/bench/README.md carries this text between two markers."""
    out = ["**Forces and strength at the drives' peak torque**", ""]
    out.append(table(("What", "Load case", "Value", "Limit", "Factor", "Needed", "Note"),
                     [(r.what, r.load, f"{number(r.value)} {r.unit}", f"{number(r.limit)} {r.unit}",
                       f"{min(r.factor, 99):.1f}", f"{r.needed:g}", r.note)
                      for r in strength()]))
    out += ["", "**Error of the torque reading** (N·m)", ""]
    cases = [("X4", 8.5), ("X4", 36.0), ("X6", 12.0), ("X6", 60.0)]
    columns = [uncertainty(*c) for c in cases]
    out.append(table(("Source",) + tuple(f"{d} at {t:g} N·m" for d, t in cases),
                     [(key,) + tuple(f"{c[key]:.3f}" for c in columns) for key in columns[0]]))
    out.append("")
    out.append("One reading is good to " + ", ".join(
        f"{100 * c['all together, one reading'] / t:.1f} % ({d}, {t:g} N·m)" for (d, t), c in zip(cases, columns))
        + ". The mean of loading and unloading is good to " + ", ".join(
        f"{100 * c['all together, mean of loading and unloading'] / t:.1f} %" for (d, t), c in zip(cases, columns))
        + ".")
    out += ["", "**Known inertia and what the test makes of it**", ""]
    mass, formula = disc_formula()
    inertia = inertias()
    out.append(table(("Turning part", "Inertia (kg·m²)"), [(k, f"{v:.6f}") for k, v in inertia.items()]
                     + [(f"bare disc, {mass:.3f} kg, by m (D² + d²) / 8",
                         f"{formula:.4f} ± {100 * disc_error():.1f} %")]))
    out.append("")
    rows = []
    for name, rotor in candidates():
        drive = name[:2]
        r = inertia_test(rotor, drive)
        rows.append((name, f"{rotor:.4f}", f"{r['a1']:.0f}", f"{r['a2']:.0f}",
                     f"{1000 * r['t1']:.0f} and {1000 * r['t2']:.0f}", f"× {r['gain']:.1f}",
                     f"{100 * r['error']:.1f} %"))
    out.append(table(("Rotor", "Inertia at the output (kg·m²)", "rad/s² without disc", "with disc", "ms to 60 rpm",
                      "Errors of the accelerations count", "Error of the result"), rows))
    out += ["", "Both runs with 3 N·m, each acceleration known to 1 %. The maker's figure for the X4 can be read in "
            "two ways, as it stands or as a tenth of it. This test decides."]
    out += ["", "**Tipping**", ""]
    tip = tipping()
    out.append(f"The bench weighs about {tip['mass']:.0f} kg with one X6 and the hood. Only a drive that speeds up the "
               f"disc pushes against the table. The weight holds {tip['restoring']:.0f} N·m, so {tip['free']:.0f} N·m "
               f"may be used without clamps at a factor of 2. For {PEAK['X6']:g} N·m each side member needs a clamp "
               f"that holds {tip['clamp']:.0f} N or more, factor 2 included.")
    out += ["", "**Energy in the disc**", ""]
    out.append(table(("Drive and speed", "Energy (J)"), [(f"{n} at {rpm:g} rpm", f"{energy(rotor, n[:2], rpm):.1f}")
                     for n, rotor in candidates() for rpm in ((83, 111) if n.startswith("X4") else (153, 176))]))
    out += ["", "**Heat**", ""]
    out.append(table(("Path away from the drive", "W/K"), [(k, f"{v:.2f}") for k, v in heat_paths().items()]))
    out.append("")
    both = copper_loss("X4", HOLD["X4"]) * 2
    out.append(f"Assumed: every square metre of plate gives {AIR:g} W to the air for each degree that it is warmer. "
               f"Copper loss when warm: X4 at {HOLD['X4']:g} N·m {copper_loss('X4', HOLD['X4']):.0f} W, "
               f"X6 at {HOLD['X6']:g} N·m {copper_loss('X6', HOLD['X6']):.0f} W. "
               f"Two X4 together warm the air under the hood by about {hood_air(both):.0f} K, vents not counted.")
    out += ["", "**Coupling**", ""]
    low, high = shear_torque()
    out.append(f"The three nylon screws break between {low:.0f} and {high:.0f} N·m. At {HOLD['X4']:g} N·m they carry "
               f"{100 * HOLD['X4'] / low:.0f} % of the lower value. The rubber disc sees "
               f"{rubber_pressure(high):.1f} MPa at the upper value. It pushes both drives sideways with about "
               f"{coupling_side_force(0.1):.0f} N for every 0.1 mm between their axes.")
    out += ["", "**Stiffness of the drive plates** (kN·m/rad), solved with finite elements", ""]
    plates = stiffness.stored()
    out.append(table(("Plate", "Turning about the drive axis", "Tilting across it"),
                     [(f"{name}, {what}", f"{plates[name][what]['axis'] / 1000:,.0f}",
                       f"{plates[name][what]['tilt'] / 1000:.1f}")
                      for name in DRIVES for what in stiffness.MATERIAL]))
    out += ["", "**Stiffness of the locked arm, and how it delays the reading**", ""]
    parts = [line_stiffness(lever) for _, lever in LOCKED.values()]
    out.append(table(("Part of the load path (kN·m/rad)", *LOCKED),
                     [(w, *(f"{p[w] / 1000:.0f}" for p in parts)) for w in parts[0]]))
    out.append("")
    rows = []
    for name, rotor in candidates():
        for case, (drive, lever) in LOCKED.items():
            if drive == name[:2]:
                hertz, late = line_frequency(drive, rotor, lever)
                rows.append((name, f"{lever:g} mm", f"{hertz:.0f}", f"{late:.2f}"))
    out.append(table(("Rotor on the locked arm", "Lever", "Swings at (Hz)",
                      "10 % of a step reaches the cell after (ms)"), rows))
    return "\n".join(out)


if __name__ == "__main__":
    print(report())
