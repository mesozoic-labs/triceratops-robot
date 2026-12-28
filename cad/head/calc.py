# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Masses, forces and settings of the head and its stand. All of it is calculated, nothing was measured.

    python -m cad.head.calc             print all tables

What the drawn parts weigh stands in masses.json, group by group. cad.head.build writes that file, so these tables need no
CAD kernel. What the joints have to give stands in robot/expression.yaml. An assumption stands next to the number that it
belongs to.
"""

from __future__ import annotations

import json
import math
import textwrap
from functools import lru_cache
from pathlib import Path

import numpy as np

from cad.body.room import head_positions

from . import layout as L
from .bought import BALANCE_SPRING, BEARINGS, DISC, JAW_SPRING, SERVO, SHOULDER, disc_force, disc_pressed

HERE = Path(__file__).parent
G = 9.81
NUT_PITCH = 0.5                         # mm that a turn of an M3 screw closes a clutch
KG = 1.0 / G                            # what a luggage scale shows for one newton

# --- Assumptions ------------------------------------------------------------------------------------------------------
# The skin is drawn after this. What it may weigh stands in robot/expression.yaml. The lower jaw's part hangs on the jaw. The
# center of mass comes from the project's anatomical meshes.
JAW_SKIN = 0.06                         # kg of it
SKIN = {"neck_roll": (L.SPEC["parts"]["head_skin"]["kg"] - JAW_SKIN, (358.0, 0.0, 134.0)), "jaw": (JAW_SKIN, (405.0, 0.0, 30.0))}
# Lights, touch pads and all cables: 80 g together (python -m electrical.head.bill). What lies where is estimated: the cables
# of eyes and servos in the skull, neck cable and USB cable half in the skull and half at the foot
EXTRAS = {"neck_roll": (0.05, (350.0, 0.0, 135.0)), "neck_yaw": (0.008, (330.0, 0.0, 95.0)), "trunk": (0.022, (262.0, 0.0, 50.0))}
MU = L.FRICTION                         # nylon on nylon, dry
MU_LOW, MU_HIGH = 0.20, 0.35
PULL = 30.0                             # N: what a person may do to snout or frill. Asked for in the design brief
SNOUT, BEAK = (539.0, 0.0, 40.0), (526.0, 0.0, 28.0)        # tip of the upper and of the lower beak (anatomical meshes)
FRILL_TOP = (215.0, 0.0, 277.0)
NYLON_BREAKS = 48.0                     # MPa, PA12 (MJF), maker's data sheet for upright walls. Reckon with a third of it
STEEL_YIELDS = {"8.8": 640.0, "12.9": 1080.0}


WEIGHED: dict = {}                      # cad.head.build puts its fresh numbers here before it writes them


@lru_cache
def written_masses() -> dict:
    return json.loads((HERE / "masses.json").read_text(encoding="utf-8"))


def masses() -> dict:
    return WEIGHED or written_masses()


def groups(skin: bool = True) -> dict[str, tuple[float, np.ndarray]]:
    """kg and center of every group at the zero pose. With skin: plus skin, lights and cables."""
    out = {name: (g["kg"], np.array(g["center"])) for name, g in masses()["head"].items()}
    more = [(to, out.pop(spring)) for spring, to in (("balance spring", "neck_pitch"), ("jaw spring", "jaw"))]
    for extra in (SKIN, EXTRAS) if skin else ():
        more += extra.items()
    for name, (kg, at) in more:
        m, c = out[name]
        out[name] = (m + kg, (m * c + kg * np.array(at)) / (m + kg))
    return out


def center(pose: dict[str, float], names: tuple[str, ...] | None = None, skin: bool = True) -> tuple[float, np.ndarray]:
    """kg and center of mass of these groups (all, if none are named) in a pose."""
    total, moment = 0.0, np.zeros(3)
    for name, (kg, at) in groups(skin).items():
        if names is None or name in names:
            total += kg
            moment += kg * (L.where(name, pose) @ [*at, 1.0])[:3]
    return total, moment / total


STILL = ("port", "trunk", "pitch lever", "upper pitch link", "lower pitch link")    # what does not nod. The links hardly do


def nodding() -> tuple[str, ...]:
    return tuple(g for g in groups() if g not in STILL)


def rolling() -> tuple[str, ...]:
    return tuple(g for g in nodding() if g not in ("neck_pitch", "neck_yaw", "yaw lever", "left yaw link", "right yaw link"))


# --- Balance of the nod -----------------------------------------------------------------------------------------------

def nod_weight(pitch: float, skin: bool = True, lean: float = 0.0, **pose: float) -> float:
    """N·m with which the weight pulls the nose down. lean: the body tips forward by so many degrees."""
    kg, at = center({"neck_pitch": pitch, **pose}, nodding(), skin)
    x, z = at[0] - L.PX, at[2] - L.PZ
    a = math.radians(lean)
    return kg * G * (x * math.cos(a) + z * math.sin(a)) / 1000


def spring_pull(length: float, spring: dict = BALANCE_SPRING) -> float:
    """N of a tension spring at this length over its hooks."""
    return spring["start"] + spring["rate"] * (length - spring["free"]) if length > spring["free"] else 0.0


WIRE_TEARS = 1860.0                      # MPa, stainless spring wire of 1 mm (EN 10270-3, 1.4310, typical)


def spring_stress(pull: float, spring: dict = BALANCE_SPRING) -> tuple[float, float]:
    """MPa in the coils (shear) and at the root of a hook (bending) of a tension spring. The hook is the weaker place."""
    wire, middle = spring["wire"], spring["d"] - spring["wire"]
    c = middle / wire
    coil = 8 * pull * middle / (math.pi * wire ** 3) * ((4 * c - 1) / (4 * c - 4) + 0.615 / c)
    hook = pull * (16 * middle / (math.pi * wire ** 3) * (4 * c ** 2 - c - 1) / (4 * c * (c - 1)) + 4 / (math.pi * wire ** 2))
    return coil, hook


def spring_ends(back: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """x, z of both ends of the balance spring at zero. back: how far its screw pulls the rear end back from the drawing."""
    from . import neck as n
    return (np.array([n.HOOK_X + n.SPRING_EYE[0] - back, n.SPRING_EYE[1]]), np.array([L.PX + n.SPRING_LUG[0], L.PZ + n.SPRING_LUG[1]]))


def nod_spring(pitch: float, back: float = 0.0) -> tuple[float, float, float]:
    """N·m with which the spring lifts the nose, its length and its pull."""
    rear, front = spring_ends(back)
    a, d = math.radians(pitch), front - np.array([L.PX, L.PZ])
    front = np.array([L.PX + d[0] * math.cos(a) + d[1] * math.sin(a), L.PZ - d[0] * math.sin(a) + d[1] * math.cos(a)])
    way = rear - front
    length = float(np.hypot(*way))
    pull = spring_pull(length)
    arm = front - np.array([L.PX, L.PZ])
    # force at the front end toward the rear hook; its moment about +y (nose down) is z·Fx - x·Fz
    moment = (arm[1] * way[0] - arm[0] * way[1]) / length * pull
    return -moment / 1000, length, pull


def jaw_spring(jaw: float) -> float:
    """N·m with which its spring shuts the mouth."""
    from . import jaw as j, skull as k
    a, front = math.radians(jaw), np.array(j.SPRING_AT) - np.array([L.JAW[0], L.JAW[2]])
    front = np.array([front[0] * math.cos(a) + front[1] * math.sin(a), front[1] * math.cos(a) - front[0] * math.sin(a)])
    way = np.array(k.JAW_SPRING) - np.array([L.JAW[0], L.JAW[2]]) - front
    length = float(np.hypot(*way))
    return -(front[1] * way[0] - front[0] * way[1]) / length * spring_pull(length, JAW_SPRING) / 1000


def best_back(skin: bool = True) -> float:
    """How far the screw has to pull the spring back so that weight and spring agree best over the whole nod."""
    angles = np.arange(L.RANGE["neck_pitch"][0], L.RANGE["neck_pitch"][1] + 0.1, 1.0)
    weight = np.array([nod_weight(q, skin) for q in angles])
    trial = np.arange(-14.0, 14.01, 0.1)
    worst = [max(abs(weight - np.array([nod_spring(q, b)[0] for q in angles]))) for b in trial]
    return float(trial[int(np.argmin(worst))])


# --- Clutches ---------------------------------------------------------------------------------------------------------
NAMES = {"pitch": "nod", "yaw": "turn", "roll": "tilt", "jaw": "jaw", "brow": "brow"}


def clutch(name: str, mu: float = MU) -> dict[str, float]:
    """Pull of its screw, how far its springs give way, turns of the screw from the first touch, and the torque with the
    same screw setting when the friction is another one."""
    torque, d, thin, thick = L.CLUTCH[name]
    pull = torque / (d / 1000 * math.sinh(mu * math.pi))
    press = thin * disc_pressed(L.THIN, pull) + thick * disc_pressed(L.THICK, pull)
    flat = disc_force(L.THICK if thick else L.THIN, DISC["rise"])
    return {"torque": torque, "pull": pull, "press": press, "turns": press / NUT_PITCH, "flat": flat,
            "strongest": flat * d / 1000 * math.sinh(mu * math.pi)}


def torque_of(name: str, turns: float, mu: float = MU) -> float:
    """N·m at which the clutch slips after so many turns from the first touch of its springs."""
    _, d, thin, thick = L.CLUTCH[name]
    lo, hi = 0.0, disc_force(L.THICK if thick else L.THIN, DISC["rise"])
    for _ in range(50):                                     # the pull at which all springs together give way so far
        mid = (lo + hi) / 2
        soft = thin * disc_pressed(L.THIN, mid) + thick * disc_pressed(L.THICK, mid) < turns * NUT_PITCH
        lo, hi = (mid, hi) if soft else (lo, mid)
    return lo * d / 1000 * math.sinh(mu * math.pi)


# --- Friction that can be set -----------------------------------------------------------------------------------------
BRAKE_RING = 3.9e-3                     # m: middle radius of the ring on which the large washer rubs on the link


def brake_torque(pull: float, mu: float = MU) -> float:
    """N·m on a joint of the neck from both brake screws together. Each link turns under its washer as far as the joint."""
    return 2 * mu * pull * BRAKE_RING


def roll_brake(push: float, mu: float = MU) -> float:
    from .neck import COLLAR_D
    return mu * push * COLLAR_D / 2000


# --- Foot -------------------------------------------------------------------------------------------------------------
MAGNET_N = 45.0                         # N of one pot magnet on 2 mm of steel (shops say 45 to 50 on thick steel; estimated)


def breakaway() -> dict[str, float]:
    """N·m that tip the base off its foot plate, over a flat edge and over a cut corner."""
    from . import neck as n
    half = 40.0
    flat = sum(MAGNET_N * (half + dx) for dx, _ in n.MAGNET_AT) / 1000
    edge = (2 * half - n.CUT) / math.sqrt(2)
    corner = sum(MAGNET_N * (edge + (dx + dy) / math.sqrt(2)) for dx, dy in n.MAGNET_AT) / 1000
    return {"flat": flat, "corner": corner, "straight": MAGNET_N * len(n.MAGNET_AT)}


def lift_most() -> float:
    """N up at the tip of the snout at which the base tips off over its rear edge."""
    return 1000 * breakaway()["flat"] / (SNOUT[0] - L.FOOT[0] + 40.0)


# --- Stand ------------------------------------------------------------------------------------------------------------

def unit_center(pose: dict[str, float] | None = None) -> tuple[float, np.ndarray]:
    """kg and center of the head on its stand."""
    kg, at = center(pose or {})
    s = masses()["stand"]
    return kg + s["kg"], (kg * at + s["kg"] * np.array(s["center"])) / (kg + s["kg"])


def tipping() -> dict[str, tuple[float, float, float]]:
    """Way to push -> (N at the top of the frill or at the snout that tips the unit, height, lever of the weight)."""
    from . import stand as st
    (x0, x1), y, inside, r = st.PLATE_X, st.PLATE_Y, st.FOOT_IN, 9.0
    floor = st.TOP - st.T - 10.0
    out = {}
    for way, pose in (("sideways at the frill", {"neck_yaw": 35.0}), ("forward at the frill", {"neck_pitch": 28.0}),
                      ("backward at the frill", {"neck_pitch": -25.0}), ("down at the snout", {})):
        kg, at = unit_center(pose)
        if way.startswith("side"):
            lever, high = y - inside + r - abs(at[1]), FRILL_TOP[2] - floor
        elif way.startswith("forward"):
            lever, high = x1 - inside + r - at[0], (L.where("neck_roll", pose) @ [*FRILL_TOP, 1])[2] - floor
        elif way.startswith("backward"):
            lever, high = at[0] - (x0 + inside - r), FRILL_TOP[2] - floor
        else:
            lever, high = x1 - inside + r - at[0], SNOUT[0] - (x1 - inside + r)
        out[way] = (kg * G * lever / high, high, lever)
    return out


# --- Strength ---------------------------------------------------------------------------------------------------------
# Hand calculations for a push of 30 N at the tip of the snout or a pull of 30 N at the top of the frill, in the worst
# direction. The levers come from the drawing, the sections are the smallest ones on the way of the force. The printed parts that
# carry the head have shapes that no hand calculation catches: stress.py calculates them and leaves its numbers in stress.json.

@lru_cache
def stresses() -> dict:
    return json.loads((HERE / "stress.json").read_text(encoding="utf-8"))


def _core(d: float, pitch: float) -> float:
    """Diameter of a screw at the bottom of its thread."""
    return d - 1.2269 * pitch


def _bends(d: float) -> float:
    """Section modulus of a round bar, mm3."""
    return math.pi * d ** 3 / 32


def strength() -> list[tuple[str, str, float, float]]:
    """(what, load on it in words, MPa or N in it, MPa or N that it bears)."""
    from . import neck as n
    from . import skull as k
    nylon = NYLON_BREAKS
    snout = math.hypot(SNOUT[0] - L.PX, SNOUT[2] - L.PZ)                    # mm from the axes of nod and turn
    nod = PULL * snout                                                      # N·mm on nod or turn
    frill = PULL * (FRILL_TOP[2] - L.RZ)                                    # N·mm on the tilt
    out = []
    # Nod: the stop pin in its slot, and its screw. It reaches out of its nut to the slot
    f = nod / n.STOP_R
    wide = n.SLOT_Y[1] - n.SLOT_Y[0]
    out.append(("Slot of the nod's stop in the cradle", f"{f:.0f} N on 5 × {wide:g} mm", f / (4.9 * wide), nylon))
    arm = n.STOP_BOSS[1] - sum(n.SLOT_Y) / 2
    out.append(("Stop pin, a screw M5", f"{f:.0f} N, {arm:.1f} mm in front of the seat of its nut", f * arm / _bends(_core(5, 0.8)), STEEL_YIELDS["12.9"]))
    # Sideways: the two pivots take it as a couple
    f = nod / (2 * (n.ARM_Y[0] - 1.1 + 2.5)) + PULL / 2
    out.append(("Pivot bearing F686", f"{f:.0f} N", f, BEARINGS["F686ZZ"][6]))
    # Turn: bearings, axle, stop, plate
    apart = n.YAW_AXLE - 1.0 - 5.0
    out.append(("Yaw bearing 688", f"{nod / apart + PULL:.0f} N, two of them {apart:g} mm apart", nod / apart + PULL, BEARINGS["688ZZ"][6]))
    out.append(("Yaw axle, shoulder of 8", f"{nod / 1000:.1f} N·m", nod / _bends(8.0), STEEL_YIELDS["12.9"]))
    a = math.radians(L.STOP["neck_yaw"][1])
    edge = [(n.YAW_NECK + x * math.sin(a)) / math.cos(a) for x in (6.0, 9.0)]
    lever = 7.5 * math.cos(a) + sum(edge) / 2 * math.sin(a)
    area = math.hypot(3.0, edge[1] - edge[0]) * n.YAW_PLATE_T
    out.append(("Stop of the turn on the cradle", f"{nod / lever:.0f} N on {area:.0f} mm²", nod / lever / area, nylon))
    m = PULL * (SNOUT[0] - L.PX - 17.4)
    out.append(("Yaw plate beside the axle", f"{m / 1000:.1f} N·m", m * 6 / (2 * n.YAW_NECK * n.YAW_PLATE_T ** 2), 240.0))
    # Tilt: tube, bearings, stop
    middle = L.PX + sum(n.COLLAR_X) / 2
    m, apart = PULL * (SNOUT[0] - middle), n.COLLAR_X[1] - n.COLLAR_X[0] + n.ROLL_W
    out.append(("Bearing of the tilt 6704", f"{m / apart + PULL / 2:.0f} N, two of them {apart:g} mm apart", m / apart + PULL / 2, BEARINGS["6704-2RS"][6]))
    tube = math.pi / 32 * (n.TUBE_D ** 4 - n.TUBE_BORE ** 4) / n.TUBE_D
    m = PULL * (SNOUT[0] - L.PX - n.COLLAR_X[1] - n.ROLL_W)
    out.append(("Roll tube, as if only its rear end were held", f"{m / 1000:.1f} N·m", m / tube, 240.0))
    f = frill / 29.0                                                        # nose of the hub cap on the edge of the yaw plate
    out.append(("Stop of the tilt on the hub cap", f"{f:.0f} N on 6 × 9 mm", f / 54.0, nylon))
    m = frill / 2
    apart = math.dist(k.FRILL_PIVOT, k.FRILL_SCREWS[1])
    out.append(("Screws of the frill in one ear", f"{m / apart / 2:.0f} N each on 4 × 6 mm", m / apart / 2 / 24.0, nylon))
    # Jaw, when somebody pulls the open mouth past its stop
    reach = BEAK[0] - L.JAW[0]
    f = PULL * reach / k.JAW_SLOT_R / 2
    out.append(("Stop pins of the jaw", f"{f:.0f} N each on 4 × {k.HINGE_Y[1] - k.HINGE_Y[0]:g} mm", f / (3.9 * (k.HINGE_Y[1] - k.HINGE_Y[0])), nylon))
    return out


# --- What a finger feels ----------------------------------------------------------------------------------------------

def jaw_ratio(jaw: float) -> float:
    """Degrees that the servo of the jaw turns for one degree of the jaw, at this opening."""
    return (L.jaw_drive(jaw + 0.05)[0] - L.jaw_drive(jaw - 0.05)[0]) / 0.1


def bite(from_hinge: float, thick: float = 8.6) -> float:
    """N on a finger of this thickness between the jaws, so far in front of the hinge, when the jaw's clutch slips."""
    opened = min(L.JAW_RANGE[1], math.degrees(math.atan2(thick, from_hinge)))
    return abs(L.CLUTCH["jaw"][0] * jaw_ratio(opened)) / (from_hinge / 1000)


def lid_push(torque: float) -> float:
    """N at the edge of a lid from this torque on its axis."""
    from .eyes import LID_R
    return torque / (LID_R[1] / 1000)


def brow_push(torque: float) -> float:
    """N at the front end of a brow, torque at the horn of its servo."""
    ratio = (L.crank_turn(0.5) - L.crank_turn(-0.5)) / 1.0
    front = math.hypot(25.0 - L.BROW_AT[0], 7.0 - L.BROW_AT[1])
    return min(L.CLUTCH["brow"][0], torque * abs(ratio)) / (front / 1000)


# --- Play -------------------------------------------------------------------------------------------------------------
SERVO_PLAY = 0.5                        # degrees. The maker gives none for these servos, 0.25 for its larger ones. Assumed


def play() -> list[tuple[str, float]]:
    """mm that the tip of the snout moves by hand before anything pushes back, one entry per cause."""
    from . import neck as n
    reach = SNOUT[0] - L.PX
    turn = math.radians(SERVO_PLAY) * reach
    links = 4 * 0.008 / L.CRANK_R * reach                                   # radial play of four small bearings (typical)
    axle = 2 * 0.008 / (n.YAW_AXLE - 6.0) * reach
    foot = 0.125 / 39.0 * (SNOUT[0] - L.FOOT[0])                            # the base sits on four round heads, 0.25 wider than they are
    return [("gears of one servo", turn), ("bearings of its links", links), ("bearings of the yaw axle", axle), ("foot on its four heads", foot)]


# --- Drives against the drawing ---------------------------------------------------------------------------------------

def drives() -> dict:
    import yaml
    return yaml.safe_load((HERE / "drive.yaml").read_text(encoding="utf-8"))["joints"]


def drawn_drive(joint: str, angle: float) -> float:
    """Servo degrees at a joint angle as drawn. Signs as in drive.yaml."""
    if joint == "jaw":
        return L.jaw_drive(angle)[0]
    if joint.endswith("brow"):                                              # the horn looks down: against the turn seen from above
        by = L.crank_turn(angle)
        return by if joint.startswith("left") else -by
    return {"neck_pitch": -1.0, "right_lid": -1.0}.get(joint, 1.0) * angle


def drive_errors(allow: float = 0.1) -> list[str]:
    """What in drive.yaml does not fit the drawing."""
    out = []
    for name, d in drives().items():
        lo, hi = {"jaw": L.JAW_STOP, "left_lid": L.LID_STOP, "right_lid": L.LID_STOP, "left_brow": L.BROW_STOP,
                  "right_brow": L.BROW_STOP}.get(name) or L.STOP[name]
        table = d.get("table") or [[lo, lo * d["ratio"]], [hi, hi * d["ratio"]]]
        if table[0][0] > lo or table[-1][0] < hi:
            out.append(f"{name}: the table ends before its stops")
        for angle, servo in table:
            if abs(abs(drawn_drive(name, angle)) - abs(servo)) > allow:
                out.append(f"{name}: {servo} degrees at {angle}, the drawing says {drawn_drive(name, angle):.2f}")
        kind = name.split("_")[-1]
        if kind in L.CLUTCH:
            # The clutch of the jaw sits on the horn. The generator reads its torque at the steepest place of the table
            steepest = max(abs((s1 - s0) / (a1 - a0)) for (a0, s0), (a1, s1) in zip(table, table[1:])) if name == "jaw" else 1.0
            if abs(d["clutch_nm"] - L.CLUTCH[kind][0] * steepest) > 0.01:
                out.append(f"{name}: clutch {d['clutch_nm']} N·m, the drawing says {L.CLUTCH[kind][0] * steepest:.2f}")
    return out


# --- What the drives have to give -------------------------------------------------------------------------------------
JOINT = {"pitch": "neck_pitch", "yaw": "neck_yaw", "roll": "neck_roll", "jaw": "jaw", "brow": "left_brow"}


def need(clutch_name: str) -> tuple[float, float]:
    """N·m that a joint has to give in its fastest gesture, and in the hardest moment on the running robot. The study behind
    robot/expression.yaml found them (docs/expression.md). Clutch and servo have to stay above them."""
    joint = L.JOINT[JOINT[clutch_name]]
    return joint["torque"], joint.get("shock", joint["torque"])


def most_on_robot() -> float:
    """kg: the head of the training model and the reserve on top of it."""
    mass = L.SPEC["mass"]
    return mass["model_head"] + mass["places"]["head"]["most"]


TEST_ARM = {"pitch": 100.0, "yaw": 100.0, "roll": 100.0, "jaw": 33.5}        # mm from the axis to the hook of the scale


def on_robot() -> dict[str, float]:
    """kg of everything that moves with the head on the robot, and of the foot that stays at the port."""
    foot = ("port", "trunk")
    bare = sum(kg for name, (kg, _) in groups(False).items() if name not in foot)
    whole = sum(kg for name, (kg, _) in groups().items() if name not in foot)
    return {"skeleton": bare, "head": whole, "foot": sum(groups()[name][0] for name in foot)}


def on_the_port(skin: bool = True) -> tuple[float, np.ndarray]:
    """kg and center of mass of all that hangs on the neck port, foot and cables included, with every joint at zero.
    skin=False: as long as nobody has made one."""
    kg, at = center(dict.fromkeys(L.POSE, 0.0))
    less = 0.0 if skin else sum(m for m, _ in SKIN.values())
    return kg - less, (kg * at - (less and sum(m * np.array(c) for m, c in SKIN.values()))) / (kg - less)


# How far the mass of a group is spread around its own center: radius of gyration in m. For the skull with its skin from the
# shells of the anatomical meshes (0.10) and the skeleton inside (0.045), the rest estimated
SPREAD = {"neck_roll": 0.075, "jaw": 0.05}
SPREAD_ELSEWHERE = 0.015
RIDES_ON = {"jaw lever": "neck_roll", "jaw link": "neck_roll", "left crank": "neck_roll", "right crank": "neck_roll",
            "yaw lever": "neck_yaw", "left yaw link": "neck_yaw", "right yaw link": "neck_yaw"}


def links() -> dict[str, dict]:
    """What hangs between each joint and the next one, at zero: kg, center in mm, and the inertia tensor about that center in
    kg·m². With the skin that is planned. cad/body/study.py moves the head with it."""
    parts: dict[str, list[tuple[float, np.ndarray, float]]] = {}
    for name, (kg, at) in groups().items():
        joint = RIDES_ON.get(name, name)
        if joint in L.CHAIN:
            parts.setdefault(joint, []).append((kg, at, SPREAD.get(name, SPREAD_ELSEWHERE)))
    out = {}
    for joint, found in parts.items():
        kg = sum(m for m, _, _ in found)
        middle = sum(m * at for m, at, _ in found) / kg
        tensor = np.zeros((3, 3))
        for m, at, spread in found:
            r = (at - middle) / 1000
            tensor += m * ((r @ r + spread ** 2) * np.eye(3) - np.outer(r, r))
        out[joint] = {"kg": kg, "center": middle, "inertia": tensor}
    return out


def inertia(joint: str) -> float:
    """kg·m² of all that a joint moves, about its axis, with the other joints at zero. Good to about a tenth."""
    at, axis, _ = L.CHAIN[joint]
    axis, total = np.array(axis, float) / np.linalg.norm(axis), 0.0
    for name, link in links().items():
        above = name
        while above in L.CHAIN and above != joint:
            above = L.CHAIN[above][2]
        if above == joint:
            r = np.cross(axis, link["center"] - np.array(at)) / 1000
            total += link["kg"] * float(r @ r) + float(axis @ link["inertia"] @ axis)
    return total


# --- Output -----------------------------------------------------------------------------------------------------------

def table(head: tuple[str, ...], rows: list[tuple]) -> str:
    """A Markdown table."""
    lines = ["| " + " | ".join(head) + " |", "|" + " --- |" * len(head)]
    return "\n".join(lines + ["| " + " | ".join(str(q) for q in row) + " |" for row in rows])


def fill(text: str, name: str, content: str) -> str:
    """Replaces what stands between two markers in a page. name: the program and its table."""
    start, end = f"<!-- made by cad/head/{name} -->", f"<!-- end: {name.partition(': ')[2]} -->"
    before, rest = text.split(start)
    return f"{before}{start}\n\n{content}\n\n{end}{rest.split(end)[1]}"


def weight_table() -> str:
    m = on_robot()
    skin = sum(kg for kg, _ in SKIN.values())
    more = sum(kg for name, (kg, _) in EXTRAS.items() if name != "trunk")
    return table(("What moves with the head on the robot", "Grams"), [
        ("skeleton: neck above the foot, skull, eyes, jaw, brows, board", f"{1000 * m['skeleton']:,.0f}"),
        ("cables, lights, touch pads (estimated)", f"{1000 * more:,.0f}"), ("skin with horns and beak: the room that is left for it", f"{1000 * skin:,.0f}"),
        ("together", f"{1000 * m['head']:,.0f}"), ("most that is allowed", f"{1000 * most_on_robot():,.0f}")])


def module_table() -> str:
    """What the robot's body has to carry."""
    port, both = np.array(L.SPEC["ports"]["places"]["neck"]["at"], float), (on_the_port(), on_the_port(False))
    moves = [on_robot()["head"], on_robot()["head"] - sum(kg for kg, _ in SKIN.values())]
    ways = np.array([center({"neck_pitch": p, "neck_yaw": y, "neck_roll": r})[1] - port for p, y, r in head_positions((7, 7, 5), legs=True)])
    (x0, y0, z0), (x1, y1, z1) = ways.min(axis=0), ways.max(axis=0)
    return table(("What hangs on the neck port", "With the skin that is planned", "Without skin"), [
        ("everything, with foot and cables", *(f"{kg:.2f} kg" for kg, _ in both)), ("what moves with the head", *(f"{kg:.2f} kg" for kg in moves)),
        ("center of mass of everything, joints at zero: x, y, z", *(", ".join(str(round(q)) for q in at) for _, at in both)),
        ("the same from the middle of the port's face", *("{} in front, {} above".format(*(round(q) for q in (at - port)[[0, 2]])) for _, at in both)),
        ("the same while the head moves", f"{x0:.0f} to {x1:.0f} in front, up to {max(y1, -y0):.0f} to each side, {z0:.0f} to {z1:.0f} above", "")])


def balance_table() -> str:
    rows = []
    for pitch in (-25, -15, 0, 15, 28):
        w, (s, long, pull) = nod_weight(pitch), nod_spring(pitch)
        rows.append((f"{pitch}°", f"{w:.2f}", f"{s:.2f}", f"{w - s:+.2f}".replace("-", "−"), f"{long:.0f}", f"{pull:.0f}"))
    return table(("Nod", "Weight pulls down, N·m", "Spring lifts, N·m", "Left for friction and servo, N·m", "Length of the spring, mm", "Its pull, N"), rows)


def clutch_table() -> str:
    rows = []
    for name in L.CLUTCH:
        c, low, high = clutch(name), clutch(name, MU_LOW), clutch(name, MU_HIGH)
        arm = TEST_ARM.get(name)
        force = f"{c['torque'] / arm * 1000:.1f} N, scale shows {c['torque'] / arm * 1000 * KG:.2f} kg" if arm else "by turns only"
        wants = " / ".join(f"{q:g}" for q in dict.fromkeys(need(name)))
        thin, thick = L.CLUTCH[name][2:]
        rows.append((NAMES[name], f"{c['torque']:g}", wants, f"{arm:g} mm: {force}" if arm else force, f"{c['turns']:.2f}",
                     f"{torque_of(name, c['turns'], MU_LOW):.2f} to {torque_of(name, c['turns'], MU_HIGH):.2f}",
                     " and ".join(f"{q} × {t:g}" for q, t in ((thin, L.THIN), (thick, L.THICK)) if q)))
    return table(("Clutch", "Slips at, N·m", "Joint needs, planned / hardest, N·m", "Pull to test it", "Turns of its screw after the springs touch",
                  "Torque after these turns if the friction is 0.2 or 0.35", "Disc springs"), rows)


def tipping_table() -> str:
    return table(("Way to pull or push", "Force that lifts the first foot, N", "Height or reach, mm"),
                 [(way, f"{f:.0f}", f"{high:.0f}") for way, (f, high, _) in tipping().items()])


def jerk() -> tuple[float, float]:
    """N·m at the edge of the base plate: the hardest jerk that the clutch of the nod lets through, and what tips the unit."""
    from . import stand as st
    torque, moving = L.CLUTCH["pitch"][0], links().values()
    kg = sum(q["kg"] for q in moving)
    middle = sum(q["kg"] * q["center"] for q in moving) / kg
    arm = math.hypot(middle[0] - L.PX, middle[2] - L.PZ) / 1000
    push = kg * arm * torque / inertia("neck_pitch")                    # N between head and stand while the head speeds up
    high = (L.PZ - st.TOP + st.T + 10.0) / 1000                         # the axis of the nod above the desk
    return torque + push * high, min(f * far for f, far, _ in tipping().values()) / 1000


def strength_table() -> str:
    rows = []
    for what, load, has, bears in strength():
        unit = "N" if "earing" in what else "MPa"
        rows.append((what, load, f"{has:.0f} {unit}" if has > 20 else f"{has:.1f} {unit}", f"{bears:.0f} {unit}", f"{bears / has:.1f}"))
    return table(("Part", "Load", "In it", "Bears", "Factor"), rows)


def stress_table() -> str:
    rows = [(f"{c['number']} {c['name']}", c["push"], f"{c['highest']:.0f}", f"{c['around']:.0f}", f"{c['most']:.0f}", f"{c['moves']:.1f}")
            for c in stresses()["cases"]]
    return table(("Printed part", "30 N", "Highest tension, MPa", "Middle of what is around it, MPa", "99.8 % of the part is under, MPa",
                  "The tip gives way by, mm"), rows)


def softness() -> str:
    """How far the printed parts give way together, and how fast the head swings after a tap."""
    way = {push: sum(c["moves"] for c in stresses()["cases"] if c["push"] == f"{push} at the snout") for push in ("up", "down", "sideways")}
    stiff = PULL / max(way["up"], way["down"]) * 1000 * ((SNOUT[0] - L.PX) / 1000) ** 2         # N·m per radian about the axis of the nod
    swings = math.sqrt(stiff / inertia("neck_pitch")) / (2 * math.pi)
    return (f"Nylon is soft. With {PULL:.0f} N the tip of the snout gives way by about {way['up']:.0f} mm upward, {way['down']:.0f} mm downward and "
            f"{way['sideways']:.0f} mm sideways, all these parts together, and springs back. After a tap the head swings at about {swings:.0f} Hz, well above "
            "the speed of its gestures.")


def finger_table() -> str:
    rows = [(f"Mouth, finger {q} mm in front of the hinge", f"{bite(q):.0f} N", "clutch of the jaw") for q in (30, 40, 60, 100, 170)]
    rows.append(("Edge of a lid", f"{lid_push(0.10):.0f} N for 0.1 s, then {lid_push(0.045):.0f} N", "current limit of its servo"))
    rows.append(("Front end of a brow", f"{brow_push(0.2):.0f} N, then {brow_push(0.09):.0f} N", "current limit of its servo, soft ridge"))
    return table(("Where", "Force on a finger", "What limits it"), rows)


def play_table() -> str:
    rows = [(cause, f"{mm:.1f}") for cause, mm in play()]
    return table(("Cause", "Snout tip moves, mm"), [*rows, ("together", f"{sum(mm for _, mm in play()):.1f}")])


def foot_text() -> str:
    f = breakaway()
    return (f"The foot lets go at {f['flat']:.1f} N·m over a flat edge and {f['corner']:.1f} N·m over a cut corner. That is a pull of "
            f"{1000 * f['flat'] / (FRILL_TOP[2] - L.FOOT[2]):.0f} N at the top of the frill. Straight up it takes {f['straight']:.0f} N.")


def report() -> str:
    """All tables in Markdown, for CALCULATIONS.md."""
    brakes, loose = brake_torque(L.BRAKE[0]), -best_back(False)
    coil, hook = spring_stress(nod_spring(L.RANGE["neck_pitch"][1])[2])
    parts = [
        "## Weight", weight_table(),
        "## Balance",
        "The nose is heavy, and a spring lifts it. Its screw is drawn for a head with the skin that is assumed above. Without a skin turn it out by "
        f"about {loose / 0.7:.0f} turns.", balance_table(),
        f"With the nose down the wire carries {coil:.0f} MPa in the coils and {hook:,.0f} MPa in the hooks. It tears at about {WIRE_TEARS:,.0f} MPa "
        "(typical for this wire). So a hook is what breaks first. How many nods it lasts is not known. Then the servo alone holds the head, and the "
        "pack has two more springs.",
        "## Slip clutches", clutch_table(),
        "## Brakes",
        f"Two screws on the pins of the nod and two on those of the turn press a washer on the links. At {L.BRAKE[0]:.0f} N each they add "
        f"{brakes:.2f} N·m of friction to the joint, and {brake_torque(clutch('pitch')['flat']):.2f} N·m where their springs lie flat. The pad of the tilt "
        f"adds {roll_brake(20.0):.2f} N·m at 20 N and {roll_brake(40.0):.2f} N·m at 40 N.",
        "## Foot", foot_text(),
        "## Tipping of the desk unit", tipping_table(),
        "Its own gestures cannot tip it. The hardest jerk that the clutch of the nod lets through turns the stand with {:.1f} N·m, and it takes {:.0f} N·m "
        "to lift a foot.".format(*jerk()),
        "## Strength",
        f"Hand calculations for a push of {PULL:.0f} N at the tip of the snout or a pull of {PULL:.0f} N at the top of the frill, each in its worst "
        f"direction. Nylon breaks at {NYLON_BREAKS:.0f} MPa (maker's value for upright walls). The factor says how many times stronger a part is.",
        strength_table(),
        "**The printed parts that carry the head** are calculated with finite elements ([stress.py](stress.py), with gmsh and CalculiX). Each stands "
        f"alone, held by stiff screws, bearings or tube, and the joint is at its hard stop. When somebody pushes up at the snout, the foot lets go "
        f"at {lift_most():.0f} N, so base and cradle never get more.", stress_table(),
        "The highest tension sits in a corner, less than a millimeter wide. There nylon gives way a little before it breaks, and the next grains take "
        "over. The calculation does not know that: it shows more than there will be. What counts is the column beside it. Drops, wear, cold and years "
        "in the sun are in neither.", softness(),
        "## What a finger feels", finger_table(),
        "## Play by hand", f"The maker gives no play for these gears. {SERVO_PLAY:g}° is assumed.", play_table()]
    return "\n\n".join(q if q[0] in "#|" else textwrap.fill(q, 120, break_long_words=False, break_on_hyphens=False) for q in parts)


def problems() -> list[str]:
    """What must be true before anything is made."""
    out = list(drive_errors())
    for skin, name in ((True, "with_skin"), (False, "without_skin")):
        (kg, at), told = on_the_port(skin), L.SPEC["mass"]["neck_port"][name]
        if abs(kg - told["kg"]) > 0.006 or np.abs(at - told["at"]).max() > 1.0:
            out.append(f"the head on its port, {name}: {kg:.3f} kg at {at.round(1).tolist()}, robot/expression.yaml says {told}")
    if (kg := on_robot()["head"]) > most_on_robot():
        out.append(f"the head weighs {1000 * kg:.0f} g with everything on it, {1000 * most_on_robot():.0f} g are allowed")
    for way, (force, _, _) in tipping().items():
        if force < PULL:
            out.append(f"the desk unit tips at {force:.0f} N, {way}")
    for what, _, has, bears in strength():
        if bears / has < (1.5 if "earing" in what else 2.0):
            out.append(f"{what}: only {bears / has:.1f} times as strong as needed")
    for c in stresses()["cases"]:
        if c["highest"] > 1.25 * NYLON_BREAKS or c["around"] > 0.8 * NYLON_BREAKS:
            out.append(f"{c['name']}: {c['highest']} MPa when somebody pushes {c['push']}, {c['around']} around it")
    for name in L.CLUTCH:
        gesture, hardest = need(name)
        have = L.CLUTCH[name][0] * (abs(jaw_ratio(0.0)) if name == "jaw" else 1.0)
        if have < 1.2 * max(gesture, hardest):
            out.append(f"clutch of the {NAMES[name]}: {have:.2f} N·m, the joint needs {max(gesture, hardest):g}")
    for name in L.CLUTCH:
        if (c := clutch(name, MU_LOW))["strongest"] < L.CLUTCH[name][0]:
            out.append(f"clutch of the {NAMES[name]}: its springs lie flat at {c['strongest']:.2f} N·m if the friction is {MU_LOW}")
    if bite(30.0) > 12.0:
        out.append(f"a finger in the corner of the mouth feels {bite(30.0):.0f} N")
    coil, hook = spring_stress(nod_spring(L.STOP["neck_pitch"][1], best_back())[2])
    if coil > 0.45 * WIRE_TEARS or hook > 0.75 * WIRE_TEARS:
        out.append(f"the balance spring carries {coil:.0f} MPa in its coils and {hook:.0f} MPa in its hooks")
    if abs(back := best_back()) > 0.5:
        out.append(f"the balance spring is drawn {back:.1f} mm too far forward: change HOOK_X in neck.py")
    return out


if __name__ == "__main__":
    print(report())
    print("\n".join(problems()) or "nothing wrong")
