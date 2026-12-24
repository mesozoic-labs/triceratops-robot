"""One way to fill the room of neck and tail with servos, bearings, stops, clutches, springs and boards.

    python -m cad.body.arrangement            moves everything through its range and prints the smallest gaps (10 s)
    python -m cad.body.arrangement --cable    and looks for room for the cable loop of the neck (1 minute more)

This is not the design. It shows that the reserved room is large enough for a neck and a tail that hang in bearings of
their own. Every joint has two bearings, a hard stop at each end and a servo that drives it through a clutch, and the
foot lets go when somebody pulls too hard. Whoever draws the real neck or tail is free to do it in another way.

Servos, boards and bearings have the sizes that their makers give. Where a servo's shaft sits, 11.25 mm from the end of
an XC430 and 9.5 mm from the end of an XC330, is not verified. The balance springs are calculated. Everything else is a
guess at a good size. Not drawn: screws, the servos' plugs, and how the parts are made. Lengths are millimeters in the
chassis frame of robot.yaml.
"""

from __future__ import annotations

import math
import sys
from collections.abc import Iterable, Iterator
from itertools import combinations, product

import numpy as np

from cad.body import room
from cad.body.room import E, JOINTS, ROOM, Solid, box, moved, turn, union

# Sizes in millimeters, smallest first (makers). The height of the OpenRB-150 with its plugs is estimated.
XC430, XC330, OPENRB, CONVERTER = (28.5, 34, 46.5), (20, 26, 34), (13, 25, 66), (9, 18, 20)
Parts = dict[str, dict[str, Solid]]                     # joint that moves the part, or trunk: name: solid
ORDER = {"neck": ("neck_pitch", "neck_yaw", "neck_roll"), "tail": ("tail_yaw", "tail_pitch")}


# --- solids -----------------------------------------------------------------------------------------------------------

def pin(axis: str, d: float, at: Iterable[float], length: float) -> Solid:
    """A cylinder along x, y or z with its middle at `at`."""
    lying = Solid.cylinder(length, d / 2, d / 2, 48).translate([0, 0, -length / 2])
    return lying.rotate({"x": [0, 90, 0], "y": [90, 0, 0], "z": [0, 0, 0]}[axis]).translate(list(at))


def ring(axis: str, outer: float, inner: float, at: Iterable[float], length: float) -> Solid:
    at = list(at)
    return pin(axis, outer, at, length) - pin(axis, inner, at, length + 1)


def bar(axis: str, *ends: tuple[float, tuple[float, float, float]], thick: float) -> Solid:
    """A flat bar around two or more round ends (diameter, middle)."""
    return Solid.batch_hull([pin(axis, d, at, thick) for d, at in ends])


def rod(d: float, start: np.ndarray, end: np.ndarray) -> Solid:
    """A round rod between two points of the same y."""
    x, _, z = end - start
    lying = Solid.cylinder(math.hypot(x, z), d / 2, d / 2, 32).rotate([0, math.degrees(math.atan2(x, z)), 0])
    return lying.translate(list(start))


def sized(size: tuple[float, float, float], spec: list[list[float]]) -> Solid:
    """A box that has the size of a bought part, whichever way round."""
    if not np.allclose(sorted(b - a for a, b in spec), size):
        raise ValueError(f"{spec} does not have the size {size}")
    return box(spec)


def stops(joint: str, axis: str, at: Iterable[float], arm: np.ndarray, d: float, thick: float) -> tuple[Solid, Solid]:
    """A pin that moves with the joint, and the two pins that it meets where stop_deg says so."""
    at, turned = np.array(at, float), {"x": 0, "y": 1, "z": 2}[axis]
    away = np.linalg.norm(np.delete(arm, turned))
    more = math.degrees(2 * math.asin(d / (2 * away)))                  # from touching to one middle on the other
    low, high = JOINTS[joint]["stop_deg"]
    both = [at + turn(joint, a)[:3, :3] @ arm for a in (low - more, high + more)]
    return pin(axis, d, at + arm, thick), union(pin(axis, d, p, thick) for p in both)


# --- springs and magnets ----------------------------------------------------------------------------------------------

# Coil springs that carry head and tail, for the whole mass reserve. A lighter head or tail takes a softer spring of the
# same size. The neck's is pushed together, around a guide of two tubes. The tail's is pulled. lever and foot are both
# ends of the spring along x and z, seen from the joint's axis: one on the lever, one on the part that the lever turns
# against. free is the distance between both ends at which the force would be zero.
COIL = 7.0                                                              # outer diameter
SPRINGS = {"neck_pitch": {"wire": 1.0, "coils": 36, "free": 81.1, "lever": (0, -16), "foot": (-58, -24)},
           "tail_pitch": {"wire": 1.0, "coils": 40, "free": 43.0, "lever": (4, 12), "foot": (-60, -11)}}


def spring(joint: str, angle: float) -> dict[str, float]:
    """Torque with which the spring lifts (N·m), its force (N), its stress (N/mm2), and how far apart its ends are."""
    s = SPRINGS[joint]
    pushes = joint == "neck_pitch"
    move = turn(joint, angle)[:3, :3]
    lever, foot = (np.array([v[0], 0, v[1]]) for v in (s["lever"], s["foot"]))
    # One end moves with the head or the tail: in the neck the lever, in the tail the other end.
    moving, still = (move @ lever, foot) if pushes else (move @ foot, lever)
    long = np.linalg.norm(moving - still)
    middle = COIL - s["wire"]                                           # diameter of the coil, from wire to wire
    rate = 80000 * s["wire"] ** 4 / (8 * middle ** 3 * s["coils"])      # N/mm, steel
    force = rate * abs(long - s["free"])
    pull = (1 if pushes else -1) * force * (moving - still) / long      # on the end that moves
    torque = (moving[2] * pull[0] - moving[0] * pull[2]) / 1000         # around y
    c = middle / s["wire"]
    bent = (4 * c - 1) / (4 * c - 4) + 0.615 / c                        # Wahl's factor for the inside of the coil
    return {"torque": -torque if pushes else torque, "force": force, "long": long,
            "stress": bent * 8 * force * middle / (math.pi * s["wire"] ** 3)}


# A foot has two halves: a plate that is screwed to the port, and the rest, which four pot magnets hold on this plate.
# Here is where they sit, from the middle of the port along its two directions. Magnets of 16 to 20 mm hold 40 to 100 N
# on thick steel (shops). A thin shim takes away what is too much.
MAGNETS = {"neck": ((-30, 0), (28, 0), (0, 30), (0, -30)), "tail": ((36, 6), (-36, 6), (0, 31), (0, -25))}
PULL = 45.0                                                             # what each magnet has to hold, N


def lets_go(which: str) -> list[float]:
    """Torque at the port that tips the foot over each of its four edges, in N·m."""
    middle, foot = E["ports"]["places"][which]["at"], ROOM[f"{which}_base"]["box"]
    along = (0, 1) if which == "neck" else (1, 2)
    return [PULL * sum(abs(edge - middle[a] - magnet[k]) for magnet in MAGNETS[which]) / 1000
            for k, a in enumerate(along) for edge in foot[a]]


# --- the neck ---------------------------------------------------------------------------------------------------------

PIVOT = np.array(JOINTS["neck_pitch"]["at"], float)                     # pitch and yaw cross here
ROLL = np.array(JOINTS["neck_roll"]["at"], float)
SERVO = np.array([246.75, -36.8, 78.75])                                # shaft of the pitch servo, level of its link
LEVER = np.array([0.0, 0.0, -14.0])
SPRING_Y = -22.2


def neck() -> Parts:
    x, _, z = PIVOT
    top = z - 10                                                        # upper face of the yaw servo
    trunk, pitch, yaw, head = {}, {}, {}, {}
    # The fork and what stands behind it. The pitch servo sits to the right: the cable loop stands to its left.
    for side, name in ((1, "left"), (-1, "right")):
        arm = Solid.batch_hull([pin("y", 26, (x, 29 * side, z), 6), box([[280, 312], sorted((26 * side, 32 * side)),
                                                                        [42, 46]])])
        trunk[f"{name} arm"] = arm - pin("y", 21.2, (x, 29 * side, z), 8)
        trunk[f"{name} pitch bearing"] = ring("y", 21, 12, (x, 29 * side, z), 5)
        pitch[f"{name} pitch axle"] = pin("y", 11.9, (x, 26.25 * side, z), 11.5)
    trunk["pitch servo"] = sized(XC430, [[232.5, 261], [-26, 8], [43.5, 90]])
    trunk["pitch clutch"] = pin("y", 29, (SERVO[0], -28.25, SERVO[2]), 4.4)
    front_edge = box([[-4, 4], [-41, 41], [-4, 4]]).rotate([0, 45, 0]).translate([302, 0, 42])
    trunk["foot"] = box(ROOM["neck_base"]["box"]) - box([[249, 275], [-18, 18], [20, 50]]) - front_edge
    for n, (along, across) in enumerate(MAGNETS["neck"]):               # between the four screws of the port
        trunk[f"magnet {n + 1}"] = pin("z", 20, (262 + along, across, 33.5), 7)
    # The pitch frame: two bearings for yaw, and the yaw servo below them on the same axis.
    pitch["yaw servo"] = sized(XC430, [[x - 11.25, x + 35.25], [-14.25, 14.25], [top - 34, top]])
    pitch["housing of the yaw bearings"] = ring("z", 40.4, 37.1, (x, 0, top + 8), 14)
    pitch["yaw bearings"] = ring("z", 37, 25, (x, 0, top + 8), 14)
    pitch["pitch lever"] = bar("y", (14, (x, -33.65, z)), (8, (x, -33.65, z + LEVER[2])), thick=2.6)
    end = SPRINGS["neck_pitch"]["lever"]                                # the spring's lever hangs beside the yaw servo
    pitch["spring lever"] = Solid.batch_hull([box([[x - 9, x + 9], [-18.3, -15.3], [68, 70.8]]),
                                              pin("y", 7, (x + end[0], -16.8, z + end[1]), 3)])
    # The yaw stage carries the roll axle, and the head turns on it. The clutch of the yaw servo sits inside the hub.
    yaw["yaw hub"] = pin("z", 24.9, (x, 0, top + 8.5), 15)
    yaw["post"] = box([[302, 311], [-8, 8], [85.6, 108]])
    yaw["bridge"] = box([[298, x], [-6, 6], [85.3, 86.1]])
    yaw["roll axle"] = pin("x", 14.9, (342, 0, ROLL[2]), 62)
    yaw["roll clutch"] = pin("x", 20, (376, 0, ROLL[2]), 5)
    head["housing of the roll bearings"] = ring("x", 27, 24.1, (342.75, 0, ROLL[2]), 60.5)
    head["rear roll bearing"], head["front roll bearing"] = (ring("x", 24, 15, (a, 0, ROLL[2]), 5) for a in (315, 368))
    head["roll servo"] = sized(XC330, [[379, 405], [-10, 10], [75.5, 109.5]])
    head["head controller"] = sized(OPENRB, [[377, 443], [13, 26], [49, 74]])
    head["head converter"] = sized(CONVERTER, [[378, 398], [27, 36], [50, 68]])
    head["jaw servo"] = sized(XC330, [[376, 410], [-40, -14], [52, 72]])                # an XL330 has the same size
    head["left lid servo"] = sized(XC330, [[376, 410], [13, 39], [75, 95]])
    head["right lid servo"] = sized(XC330, [[376, 410], [-39, -13], [75, 95]])
    # Hard stops
    pitch["pitch stop, moving"], trunk["pitch stop"] = stops(
        "neck_pitch", "y", (x, 23.2, z), np.array([-12.5, 0, 0]), 5, 5)
    yaw["yaw stop, moving"], pitch["yaw stop"] = stops("neck_yaw", "z", (x, 0, 81), np.array([-23.5, 0, 0]), 4, 7.6)
    head["roll stop, moving"], yaw["roll stop"] = stops(
        "neck_roll", "x", (308, 0, ROLL[2]), np.array([0, -16, 0]), 4, 9)
    return {"trunk": trunk, "neck_pitch": pitch, "neck_yaw": yaw, "neck_roll": head}


def neck_rods(pitch: float) -> dict[str, Solid]:
    """The link of the pitch servo, and the balance spring."""
    move = turn("neck_pitch", pitch)[:3, :3]
    link = [(8, tuple(p + move @ LEVER + [0, SERVO[1], 0])) for p in (SERVO * [1, 0, 1], PIVOT)]
    (a, b), (c, d) = SPRINGS["neck_pitch"]["lever"], SPRINGS["neck_pitch"]["foot"]
    beside = PIVOT + [0, SPRING_Y, 0]
    return {"pitch link": bar("y", *link, thick=3), "balance spring": rod(COIL, beside + [c, 0, d],
                                                                          beside + move @ [a, 0, b])}


# --- the tail ---------------------------------------------------------------------------------------------------------

CROSS = np.array(JOINTS["tail_yaw"]["at"], float)                       # yaw and pitch cross here
YAW_SERVO, YAW_LEVER = np.array([-352.5, 0, 0]), np.array([0, -28.5, 0])
PITCH_SERVO, PITCH_LEVER = np.array([-440.0, 0, -9]), np.array([0, 0, -10.0])


def tail() -> Parts:
    x = CROSS[0]
    trunk, yaw, body = {}, {}, {}
    # The foot, with the yaw servo in its lower half. Its crank and link leave through a slot on the right side, and
    # run through the air between foot and tail: the only parts outside the reserved boxes.
    servo = [[-362.5, -342.5], [-24.5, 9.5], [-39.5, -13.5]]
    foot = box(ROOM["tail_base"]["box"]) + box(ROOM["tail_servo"]["box"]) - box([[-364, -332], [-18, 18], [-13, 13]])
    trunk["foot"] = foot - box([[a - 0.5, b + 0.5] for a, b in servo]) - box([[-364, -332], [-33.5, 14], [-14, 0]])
    trunk["yaw servo"] = sized(XC330, servo)
    for n, at in enumerate(MAGNETS["tail"]):                            # between the four screws of the port
        trunk[f"magnet {n + 1}"] = pin("x", 16, (-339.5, *at), 5)
    trunk["yaw clutch"] = pin("z", 19, (YAW_SERVO[0], 0, -11.25), 4)
    # A fork above and below holds the block with both axes. The cable goes straight through the block.
    for side, name in ((1, "upper"), (-1, "lower")):
        arm = Solid.batch_hull([pin("z", 23.6, (x, 0, 16.75 * side), 6.4),
                                box([[-366, -363], [-12, 12], sorted((13.55 * side, 19.95 * side))])])
        trunk[f"{name} arm"] = arm - pin("z", 21.1, (x, 0, 16.75 * side), 8)
        trunk[f"{name} yaw bearing"] = ring("z", 21, 12, (x, 0, 16.75 * side), 5)
        yaw[f"{name} yaw axle"] = pin("z", 11.9, (x, 0, 15.5 * side), 7.5)
    yaw["block"] = box([[x - 12, x + 12], [-12.5, 12.5], [-12, 12]]) - pin("x", 14, (x, 0, 0), 40)
    for side, name in ((1, "left"), (-1, "right")):
        yaw[f"{name} pitch axle"] = pin("y", 11.9, (x, 16.5 * side, 0), 9)
        cheek = Solid.batch_hull([pin("y", 23.2, (x, 16.5 * side, 0), 6),
                                  box([[-428, -424], sorted((13.5 * side, 19.5 * side)), [-14, 10]])])
        body[f"{name} cheek"] = cheek - pin("y", 21.1, (x, 16.5 * side, 0), 8)
        body[f"{name} pitch bearing"] = ring("y", 21, 12, (x, 16.5 * side, 0), 5)
    yaw["yaw lever"] = box([[x - 2.5, x + 2.5], [-31, -21], [-2.4, 2.4]])
    yaw["pitch lever"] = bar("y", (13, (x, 21.75, 0)), (7, (x, 21.75, PITCH_LEVER[2])), thick=3)
    end = SPRINGS["tail_pitch"]["lever"]
    yaw["spring lever"] = bar("y", (13, (x, -21.4, 0)), (7, (x + end[0], -21.4, end[1])), thick=3)
    body["pitch servo"] = sized(XC330, [[-464, -430], [-13, 13], [-19, 1]])
    body["pitch clutch"] = pin("y", 18, (PITCH_SERVO[0], 15.5, PITCH_SERVO[2]), 4)
    body["tail controller"] = sized(OPENRB, [[-497, -431], [-12.5, 12.5], [-35, -22]])
    body["tail converter"] = sized(CONVERTER, [[-489, -469], [-9, 9], [-20, -11]])
    # Hard stops. The one for yaw sits on the crank in the foot, which turns as the tail does.
    trunk["yaw stop"] = stops("tail_yaw", "z", (YAW_SERVO[0], 0, -10.8), YAW_LEVER / 2, 5, 2.6)[1]
    body["pitch stop"], yaw["pitch stop, fixed"] = stops(
        "tail_pitch", "y", (x, 21.6, 0), np.array([0, 0, 12.5]), 4, 3.4)
    return {"trunk": trunk, "tail_yaw": yaw, "tail_pitch": body}


def tail_rods(yaw: float, pitch: float) -> dict[str, Solid]:
    """Crank and link of the yaw servo, link of the pitch servo, balance spring."""
    swing = turn("tail_yaw", yaw)[:3, :3] @ YAW_LEVER
    ends = [(5, tuple(p + swing + [0, 0, -4.5])) for p in (YAW_SERVO, CROSS)]
    crank = bar("z", (12, (YAW_SERVO[0], 0, -8)), (5, tuple(YAW_SERVO + swing + [0, 0, -8])), thick=2.4)
    moving_stop = pin("z", 5, YAW_SERVO + swing / 2 + [0, 0, -10.8], 2.6)
    back = turn("tail_pitch", -pitch)[:3, :3] @ PITCH_LEVER             # seen from the tail, the lever turns back
    move = room.tail_move(yaw, pitch)
    link = bar("y", *((6, tuple(p + back + [0, 25.2, 0])) for p in (PITCH_SERVO, CROSS)), thick=3.4)
    (a, b), (c, d) = SPRINGS["tail_pitch"]["lever"], SPRINGS["tail_pitch"]["foot"]
    beside = CROSS + [0, -26.6, 0]
    coil = rod(COIL, beside + [c, 0, d], beside + turn("tail_pitch", -pitch)[:3, :3] @ [a, 0, b])
    return {"yaw crank": crank + moving_stop, "yaw link": bar("z", *ends, thick=4), "pitch link": moved(link, move),
            "balance spring": moved(coil, move)}


# --- does it fit and move? --------------------------------------------------------------------------------------------

# Parts that touch because they belong together: a bearing on its axle, a clutch on its hub, a link on its lever.
TOUCH = (("bearing", "axle"), ("bearing", "hub"), ("clutch", "link"), ("clutch", "hub"), ("clutch", "crank"),
         ("clutch", "servo"), ("lever", "link"), ("lever", "spring"), ("link", "crank"), ("stop", "stop"),
         ("yaw stop", "crank"), ("roll axle", "skin"), ("roll clutch", "skin"), ("pitch stop", "cheek"),
         ("pitch stop", "axle"), ("yaw stop", "foot"))


def skin(which: str) -> Solid:
    """The placeholder around the parts, with its holes. The servos' pockets in it are not drawn."""
    if which == "neck":
        return room.head_shell() - box(ROOM["roll_drive"]["box"])
    return room.shapes("tail")["tail"] - box(ROOM["tail_opening"]["box"]) - box([[-470, -426], [-31, 28], [-24, 10]])


def placed(which: str, angles: tuple[float, ...]) -> dict[str, dict[str, Solid]]:
    """All parts at these joint angles. The rods are groups of their own, because no joint carries them alone."""
    parts = PARTS[which]
    move, out = np.eye(4), {"trunk": parts["trunk"]}
    for joint, angle in zip(ORDER[which], angles):
        move = move @ turn(joint, angle)
        out[joint] = {n: moved(s, move) for n, s in parts[joint].items()}
    rods = neck_rods(angles[0]) if which == "neck" else tail_rods(*angles)
    return out | {name: {name: solid} for name, solid in rods.items()}


PARTS = {"neck": neck(), "tail": tail()}
PARTS["neck"]["neck_roll"]["skin"] = skin("neck")
PARTS["tail"]["tail_pitch"]["skin"] = skin("tail")


BOUGHT = ("servo", "bearing", "clutch", "controller", "converter", "magnet")


def clashes(which: str) -> list[str]:
    """Bought parts that sit in another part of their own group. The foot's pockets are not drawn, nor the skin's."""
    return [f"{a} and {b}" for parts in PARTS[which].values() for a, b in combinations(parts, 2)
            if any(word in a + b for word in BOUGHT) and not {"skin", "foot"} & {a, b}
            and (parts[a] ^ parts[b]).volume() > 0.5]


def outside(which: str) -> list[str]:
    """Parts that stick out of the reserved boxes with every joint at zero, and are not well inside head or tail.

    The levers of the tail are not looked at: they turn with it in the air between foot and tail.
    """
    kept = union(box(r["box"]) for n, r in ROOM.items() if n.startswith((which, "roll_drive", "head_board")))
    found = []
    for joint, parts in PARTS[which].items():
        for name, solid in parts.items():
            looked_at = which == "neck" or joint == "trunk" or any(word in name for word in BOUGHT)
            if name != "skin" and looked_at and (solid - kept).volume() > 0.5:
                inside = room.to_the_skin(solid - kept, "head" if which == "neck" else "tail")
                if joint in ("trunk", ORDER[which][0]) or inside < 2.5:
                    found.append(name)
    return found


def ends(which: str, stop: bool = False) -> Iterator[tuple[float, ...]]:
    """Zero and both ends of every joint, in all combinations that the guard allows. stop: at the hard stops."""
    spans = [(low, 0.0, high) for low, high in (JOINTS[j]["stop_deg" if stop else "range_deg"] for j in ORDER[which])]
    for angles in product(*spans):
        if which == "tail" or stop or room.head_allowed(angles[0], angles[2]):
            yield angles


def gaps(which: str, positions: Iterable[tuple[float, ...]], reach: float = 5.0) -> dict[tuple[str, str], tuple]:
    """Smallest gap of every two parts that move against each other, and where. Below zero: overlap in mm3."""
    best: dict[tuple[str, str], tuple] = {}
    for angles in positions:
        every = [(g, name, solid) for g, parts in placed(which, angles).items() for name, solid in parts.items()]
        for (g, a, one), (h, b, other) in combinations(every, 2):
            if g == h or any((p in a and q in b) or (q in a and p in b) for p, q in TOUCH):
                continue
            least = best.get((a, b), (reach,))[0]
            if (apart := room._apart(one, other)) > 0 and apart >= least:
                continue
            common = (one ^ other).volume()
            gap = -common if common > 0.01 else one.min_gap(other, reach)
            if gap < least:
                best[a, b] = gap, angles
    return best


def main() -> None:
    for joint in SPRINGS:
        ends_at = [spring(joint, a) for a in JOINTS[joint]["stop_deg"]]
        spans = [(min(e[k] for e in ends_at), max(e[k] for e in ends_at)) for k in ("force", "stress", "long")]
        print(f"spring of {joint}: " + ", ".join(
            f"{low:.0f} to {high:.0f} {unit}" for (low, high), unit in zip(spans, ("N", "N/mm2", "mm"))))
    for which in PARTS:
        print(f"{which}: the foot lets go at " + ", ".join(f"{t:.1f}" for t in lets_go(which)) + " N·m")
        print(f"{which}, parts in each other: {clashes(which) or 'none'}, out of the boxes: {outside(which) or 'none'}")
        for stop in (False, True):
            found = sorted(gaps(which, ends(which, stop)).items(), key=lambda f: f[1][0])
            print(f"{which}, {'at the hard stops' if stop else 'within the software limits'}:")
            for (a, b), (gap, angles) in found[:4]:
                print(f"  {gap:6.1f} {'mm' if gap >= 0 else 'mm3 of overlap'}  {a} and {b} at {angles}")
    if "--cable" in sys.argv:
        from cad.body.cable_loop import report
        report()


if __name__ == "__main__":
    main()
