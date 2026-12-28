# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""One way to fill the room of the tail with servos, bearings, stops, clutches, springs and boards.

    python -m cad.body.arrangement            moves everything through its range and prints the smallest gaps

This is not the design. It shows that the reserved room is large enough for a tail that hangs in bearings of its own.
Every joint has two bearings, a hard stop at each end and a servo that drives it through a clutch, and the foot lets go
when somebody pulls too hard. Whoever draws the real tail is free to do it in another way. The neck is drawn already, in
cad/head.

Servos, boards and bearings have the sizes that their makers give. The balance spring is calculated. Everything else is a
guess at a good size. Not drawn: screws, the servos' plugs, and how the parts are made. Lengths are millimeters in the
chassis frame of robot.yaml.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Iterator
from itertools import combinations, product

import numpy as np

from cad.body import room
from cad.body.room import E, JOINTS, ROOM, Solid, box, moved, turn, union

# Sizes in millimeters, smallest first (makers). The height of the OpenRB-150 with its plugs is estimated.
XC330, OPENRB, CONVERTER = (20, 26, 34), (13, 25, 66), (9, 18, 20)
Parts = dict[str, dict[str, Solid]]                     # joint that moves the part, or trunk: name: solid
ORDER = ("tail_yaw", "tail_pitch")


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

# A coil spring that carries the tail, for its whole mass reserve. A lighter tail takes a softer spring of the same size.
# It is pulled. lever and foot are both ends of the spring along x and z, seen from the joint's axis: one on the lever, one
# on the part that the lever turns against. free is the distance between both ends at which the force would be zero.
COIL = 7.0                                                              # outer diameter
SPRING = {"wire": 1.0, "coils": 40, "free": 43.0, "lever": (4, 12), "foot": (-60, -11)}


def spring(angle: float) -> dict[str, float]:
    """Torque with which the spring lifts (N·m), its force (N), its stress (N/mm2), and how far apart its ends are."""
    lever, foot = (np.array([v[0], 0, v[1]]) for v in (SPRING["lever"], SPRING["foot"]))
    moving = turn("tail_pitch", angle)[:3, :3] @ foot                   # this end moves with the tail
    long = np.linalg.norm(moving - lever)
    middle = COIL - SPRING["wire"]                                      # diameter of the coil, from wire to wire
    rate = 80000 * SPRING["wire"] ** 4 / (8 * middle ** 3 * SPRING["coils"])                            # N/mm, steel
    force = rate * abs(long - SPRING["free"])
    pull = force * (lever - moving) / long                              # on the end that moves
    torque = (moving[2] * pull[0] - moving[0] * pull[2]) / 1000         # around y
    c = middle / SPRING["wire"]
    bent = (4 * c - 1) / (4 * c - 4) + 0.615 / c                        # Wahl's factor for the inside of the coil
    return {"torque": torque, "force": force, "long": long,
            "stress": bent * 8 * force * middle / (math.pi * SPRING["wire"] ** 3)}


# A foot has two halves: a plate that is screwed to the port, and the rest, which four pot magnets hold on this plate.
# Here is where they sit, from the middle of the port along its two directions. Magnets of 16 to 20 mm hold 40 to 100 N
# on thick steel (shops). A thin shim takes away what is too much.
MAGNETS = ((36, 6), (-36, 6), (0, 31), (0, -25))
PULL = 45.0                                                             # what each magnet has to hold, N


def lets_go() -> list[float]:
    """Torque at the port that tips the foot over each of its four edges, in N·m."""
    middle, foot = E["ports"]["places"]["tail"]["at"], ROOM["tail_base"]["box"]
    return [PULL * sum(abs(edge - middle[a] - magnet[k]) for magnet in MAGNETS) / 1000
            for k, a in enumerate((1, 2)) for edge in foot[a]]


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
    for n, at in enumerate(MAGNETS):                                    # between the four screws of the port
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
    end = SPRING["lever"]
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
    (a, b), (c, d) = SPRING["lever"], SPRING["foot"]
    beside = CROSS + [0, -26.6, 0]
    coil = rod(COIL, beside + [c, 0, d], beside + turn("tail_pitch", -pitch)[:3, :3] @ [a, 0, b])
    return {"yaw crank": crank + moving_stop, "yaw link": bar("z", *ends, thick=4), "pitch link": moved(link, move),
            "balance spring": moved(coil, move)}


# --- does it fit and move? --------------------------------------------------------------------------------------------

# Parts that touch because they belong together: a bearing on its axle, a clutch on its hub, a link on its lever.
TOUCH = (("bearing", "axle"), ("clutch", "link"), ("clutch", "crank"), ("clutch", "servo"), ("lever", "link"),
         ("lever", "spring"), ("link", "crank"), ("stop", "stop"), ("yaw stop", "crank"), ("pitch stop", "cheek"),
         ("pitch stop", "axle"), ("yaw stop", "foot"))


def skin() -> Solid:
    """The placeholder around the parts, with its holes. The servo's pocket in it is not drawn."""
    return room.shapes("tail")["tail"] - box(ROOM["tail_opening"]["box"]) - box([[-470, -426], [-31, 28], [-24, 10]])


def placed(angles: tuple[float, float]) -> dict[str, dict[str, Solid]]:
    """All parts at these joint angles. The rods are groups of their own, because no joint carries them alone."""
    move, out = np.eye(4), {"trunk": PARTS["trunk"]}
    for joint, angle in zip(ORDER, angles):
        move = move @ turn(joint, angle)
        out[joint] = {n: moved(s, move) for n, s in PARTS[joint].items()}
    return out | {name: {name: solid} for name, solid in tail_rods(*angles).items()}


PARTS = tail()
PARTS["tail_pitch"]["skin"] = skin()


BOUGHT = ("servo", "bearing", "clutch", "controller", "converter", "magnet")


def clashes() -> list[str]:
    """Bought parts that sit in another part of their own group. The foot's pockets are not drawn, nor the skin's."""
    return [f"{a} and {b}" for parts in PARTS.values() for a, b in combinations(parts, 2)
            if any(word in a + b for word in BOUGHT) and not {"skin", "foot"} & {a, b}
            and (parts[a] ^ parts[b]).volume() > 0.5]


def outside() -> list[str]:
    """Parts that stick out of the reserved boxes with every joint at zero, and are not well inside the tail.

    The levers are not looked at: they turn with the tail in the air between it and the foot.
    """
    kept = union(box(r["box"]) for n, r in ROOM.items() if n.startswith("tail"))
    found = []
    for joint, parts in PARTS.items():
        for name, solid in parts.items():
            looked_at = joint == "trunk" or any(word in name for word in BOUGHT)
            if name != "skin" and looked_at and (solid - kept).volume() > 0.5:
                if joint in ("trunk", ORDER[0]) or room.to_the_skin(solid - kept, "tail") < 2.5:
                    found.append(name)
    return found


def ends(stop: bool = False) -> Iterator[tuple[float, ...]]:
    """Zero and both ends of both joints, in all combinations. stop: at the hard stops."""
    return product(*((low, 0.0, high) for low, high in (JOINTS[j]["stop_deg" if stop else "range_deg"] for j in ORDER)))


def gaps(positions: Iterable[tuple[float, ...]], reach: float = 5.0) -> dict[tuple[str, str], tuple]:
    """Smallest gap of every two parts that move against each other, and where. Below zero: overlap in mm3."""
    best: dict[tuple[str, str], tuple] = {}
    for angles in positions:
        every = [(g, name, solid) for g, parts in placed(angles).items() for name, solid in parts.items()]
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
    ends_at = [spring(a) for a in JOINTS["tail_pitch"]["stop_deg"]]
    spans = [(min(e[k] for e in ends_at), max(e[k] for e in ends_at)) for k in ("force", "stress", "long")]
    print("spring: " + ", ".join(
        f"{low:.0f} to {high:.0f} {unit}" for (low, high), unit in zip(spans, ("N", "N/mm2", "mm"))))
    print("the foot lets go at " + ", ".join(f"{t:.1f}" for t in lets_go()) + " N·m")
    print(f"parts in each other: {clashes() or 'none'}, out of the boxes: {outside() or 'none'}")
    for stop in (False, True):
        found = sorted(gaps(ends(stop)).items(), key=lambda f: f[1][0])
        print("at the hard stops:" if stop else "within the software limits:")
        for (a, b), (gap, angles) in found[:4]:
            print(f"  {gap:6.1f} {'mm' if gap >= 0 else 'mm3 of overlap'}  {a} and {b} at {angles}")


if __name__ == "__main__":
    main()
