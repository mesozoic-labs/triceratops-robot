# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The real leg on the stand: how much room it takes, and how close it comes to the stand.

    python -m cad.stand.reach           moves the leg of today through every setup and writes reach.json, some minutes
    python -m cad.stand.reach --check   only says whether reach.json still belongs to today's leg and today's stand

Run it again whenever cad/leg or the stand has changed. The other programs of the stand read reach.json, so that they
need not build the leg.
"""

from __future__ import annotations

import hashlib
import itertools
import json
import math
import sys
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import manifold3d
import numpy as np

from cad.common.assembly import Assembly, Item, _place
from cad.common.clearance import mesh
from cad.common.part import Part
from cad.leg import layout as L
from cad.leg import sweep
from cad.leg.assembly import as_json

from . import hit
from . import model as m

RESULT = Path(__file__).with_name("reach.json")
LEG_CHECK = Path(L.__file__).with_name("check.json")
DRIVES = "pitch X4, knee X4"
CELL = 20.0                             # mm, side of the squares in x and z for which y is stored
NEAR = 40.0                             # gaps up to this many mm are written down
POINTS_APART = 5.0                      # mm: no spot on a hull is farther from the nearest of its points
MOVING = ("yoke", "thigh", "crank", "rod", "shank", "foot")
AIR = {"A": 10.0, "B": 5.0, "C": 5.0, "D": 5.0}         # the leg keeps this much from the stand in each setup
ROLL_D = 6.0                            # degrees of roll, both ways, that the program for the bar may use
STANDS = 15.0                           # mm: a foot this close to the plate counts as standing, the poses are 6° apart
# Where a gauge reads the play of hip pitch and knee while the leg waits behind the bar. There its stem stands square to
# the edge of the leg, so it does not show that the edge slides along. trike_bench/stumble.py gets both numbers
OVER_KNEE = 17.0                       # mm over the knee's pin: there the rear edge of the outer thigh plate is upright
FROM_ANKLE = 40.0                      # mm from the ankle's pin along the straight upper edge of the lower leg. Not on
#                                         the foot: the spring of the ankle gives
PLAY = 0.15                             # degrees that the joint turns to try it out
Poses = list[tuple[float, float, float, float]]


def number(data) -> str:
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()[:16]


def leg_number() -> str:
    """Changes when a part of the leg changes or moves. cad.leg.check keeps the numbers of its parts up to date."""
    return number(json.loads(LEG_CHECK.read_text())["made_for"][DRIVES])


def stand_number() -> str:
    """Changes when a part of the stand changes or moves."""
    rows = []
    for letter in m.SETUPS:
        for item in m.setup(letter).items:
            thing = item.thing
            kind = [thing.number, round(thing.solid.val().Volume())] if isinstance(thing, Part) else [thing.id]
            rows.append([letter, item.name, *kind,
                         *(round(v, 1) + 0.0 for p in ((0, 0, 0), (10, 20, 30)) for v in _place(item.loc, p))])
    return number(rows)


# --- what is stored ---------------------------------------------------------------------------------------------------

@lru_cache
def stored() -> dict:
    return json.loads(RESULT.read_text())


def stale() -> list[str]:
    if not RESULT.exists():
        return ["cad/stand/reach.json is missing: run python -m cad.stand.reach"]
    old = stored()["made_for"]
    return [f"cad/stand/reach.json was made for another {what}: run python -m cad.stand.reach"
            for what, now in (("leg", leg_number()), ("stand", stand_number())) if old[what] != now]


def problems() -> list[str]:
    """What the last run found wrong."""
    return stale() or stored()["problems"]


def room() -> list[tuple[float, float, float, float, float, float]]:
    """The room that the moving leg takes, as boxes from the hip: x, x, y, y, z, z."""
    return [(x, x + CELL, y0, y1, z, z + CELL) for x, z, y0, y1 in stored()["room"]]


def outline() -> tuple[float, float, float, float]:
    """The same from above, as one box: x, x, y, y."""
    boxes = np.array(room())
    return boxes[:, 0].min(), boxes[:, 1].max(), boxes[:, 2].min(), boxes[:, 3].max()


# --- moving the leg ---------------------------------------------------------------------------------------------------

def spread(kind: str, step: float) -> list[float]:
    """From hard stop to hard stop."""
    (_, low), (_, high) = L.limits(kind)
    return np.linspace(low, high, max(2, round((high - low) / step) + 1)).tolist()


def poses(group: str, step: float) -> Poses:
    """All poses of the joints that move this group."""
    ankle = L.ROBOT["geometry"]["foot"]["ankle_range_deg"]
    free = {"roll": spread("roll", step), "pitch": spread("pitch", step), "flexion": spread("flexion", step),
            "ankle": np.linspace(*ankle, 5).tolist()}
    used = {"yoke": ("roll",), "thigh": ("roll", "pitch"), "foot": tuple(free)}.get(group, ("roll", "pitch", "flexion"))
    return list(itertools.product(*(free[k] if k in used else [0.0] for k in free)))


def hulls(leg: Assembly) -> dict[str, np.ndarray]:
    """Points on the hull of each moving group, at most 8 mm apart."""
    out = {}
    for group in MOVING:
        solids = [mesh(i.shape, 0.2, 0.5) for i in leg.items if i.group == group]
        points = np.asarray(manifold3d.Manifold.batch_hull(solids).refine_to_length(8.0).to_mesh().vert_properties)
        out[group] = np.c_[points[:, :3], np.ones(len(points))]
    return out


def sweep_room(points: dict[str, np.ndarray]) -> list[list[float]]:
    """For each square of the x-z plane that any part of the leg reaches: the smallest and the largest y."""
    low, high = {}, {}
    for group in MOVING:
        table = np.full((60, 60, 2), (np.inf, -np.inf))
        for pose in poses(group, 3.0):
            p = points[group] @ L.place(group, pose)[:3].T
            i, k = (np.floor(p[:, 0] / CELL) + 30).astype(int), (np.floor(p[:, 2] / CELL) + 30).astype(int)
            np.minimum.at(table[..., 0], (i, k), p[:, 1])
            np.maximum.at(table[..., 1], (i, k), p[:, 1])
        for i, k in zip(*np.nonzero(np.isfinite(table[..., 0]))):
            low[i, k] = min(low.get((i, k), np.inf), table[i, k, 0])
            high[i, k] = max(high.get((i, k), -np.inf), table[i, k, 1])
    return [[(i - 30) * CELL, (k - 30) * CELL, round(float(low[i, k]) - 0.5, 1), round(float(high[i, k]) + 0.5, 1)]
            for i, k in sorted(low)]


def heights(letter: str) -> list[float]:
    """The hip heights at which a setup is checked."""
    if letter == "C":
        top = m.plate_top()
        return [m.hip_sit(), m.hip_loaded(), top + m.lowest_sole() - 25.0]
    if letter == "D":
        return [m.hip_bar(bar) for bar in m.BARS]
    return [m.hip_of(letter)]


def possible(letter: str, hip: float, points: dict[str, np.ndarray]) -> Poses:
    """The poses that the leg can have in this setup, or that its programs may ask for.

    B: the foot plate stops the foot. C: the foot stands on the plate, because it carries the carriage. In both nothing
    of the leg can be lower than the plate. D: nothing stops the foot, but the program keeps roll within ROLL_D and the
    foot over the floor of the walk, and it lets the foot run against the bar from behind or step over it. It never puts
    the foot down in front of the bar."""
    all_of_them, top = poses("foot", 6.0), m.plate_top() - hip
    if letter == "A":
        return all_of_them

    @lru_cache(None)
    def low(group: str, q: tuple) -> float:
        return float((points[group] @ L.place(group, q)[2]).min())

    if letter in "BC":
        return [q for q in all_of_them if low("thigh", (*q[:2], 0.0, 0.0)) >= top and low("shank", (*q[:3], 0.0)) >= top
                and low("foot", q) >= top and (letter == "B" or low("foot", q) <= top + STANDS)]
    out = []
    for q in all_of_them:
        x, _, z = L.place("foot", q)[:3] @ points["foot"].T
        over = z[x > m.BLOCK_X[0] + 5.0] >= m.bar_top() - hip - 5.0
        if abs(q[0]) <= ROLL_D and z.min() >= -m.WALK_HIP and over.all():
            out.append(q)
    return out


class Fixed:
    """A part of the stand, drawn in the frame of the leg."""

    def __init__(self, item: Item, hip: float) -> None:
        self.name = item.name
        self.mesh = mesh(item.shape, 0.1, 0.3).translate([0.0, 0.0, -hip])
        box = np.array(self.mesh.bounding_box())
        self.low, self.high = box[:3], box[3:]

    def apart(self, points: np.ndarray) -> np.ndarray:
        """From each row of points to the box around this part."""
        return np.linalg.norm(np.maximum(np.maximum(self.low - points, points - self.high), 0.0), axis=-1)


def exact(part: Fixed, bodies: list[sweep.Body], place: np.ndarray, limit: float) -> tuple[float, str]:
    """Gap between a part of the stand and the nearest of these parts of the leg, if it is smaller than `limit`."""
    best = (limit, "")
    for one in bodies:
        corners = (one.corners @ place.T)[:, :3]
        between = np.maximum(np.maximum(part.low - corners.max(0), corners.min(0) - part.high), 0.0)
        if np.linalg.norm(between) < best[0]:
            gap = part.mesh.min_gap(one.mesh.transform(place[:3, :4]), best[0])
            best = min(best, (gap, one.name))
    return best


def closest(letter: str, hip: float, bodies: list[sweep.Body], points: dict[str, np.ndarray]) -> list[list]:
    """[gap, part of the stand, part of the leg, pose], the smallest first, for every part that comes near the leg.

    The points on a group's hull and the box round a part of the stand tell quickly how close they can be at the least.
    The real shapes are only compared where that is less than the smallest gap so far."""
    fixed = [Fixed(i, hip) for i in m.setup(letter, hip=hip).items if i.group not in ("reference", "box")]
    with_foot, found = possible(letter, hip, points), {}
    joints = {"yoke": 1, "thigh": 2, "foot": 4}
    # What the leg is meant to touch: in B and C the foot plate, where possible() already keeps every part of the leg
    # above it, and in D the bar, but only with the foot.
    meant = {("D", "foot"): "bar layer"} | {(k, group): "foot plate" for k in "BC" for group in MOVING}
    for group in MOVING:
        used = joints.get(group, 3)     # the joints after these do not move this group
        allowed = sorted({q[:used] + (0.0,) * (4 - used) for q in with_foot})
        places = np.array([L.place(group, q) for q in allowed])
        least = np.full((len(allowed), len(fixed)), np.inf)
        for start in range(0, len(allowed), 100):
            moved = np.einsum("pij,nj->pni", places[start:start + 100, :3], points[group])
            low, high = moved.min(axis=(0, 1)), moved.max(axis=(0, 1))
            for n, part in enumerate(fixed):
                if (np.maximum(part.low - high, low - part.high) < NEAR).all():
                    least[start:start + 100, n] = part.apart(moved).min(1) - POINTS_APART
        own = [b for b in bodies if b.group == group]
        for n, part in enumerate(fixed):
            if part.name.startswith(meant.get((letter, group), "none")):
                continue
            for k in np.argsort(least[:, n]):
                best = found.get(part.name, [NEAR])[0]
                if least[k, n] >= best:
                    break
                gap, name = exact(part, own, places[k], best)
                if name:
                    found[part.name] = [round(gap, 1), part.name, name, [round(v) for v in allowed[k]]]
    return sorted(found.values())


def free_pitch(bodies: list[sweep.Body], roll: float = 0.0) -> int:
    """Degrees that the thigh can swing back in setup C while the carriage lies on the stop. Beyond, the knee meets the
    foot plate, as it would meet the floor under the robot. The programs for this setup must stay below."""
    hip = m.hip_sit() - m.CATCH
    plate, pitch = Fixed(m.setup("C", hip=hip)["foot plate"], hip), 0
    thigh = [b for b in bodies if b.group == "thigh"]
    while pitch < 42 and exact(plate, thigh, L.place("thigh", (roll, pitch + 1.0, 0.0, 0.0)), NEAR)[0] >= AIR["C"]:
        pitch += 1
    return pitch


def ways_in(leg: Assembly, bodies: list[sweep.Body]) -> list[list]:
    """The leg is put together on the stand in setup A, without the guard's sheet. How close do its three assemblies
    come to the stand on their way in? [gap, what moves, what it passes]."""
    from cad.leg.check import WAYS_OUT

    stand = [Fixed(i, m.hip_free()) for i in m.setup("A").items
             if i.group not in ("reference", "carriage", "box") and i.name != "guard sheet"]
    drive = [sweep.body("yoke", "pitch drive", mesh(leg["pitch drive"].shape, 0.2, 0.5))]
    moves = {"yoke frame": [b for b in bodies if b.group == "yoke"], "pitch drive": drive,
             "leg": [b for b in bodies if b.group in ("thigh", "crank", "rod", "shank", "foot")]}
    out = []
    for name, own in moves.items():
        corners = np.cumsum([np.zeros(3)] + [np.array(way) * long for way, long in WAYS_OUT[name]], axis=0)
        spots = [one + (two - one) * k / 10 for one, two in zip(corners, corners[1:]) for k in range(11)]
        best = [NEAR, name, "nothing"]
        for part in stand:
            for at in spots:
                place = np.eye(4)
                place[:3, 3] = at
                if (gap := exact(part, own, place, best[0])[0]) < best[0]:
                    best = [round(gap, 1), name, part.name]
        out.append(best)
    return out


def gauge(whole: Assembly, joint: str, bar: float, more: float = 0.0) -> tuple[cq.Vector, cq.Vector, float]:
    """Where the tip of the gauge touches the leg behind this bar, mm from the hip pitch axis, the way its stem points,
    and how far it is from the joint. more: degrees that the joint has turned since the gauge was set."""
    bent = hit.at_the_bar(hit.BACK, bar)
    knee = 1000 * hit.turned(np.array(bent[0]), hit.KNEE)
    shank = 1000 * hit.turned(np.array(sum(bent)), hit.SHANK)
    pose = [0.0, math.degrees(bent[0]), math.degrees(bent[1]), 0.0]
    if joint == "hip pitch":
        parts, spot, way, y = ("outer plate",), (knee[0], knee[1] + OVER_KNEE), (1.0, 0.0), sum(L.THIGH_OUT) / 2
        arm, pose[1] = -spot[1], pose[1] + more
    else:
        up = -shank / np.linalg.norm(shank)
        parts, spot, way, y = ("link box", "link cover"), knee + shank + FROM_ANKLE * up, (up[1], -up[0]), 0.0
        arm, pose[2] = float(np.linalg.norm(shank)) - FROM_ANKLE, pose[2] + more
    way = cq.Vector(way[0], 0.0, way[1])
    stands = cq.Vector(spot[0], y, spot[1]) - way * 100.0
    line = cq.Edge.makeLine(stands, stands + way * 200.0)
    meets = [line.intersect(item.shape.moved(L.location(L.place(item.group, tuple(pose)))))
             for item in whole.items if item.name in parts]
    return min((v.Center() for shape in meets for v in shape.Vertices()), key=lambda at: (at - stands).Length), way, arm


def gauges(whole: Assembly) -> dict:
    """For both joints: tip and stem of the gauge behind the usual bar, and what it shows of a known play with each."""
    out = {}
    for joint in ("hip pitch", "knee"):
        shows = []
        for bar in m.BARS:
            (tip, way, arm), (turned, *_) = (gauge(whole, joint, bar, more) for more in (0.0, PLAY))
            shows.append(round(math.degrees(abs((turned - tip).dot(way)) / arm), 3))
        tip, way, _ = gauge(whole, joint, m.BARS[1])
        out[joint] = {"tip": [round(v, 1) for v in tip.toTuple()],
                      "down": round(math.degrees(math.atan2(-way.z, way.x)), 1) + 0.0, f"shows_{PLAY}_as": shows}
    return out


def measure() -> dict:
    from cad.leg.assembly import fingerprint, leg

    whole = leg()
    # The leg of this moment, not that of its last check, must be the one whose number is written down.
    from cad.leg.assembly import changes
    differs = changes(json.loads(LEG_CHECK.read_text())["made_for"][DRIVES], fingerprint(whole))
    if differs:
        sys.exit("cad/leg/check.json belongs to another leg, run python -m cad.leg.check first: "
                 + ", ".join(differs[:5]))
    points = hulls(whole)
    parts = [b for b in sweep.bodies(whole, 0.2) if b.group in MOVING]
    found = {"made_for": {"leg": leg_number(), "stand": stand_number()}, "problems": [], "closest": {},
             "free_pitch": free_pitch(parts), "ways_in": ways_in(whole, parts), "gauge": gauges(whole),
             "room": sweep_room(points)}
    print("ways in", found["ways_in"], "free pitch", found["free_pitch"], flush=True)
    for letter in m.SETUPS:
        found["closest"][letter] = {}
        for hip in heights(letter):
            near = closest(letter, hip, parts, points)
            found["closest"][letter][f"{hip:.0f}"] = near[:6]
            found["problems"] += [f"setup {letter}, hip at {hip:.0f}: {two} comes to {gap} mm from {one} at {pose}"
                                  for gap, one, two, pose in near if gap < AIR[letter]]
            print(letter, round(hip), near[:3], flush=True)
    found["problems"] += [f"{what} comes to {gap} mm from {other} on its way in"
                          for gap, what, other in found["ways_in"] if gap < 10.0]
    found["problems"] += [f"at the {joint} a gauge shows {shows}° instead of {PLAY}°: the leg's edge slopes there"
                          for joint, place in found["gauge"].items() for shows in place[f"shows_{PLAY}_as"]
                          if abs(shows - PLAY) > 0.1 * PLAY]
    return found


def main() -> int:
    if "--check" not in sys.argv[1:]:
        RESULT.write_text(as_json(measure()))
        stored.cache_clear()
    found = problems()
    print("\n".join(found) or "leg on its stand: enough room in every setup")
    return bool(found)


if __name__ == "__main__":
    sys.exit(main())
