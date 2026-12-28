# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks that the head goes together and moves without touching itself. Prints what is wrong and the smallest gaps.

    python -m cad.head.check            everything, about 15 minutes
    python -m cad.head.check unit       one assembly at rest: every screw, every pair of parts
    python -m cad.head.check moving     all gaps between parts that move against each other
    python -m cad.head.check springs    the two tension springs, whose ends move with different parts
    python -m cad.head.check robot      the bare head on the robot: front legs, and the boxes that are kept for the neck

At rest: a screw must pass through holes and end in a thread, and no two parts may share space. Moving: the same over the
whole range of every joint, up to its hard stops, because a hand can push it there. It tries 7 to 13 angles of each joint in
all mixtures, and then searches between them for the smallest gap of every pair. The jaw opens only as far as the nose-down
angle allows (the guard of robot/expression.yaml).

A skin or another face is checked with the same program: hand its items to moving(), each with the group it moves with.
Whether everything can be put together is checked in order.py.
"""

from __future__ import annotations

import sys
from collections.abc import Callable, Iterator
from functools import lru_cache
from itertools import product

import manifold3d
import numpy as np

from cad.body import room
from cad.common.assembly import Item
from cad.common.clearance import mesh

from . import bought as b
from . import jaw as j
from . import layout as L
from . import model
from . import neck as n
from . import skull as k

REACH = 5.0                     # gaps above this are not looked at (mm). Between two angles a gap can be smaller by up to that much
LEAST = 0.3                     # smallest gap that a printed part may have to a thing that moves past it
FACETS = 0.03                   # the meshes are flat between their corners: what that can take away from a gap
NECK = ("neck_pitch", "neck_yaw", "neck_roll")

# Groups that hang on the skull, and the joints that move each group
ON_SKULL = {"neck_roll": (), "jaw": ("jaw",), "jaw lever": ("jaw",), "jaw link": ("jaw",), "left_lid": ("left_lid",),
            "right_lid": ("right_lid",), "left_brow": ("left_brow",), "right_brow": ("right_brow",), "left crank": ("left_brow",),
            "right crank": ("right_brow",)}
ON_NECK = {"port": (), "trunk": (), "pitch lever": ("neck_pitch",), "upper pitch link": ("neck_pitch",), "lower pitch link": ("neck_pitch",),
           "neck_pitch": ("neck_pitch",), "neck_yaw": NECK[:2], "yaw lever": NECK[:2], "left yaw link": NECK[:2],
           "right yaw link": NECK[:2]}
RIGHT = {"right_lid", "right_brow", "right crank"}          # mirror images: looked at only where the core differs

# Pairs that are meant to touch: a bearing and what turns in it, a stop and its pin. Parts of names, both must be found
MEANT = (("pivot screw", "pivot bearing"), ("cradle", "pivot bearing"), ("yaw axle", "yaw bearing"), ("yaw shim", "yaw bearing"),
         ("yaw plate", "cradle"), ("stop pin", "cradle"), ("cage", "yaw plate"), ("roll bearing", "hub"), ("roll bearing", "core"), ("roll tube", "brake pad"),
         ("pin", "bearing"), ("brake", "link"), ("brake", "bearing"), ("cradle", "yaw bearing"), ("link", "lever"), ("link", "cradle"),
         ("bearing", "lever"), ("bearing", "cradle"), ("disc", "servo"), ("small horn", "servo"), ("cage", "roll servo"),
         ("hinge screw", "jaw frame"), ("jaw frame", "core"), ("jaw frame/stop", "core"), ("jaw link", "jaw frame"), ("jaw bearing", "jaw frame"),
         ("lid driver", "eye bracket"), ("lid", "eye bracket"), ("lid driver", "lid servo"), ("driver/horn", "lid servo"), ("crank", "fork"),
         ("crank", "brow servo"), ("brow shaft", "core"), ("yaw plate", "hub cap"), ("tube block", "cradle"),
         ("foot plate", "base"), ("foot plate", "magnet"))


SKIP = (("horn/", "servo"),)        # screws of a horn: the horn turns with them, but it is drawn as a part of the servo


def meant(one: str, two: str) -> bool:
    return any((a in one and b in two) or (a in two and b in one) for a, b in MEANT)


def at_rest(name: str) -> list[str]:
    a = getattr(model, name)()
    return a.check_screws(grip=model.GRIP) + a.check_overlaps()


@lru_cache(maxsize=None)            # the head has more than the 128 things that a cache keeps by itself
def _mesh(name: str, holder: str) -> manifold3d.Manifold:
    return mesh(getattr(model, holder)()[name].shape, 0.08)


def bodies(extra: tuple[Item, ...] = ()) -> dict[str, dict[str, manifold3d.Manifold]]:
    """The meshes of all parts of the head, by group. extra: parts that do not belong to the skeleton, a skin for example."""
    out: dict[str, dict[str, manifold3d.Manifold]] = {}
    for item in model.head().items:
        if item.group not in SPRINGS:                                   # their ends move with two groups
            out.setdefault(item.group, {})[item.name] = _mesh(item.name, "head")
    for item in extra:
        out.setdefault(item.group, {})[item.name] = mesh(item.shape, 0.08)
    return out


STOP = {**L.STOP, "jaw": L.JAW_STOP, "left_lid": L.LID_STOP, "right_lid": L.LID_STOP, "left_brow": L.BROW_STOP, "right_brow": L.BROW_STOP}
RANGE = {**L.RANGE, "jaw": L.JAW_RANGE}


def steps(joint: str, count: int, ends: dict[str, tuple[float, float]] = STOP) -> list[float]:
    """From one hard stop to the other, with zero and `count` places in all."""
    lo, hi = ends[joint]
    half = count // 2
    return sorted({lo * k / half for k in range(1, half + 1)} | {0.0} | {hi * k / half for k in range(1, half + 1)})


COUNT = {"neck_pitch": 9, "neck_yaw": 9, "neck_roll": 7, "jaw": 7, "left_lid": 13, "right_lid": 13, "left_brow": 9, "right_brow": 9}


def poses(joints: tuple[str, ...], count: dict[str, int] = COUNT, legs: bool = False) -> Iterator[dict[str, float]]:
    """All mixtures of the angles in the table, up to the hard stops, which lie 3 degrees behind the range of the program.
    Those that the guard forbids are taken back to its edge. legs: only what the program may do beside front legs."""
    seen = set()
    for angles in product(*(steps(j, count[j], RANGE if legs else STOP) for j in joints)):
        pose = room.within(dict(zip(joints, angles)), "neck_pitch", 0.0 if legs else 3.0, legs)
        pose = {j: float(q) for j, q in pose.items()}
        if (key := tuple(round(q, 3) for q in pose.values())) not in seen:
            seen.add(key)
            yield pose


def between(gap_at: Callable[[dict[str, float], float], float], gap: float, pose: dict[str, float], legs: bool = False
            ) -> tuple[float, dict[str, float]]:
    """Walks from one pose of the table to the smallest gap near it. gap_at: the gap in a pose, looked for up to a distance.
    legs: as in poses()."""
    places = {j: steps(j, COUNT[j], RANGE if legs else STOP) for j in pose}
    ends = {j: (at[0], at[-1]) for j, at in places.items()}
    half = {j: (high - low) / (2 * len(places[j]) - 2) for j, (low, high) in ends.items()}
    return room.walk(gap_at, gap, pose, half, ends, 0.0 if legs else 3.0, legs)


def pairs() -> Iterator[tuple[str, str, tuple[str, ...]]]:
    """Which groups to compare, and over which joints."""
    neck, skull = list(ON_NECK), list(ON_SKULL)
    for i, one in enumerate(neck):
        for two in neck[i + 1:]:
            joints = set(ON_NECK[one]) | set(ON_NECK[two])
            if "neck_pitch" in ON_NECK[one] and "neck_yaw" in joints and one == "neck_pitch" or {one, two} <= {
                    "neck_yaw", "yaw lever", "left yaw link", "right yaw link"}:
                joints -= {"neck_pitch"}                        # both nod together
            yield one, two, tuple(j for j in L.POSE if j in joints)
        for two in skull:
            joints = {*ON_NECK[one], *NECK, *ON_SKULL[two]}
            if one in ("neck_pitch", "yaw lever", "left yaw link", "right yaw link"):
                joints -= {"neck_pitch"}
            if one == "neck_yaw":
                joints -= {"neck_pitch", "neck_yaw"}
            yield one, two, tuple(j for j in L.POSE if j in joints)
    for i, one in enumerate(skull):
        for two in skull[i + 1:]:
            yield one, two, tuple(j for j in L.POSE if j in {*ON_SKULL[one], *ON_SKULL[two]})


def gaps(only: str = "", extra: tuple[Item, ...] = ()) -> dict[tuple[str, str], tuple[float, dict[str, float]]]:
    """Smallest gap of every pair of things that move against each other, and the pose. Negative: they share so many mm3.

    only: the name of one group. With extra parts it looks only at pairs with one of them."""
    if only and only not in {*ON_NECK, *ON_SKULL}:
        raise ValueError(f"no group {only}. There are: " + ", ".join((*ON_NECK, *ON_SKULL)))
    every, new = bodies(extra), {i.name for i in extra}
    best: dict[tuple[str, str], tuple[float, dict[str, float]]] = {}
    size = {g: np.array([m.bounding_box() for m in things.values()]) for g, things in every.items()}
    for one, two, joints in pairs():
        if only and only not in (one, two):
            continue
        names1, names2 = list(every[one]), list(every[two])

        def gap_at(p: int, q: int, pose: dict[str, float], reach: float) -> float:
            move = np.linalg.inv(L.where(one, pose)) @ L.where(two, pose)
            body, moved = every[one][names1[p]], every[two][names2[q]].transform(move[:3, :4])
            gap = body.min_gap(moved, reach) if reach > 0 else 0.0
            return gap if gap > 0 else -(body ^ moved).volume()

        def left_out(p: str, q: str) -> bool:
            return bool(new) and not new & {p, q} or any((a in p and b in q) or (a in q and b in p) for a, b in SKIP)
        # The smallest gap that was found so far. A pair is looked at again only where the boxes around both are closer than that
        least = np.array([[-np.inf if left_out(p, q) else REACH for q in names2] for p in names1])
        nearest: dict[tuple[int, int], list[dict[str, float]]] = {}
        for pose in poses(joints):
            move = np.linalg.inv(L.where(one, pose)) @ L.where(two, pose)
            # quick look: boxes round the turned boxes
            middle, half = (size[two][:, :3] + size[two][:, 3:]) / 2, (size[two][:, 3:] - size[two][:, :3]) / 2
            middle, half = middle @ move[:3, :3].T + move[:3, 3], half @ np.abs(move[:3, :3]).T
            lo, hi = middle - half, middle + half
            apart = (np.maximum(size[one][:, None, :3], lo[None]) - np.minimum(size[one][:, None, 3:], hi[None])).max(2)
            for p, q in zip(*np.nonzero((apart < np.maximum(least, 0)) & (least > -np.inf))):
                gap = gap_at(p, q, pose, least[p, q])
                if gap < least[p, q]:
                    least[p, q] = gap
                    nearest[p, q] = [pose, *nearest.get((p, q), [])][:2]
        for (p, q), starts in nearest.items():
            found = [(least[p, q], starts[0])]
            if joints and not meant(names1[p], names2[q]):
                for pose in starts:                                 # the pose with the smallest gap, and the one before
                    found.append(between(lambda trial, reach: gap_at(p, q, trial, reach), gap_at(p, q, pose, REACH), pose))
            best[names1[p], names2[q]] = min(found, key=lambda f: f[0])
    return best


def moving(only: str = "", show: float = 1.0, extra: tuple[Item, ...] = ()) -> list[str]:
    wrong = []
    for (one, two), (gap, pose) in sorted(gaps(only, extra).items(), key=lambda e: e[1][0]):
        where = ", ".join(f"{j} {q:.3g}" for j, q in pose.items() if abs(q) > 1e-9) or "zero"
        fine = meant(one, two)
        text = f"{gap:.2f} mm" if gap >= 0 else f"share {-gap:.1f} mm3"
        if gap < (-1.0 if fine else LEAST - FACETS):
            wrong.append(f"{one} / {two}: {text} at {where}")
        elif gap < show and not fine:
            print(f"   {one} / {two}: {text} at {where}")
    return wrong


# --- Springs between two parts that move against each other --------------------------------------------------------------

# group and end at each side, outside, length of a hook, joints, and the parts that the hooks hold on to
SPRINGS = {
    "balance spring": (("trunk", (n.HOOK_X + n.SPRING_EYE[0], n.SPRING_Y, n.SPRING_EYE[1])),
                       ("neck_pitch", (L.PX + n.SPRING_LUG[0], n.SPRING_Y, L.PZ + n.SPRING_LUG[1])), b.BALANCE_SPRING, NECK,
                       ("spring hook", "spring post")),
    "jaw spring": (("neck_roll", (k.JAW_SPRING[0], sum(k.STRUT_Y) / 2, k.JAW_SPRING[1])), ("jaw", (j.SPRING_AT[0], sum(k.STRUT_Y) / 2, j.SPRING_AT[1])),
                   b.JAW_SPRING, ("jaw",), ()),
}


def spring_ends(name: str, pose: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
    (one, p), (two, q) = SPRINGS[name][:2]
    return (L.where(one, pose) @ (*p, 1.0))[:3], (L.where(two, pose) @ (*q, 1.0))[:3]


def springs(least: float = 0.25, aside: float = 1.5) -> list[str]:
    """The coils of both springs against everything else. Their hooks are not drawn. In the range that the program uses they
    touch nothing. From there to the hard stops, where only a hand gets, something may push them aside: with 1.5 mm in the
    middle of its length even the balance spring pushes back with only 3 N."""
    wrong, every = [], bodies()
    for name, (_, _, s, joints, holders) in SPRINGS.items():
        def coils(pose: dict[str, float], thinner: float) -> manifold3d.Manifold:
            a, b_ = spring_ends(name, pose)
            way = (b_ - a) / np.linalg.norm(b_ - a)
            side = np.cross(way, (0.0, 1.0, 0.0))
            side /= np.linalg.norm(side)
            place = np.column_stack([side, np.cross(way, side), way, a + way * s["hook"]])
            return manifold3d.Manifold.cylinder(np.linalg.norm(b_ - a) - 2 * s["hook"], s["d"] / 2 - thinner, quality=48).transform(place)
        for where, thinner in (("in its range", 0.0), ("at the stops", aside)):
            def used(pose: dict[str, float]) -> dict[str, float]:
                """The stops belong to the ends of the range."""
                ends = {j: (room.JOINTS[j]["range_deg"], room.JOINTS[j]["stop_deg"]) for j in pose}
                return pose if thinner else {j: q * ends[j][0][q > 0] / ends[j][1][q > 0] for j, q in pose.items()}
            for group, things in every.items():
                turns = tuple(q for q in joints if group in ON_SKULL or q in ("neck_pitch", *ON_NECK[group]))
                seen = [(pose, coils(used(pose), thinner).transform(np.linalg.inv(L.where(group, used(pose)))[:3, :4])) for pose in poses(turns)]
                boxes = np.array([c.bounding_box() for _, c in seen])
                for other, body in things.items():
                    size = np.array(body.bounding_box())
                    apart = np.maximum(boxes[:, :3] - size[3:], size[:3] - boxes[:, 3:]).max(1)
                    if other.startswith(holders or "?") or apart.min() > 1.5:
                        continue

                    def gap_to(moved: manifold3d.Manifold, reach: float) -> float:
                        gap = body.min_gap(moved, reach) if reach > 0 else 0.0
                        return gap if gap > 0 else -(body ^ moved).volume()

                    def gap_at(pose: dict[str, float], reach: float) -> float:
                        return gap_to(coils(used(pose), thinner).transform(np.linalg.inv(L.where(group, used(pose)))[:3, :4]), reach)
                    gap, starts = 3.0, []
                    for k in np.argsort(apart):
                        if apart[k] < max(gap, 0.0) and (new := gap_to(seen[k][1], gap)) < gap:
                            gap, starts = new, [seen[k][0], *starts][:2]
                    if starts:
                        gap, pose = min([(gap, starts[0]), *(between(gap_at, gap_at(q, 3.0), q) for q in starts)], key=lambda f: f[0])
                        line = f"{name} / {other}, {where}: " + (f"{gap:.2f} mm" if gap >= 0 else f"share {-gap:.1f} mm3") + " at " + (
                            ", ".join(f"{q} {v:.3g}" for q, v in used(pose).items() if abs(v) > 1e-9) or "zero")
                        if gap < (0.0 if thinner else least):
                            wrong.append(line)
                        elif gap < 1.0:
                            print("   " + line)
    return wrong


# --- On the robot -------------------------------------------------------------------------------------------------------

LEGS = 5.0                      # mm that the bare head keeps from the front legs, wherever they may stand. A skin needs them


def near_the_legs(reach: float = 12.0) -> dict[str, tuple[float, dict[str, float]]]:
    """Smallest gap between each group and both front legs, and the pose. Legs and head go wherever the software allows. A hand
    can push the head further, up to its stops: then its skin meets a leg, and a clutch slips."""
    legs, best = room.legs_near("fore"), {}
    box = np.array(legs.bounding_box())
    for group, things in bodies().items():
        body = room.union(things.values())
        corners = np.array(body.bounding_box()).reshape(2, 3)
        corners = np.array([(*c, 1.0) for c in product(*corners.T)])
        joints = {*NECK, *ON_SKULL[group]} if group in ON_SKULL else set(ON_NECK[group])

        def gap_at(pose: dict[str, float], most: float) -> float:
            moved = body.transform(L.where(group, pose)[:3, :4])
            gap = legs.min_gap(moved, most) if most > 0 else 0.0
            return gap if gap > 0 else -(legs ^ moved).volume()
        gap, starts = reach, []
        for pose in poses(tuple(j for j in L.POSE if j in joints and "lid" not in j and "brow" not in j), legs=True):
            at = corners @ L.where(group, pose)[:3].T
            if (np.maximum(at.min(0), box[:3]) - np.minimum(at.max(0), box[3:])).max() < max(gap, 0.0) and (new := gap_at(pose, gap)) < gap:
                gap, starts = new, [pose, *starts][:2]
        if starts:
            best[group] = min([(gap, starts[0]), *(between(gap_at, gap_at(pose, reach), pose, legs=True) for pose in starts)], key=lambda f: f[0])
    return best


def outside_its_room() -> list[str]:
    """Parts of the neck that leave the boxes of robot/expression.yaml while it nods."""
    wrong, kept, every = [], room.neck(), bodies()
    for group in ("port", "trunk", "pitch lever", "upper pitch link", "lower pitch link", "neck_pitch"):
        for pose in poses(ON_NECK[group]):
            for name, body in every[group].items():
                out = (body.transform(L.where(group, pose)[:3, :4]) - kept).volume()
                if out > 1.0:
                    wrong.append(f"{name}: {out:.0f} mm3 outside of the room for the neck at {pose}")
    for pose in poses(("neck_pitch",)):
        ends = np.array(spring_ends("balance spring", pose))
        coils = room.union(manifold3d.Manifold.sphere(b.BALANCE_SPRING["d"] / 2, 24).translate(e) for e in ends).hull()
        if (coils - kept).volume() > 1.0:
            wrong.append(f"balance spring: outside of the room for the neck at {pose}")
    return wrong


def on_the_robot() -> list[str]:
    wrong = outside_its_room()
    for group, (gap, pose) in sorted(near_the_legs().items(), key=lambda e: e[1][0]):
        line = f"{group} / front legs: {gap:.1f} mm at " + ", ".join(f"{q} {v:.3g}" for q, v in pose.items())
        if gap < LEGS:
            wrong.append(line)
        else:
            print("   " + line)
    return wrong


def main() -> int:
    what = sys.argv[1:] or ["unit", "moving", "springs", "robot"]
    wrong = []
    for name in what:
        kind, _, only = name.partition("=")
        found = {"moving": lambda: moving(only), "springs": springs, "robot": on_the_robot}.get(kind, lambda: at_rest(kind))()
        print(f"{name}: {len(found) or 'nothing'} wrong", flush=True)
        for line in found:
            print("   " + line, flush=True)
        wrong += found
    return 1 if wrong else 0


if __name__ == "__main__":
    raise SystemExit(main())
