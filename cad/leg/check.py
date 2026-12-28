# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks that the leg can be put together, moves freely up to its stops, and stays clear of everything around it.

    python -m cad.leg.check            both drives for the knee, in two processes; writes check.json
    python -m cad.leg.check --quick    X4 only, coarse steps, as in the tests; writes nothing

Every check returns a list of problems. An empty list is a pass.
"""

from __future__ import annotations

import itertools
import json
import math
import multiprocessing
import sys
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import manifold3d
import numpy as np
from scipy.ndimage import grey_dilation

from cad.common import frame
from cad.common.assembly import Assembly, Item, _place, _turn
from cad.common.clearance import mesh
from cad.common.fasteners import FLAT, SOCKET, Screw
from cad.common.lost import lost
from cad.common.part import Part

from . import cables
from . import layout as L
from . import model as M
from .assembly import as_json, changes, fingerprint, leg, zero_pins
from .steps import STEPS, present
from .sweep import Body, Gap, bodies, body, closest, gaps

RESULT = Path(__file__).with_name("check.json")
VARIANTS = (("X4", "X4"), ("X4", "X6"))     # drives at the hip pitch and at the knee
AIR = 0.9                                   # mm between machined parts that pass each other, up to the hard stops
SOFT_AIR = 1.2                              # the same where one of them is printed
CLOSE = {                                   # pairs with a gap of their own
    # the rod's eyes fill their slots, so that the rod stays square to its pins
    ("rod", "crank"): 0.15, ("rod", "link box"): 0.15, ("rod", "link cover"): 0.15,
    ("crank bearing", "crank"): 0.7,        # along the axis
    # the foot is held sideways by the ends of its two bushings
    ("ankle bushing 1", "link box"): 0.35, ("ankle bushing 2", "link cover"): 0.15,
    ("ankle pin", "foot core"): 0.95,       # the bushing between them is 1 mm thick
    # beside the stop blocks, when metal meets metal
    ("top plate", "outer plate"): 0.35, ("top plate", "inner plate"): 0.35,
    ("rear wall", "outer plate"): 0.35, ("rear wall", "inner plate"): 0.35,
    # the crank turns in the hole of the outer plate, as the drive's own hub does. The flange for an X6 is as round
    ("outer plate", "crank"): 0.7, ("link frame", "crank"): 0.7}
# Reach of the sole from the line knee to ankle, 47.32 mm. The clash guard in robot.yaml counts on it.
LINE_LIMIT = math.hypot(L.SOLE_STRAIGHT / 2, L.SOLE_DROP) + L.SOLE_R
ANKLE = L.ROBOT["geometry"]["foot"]["ankle_range_deg"]


def spread(low: float, high: float, n: int) -> list[float]:
    return [low + (high - low) * k / (n - 1) for k in range(n)]


def hard(kind: str) -> tuple[float, float]:
    (_, low), (_, high) = L.limits(kind)
    return low, high


# --- screws, pins and the way in --------------------------------------------------------------------------------------

def with_stand(a: Assembly) -> Assembly:
    """The leg plus the four slot nuts of the stand, so that the interface screws have a thread to end in."""
    whole = Assembly(a.name + " on the stand")
    whole.items = list(a.items)
    for n, (x, z) in enumerate(L.INTERFACE):
        whole.add(f"slot nut {n + 1}", frame.slot_nut("M6"),
                  cq.Plane(origin=(x, L.SPINE[0], z), xDir=(0, 0, 1), normal=(0, 1, 0)).location, group="hip", step=1)
    return whole


# These two end in a thin plate: so many diameters of thread hold them. `strength.py` counts them.
SHORT_THREADS = {"front axle/clamp/1": 0.65, "outer axle/clamp/1": 0.8}


def screws(a: Assembly) -> list[str]:
    all_ = with_stand(a)
    return (all_.check_screws(only=frozenset(i.name for i in all_.items) - set(SHORT_THREADS))
            + [p for name, grip in SHORT_THREADS.items()
               for p in all_.check_screws(only=frozenset((name,)), grip=grip)])


# Pieces of hardened shaft (h6), and in how many holes each has to sit how deep, in mm. They slide in everywhere and are
# held by glue or, at the ankle, by a set screw.
SHAFTS = {"knee pin": (("link box", 14.0), ("link cover", 2.9)), "ankle pin": (("link box", 7.5), ("link cover", 2.9)),
          "link rod pin": (("link box", 1.9), ("link cover", 1.9)), "crank rod pin": (("crank", 3.8), ("crank", 3.8)),
          "crank journal": (("crank", 9.8),)}
CATCHERS = ("front spine dowel",)           # with room in the second part: they only stop it if its screws slip
# These slide by hand in every hole: nobody may hammer on a drive.
BY_HAND = ("roll drive dowel", "pitch drive dowel", "knee drive dowel", "roll hub dowel", "pitch hub dowel")


def dowels(a: Assembly) -> list[str]:
    """Every dowel sits in the holes of two parts, at least 0.6 diameters or 2.9 mm deep in each, and does not stand
    out. What fits a dowel is at most 0.15 mm larger; holes with more room only hide its end. It is tight in one part,
    those of BY_HAND in none: two tight holes would only meet by luck."""
    problems = []
    holes_ = [(i.name, f) for i in a.items for f in i.features() if f.kind == "hole" and not f.thread]
    for item in a.items:
        if not getattr(item.thing, "id", "").startswith("ISO8734"):
            continue
        d, long = (float(x) for x in item.thing.id.split("-")[1].split("x"))
        middle, along = np.array(_place(item.loc, (0, 0, 0))), np.array(_turn(item.loc, (0, 0, 1)))
        spans: dict[str, tuple[float, float]] = {}
        fits, tight = set(), set()
        for owner, f in holes_:
            name = owner
            if not d - 1e-6 <= f.d <= d + M.CATCH + 0.01 or abs(abs(along @ np.array(f.into)) - 1) > 1e-6:
                continue
            offset = np.array(f.at) - middle
            if np.linalg.norm(offset - along * (offset @ along)) > 0.06:
                continue
            ends = sorted((offset @ along, offset @ along + f.depth * (along @ np.array(f.into))))
            low, high = max(ends[0], -long / 2), min(ends[1], long / 2)
            if high > low:
                spans[name] = (ends[0], ends[1])
                fits |= {name} if f.d <= d + 0.15 or item.name.startswith(CATCHERS) else set()
                tight |= {name} if f.fit == "H7" else set()
        deep = {n: min(hi, long / 2) - max(lo, -long / 2) for n, (lo, hi) in spans.items() if n in fits}
        if sum(v >= min(0.6 * d, 2.9) - 0.15 for v in deep.values()) < 2:
            found = {n: round(float(v), 1) for n, v in deep.items()}
            problems.append(f"{item.name}: {item.thing.id} sits in {found}")
        if len(tight) != (0 if item.name.startswith(BY_HAND) else 1):
            problems.append(f"{item.name}: {item.thing.id} is tight in {sorted(tight) or 'no part'}")
        for end in (-long / 2, long / 2):
            if not any(lo - 0.6 <= end <= hi + 0.6 for lo, hi in spans.values()):
                problems.append(f"{item.name}: {item.thing.id} stands out of its hole")
    return problems


def shafts(a: Assembly) -> list[str]:
    """Every pin that is a piece of shaft sits in its holes, and does not stand on the bottom of a blind one."""
    problems = []
    for name, wants in SHAFTS.items():
        pin_ = a[name]
        d, long = (float(x) for x in pin_.thing.id.removeprefix("SHAFT-HARD-").split("H6x"))
        middle, along = np.array(_place(pin_.loc, (0, 0, 0))), np.array(_turn(pin_.loc, (0, 0, 1)))
        for owner in dict(wants):
            need = [deep for o, deep in wants if o == owner]
            found = []
            for f in a[owner].features():
                offset = np.array(f.at) - middle
                if abs(f.d - d) > 0.1 or f.thread or np.linalg.norm(offset - along * (offset @ along)) > 0.06:
                    continue
                if f.kind == "hole" and abs(abs(along @ np.array(f.into)) - 1) < 1e-6:
                    ends = sorted((offset @ along, offset @ along + f.depth * (along @ np.array(f.into))))
                    found.append(min(ends[1], long / 2) - max(ends[0], -long / 2))
            if len(found) < len(need) or min(sorted(found, reverse=True)[:len(need)]) < min(need):
                problems.append(f"{name} sits {[round(float(v), 1) for v in found]} mm deep in {owner}, needs {need}")
    screw, lock = a["ankle set screw 1"], next(f for f in a["link box"].features() if f.tag == "lock")
    pin_ = a["ankle pin"].shape
    if not 0.0 <= pin_.distance(screw.shape) < 0.2 or lock.depth < 3.9:
        problems.append("the set screw does not reach the ankle pin")
    return problems


def overlaps(a: Assembly) -> list[str]:
    return a.check_overlaps()


TABLES = {s.key: s.table for s in STEPS}


def _bar(at, along, radius: float, length: float) -> manifold3d.Manifold:
    return mesh(cq.Solid.makeCylinder(radius, length, cq.Vector(*at), cq.Vector(*along)), 0.05, 0.3)


BLADE = {("rear wall", "hub"): 125.0}       # these screws are reached through the front wall
BLADE_L = 60.0
SWING = ("inner plate/hub/", (-34.0, 0.0, 34.0))        # for these the leg is swung to one of these pitch angles


def tools(a: Assembly) -> list[str]:
    """A straight hex key must reach every screw when it is put in. Within a step, parts go in as `assembly.py` lists
    them. The screws of the pitch hub are reached beside the outer arm or through its holes, each with the leg swung to
    another angle."""
    problems = []
    solids = {i.name: mesh(i.shape, 0.1, 0.4) for i in a.items}
    group = {i.name: "foot" if i.group == "springs" else i.group for i in a.items}
    for place, item in enumerate(a.items):
        if not isinstance(item.thing, Screw):
            continue
        screw, here = item.thing, present(item.step)
        head = (SOCKET if screw.head == "socket" else FLAT)[screw.size][1] if screw.head == "socket" else 0.0
        out = _turn(item.loc, (0, 0, 1))
        start = _place(item.loc, (0, 0, head + 0.2))
        length = next((v for (holder, tag), v in BLADE.items() if item.name.startswith(f"{holder}/{tag}/")), BLADE_L)
        blade = _bar(start, out, screw.key / math.sqrt(3) + 0.25, length)
        near = [o for n, o in enumerate(a.items) if o is not item and o.step in here
                and not (o.step == item.step and n > place and not isinstance(o.thing, Screw))]
        hits = []
        for angle in SWING[1] if item.name.startswith(SWING[0]) else (0.0,):
            back = np.linalg.inv(L.place(item.group, (0.0, angle, 0.0, 0.0)))
            for other in near:
                there = (back @ L.place(group[other.name], (0.0, angle, 0.0, 0.0)))[:3, :4]
                if blade.min_gap(solids[other.name].transform(there), 0.5) <= 0:
                    hits.append(other.name)
                    break
            else:
                hits = []
                break
        problems += [f"{item.name}: a key {length:g} mm long hits {name} at step {item.step}" for name in hits[:1]]
    return problems


# The way of a part or a sub-assembly from its place to where it is free: direction and mm, one after the other. The
# stand's check reads the first three too (cad/stand/reach.py).
WAYS_OUT = {
    "pitch drive": (((0, -1, 0), 4.5), ((1, 0, 0), 3.0), ((0, 0, -1), 150.0)),      # forward, past the lower roll stop
    "yoke frame": (((1, 0, 0), 70.0),),
    "leg": (((0, 1, 0), 4.8), ((0, 0, -1), 90.0)),      # off its dowels, then down between the drive plate and the arm
    "bulkhead": (((1, 0, 0), 30.0),),
    "front stub axle": (((1, 0, 0), 30.0),),
    "outer stub axle": (((0, 1, 0), 30.0),),
    "rod pin": (((0, -1, 0), 40.0),),
    "inner plate": (((0, -1, 0), 40.0),),
    "front guard": ((_turn(L.thigh(0), (0, 1, 0)), 70.0),),
    "knee bumper": (((0, 1, 0), 30.0),),
}


def ways_in(a: Assembly) -> list[str]:
    """Drives, sub-assemblies and guards are moved in along a straight line. Nothing may be in the way."""
    # what moves, and the step
    moves = {
        "pitch drive": (lambda i: i.name == "pitch drive", "pitch drive"),
        "yoke frame": (lambda i: TABLES[STEPS[i.step - 1].key] == "yoke", "hang yoke"),
        "bulkhead": (lambda i: i.name in ("front bulkhead", "front bearing"), "bulkhead"),
        "front stub axle": (lambda i: i.name == "front axle", "bulkhead"),
        "leg": (lambda i: TABLES[STEPS[i.step - 1].key] in ("thigh", "link"), "hang leg"),
        "outer stub axle": (lambda i: i.name == "outer axle", "hang leg"),
        "rod pin": (lambda i: i.name == "crank rod pin", "hang rod"),
        "inner plate": (lambda i: i.name in ("inner plate", "inner knee bearing", "crank bearing"), "close thigh"),
        "front guard": (lambda i: i.name == "front guard", "guards"),
        "knee bumper": (lambda i: i.name == "knee bumper", "guards"),
    }
    problems = []
    keys = [s.key for s in STEPS]
    for what, (chosen, step) in moves.items():
        same = keys.index(step) + 1
        here = present(same)
        moving = [i for i in a.items if chosen(i)]
        taken = {i.name for i in moving}
        def stands(i: Item) -> bool:
            """Is it there already? The hip's parts of the same step are, when the yoke's frame comes."""
            return i.step in here and i.name not in taken and (
                i.step < same or i.group == "hip" and what == "yoke frame")
        still = [i for i in a.items if stands(i)]
        one = manifold3d.Manifold.batch_boolean([mesh(i.shape, 0.1, 0.4) for i in moving], manifold3d.OpType.Add)
        rest = [(i.name, mesh(i.shape, 0.1, 0.4)) for i in still]
        shift = np.zeros(3)
        hits = set()
        # Fitted parts touch where they end up: what the coarse meshes share there does not count.
        at_rest = {other: (one ^ solid).volume() if one.min_gap(solid, 0.2) <= 0 else 0.0 for other, solid in rest}
        for direction, length in WAYS_OUT[what]:
            count = max(3, int(length / 1.5))
            for k in range(1, count + 1):
                at = shift + np.array(direction) * length * k / count
                moved = one.translate(at.tolist())
                for other, solid in rest:
                    if moved.min_gap(solid, 0.2) <= 0 and (moved ^ solid).volume() > 1.3 * at_rest[other] + 1.0:
                        hits.add(other)
            shift = shift + np.array(direction) * length
        problems += [f"{what} cannot be moved in: {other} is in the way" for other in sorted(hits)]
    return problems


# --- holes and walls --------------------------------------------------------------------------------------------------

WALL = 1.4                                  # mm that must stand all round a thread or a fitted hole


def holes(parts: list[Part]) -> list[str]:
    """Every part is one piece, and every thread and every fitted hole really lies in material: a hole that leaves the
    part sideways holds nothing. `check_screws` compares holes with each other and cannot see this."""
    problems = []
    for part in parts:
        solid = part.solid.val()
        pieces = len(part.solid.solids().vals())
        if pieces != 1:
            problems.append(f"{part.number} falls into {pieces} pieces")
        elif not solid.isValid():
            problems.append(f"{part.number}: its surface is not closed")
        for f in part.features:
            if f.kind != "tap" and not f.fit:
                continue
            r = f.cut_d / 2 + 0.05
            at, into = cq.Vector(*f.at), cq.Vector(*f.into)
            sink = max(f.counterbore[1] if f.counterbore else 0.0, 0.3)
            long = f.depth - sink - (0.3 if f.through else 0.0)
            outer, inner = (cq.Solid.makeCylinder(d, long, at + into * sink, into) for d in (r + WALL, r))
            shell = outer.cut(inner)
            share = shell.intersect(solid).Volume() / shell.Volume()
            if share < 0.93:                # crossing holes, such as the one that pushes a pin out, take a little
                where = ", ".join(f"{c:.1f}" for c in f.at)
                problems.append(f"{part.number}: only {100 * share:.0f} % of a {WALL:g} mm wall stands round "
                                f"{f.text()} at ({where})")
    return problems


def lost_shapes() -> list[str]:
    """Cuts, joins and sweeps that the modeler has lost without an error, in every part."""
    made_parts()                            # now `MAKERS` knows all of them
    makers = {" ".join(str(word) for word in key): make for key, make in M.MAKERS.items()} | {"sole_mold": M.sole_mold}
    return [f"{name}: {text}" for name, make in makers.items() for text in lost(make)]


# --- moving -----------------------------------------------------------------------------------------------------------
# Parts that touch because one turns on the other. The names on the right are beginnings: "knee washer" means all four.
RUNS_ON = {
    "front bearing": ("front axle",), "arm bearing": ("outer axle",), "crank bearing": ("crank journal",),
    "outer knee bearing": ("knee pin", "knee washer"), "inner knee bearing": ("knee pin", "knee washer"),
    "outer plate": ("knee washer",), "inner plate": ("knee washer",),
    "roll drive": ("roll disc", "rear wall/hub", "roll hub dowel"),
    "pitch drive": ("pitch disc", "inner plate/hub", "pitch hub dowel"),
    "knee drive": ("crank",),
    "upper rod bushing": ("crank rod pin",), "lower rod bushing": ("link rod pin",), "ankle bushing": ("ankle pin",),
}
LINK = ("link box", "link cover")
# joint, which end of its range, the rubber, the metal behind it, what they meet
STOPS = (("roll", 1, "roll out stop rod", "roll out stop", ("rear wall", "stop pad")),
         ("roll", 0, "roll in stop rod", "roll in stop", ("rear wall", "stop pad")),
         ("pitch", 1, "back stop rod", "link frame", ("rear wall",)),
         ("pitch", 0, "front stop rod", "link frame", ("top plate",)),
         ("flexion", 1, "bent stop rod", "link frame", LINK),
         ("flexion", 0, "straight stop rod", "straight stop", LINK))
PLACE = {"roll": 0, "pitch": 1, "flexion": 2}


def wanted(all_bodies: list[Body]) -> list[tuple[str, str]]:
    """Pairs that are meant to touch: bushings on their pins, stops, the link's tongue in the foot at ±22 degrees."""
    names = [b.name for b in all_bodies]
    pairs = [(a, n) for a in names for n in names if n.startswith(RUNS_ON.get(a.rstrip(" 12"), ("-",)))]
    pairs += [(part, other) for _, _, rubber, metal, others in STOPS for part in (rubber, metal) for other in others]
    # screws inside the pad: the real rubber stays outside
    pairs += [(rubber, "stop pad/pad") for _, _, rubber, _, _ in STOPS]
    return pairs + [("foot core", name) for name in LINK]


def motion(fine: int = 2) -> list[tuple[str, str, list]]:
    """Pairs of groups and the poses that matter to them, all the way to the hard stops."""
    n = {1: (5, 7, 9, 3), 2: (7, 9, 14, 5), 3: (9, 13, 24, 5)}[fine]
    roll, pitch, flexion = hard("roll"), hard("pitch"), hard("flexion")
    r_, p_, f_, a_ = spread(*roll, n[0]), spread(*pitch, n[1]), spread(*flexion, n[2]), spread(*ANKLE, n[3])
    bend = [(0, 0, f, 0) for f in spread(*flexion, 12 * fine)]
    upper = [(0, p, f, 0) for p in p_ for f in f_]
    out = [("hip", "yoke", [(r, 0, 0, 0) for r in spread(*roll, 8 * fine)]),
           ("yoke", "thigh", [(0, p, 0, 0) for p in spread(*pitch, 8 * fine)])]
    out += [(one, two, bend) for one, two in itertools.combinations(("thigh", "crank", "rod", "shank"), 2)]
    out += [("shank", "foot", [(0, 0, 0, a) for a in spread(*ANKLE, 6 * fine)]),
            ("hip", "thigh", [(r, p, 0, 0) for r in r_ for p in p_])]
    out += [("yoke", g, upper) for g in ("crank", "rod", "shank")]
    out += [("yoke", "foot", [(0, p, f, a) for p in p_ for f in f_[::2] for a in ANKLE]),
            ("thigh", "foot", [(0, 0, f, a) for f in f_ for a in a_])]
    out += [("hip", g, [(r, p, f, 0) for r in (roll[0], 0.0, roll[1]) for p in p_[::2] for f in f_[::3]])
            for g in ("crank", "rod", "shank", "foot")]
    return out


def sweep(a: Assembly, fine: int = 2) -> dict[tuple[str, str], Gap]:
    found = bodies(a, 0.05)
    return gaps(found, motion(fine), reach=4.0, skip=wanted(found))


def tight(a: Assembly, found: dict[tuple[str, str], Gap], extra: float = 0.0) -> list[str]:
    """What comes too close. extra: list pairs that have up to this much more room than they need."""
    printed = {i.name for i in a.items if isinstance(i.thing, Part) and i.thing.process == "print"}
    problems = []
    for pair, g in sorted(found.items(), key=lambda i: i[1].distance):
        need = CLOSE.get(pair) or CLOSE.get(pair[::-1]) or (SOFT_AIR if printed & set(pair) else AIR)
        if 0.0 < g.distance < need + extra:
            g = closest(a, pair, g.pose)    # the meshes of the sweep lie up to 0.1 mm beside round faces
        if g.distance < need + extra:
            shared = f", they share {g.overlap:.1f} mm3" if g.overlap > 0 else ""
            problems.append(f"{pair[0]} and {pair[1]}: {g.distance:.2f} mm{shared} at {_pose(g.pose)}")
    return problems


def _pose(q) -> str:
    return "roll {:.0f}, pitch {:.0f}, flexion {:.0f}, ankle {:.0f}".format(*q)


def stops(a: Assembly) -> list[str]:
    """The rubber touches at stop_deg and the metal at hard_deg, both within 0.15 degrees."""
    problems, off = [], 0.15
    group = {i.name: i.group for i in a.items}
    solid = lru_cache(lambda name: mesh(a[name].shape, 0.01, 0.1))
    for kind, end, rubber, metal, others in STOPS:
        touch, meets = L.limits(kind)[end]
        sign = 1.0 if end else -1.0
        for part, angle in ((rubber, touch), (metal, meets)):
            state = []
            for q in (angle - sign * off, angle + sign * off):
                pose = [0.0] * 4
                pose[PLACE[kind]] = q
                back = np.linalg.inv(L.place(group[part], pose))
                state.append(any((solid(part) ^ solid(o).transform((back @ L.place(group[o], pose))[:3, :4])).volume()
                                 > 1e-3 for o in others))
            if state != [False, True]:
                problems.append(f"{part} should meet {others[0]} at {kind} {angle:g} degrees: touches before "
                                f"{state[0]}, after {state[1]}")
    return problems


def ankle_stops(a: Assembly) -> list[str]:
    """The link's tongue meets the foot at both ends of the ankle's swing."""
    problems = []
    core = mesh(a["foot core"].shape, 0.01, 0.1)
    for angle in ANKLE:
        for off, want in ((-0.4, False), (0.4, True)):
            pose = (0, 0, 0, angle + off * math.copysign(1, angle))
            for name in LINK:
                link = mesh(a[name].shape, 0.01, 0.1).transform(
                    (np.linalg.inv(L.place("foot", pose)) @ L.place("shank", pose))[:3, :4])
                if ((core ^ link).volume() > 1e-3) != want:
                    problems.append(f"foot core and {name}: contact at {pose[3]:.1f} degrees should be {want}")
    return problems


# --- plugs, floor and neighbours --------------------------------------------------------------------------------------

def plugs(a: Assembly, fine: int = 2) -> list[str]:
    """Nothing may reach into the room for the plugs of the three drives, in any pose. Both connectors of each drive are
    checked."""
    everything = bodies(a, 0.1)
    problems = []
    for joint, group in (("roll", "hip"), ("pitch", "yoke"), ("knee", "thigh")):
        item = a[f"{joint} drive"]
        space = item.thing.plug_space()
        for n, solid in enumerate(space.solids().vals()):
            room = body(f"plug {joint} {n}", f"plug {n + 1} of the {joint} drive",
                        mesh(solid.moved(item.loc), 0.1, 0.4))
            pairs = []
            for one, two, poses in motion(fine):
                if group in (one, two):
                    pairs.append((room.group, two if one == group else one, poses))
            pairs.append((room.group, group, [(0, 0, 0, 0)]))
            def where(g, q, room=room, group=group):
                return L.place(group if g == room.group else g, q)
            found = gaps([room, *everything], pairs, reach=0.5, skip=[(room.name, item.name)], place=where)
            problems += [f"{other} reaches into the room for {room.name}, {g.distance:.1f} mm away at {_pose(g.pose)}"
                         for (_, other), g in found.items()]
    return problems


# --- fingers ----------------------------------------------------------------------------------------------------------

def fingers(a: Assembly, d: float = 6.2) -> list[str]:
    """Can a straight rod of this diameter, coming from outside, touch crank or rod before it meets something that
    stands still beside them? Tried from 168 directions, at five knee angles, on a grid of 0.75 mm.

    Two things do not count. What turns round and smooth: the crank's end inside its bushing. And the way in from behind
    the knee: there the knee boot is, which is soft and not in the model."""
    cell, n, middle, near_knee = 0.75, 454, np.array([L.AXIS_U + 10.0, 0.0, 0.0]), 45.0
    rng = np.random.default_rng(0)
    (ux, uz), (nx, nz) = L.polar(1.0, L.THIGH_A), L.polar(1.0, L.THIGH_A + 90.0)
    turn = np.array([[ux, 0, uz], [nx, 0, nz], [0, 1, 0]])  # into the thigh's frame: down the leg, forward, outboard

    def cloud(group: str) -> np.ndarray:
        """Points all over the surface of a group."""
        out = []
        for b in all_bodies:
            if b.group != group:
                continue
            m = b.mesh.to_mesh()
            v, f = np.asarray(m.vert_properties)[:, :3].astype(float), np.asarray(m.tri_verts)
            p, q, r = (v[f[:, k]] for k in range(3))
            i = np.repeat(np.arange(len(f)), rng.poisson(1.25 * np.linalg.norm(np.cross(q - p, r - p), axis=1)))
            s, t = rng.random((2, len(i)))
            s, t = np.where(s + t > 1, (1 - s, 1 - t), (s, t))
            out += [v, p[i] + s[:, None] * (q - p)[i] + t[:, None] * (r - p)[i]]
        return np.vstack(out)

    all_bodies = bodies(a)
    still = cloud("thigh") @ turn.T
    clouds = {g: cloud(g) for g in ("crank", "rod")}
    def moved_to(flexion: float) -> dict[str, np.ndarray]:
        places = {g: L.place(g, (0, 0, flexion, 0)) for g in clouds}
        return {g: (points @ places[g][:3, :3].T + places[g][:3, 3]) @ turn.T for g, points in clouds.items()}
    poses = [(f, moved_to(f)) for f in spread(*hard("flexion"), 5)]
    step = np.arange(-int(d / 2 / cell), int(d / 2 / cell) + 1) * cell
    disc = np.hypot(*np.meshgrid(step, step)) <= d / 2
    problems = []
    for tilt, angle in itertools.product((0, 25, -25, 50, -50, 75, -75), range(0, 360, 15)):
        (ca, sa), (ct, st) = L.polar(1.0, angle), L.polar(1.0, tilt)
        look, e1 = np.array([ca * ct, sa * ct, st]), np.array([-sa, ca, 0.0])   # from the leg to the hand, and across
        e2 = np.cross(look, e1)

        def reach(points: np.ndarray) -> np.ndarray:
            """How far out along `look` a rod is stopped, for every place on the grid."""
            q = points - middle
            i, j = ((q @ e / cell + n / 2).astype(int) for e in (e1, e2))
            ok = (i >= 0) & (i < n) & (j >= 0) & (j < n)
            out = np.full((n, n), -1e4)
            np.maximum.at(out, (i[ok], j[ok]), (q @ look)[ok])
            return grey_dilation(out, footprint=disc)

        fixed = reach(still)
        for flexion, moved in poses:
            crank, rod = reach(moved["crank"]), reach(moved["rod"])
            for name, first, second in (("crank", fixed, crank), ("rod", np.maximum(fixed, crank), rod)):
                hit = np.argwhere((second > first + 0.7) & (second > -9e3))
                across = (hit + 0.5 - n / 2) * cell
                at = middle + across @ np.array([e1, e2]) + second[tuple(hit.T)][:, None] * look
                to_knee = np.array([L.THIGH_L, 0.0]) - at[:, :2]
                behind = (to_knee @ (ca, sa) > 0) & (abs(to_knee @ (sa, -ca)) < near_knee)
                past_knee = behind | (np.linalg.norm(to_knee, axis=1) < 75.0)
                in_bearing = (np.hypot(at[:, 0] - L.AXIS_U, at[:, 1]) < 15.0) & (at[:, 2] < L.THIGH_IN[0])
                at = at[~past_knee & ~in_bearing]
                if len(at):
                    u, v, y = at.mean(0)
                    problems.append(f"a finger reaches the {name} at u {u:.0f}, n {v:.0f}, y {y:.0f} with the knee at "
                                    f"{flexion:.0f} degrees")
    return problems


def _points(a: Assembly, groups: tuple[str, ...], skip: tuple[str, ...] = ()) -> dict[str, np.ndarray]:
    """Corners of the meshes of each group, n x 4, thinned out to those on the convex hull."""
    out = {}
    for g in groups:
        solids = [mesh(i.shape, 0.1, 0.4) for i in a.items if i.group == g and i.name not in skip]
        if solids:
            hull_ = manifold3d.Manifold.batch_hull(solids)
            xyz = np.asarray(hull_.to_mesh().vert_properties)[:, :3]
            out[g] = np.c_[xyz, np.ones(len(xyz))]
    return out


def lower_leg(a: Assembly) -> float:
    """How far the lower leg and the foot reach from the line knee to ankle, seen from the side, at any ankle angle. In
    mm."""
    reach = 0.0
    k, along = np.array(L.KNEE), np.array(L.ANKLE) - np.array(L.KNEE)
    for g, points in _points(a, ("shank", "foot")).items():
        for q in spread(*ANKLE, 9) if g == "foot" else (0.0,):
            p = (points @ L.place(g, (0, 0, 0, q)).T)[:, [0, 2]] - k
            t = np.clip(p @ along / (along @ along), 0, 1)
            reach = max(reach, float(np.linalg.norm(p - t[:, None] * along, axis=1).max()))
    return reach


def _hind_poses(n: int = 9) -> list[tuple[float, float]]:
    return [(p, f) for p in spread(*hard("pitch"), n) for f in spread(*hard("flexion"), n)]


def other_hind_leg(a: Assembly) -> float:
    """Air in mm between this leg and the robot's middle plane, in the worst pose. The right leg is the mirror image, so
    twice this lies between the two legs even if both swing inwards at the same moment."""
    least = 1e9
    roll = hard("roll")
    for g, points in _points(a, ("hip", "yoke", "thigh", "crank", "shank", "foot")).items():
        for r in roll if g != "hip" else (0.0,):
            for p, f in _hind_poses(7) if g != "hip" else ((0, 0),):
                for q in ANKLE if g == "foot" else (0.0,):
                    y = (points @ L.place(g, (r, p, f, q)).T)[:, 1]
                    least = min(least, float(y.min()) - L.CENTRE_Y)
    return least


def floor(a: Assembly) -> tuple[float, float]:
    """In mm, seen from the side: how much lower the sole reaches than any other part, at zero and over all poses in
    which the foot stands within 60 mm of the point below the hip. Below zero, the leg would stand on something else
    than its sole."""
    points = _points(a, ("yoke", "thigh", "crank", "shank", "foot"), skip=("sole",))
    sole = _points(a, ("foot",), skip=tuple(i.name for i in a.items if i.name != "sole"))["foot"]
    def clear(p: float, f: float) -> tuple[float, float]:
        # the foot lies flat on the floor as far as the ankle allows
        level = max(ANKLE[0], min(ANKLE[1], -(p + f)))
        low = float((sole @ L.place("foot", (0, p, f, level)).T)[:, 2].min())
        rest = min(float((pts @ L.place(g, (0, p, f, level)).T)[:, 2].min()) for g, pts in points.items())
        x = (L.place("foot", (0, p, f, 0)) @ np.array([L.ANKLE[0], 0, L.ANKLE[1], 1]))[0]
        return rest - low, x
    found = [clear(p, f) for p in spread(*hard("pitch"), 22) for f in spread(*hard("flexion"), 24)]
    return clear(0.0, 0.0)[0], min(c for c, x in found if abs(x) < 60.0)


def front_leg(a: Assembly) -> float:
    """Air in mm between this leg and the front leg of the same side, over all poses the clash guard of robot.yaml
    allows.

    The front leg does not exist yet. Its lower leg is taken as thick as the guard assumes for both, LINE_LIMIT to each
    side of the line elbow to ankle, and its elbow as a disc of 55 mm for an X6 with its plate. Seen from the side: the
    roll angles do not matter."""
    robot = L.ROBOT
    fore, legs = robot["geometry"]["fore"], robot["legs"]
    joints = {j["kind"]: j["hard_deg"] for j in robot["joints"] if j["leg"] == "fl"}
    hip = np.array([legs["fl"]["hip"][0] - legs["rl"]["hip"][0], legs["fl"]["hip"][2] - legs["rl"]["hip"][2]]) * L.MM
    def turn(degrees: float) -> np.ndarray:                 # positive pitch, seen in (x, z): the foot moves backward
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        return np.array([[c, s], [-s, c]])
    fronts = []
    for p in spread(*joints["pitch"], 9):
        for f in spread(*joints["flexion"], 9):
            elbow = hip + turn(p) @ np.array(fore["knee"]) * L.MM
            axis = hip + turn(p) @ np.array(fore["drive_axis"]) * L.MM
            tip = elbow + turn(p - f) @ np.array(fore["ankle"]) * L.MM      # its flexion axis points to -y
            fronts.append((elbow, tip, axis))
    points = _points(a, ("yoke", "thigh", "crank", "shank", "foot"))
    limit = robot["leg_clash_guard"]["min_distance"] * L.MM
    def to_line(p: np.ndarray, start: np.ndarray, end: np.ndarray) -> np.ndarray:
        d = end - start
        t = np.clip((p - start) @ d / (d @ d), 0, 1)
        return np.linalg.norm(p - start - t[:, None] * d, axis=1)
    least = 1e9
    for p, f in _hind_poses():
        moved = {g: (pts @ L.place(g, (0, p, f, 0)).T)[:, [0, 2]] for g, pts in points.items()}
        every = np.concatenate([m for g, m in moved.items() if g != "foot"])
        lower = L.place("shank", (0, p, f, 0))
        knee, ankle = ((lower @ np.array([x, 0, z, 1]))[[0, 2]] for x, z in (L.KNEE, L.ANKLE))
        for elbow, tip, axis in fronts:
            ends = min(to_line(np.array([knee, ankle]), elbow, tip).min(),
                       to_line(np.array([elbow, tip]), knee, ankle).min())
            if ends < limit:    # the firmware does not allow this pair of poses (crossed lines are nearer still)
                continue
            least = min(least,
                        float(to_line(every, elbow, tip).min()) - LINE_LIMIT,
                        float(np.linalg.norm(every - axis, axis=1).min()) - 55.0,
                        float(np.linalg.norm(every - elbow, axis=1).min()) - LINE_LIMIT)
    return least


def zero(a: Assembly) -> list[str]:
    """The zero pins go in at zero, with the whole leg and all guards in place, and touch only the holes made for
    them."""
    problems = []
    solids = [(i, mesh(i.shape, 0.02, 0.15)) for i in a.items]
    fitted = {"roll pin": ("roll plate", "rear wall"), "pitch pin": ("inner plate", "drive plate"),
              "knee pin": ("outer plate", "link box")}
    for name, shape in zero_pins():
        rod = mesh(shape, 0.02, 0.15)
        for item, solid in solids:
            shared = (rod ^ solid).volume() if rod.min_gap(solid, 0.1) <= 0 else 0.0
            if shared > (1.0 if item.name in fitted[name] else 0.0):
                problems.append(f"{name} runs into {item.name}: {shared:.1f} mm3")
        for n in fitted[name]:
            deep, hole = _length_inside(shape, a[n])
            if deep < min(3.5, hole - 0.01) or not hole:
                problems.append(f"{name} sits only {deep:.1f} mm deep in {n}")
    return problems


def zero_error() -> dict[str, tuple[float, float, float]]:
    """For each zero pin: its distance from the joint in mm, and how far from zero, in degrees, the pin may hold the
    joint. First as the root of the sum of squares of all tolerances, then if every one of them is used up in the same
    direction.

    Each entry is the largest sideways shift in mm: half the largest gap of a fit, or the tolerance of a hole's
    position."""
    dowel = (0.03 - 0.002) / 2              # a 3 mm m6 dowel, at least 0.002 thicker, in a hole +0.03
    pin = (0.012 + 0.008) / 2               # the zero pin: h6 in a 6 mm hole H7
    places = [0.02, 0.02, pin, pin]         # the zero hole in each of the two parts, and the pin in both
    drive = [*places, dowel, dowel, dowel, dowel]       # dowels in plate, housing, hub and moving part
    # play of the lined bushing (wall 0.980 to 1.005 by ISO 3547, in a hole H7, on a pin h6), and the pin glued into the
    # box
    knee = [*places, (0.018 + 0.040 + 0.009) / 2, (0.015 + 0.009) / 2]
    out = {}
    for name, r, shifts in (("Roll", math.hypot(*M.ZERO_ROLL), drive), ("Pitch", math.hypot(*M.ZERO_PITCH), drive),
                            ("Knee", M.ZERO_KNEE_R, knee)):
        out[name] = (r, math.degrees(math.hypot(*shifts) / r), math.degrees(sum(shifts) / r))
    return out


def _length_inside(shape: cq.Shape, item: Item) -> tuple[float, float]:
    """How far the pin reaches into the hole made for it, and how deep that hole is."""
    box = shape.BoundingBox()
    lo, hi = (box.xmin, box.xmax) if box.xlen > 50 else (box.ymin, box.ymax)
    axis = 0 if box.xlen > 50 else 1
    middle = shape.Center().toTuple()
    best = (0.0, 0.0)
    for f in item.features():
        aside = max(abs(f.at[k] - middle[k]) for k in range(3) if k != axis)
        if "zero" not in f.tag or abs(abs(f.into[axis]) - 1) > 1e-6 or aside > 0.05:
            continue
        ends = sorted((f.at[axis], f.at[axis] + f.into[axis] * f.depth))
        best = max(best, (min(hi, ends[1]) - max(lo, ends[0]), f.depth))
    return best


def measures(a: Assembly) -> dict[str, float]:
    """The distances above, in mm."""
    stands, bent = floor(a)
    return {"lower leg to its line": lower_leg(a), "leg to the robot's middle plane": other_hind_leg(a),
            "sole below the next part, at zero": stands, "sole below the next part, any pose": bent,
            "leg to the front leg": front_leg(a)}


LEAST = {"leg to the robot's middle plane": 1.0, "sole below the next part, at zero": 5.0,
         "sole below the next part, any pose": 5.0, "leg to the front leg": 5.0}


def distances(found: dict[str, float]) -> list[str]:
    """The measures against what they must be."""
    problems = [f"{what}: only {found[what]:.1f} mm, needs {least:g}"
                for what, least in LEAST.items() if found[what] < least]
    reach = found["lower leg to its line"]
    if reach > LINE_LIMIT + 0.05:
        problems.append(f"the lower leg reaches {reach:.1f} mm from its line, the clash guard counts on "
                        f"{LINE_LIMIT:.1f}")
    return problems


# --- all together -----------------------------------------------------------------------------------------------------

def variant(case: tuple[str, str, int]) -> dict:
    """The leg with these drives at pitch and knee: its problems, its smallest gaps and its distances to what is around
    it."""
    pitch, knee, fine = case
    a = leg(pitch, knee)
    moved = sweep(a, fine)
    smallest = sorted(moved.items(), key=lambda i: i[1].distance)[:12]
    found = {what: round(value, 2) for what, value in measures(a).items()}
    out = {"problems": screws(a) + dowels(a) + shafts(a) + overlaps(a) + stops(a) + tight(a, moved) + plugs(a, 1)
           + tools(a) + ways_in(a) + zero(a) + distances(found),
           "distances": found,
           "gaps": [[one, two, round(g.distance, 2), _pose(g.pose)] for (one, two), g in smallest]}
    if (pitch, knee) == VARIANTS[0]:
        out["problems"] += ankle_stops(a) + holes([*made_parts(), *M.sole_mold()]) + lost_shapes()
    out["problems"] += fingers(a)
    out["problems"] += cables.problems(a, 3 + fine)
    out["cables"] = cables.bends(knee)
    out["drives"] = f"{pitch} at pitch, {knee} at knee"
    out["problems"] = list(dict.fromkeys(out["problems"]))
    return out


def made_parts() -> list[Part]:
    """Every made part once: those of the X4 leg, then those that only an X6 needs. The knee boot is soft and not in the
    model."""
    out: dict[str, Part] = {}
    for v in VARIANTS:
        for item in leg(*v).items:
            if isinstance(item.thing, Part):
                out.setdefault(item.thing.number, item.thing)
    return [*out.values(), M.knee_boot()]


def made_for() -> dict[str, dict[str, list[float]]]:
    """What the results of a run belong to: the leg with the smallest drives and the one with the largest."""
    return {f"pitch {v[0]}, knee {v[1]}": fingerprint(leg(*v)) for v in (VARIANTS[0], VARIANTS[-1])}


def last_run() -> dict:
    return json.loads(RESULT.read_text()) if RESULT.exists() else {}


def outdated() -> list[str]:
    """Parts and places that are not the ones the last full run was made for."""
    old = last_run().get("made_for", {})
    return [f"{what} ({name}): changed since the last run of python -m cad.leg.check"
            for name, new in made_for().items() for what in changes(old.get(name, {}), new)]


def failed() -> list[str]:
    """The problems that the last full run found."""
    return [f"{name}: {problem}" for name, v in last_run().get("variants", {}).items() for problem in v["problems"]]


def main(quick: bool) -> int:
    cases = [(*VARIANTS[0], 1)] if quick else [(*v, 2) for v in VARIANTS]
    found = {}
    # Fresh processes, not copies of this one: the geometry kernel keeps threads that a copy would wait for in vain.
    with multiprocessing.get_context("spawn").Pool(min(2, len(cases))) as pool:
        for (pitch, knee, _), out in zip(cases, pool.imap(variant, cases)):
            name = f"pitch {pitch}, knee {knee}"
            found[name] = out
            print(f"{name}: " + ("\n   ".join(["", *out["problems"]]) or "no problem"), flush=True)
            for one, two, gap, pose in out["gaps"][:3]:
                print(f"   smallest gap {gap:.2f} mm, {one} to {two}, at {pose}", flush=True)
            for what, value in out["distances"].items():
                print(f"   {what}: {value:.1f} mm", flush=True)
    if not quick:
        RESULT.write_text(as_json({"made_for": made_for(), "variants": found}))
    return int(any(out["problems"] for out in found.values()))


if __name__ == "__main__":
    sys.exit(main("--quick" in sys.argv[1:]))
