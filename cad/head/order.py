# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""In which order the head goes together, and a check that it can.

    python -m cad.head.order            everything, about 15 minutes
    python -m cad.head.order neck       one of: neck, skull, stand, join, nuts, set

Nobody has built a head yet. So the computer takes it apart in the order below, from the last part back to the first:
- Every part has to come out on a straight way, or on two, without cutting through what is still there.
- Every screw has to come out, and a hex key or a screwdriver has to reach its head.
- Every nut has to sit so that it cannot turn. Then no wrench is needed.
- What somebody sets later has to be within reach on the finished head, before the skin is on.
"""

from __future__ import annotations

import math
import re
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from fnmatch import fnmatch
from functools import lru_cache
from itertools import product

import cadquery as cq
import manifold3d
import numpy as np

from cad.common.assembly import Item
from cad.common.clearance import mesh
from cad.common.fasteners import Screw
from cad.common.part import Part

from . import bought as b
from . import calc
from . import layout as L
from . import model
from . import neck as n


@dataclass(frozen=True)
class Do:
    """One piece that is put together on the table and then goes on as a whole. Each name is a pattern for names of model.py.
    What matches goes on one after the other, in this order."""
    what: str
    parts: tuple[str | Do, ...]
    note: str = ""


def _drive(joint: str, name: str, horn: str) -> tuple[str, ...]:
    return (f"{name} servo", f"{name} disc", f"{name} disc/{horn}/*", f"{name} lever", f"{name} lever/* nut/*", f"{name} clutch *")


def _eye(side: str) -> Do:
    return Do(f"The {side} eye", (
        f"{side} eye bracket", f"{side} eye bracket/foot nut/*",
        Do("Servo of the lid", (f"{side} lid servo", f"{side} lid driver", f"{side} lid driver/horn/*"), "Horn at zero first"),
        f"{side} eye bracket/servo/*",
        Do("Lens on its display", (f"{side} lens", f"{side} display"), "Clear glue, no bubbles. Goes in tipped by 25°"), f"{side} eye bracket/ring nut/*",
        f"{side} display ring", f"{side} display ring/ring/*", f"{side} lid"), "Comes in from outside. The lid snaps on last")


def _brow(side: str) -> tuple[str | Do, ...]:
    return (f"{side} brow servo", f"core/{side} brow/*",
            Do(f"The {side} brow on its shaft", (f"{side} brow shaft", f"{side} brow shaft/* nut/*", f"{side} brow", f"{side} ridge *"),
               "Slides in from outside"),
            Do(f"The {side} fork", (f"{side} fork", f"{side} fork/* nut/*"), "From inside, on the end of the shaft"),
            f"{side} crank", f"{side} crank/horn/*", f"{side} brow clutch *")


NECK = Do("Neck", (
    "foot plate", "foot plate/port/*",
    Do("Base", (
        "base", "base/* nut/*", "* pivot bearing", "magnet ?", "magnet screw ?",
        Do("Servo of the nod", _drive("neck_pitch", "pitch", "big horn"), "Set its clutch first. Comes in from the right"),
        "base/servo/*", "base/servo below/*"), "Four magnets hold it on the foot plate"),
    Do("Cradle", (
        "cradle", "cradle/* nut/*", "* yaw bearing", "yaw shim",
        Do("Yaw plate with the servo of the turn", (
            "yaw plate", "yaw servo", "yaw plate/servo/*", "yaw disc", "yaw disc/small horn/*", "yaw lever", "yaw lever/* nut/*", "yaw clutch *"),
           "Set its clutch first. Comes down on the cradle"),
        Do("Tube block", ("tube block", "tube block/* nut/*"), "From above"), "tube block/foot/*", "yaw axle",
        Do("Left yaw link", ("left yaw link", "left yaw bearing ?"), "From below"),
        Do("Right yaw link", ("right yaw link", "right yaw bearing ?"), "From below"),
        "left yaw pin", "right yaw pin", "left yaw brake *", "right yaw brake *"), "Comes down between the arms of the base"),
    "* pivot screw", "stop pin",
    Do("Upper pitch link", ("upper pitch link", "upper pitch bearing ?"), "From the right"),
    Do("Lower pitch link", ("lower pitch link", "lower pitch bearing ?"), "From the front"),
    "* pitch pin", "upper pitch brake *", "lower pitch brake *",
    Do("Spring hook", ("spring hook", "spring hook/nut/*"), "From above, the spring goes in last"), "base/spring/*", "spring post"))

SKULL = Do("Skull", (
    "core", "core/* nut/*",
    Do("Cage", ("cage", "cage/* nut/*", "roll disc", "roll clutch *"), "Set its clutch first. Goes in from above, before the servo of the tilt"),
    "roll servo", "core/roll servo/*", "roll disc/small horn/*",
    Do("Tube", ("roll tube", "* roll bearing"), "Slides in from the rear, through the ring of the cage"),
    Do("Hub cap", ("hub cap", "hub cap/* nut/*", "brake pad"), "From below"), "core/cap/*", "cage/clamp/*", "hub cap/brake/*",
    *_brow("left"), *_brow("right"),
    Do("Servo of the jaw", _drive("jaw", "jaw", "small horn"), "Set its clutch first. Comes in from below"), "core/jaw servo/*",
    Do("Frame of the jaw", ("jaw frame", "jaw frame/* nut/*"), "From below"), "* hinge screw", "jaw frame/stop/*",
    Do("Link of the jaw", ("jaw link", "jaw bearing ?"), "From the front"), "jaw lever pin", "jaw pin",
    "head board", "board screw ?", _eye("left"), "core/left eye/*", _eye("right"), "core/right eye/*"))

STAND = Do("Stand", (
    "base plate", "rubber foot ?",
    "board post 1", "board post 1/*", "board post 2", "board post 2/*", "base block ?", "base block ?/*", "base plate/block/*",
    "stand board", "stand board screw ?", "USB hub",
    Do("Voice box with the front", (
        "voice box", "voice box/*", "voice board", "loudspeaker", "front panel", "grille", "* front washer", "* front screw")),
    "base plate/voice box/*", "rear panel",
    Do("Top", ("port plate", "button panel", "* port block *", "* button block *", "port plate/block/*", "button panel/block/*", "stop button",
               "start button")),
    "right cheek", "right cheek *", "left cheek", "left cheek *"))

ORDER = {"neck": NECK, "skull": SKULL, "stand": STAND}
# The key comes past the jaw when somebody pushes the mouth open as far as it goes
POSE = {"core/left eye/": {"jaw": L.JAW_STOP[1]}, "core/right eye/": {"jaw": L.JAW_STOP[1]}}


# --- Walking through the order ------------------------------------------------------------------------------------------

def names(node: Do | str, there: list[str]) -> list[str]:
    """The items that a node stands for, in its order."""
    if isinstance(node, str):
        return [n for n in there if fnmatch(n, node)]
    out: list[str] = []
    for part in node.parts:
        out += [n for n in names(part, there) if n not in out]
    return out


def missing(holder: str) -> list[str]:
    """Items that the order forgets, or patterns that nothing fits."""
    every = [i.name for i in getattr(model, holder)().items if not i.name.endswith(" spring")]
    known = names(ORDER[holder], every)
    wrong = [f"{holder}: {n} is not in the order" for n in every if n not in known]

    def patterns(node: Do) -> Iterator[str]:
        for part in node.parts:
            yield from (part,) if isinstance(part, str) else patterns(part)
    return wrong + [f"{holder}: nothing is called {p}" for p in patterns(ORDER[holder]) if not any(fnmatch(n, p) for n in every)]


@lru_cache(maxsize=None)            # the head has more than the 128 things that a cache keeps by itself
def _mesh(name: str, holder: str) -> manifold3d.Manifold:
    return mesh(getattr(model, holder)()[name].shape, 0.12)


# --- A way out ----------------------------------------------------------------------------------------------------------

ROUND = [np.array(v) / math.sqrt(sum(q * q for q in v)) for v in product((-1, 0, 1), repeat=3) if any(v)]
FAN = [np.array((math.cos(math.radians(a)), 0.0, math.sin(math.radians(a)))) for a in range(0, 360, 15) if a % 45]
EYES = [np.array((v[0], s * v[1], v[2])) for v in (L.way(1, 0, 0), L.way(-1, 0, 0), L.way(0, 1, 0), L.way(0, -1, 0), L.way(0, 0, 1), L.way(0, 0, -1))
        for s in (1, -1)]


class Bodies:
    """Several meshes and the boxes around them."""

    def __init__(self, things: list[tuple[str, manifold3d.Manifold]]) -> None:
        self.names, self.meshes = [n for n, _ in things], [m for _, m in things]
        self.boxes = np.array([m.bounding_box() for m in self.meshes]).reshape(-1, 6)

    def shared(self, other: Bodies, off: np.ndarray, allow: dict[tuple[int, int], float] | None = None) -> tuple[float, str]:
        """How much space the two share when these bodies are moved by `off`, more than allowed. Stops at the first hit."""
        lo, hi = self.boxes[:, None, :3] + off, self.boxes[:, None, 3:] + off
        near = (np.maximum(lo, other.boxes[None, :, :3]) < np.minimum(hi, other.boxes[None, :, 3:])).all(2)
        for i, j in zip(*np.nonzero(near)):
            volume = (self.meshes[i].translate(tuple(off)) ^ other.meshes[j]).volume()
            if volume > (allow or {}).get((i, j), 0.0) + 1.5:
                return volume, other.names[j]
        return 0.0, ""

    def at_rest(self, other: Bodies) -> dict[tuple[int, int], float]:
        near = (np.maximum(self.boxes[:, None, :3], other.boxes[None, :, :3]) < np.minimum(self.boxes[:, None, 3:], other.boxes[None, :, 3:])).all(2)
        return {(i, j): 1.3 * (self.meshes[i] ^ other.meshes[j]).volume() for i, j in zip(*np.nonzero(near))}


def _straight(own: Bodies, there: Bodies, way: np.ndarray, allow: dict, start: np.ndarray, far: float = 260.0) -> tuple[float, str]:
    """How far the piece gets on a straight way before it meets something. far: it is out."""
    lo, hi = own.boxes[:, :3].min(0), own.boxes[:, 3:].max(0)
    all_lo, all_hi = there.boxes[:, :3].min(0), there.boxes[:, 3:].max(0)
    # no thin wall is jumped over: a step is shorter than the thinnest body that moves
    thin = min(float(np.abs(way) @ (box[3:] - box[:3])) for box in own.boxes)
    step = min(5.0, max(0.8, 0.4 * thin))
    off = 0.0
    while off < far:
        off += min(step, 0.8 + 0.4 * off)
        v = start + off * way
        if (np.maximum(lo + v, all_lo) >= np.minimum(hi + v, all_hi)).any():
            break
        volume, name = own.shared(there, v, allow)
        if volume:
            return off, name
    return far, ""


def way_out(own: Bodies, there: Bodies, first: tuple[np.ndarray, ...] = ()) -> tuple[bool, str]:
    """Can this piece leave? Tries straight ways, then a short way followed by a straight one."""
    if not there.meshes:
        return True, "free"
    allow, tried = own.at_rest(there), []
    ways = [*first, *ROUND, *FAN, *EYES]
    for way in ways:
        far, name = _straight(own, there, way, allow, np.zeros(3))
        if not name:
            return True, _say(way)
        tried.append((far, name, way))
    tried.sort(key=lambda t: -t[0])
    for far, _, way in tried[:8]:                               # the ways that lead furthest, then around the corner
        for part in (0.35, 0.7, 0.95):
            start = part * far * way
            if own.shared(there, start, allow)[0]:
                continue
            for then in ways:
                if abs(float(way @ then)) < 0.95 and not _straight(own, there, then, allow, start)[1]:
                    return True, f"{_say(way)} by {part * far:.0f} mm, then {_say(then)}"
    far, name, way = tried[0]
    return False, f"{name} (it gets {far:.0f} mm {_say(way)})"


def at_a_slant(own: Bodies, there: Bodies, back: np.ndarray, middle: np.ndarray, axis: np.ndarray) -> tuple[bool, str]:
    """The same for a round piece in its cup: it moves back and tips over on its way, about an axis through its middle."""
    allow = own.at_rest(there)
    for most in range(5, 31, 5):
        for sign in (1, -1):
            for k in range(1, 46):
                a = math.radians(sign * most * min(1.0, k / 8.0))
                turn = math.cos(a) * np.eye(3) + math.sin(a) * np.cross(np.eye(3), axis) + (1 - math.cos(a)) * np.outer(axis, axis)
                move = np.column_stack([turn, middle - turn @ middle + k * back])
                if Bodies([(n, m.transform(move)) for n, m in zip(own.names, own.meshes)]).shared(there, np.zeros(3), allow)[0]:
                    break
            else:
                return True, f"{_say(back)}, tipped by {most} degrees"
    return False, "its cup"


def _say(way: np.ndarray) -> str:
    words = {(1, 0, 0): "to the front", (-1, 0, 0): "to the rear", (0, 1, 0): "to the left", (0, -1, 0): "to the right", (0, 0, 1): "up",
             (0, 0, -1): "down"}
    for axis, word in words.items():
        if float(way @ np.array(axis)) > 0.999:
            return word
    return "along ({:.2f}, {:.2f}, {:.2f})".format(*way)


# --- Room for a tool ----------------------------------------------------------------------------------------------------

ARMS = {1.5: (45, 14), 2.0: (50, 16), 2.5: (56, 18), 3.0: (63, 20), 4.0: (70, 25), 5.0: (80, 28)}       # hex keys, ISO 2936
BLADE = (4.0, 60.0, 16.0, 70.0)         # small cross-head screwdriver: blade and handle, diameter and length


def _bar(one: np.ndarray, two: np.ndarray, r: float) -> manifold3d.Manifold:
    """A round bar between two points."""
    way = np.array(two) - one
    long = float(np.linalg.norm(way))
    z = way / long
    x = np.cross(z, (0.3, 0.5, 0.8))
    x /= np.linalg.norm(x)
    return manifold3d.Manifold.cylinder(long, r, quality=12).transform(np.column_stack([x, np.cross(z, x), z, one]))


def _axis(item: Item, move: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Where a screw's head begins, and the way out of its thread."""
    at = np.array(item.loc.toTuple()[0])
    out = np.array((item.loc * cq.Location(cq.Vector(0, 0, 1))).toTuple()[0]) - at
    return move[:3, :3] @ at + move[:3, 3], move[:3, :3] @ out


def tools(item: Item, move: np.ndarray = np.eye(4)) -> list[tuple[str, list[manifold3d.Manifold]]]:
    """Ways to turn a screw, each with the bodies that need room, for every way the tool may point."""
    at, out = _axis(item, move)
    at = at + out * (item.thing.solid().val().BoundingBox().zmax + 0.2)
    if isinstance(item.thing, b.TappingScrew):
        d, long, wide, more = BLADE
        return [("screwdriver", [_bar(at, at + out * long, d / 2) + _bar(at + out * long, at + out * (long + more), wide / 2)])]
    key = float(item.thing.key)
    long, short = ARMS[key]
    r = 0.58 * key + 0.2
    side = np.cross(out, (0.31, 0.2, 0.9))
    side /= np.linalg.norm(side)
    other = np.cross(out, side)
    end = at + out * (short - 0.8 * key)
    bent = []
    for k in range(24):
        a = math.radians(15 * k)
        tip = end + long * (math.cos(a) * side + math.sin(a) * other)
        bent.append(_bar(at, end, r) + _bar(end, tip, r) + manifold3d.Manifold.sphere(5.0, 12).translate(tuple(tip)))
    straight = _bar(at, at + out * (long - 0.8 * key), r) + _bar(at + out * (long - 0.8 * key), at + out * (long + 2), short)
    return [("straight", [straight]), ("bent", bent)]


def in_the_way(item: Item, there: Bodies, move: np.ndarray = np.eye(4)) -> set[str]:
    """What stops every way to turn this screw. Empty: one of them works."""
    found: set[str] = set()
    if not there.meshes:
        return found
    for kind, places in tools(item, move):
        hits = []
        for tool in places:
            box = np.array(tool.bounding_box())
            near = (np.maximum(box[:3], there.boxes[:, :3]) < np.minimum(box[3:], there.boxes[:, 3:])).all(1)
            hits.append({there.names[k] for k in np.flatnonzero(near) if (tool ^ there.meshes[k]).volume() > 0.5})
        free = [not h for h in hits]
        # the bent key has to swing by 60 degrees: five places in a row, 15 degrees apart
        if any(free) if kind != "bent" else any(all(free[(k + q) % len(free)] for q in range(5)) for k in range(len(free))):
            return set()
        found |= min(hits, key=len)
    return found


# --- The checks ---------------------------------------------------------------------------------------------------------

# These bend or snap on their way in, or slide in at a slant. Why it works stands beside each
SNAPS = {
    "left lid": "its hubs snap on two axles, the rear arm bends back by 0.8 mm",
    "right lid": "like the left one",
    "stop button": "comes in two pieces: the head from above, the contacts from below",
    "start button": "like the stop button",
}


def _is_nut(item: Item) -> bool:
    return isinstance(item.thing, b.Bought) and "nut" in item.thing.text.lower()


def goes_together(holder: str, show: bool = True) -> list[str]:
    """Takes one assembly apart, piece by piece, and returns what does not come out or cannot be turned."""
    a = getattr(model, holder)()
    every = [i.name for i in a.items if not i.name.endswith(" spring")]
    wrong = missing(holder)

    def put(node: Do) -> list[str]:
        done: list[str] = []
        for part in node.parts:
            for piece in ([n] for n in names(part, every)) if isinstance(part, str) else (put(part),):
                piece = [n for n in piece if n not in done]
                if piece:
                    check(node.what, piece, done, part.what if isinstance(part, Do) else piece[0])
                    done += piece
        return done

    def check(where: str, piece: list[str], done: list[str], what: str) -> None:
        pose = next((q for name, q in POSE.items() if piece[0].startswith(name)), None)

        def bodies(names_: list[str]) -> Bodies:
            return Bodies([(n, _mesh(n, holder) if pose is None else _mesh(n, holder).transform(L.where(a[n].group, pose)[:3])) for n in names_])
        own, there = bodies(piece), bodies(done)
        item = a[piece[0]]
        if len(piece) == 1 and isinstance(item.thing, Screw):
            _, out = _axis(item, np.eye(4))
            box = item.thing.solid().val().BoundingBox()
            if done:
                far, name = _straight(own, there, out, own.at_rest(there), np.zeros(3), box.zmax - box.zmin)
                if name:
                    wrong.append(f"{where}: {what} comes out only {far:.0f} mm, then it meets {name}")
                if hit := in_the_way(item, there):
                    wrong.append(f"{where}: no tool reaches {what}, behind {', '.join(sorted(hit)[:4])}")
        elif not (len(piece) == 1 and (_is_nut(item) or "washer" in what or "springs" in what)):
            axes = [np.array((item.loc * cq.Location(cq.Vector(*v))).toTuple()[0]) - item.loc.toTuple()[0] for v in ((0, 0, 1), (0, 0, -1))]
            fine, text = way_out(own, there, tuple(axes))
            if not fine and what == "Lens on its display":
                s = np.array((1, 1 if "left" in piece[0] else -1, 1))
                fine, text = at_a_slant(own, there, -s * L.EYE_N, s * L.EYE_C, s * L.EYE_U)
            if show:
                print(f"   {where}: {what} {'comes out ' + text if fine else 'is held by ' + text}", flush=True)
            if not fine and what not in SNAPS:
                wrong.append(f"{where}: {what} does not come out, it meets {text}")
    put(ORDER[holder])
    return wrong


def loose_nuts() -> list[str]:
    """Nuts that would turn with their screw. A nut sits right if a twelfth of a turn makes it cut into its pocket."""
    wrong = []
    for holder in ("neck", "skull", "stand"):
        items = [i for i in getattr(model, holder)().items if not i.name.endswith(" spring") and not isinstance(i.thing, Screw)]
        every = Bodies([(i.name, _mesh(i.name, holder)) for i in items])
        for item in (i for i in items if _is_nut(i)):
            turned = mesh(item.thing.shape.rotate((0, 0, 0), (0, 0, 1), 30).val().located(item.loc), 0.12)
            box = np.array(turned.bounding_box())
            near = (np.maximum(box[:3], every.boxes[:, :3]) < np.minimum(box[3:], every.boxes[:, 3:])).all(1)
            cut = max((turned ^ every.meshes[k]).volume() for k in np.flatnonzero(near) if every.names[k] != item.name)
            if cut < 0.3:
                wrong.append(f"{holder}: {item.name} can turn, it needs a wrench ({cut:.1f} mm3)")
    return wrong


# What somebody sets later: the screw, the pose in which the key gets there, and what comes off first. The skin is off, the
# head stands on its stand
SETTINGS: dict[str, tuple[dict[str, float], str]] = {
    "pitch clutch screw": ({}, ""), "yaw clutch screw": ({}, ""), "roll clutch screw": ({}, "left eye"), "jaw clutch screw": ({"jaw": 12.0}, ""),
    "left brow clutch screw": ({}, ""), "right brow clutch screw": ({}, ""), "upper pitch brake screw": ({}, ""), "lower pitch brake screw": ({}, ""),
    "left yaw brake screw": ({}, ""), "right yaw brake screw": ({}, ""), "hub cap/brake/1": ({}, "left eye"), "base/spring/1": ({}, ""),
    "tube block/clamp/1": ({}, "")}


def settings() -> list[str]:
    """Can one reach what is set or opened later?"""
    wrong, unit = [], model.unit()
    whole = [i for i in unit.items if not i.name.endswith(" spring")]
    every = [i.name for i in whole]
    for name, (pose, off) in SETTINGS.items():
        def moved(group: str) -> np.ndarray:
            return np.eye(4) if group == "stand" else L.where(group, pose)
        gone = {name, *(names(_eye("left"), every) + names("core/left eye/*", every) if off else ())}
        there = Bodies([(o.name, _mesh(o.name, "unit").transform(moved(o.group)[:3])) for o in whole if o.name not in gone])
        item = unit[name]
        if hit := in_the_way(item, there, moved(item.group)):
            wrong.append(f"to set it later: no tool reaches {name}, behind {', '.join(sorted(hit)[:4])}")
    return wrong


def join(show: bool = True) -> list[str]:
    """The skull goes on the neck as one piece: its tube slides into the tube block, while the screw of the tube block waits in
    its hole, pulled back. And the head comes off the stand."""
    wrong, whole = [], [i for i in model.unit().items if not i.name.endswith(" spring")]
    pin, back = "tube block/clamp/1", np.array((0.0, n.CLAMP_BACK, 0.0))
    alone, others = Bodies([(pin, _mesh(pin, "unit"))]), Bodies([(i.name, _mesh(i.name, "unit")) for i in whole if i.name != pin])
    far, name = _straight(alone, others, back / n.CLAMP_BACK, alone.at_rest(others), np.zeros(3), n.CLAMP_BACK)
    if name:
        wrong.append(f"the screw of the tube block can be pulled back by only {far:.0f} mm, then it meets {name}")
    # The tube has no play in its block. So screw and nut of the clamp must not even scrape along it, on all of its way
    along_x = np.array(((0, 0, 1, L.PX + n.TUBE_X[0]), (0, 1, 0, 0), (-1, 0, 0, L.RZ)), float)
    tube = manifold3d.Manifold.cylinder(80.0, n.TUBE_D / 2, quality=128).transform(along_x)
    for i in whole:
        if i.name.startswith("tube block/clamp"):
            m = _mesh(i.name, "unit").translate(tuple(back)) if i.name == pin else _mesh(i.name, "unit")
            if m.min_gap(tube, 1.0) < 0.15:
                wrong.append(f"the tube scrapes along {i.name} when the head goes on")
    skull = {i.name for i in model.skull().items}
    parts = {"skull": [], "neck": [], "stand": []}
    for i in whole:
        where = "stand" if i.group in ("stand", "port") else "skull" if i.name in skull else "neck"
        parts[where].append((i.name, _mesh(i.name, "unit").translate(tuple(back)) if i.name == pin else _mesh(i.name, "unit")))
    for what, own, there in (("the skull", ("skull",), ("neck", "stand")), ("the head", ("skull", "neck"), ("stand",))):
        fine, text = way_out(Bodies([q for k in own for q in parts[k]]), Bodies([q for k in there for q in parts[k]]))
        if show:
            print(f"   {what} {'comes off ' + text if fine else 'is held by ' + text}", flush=True)
        if not fine:
            wrong.append(f"{what} does not come off, it meets {text}")
    return wrong


CHECKS = (*ORDER, "join", "nuts", "set")


def problems(what: tuple[str, ...] = CHECKS, show: bool = True) -> list[str]:
    wrong = []
    for name in what:
        wrong += {"join": lambda: join(show), "nuts": loose_nuts, "set": settings}.get(name, lambda: goes_together(name, show))()
    return wrong


# --- The same order in words --------------------------------------------------------------------------------------------

def _word(thing: object) -> tuple[str, str]:
    """A thing in few words, and the tool that turns it."""
    if not isinstance(thing, Screw):
        return (f"{thing.number} {thing.name}" if isinstance(thing, Part) else re.sub(r" *\([^)]*\)", "", thing.text).split(",")[0]), ""
    size = f"{thing.size} × {thing.length:g}"
    if isinstance(thing, b.TappingScrew):
        return f"screw {size} for plastic", "cross-head"
    if isinstance(thing, b.ShoulderScrew):
        size = f"shoulder screw {thing.shoulder} × {thing.long:g}"
    kind = {"button": "button head ", "flat": "flat head ", "none": "set screw "}.get(thing.head, "")
    return kind + size, f"{thing.key:g}"


def rows(holder: str) -> list[tuple[str, str, str, str]]:
    """One line for each piece: its number, its name, what goes on in which order, and the tools."""
    a, out = getattr(model, holder)(), []
    every = [i.name for i in a.items if not i.name.endswith(" spring")]

    def walk(node: Do) -> tuple[str, set[str]]:
        found: list[list] = []
        used: set[str] = set()
        done: set[str] = set()
        for part in node.parts:
            if isinstance(part, Do):
                number, inside = walk(part)
                found.append([1, f"**{number}**"])
                done |= inside
                continue
            for name in names(part, every):
                if name not in done:
                    done.add(name)
                    text, tool = _word(a[name].thing)
                    used |= {tool} - {""}
                    n = getattr(a[name].thing, "pieces", 1)
                    if found and found[-1][1] == text:
                        found[-1][0] += n
                    else:
                        found.append([n, text])
        out.append((f"{holder[:2].title()}{len(out) + 1}", node.what + (f". {node.note}" if node.note else ""),
                    ", ".join(text if n == 1 else f"{n} × {text}" for n, text in found), ", ".join(sorted(used))))
        return out[-1][0], done
    walk(ORDER[holder])
    return out


def table(holder: str) -> str:
    return calc.table(("Piece", "What", "Goes on, in this order", "Hex key, mm"), rows(holder))


def main() -> int:
    wrong = problems(tuple(sys.argv[1:]) or CHECKS)
    print(f"{len(wrong) or 'nothing'} wrong")
    for line in wrong:
        print("   " + line)
    return 1 if wrong else 0


if __name__ == "__main__":
    raise SystemExit(main())
