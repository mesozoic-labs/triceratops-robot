# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The left hind leg put together: every part, screw and pin in its place, the order they go in, and how the leg moves.

`leg()` returns the assembly at the zero pose. Each item has a group (what moves together, see `layout.place`) and a
step (the order of assembly, see `STEPS`). There are two variants: an X4 at the knee, or an X6.
"""

from __future__ import annotations

import json
import re
from collections import Counter
from dataclasses import dataclass
from functools import lru_cache

import cadquery as cq

from cad.common.assembly import Assembly, pointing
from cad.common.drives import Drive, _place
from cad.common.export import shape_figures
from cad.common.fasteners import Bought, Screw, pin
from cad.common.part import Part

from . import bought as B
from . import cables as C
from . import layout as L
from . import model as M
from .steps import JOINTS, STEPS, number

Z = cq.Vector(0, 0, 1)


def turned(degrees: float, z: float = 0.0) -> cq.Location:
    return cq.Location(cq.Vector(0, 0, z), Z, degrees)


def outboard(x: float, y: float, z: float, angle: float = 0.0) -> cq.Location:
    """A frame whose z points outboard, for what is seen from the outside."""
    c, s = L.polar(1.0, angle)
    return cq.Plane(origin=(x, y, z), xDir=(c, 0, s), normal=(0, 1, 0)).location


def at_hole(a: Assembly, holder: str, tag: str, thing, name: str, *, low: float = 0.0, step: str,
            group: str = "") -> None:
    """Puts a pin or a bearing into every hole of `holder` with this tag, its outer end `low` below the surface."""
    item = a[holder]
    long = thing.shape.val().BoundingBox().zlen
    for n, f in enumerate([f for f in item.features() if f.tag == tag]):
        middle = tuple(p + (low + long / 2) * i for p, i in zip(f.at, f.into))
        a.add(f"{name} {n + 1}", thing, pointing(middle, f.into), group=group or item.group, step=number(step))


def fasten(a: Assembly, holder: str, *tags: str) -> None:
    """The screws of the joints of `holder` that `steps.JOINTS` lists."""
    for tag in tags:
        joint = JOINTS[(holder, tag)]
        real = tag
        if tag in ("housing", "pin"):
            real = next(f.tag for f in a[holder].features() if f.tag.endswith(f":{tag}"))
        item = a[holder]
        screw = joint.screw_for(a)
        found = [f for f in item.features() if f.tag == real]
        for n, f in enumerate(found):
            sink = f.counterbore[1] if f.counterbore else 0.0
            seat = tuple(p + sink * i for p, i in zip(f.at, f.into))
            a.add(f"{holder}/{tag}/{n + 1}", screw, pointing(seat, f.into), group=joint.group or item.group,
                  step=number(joint.step))


def leg(pitch: str = "X4", knee: str = "X4", words: bool = False) -> Assembly:
    """pitch, knee: the drive at that joint. The yoke takes an X4 only: the hip needs a fifth less torque than the knee.
    words: with the text that is engraved on the front guard, for pictures; it changes nothing else and takes a few
    seconds more."""
    if pitch != "X4":
        raise ValueError(f"the yoke carries an X4 at the hip pitch, not an {pitch}")
    return _leg(knee, words)


@lru_cache
def _leg(knee: str, words: bool) -> Assembly:
    a = Assembly(f"hind leg, knee {knee}")
    a.drives = {"roll": "X4", "pitch": "X4", "knee": knee}

    def put(name, thing, loc, group, step):
        return a.add(name, thing, loc, group=group, step=number(step))

    # --- lower link and rod -------------------------------------------------------------------------------------------
    crank_pin = tuple(p + d for p, d in zip(L.AXIS_K, L.polar(L.CRANK_R, L.CRANK_A)))
    link_pin = tuple(p + d for p, d in zip(L.KNEE, L.polar(L.CRANK_R, L.CRANK_A)))
    put("link box", M.link_box(), L.shank(L.LINK_OUT[0]), "shank", "link")
    put("knee pin", B.shaft_pin(M.BUSH[0], M.KNEE_PIN_L), L.side(L.KNEE, 0.0, 0.0), "shank", "link")
    put("link rod pin", B.shaft_pin(M.PIN_D, M.LINK_PIN_L), L.side(link_pin, 0.0, 0.0), "shank", "link")
    rod = L.side(crank_pin, L.THIGH_A, 0.0)
    put("rod", M.rod(), rod, "rod", "link")
    for name, at in (("upper", crank_pin), ("lower", link_pin)):
        put(f"{name} rod bushing", B.bushing(M.ROD_BUSH), L.side(at, 0.0, 0.0), "rod", "link")
    put("link cover", M.link_cover(), L.shank(L.LINK_IN[0]), "shank", "link")
    fasten(a, "link cover", "cover")

    # --- foot ---------------------------------------------------------------------------------------------------------
    ankle = cq.Location(cq.Vector(L.ANKLE[0], 0, L.ANKLE[1]))
    put("foot core", M.foot_core(), ankle, "foot", "foot")
    for n, s in enumerate((1, -1), 1):
        put(f"ankle bushing {n}", B.bushing(M.ANKLE_BUSH), L.side(L.ANKLE, 0.0, s * (M.EAR_IN + M.ANKLE_BUSH[2] / 2)),
            "foot", "foot")
    for n, s in enumerate((-1, 1), 1):
        start = cq.Plane(origin=(s * M.TONGUE_R, 0, M.SPRING_Z), xDir=(0, 1, 0), normal=(s, 0, 0)).location
        put(f"ankle spring {n}", B.ankle_spring(), ankle * start, "springs", "foot")
    put("ankle pin", B.shaft_pin(M.PIN_D, M.ANKLE_PIN_L), L.side(L.ANKLE, 0.0, 0.0), "shank", "foot")
    at_hole(a, "link box", "lock", B.set_screw("M3", 4.0), "ankle set screw", low=0.05, step="foot")
    put("sole", M.sole(), ankle, "foot", "foot")

    # --- upper link: outer plate, knee drive, crank -------------------------------------------------------------------
    put("outer plate", M.thigh_outer(knee), L.thigh(L.THIGH_OUT[0]), "thigh", "knee drive")
    put("outer knee bearing", B.bushing(), L.side(L.KNEE, 0.0, M.KNEE_BUSH_Y), "thigh", "knee drive")
    twist = M.plug_twist(knee)
    turn = L.CRANK_A + M.crank_turn(knee) - (L.THIGH_A + 180.0) - twist
    knee_loc = M.knee_drive_loc(knee)
    put("knee drive", M.drive(knee, turn), knee_loc, "thigh", "knee drive")
    if not M.DRIVES[knee].housing_pins.post:
        at_hole(a, "outer plate", f"{knee}:pin", pin(3, 10), "knee drive dowel", low=0.0, step="knee drive")
    fasten(a, "outer plate", "housing")
    put("crank", M.crank(knee), L.side(L.AXIS_K, L.CRANK_A, L.CRANK_HUB[0]), "crank", "crank")
    put("crank journal", B.shaft_pin(M.BUSH[0], M.JOURNAL_LONG),
        L.side(L.AXIS_K, 0.0, L.CRANK_BEARING[1] + M.JOURNAL_IN - M.JOURNAL_LONG / 2), "crank", "crank")
    if M.DRIVES[knee].hub_pins:
        at_hole(a, "crank", "hub pin", pin(3, 10), "crank hub dowel", low=M.CRANK_DOWEL_IN - 10.0, step="crank")
    fasten(a, "crank", "hub")
    for n in range(2):
        put(f"knee washer out {n + 1}", B.thrust_washer(),
            L.side(L.KNEE, 0.0, L.LINK_OUT[0] + (n + 0.5) * M.WASHER[2]), "shank", "hang rod")
    put("crank rod pin", B.shaft_pin(M.PIN_D, M.PIN_L), L.side(crank_pin, 0.0, 0.0), "crank", "hang rod")

    # --- upper link: stop blocks, their rubber rods and the inner plate -----------------------------------------------
    between = L.thigh(L.THIGH_OUT[1] + M.SEAT)
    put("link frame", M.link_frame(), between, "thigh", "stops")
    put("straight stop", M.stop_block(), between * M.block_loc("straight"), "thigh", "stops")
    for which in M.BLOCKS:
        at = cq.Vector(0, M.BLOCK[1] + M.STOP_PROUD[which] - M.STOP_D / 2, (M.BLOCK[2] - M.STOP_L) / 2)
        put(f"{which} stop rod", B.stop_rod(M.STOP_L), between * M.block_loc(which) * cq.Location(at), "thigh", "stops")
    for n in range(2):
        put(f"knee washer in {n + 1}", B.thrust_washer(),
            L.side(L.KNEE, 0.0, L.LINK_IN[1] - (n + 0.5) * M.WASHER[2]), "shank", "close thigh")
    put("inner plate", M.thigh_inner(), L.thigh(L.THIGH_IN[0]), "thigh", "close thigh")
    put("inner knee bearing", B.bushing(), L.side(L.KNEE, 0.0, -M.KNEE_BUSH_Y), "thigh", "close thigh")
    put("crank bearing", B.bushing(), L.side(L.AXIS_K, 0.0, -M.CRANK_BUSH_Y), "thigh", "close thigh")
    fasten(a, "outer plate", *[f"block {w}" for w in M.BLOCKS])

    put("front guard", M.front_guard(words), L.thigh(0.0), "thigh", "guards")
    fasten(a, "outer plate", "guards")
    put("knee bumper", M.knee_bumper(knee), knee_loc, "thigh", "guards")

    # --- hip module ---------------------------------------------------------------------------------------------------
    put("roll plate", M.roll_plate(), L.across(L.ROLL_PLATE[0]), "hip", "roll drive")
    roll_loc = L.across(L.ROLL_FACE) * M.ROLL_TWIST
    turn = -(90.0 + M.plug_twist("X4"))
    put("roll drive", M.drive("X4", turn), roll_loc, "hip", "roll drive")
    at_hole(a, "roll plate", "X4:pin", pin(3, 10), "roll drive dowel", low=0.0, step="roll drive")
    fasten(a, "roll plate", "housing")
    for end in ("out", "in"):
        loc = L.across(L.ROLL_PLATE[1]) * M.roll_block_loc(end)
        put(f"roll {end} stop", M.roll_block(end), loc, "hip", "roll stops")
        at = cq.Vector(0, M.ROLL_BLOCK[2] + M.roll_proud(end) - M.STOP_D / 2, 0.5)
        put(f"roll {end} stop rod", B.stop_rod(M.ROLL_ROD_L), loc * cq.Location(at), "hip", "roll stops")
        at_hole(a, f"roll {end} stop", "dowel", pin(3, 20), f"roll {end} stop dowel", low=0.0, step="roll drive")
        fasten(a, f"roll {end} stop", "bolt")
    put("spine", M.spine(), L.leg(L.SPINE[1]), "hip", "spine")
    at_hole(a, "roll plate", "spine pin", pin(4, M.SPINE_PIN_L), "rear spine dowel", low=0.0, step="spine")
    fasten(a, "roll plate", "spine")
    fasten(a, "spine", "interface")

    # --- yoke ---------------------------------------------------------------------------------------------------------
    put("rear wall", M.rear_wall(), L.across(L.REAR_WALL[0]), "yoke", "yoke frame")
    put("stop pad", M.stop_pad(), L.across(L.REAR_WALL[1]) * turned(M.NOSE_A), "yoke", "yoke frame")
    fasten(a, "stop pad", "pad")
    put("drive plate", M.drive_plate(), L.leg(L.DRIVE_PLATE[0]), "yoke", "yoke frame")
    fasten(a, "drive plate", "sensor")
    put("front wall", M.front_wall(), L.across(L.FRONT_WALL[0]), "yoke", "yoke frame")
    put("top plate", M.top_plate(), cq.Location(cq.Vector(0, 0, L.TOP[0])), "yoke", "yoke frame")
    at_hole(a, "rear wall", "drive plate pin", pin(3, 12), "rear wall dowel", low=0.0, step="yoke frame")
    at_hole(a, "front wall", "drive plate pin", pin(3, 12), "front wall dowel", low=0.0, step="yoke frame")
    fasten(a, "rear wall", "drive plate", "top plate")
    fasten(a, "front wall", "drive plate")
    fasten(a, "drive plate", "top plate")
    hub_disc(a, "roll", roll_loc * turned(turn), "yoke", "hang yoke")
    at_hole(a, "rear wall", "hub pin", pin(3, 12), "roll hub dowel", low=1.4, step="hang yoke")
    fasten(a, "rear wall", "hub")
    put("front bulkhead", M.bulkhead(), L.across(L.BULKHEAD[0]), "hip", "bulkhead")
    put("front bearing", B.bushing(M.AXLE_BUSH), L.across(M.FRONT_BUSH_X), "hip", "bulkhead")
    at_hole(a, "front bulkhead", "spine pin", pin(4, M.SPINE_PIN_L), "front spine dowel", low=0.0, step="spine")
    fasten(a, "front bulkhead", "spine")
    stub_axle(a, "front axle", L.across(L.FRONT_WALL[1] - L.AXLE_SUNK), "yoke", "bulkhead")
    # 92 degrees turn the hub's pattern into its own mirror image
    turn = M.PLUG_A - M.plug_twist("X4") - L.THIGH_A - 92.0
    pitch_loc = M.pitch_drive_loc()
    put("pitch drive", M.drive("X4", turn), pitch_loc, "yoke", "pitch drive")
    at_hole(a, "drive plate", "X4:pin", pin(3, 10), "pitch drive dowel", low=0.0, step="pitch drive")
    fasten(a, "drive plate", "housing")
    put("outer arm", M.outer_arm(), L.leg(L.ARM[0]), "yoke", "pitch drive")
    put("arm bearing", B.bushing(M.AXLE_BUSH), L.side((0.0, 0.0), 0.0, M.ARM_BUSH_Y), "yoke", "pitch drive")
    fasten(a, "outer arm", "top plate", "rear wall")

    # --- the leg on the hip -------------------------------------------------------------------------------------------
    hub_disc(a, "pitch", pitch_loc * turned(turn), "thigh", "hang leg")
    at_hole(a, "inner plate", "hub pin", pin(3, 12), "pitch hub dowel", low=1.4, step="hang leg")
    stub_axle(a, "outer axle", outboard(0.0, L.THIGH_OUT[0] - L.AXLE_SUNK, 0.0, L.THIGH_A), "thigh", "hang leg")
    fasten(a, "inner plate", "hub")

    put("cable guide", M.cable_guide(), cq.Location(cq.Vector(0, 0, L.TOP[1])), "yoke", "cable guides")
    fasten(a, "cable guide", "guide")
    put("cable bracket", M.cable_bracket(), L.across(L.BULKHEAD[1]), "hip", "cable guides")
    fasten(a, "cable bracket", "bracket")
    for plate in ("roll plate", "outer plate"):
        fasten(a, plate, "sensor")
    return a


def harness(a: Assembly) -> Assembly:
    """The same leg with the cables of the harness, at the zero pose, for pictures. The group of the cables is "cable":
    they bend."""
    whole = Assembly(a.name + " with its cables")
    whole.items, whole.drives, whole.colors = list(a.items), a.drives, {}
    last = number("cables")
    for joint, loc in (("roll", C.roll_loc()), ("pitch", M.pitch_drive_loc()),
                       ("knee", M.knee_drive_loc(a.drives["knee"]))):
        drive, item = M.DRIVES[a.drives[joint]], a[f"{joint} drive"]
        used = C.used_plug(joint, a.drives[joint])
        for which, angle in enumerate(drive.connector_angles):
            at = turned(angle) * cq.Location(cq.Vector(drive.body_d / 2 - 2.0, 0, sum(drive.connector_z) / 2))
            thing, name = (B.drive_plug(), f"{joint} plug") if which == used else (B.drive_cap(), f"{joint} cover")
            whole.add(name, thing, loc * at, group=item.group, step=last)
    for n, (plate, angle) in enumerate((("roll plate", 200.0), ("drive plate", 90.0), ("outer plate", 0.0)), 1):
        f = next(f for f in a[plate].features() if f.tag == "sensor")
        ring_ = pointing(f.at, f.into) * turned(angle)  # the screw's head moves out by the ring's thickness
        whole.add(f"thermistor {n}", B.thermistor(), ring_, group=a[plate].group, step=last)
        name = f"{plate}/sensor/1"
        whole.items = [i for i in whole.items if i.name != name]
        whole.add(name, a[name].thing, a[name].loc * cq.Location(cq.Vector(0, 0, 0.8)), group=a[plate].group,
                  step=a[name].step)
    for joint, height in C.JOINTS.items():
        whole.add(f"joint {joint}", B.lever_connector(),
                  L.across(L.BULKHEAD[1]) * cq.Location(cq.Vector(M.BRACKET_FIELD, height, 4.0)), group="hip",
                  step=last)
    for name, points, thick, color in C.lines(a.drives["knee"]):
        whole.add(f"cable {name}", B.cable(points, thick), group="cable", step=last)
        whole.colors[f"cable {name}"] = color
    return whole


# --- lists ------------------------------------------------------------------------------------------------------------

EXTRA = (*B.EXTRA, ("covers", 1, M.knee_boot()))         # needed in a step, but not in the model


@dataclass(frozen=True)
class Line:
    """One line of the list of what a step needs."""

    quantity: int
    id: str                                 # part number, or the id that a bought thing has in bill.json
    text: str
    torque: float | None = None             # N·m, for screws. 0: the step says how tight
    locker: bool = False                    # with medium threadlocker
    where: str = ""                         # for screws: the part that holds the heads


def describe(thing: Part | Bought | Screw | Drive) -> tuple[str, str]:
    """Number or id, and plain text."""
    if isinstance(thing, Part):
        return thing.number, thing.name
    if isinstance(thing, Drive):
        return thing.sku, f"Drive MyActuator {thing.sku}"
    if isinstance(thing, Screw):
        kind = {"socket": "Socket head screw", "flat": "Flat-head screw"}[thing.head]
        return thing.id, f"{kind} {thing.size} × {thing.length:g}, class {thing.id.rsplit('-', 1)[1]}"
    return thing.id, thing.text


def needed(step: str, a: Assembly | None = None) -> list[Line]:
    """The parts and screws of a step, in the order they go in, then the small things that no model shows."""
    a = a or leg()
    found: dict[tuple, int] = {}
    for item in a.items:
        if item.step == number(step):
            joint = holder = None
            if isinstance(item.thing, Screw):
                holder, tag, _ = item.name.rsplit("/", 2)
                joint = JOINTS[(holder, tag)]
            how = (joint.torque, joint.locker, describe(a[holder].thing)[0]) if joint else (None, False, "")
            key = (*describe(item.thing), *how)
            found[key] = found.get(key, 0) + 1
    lines = [Line(n, *key) for key, n in found.items()]
    return lines + [Line(n, *describe(thing)) for where, n, thing in EXTRA if where == step]


def bill(a: Assembly | None = None) -> dict:
    """What cad/leg/bill.json holds for one leg: parts to make by number, bought parts by id with quantity, text and
    place."""
    a = a or leg()
    made: Counter[str] = Counter({M.sole().number: 1})                      # a spare: it wears down
    count: dict[str, Counter[str]] = {}
    text: dict[str, str] = {}
    for step in STEPS:
        for line in needed(step.key, a):
            if line.id.startswith("TR-L-"):
                made[line.id] += line.quantity
            else:
                text.setdefault(line.id, line.text)                     # a spare says so only in its step
                count.setdefault(line.id, Counter())[step.key] += line.quantity
    rod, words = B.WHOLE_ROD                # the six pieces come from one rod
    text[rod], count[rod] = words, Counter({"stops": 1})
    bought = {key: {"quantity": sum(places.values()), "text": text[key],
                    "where": ", ".join(f"{where} {n}" for where, n in places.items())}
              for key, places in sorted(count.items())}
    return {"made": dict(sorted(made.items())), "bought": bought}


@lru_cache(maxsize=None)
def _figures(part: Part) -> list[float]:
    """The parts of a leg are finished. To measure all of them takes seconds, and several programs ask for it."""
    return shape_figures(part)


def fingerprint(a: Assembly) -> dict[str, list[float]]:
    """Numbers that change when a part changes or anything moves. They tell whether a stored result belongs to today's
    leg.

    For a made part: the figures of its shape and holes, and where it sits. For bought things: how many, and a sum of
    their places."""
    out: dict[str, list[float]] = {}
    for item in a.items:
        place = [v for p in ((0.0, 0.0, 0.0), (10.0, 20.0, 30.0)) for v in _place(item.loc, p)]
        if isinstance(item.thing, Part):
            out[f"{item.name}, {item.thing.number}"] = [round(v, 3) for v in (*_figures(item.thing), *place)]
        else:
            key = describe(item.thing)[0]
            count, *sums = out.get(key, [0.0] * 7)
            out[key] = [count + 1, *(round(s + (count + 1) * v, 3) for s, v in zip(sums, place))]
    return out


def changes(old: dict[str, list[float]], new: dict[str, list[float]]) -> list[str]:
    """What differs between two fingerprints. Computers differ in the last digits, so a hundredth of a millimeter
    passes."""
    return [key for key in sorted(old | new) if len(old.get(key, ())) != len(new.get(key, ()))
            or any(abs(x - y) > 0.01 + 1e-5 * abs(x) for x, y in zip(old[key], new[key]))]


def as_json(data: dict) -> str:
    """JSON with every list on one line, so that a result file stays short."""
    text = json.dumps(data, indent=1, ensure_ascii=False)
    return re.sub(r"\[[^\[\]{}]*\]", lambda m: re.sub(r"\s*\n\s*", " ", m[0]).replace("[ ", "[").replace(" ]", "]"),
                  text) + "\n"


def zero_pins() -> list[tuple[str, cq.Shape]]:
    """The three pins that lock the joints at zero, in the places where they go in. They are tools, not parts of the
    leg."""
    pin_ = B.zero_pin().shape.val()
    y, z = M.ZERO_ROLL
    (pitch_x, pitch_z), (knee_x, knee_z) = M.ZERO_PITCH, L.from_thigh(M.zero_knee())
    places = {"roll": ((L.ROLL_FACE - 85.0, L.ROLL_Y + y, z), (-1, 0, 0)),
              "pitch": ((pitch_x, L.THIGH_OUT[0] + 45.0, pitch_z), (0, 1, 0)),
              "knee": ((knee_x, L.LINK_IN[0] + 101.0, knee_z), (0, 1, 0))}
    return [(f"{joint} pin", pin_.moved(pointing(*place))) for joint, place in places.items()]


def stub_axle(a: Assembly, name: str, loc: cq.Location, group: str, step: str) -> None:
    """A stub axle that stands on z = 0 of `loc`, and the screw through it."""
    a.add(name, B.axle_ring(), loc, group=group, step=number(step))
    fasten(a, name, "clamp")


def hub_disc(a: Assembly, joint: str, loc: cq.Location, group: str, step: str) -> None:
    a.add(f"{joint} disc", M.hub_disc(), loc * turned(0.0, L.HUB_H), group=group, step=number(step))
