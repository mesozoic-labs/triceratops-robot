# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures of the leg, drawn from the model.

    xvfb-run -a python -m cad.leg.pictures              all of them, some minutes
    xvfb-run -a python -m cad.leg.pictures inside       only those whose name starts like this
    xvfb-run -a python -m cad.leg.pictures step-07

`overview`, `inside` and `hip` show the finished leg. `step-01` and so on show one step of the assembly each: what it
adds is blue and drawn apart, a thin line leads to its place.
"""

from __future__ import annotations

import re
import sys
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field, replace
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
from PIL import Image, ImageChops

from cad.common.assembly import Assembly, Item
from cad.common.callouts import annotate
from cad.common.clearance import mesh
from cad.common.drives import Drive
from cad.common.fasteners import Screw
from cad.common.part import Part
from cad.common.render import COLOURS, render
from robot.definition import ROOT

from . import layout as L
from . import model as M
from .assembly import describe, harness, leg, zero_pins
from .steps import STEPS, number, present

OUT = ROOT / "docs/guide/images/leg"
OUTSIDE, INSIDE, FLAT_ON = (0.75, 1.35, 0.35), (-0.95, -1.3, 0.55), (0.12, 1.5, 0.1)       # where the camera stands
COVER, URETHANE, SPRING, JOINED, LINE = "#d9a400", "#c8352b", "#c8352b", "#9cc3ea", "#8a929c"
INK = "#20242a"
PICTURES: dict[str, Callable[[], None]] = {}
Point = tuple[float, float, float]


def picture(function: Callable[[], None]) -> Callable[[], None]:
    PICTURES[function.__name__.replace("_", "-")] = function
    return function


@lru_cache
def whole() -> Assembly:
    """The finished leg with its cables, covers and engraved words."""
    return harness(leg(words=True))


def natural(item: Item) -> str:
    """The color a thing has when it is not new."""
    if item.name in whole().colors:
        return whole().colors[item.name]
    if isinstance(item.thing, Drive):
        return "drive"
    if isinstance(item.thing, Screw):
        return "screw"
    if isinstance(item.thing, Part):
        return item.thing.process
    if "cover" in item.name:
        return COVER
    if "stop rod" in item.name:
        return URETHANE
    return SPRING if "spring" in item.name else "bought"


def without(items: Iterable[Item], *beginnings: str) -> list[Item]:
    return [i for i in items if not i.name.startswith(beginnings)]


def shot(name: str, items: list[Item], notes: list[tuple], *, color: Callable[[Item], str] = natural,
         clear: dict[str, float] | None = None, eye: Point = OUTSIDE, up: Point = (0, 0, 1), zoom: float = 1.1,
         size: tuple[int, int] = (1080, 1100), margin: int = 250, title: str = "",
         lines: Iterable[tuple[Point, Point]] = ()) -> None:
    """One picture with labels.

    notes: (text, target) or (text, target, "left" or "right"). A target is a point of the leg frame, the name of an
    item (its middle), or (name, move from there). clear: how solid the items are whose names start with a key, from 0
    to 1. lines: thin lines from point to point."""
    shapes, opacity = [], {}
    for n, item in enumerate(items):
        shapes.append((item.shape, color(item)))
        for start, value in (clear or {}).items():
            if item.name.startswith(start):
                opacity[n] = value
    for start, end in lines:
        way = cq.Vector(*end) - cq.Vector(*start)
        shapes.append((cq.Solid.makeCylinder(0.3, way.Length, cq.Vector(*start), way), LINE))
    where = {i.name: i.shape for i in items}

    def point(target) -> Point:
        if isinstance(target, str):
            target = (target, (0.0, 0.0, 0.0))
        if isinstance(target[0], str):
            return tuple(a + b for a, b in zip(where[target[0]].BoundingBox().center.toTuple(), target[1]))
        return target

    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{name}.png"
    pixel = render(shapes, path, eye=eye, up=up, size=size, zoom=zoom, opacity=opacity, tolerance=0.2)
    top = trim(path)
    annotate(path, lambda at: (pixel(at)[0], pixel(at)[1] - top),
             [(text, point(target), *side) for text, target, *side in notes], title=title, margin=margin)
    print(f"{name}: {path.stat().st_size // 1000} kB", flush=True)


def trim(path: Path, air: int = 24) -> int:
    """Cuts the empty strips off the top and the bottom of a picture. Returns how much went at the top."""
    drawing = Image.open(path).convert("RGB")
    drawn = ImageChops.difference(drawing, Image.new("RGB", drawing.size, "white")).getbbox()
    top, bottom = max(0, drawn[1] - air), min(drawing.height, drawn[3] + air)
    drawing.crop((0, top, drawing.width, bottom)).save(path)
    return top


def in_thigh(u: float, n: float, y: float) -> Point:
    """A point of the upper link: u from the hip toward the knee, n to the front, y outboard."""
    x, z = L.from_thigh((u, n))
    return x, y, z


def in_shank(u: float, n: float, y: float) -> Point:
    """The same for the lower link: u from the knee toward the ankle, n to the back."""
    place = L.shank(y).wrapped.Transformation()
    return tuple(place.TranslationPart().Coord(k) + u * place.Value(k, 1) + n * place.Value(k, 2) for k in (1, 2, 3))


# --- the finished leg -------------------------------------------------------------------------------------------------

@picture
def overview() -> None:
    """The finished leg from the front and outside."""
    shot("overview", whole().items, [
        ("Spine: four M6 screws hold the leg to the stand", (20, L.SPINE[0] + 5, 34), "left"),
        ("Cable bracket with the lever connectors", ("joint JP", (0, 12, 0)), "left"),
        ("Yoke: carries the pitch drive", (47, -22, 25), "left"),
        ("Pitch drive: behind this plate. Swings the leg to and fro", in_thigh(24, 12, L.THIGH_OUT[0]), "left"),
        ("Front guard over crank and rod, with the credit line", in_thigh(128, 49, 6), "left"),
        ("Upper link: two plates with pockets on their inner sides", in_thigh(140, 24, L.THIGH_OUT[0]), "left"),
        ("Knee: a pin in the lower link turns in both plates", in_thigh(L.THIGH_L, 6, L.THIGH_OUT[0]), "left"),
        ("Cable guide", ("cable guide", (-4, 0, 6)), "right"),
        ("Roll drive: swings the leg sideways", (-95, L.ROLL_Y + 27, 8), "right"),
        ("Outer arm: a bearing opposite the pitch drive", (-13, L.ARM[0], 13), "right"),
        ("Knee drive, inside its soft bumper", "knee drive", "right"),
        ("Knee bumper: the first thing to touch the floor when the robot falls on its side",
         ("knee bumper", (30, 12, 0)), "right"),
        ("Yellow covers close the connectors that stay empty", ("roll cover", (4, 6, 2)), "right"),
        ("Lower link: a box with a cover", in_shank(75, 0, L.LINK_OUT[0]), "right"),
        ("Sole, cast from soft urethane, pulled over the foot like a shoe", ("sole", (-15, 22, 0)), "right"),
    ], zoom=1.08)


@picture
def inside() -> None:
    """The upper link without its outer plate, drive and guards: crank, rod and stops."""
    items = [i for i in whole().items if i.group in ("thigh", "crank", "rod", "shank", "foot", "springs")]
    items = without(items, "outer plate", "knee drive", "knee bumper", "knee cover", "knee plug", "front guard",
                    "outer knee bearing", "thermistor", "outer axle", "knee washer", "crank/hub", "crank hub dowel",
                    "pitch disc", "pitch hub", "inner plate/hub")
    shot("inside", items, [
        ("Hip: the pitch drive turns this plate", in_thigh(0, 0, L.THIGH_IN[0]), "right"),
        ("Stop: foot forward", "front stop rod", "left"),
        ("Stop: foot back", "back stop rod", "right"),
        (f"Crank, {L.CRANK_R:g} mm long, on the knee drive", in_thigh(L.AXIS_U, 12, L.CRANK_HUB[0]), "left"),
        ("Knee drive's axis", in_thigh(L.AXIS_U, 0, L.CRANK_HUB[0]), "right"),
        ("Rod", in_thigh(L.AXIS_U + 49, L.CRANK_R, 3), "left"),
        ("Arm of the lower link, as long as the crank", in_thigh(L.THIGH_L, 17, L.LINK_OUT[0]), "left"),
        ("Knee", in_thigh(L.THIGH_L, 0, L.LINK_OUT[0]), "right"),
        ("Stop: knee bent", "bent stop rod", "right"),
        ("Stop: knee straight", "straight stop rod", "left"),
        ("Frame between the plates: three stop blocks and two thin walls in one part", ("link frame", (0, 0, -20)),
         "right"),
        ("Lower link", in_shank(75, 0, L.LINK_OUT[0]), "right"),
        ("Ankle: turns by 22° each way", in_shank(L.SHANK_L, 0, L.LINK_OUT[0]), "right"),
        ("Two springs inside the foot bring it back", ("foot core", (18, 0, 0)), "left"),
    ], eye=FLAT_ON, zoom=1.3, size=(900, 1200))


@picture
def hip() -> None:
    """The hip module and the yoke from inside and behind."""
    hidden = ("knee", "front guard", "crank")
    items = [i for i in whole().items
             if i.group in ("hip", "yoke", "cable", "thigh") and not i.name.startswith(hidden)]
    shot("hip", items, [
        ("Roll drive", ("roll drive", (-20, 0, 0)), "left"),
        ("Roll plate. The stops of the roll joint sit in front of it", (L.ROLL_PLATE[0], -103, 24), "left"),
        ("Spine: its four M6 screws go into the stand", (-44, L.SPINE[0], 29), "left"),
        ("Front bulkhead with the second roll bearing", (L.BULKHEAD[0] + 3, L.SPINE[0], 24), "right"),
        ("Pitch drive", ("pitch drive", (0, -20, -25)), "right"),
        ("Drive plate of the yoke", (0, L.DRIVE_PLATE[1], 33), "right"),
        ("Thermistor 1, under a small screw of its own", "thermistor 1", "left"),
        ("Cable of the roll drive, tied under the spine", "cable along the spine", "right"),
        ("Cable bracket", (L.BULKHEAD[1] + 2, -118, 33), "right"),
    ], eye=INSIDE, zoom=1.35, size=(1080, 900))


@picture
def measuring() -> None:
    """The foot, cut through its middle, and a sketch of a foot that measures. No part is drawn for that one."""
    colors = {"foot core": COLOURS["print"], "link box": COLOURS["mill"], "link cover": COLOURS["mill"],
              "ankle spring": SPRING, "ankle pin": COLOURS["turn"], "sole": COLOURS["cast"]}
    fig = Figure(figsize=(11, 4.7))
    today, idea = fig.subplots(1, 2)
    for item in whole().items:
        color = next((c for start, c in colors.items() if item.name.startswith(start) and "/" not in item.name), None)
        if color:
            place = item.shape.translate(cq.Vector(-L.ANKLE[0], 0, -L.ANKLE[1]))
            for line in sorted(mesh(place).rotate((-90, 0, 0)).slice(0.0).to_polygons(), key=lambda p: -np.ptp(p)):
                turns = np.sum(line[:, 0] * np.roll(line[:, 1], -1) - line[:, 1] * np.roll(line[:, 0], -1))
                for ax in (today,) if item.name == "sole" else (today, idea):
                    ax.fill(line[:, 0], line[:, 1], fc=color if turns > 0 else "white", ec=INK)
    cell, plate, half = 5.5, 2.5, L.SOLE_STRAIGHT / 2 + 21.0
    top, floor = M.FOOT_LOW, -L.SOLE_DROP - L.SOLE_R
    low, inner = top - cell - plate, half - 3.0
    side = ((half, low + plate + 2.0), (inner - 1.5, low + plate + 2.0), (inner - 1.5, low + plate),
            (inner, low + plate), (inner, low))
    right = ((half - 14.0, floor), (half, low), *side)
    idea.fill(*zip(*right, *((-x, z) for x, z in reversed(right))), fc=COLOURS["cast"], ec=INK)
    pins = [box for x in (-35.0, 35.0) for box in ((x - 1.5, low, 3.0, M.FOOT_TOP - low, "screw"),
                                                   (x - 3.0, M.FOOT_TOP, 6.0, 1.6, "screw"))]
    for x, z, wide, high, color in ((-inner, low, 2 * inner, plate, "mill"), (-9.85, low + plate, 19.7, cell, "new"),
                                    *pins):
        idea.add_patch(Rectangle((x, z), wide, high, fc=COLOURS[color], ec=INK))
    for ax, title, notes in (
            (today, "The foot", (("Lower link", (21, 26), (-20, 28)), ("Springs", (-17, -10), (-40, 8)),
                                 ("Printed nylon", (31, -21), (38, 4)), ("Soft rubber", (22, -32), (42, -42)))),
            (idea, "Idea: a foot that measures", (
                ("Load cell", (0, top - 2.5), (0, -44)), ("Aluminium plate", (-32, low + 1.2), (-38, -44)),
                ("Loose pin with a head", (35, M.FOOT_TOP + 1), (36, 6)),
                ("Thinner rubber", (20, floor + 2), (40, -44))))):
        ax.set_title(title)
        for text, at, words in notes:
            ax.annotate(text, at, words, ha="center", va="center", arrowprops={"arrowstyle": "-", "color": LINE})
        ax.set(xlim=(-54, 54), ylim=(-47, 32), aspect="equal")
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(OUT / "measuring.png", dpi=100)
    print(f"measuring: {(OUT / 'measuring.png').stat().st_size // 1000} kB", flush=True)


# --- one picture for each step ----------------------------------------------------------------------------------------

@dataclass(frozen=True)
class View:
    """How a step is drawn. apart: how far from its place each new thing is drawn, mm along x, y and z of the leg; the
    first beginning of a name that fits counts, "" stands for the sub-assembly that joins. clear: see `shot`.
    mark: where the label of a part points, counted from its middle. For parts with a hole there."""

    eye: Point
    apart: dict[str, Point] = field(default_factory=dict)
    clear: dict[str, float] = field(default_factory=dict)
    notes: tuple[tuple, ...] = ()
    mark: dict[str, Point] = field(default_factory=dict)
    zoom: float = 1.0
    size: tuple[int, int] = (1000, 900)


VIEWS = {
    "link": View((0.75, -1.3, 0.45), {
        "link cover/": (0, -92, 0), "link cover": (0, -74, 0), "upper rod bushing": (0, -34, 0),
        "lower rod bushing": (0, -34, 0), "rod": (0, -18, 0)}),
    "foot": View((0.75, 1.3, 0.25), {
        "sole": (0, 0, -78), "ankle spring": (0, 0, -20), "ankle bushing 1": (0, 26, -42),
        "ankle bushing 2": (0, -26, -42), "foot core": (0, 0, -42), "ankle pin": (0, 46, 0),
        "ankle set screw": (-18, 0, 8)}),
    "knee drive": View((0.95, -1.15, 0.5), {
        "outer plate/": (0, -42, 0), "knee drive dowel": (0, -26, 0), "knee drive": (0, 45, 0),
        "outer knee bearing": (0, -30, 0)}, mark={"outer plate": (29, -6, -35)}),
    "crank": View((0.95, -1.15, 0.5), {
        "crank/": (0, -78, 0), "crank journal": (0, -58, 0), "crank hub dowel": (0, -14, 0), "crank": (0, -34, 0)}),
    "hang rod": View((0.95, -1.15, 0.5), {
        "crank rod pin": (0, -76, 0), "knee washer": (0, -3, 0), "": (0, -48, 0)}),
    "stops": View((0.85, -1.2, 0.6), {
        "link frame": (0, -58, 0), "straight stop rod": (0, -76, 0), "straight stop": (0, -58, 0),
        "back stop rod": (0, -82, 0), "front stop rod": (0, -82, 0), "bent stop rod": (0, -82, 0)},
        mark={"link frame": (-16, 0, -4)}),
    "close thigh": View((1.15, -0.75, 0.55), {
        "outer plate/": (0, 62, 0), "inner knee bearing": (0, -76, 0), "crank bearing": (0, -76, 0),
        "knee washer": (0, -16, 0), "inner plate": (0, -48, 0)}),
    "guards": View((1.0, 1.0, 0.45), {
        "outer plate/": (0, 40, 0), "knee bumper": (0, 62, 0), "front guard": in_thigh(0, 55, 0)}),
    "roll drive": View((1.2, 0.75, 0.55), {
        "roll plate/": (44, 0, 0), "roll drive dowel": (24, 0, 0), "roll drive": (-42, 0, 0),
        "roll out stop": (22, 0, 0), "roll in stop": (22, 0, 0)}, mark={"roll plate": (3, -30, 20)}),
    "roll stops": View((1.2, 0.75, 0.55), {
        "roll out stop/": (62, 0, 0), "roll in stop/": (62, 0, 0), "roll out stop rod": (30, 0, -14),
        "roll in stop rod": (30, 0, 14), "roll": (30, 0, 0)}),
    "spine": View((0.8, 1.15, 0.55), {
        "roll plate/": (-88, 0, 0), "rear spine dowel": (22, 0, 0), "front spine dowel": (66, 0, 0),
        "spine/": (44, 46, 0), "spine": (44, 0, 0)}, mark={"spine": (12, 5, 30)}),
    "yoke frame": View((0.85, -1.05, 0.75), {
        "rear wall/top": (-62, 0, 40), "rear wall/": (-62, 0, 0), "rear wall dowel": (-20, 0, 0),
        "stop pad/": (-6, 0, 0), "stop pad": (-22, 0, 0), "rear wall": (-40, 0, 0), "front wall/": (66, 0, 0),
        "front wall dowel": (20, 0, 0),
        "front wall": (40, 0, 0), "drive plate/top": (0, -30, 0), "drive plate/sensor": (0, -26, 0),
        "top plate": (0, 0, 40)}, mark={"drive plate": (-23, -3, 12)}),
    "hang yoke": View((0.45, 1.2, 0.55), {
        "rear wall/hub": (176, 0, 0), "roll disc": (20, 0, 0), "roll hub dowel": (42, 0, 0), "": (84, 0, 0)},
        mark={"roll disc": (2, 4, 15)}),
    "bulkhead": View((1.0, 0.95, 0.5), {
        "front bulkhead/": (66, 0, 0), "front bearing": (54, 0, 0), "front bulkhead": (32, 0, 0),
        "front axle/": (108, 0, 0), "front axle": (80, 0, 0)}, mark={"front bulkhead": (3, 12, 2)}),
    "pitch drive": View((0.8, 1.2, 0.3), {
        "drive plate/": (0, 40, 0), "pitch drive dowel": (0, 26, 0), "pitch drive": (0, -6, -92),
        "outer arm/": (0, 96, 0), "outer arm": (0, 76, 0), "arm bearing": (0, 52, 0)}),
    "hang leg": View((0.8, 1.2, 0.3), {
        "inner plate/hub": (0, 86, -112), "outer axle/": (0, 74, 0), "outer axle": (0, 50, 0),
        "pitch disc": (0, 5, -46), "pitch hub dowel": (0, 5, -72), "": (0, 5, -112)}, zoom=1.05, size=(1000, 1100),
        mark={"pitch disc": (0, 2, 15)}),
    "cable guides": View((1.0, 0.95, 0.5), {
        "cable guide/": (0, 0, 52), "cable guide": (0, 0, 30), "cable bracket/": (62, 0, 0),
        "cable bracket": (38, 0, 0), "roll plate/sensor": (-24, 0, 0), "outer plate/sensor": (0, 26, 0)},
        zoom=1.05, size=(1000, 1100), mark={"cable bracket": (1, -19, 6)}),
    "covers": View((0.8, 1.2, 0.3), zoom=1.05, size=(1000, 1100), notes=(
        ("The boot goes round the knee, wide end up, and is closed at the back", in_thigh(L.THIGH_L, 0, 20), "left"),)),
    "zero": View((-0.7, 1.25, 0.35), zoom=1.05, size=(1000, 1100), notes=(
        ("Roll pin, from behind into the rear wall", "roll pin"), ("Pitch pin, from outside into the drive plate",
                                                                  "pitch pin"),
        ("Knee pin, from outside into the lower link", "knee pin tool"))),
    "cables": View(OUTSIDE, zoom=1.05, size=(1000, 1100), notes=(
        ("Plug of the roll drive", "roll plug"),
        ("Plug of the knee drive, behind the bumper", ("knee plug", (-10, -6, 9))),
        ("Yellow: covers on the free connectors", ("roll cover", (4, 6, 2))),
        ("Lever connectors JP and JN on the bracket", "joint JP"),
        ("Two ties at each end of the guide", ("cable guide", (0, 0, 6)))))}

JOINS = {"link": "Lower link with foot, from steps {} and {}", "yoke": "Yoke frame, from step {}",
         "thigh": "Leg, from steps {} to {}"}
SHORT = {"SHAFT-HARD": "Pin", "BUSH-PTFE": "Bushing", "ISO8734": "Dowel", "PU-ROD": "Urethane rod",
         "THRUST": "Plastic washer", "IR": "Stub axle", "DIN2098": "Ankle spring", "ISO4029": "Set screw"}


def short(thing) -> str:
    """What a thing is called in a picture."""
    if isinstance(thing, Part):
        return f"{thing.number} {thing.name}"
    if isinstance(thing, Drive):
        return f"Drive {thing.sku}"
    if isinstance(thing, Screw):
        return f"{thing.size} × {thing.length:g}{' flat head' if thing.head == 'flat' else ''}"
    key = next(k for k in SHORT if thing.id.startswith(k + "-"))
    if key in ("PU-ROD", "THRUST", "DIN2098"):
        return SHORT[key]
    size = re.sub(r"(?<=\d)H6", "", thing.id.removeprefix(key + "-").removesuffix("-45H").removesuffix("-A1"))
    return f"{SHORT[key]} {size.split('-')[0].replace('x', ' × ')}"


def step(key: str) -> None:
    """The picture of one step."""
    n, view, a = number(key), VIEWS[key], whole() if key == "cables" else leg(words=True)
    here, joins = present(n), STEPS[n - 1].joins
    joined = {m for m in here if m < n and STEPS[m - 1].table in _tables(joins)}
    items, color, lines, at = [], {}, [], {}
    for item in a.items:
        if item.step not in here:
            continue
        new, comes = item.step == n, item.step in joined
        start = next((s for s in view.apart if s and item.name.startswith(s)), None) if new else "" if comes else None
        move = view.apart.get(start, (0, 0, 0)) if start is not None else (0, 0, 0)
        if any(move):
            middle = item.shape.BoundingBox().center
            item = replace(item, loc=cq.Location(cq.Vector(*move)) * item.loc, _shape=None)
            if new:
                lines.append(((middle + cq.Vector(*move)).toTuple(), middle.toTuple()))
        items.append(item)
        color[item.name] = (natural(item) if key == "cables" else "new") if new else JOINED if comes else "old"
        if new:
            at.setdefault(describe(item.thing)[0], []).append(item)
    if key == "zero":
        for name, shape in zero_pins():
            name = {"knee pin": "knee pin tool"}.get(name, name)
            items.append(Item(name, None, cq.Location(), "", n, shape))
            color[name] = "new"
    if key == "covers":
        boot = M.knee_boot()
        place = cq.Plane(origin=(L.KNEE[0] - 215.0, 0, L.KNEE[1] - 80.0), xDir=(1, 0, 0), normal=(0, -1, 0)).location
        items.append(Item("knee boot", boot, place, "", n))
        color["knee boot"] = "new"
        at[boot.number] = [items[-1]]
    eye = cq.Vector(*view.eye)
    def nearest(found: list[Item]) -> str:
        return max(found, key=lambda i: i.shape.BoundingBox().center.dot(eye)).name
    notes = list(view.notes)
    if key != "cables":
        for found in at.values():
            count = f"{len(found)} × " if len(found) > 1 else ""
            name = nearest(found)
            notes.append((count + short(found[0].thing), (name, view.mark.get(name, (0, 0, 0)))))
    if joins:
        steps_ = sorted(joined)
        notes.append((JOINS[joins].format(steps_[0], steps_[-1]),
                      nearest([i for i in items if i.step in joined and isinstance(i.thing, Part)])))
    shot(f"step-{n:02d}", items, notes, color=lambda i: color[i.name], clear=view.clear, eye=view.eye, zoom=view.zoom,
         size=view.size, lines=lines)


def _tables(joins: str) -> set[str]:
    """A sub-assembly that joins, and those that joined it before."""
    found = {joins} if joins else set()
    for s in reversed(STEPS):
        if s.table in found and s.joins:
            found.add(s.joins)
    return found


for _s in STEPS:
    PICTURES[f"step-{number(_s.key):02d}"] = lambda key=_s.key: step(key)


def main(wanted: list[str]) -> int:
    chosen = [n for n in PICTURES if not wanted or n.startswith(tuple(wanted))]
    if not chosen:
        print(f"no such picture. There are: {', '.join(PICTURES)}")
        return 1
    for name in chosen:
        PICTURES[name]()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
