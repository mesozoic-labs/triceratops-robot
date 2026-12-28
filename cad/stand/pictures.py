# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures for the stand's README and for its building steps, drawn from the model.

    xvfb-run -a python -m cad.stand.pictures            all of them, about ten minutes
    xvfb-run -a python -m cad.stand.pictures step-03    only those whose name starts like this
"""

from __future__ import annotations

import math
import sys
from collections.abc import Callable
from functools import lru_cache

import cadquery as cq
import numpy as np
from PIL import Image, ImageChops, ImageDraw

from cad.common.assembly import Assembly, Item
from cad.common.callouts import _font, annotate
from cad.common.fasteners import Bought, Screw
from cad.common.part import Part
from cad.common.render import render
from cad.leg import layout as leg
from cad.rig import model as rig
from cad.rig.bought import METRIC as S
from cad.rig.pictures import Tube, clamps, without
from robot.definition import ROOT

from . import calc, hit, reach
from . import model as m

OUT = ROOT / "docs/guide/images/stand"
GUARD_SIDE, POST_SIDE = (0.62, 1.35, 0.55), (-0.75, -1.3, 0.6)          # where the camera stands
STEP = m.STEP
PICTURES: dict[str, Callable[[], None]] = {}
COLORS: dict[str, str] = {}             # of things that only a picture has
SHOWN = {"electronics box": "#c9ced4", "ring lug M6": "#c98b3c", "stop button": "#cc2b1d"}
SIT_POSE = (0.0, -17.5, 36.0, -18.5)    # roll, pitch, flexion, ankle when the leg sits on the stop of its knee
Point = tuple[float, float, float]


def picture(function: Callable[[], None]) -> Callable[[], None]:
    PICTURES[function.__name__.replace("_", "-")] = function
    return function


def natural(item: Item) -> str:
    if item.name in COLORS:
        return COLORS[item.name]
    if isinstance(item.thing, Screw):
        return "screw"
    if isinstance(item.thing, Part):
        return item.thing.process
    if isinstance(item.thing, Bought):
        return SHOWN.get(item.thing.id.removeprefix("reference: "), getattr(item.thing, "color", None) or "bought")
    return "drive"


def shot(name: str, items: list[Item], notes: list[tuple], *, new: Callable[[Item], bool] | None = None,
         eye: Point = GUARD_SIDE, up: Point = (0, 0, 1), zoom: float = 1.0, size: tuple[int, int] = (1080, 900),
         glass: float = 0.14, clear: dict[str, float] | None = None, title: str = "", margin: int = 250) -> None:
    """One labeled picture.

    notes: (text, target) or (text, target, side). A target is a point, the name of an item (its middle), or
    (name, move from there).
    new: which items this step adds; they turn blue and the rest pale. clear: how solid an item is, 0 to 1.
    zoom: 1 shows everything, more cuts something off."""
    shapes, opacity = [], {}
    for n, item in enumerate(items):
        shapes.append((item.shape, natural(item) if new is None else "new" if new(item) else "old"))
        if item.name == "guard sheet":
            opacity[n] = glass if new is None or not new(item) else 0.3
        if item.name in (clear or {}):
            opacity[n] = clear[item.name]
    where = {i.name: i.shape for i in items}

    def point(target) -> Point:
        if isinstance(target, str):
            target = (target, (0.0, 0.0, 0.0))
        if isinstance(target[0], str):
            return tuple(a + b for a, b in zip(where[target[0]].BoundingBox().center.toTuple(), target[1]))
        return target

    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{name}.png"
    pixel = render(shapes, path, eye=eye, up=up, size=size, zoom=zoom * whole([s for s, _ in shapes], eye, up, size),
                   opacity=opacity, tolerance=0.25)
    left, top = trim(path)
    annotate(path, lambda at: (pixel(at)[0] - left, pixel(at)[1] - top),
             [(text, point(target), *side) for text, target, *side in notes], title=title, margin=margin)
    print(f"{name}: {path.stat().st_size // 1000} kB", flush=True)


def whole(shapes: list, eye: Point, up: Point, size: tuple[int, int]) -> float:
    """The zoom of cad/common/render.py with which all shapes are just inside the picture."""
    at = []
    for shape in shapes:
        if isinstance(shape, Tube):
            at += [p.toTuple() for p in shape.points]
        else:
            box = shape.BoundingBox()
            at += [(x, y, z) for x in (box.xmin, box.xmax) for y in (box.ymin, box.ymax) for z in (box.zmin, box.zmax)]
    at, ahead = np.array(at), -np.array(eye, dtype=float)
    low, high = at.min(axis=0), at.max(axis=0)
    at -= (low + high) / 2                                          # the camera looks at the middle
    right = np.cross(ahead, np.array(up, dtype=float))
    right /= np.linalg.norm(right)
    above = np.cross(right, ahead)
    above /= np.linalg.norm(above)
    shape = size[0] / size[1]
    seen = np.linalg.norm(high - low) / 2 / min(1.0, shape) / 1.1   # above the middle, with zoom 1
    return 0.97 * seen / max(np.abs(at @ above).max(), np.abs(at @ right).max() / shape)


def trim(path, air: int = 20) -> tuple[int, int]:
    """Cuts the empty strips off all four sides. Returns how much went on the left and at the top."""
    image = Image.open(path).convert("RGB")
    x0, y0, x1, y1 = ImageChops.difference(image, Image.new("RGB", image.size, "white")).getbbox()
    left, top = max(0, x0 - air), max(0, y0 - air)
    image.crop((left, top, min(image.width, x1 + air), min(image.height, y1 + air))).save(path)
    return left, top


# --- things that only a picture has -----------------------------------------------------------------------------------

@lru_cache
def real_leg() -> Assembly:
    from cad.leg.assembly import leg as build
    return build()


def cross(z: float) -> list[Item]:
    """The cross on the foot plate, right under the hip."""
    return [extra(f"cross {n}", "#1f242b", cq.Workplane("XY").box(*size, 0.8).translate((0, 0, z + 0.4)))
            for n, size in enumerate(((60, 2.6), (2.6, 60)))]


def the_leg(hip: float, pose: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0)) -> list[Item]:
    """The leg of cad/leg in this pose (roll, pitch, flexion, ankle), its hip at this height."""
    out = []
    for item in real_leg().items:
        # The springs of the ankle bend. In a picture they follow the foot by half of its angle.
        group, q = (("foot", (*pose[:3], pose[3] / 2)) if item.group == "springs" else (item.group, pose))
        place = cq.Location(cq.Vector(0, 0, hip)) * leg.location(leg.place(group, q))
        moved = Item(f"leg/{item.name}", item.thing, place * item.loc, "leg", 0, item.shape.moved(place))
        if "spring" in item.name or "stop plug" in item.name or "stop rod" in item.name:
            COLORS[moved.name] = "#c8352b"
        elif "cover" in item.name:
            COLORS[moved.name] = "#d9a400"
        out.append(moved)
    return out


def on_leg(hip: float, pose: tuple[float, ...], group: str, at: Point) -> Point:
    """Where a point of the leg, given in its zero pose, is in the picture."""
    place = leg.place(group, pose) @ (*at, 1.0)
    return place[0], place[1], place[2] + hip


def clamp(name: str, x: float, y: float, turn: float) -> Item:
    """An F-clamp over the edge of the table at x, y. turn: 0 grips toward the guard side, -90 toward the toe side, 180
    toward the post side."""
    place = cq.Location(cq.Vector(x, y, 0), cq.Vector(0, 0, 1), turn)
    return Item(name, clamps()[0].thing, place, "clamps", STEP["place"])


def stand_clamps() -> list[Item]:
    """The two clamps of the stand at two corners across from each other."""
    (x0, _), (_, y1) = calc.CLAMPS
    return [clamp("clamp guard side", x0, m.BOARD_Y + rig.BOARD / 2 + 2, 180.0),
            clamp("clamp heel side", -rig.BOARD / 2 - 2, y1, -90.0)]


def table(x: tuple[float, float], y: tuple[float, float]) -> Item:
    shape = cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], 25).translate(
        ((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, -2 * S.board - 12.5))
    COLORS["table"] = "#eceae4"
    return Item("table", Bought("table", "", shape), cq.Location(), "table", 0)


def extra(name: str, color: str, shape: cq.Workplane, step: int = 0) -> Item:
    COLORS[name] = color
    return Item(name, Bought(name, "", shape), cq.Location(), "extra", step)


def cut(item: Item, box: cq.Workplane) -> Item:
    """Only the piece of this item that lies in the box."""
    return Item(item.name, item.thing, item.loc, item.group, item.step, item.shape.intersect(box.val()))


def pulled(items: list[Item], moves: dict[str, Point]) -> list[Item]:
    """Pulled apart: items whose name starts with a key are moved by that much. The longest key that fits counts."""
    out = []
    for i in items:
        keys = sorted((k for k in moves if i.name.startswith(k)), key=len)
        way = cq.Location(cq.Vector(*(moves[keys[-1]] if keys else (0, 0, 0))))
        out.append(Item(i.name, i.thing, way * i.loc, i.group, i.step, i.shape.moved(way)) if keys else i)
    return out


def up_to(step: int, letter: str = "A", **more) -> list[Item]:
    """The stand as it is after this step of cad/stand/BUILD.md."""
    return [i for i in m.setup(letter, **more).items if i.step <= step and i.group != "reference"]


TOP = m.plate_top()


# --- setups -----------------------------------------------------------------------------------------------------------

@picture
def overview() -> None:
    hip = m.hip_free()
    items = m.setup("A", box=True).items + the_leg(hip) + stand_clamps() + [table((-301, 1200), (-400, 261))]
    x = m.POST_X
    shot("overview", items, [
        ("two posts, the rig's uncut bars of 1 m", (x, m.POST_Y + 20, 930)),
        ("carriage: two bars that carry the leg and slide on the posts", (m.BAR_X, m.FACE, hip + 150)),
        ("clear sheet between the leg and the people", (m.GUARD_X - 150, m.GUARD_Y, 500)),
        ("foot plate, its inner end on the load cell", (-120, 150, TOP)),
        ("electronics box, outside the reach of the leg", ("electronics box", (0, 0, 120))),
        ("clamps at two corners across from each other", ("clamp guard side", (0, 0, 40))),
        ("the rig's board", (150, 259, -9)),
    ], size=(1180, 960), title="The stand with the leg, setup A")


@picture
def setup_a() -> None:
    hip = m.hip_free()
    items = m.setup("A").items + the_leg(hip)
    shot("setup-a", items, [
        ("the carriage is screwed to the posts: four brackets behind it", (m.BAR_X, m.FACE, hip + 150)),
        ("the stop hangs right under the carriage", ("stop beam", (40, 20, 0))),
        (f"at least {m.FREE_AIR:.0f} mm of air when the leg hangs straight down", (30, 40, TOP + 60)),
        ("sheet raised by two slot nuts", (m.GUARD_X - 150, m.GUARD_Y, 480)),
        ("this side stays open: room for slow gestures", (190, -80, TOP + 260), "left"),
    ], size=(900, 1180), title="Setup A: the leg hangs free")


@picture
def setup_b() -> None:
    hip = m.hip_loaded()
    items = m.setup("B").items + the_leg(hip) + cross(TOP)
    shot("setup-b", items, [
        ("hip locked: the four screws into the posts are tight", (m.BAR_X, m.FACE, hip + 150)),
        (f"hip {-leg.FLOOR_Z:.0f} mm over the plate, all joints at zero", (0, -20, hip)),
        ("cross on the foot plate, right under the hip", (0, 28, TOP)),
        ("load cell under the inner end of the plate, which is drawn see-through here", ("load cell", (0, 6, -10))),
        ("strip: it holds the outer edge of the plate on the guard posts", (150, m.GUARD_Y - 38, TOP - 40)),
    ], clear={"foot plate": 0.45}, glass=0.18, size=(900, 1180), title="Setup B: the foot presses on the plate")


@picture
def setup_c() -> None:
    hip = m.hip_sit()
    items = m.setup("C", hip=hip, weight=True).items + the_leg(hip, SIT_POSE)
    shot("setup-c", items, [
        ("the carriage slides: its four screws into the posts are loose by a quarter turn",
         (m.BAR_X, m.FACE, hip + 150)),
        ("the stop: it catches the carriage if the foot slips away", ("stop beam", (40, 20, 0))),
        ("steel disc of the rig as extra weight", ("disc", (60, 0, 110))),
        ("the foot stands under the hip", (0, 60, TOP)),
    ], size=(900, 1180), title="Setup C: the leg stands up and sits down")


def at_the_bar(back: float = 0.0) -> tuple[float, tuple[float, float, float, float]]:
    """Height of the hip, and the pose of the leg when its sole is `back` mm behind the bar. The foot hangs loose."""
    return m.hip_bar(m.BARS[1]), (0.0, *map(math.degrees, hit.at_the_bar(back)), 0.0)


@picture
def setup_d() -> None:
    hip, pose = at_the_bar()
    items = m.setup("D").items + the_leg(hip, pose)
    shot("setup-d", items, [
        ("hip locked, lower than in setup B", (m.BAR_X, m.FACE, hip + 150)),
        ("bar: three layers of plywood on a base, screwed on the rails", (75, 52, m.bar_top() - 30)),
        ("the sole runs against this edge", (m.BLOCK_X[0], 45, m.bar_top())),
        ("sheet down on the board", (m.GUARD_X - 150, m.GUARD_Y, 360)),
        ("foot plate, load cell and strip are off", (-150, 60, 0)),
    ], size=(900, 1180), title="Setup D: the foot runs against a bar")


# --- wood and plans ---------------------------------------------------------------------------------------------------

class Plan:
    """A flat drawing in millimeters, seen from above, with x to the right and y upward."""
    FINE = 3                            # drawn so much larger and then reduced, which smooths it

    def __init__(self, x: tuple[float, float], y: tuple[float, float], wide: int, *, turned: bool = False,
                 head: int = 46) -> None:
        self.x, self.y, self.scale = x, y, self.FINE * wide / (x[1] - x[0])
        self.head, self.turned = self.FINE * head, turned
        size = (self.FINE * wide, round(self.scale * (y[1] - y[0])) + self.head)
        self.image = Image.new("RGB", size, "white")
        self.draw = ImageDraw.Draw(self.image)

    def at(self, x: float, y: float) -> tuple[float, float]:
        """turned: seen from the guard side, so the toe side is on the left and the post side at the top."""
        across = (self.x[1] - x) if self.turned else (x - self.x[0])
        down = (y - self.y[0]) if self.turned else (self.y[1] - y)
        return across * self.scale, down * self.scale + self.head

    def box(self, x0: float, y0: float, x1: float, y1: float, *, fill: str | None = None, line: str = "#1f242b",
            thick: int = 2, dashed: bool = False) -> None:
        corners = [self.at(x0, y0), self.at(x1, y0), self.at(x1, y1), self.at(x0, y1)]
        if fill:
            self.draw.polygon(corners, fill=fill)
        for p, q in zip(corners, corners[1:] + corners[:1]):
            self.line(p, q, line, thick, dashed)

    def line(self, p, q, color: str, thick: int = 2, dashed: bool = False) -> None:
        """Between two points of the image."""
        n = max(1, round(math.dist(p, q) / (self.FINE * 9))) if dashed else 1
        for k in range(n):
            a, b = k / n, (k + (0.55 if dashed else 1.0)) / n
            self.draw.line([(p[0] + a * (q[0] - p[0]), p[1] + a * (q[1] - p[1])),
                            (p[0] + b * (q[0] - p[0]), p[1] + b * (q[1] - p[1]))], fill=color, width=self.FINE * thick)

    def round(self, x: float, y: float, r: float, fill: str, line: str = "#1f242b") -> None:
        cx, cy = self.at(x, y)
        r *= self.scale
        self.draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=fill, outline=line, width=self.FINE * 2)

    def text(self, x: float, y: float, text: str, size: int = 20, *, bold: bool = False, color: str = "#191c21",
             anchor: str = "mm") -> None:
        self.draw.multiline_text(self.at(x, y), text, font=_font(self.FINE * size, bold), fill=color, anchor=anchor,
                                 align="center" if anchor[0] == "m" else "left", spacing=self.FINE * 5)

    def save(self, name: str, title: str) -> None:
        self.draw.text((self.FINE * 14, self.FINE * 10), title, font=_font(self.FINE * 26, True), fill="#191c21")
        size = (self.image.width // self.FINE, self.image.height // self.FINE)
        small = self.image.resize(size, Image.Resampling.LANCZOS)
        path = OUT / f"{name}.png"
        OUT.mkdir(parents=True, exist_ok=True)
        small.quantize(256, method=Image.Quantize.FASTOCTREE, dither=Image.Dither.NONE).save(path, optimize=True)
        print(f"{name}: {path.stat().st_size // 1000} kB", flush=True)


@picture
def saw_plan() -> None:
    """All new pieces on one panel."""
    names = {p.number: p.name for p in m.made_parts()}
    plan = Plan((-16, 676), (-52, 628), 1080)
    plan.box(0, 0, m.PANEL, m.PANEL, fill="#f4efe4")
    for number, x, y, wide, high in m.CUTS:
        plan.box(x, y, x + wide, y + high, fill="#e3cba2")
        small = min(wide, high) < 70 and wide < 200
        words = names[number].replace("Foot of a stop button", "Foot of a\nstop button")
        text = f"{number[-3:]}\n{wide:g} × {high:g}" if small else f"{number}\n{words}\n{wide:g} × {high:g}"
        if number == "TR-S-103":
            text = f"{number} {words}, {wide:g} × {high:g}"
        plan.text(x + wide / 2, y + high / 2, text, 12 if wide < 40 else 14 if small else 18)
    plan.text(m.PANEL / 2, -26,
              f"panel {m.PANEL:.0f} × {m.PANEL:.0f} mm (2 × 2 ft), 5 mm between the pieces for the saw", 18)
    plan.text(300, 580, "rest", 16, color="#6b7178")
    plan.save("saw-plan", "The new pieces on one panel (mm)")


def heads(name: str, spots: list[Point], step: int = 0) -> list[Item]:
    """Heads of wood screws, as flat discs."""
    return [extra(f"{name} {n}", "#5b636c", cq.Workplane("XY").circle(4.2).extrude(1.2).translate(at), step)
            for n, at in enumerate(spots)]


@picture
def step_00() -> None:
    """The three things that are glued, side by side."""
    a, d = m.setup("A"), m.setup("D")
    plate = [i for i in a.items if i.name in ("foot plate", "strip")]
    low = TOP - S.board - m.NARROW
    plate = pulled(plate, {"foot plate": (0, 0, -low), "strip": (0, 0, -low)})
    top = TOP - low
    plate += heads("screw plate", [(x, m.STRIP_Y, top) for x in (-140, 20, 180)])
    plate += cross(top)
    shift = (430.0, 60.0, -m.RAIL_TOP)
    bar = pulled([i for i in d.items if i.name in ("bar base", "bar layer 0", "bar layer 1", "bar layer 2")],
                 {"bar": shift})
    bar += heads("screw bar", [(x + shift[0], y + shift[1], m.bar_top() + shift[2]) for x, y in ((60, -34), (60, 22))])
    stop = [Item("stop beam", m.stop_beam(), cq.Location(cq.Vector(430, -230, S.board)), "stop")]
    stop += [Item(f"stop block {n}", m.stop_block(), cq.Location(cq.Vector(430, -230, (n + 2) * S.board)), "stop")
             for n in range(2)]
    stop += heads("screw stop", [(430 + x, -230, 3 * S.board) for x in (-22, 22)])
    shot("step-00", plate + bar + stop, [
        ("foot plate TR-S-102 on the strip TR-S-103, outer faces flush", (-60, m.GUARD_Y - m.H, top - 30)),
        ("three wood screws 4 × 30 from above", (-140, m.STRIP_Y, top)),
        ("cross where the foot stands", (0, 0, top)),
        ("bar: three layers TR-S-105 on the base TR-S-104", (490, 112, 60)),
        ("this edge gets round: the sole hits it", (460, 60, m.bar_top() - m.RAIL_TOP)),
        ("stop: two blocks TR-S-107 on the beam TR-S-106", (470, -200, 40)),
    ], eye=(0.35, 1.0, 1.0), size=(1180, 860), title="Glued the day before")


@picture
def step_01() -> None:
    """The seven new holes, seen from above."""
    part = m.board()
    items = [Item("board", part, cq.Location(), "base")]
    half = rig.BOARD / 2
    notes = []
    for f in sorted((f for f in part.features if f.tag != "old"), key=lambda f: (f.at[0], f.at[1])):
        x, y = f.at[0], f.at[1]
        notes.append((f"{f.note}, {f.d:g} mm\n{x + half:.0f} from the heel side\n{y + half:.0f} from the post side",
                      (x, y, 0), "left" if x < 0 else "right"))
    notes += [("guard side: a batten under this edge", (-60, half - 6, 0), "left"),
              ("post side: a batten under this edge", (-60, -half + 6, 0), "left"),
              ("holes of the rig, stay empty", (*max(m.old_holes(), key=sum), 0), "right")]
    shot("step-01", items, notes, eye=(0, 0, 1), up=(0, 1, 0), size=(820, 820),
         title="Seven new holes in the rig's board, from above (mm)")


@picture
def step_01b() -> None:
    items = up_to(STEP["base"])
    shot("step-01b", items, [
        ("rail 320 mm, held by two M8 × 30 from below", (m.POST_X, 30, 40)),
        (f"{m.RAIL_Y - rig.RAIL / 2 - m.BOARD_Y + rig.BOARD / 2:.0f} mm of the board stay free on the post side",
         (m.POST_X + 45, m.RAIL_Y - rig.RAIL / 2 - 50, 0)),
        ("stud for the load cell: M8 × 40 from below, large washer, thin nut", "stud/nut"),
        ("bracket for a guard post: M8 × 40 from above", ("guard post heel foot", (0, -10, -6))),
    ], new=lambda i: i.name not in ("board", "batten post side", "batten guard side"))


@picture
def step_01c() -> None:
    shot("step-01c", up_to(STEP["base"]), [
        ("four M8 × 30 with large washers hold the rails", "rail heel/screw0"),
        ("M8 × 40 with a large washer: the stud", "stud"),
        ("large washer and locknut under each guard post", ("guard post toe foot/down", (0, 0, -34))),
        ("batten", ("batten guard side", (40, 0, -8))),
    ], new=lambda i: i.name not in ("board", "batten post side", "batten guard side"), eye=(0.55, 1.0, -0.9),
         title="The same from below")


def shorter(items: list[Item], low: float, high: float, *names: str) -> list[Item]:
    """The posts are long. Only their piece between these heights is drawn."""
    room = cq.Workplane("XY").box(3000, 3000, high - low).translate((0, 0, (low + high) / 2))
    return [cut(i, room) if i.name in names else i for i in items]


POSTS = ("post heel", "post toe")


@picture
def step_02() -> None:
    items = shorter(up_to(STEP["posts"]), 0, 330, *POSTS)
    shot("step-02", items, [
        ("post, 1 m long: goes on upward", (m.POST_X, m.POST_Y + 20, 290)),
        ("bracket on the guard side of each post", ("post heel foot guard side", (0, 8, 4))),
        ("bracket on the post side of each post", ("post toe foot post side", (0, -8, 4))),
        ("82 mm between the posts", (0, m.POST_Y + 20, 180)),
        ("post side of the rails flush with these brackets", (m.POST_X, m.RAIL_Y - 160, 20)),
    ], new=lambda i: i.step == STEP["posts"], eye=(1.25, 0.75, 0.6))


@picture
def step_03() -> None:
    hip = m.hip_free()
    items = shorter(up_to(STEP["carriage"]), hip - 130, hip + 270, *POSTS)
    items = [i for i in items if i.name in POSTS or i.group == "carriage"]
    shot("step-03", items, [
        ("post", (-m.POST_X, m.POST_Y - 20, hip + 230)),
        ("bar of the carriage, 250 mm", (-m.BAR_X, m.BAR_Y - 20, hip + 60)),
        ("two brackets on each bar, inside the gap between the posts", ("bar heel hanger upper", (0, -10, 0))),
        ("screw into the bar: stays tight", ("bar toe hanger lower/screw0", (0, 0, 0))),
        ("screw into the post: this one holds the height", ("bar toe hanger lower/screw1", (0, 0, 0))),
    ], new=lambda i: i.group == "carriage", eye=(-0.5, -1.3, 0.45), size=(900, 1100),
         title="The carriage, seen from the post side")


@picture
def step_03b() -> None:
    """A slice through the upper brackets, seen from above."""
    hip = m.hip_free()
    at = hip + m.HANGERS[1]
    room = cq.Workplane("XY").box(400, 400, 26).translate((0, m.POST_Y, at))
    items = [cut(i, room) for i in up_to(STEP["carriage"])
             if i.name in POSTS or i.name.startswith(("bar heel", "bar toe"))]
    items = [i for i in items if i.shape.Volume() > 1]
    shot("step-03b", items, [
        ("post", (m.POST_X, m.POST_Y, at + 13)),
        ("bar of the carriage", (m.BAR_X, m.BAR_Y, at + 13)),
        ("bracket", (m.CORNER[0] - 3, m.CORNER[1] - 30, at + 13)),
        ("screw into the post, from inside the gap: the short arm of the key goes in here",
         ("bar toe hanger upper/screw1", (-6, 0, 0))),
        ("screw into the bar, from the post side", ("bar heel hanger upper/screw0", (0, -6, 0))),
        ("the leg's spine will lie on this face", (-m.BAR_X, m.FACE, at + 13)),
    ], new=lambda i: i.group == "carriage" and "hanger" in i.name, eye=(0, 0, 1), up=(0, -1, 0),
         size=(900, 620), title="A slice through the carriage, from above. The post side is at the top")


@picture
def step_03c() -> None:
    """The four slot nuts for the leg, seen from the guard side."""
    hip = m.hip_free()
    items = [i for i in up_to(STEP["carriage"]) if i.name in ("bar heel", "bar toe") or "/hip nut" in i.name]
    items += [extra(f"mark {n}", "#c83c28", cq.Workplane("XY").box(96, 1, 1).translate((0, m.FACE + 1, hip + z)))
              for n, z in enumerate((-15.0, 25.0))]
    low = hip + m.BAR_Z[0]
    shot("step-03c", items, [
        (f"upper pair of M6 nuts: {25 - m.BAR_Z[0]:.0f} mm above the lower end", (-m.BAR_X, m.FACE, hip + 25)),
        (f"lower pair: {-15 - m.BAR_Z[0]:.0f} mm above the lower end", (-m.BAR_X, m.FACE, hip - 15)),
        ("lower end of the bars", (m.BAR_X + 12, m.FACE, low)),
        ("both bars end at the same height", (0, m.FACE, hip + m.BAR_Z[1])),
    ], new=lambda i: "/hip nut" in i.name, eye=(0.25, 1.0, 0.18), size=(700, 900),
         title="Four slot nuts M6 for the leg")


@picture
def step_04() -> None:
    hip = m.hip_free()
    items = shorter(up_to(STEP["stop"]), hip - 200, hip + 60, *POSTS, "bar heel", "bar toe")
    items = [i for i in items if i.name in POSTS or i.group in ("carriage", "stop") and "hanger upper" not in i.name
             and "/hip nut" not in i.name]
    shot("step-04", items, [
        ("beam behind both posts, M8 × 30 with a large washer", ("stop/screw0", (0, 0, 0))),
        ("the two blocks stand between the posts", (0, m.POST_Y - 8, hip + m.BAR_Z[0])),
        ("the lower brackets of the carriage lie on them", ("bar toe hanger lower", (4, -14, -20))),
    ], new=lambda i: i.group == "stop", eye=(-0.6, -1.2, 0.75), size=(980, 860),
         title="The stop, seen from the post side")


@picture
def step_05() -> None:
    items = shorter(up_to(STEP["guard"]), 0, 420, *POSTS)
    items = pulled([i for i in items if i.group not in ("carriage", "stop")], {"guard sheet": (0, 0, 210)})
    shot("step-05", items, [
        ("guard post 345 mm in the bracket of step 1, M8 × 16", ("guard post heel", (0, 0, -60))),
        ("the sheet slides down in the inner slots", ("guard sheet", (-60, 0, 60))),
        (f"slot nut in the inner slot, its upper end {m.SHEET_UP:.0f} mm over the board: the sheet stands on it",
         (m.guard_x()[1] - 20, m.GUARD_Y, m.SHEET_UP)),
        ("M8 × 16 with three washers presses it tight", ("guard post toe/rest", (0, 0, 0))),
    ], new=lambda i: i.step == STEP["guard"], size=(1080, 1040))


@picture
def step_06() -> None:
    items = [i for i in without(up_to(STEP["plate"]), "guard sheet") if i.group not in ("carriage", "stop", "posts")]
    up = (0, 0, 90)
    items = pulled(items, {"foot plate": up, "strip": up, "strip/nut": (0, 0, 0), "seat washer": up})
    shot("step-06", items, [
        ("foot plate with its strip, glued the day before", (-120, 100, TOP + 90)),
        ("M8 × 30 with a large washer: through the strip into the guard post. The same at the other end",
         ("strip/screw1", (0, -4, 0))),
        ("load cell on the stud of step 1", ("load cell", (0, -6, 12))),
        ("rod end: the plate only lies on it", ("rod end", (0, 0, 8))),
        ("large washer under the plate, held with tape", "seat washer"),
    ], new=lambda i: i.step == STEP["plate"], eye=(0.8, -1.3, 0.2), size=(1080, 860),
         title="Load cell and foot plate, seen from the post side. The posts are left out here")


@picture
def step_06b() -> None:
    """The load cell and what is above and below it, pulled apart."""
    a = m.setup("A")
    near = cq.Workplane("XY").box(76, 76, 400).translate((0, m.CELL_AT[1], 100))
    names = ("stud", "load cell", "rod end", "seat washer")
    items = [i for i in a.items if i.name.startswith(names)] + [cut(a[n], near) for n in ("board", "foot plate")]
    items = pulled(items, {
        "load cell": (0, 0, 52), "load cell/1": (0, 0, 26), "load cell/2": (0, 0, 36), "load cell/lock nut": (0, 0, 74),
        "rod end": (0, 0, 96), "seat washer": (0, 0, 118), "foot plate": (0, 0, 158)})
    shot("step-06b", items, [
        ("foot plate", (30, m.CELL_AT[1] + 30, TOP + 158)),
        (f"large washer, held under the plate with tape. The rod end presses on it {m.SEAT:.0f} mm beside its hole",
         "seat washer"),
        ("rod end, screwed in as far as it goes, then one turn back", ("rod end", (0, 0, 6))),
        ("thin nut M8 locks the rod end", "load cell/lock nut"),
        ("load cell, its cable toward the post side", ("load cell", (10, 0, 0))),
        ("two washers M8", "load cell/2"),
        ("stud with large washer and thin nut, from step 1", "stud/nut"),
        ("board", (38, m.CELL_AT[1], -8)),
    ], new=lambda i: i.step == STEP["plate"], eye=(0.9, 1.0, 0.35), size=(620, 1080))


@picture
def step_07() -> None:
    """The floor plan, seen from the guard side: the toe side is on the left."""
    x0, x1, y0, y1 = reach.outline()
    zone = calc.ZONE
    plan = Plan((-1700, 1900), (-1250, 1900), 1500, turned=True)
    r = zone * plan.scale                                       # the zone: the reach and 1 m more on every side
    corners = [plan.at(x, y) for x in (x0, x1) for y in (y0, y1)]
    left, top = min(c[0] for c in corners) - r, min(c[1] for c in corners) - r
    right, bottom = max(c[0] for c in corners) + r, max(c[1] for c in corners) + r
    plan.draw.rounded_rectangle([left, top, right, bottom], radius=r, fill="#fdf0d5", outline="#e0a100", width=12)
    table_x, table_y = (-301.0, 1299.0), (-439.0, 261.0)
    plan.box(table_x[0], table_y[0], table_x[1], table_y[1], fill="#efece6")
    plan.box(-300, -340, 300, 260, fill="#dcc297")
    plan.box(x0, y0, x1, y1, fill="#f3b8ad", line="#b03a2a", dashed=True)
    for x in (-m.POST_X, m.POST_X):
        plan.box(x - 20, m.POST_Y - 20, x + 20, m.POST_Y + 20, fill="#9aa7b4")
    for x in m.guard_x():
        plan.box(x - 20, m.GUARD_Y - 20, x + 20, m.GUARD_Y + 20, fill="#9aa7b4")
    plan.box(m.guard_x()[0] + 14, m.GUARD_Y - 4, m.guard_x()[1] - 14, m.GUARD_Y + 4, fill="#6aa7e0", line="#2f7fd1")
    bx, by = m.BOX_X, m.BOX_Y
    for x in m.BOX_FEET:
        low, high = m.box_foot_y()
        plan.box(bx + x - 30, low, bx + x + 30, high, fill="#dcc297")
    plan.box(bx - 250, by - 200, bx + 250, by, fill="#c9ced4")
    plan.box(bx - 250, by, bx + 250, by + 400, line="#6b7178", dashed=True)
    plan.box(1000, -390, 1270, -190, fill="#aab2bb")
    plan.box(1000, -150, 1130, -80, fill="#aab2bb")
    for x, y, turn in ((calc.CLAMPS[0][0], 250, 0), (-290, calc.CLAMPS[1][1], 1), (bx + m.BOX_FEET[1], 250, 0)):
        wide, deep = ((14, 45), (45, 14))[turn]
        plan.box(x - wide, y - deep, x + wide, y + deep, fill="#3c4450")
    desk = (-250.0, 1150.0)
    plan.box(desk[0], 1215, desk[1], 1800, fill="#efece6")
    plan.box(-60, 1450, 330, 1710, fill="#c9ced4")
    plan.box(700, 1330, 1060, 1400, fill="#c9ced4")
    for x, y, _ in (calc.PERSON, calc.OTHER):
        plan.box(x - 95, y - 65, x + 95, y + 65, fill="#f2c500")
        plan.round(x, y, 40, "#cc2b1d")
    plan.round(bx + 222, by - 100, 24, "#2f9e58")
    say = plan.text
    say(70, 30, "reach of\nthe leg", 19, color="#7c2318", bold=True)
    say(bx - 40, by - 100, "electronics box", 19)
    say(bx, by + 215, "its open door", 17, color="#4f565e")
    say(1135, -290, "48 V\nsupply", 17)
    say(1065, -115, "24 V", 15)
    say(bx + 172, by - 45, "START", 14, bold=True)
    say(1550, -215, "stand here\nto press START", 17, color="#8a5a00")
    say(135, 1580, "computer", 19)
    say(880, 1365, "power strip", 16)
    say(calc.PERSON[0], 1400, "red button S0", 18, bold=True)
    say(calc.OTHER[0] - 75, 225, "red button\nS1", 18, bold=True)
    say(70, 700, "Nobody is in the yellow zone while the power is on", 24, bold=True, color="#8a5a00")
    say(70, 790, "Edge of the zone: tape on the floor, 1 m from the reach of the leg", 19, color="#8a5a00")
    say(1550, 60, "toe side", 21, bold=True)
    say(-1500, -100, "heel side", 21, bold=True)
    say(70, 960, "guard side", 21, bold=True)
    say(70, -900, "post side", 21, bold=True)
    say(70, -1000, "keep this side free: from here you reach the screws of carriage and stop", 17, color="#8a5a00")
    say(20, -395, "table, clamped at two corners", 16, color="#4f565e")
    plan.save("step-07", "Where everything stands, from above")


@picture
def step_07b() -> None:
    """The earth screw on the post, pulled apart."""
    a = m.setup("A")
    near = cq.Workplane("XY").box(400, 400, 60).translate((0, -150, m.EARTH_Z))
    items = [cut(a["post toe"], near)] + [i for i in a.items if i.name.startswith("earth screw post")]
    items = pulled(items, {"earth screw post/tooth in": (22, 0, 0), "earth screw post/lug0": (36, 0, 0),
                           "earth screw post/lug1": (50, 0, 0), "earth screw post/tooth out": (64, 0, 0),
                           "earth screw post": (92, 0, 0), "earth screw post/nut": (0, 0, 0)})
    shot("step-07b", items, [
        ("post on the toe side, 300 mm above the board", (m.POST_X, m.POST_Y + 20, m.EARTH_Z + 20)),
        ("slot nut M6", ("earth screw post/nut", (3, 0, 0))),
        ("toothed washer M6, on a spot filed down to bright metal", "earth screw post/tooth in"),
        ("ring lug of wire 105 from the box", "earth screw post/lug0"),
        ("ring lug of the short wire to the carriage", "earth screw post/lug1"),
        ("toothed washer M6", "earth screw post/tooth out"),
        ("M6 × 12", "earth screw post"),
    ], new=lambda i: i.name != "post toe", eye=(1.0, 0.75, 0.5), size=(980, 640),
         title=f"The earth screw. A second one: on the carriage, {m.EARTH_BAR - m.BAR_Z[0]:.0f} mm above its lower end")


@picture
def step_08() -> None:
    items = shorter(up_to(STEP["bar"], "D"), 0, 200, *POSTS)
    items = [i for i in without(items, "earth screw") if i.group not in ("carriage", "stop")]
    items = pulled(items, {"bar": (0, 0, 60), "bar/nut": (0, 0, 0)})
    shot("step-08", items, [
        ("the rounded edge points to the heel side", (m.BLOCK_X[0], 0, m.bar_top() + 60)),
        ("base with the bar, on both rails", (-70, 20, m.RAIL_TOP + S.board + 60)),
        ("four M8 × 30 with large washers", "bar/screw1"),
        ("slot nuts M8 in the upper slots of the rails", ("bar/nut1", (0, 0, 0))),
        ("the sheet stands on the board now", (60, m.GUARD_Y, 130)),
        ("posts, cut off here for the picture", (-m.POST_X, m.POST_Y, 200)),
    ], new=lambda i: i.group == "bar", eye=(-1.2, 0.42, 0.62), size=(1080, 900))


def gauge(name: str, tip: Point, down: float) -> list[Item]:
    """The dial of a gauge and its stem, drawn roughly. Its tip touches something on the toe side. down: degrees by
    which the stem points down."""
    dial = cq.Workplane("XZ").circle(28).extrude(20).translate((-72, 10, 0))
    stem = cq.Workplane("YZ").circle(4).extrude(30).translate((-46, 0, 0)).union(
        cq.Workplane("YZ").circle(2).extrude(18).translate((-18, 0, 0)))
    dial, stem = (shape.rotate((0, 0, 0), (0, 1, 0), down).translate(tip) for shape in (dial, stem))
    return [extra(name, "#f0f2f4", dial, STEP["bar"]), extra(f"{name} stem", "#8a939c", stem, STEP["bar"])]


def holder(dial: Point, base: Point) -> list[Item]:
    """The magnetic foot, its post, and the arm to the middle of the dial."""
    foot = cq.Workplane("XY").box(60, 50, 55, centered=(True, True, False)).translate(base)
    post = cq.Workplane("XY").circle(6).extrude(dial[2] + 25 - base[2]).translate(base)
    x, y, z = dial[0], dial[1] + 16, dial[2] + 14
    arm = Tube([(base[0], base[1], z), ((base[0] + x) / 2, (base[1] + y) / 2, z), (x, y, z)], 10.0)
    COLORS["gauge arm"] = "#8a939c"
    return [extra("gauge foot", "#b23a2c", foot, STEP["bar"]), extra("gauge post", "#8a939c", post, STEP["bar"]),
            Item("gauge arm", Bought("gauge arm", "", cq.Workplane("XY")), cq.Location(), "extra", STEP["bar"], arm)]


@picture
def step_08b() -> None:
    """Measuring the play: the leg behind the bar, a gauge on the rig's steel disc."""
    hip, pose = at_the_bar(hit.BACK)
    disc = Item("disc", rig.disc(S), cq.Location(cq.Vector(-265, 0, 0)), "extra", STEP["bar"])
    places = [reach.stored()["gauge"][joint] for joint in ("hip pitch", "knee")]
    one, two = ((x, y, z + hip) for x, y, z in (place["tip"] for place in places))
    knee = on_leg(hip, pose, "thigh", (leg.KNEE[0], leg.THIGH_OUT[0], leg.KNEE[1]))
    toe = on_leg(hip, pose, "foot", (leg.SOLE_STRAIGHT / 2 + leg.SOLE_R, 0.0, leg.ANKLE[1] - leg.SOLE_DROP))
    items = shorter(m.setup("D").items, 0, hip + 60, *POSTS, "bar heel", "bar toe")
    items = [i for i in items if "hanger upper" not in i.name and not i.name.startswith("earth screw carriage")]
    shot("step-08b", [*items, *the_leg(hip, pose), disc, *gauge("gauge 1", one, places[0]["down"]),
                      *holder((one[0] - 72, *one[1:]), (-180, 72, 6)), *gauge("gauge 2", two, places[1]["down"])], [
        (f"place 1, for the hip pitch: the rear edge of the outer thigh plate, {reach.OVER_KNEE:.0f} mm above the pin "
         "of the knee", one, "left"),
        ("place 1: push here with one finger. Place 2: push the front of the foot up, then down", knee, "left"),
        (f"place 2, for the knee: the straight edge of the lower leg, {reach.FROM_ANKLE:.0f} mm from the pin of the "
         "ankle. The same gauge, now square to that edge", two, "right"),
        ("the front of the foot", toe, "left"),
        ("dial gauge on its magnetic foot", "gauge foot"),
        ("steel disc of the rig, for the magnet", (-330, 60, 6)),
    ], eye=(-1.3, 0.55, 0.45), size=(1080, 1000), title="Measuring the play of hip pitch and knee")


@picture
def step_09() -> None:
    hip = m.hip_free()
    items = shorter(up_to(STEP["weight"], "A", weight=True), hip - 130, hip + 330, *POSTS)
    items = [i for i in items if i.name in POSTS or i.group in ("carriage", "stop")]
    items = pulled(items, {"spacer 0": (0, -24, 0), "spacer 1": (0, -48, 0), "spacer 2": (0, -72, 0),
                           "disc": (0, -120, 0), "weight/bolt": (0, -200, 0)})
    shot("step-09", items, [
        ("slot nut M8 in the carriage's bar on the toe side", ("weight/nut", (0, 0, 0))),
        ("three spacers TR-S-108 between the posts", "spacer 1"),
        ("steel disc of the rig, by its hole in the middle", ("disc", (-60, 0, 90))),
        ("hexagon bolt M8 × 70", "weight/bolt"),
    ], new=lambda i: i.step == STEP["weight"], eye=(-0.9, -1.0, 0.45), size=(1080, 900), clear={"disc": 0.35})


@picture
def paw() -> None:
    """A slow gesture: the leg gives its paw."""
    hip, pose = m.hip_free(), (0.0, -34.0, -22.0, 0.0)
    items = m.setup("A").items + the_leg(hip, pose)
    toe = on_leg(hip, pose, "foot", (leg.ANKLE[0] + 30, 0, leg.ANKLE[1] - 20))
    shot("paw", items, [
        ("the toe side has no post, no plate and no sheet in the way", (toe[0] + 40, 0, toe[2]), "left"),
        ("clear sheet toward the people", (m.GUARD_X - 150, m.GUARD_Y, 480)),
    ], size=(900, 1180), title="Setup A: room for slow gestures")


def main(chosen: list[str]) -> None:
    for name, draw in PICTURES.items():
        if not chosen or any(name.startswith(c) for c in chosen):
            draw()


if __name__ == "__main__":
    main(sys.argv[1:])
