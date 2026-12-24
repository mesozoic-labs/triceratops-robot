"""Pictures of the leg, drawn from the model.

    xvfb-run -a python -m cad.leg.pictures              all of them, about one minute each
    xvfb-run -a python -m cad.leg.pictures inside       only those whose name starts like this
"""

from __future__ import annotations

import sys
from collections.abc import Callable, Iterable
from functools import lru_cache
from pathlib import Path

from PIL import Image, ImageChops

from cad.common.assembly import Assembly, Item
from cad.common.callouts import annotate
from cad.common.drives import Drive
from cad.common.fasteners import Screw
from cad.common.part import Part
from cad.common.render import render
from robot.definition import ROOT

from . import layout as L
from .assembly import harness, leg

OUT = ROOT / "docs/guide/images/leg"
OUTSIDE, INSIDE, FLAT_ON = (0.75, 1.35, 0.35), (-0.95, -1.3, 0.55), (0.12, 1.5, 0.1)       # where the camera stands
COVER, URETHANE, SPRING = "#d9a400", "#c8352b", "#c8352b"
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
    """The color a thing has in every picture."""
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
    if "stop plug" in item.name or "stop rod" in item.name:
        return URETHANE
    return SPRING if "spring" in item.name else "bought"


def without(items: Iterable[Item], *beginnings: str) -> list[Item]:
    return [i for i in items if not i.name.startswith(beginnings)]


def shot(name: str, items: list[Item], notes: list[tuple], *, new: Callable[[Item], bool] | None = None,
         clear: dict[str, float] | None = None, eye: Point = OUTSIDE, up: Point = (0, 0, 1), zoom: float = 1.1,
         size: tuple[int, int] = (1080, 1100), margin: int = 250, title: str = "") -> None:
    """One picture with labels.

    notes: (text, target) or (text, target, "left" or "right"). A target is a point of the leg frame, the name of an
    item (its middle), or (name, move from there). new: the items that a step adds. They turn blue and the rest pale.
    clear: how solid the items are whose names start with a key, from 0 to 1."""
    shapes, opacity = [], {}
    for n, item in enumerate(items):
        shapes.append((item.shape, natural(item) if new is None else "new" if new(item) else "old"))
        for start, value in (clear or {}).items():
            if item.name.startswith(start):
                opacity[n] = value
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
    return tuple(L.shank(y).wrapped.Transformation().TranslationPart().Coord(k) + u * a + n * b
                 for k, a, b in zip((1, 2, 3), _axis(1), _axis(2)))


def _axis(k: int) -> Point:
    m = L.shank(0.0).wrapped.Transformation()
    return tuple(m.Value(r, k) for r in (1, 2, 3))


# --- the pictures -----------------------------------------------------------------------------------------------------

@picture
def overview() -> None:
    """The finished leg from the front and outside."""
    shot("overview", whole().items, [
        ("Spine: four M6 screws hold the leg to the stand", ("spine", (0, 0, 32)), "left"),
        ("Cable bracket with the lever connectors", ("joint JP", (0, 12, 0)), "left"),
        ("Yoke: carries the pitch drive", (47, -22, 25), "left"),
        ("Pitch drive: behind this plate. Swings the leg to and fro", in_thigh(24, 12, L.THIGH_OUT[0]), "left"),
        ("Front guard over crank and rod, with the credit line", in_thigh(128, 49, 6), "left"),
        ("Upper link: two plates", in_thigh(140, 24, L.THIGH_OUT[0]), "left"),
        ("Knee: axle with a bearing in each plate", in_thigh(L.THIGH_L, 14, L.THIGH_OUT[0] + 1), "left"),
        ("Ankle springs", ("ankle spring 2", (0, 6, -8)), "left"),
        ("Cable guide", ("cable guide", (-4, 0, 6)), "right"),
        ("Roll drive: swings the leg sideways", (-95, L.ROLL_Y + 27, 8), "right"),
        ("Outer arm: a bearing opposite the pitch drive", (-13, L.ARM[0], 13), "right"),
        ("Knee drive", in_thigh(L.AXIS_U, 0, L.KNEE_FACE + 58), "right"),
        ("Rubber bumper", in_thigh(L.AXIS_U + 22, -20, L.KNEE_FACE + 60), "right"),
        ("Yellow covers close the connectors that stay empty", ("knee cover", (0, 3, 0)), "left"),
        ("Lower link", in_shank(75, 0, L.LINK_OUT[0]), "right"),
        ("Sole, printed from rubber", ("sole", (-15, 22, 0)), "right"),
    ], zoom=1.08)


@picture
def inside() -> None:
    """The upper link without its outer plate, drive and guards: crank, rod and stops."""
    items = [i for i in whole().items if i.group in ("thigh", "crank", "rod", "shank", "foot", "springs")]
    items = without(items, "outer plate", "knee drive", "knee bumper", "knee cover", "knee plug", "front guard",
                    "rear strip", "outer knee bearing", "thermistor", "outer trunnion", "knee disc", "knee washer",
                    "knee axle/clamp", "crank hub half/hub", "crank hub dowel", "pitch disc", "pitch hub",
                    "inner plate/hub", "outer link plate/core", "knee shim out")
    shot("inside", items, [
        ("Hip: the pitch drive turns this plate", in_thigh(0, 0, L.THIGH_IN[0]), "right"),
        ("Stop: foot forward", "front stop plug", "left"),
        ("Stop: foot back", "back stop plug", "right"),
        ("Crank, 28 mm long, in two halves: the outer one sits on the knee drive, the inner one in a bearing",
         in_thigh(L.AXIS_U, 12, L.CRANK_HUB[0]), "left"),
        ("Knee drive's axis", in_thigh(L.AXIS_U, 0, L.CRANK_HUB[0]), "right"),
        ("Rod, 98 mm between its pins", in_thigh(L.AXIS_U + 49, L.CRANK_R, 3), "left"),
        ("Arm of the lower link, 28 mm like the crank", in_thigh(L.THIGH_L, 17, L.LINK_OUT[0]), "left"),
        ("Knee", in_thigh(L.THIGH_L, 0, L.LINK_OUT[0]), "right"),
        ("Stop: knee bent", "bent stop plug", "right"),
        ("Stop: knee straight", "straight stop plug", "left"),
        ("Lower link: two thin plates on a core", in_shank(75, 0, L.LINK_OUT[0]), "right"),
        ("Ankle: turns by 22° each way", in_shank(L.SHANK_L, 0, L.LINK_OUT[0]), "right"),
        ("Two springs bring the foot back", "ankle spring 2", "left"),
        ("Load cell, or a dummy disc", ("load cell dummy", (0, 0, 0)), "right"),
    ], clear={"crank hub half": 0.45, "outer link plate": 0.45}, eye=FLAT_ON, zoom=1.3, size=(900, 1200))


@picture
def hip() -> None:
    """The hip module and the yoke from inside and behind."""
    hidden = ("knee", "front guard", "rear strip", "crank")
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
        ("Cable bracket", (63, -119.5, -10), "right"),
    ], eye=INSIDE, zoom=1.35, size=(1080, 900))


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
