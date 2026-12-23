"""Pictures for the build guide and the bench's README, drawn from the model.

    xvfb-run -a python -m cad.bench.pictures            all of them, about two minutes
    xvfb-run -a python -m cad.bench.pictures step-07    only those whose name starts like this
"""

from __future__ import annotations

import sys
from collections.abc import Callable

import cadquery as cq

from cad.common import frame as fr
from cad.common.assembly import Assembly, Item
from cad.common.callouts import annotate
from cad.common.drives import Drive
from cad.common.fasteners import Bought, Screw
from cad.common.part import Part
from cad.common.render import render
from robot.definition import ROOT

from . import model as m

OUT = ROOT / "docs/guide/images/bench"
FRONT_RIGHT, SIDE = (0.85, -1.35, 0.75), (-1.6, -0.62, 0.5)
PICTURES: dict[str, Callable[[], None]] = {}
Move = tuple[float, float, float]


def picture(function: Callable[[], None]) -> Callable[[], None]:
    PICTURES[function.__name__.replace("_", "-")] = function
    return function


def natural(item: Item) -> str:
    if isinstance(item.thing, Drive):
        return "drive"
    if isinstance(item.thing, Screw):
        return "screw"
    return item.thing.process if isinstance(item.thing, Part) else "bought"


def shot(name: str, items: list[Item], notes: list[tuple], *, new: Callable[[Item], bool] | None = None,
         eye=FRONT_RIGHT, zoom: float = 1.12,
         size: tuple[int, int] = (1080, 900), glass: float = 0.16, title: str = "") -> None:
    """One labelled picture.

    notes: (text, target) or (text, target, side). A target is a point, the name of an item (its middle), or
    (name, move from there).
    new: which items this step adds; they turn blue and the rest pale.
    """
    shapes, opacity = [], {}
    for n, item in enumerate(items):
        shapes.append((item.shape, natural(item) if new is None else "new" if new(item) else "old"))
        if isinstance(item.thing, Part) and item.thing.material == "polycarbonate" and item.group == "hood":
            opacity[n] = glass if new is None or not new(item) else 0.3
    where = {i.name: i.shape for i in items}

    def point(target) -> Move:
        if isinstance(target, str):
            target = (target, (0.0, 0.0, 0.0))
        if isinstance(target[0], str):
            middle = where[target[0]].BoundingBox().center
            return tuple(a + b for a, b in zip(middle.toTuple(), target[1]))
        return target

    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{name}.png"
    pixel = render(shapes, path, eye=eye, size=size, zoom=zoom, opacity=opacity, tolerance=0.25)
    annotate(path, pixel, [(text, point(target), *side) for text, target, *side in notes], title=title)
    print(f"{name}: {path.stat().st_size // 1000} kB")


def without(items: list[Item], *prefixes: str) -> list[Item]:
    return [i for i in items if not i.name.startswith(prefixes)]


def pulled(items: list[Item], moves: dict[str, Move]) -> list[Item]:
    """An exploded view: items whose name starts with a key are moved by that much. The longest key that fits counts."""
    out = []
    for i in items:
        keys = sorted((k for k in moves if i.name.startswith(k)), key=len)
        out.append(Item(i.name, i.thing, cq.Location(cq.Vector(*moves[keys[-1]])) * i.loc, i.group, i.step) if keys
                   else i)
    return out


def up_to(step: int, letter: str = "A", drive: str = "X4", hood: bool = False) -> list[Item]:
    """The bench as it stands after this step of the guide."""
    return [i for i in m.setup(letter, drive, hood=hood).items if i.step <= step
            or (i.step in (m.STEP["disc"], m.STEP["arm"]) and letter in "BC")]


# --- setups -----------------------------------------------------------------------------------------------------------

SIDE_X, FRONT_Y = m.HOOD_X + 20, m.SIDE_Y[0]
AXIS = m.AXIS_H


def on_every_setup() -> list[tuple]:
    return [("clear hood", (-120, m.HOOD_Y[0], 285)), ("stop button, outside the hood", "stop button"),
            ("guard switch: opens when the hood comes off", "guard switch"),
            ("clamp to the table", (SIDE_X, FRONT_Y + 40, 0)), ("clamp to the table", (-SIDE_X, FRONT_Y + 40, 0))]


@picture
def setup_a() -> None:
    items = without(m.setup("A", "X4").items, "front post", "front insulator")
    shot("setup-a", items, on_every_setup() + [
        ("drive under test, behind its plate", (45, 9, AXIS + 45)),
        ("output flange, free to turn", (22, -15, AXIS + 20)),
        ("plate on four insulators", (-50, 9, 185)),
    ], title="Setup A: free output")


@picture
def setup_b() -> None:
    items = without(m.setup("B", "X4").items, "front post", "front insulator")
    shot("setup-b", items, on_every_setup() + [
        ("steel disc, the known inertia", (95, -25, 190)),
    ], title="Setup B: known inertia")


@picture
def setup_c() -> None:
    items = without(m.setup("C", "X4").items, "front post", "front insulator")
    shot("setup-c", items, on_every_setup() + [
        ("lever arm", (55, -27, AXIS + 12)),
        ("load cell between two rod ends", ("load cell", (15, -6, 0))),
        ("hole for the X6", (180, -27, AXIS)),
        ("plate on four insulators", (-55, 9, 185)),
    ], title="Setup C: locked arm")


@picture
def setup_d() -> None:
    items = m.setup("D", "X4", "X4").items
    shot("setup-d", items, on_every_setup() + [
        ("drive under test, behind this plate", (62, 9, 178)),
        ("load drive", ("front drive", (0, -22, 0))),
        ("coupling with shear screws", ("coupling disc", (43, 0, 0))),
    ], title="Setup D: face to face", eye=(1.15, -0.95, 0.85))


# --- steps of the guide -----------------------------------------------------------------------------------------------

@picture
def step_01() -> None:
    items = up_to(1)
    shot("step-01", items, [
        ("back rail 80 × 40 × 480", (-60, 40, 0)),
        ("front rail 80 × 40 × 480", (-120, -98, 0), "right"),
        ("side member 40 × 40 × 600", (SIDE_X, -330, 0)),
        ("side member 40 × 40 × 600", (-SIDE_X, -330, 0)),
        ("bracket, two M8 × 16, two slot nuts M8", "front rail bracket left"),
        ("70 mm from the rail to the end", (SIDE_X, 115, 0)),
        ("58 mm between the rails", (60, -29, 0)),
    ], eye=(0.75, -1.2, 1.15))


@picture
def step_02() -> None:
    shot("step-02", up_to(2), [
        ("post 40 × 40 × 200", (-m.POST_X, 40, 150)),
        ("130 mm between the middles", (0, 60, 0)),
        ("bracket on both sides", ("back post right bracket out", (0, -10, 5))),
        ("posts stand on the rear half of the rail", (m.POST_X, 60, 200)),
    ], new=lambda i: i.step == 2, eye=(0.75, -1.25, 0.95))


@picture
def step_03() -> None:
    top, low = AXIS + m.RIM, AXIS - m.RIM
    shot("step-03", up_to(3), [
        ("insulator M6, 25 mm high", (-m.RIM, 15, top)),
        ("upper row: 15 mm below the top of the post", (m.RIM, 15, top)),
        ("lower row: 55 mm above the rail", (m.RIM, 15, low)),
    ], new=lambda i: i.step == 3, eye=(0.75, -1.25, 0.8))


@picture
def step_03b() -> None:
    """One insulator pulled apart, seen from the side."""
    items = {i.name: i for i in up_to(6)}
    post, plate = items["back post left"], items["back plate"]
    cut = Item("post", fr.profile(40, 40, 200), cq.Location(), "frame")
    cut._shape = post.shape.intersect(cq.Workplane("XY").box(60, 60, 60).translate((-m.POST_X, 60, 180)).val())
    piece = Item("plate", plate.thing, cq.Location(), "")
    corner = cq.Workplane("XY").box(70, 60, 60).translate((-m.POST_X + 5, 0, 185)).val()
    piece._shape = plate.shape.intersect(corner).moved(cq.Location(cq.Vector(0, -45, 0)))
    small = [i for name, i in items.items() if name.startswith(("back insulator 1", "back plate/corner/1"))]
    shown = [cut, piece] + pulled(small, {"back insulator 1": (0, -22, 0), "back insulator 1/nut": (0, 0, 0),
                                          "back insulator 1/stud": (0, -9, 0),
                                          "back plate/corner/1/washer0": (0, -58, 0),
                                          "back plate/corner/1/washer1": (0, -64, 0),
                                          "back plate/corner/1/screw": (0, -78, 0)})
    shot("step-03b", shown, [
        ("post", (-m.POST_X, 45, 198)),
        ("slot nut M6 in the slot", ("back insulator 1/nut", (0, -3, 0))),
        ("set screw M6 × 16: 7 mm must stick out", "back insulator 1/stud"),
        ("insulator", ("back insulator 1", (0, 0, 11))),
        ("drive plate, comes in step 6", ("plate", (25, 0, -15))),
        ("two washers M6", "back plate/corner/1/washer1"),
        ("screw M6 × 16", "back plate/corner/1/screw"),
    ], eye=(1.6, -0.7, 0.55), size=(1080, 700))


@picture
def step_04() -> None:
    items = [i for i in m.setup("A", hood=False).items if i.step == 4]
    items = pulled(items, {"back drive": (0, 62, 0), "back plate/pin": (0, 30, 0), "back plate/housing": (0, -34, 0),
                           "back plate/housing/0/washer": (0, -26, 0)}
                   | {f"back plate/housing/{n}/washer": (0, -26, 0) for n in range(6)})
    shot("step-04", items, [
        ("X4, one plug up, one down", ("back drive", (-25, 10, 0))),
        ("two dowel pins 3 × 10", "back plate/pin0"),
        ("drive plate TR-B-101", (-79, 12, 190)),
        ("six washers M3", "back plate/housing/1/washer0"),
        ("six M3 × 10", "back plate/housing/1/screw"),
        ("counterbores on this side", (-22, 9, 98)),
        ("the flat face carries the drive", (-79, 15, 60)),
    ], new=lambda i: i.name not in ("back drive", "back plate"), eye=SIDE, size=(1080, 760))


@picture
def step_05() -> None:
    items = [i for i in m.setup("A", hood=False).items if i.step in (4, 5)]
    items = pulled(items, {"back flange": (0, -55, 0), "back flange/pin": (0, -25, 0),
                           "back flange/output": (0, -105, 0)})
    shot("step-05", items, [
        ("output flange TR-B-111", ("back flange", (0, 6, 40))),
        ("three dowel pins 3 × 10", "back flange/pin1"),
        ("six M3 × 10, go deep into the flange", "back flange/output/1/screw"),
        ("X4 on its plate", (-79, 12, 190)),
    ], new=lambda i: i.step == 5, eye=SIDE, size=(1080, 760))


@picture
def step_06() -> None:
    shot("step-06", up_to(6), [
        ("four M6 × 16, two washers each", "back plate/corner/2/screw"),
        ("top of the plate level with the posts", (30, 12, 200)),
        ("the flange turns by hand", (-25, -15, 105)),
    ], new=lambda i: i.step in (4, 5, 6), eye=(0.75, -1.3, 0.75))


@picture
def step_06b() -> None:
    """Where the temperature sensors sit, seen from behind."""
    items = [i for i in up_to(6) if i.name.startswith(("back post", "back insulator", "back plate", "back drive"))
             or i.name == "back rail"]
    y, r = m.HOUSING_Y + 10, m.DRIVES["X4"].body_d / 2
    band = cq.Workplane("XZ", origin=(0, y + 2.5, AXIS)).circle(r + 1.2).circle(r).extrude(5)
    bead = cq.Workplane("XY").box(8, 10, 4).translate((0, y, r + 2)).rotate((0, 0, 0), (0, 1, 0), -40)
    bead = bead.translate((0, 0, AXIS))
    x, z = m.SENSOR
    tail = cq.Workplane("XY").box(5, 1.0, 14, centered=(True, False, False)).translate((x, m.HOUSING_Y, AXIS + z - 17))
    lug = cq.Workplane("XZ", origin=(x, m.HOUSING_Y + 1.0, AXIS + z)).circle(4).extrude(1.0).union(tail)
    for name, shape in (("tie", band), ("sensor", bead), ("lug", lug)):
        items.append(Item(name, Bought(name, name, shape), cq.Location(), "sensors", 6))
    screw_at = m.pointing((x, m.HOUSING_Y + 1.0, AXIS + z), (0, -1, 0))
    items.append(Item("lug screw", Screw("M3", 6), screw_at, "sensors", 6))
    shot("step-06b", items, [
        ("sensor on the round side of the case, 10 mm behind the plate", "sensor"),
        ("tape, then a cable tie", ("tie", (-19, 0, 21)), "left"),
        ("sensor on the plate, M3 × 6 from behind", ("lug", (0, 0, -4))),
        ("upper plug: power and CAN", (0, m.HOUSING_Y + 50, AXIS + r), "right"),
        ("lower plug: stays empty", (6, m.HOUSING_Y + 50, AXIS - r + 2), "left"),
    ], new=lambda i: i.group == "sensors", eye=(-0.12, 1.25, 0.72), zoom=1.2)


@picture
def step_07() -> None:
    items = [i for i in m.setup("A", "X4").items if i.step == m.STEP["hood"]]
    y0, y1 = m.HOOD_Y
    moves = {"hood front": (0, -120, 0), "hood back": (0, 120, 0), "hood top": (0, 0, 110)}
    for side, x in (("right", 120), ("left", -120)):
        moves |= {f"hood {side}": (x, 0, 0), f"foot {side}": (x, 0, 0), f"handle {side}": (x, 0, 0),
                  f"stud {side}": (x, 0, -30), f"knurled nut {side}": (x, 0, 22)}
    items = pulled(items, moves)
    shot("step-07", items, [
        ("front wall", (-120, y0 - 120, 200)),
        ("top", (-170, m.HOOD_MID - 80, m.HOOD_Z + 112), "left"),
        ("back wall: a wide notch up and one down", (150, y1 + 120, 290)),
        ("side wall: foot low, handle high", (m.HOOD_X + 120, 80, 120)),
        ("corner block with M4 locknuts", ("corner left front high", (0, 0, 14))),
        ("hood foot", ("foot right", (6, 0, -12))),
        ("knurled nut", ("knurled nut right", (0, 0, 5))),
        ("handle", "handle right"),
        ("slot nut and set screw M6 × 30, stay on the frame", "stud right"),
    ], glass=0.3, zoom=1.15)


@picture
def step_08() -> None:
    items = without(up_to(8, hood=True), "front post", "front insulator")
    shot("step-08", items, [
        ("guard switch plate on the left side member", ("switch plate", (0, 24, -55))),
        ("guard switch", ("guard switch", (0, -15, 20))),
        ("its key", ("guard key", (-1, 16, 0))),
        ("key arm on the hood", ("key arm", (0, -20, 22))),
        ("stop button plate and box", ("stop button box", (0, -30, 0))),
        ("earth screw", "earth screw"),
    ], new=lambda i: i.step == 8, eye=(-1.15, -0.75, 0.65))


@picture
def step_08b() -> None:
    """The guard switch, its key and the stud, close up."""
    near = ("switch plate", "guard", "key", "earth", "foot left", "stud left", "knurled nut left", "side member left",
            "hood left")
    items = [i for i in up_to(8, hood=True) if i.name.startswith(near)]
    shot("step-08b", items, [
        ("key arm, two M4 × 16 from inside", ("key arm", (10, -26, 5))),
        ("key: M4 × 16, two washers behind it", "key/0/screw"),
        ("key comes down into the slit", ("guard switch", (0, -9, 60))),
        ("switch: two M4 × 45 in the slots", ("switch plate", (0, 24, 40))),
        ("cable gland hangs outside the frame", ("guard switch", (-6, 0, -58)), "left"),
        ("toothed washer on both sides of the lug", "earth screw/tooth out"),
        ("knurled nut on the stud", ("knurled nut left", (0, 0, 5))),
    ], new=lambda i: i.step == 8, eye=(-1.3, -0.75, 0.55), zoom=1.5, size=(1000, 900))


@picture
def step_09() -> None:
    items = without(up_to(9, "B"), "front post", "front insulator", "arm")
    shot("step-09", items, [
        ("inertia disc on the spigot", (90, -25, 190)),
        ("six M6 × 25 with washers", "disc/face/0/screw"),
        ("runs 10 mm above the table: keep that clear", (40, -20, -24)),
    ], new=lambda i: i.step == 9, eye=(0.95, -1.2, 0.5))


@picture
def step_10() -> None:
    items = without(up_to(6, "C"), "front post", "front insulator", "disc")
    shot("step-10", items, [
        ("lever arm on the flange, six M6 × 25", "arm/face/1/screw"),
        ("110 mm hole for the X4", "arm screw/nut"),
        ("180 mm hole for the X6", (180, -27, AXIS)),
        ("load cell, 50 kg", ("load cell", (25, 0, 0))),
        ("lower rod end in the rail's front slot", "anchor/screw"),
    ], new=lambda i: i.step == 10, eye=(0.9, -1.25, 0.6))


@picture
def step_10b() -> None:
    """The load line pulled apart, seen from behind."""
    a = Assembly("line")
    m.add_drive(a, "back", "X4")
    m.add_arm(a, "X4")
    items = [i for i in a.items if i.group == "load line" or i.name == "arm"]
    moves = {"arm screw": (0, 52, 0), "arm screw/washer8": (0, -14, 0), "arm": (0, -26, 0),
             "arm screw/washer6": (0, -42, 0), "arm screw/nut": (0, -54, 0),
             "jam nut top": (0, 0, -4), "load cell": (0, 0, -26), "jam nut low": (0, 0, -42),
             "rod end low": (0, 0, -52),
             "anchor/washer in": (0, 16, -52), "anchor/nut": (0, 30, -52), "anchor/washer out": (0, -14, -52),
             "anchor/screw": (0, -28, -52)}
    parts = pulled(items, moves)
    shot("step-10b", parts, [
        ("shoulder screw 8 × 25, thread M6", "arm screw"),
        ("rod end M8", ("rod end top", (0, 0, 22))),
        ("washer M8", "arm screw/washer8"),
        ("lever arm", (60, -48, AXIS + 5), "right"),
        ("washer M6 and locknut M6", "arm screw/nut"),
        ("thin nut M8 locks the rod end", "jam nut top"),
        ("load cell", ("load cell", (0, 6, 15))),
        ("slot nut M8", "anchor/nut"),
        ("washer M8 on both sides of the ball", "anchor/washer in"),
        ("screw M8 × 25", "anchor/screw"),
        ("thin nut M8", "jam nut low"),
    ], eye=(1.5, 0.75, 0.45), size=(1000, 1000))


@picture
def step_11() -> None:
    shot("step-11", up_to(11), [
        ("two more posts on the front rail", (-m.POST_X, -138, 150)),
        ("their insulators face the first station", ("front insulator 0", (0, 6, 0)), "right"),
        ("posts stand on the front half of the rail", (m.POST_X, -120, 200)),
    ], new=lambda i: i.step == 11, eye=(1.25, -0.85, 0.85))


@picture
def step_12() -> None:
    a = Assembly("pair")
    m.add_drive(a, "back", "X4")
    m.add_drive(a, "front", "X4")
    m.add_coupling(a)
    items = [i for i in a.items if i.name in ("back flange", "front flange", "coupling disc", "shear ring")
             or i.name.startswith(("back flange/pin", "shear ring/"))]
    # the coupling's pins, not the dowels
    items = [i for i in items if not (i.name.startswith("back flange/pin")
                                      and "/" not in i.name[len("back flange/pin"):])]
    items = pulled(items, {"back flange": (0, 50, 0), "back flange/pin0": (0, 28, 0), "back flange/pin2": (0, 28, 0),
                           "back flange/pin4": (0, 28, 0), "coupling disc": (0, 0, 0),
                           "shear ring/pin": (0, -30, 0), "shear ring": (0, -58, 0), "shear ring/shear": (0, -36, 0),
                           "front flange": (0, -84, 0)})
    shot("step-12", items, [
        ("flange of the drive under test", ("back flange", (0, 8, 40)), "right"),
        ("three pins: M6 × 20 through a spacer 10 × 10", "back flange/pin0/spacer", "right"),
        ("rubber disc TR-B-132", ("coupling disc", (0, 5, 38)), "right"),
        ("three more pins in the ring", "shear ring/pin1/spacer", "left"),
        ("shear ring TR-B-131", ("shear ring", (0, 3, 40)), "left"),
        ("three nylon screws M3 × 12", "shear ring/shear/1/screw", "right"),
        ("flange of the load drive", ("front flange", (0, -6, 40)), "left"),
    ], eye=(1.3, -0.7, 0.55), size=(1080, 760))


@picture
def step_12b() -> None:
    items = m.setup("D", "X4", "X4", hood=False).items
    shot("step-12b", items, [
        ("loosen these two brackets to slide the front rail", ("front rail bracket right", (0, 0, 15))),
        ("58 mm between the rails", (150, -6, -40)),
        ("load drive", ("front drive", (0, -22, 0))),
        ("coupling closed: 1 to 2 mm of air at the ends of the pins", ("coupling disc", (43, 0, 0))),
    ], new=lambda i: i.step == 12, eye=(1.2, -0.9, 0.8))


def main(chosen: list[str]) -> None:
    for name, draw in PICTURES.items():
        if not chosen or any(name.startswith(c) for c in chosen):
            draw()


if __name__ == "__main__":
    main(sys.argv[1:])
