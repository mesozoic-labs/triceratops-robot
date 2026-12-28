# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures of the head's skeleton for README.md, drawn from the model.

    xvfb-run -a python -m cad.head.pictures            all of them, about ten minutes, most of it to build the parts
    xvfb-run -a python -m cad.head.pictures neck eye   only these

The eyes are painted on for the pictures: iris and pupil as big as they look through the lens (calculated).
"""

from __future__ import annotations

import math
import sys
from collections.abc import Callable
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np
import yaml
from PIL import Image, ImageChops

from cad.common.callouts import annotate
from cad.common.fasteners import Screw
from cad.common.part import Part
from cad.common.render import render
from robot.definition import ROOT

from . import layout as L
from . import model
from . import neck as n
from .check import SPRINGS, spring_ends
from .mounts import FRILL_DRIVE
from .neck import port_holes
from .stand import GRILLE_T, GRILLE_V, GRILLE_Y, on_front

OUT = Path(__file__).parent / "pictures"
PICTURES: dict[str, Callable[[], None]] = {}
Vec = tuple[float, float, float]
NEW, PALE = "#2f7fd1", "#d5d9dd"
BROWS, LIDS, ORANGE = "#4b5a2c", "#8fae5d", "#ed851a"
WOOD = "#dcc297"
COLORS = {"lens": "#cfe3ec", "stop button": "#c62828", "start button": "#2e8b57", "head board": "#2c6e49", "stand board": "#2c6e49",
          "voice board": "#2c6e49", "USB hub": "#4a4f57", "loudspeaker": "#4a4f57", "grille": "#3a3f45", "base plate": "#565d66", "brake pad": "#4b5a2c",
          "cheek": WOOD, "front panel": WOOD, "rear panel": WOOD}


def picture(function: Callable[[], None]) -> Callable[[], None]:
    PICTURES[function.__name__.replace("_", "-")] = function
    return function


# --- Things to draw ---------------------------------------------------------------------------------------------------

class Net:
    """The triangles of a thing. Each part is cut into triangles once, however many pictures show it."""

    class Point:
        __slots__ = ("xyz",)

        def __init__(self, xyz: Vec) -> None:
            self.xyz = xyz

        def toTuple(self) -> Vec:
            return self.xyz

    def __init__(self, points: np.ndarray, triangles: np.ndarray) -> None:
        self.points, self.triangles = np.asarray(points, float), np.asarray(triangles, int)

    def moved(self, by: np.ndarray) -> Net:
        return Net(self.points @ by[:3, :3].T + by[:3, 3], self.triangles)

    def tessellate(self, *_) -> tuple[list[Point], list[list[int]]]:
        return [self.Point(tuple(p)) for p in self.points.tolist()], self.triangles.tolist()


@lru_cache(maxsize=None)
def net(holder: str, name: str) -> Net:
    points, triangles = getattr(model, holder)()[name].shape.tessellate(0.12, 0.2)
    return Net(np.array([p.toTuple() for p in points]), np.array(triangles))


def color(item) -> str:
    side = item.name.removeprefix("left ").removeprefix("right ")
    if side == "lid":
        return LIDS
    if side == "brow":
        return BROWS
    for name in (item.name, side):
        if name in COLORS:
            return COLORS[name]
    if "servo" in item.name:
        return "drive"
    if isinstance(item.thing, Part):
        return item.thing.process
    return "screw" if "screw" in item.name or "nut" in item.name or type(item.thing).__name__ in ("Screw", "TappingScrew") else "bought"


class Scene:
    """What a picture shows: things with a color, each a net of triangles."""

    def __init__(self) -> None:
        self.nets: dict[str, tuple[Net, str, float]] = {}

    def show(self, holder: str, pose: dict[str, float] | None = None, *, only: Callable[[str], bool] = lambda name: True, eyes: str = "") -> Scene:
        """The parts of an assembly in a pose. eyes: name of the pupil to paint, "normal" for example."""
        pose = pose or {}
        for item in getattr(model, holder)().items:
            if item.group in SPRINGS or not only(item.name):
                continue
            at = np.eye(4) if item.group == "stand" else L.where(item.group, pose)
            glass = 0.35 if item.name.endswith("lens") and not eyes else 1.0
            self.nets[item.name] = (net(holder, item.name).moved(at), color(item), glass)
        if holder != "stand":
            for name in SPRINGS:
                if only(name) and any(i.name == name for i in getattr(model, holder)().items):
                    self.add(name, coil(name, pose), "#8d2f2f")
        if eyes:
            self.eyes(pose, eyes)
        return self

    def add(self, name: str, thing, paint: str, glass: float = 1.0) -> Scene:
        if not isinstance(thing, Net):
            points, triangles = thing.tessellate(0.12, 0.2)
            thing = Net(np.array([p.toTuple() for p in points]), np.array(triangles))
        self.nets[name] = (thing, paint, glass)
        return self

    def eyes(self, pose: dict[str, float], look: str) -> None:
        """Iris, pupil and a highlight, as thin caps on the lens."""
        pupil, ahead, up = {"small": (14, 14, 4), "normal": (21, 6, 0), "large": (29, 12, 3)}[look]
        for side, s in (("left", 1), ("right", -1)):
            if f"{side} lens" not in self.nets:
                continue
            at = L.where("neck_roll", pose)
            u, v, o = L.EYE_U, L.EYE_V, L.EYE_N
            a, e = math.radians(ahead), math.radians(up)
            way = math.cos(e) * (math.cos(a) * o + math.sin(a) * u) + math.sin(e) * v
            spot = o + 0.42 * v + 0.28 * u
            for k, (what, axis, wide, paint) in enumerate((("white", o, 88, "#331708"), ("iris", way, 52, ORANGE), ("pupil", way, pupil, "#141010"),
                                                           ("highlight", spot, 6, "#ffffff"))):
                cap = ball_cap(L.EYE_C, axis, L.LENS_D / 2 + 0.05 + 0.07 * k, wide, o)
                cap.points = cap.points * (1, s, 1)
                self.nets[f"{side} {what}"] = (cap.moved(at), paint, 1.0)
            self.nets.pop(f"{side} lens")

    def paint(self, paint: str, *names: str) -> Scene:
        """Gives a color to everything whose name starts like one of these."""
        for name, (thing, _, glass) in self.nets.items():
            if name.startswith(names):
                self.nets[name] = (thing, paint, glass)
        return self

    def glass(self, amount: float, *names: str) -> Scene:
        for name, (thing, paint, _) in self.nets.items():
            if name.startswith(names):
                self.nets[name] = (thing, paint, amount)
        return self

    def move(self, by: Vec, *names: str) -> Scene:
        for name, (thing, paint, glass) in self.nets.items():
            if name.startswith(names):
                self.nets[name] = (Net(thing.points + np.array(by), thing.triangles), paint, glass)
        return self

    def seen(self, name: str, eye: Vec, tries: int = 400) -> np.ndarray:
        """The middle of what a picture shows of a thing: a label points there. Nothing stands in front of that point."""
        way = np.array(eye, float) / np.linalg.norm(eye)
        side = np.cross(way, (0.013, 0.007, 1.0) if abs(way[2]) < 0.9 else (1.0, 0.007, 0.013))
        side /= np.linalg.norm(side)
        frame = np.array([side, np.cross(way, side), way])            # the last coordinate grows toward the eye
        thing = self.nets[name][0]
        a, b, c = (thing.points[thing.triangles[:, k]] for k in range(3))
        area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
        luck = np.random.default_rng(1)
        pick = luck.choice(len(area), tries, p=area / area.sum())
        s, t = luck.random((2, tries))
        s, t = np.where(s + t > 1, 1 - s, s), np.where(s + t > 1, 1 - t, t)
        points = (a[pick] + s[:, None] * (b - a)[pick] + t[:, None] * (c - a)[pick]) @ frame.T
        free = np.ones(tries, bool)
        for other, _, glass in self.nets.values():
            if glass < 1:
                continue
            p, q, r = (other.points[other.triangles[:, k]] @ frame.T for k in range(3))
            whole = (q[:, 0] - p[:, 0]) * (r[:, 1] - p[:, 1]) - (r[:, 0] - p[:, 0]) * (q[:, 1] - p[:, 1])
            flat = np.abs(whole) > 1e-9
            p, q, r, whole = p[flat], q[flat], r[flat], whole[flat]
            for k in np.flatnonzero(free):
                x, y, z = points[k]
                u = ((x - p[:, 0]) * (r[:, 1] - p[:, 1]) - (r[:, 0] - p[:, 0]) * (y - p[:, 1])) / whole
                v = ((q[:, 0] - p[:, 0]) * (y - p[:, 1]) - (x - p[:, 0]) * (q[:, 1] - p[:, 1])) / whole
                high = p[:, 2] + u * (q[:, 2] - p[:, 2]) + v * (r[:, 2] - p[:, 2])
                free[k] = not ((u > 0) & (v > 0) & (u + v < 1) & (high > z + 0.2)).any()
        if free.sum() < tries / 100:
            raise ValueError(f"{name} cannot be seen from {eye}")
        points = points[free]
        apart = np.linalg.norm(points[:, None, :2] - points[None, :, :2], axis=2).sum(1)
        return points[int(np.argmin(apart))] @ frame


def ball_cap(center: np.ndarray, axis: np.ndarray, r: float, wide: float, front: np.ndarray) -> Net:
    """A thin round cap on a ball. What would lie behind the flat side of the lens is left out."""
    axis = axis / np.linalg.norm(axis)
    side = np.cross(axis, (0.31, 0.2, 0.9))
    side /= np.linalg.norm(side)
    other = np.cross(axis, side)
    rings, around = 14, 48
    points = [center + r * axis]
    for k in range(1, rings + 1):
        t = math.radians(wide) * k / rings
        for q in range(around):
            f = 2 * math.pi * q / around
            points.append(center + r * (math.cos(t) * axis + math.sin(t) * (math.cos(f) * side + math.sin(f) * other)))
    triangles = [(0, 1 + q, 1 + (q + 1) % around) for q in range(around)]
    for k in range(rings - 1):
        for q in range(around):
            one, two = 1 + k * around + q, 1 + k * around + (q + 1) % around
            triangles += [(one, one + around, two), (two, one + around, two + around)]
    points = np.array(points)
    seen = (points - center) @ front > -0.3
    return Net(points, np.array([t for t in triangles if seen[list(t)].all()]))


def coil(name: str, pose: dict[str, float], turns: int = 0) -> Net:
    """A tension spring between its two ends, drawn as a coil with straight ends."""
    spring = SPRINGS[name][2]
    one, two = spring_ends(name, pose)
    way = (two - one) / np.linalg.norm(two - one)
    side = np.cross(way, (0.0, 1.0, 0.0))
    side /= np.linalg.norm(side)
    long, r = np.linalg.norm(two - one), (spring["d"] - spring["wire"]) / 2
    turns = turns or round((spring["free"] - 2 * spring["hook"]) / spring["wire"] / 1.6)
    t = np.linspace(0, 1, 18 * turns)[:, None]
    along = one + way * (spring["hook"] + t * (long - 2 * spring["hook"]))
    line = along + r * (np.cos(2 * math.pi * turns * t) * side + np.sin(2 * math.pi * turns * t) * np.cross(way, side))
    return tube(np.vstack([one[None], line, two[None]]), spring["wire"])


def tube(line: np.ndarray, d: float, sides: int = 8) -> Net:
    """A round wire along a line of points."""
    along = np.gradient(line, axis=0)
    along /= np.linalg.norm(along, axis=1)[:, None]
    across, rings = np.cross(along[0], (0.3, 0.5, 0.8)), []
    f = np.linspace(0, 2 * math.pi, sides, endpoint=False)
    for at, forward in zip(line, along):
        across = across - (across @ forward) * forward
        across /= np.linalg.norm(across)
        rings.append(at + d / 2 * (np.outer(np.cos(f), across) + np.outer(np.sin(f), np.cross(forward, across))))
    triangles = []
    for k in range(len(line) - 1):
        for q in range(sides):
            a, c = k * sides + q, k * sides + (q + 1) % sides
            triangles += [(a, c, a + sides), (c, c + sides, a + sides)]
    return Net(np.vstack(rings), np.array(triangles))


# --- Paper ------------------------------------------------------------------------------------------------------------

def shot(name: str, scene: Scene, notes: list[tuple] = (), *, eye: Vec, up: Vec = (0, 0, 1), size: tuple[int, int] = (1000, 900), zoom: float = 1.12,
         title: str = "", margin: int = 230, tight: bool = False) -> Path:
    """One picture. notes: (text, name of a thing or a point, and "left" or "right" if it matters). tight: no empty sides."""
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{name}.png"
    opacity = {k: glass for k, (_, _, glass) in enumerate(scene.nets.values()) if glass < 1}
    pixel = render([(thing, paint) for thing, paint, _ in scene.nets.values()], path, eye=eye, up=up, size=size, zoom=zoom, opacity=opacity)
    top = trim(path, tight)
    points = [(text, tuple(scene.seen(at, eye)) if isinstance(at, str) else at, *side) for text, at, *side in notes]
    annotate(path, lambda at: (pixel(at)[0], pixel(at)[1] - top), points, title=title, margin=margin if notes else 0)
    print(f"{name}: {path.stat().st_size // 1000} kB")
    return path


def trim(path: Path, sides: bool = False, air: int = 20) -> int:
    """Cuts the empty strips off the top and the bottom of a picture, and off its sides. Returns how much went at the top."""
    paper = Image.open(path).convert("RGB")
    drawn = ImageChops.difference(paper, Image.new("RGB", paper.size, "white")).getbbox()
    top, bottom = max(0, drawn[1] - air), min(paper.height, drawn[3] + air)
    left, right = (max(0, drawn[0] - air), min(paper.width, drawn[2] + air)) if sides else (0, paper.width)
    paper.crop((left, top, right, bottom)).save(path)
    return top


def beside(name: str, paths: list[Path], gap: int = 10, columns: int = 0) -> None:
    """Several pictures on one sheet."""
    sheets = [Image.open(p).convert("RGB") for p in paths]
    columns = columns or len(sheets)
    rows = [sheets[k:k + columns] for k in range(0, len(sheets), columns)]
    wide = max(sum(s.width for s in row) + gap * (len(row) - 1) for row in rows)
    page = Image.new("RGB", (wide, sum(max(s.height for s in row) for row in rows) + gap * (len(rows) - 1)), "white")
    y = 0
    for row in rows:
        x = 0
        for s in row:
            page.paste(s, (x, y))
            x += s.width + gap
        y += max(s.height for s in row) + gap
    if page.width > 1600:
        page = page.resize((1600, round(page.height * 1600 / page.width)), Image.Resampling.LANCZOS)
    page.quantize(255, method=Image.Quantize.MAXCOVERAGE, dither=Image.Dither.NONE).save(OUT / f"{name}.png", optimize=True)
    for p in paths:
        p.unlink()
    print(f"{name}: {(OUT / f'{name}.png').stat().st_size // 1000} kB")


# --- Moods ------------------------------------------------------------------------------------------------------------

def moods() -> dict[str, tuple[dict[str, float], str]]:
    """The faces of firmware/head/head.yaml as poses, with the size of the pupil."""
    found = yaml.safe_load((ROOT / "firmware/head/head.yaml").read_text(encoding="utf-8"))["moods"]
    out = {}
    for name, m in found.items():
        lid = L.LID_RANGE[0] + m["lids"] * (L.LID_RANGE[1] - L.LID_RANGE[0])
        pose = {"neck_pitch": m["pitch"], "neck_roll": m["roll"], "jaw": m["jaw"], "left_lid": lid, "right_lid": lid, "left_brow": m["brows"][0],
                "right_brow": m["brows"][1]}
        out[name.capitalize()] = (pose, "small" if m["pupil"] < 0.3 else "large" if m["pupil"] > 0.7 else "normal")
    return out


# --- The pictures -----------------------------------------------------------------------------------------------------

@picture
def unit() -> None:
    pose, look = moods()["Calm"]
    s = Scene().show("head", pose, eyes=look).show("stand")
    shot("unit", s, [
        ("Brow, soft, turns", "right brow"), ("Lid, closes the whole eye", "right lid"),
        ("Eye: a round display behind a solid half ball", "right iris"), ("Board with the controller of the head", "head board"),
        ("Core of the skull, printed", "core"), ("Jaw with a hinge of its own on both sides", "jaw frame"),
        ("Foot with four magnets: lets go before something breaks", "base", "left"), ("STOP", "stop button"), ("START", "start button", "left"),
        ("Loudspeaker behind the name of the project", on_front(5.0 - GRILLE_Y, sum(GRILLE_V) / 2 - 6.0, GRILLE_T)),
        ("Birch plywood", "right cheek"), ("Steel plate, 6 kg", "base plate", "left")],
        eye=(1.0, -0.95, 0.42), size=(1060, 1020))


@picture
def neck() -> None:
    tilt = ("roll tube", "rear roll bearing", "front roll bearing", "cage", "roll disc", "roll servo", "roll clutch screw")
    s = Scene().show("neck").show("skull", only=lambda q: q in tilt or q.startswith("roll clutch springs"))
    shot("neck", s, [
        ("Servo of the nod, 12 V", (L.PITCH_SERVO[0], L.PITCH_SERVO[1] + 17.0, L.PITCH_SERVO[2] + 11.3)),
        ("Slip clutch of the nod: its screw sets the torque", "pitch clutch screw"),
        ("Two links: they push and pull, no gears", "upper pitch link"), ("Balance spring", "balance spring"),
        ("Hook of the spring, a screw pulls it", "spring hook"),
        ("Tube for all cables, 16 inside", "roll tube"), ("One of the two bearings of the tilt", "front roll bearing"), ("Servo of the tilt", "roll servo"),
        ("Servo of the turn", "yaw servo"), ("Slip clutch of the turn", "yaw lever"), ("Shoulder screw: axis of the nod in a bearing", "right pivot screw"),
        ("Yaw plate, milled", "yaw plate"), ("Foot plate, stays on the stand or on the robot", (L.FOOT[0] + 8.0, -40.0, L.FOOT[2] + 1.4))],
        eye=(-0.75, -1.25, 0.55), size=(1000, 900))


@picture
def clutch() -> None:
    """How a clutch is built, and how it is set."""
    of = ("servo", "disc", "disc/horn", "lever", "clutch")
    apart = Scene().show("neck", only=lambda q: q.startswith("yaw ") and q.split()[1] in of or q.startswith("yaw lever"))
    apart.nets = {q: v for q, v in apart.nets.items() if "bearing" not in q}
    apart.move((0, 0, -26), "yaw lever").move((0, 0, -14), "yaw disc")
    screw = [q for q in apart.nets if q.startswith("yaw clutch")]
    clamp = next(f for f in model.neck()["yaw lever"].features() if f.tag == "clamp")
    away = -np.array(clamp.into)
    for q in screw:
        apart.move(tuple(away * (34 if q.endswith("screw") else 22) + (0, 0, -26)), q)
    paths = [shot("clutch-1", apart, [
        ("Servo", "yaw servo"), ("Nylon disc, four screws hold it on the horn", "yaw disc"), ("Split lever: its ring slips on the disc", "yaw lever"),
        ("Six disc springs keep the pull even", next(q for q in screw if "springs" in q)), ("Its screw sets the torque", "yaw clutch screw")],
        eye=(0.9, -0.9, -0.75), up=(0, 0, 1), size=(620, 700), title="One slip clutch", margin=210)]
    # Set on the port plate, before it is screwed to its servo
    bench = Scene().show("stand", only=lambda q: q in ("port plate", "button panel", "stop button", "start button", "left cheek", "right cheek", "front panel"))
    at = np.array((max(x for x, _ in port_holes()), 30.0, L.FOOT[2]))
    place = model.turned(tuple(at), (0, -1, 0), (0, 0, 1))
    bench.add("disc", n.clutch_disc().solid.val().moved(place), "#c88a3f").add("lever", n.clutch_lever().solid.val().moved(place), "print")
    clamp = next(f for f in n.clutch_lever().features if f.tag == "clamp")
    springs = model.Head("springs")
    springs.stack("clutch", clamp.at, clamp.into, Screw("M3", 16), "lever", springs=model.clutch_springs("pitch"))
    for item in springs.items:
        bench.add(item.name, item.shape.moved(place), NEW)
    top = tuple(at + (0, 0, L.DISC_T + 0.5))
    bench.add("arm", n.test_arm().solid.val().moved(model.turned(top, (0, 1, 0), (0, 0, 1))), "#8fae5d")
    bench.add("middle screw", Screw("M5", 20).solid().val().moved(model.turned(tuple(at + (0, 0, L.DISC_T)), (1, 0, 0), (0, 0, 1))), "screw")
    hook = at + (0, n.TEST_ARM, L.DISC_T + 3.0)
    f = np.linspace(-0.6 * math.pi, 0.75 * math.pi, 30)[:, None]
    ring = hook + (9.0, 0, 6.0) + 11.0 * (np.cos(f + math.pi) * np.array((1.0, 0, 0)) + np.sin(f + math.pi) * np.array((0, 0, 1.0)))
    bench.add("hook", tube(np.vstack([ring, ring[-1] + (60.0, 0, 0)]), 3.0), "screw")
    body = cq.Workplane("XY").box(95, 34, 24).edges("|Y").fillet(8).translate(tuple(ring[-1] + (105.0, 0, 0)))
    bench.add("scale", body.val(), "#4a4f57")
    paths.append(shot("clutch-2", bench, [
        ("Port plate of the stand. An M5 screw holds the disc on it", "middle screw"), ("Test arm: 100 mm from the middle to the hook", "arm"),
        ("Turn this screw until the scale shows 1.53 kg when the ring slips", "clutch screw"), ("Luggage scale. Pull slowly, square to the arm", "scale")],
        eye=(0.75, 0.75, 0.8), size=(700, 700), title="Setting it with a luggage scale", margin=210))
    beside("clutch", paths)


@picture
def eye() -> None:
    near = ("left eye bracket", "left lens", "left display", "left lid", "left brow", "left fork", "left crank", "left ridge")
    u, v, o = L.EYE_U, L.EYE_V, L.EYE_N
    faces = {name: moods()[name] for name in ("Calm", "Worried", "Grumpy")} | {"Shut": ({"left_lid": L.LID_RANGE[1], "left_brow": 0}, "normal")}
    paths = []
    for title, (pose, look) in faces.items():
        s = Scene().show("skull", {k: pose[k] for k in ("left_lid", "left_brow")}, only=lambda q: q.startswith(near), eyes=look)
        paths.append(shot(f"eye-{title}", s, eye=tuple(o), up=tuple(v), size=(400, 400), title=title, zoom=1.15))
    beside("eye", paths)
    # Cut through the middle of the ball. The half with the servo of the lid is taken away
    half = cq.Workplane(cq.Plane(origin=tuple(L.EYE_C), xDir=tuple(o), normal=tuple(-np.array(u)))).rect(300, 300).extrude(150).val()
    side = Scene()
    for item in model.skull().items:
        if item.name.startswith(near) and (piece := item.shape.intersect(half)).Volume() > 0.5:
            side.add(item.name, piece, color(item))
    shot("eye-side", side, [
        ("Half ball, clear acrylic, 38.1, glued on", "left lens"), ("Round display", "left display"), ("Ring, holds the display", "left display ring"),
        ("Lid: part of a ball, turns about the middle of the half ball", "left lid"), ("Servo of the brow", "left brow servo"),
        ("Brow, soft", "left brow"), ("Fork and crank: they turn the brow", "left fork"), ("Bracket of the eye", "left eye bracket")],
        eye=tuple(u), up=tuple(v), size=(640, 620))


@picture
def mood() -> None:
    paths = []
    for name, (pose, look) in moods().items():
        if name != "Asleep":
            paths.append(shot(f"mood-{name}", Scene().show("head", pose, eyes=look), eye=(1.0, 0.62, 0.12), size=(760, 760), title=name, tight=True))
    beside("mood", paths, columns=4)


@picture
def jaw() -> None:
    paths = []
    hide = ("left eye", "left lens", "left display", "left lid", "left brow", "left fork", "left crank", "left ridge", "left driver", "core/left")
    for k, (q, title) in enumerate(((0, "Shut"), (25, "Open, 25 degrees"))):
        s = Scene().show("skull", {"jaw": q}, only=lambda name: not name.startswith(hide)).glass(0.25, "core", "head board")
        notes = [("Servo", "jaw servo"), ("Lever with a slip clutch", "jaw lever"), ("Link", "jaw link"),
                 ("Hinge: shoulder screw in the frame", "left hinge screw"), ("Spring, takes the play out", "jaw spring"),
                 ("Stop screw", "jaw frame/stop/1")]
        paths.append(shot(f"jaw-{k}", s, notes if k else [], eye=(0.12, 1.0, 0.08), size=(720, 620), title=title, margin=200))
    beside("jaw", paths)


@picture
def stand() -> None:
    s = Scene().show("stand", only=lambda q: not q.startswith("left cheek")).glass(0.3, "voice box").paint("#c3c9cf", "base plate")
    shot("stand", s, [("Port plate with the four threads of the robot's neck port", "port plate"),
                      ("Stand board: supply, fuses, plugs", "stand board"), ("USB hub", "USB hub"), ("Voice box: closed, printed", "voice box"),
                      ("Loudspeaker", "loudspeaker"), ("Voice board with two microphones", "voice board"),
                      ("Birch plywood", "right cheek"), ("Steel plate, 368 × 350 × 6", "base plate"), ("STOP", "stop button"), ("START", "start button")],
         eye=(0.35, 1.0, 0.75), size=(1000, 820))


@picture
def frill_later() -> None:
    """Where two servos fit that move the frill one day."""
    s = Scene().show("skull")
    (x, y, z), way, size = FRILL_DRIVE
    for side in (1, -1):
        box = cq.Workplane("XY").box(*size).rotate((0, 0, 0), (0, 1, 0), -way).translate((x, side * y, z))
        s.add(f"box {side}", box.val(), NEW, 0.5)
    for q in list(s.nets):
        if not q.startswith("box"):
            thing, _, glass = s.nets[q]
            s.nets[q] = (thing, PALE, glass)
    s.paint("print", "core")
    shot("frill-later", s, [("Room for a servo XL330 and its lever, inside the frill's root", "box 1"),
                            ("The frill turns about these two bores", (317.0, 57.0, 134.0)),
                            ("Two screws M4: leave them out when it moves", (305.0, 57.0, 145.0))], eye=(-0.6, 1.0, 0.5), size=(900, 760))


def main() -> int:
    wanted = sys.argv[1:]
    unknown = [w for w in wanted if w not in PICTURES]
    if unknown:
        print(f"unknown: {', '.join(unknown)}. There are {', '.join(PICTURES)}")
        return 1
    for name, draw in PICTURES.items():
        if not wanted or name in wanted:
            draw()
    return 0


if __name__ == "__main__":
    sys.exit(main())
