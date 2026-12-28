# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""pictures.py: clean pictures of the robot, made from its drawings.

    python docs/studio/pictures.py becoming OUT.png [--view side|leg] [--clear]     dinosaur becomes robot
    python docs/studio/pictures.py film FOLDER [--frames 60]                    the change, frame by frame, for film.py
    python docs/studio/pictures.py leg OUT.png [--view whole|knee|hip|inside] [--clear]
    python docs/studio/pictures.py head OUT.png                                     a window in the animal's head
    python docs/studio/pictures.py rig OUT.png                                      the motor rig
    python docs/studio/pictures.py mood OUT.png [--view curious]                    the robot's head alone, in a mood
    python docs/studio/pictures.py moods FOLDER                                     all its moods, for film.py

All of them take --size 2400x1200, --samples 64 and --threads 2. README.md says what has to be there first.
Nothing in these pictures has been built: the machine is exactly what is drawn, the animal is a sculpture.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import studio                                                                       # noqa: E402  Blender comes with it
import moods as timetable                                                           # noqa: E402
from nets import BUILD, animal, cut, drawn, even, fine, normals, rim                # noqa: E402
from studio import SCALE, area, bowl, camera, floor, group, painted, put, spot, world               # noqa: E402

# How the animal's parts shine: roughness, depth of the relief, reflection
HIDE = {"eyes": (0.08, 0, 0.5), "horn": (0.35, 0.012, 0.35), "hooves": (0.45, 0.012, 0.35), "mouth": (0.3, 0, 0.35)}
SKIN_THICKNESS = 0.045                                                              # 4.5 mm
WARM, COLD, SKY, PALE = (1.0, 0.94, 0.86), (0.72, 0.85, 1.0), (0.66, 0.80, 1.0), (0.86, 0.92, 1.0)
DARK = (0.030, 0.032, 0.036)
EYE = "eye", "iris", "pupil", "highlight"


def hide(name, picture):
    rough, relief, shine = HIDE.get(name, (0.64, 0.012, 0.35))
    return painted(name, picture, rough, relief, shine)


def skin(name, points, uv, triangles, up, value, limit, what):
    """What lies below the limit of the living skin, and the edge where it is cut: two things, one or none."""
    p, more, t, line = cut(points, np.c_[uv, up], triangles, value, limit)
    out = [put(name, p, t, [what], uv=more[:, :2], degrees=60)] if len(t) else []
    if len(line):
        out.append(put(f"edge of {name}", *rim(p, more[:, 2:], line, SKIN_THICKNESS), ["inside"], degrees=60))
    return out


def machine_part(part, front=None):
    """A part of export.py in the scene. front: only what lies within this distance from the leg's pitch axis."""
    name, points, triangles, material, _, local = part
    points, materials, which = points * SCALE, [material], None
    if local is not None:                                                       # a motor: black, its output bare metal
        materials, which = ["drive", "hub"], local[triangles].mean(axis=1)[:, 2] > 0.05
    if front is not None:
        far = np.hypot(points[:, 0], points[:, 2])
        if far.min() > front:
            return None
        if far.max() > front:
            points, _, triangles, _ = cut(points, points[:, :2], triangles, far, front)
            materials, which = [material], None
    return put(name, points, triangles, materials, which)


class Becoming:
    """The living animal at the robot's length. Where a part of the robot is drawn already, the machine takes its place:
    today the left hind leg with its three motors."""

    LENGTH = 1.76                               # scene units for each meter of the animal: 6.8 m become 1.2 m
    HIP = np.array([0.0, 1.05, 3.20])           # the leg's pitch axis stands 320 mm above the floor, as in the robot
    LEG = "left_hind_upper", "left_hind_lower", "left_pes", "left_toes"
    HAUNCH = 0.25, 2.72, 1.75, 1.55             # the opening in the skin: its middle x, z and its half axes
    VIEWS = {"side": ((9.6, 19.0, 2.5), (0.95, 0.0, 2.05), 54), "leg": ((5.2, 16.0, 2.2), (0.35, 0.2, 2.02), 70)}
    BOX = 0.42, 0.06, 0.76, 0.90                # what changes in the view "side": left, top, right, bottom
    AHEAD = 1.9                                 # below the haunch the machine stands before the living leg goes

    def __init__(self, view, clear):
        self.lit = {"animal": [], "machine": [], "room": []}
        self.light(clear)
        self.changing, self.skin = [], {}
        for name, (points, uv, triangles, bones, picture) in animal().items():
            value = np.zeros(len(points))
            for bone in self.LEG:
                if bone in bones:
                    np.add.at(value, *bones[bone])
            what, place = hide(name, picture), points * self.LENGTH
            if not value.any():
                self.show("animal", put(name, place, triangles, [what], uv=uv, degrees=60))
                continue
            if name == "body":
                value = even(value, points, triangles, 60)
                x, z, a, b = self.HAUNCH
                window = 0.5 + 0.9 * (1 - np.hypot((place[:, 0] - x) / a, (place[:, 2] - z) / b))
                window = np.where(points[:, 1] > 0.05, window, -1.0)
                value = np.log(np.exp(9 * value) + np.exp(9 * window)) / 9      # the two run smoothly into each other
            self.skin[name] = place, uv, triangles, normals(place, triangles), value, what
        self.parts = drawn("leg")
        camera(*self.VIEWS[view])

    def lamp(self, it, *kinds):
        """This lamp lights only these kinds of things."""
        lit = group(it)
        for kind in kinds:
            self.lit[kind].append(lit)

    def light(self, clear):
        both = "animal", "machine"
        if clear:
            world((0.80, 0.82, 0.85), (0.45, 0.45, 0.46), 0.55)
            floor()
            area((1.5, 2.5, 16), (0.8, 0.5, 0), 8, 1500)
        else:
            world((0.012, 0.013, 0.016))
            self.show("room", bowl(DARK))
            self.lamp(spot((-3, -6, 20), (-9, -46, 9), 110, 60000, SKY, 6), "room")             # a glow on the wall
            self.lamp(spot((1.5, 2.5, 22), (0.8, 0.5, 0), 100, 26000, PALE, 4.5), "room")       # and on the floor
        self.lamp(area((9, 12, 8), (1.5, 0, 2.6), 6, 1700, WARM), *both)                            # the main light
        self.lamp(area((-9, -7, 7), (0, 0, 2.8), 4, 1700, COLD), *both)                             # edges, from behind
        self.lamp(area((7, -8, 6), (3, 0, 2.6), 3, 900, COLD), *both)
        self.lamp(area((1, 1.5, 14), (0.8, 0, 0), 9, 420), *both)
        self.lamp(area((-9, 11, 4.6), (0, 1, 2.4), 7, 1500, fade=(0.04, 1.7)), "machine")      # what flat plates mirror
        self.lamp(area((-1.2, 2.5, 4.6), (-1.1, 0.2, 3.3), 0.8, 60), "machine")                     # into the hip
        self.lamp(area((1.3, 2.4, 4.3), (0, 0.6, 3.2), 0.8, 45), "machine")

    def show(self, kind, thing, changing=False):
        for lit in self.lit[kind]:
            lit.objects.link(thing)
        if changing:
            self.changing.append(thing)

    def change(self, front=99.0):
        """front: how far the change has come from the hip. Behind it stands the machine, ahead of it the animal."""
        for thing in self.changing:
            studio.bpy.data.meshes.remove(thing.data)                                # the object goes with its net
        self.changing = []
        for name, (points, uv, triangles, up, value, what) in self.skin.items():
            far = np.hypot(points[:, 0] - self.HIP[0], points[:, 2] - self.HIP[2])
            for thing in skin(name, points, uv, triangles, up, np.minimum(value, 0.5 + 0.5 * (front - far)), 0.5, what):
                self.show("animal", thing, True)
        front += self.AHEAD * np.clip((front - 1.25) / 0.35, 0, 1)
        for part in self.parts:
            thing = machine_part(part, front)
            if thing:
                thing.location = self.HIP
                self.show("machine", thing, True)


def becoming(o):
    Becoming(o.view, o.clear).change()


def film(o):
    scene = Becoming("side", False)

    def show(n):
        share = n / (o.frames - 1)
        scene.change(*(() if n < 0 else (0.02 + 3.75 * share * share * (3 - 2 * share),)))      # begins and ends slowly

    frame_by_frame(o.out, scene.BOX, o.frames, show)


def frame_by_frame(out, box, count, show):
    """The whole picture once, show(-1), then for every frame only the part that changes. film.py puts them together.
    What is there already stays, so that a long run can be continued."""
    folder, r = Path(out), studio.bpy.context.scene.render
    folder.mkdir(parents=True, exist_ok=True)
    left, top, right, bottom = box
    for n in range(-1, count):
        path = folder / (f"{n:03d}.png" if n >= 0 else "whole.png")
        if not path.exists():
            show(n)
            r.use_border = r.use_crop_to_border = n >= 0
            r.border_min_x, r.border_max_x, r.border_min_y, r.border_max_y = left, right, 1 - bottom, 1 - top
            studio.shoot(path)


def leg(o):
    """The hind leg alone."""
    views = {"whole": ((7.4, 15.5, 1.6), (0.10, 0.15, -1.36), 118),
             "knee": ((5.2, 9.5, -0.6), (-0.55, 0.45, -1.25), 120),
             "hip": ((4.5, 9.0, 4.0), (0.05, 0.1, -0.1), 105),
             "inside": ((-6.5, -12.5, 2.0), (-0.1, 0.0, -1.0), 85)}
    at, to, lens = views[o.view]
    side = 1 if at[1] > 0 else -1
    parts = drawn("leg")
    things = [machine_part(part) for part in parts]
    low = min(points[:, 2].min() for _, points, *_ in parts) * SCALE
    if o.clear:
        world((0.95, 0.96, 0.98), (0.55, 0.56, 0.57), 0.55)
        floor(low)
    else:
        world((0.012, 0.013, 0.016))
        room = bowl(DARK, low)
        for lamp in (spot((-3, -6 * side, 17), (-12, -46 * side, 6), 110, 60000, SKY, 6),
                     spot((1.5, 2.5 * side, 19), (0.3, 0.5 * side, low), 100, 26000, PALE, 4.5)):
            group(lamp).objects.link(room)
    for lamp in (area((-7.5, 12 * side, 3.5), to, 9, 500 if o.clear else 1150, fade=None if o.clear else (0.15, 1.6)),
                 area((-3, side, 11), to, 6, 900 if o.clear else 700),
                 area((-10, -7 * side, 5), to, 5, 500 if o.clear else 1300, COLD),              # edges, from behind
                 area((9, -8 * side, 4), to, 4, 400 if o.clear else 900, WARM),
                 area((12, 9 * side, 0), to, 5, 150 if o.clear else 420, WARM),
                 area((-5.5, 9 * side, -0.6), (0, 0, low + 1), 4, 90 if o.clear else 480)):     # for the lower link
        if not o.clear:
            lit = group(lamp)
            for thing in things:
                lit.objects.link(thing)
    camera(at, to, lens)


def head(o):
    """A window in the animal's head. Inside, the robot's head as it is drawn. The animal's head is scaled so that its
    eyes meet the robot's: the robot's own skin is not designed yet."""
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree

    length, up = 2.25, np.radians(8.0)                                              # nose up by 8 degrees
    x, z, a, b = 3.64, 0.80, 0.80, 0.59                                         # the window: its middle, its half axes
    parts = drawn("head")
    white = next(points for name, points, *_ in parts if name == "left white").astype(float)
    ball = np.linalg.lstsq(np.c_[2 * white, np.ones(len(white))], (white ** 2).sum(1), rcond=None)[0][:3] * SCALE
    turn = np.array([[np.cos(up), 0, -np.sin(up)], [0, 1, 0], [np.sin(up), 0, np.cos(up)]])
    skins = animal()
    eyes = skins["eyes"][0]
    middle = (eyes.min(0) + eyes.max(0)) / 2

    def inside(p, wide=1.0):
        return (np.hypot((p[:, 0] - x) / a, (p[:, 2] - z) / b) < wide) & (p[:, 1] < 0)

    living, machine, eye, nets = [], [], [], []
    for name, (points, uv, triangles, _, picture) in skins.items():
        if name == "hooves":
            continue
        p = (points - (middle[0], 0, middle[2])) @ turn.T * length + (ball[0], 0, ball[2])
        value = np.minimum(1 - np.hypot((p[:, 0] - x) / a, (p[:, 2] - z) / b), -0.05 - p[:, 1])
        if name in ("horn", "mouth"):                       # whole, only the foot of the cheek's horn is cut off
            value = np.where(p[:, 2] < z - b / 2, value, -1.0)
        elif name == "eyes":                                                        # the right one is the robot's
            value = -p[:, 1]
        if name in ("head", "body"):
            nets.append(BVHTree.FromPolygons(p.tolist(), triangles.tolist()))
        living += skin(name, p, uv, triangles, normals(p, triangles), value, 0.0, hide(name, picture))

    def outside(p):
        """How far each point stands out of the living skin beside the window."""
        out = np.full(len(p), -1.0)
        for n in np.flatnonzero(~inside(p)):
            q = Vector(p[n])
            place, up, _, far = min((net.find_nearest(q) for net in nets), key=lambda hit: hit[3] if hit[0] else 9e9)
            if place is not None and far < 1.0:
                out[n] = (q - place).dot(up)
        return out

    for name, points, triangles, material, moves_with, _ in parts:
        if name.startswith("left ") and moves_with not in ("trunk", "port"):        # behind the living half
            continue
        p, t = points * SCALE, triangles
        far = outside(p)
        if far.max() > -0.03 and name != "right brow":                      # it sticks out: cut it off below the skin
            p, t = fine(p, t, 0.06)
            p, _, t, _ = cut(p, p[:, :2], t, outside(p), -0.012)
        if len(t):
            (eye if material in EYE else machine).append(put(name, p, t, [material], degrees=40))

    at, to = (13.0, -9.0, 1.8), (3.47, 0.07, 0.72)
    world((0.012, 0.013, 0.016))
    room, into = bowl(DARK, z=-8.0), (3.7, -0.5, 0.9)
    for lamp, things in (
            (spot((-3, 0, 14), (-40, 6, 4), 110, 42000, SKY, 6), [room]),
            (area((11, 7, 6), to, 4, 900, WARM), living + machine + eye),
            (area((12, -8, 5), to, 4, 1500, WARM), living),
            (area((-5, -8, 6), to, 4, 700, COLD), living + machine + eye),
            (area((-5, 8, 6), to, 4, 1500, COLD), living + machine + eye),
            (area((7, 0, 11), to, 4, 420), living + machine + eye),
            (area((4.6, -5.2, 5.2), into, 3.0, 620, fade=(0.1, 1.8)), machine + eye),       # into the window
            (area((8.5, -4.5, 0.2), into, 1.6, 150, COLD), machine),        # not the eye: the lamp would be seen in it
            (area((1.6, -3.2, 2.2), into, 0.9, 90, WARM), machine)):
        lit = group(lamp)
        for thing in things:
            lit.objects.link(thing)
    camera(at, to, 86)


def rig(o):
    """The motor rig: a motor presses with an arm on a load cell, behind a clear sheet."""
    studio.wood()
    things, ground = [], []
    for part in drawn("rig"):
        name, points, triangles, material, *_ = part
        if material == "sheet":                             # clear, its narrow edges frosted from the saw
            a, b, c = (points[triangles[:, k]] for k in range(3))
            across = np.cross(b - a, c - a)
            edge = np.abs(across[:, 1]) < 0.5 * np.linalg.norm(across, axis=1)
            clear = put(name, points * SCALE, triangles, [studio.sheet(), "frosted"], edge)
        else:
            (ground if name.startswith(("board", "batten", "tape")) else things).append(machine_part(part))
    low, to = min(point.co.z for thing in ground for point in thing.data.vertices), (0.05, -0.4, 0.95)
    if o.clear:
        world((0.95, 0.96, 0.98), (0.55, 0.56, 0.57), 0.55)
        floor(low)
    else:
        world((0.012, 0.013, 0.016))
        room = bowl(DARK, low)
        for lamp in (spot((6, 3, 17), (-8, 44, 5), 110, 60000, SKY, 6),
                     spot((0, -1, 19), (0, 0, low), 100, 20000, PALE, 4.5)):
            group(lamp).objects.link(room)
    for lamp, more in (
            (area((-2.5, -14, 1.2), to, 7, 1500, fade=(0.2, 1.5)), ground),             # what arm and posts mirror
            (area((-9, -6, 7), to, 5, 900, WARM), [clear, *ground]), (area((0, 1, 12), to, 6, 800), [clear, *ground]),
            (area((-7, 9, 5), to, 4, 1500, COLD), [clear]), (area((8, 9, 5), to, 4, 1500, COLD), [clear])):
        lit = group(lamp)
        for thing in things + more:
            lit.objects.link(thing)
    camera((2.9, -15.6, 5.2), to, 70)


class Moods:
    """The robot's head without a skin, on a plinth, in every frame of moods.py."""

    PLINTH = (214, 310), (-48, 48), (-600, 26)      # mm. Its top is where the neck stands on the robot
    BOX = 0.22, 0.06, 0.76, 0.95                    # part of the picture in which something moves, from its upper left
    SOFT = 0.02                                     # so much of the width is the edge that film.py lets run out

    def __init__(self, clear):
        self.ways, self.things, self.changing = np.load(BUILD / "moods ways.npz"), [], []
        (x, more_x), (y, more_y), (z, top) = self.PLINTH
        corners = np.array([(a, b, c) for a in (x, more_x) for b in (y, more_y) for c in (z, top)]) * SCALE
        sides = (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)
        faces = [f for a, b, c, d in sides for f in ((a, b, c), (a, c, d))]
        plinth = put("plinth", corners, faces, [studio.surface("plinth", (0.03, 0.032, 0.036), rough=0.5, bevel=0.03)])
        for name, points, triangles, material, moves_with, _ in drawn("moods"):
            self.things.append((put(name, points * SCALE, triangles, [material], degrees=40), moves_with))
        self.lit, machine = [], [plinth, *(thing for thing, _ in self.things)]
        to = 3.7, 0.0, 0.8
        if clear:
            world((0.95, 0.96, 0.98), (0.55, 0.56, 0.57), 0.55)
            floor(z * SCALE)
        else:
            world((0.012, 0.013, 0.016))
            room = bowl(DARK, z * SCALE)
            group(spot((-6, 8, 14), (-38, 32, -5), 62, 60000, SKY, 6)).objects.link(room)   # a glow behind the head
        for lamp, eyes_too in (
                (area((12, -2, 6), to, 3, 1900, WARM), True), (area((8, 10, 3), to, 4, 700, WARM), False),
                (area((-5, -9, 5), to, 3, 3000, COLD), False), (area((-6, 9, 6), to, 3, 3000, COLD), False),
                (area((2, 0, 12), to, 5, 500), False), (area((9, -10, 0), to, 4, 260, WARM), False)):
            lit = group(lamp)
            for thing in machine:
                lit.objects.link(thing)
            self.lit.append((lit, eyes_too))
        camera((17.0, -9.6, 2.4), (3.55, -0.12, 0.72), 118)

    def show(self, k):
        from mathutils import Matrix

        for thing in self.changing:
            studio.bpy.data.meshes.remove(thing.data)
        self.changing = []
        for thing, moves_with in self.things:
            way = self.ways[f"way of {moves_with}"][k].astype(float)
            way[:, 3] *= SCALE
            thing.matrix_world = Matrix([*way.tolist(), (0, 0, 0, 1)])
        skull = self.ways["way of neck_roll"][k]
        for name in (n.removesuffix(" points") for n in self.ways.files if n.endswith("spring points")):
            self.add(name, self.ways[f"{name} points"][k], self.ways[f"{name} triangles"], "spring")
        for side in "left", "right":
            for what in EYE:
                points = self.ways[f"{side} {what} points {k}"]
                triangles = self.ways[f"{side} {what} triangles {k}"]
                self.add(f"{side} {what}", points @ skull[:, :3].T + skull[:, 3], triangles, what)

    def add(self, name, points, triangles, material):
        thing = put(name, points * SCALE, triangles, [material], degrees=40)
        self.changing.append(thing)
        for lit, eyes_too in self.lit:
            if eyes_too or material not in EYE:
                lit.objects.link(thing)


    def stays_inside(self, count):
        """Stops if a part comes so near to the edge of BOX in one of the frames that the film would cut it off."""
        scene = studio.bpy.context.scene
        studio.bpy.context.view_layer.update()
        wide, eye = scene.render.resolution_x / scene.render.resolution_y, scene.camera
        zoom, view = eye.data.lens / eye.data.sensor_width, np.array(eye.matrix_world.inverted())[:3]
        soft = np.array((self.SOFT, self.SOFT * wide))
        parts = [(thing, places(thing), moves_with) for thing, moves_with in self.things if moves_with != "port"]
        for k in range(count):
            for thing, points, moves_with in parts:
                way = self.ways[f"way of {moves_with}"][k]
                seen = (points @ way[:, :3].T + way[:, 3] * SCALE) @ view[:, :3].T + view[:, 3]
                at = 0.5 + zoom * seen[:, :2] / -seen[:, 2:] * (1, -wide)
                low, high = at.min(0), at.max(0)
                if (low < np.array(self.BOX[:2]) + soft).any() or (high > np.array(self.BOX[2:]) - soft).any():
                    raise SystemExit(f"Frame {k}: {thing.name} reaches from {low.round(3)} to {high.round(3)}. "
                                     f"That is too near to the edge of BOX = {self.BOX}")


def places(thing):
    """The points of a thing's net."""
    points = np.empty(3 * len(thing.data.vertices), np.float32)
    thing.data.vertices.foreach_get("co", points)
    return points.reshape(-1, 3).astype(float)


def mood(o):
    """The head in one mood of the film, in the middle of the time that it lasts."""
    begin = -timetable.LATER
    for name, neck, face, stay, _ in timetable.MOODS:
        begin += max(neck + timetable.LATER, face) if name != timetable.MOODS[0][0] else timetable.LATER
        if name == o.view:
            Moods(o.clear).show(timetable.frames()[1][round((begin + 0.4 * stay) * timetable.RATE)])
            return
        begin += stay
    raise SystemExit(f"There is no mood {o.view!r}: " + ", ".join(m[0] for m in timetable.MOODS))


def moods(o):
    """Every frame that differs from the others."""
    scene, count = Moods(o.clear), len(timetable.frames()[0])
    scene.stays_inside(count)
    frame_by_frame(o.out, scene.BOX, count, lambda k: scene.show(max(k, 0)))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=("becoming", "film", "leg", "head", "rig", "mood", "moods"))
    p.add_argument("out")
    p.add_argument("--view", default="")
    p.add_argument("--clear", action="store_true", help="no background")
    p.add_argument("--size", default="")
    p.add_argument("--samples", type=int, default=64)
    p.add_argument("--threads", type=int, default=0)
    p.add_argument("--frames", type=int, default=60)
    o = p.parse_args()
    o.view = o.view or {"leg": "whole", "mood": "curious"}.get(o.what, "side")
    size = o.size or {"leg": "1600x2000", "head": "2100x1540", "film": "1280x640", "mood": "2400x1350",
                      "moods": "1280x720"}.get(o.what, "2400x1200")
    studio.fresh(tuple(map(int, size.split("x"))), o.samples, o.threads, o.clear)
    {"becoming": becoming, "film": film, "leg": leg, "head": head, "rig": rig, "mood": mood,
     "moods": moods}[o.what](o)
    if o.what not in ("film", "moods"):
        studio.shoot(o.out)
