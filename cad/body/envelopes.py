# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""STEP files of body, head and tail as placeholders: outlines from the training model, reserved room, ports, axes.

    python -m cad.body.envelopes            writes cad/body, cad/head and cad/tail/envelope.step (about 20 seconds)

They are there to design against, not to be made: open one in your CAD program and draw your head, tail or chassis
around it. So they stay out of machine/ and print/. All three share the chassis frame of robot.yaml in millimeters:
opened together, they stand where they belong. The name plate is the one real part: name_plate.stl can be printed.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

from cad.body import room
from cad.common.credit import AUTHOR, CREDIT, LICENSE, ORGANIZATION, SOURCE
from cad.common.marking import engrave_credit, text_width
from cad.common.part import Part

E = room.E
HOLE, OPENING, PLACES = E["ports"]["hole"], E["ports"]["opening"], E["ports"]["places"]
OUT = {"body": room.HERE, "head": room.FILES["head"].parent, "tail": room.FILES["tail"].parent}
WALL = 3.0                              # of the body shell, assumed
COLORS = {"skin": (0.62, 0.72, 0.55, 0.35), "port": (0.45, 0.50, 0.56, 1.0), "keep": (0.20, 0.50, 0.85, 0.35),
          "mark": (0.90, 0.88, 0.80, 1.0), "axis": (0.85, 0.15, 0.10, 1.0)}
Item = tuple[str, cq.Shape, str]        # name, shape, color


# --- shapes -----------------------------------------------------------------------------------------------------------

def block(spec: list[list[float]]) -> cq.Shape:
    low, high = zip(*spec)
    return cq.Solid.makeBox(*(b - a for a, b in zip(low, high)), cq.Vector(*low))


def solid_of(piece: dict) -> cq.Shape:
    """A piece of shapes.json as a solid with flat faces."""
    if "half_axes" in piece:
        (a, b, c), (x, y, z) = piece["half_axes"], piece["center"]
        ball = cq.Solid.makeSphere(1.0, cq.Vector(), cq.Vector(0, 0, 1), -90, 90, 360)
        return ball.transformGeometry(cq.Matrix([[a, 0, 0, x], [0, b, 0, y], [0, 0, c, z]]))
    corners = [cq.Vector(*p) for p in piece["points"]]
    faces = [cq.Face.makeFromWires(cq.Wire.makePolygon([corners[i] for i in f], close=True)) for f in piece["faces"]]
    return cq.Solid.makeSolid(cq.Shell.makeShell(faces)).clean()


def _pieces(where: str) -> dict[str, dict]:
    return json.loads(room.FILES[where].read_text())["pieces"]


def _arc(points: list[list[float]], out: float) -> list[tuple[float, float]]:
    """The line of a rib moved outward by `out`."""
    p = np.array(points)
    along = np.diff(p, axis=0)
    normal = np.stack([-along[:, 1], along[:, 0]], 1) / np.linalg.norm(along, axis=1)[:, None]
    corner = np.vstack([normal[:1], normal[:-1] + normal[1:], normal[-1:]])
    corner /= np.linalg.norm(corner, axis=1)[:, None]
    stretch = np.r_[1.0, 1 / np.einsum("ij,ij->i", corner[1:-1], normal[1:]), 1.0]
    return [tuple(q) for q in p + out * (corner * stretch[:, None])]


def shell() -> cq.Shape:
    """The body's skin over the ribs of the training model, open below, with holes for bay and stop button."""
    ribs, r = room.ribs(), 4.8                                  # half the thickness of a rib in the model

    def loft(out: float, down: float) -> cq.Shape:
        wires = []
        for x, points in ribs.items():
            arc = _arc(points, out)
            arc = [(arc[0][0], arc[0][1] - down), *arc, (arc[-1][0], arc[-1][1] - down)] if down else arc
            wires.append(cq.Wire.makePolygon([cq.Vector(x, y, z) for y, z in arc], close=True))
        return cq.Solid.makeLoft(wires, True)
    skin = loft(r, 0.0).cut(loft(r - WALL, 20.0))
    (bx, by, _), (sx, sy, _) = (room.ROOM[n]["box"] for n in ("back_bay", "stop_button"))
    return skin.cut(block([bx, by, [40, 140]]), block([sx, sy, [40, 140]]))


NAME_PLATE = {"x": 46.0, "top": 95.0, "thick": 6.0, "edge": 4.0, "letters": 3.0}     # on the back, before the neck


def name_plate(engraved: bool = True) -> Part:
    """A flat plate on the robot's back. The credit stands on it, where everybody sees it."""
    n = NAME_PLATE
    wide, high = text_width("github.com/mesozoic-labs", n["letters"]), 8.2 * n["letters"]
    size = wide + 2 * n["edge"], high + 2 * n["edge"], n["thick"]
    solid = cq.Workplane("XY").box(*size, centered=(False, True, False))
    part = Part("PLACEHOLDER", "Name plate on the back", solid.edges("|Z").fillet(3).translate(
        (n["x"], 0, n["top"] - n["thick"])), material="PA12 nylon (MJF)", process="print")
    if engraved:
        engrave_credit(part, (n["x"] + n["edge"], -high / 2, n["top"]), size=n["letters"])
    return part


def _frame(place: str) -> cq.Plane:
    """The face of a port: origin in its middle, z away from the robot, x along the 50 mm side of the holes."""
    port = PLACES[place]
    up = port["normal"]
    return cq.Plane(origin=tuple(port["at"]), xDir=(1, 0, 0) if up[2] else (0, 0, 1), normal=tuple(up))


def _cut_pattern(shape: cq.Shape, place: str, d: float, deep: float, side: int) -> cq.Shape:
    """Four holes and the opening for the plugs. side: -1 cuts into the robot, 1 into the module."""
    face = cq.Workplane(_frame(place))
    holes = face.rect(HOLE["along"], HOLE["across"], forConstruction=True).vertices().circle(d / 2).extrude(side * deep)
    middle = face.rect(OPENING["along"], OPENING["across"]).extrude(side * deep).edges(
        "|X" if PLACES[place]["normal"][0] else "|Z").fillet(OPENING["corner"])
    return shape.cut(*holes.vals(), middle.val())


def port(place: str) -> cq.Shape:
    """The plate of the chassis: four M5 threads, drawn at their core diameter of 4.2 mm, right through."""
    spec = room.ROOM[PLACES[place]["room"]]["box"]
    return _cut_pattern(block(spec), place, 4.2, 20.0, -1)


def foot(name: str, place: str) -> cq.Shape:
    """The room for a module's foot, with the clearance holes that match the port."""
    return _cut_pattern(block(room.ROOM[name]["box"]), place, 5.5, 60.0, 1)


def axis(joint: str, half: float) -> cq.Shape:
    j = E["joints"][joint]
    at, along = cq.Vector(*j["at"]), cq.Vector(*j["axis"])
    return cq.Solid.makeCylinder(1.0, 2 * half, at - along * half, along)


# --- the three files --------------------------------------------------------------------------------------------------

def body() -> list[Item]:
    items: list[Item] = [("body shell", shell(), "skin"),
                         ("name plate, engraved in name_plate.stl", name_plate(False).solid.val(), "mark")]
    items += [(f"port {place}", port(place), "port") for place in PLACES]
    ports = {p["room"] for p in PLACES.values()}
    in_others = {"neck_base", "neck_column", "neck_pivot", "tail_base", "tail_servo", "tail_pivot"}   # head and tail
    skip = ports | in_others
    items += [(f"keep free: {n}", block(r["box"]), "keep") for n, r in room.ROOM.items()
              if r["with"] == "trunk" and n not in skip]
    return items


def head() -> list[Item]:
    hole = block(room.ROOM["neck_opening"]["box"])
    items: list[Item] = []
    for name, piece in _pieces("head").items():
        shape = solid_of(piece)
        items.append((name, shape.cut(hole) if name in ("skull", "frill") else shape, "skin"))
    items += [("keep free: neck_base", foot("neck_base", "neck"), "keep")]
    items += [(f"keep free: {n}", block(room.ROOM[n]["box"]), "keep") for n in ("neck_column", "neck_pivot")]
    items += [(f"axis {j}", axis(j, half), "axis") for j, half in (
        ("neck_pitch", 90), ("neck_yaw", 80), ("neck_roll", 130), ("jaw", 90), ("left_lid", 25), ("right_lid", 25),
        ("left_brow", 25), ("right_brow", 25))]
    for name, m in E["mass"]["neck_port"].items():
        ball = cq.Solid.makeSphere(4.0, cq.Vector(), cq.Vector(0, 0, 1), -90, 90, 360).translate(cq.Vector(*m["at"]))
        items.append((f"center of mass of the head {name.replace('_', ' ')}, {m['kg']:g} kg", ball, "axis"))
    return items


def tail() -> list[Item]:
    skin = solid_of(_pieces("tail")["tail"]).cut(block(room.ROOM["tail_opening"]["box"]))
    items: list[Item] = [("tail", skin, "skin"),
                         ("keep free: tail_base", foot("tail_base", "tail"), "keep")]
    items += [(f"keep free: {n}", block(room.ROOM[n]["box"]), "keep") for n in ("tail_servo", "tail_pivot")]
    return items + [(f"axis {j}", axis(j, 70), "axis") for j in ("tail_yaw", "tail_pitch")]


FILES = {"body": body, "head": head, "tail": tail}
VERSION = 3                             # count up when this program draws something differently


def made_from() -> str:
    """A fingerprint of all numbers behind the three files. test_placeholders.py compares it with the files."""
    text = json.dumps([VERSION, E["room"], E["ports"]["hole"], E["ports"]["opening"], PLACES, E["mass"]["neck_port"],
                       {n: [j["at"], j["axis"]] for n, j in E["joints"].items()},
                       [json.loads(f.read_text()) for f in room.FILES.values()]], sort_keys=True)
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def write(name: str, items: list[Item]) -> Path:
    path = OUT[name] / "envelope.step"
    assembly = cq.Assembly(name=f"placeholder {name}")
    for label, shape, color in items:
        assembly.add(shape, name=label, color=cq.Color(*COLORS[color]))
    assembly.export(str(path))

    def quoted(words: str) -> str:
        return "'" + words.encode("ascii", "replace").decode().replace("'", "''") + "'"
    header = (f"FILE_DESCRIPTION(({quoted(CREDIT)},\n  {quoted(SOURCE)},\n  {quoted('License ' + LICENSE)},\n"
              f"  {quoted('Placeholder, not a design. Made from ' + made_from())}),'2;1');\n"
              f"FILE_NAME({quoted('placeholder ' + name)},'2026-01-01T00:00:00',\n  ({quoted(AUTHOR)}),"
              f"({quoted(ORGANIZATION)}),'Open CASCADE','CadQuery','');\n")     # a fixed date: no false changes in git
    text, changed = re.subn(r"FILE_DESCRIPTION\(.*?(?=FILE_SCHEMA)", lambda _: header, path.read_text(), count=1,
                            flags=re.S)
    if changed != 1:
        raise RuntimeError(f"{path}: the STEP writer has changed, the credit could not be put in")
    path.write_text(text)
    return path


def up_to_date(name: str) -> bool:
    path = OUT[name] / "envelope.step"
    return path.exists() and made_from() in path.read_text()[:2000]


def main() -> None:
    if all(up_to_date(name) for name in FILES) and "--force" not in sys.argv:
        print("All three files are up to date.")            # writing them again would only shuffle the colors inside
        return
    for name, make in FILES.items():
        items = make()
        bad = [label for label, shape, _ in items if not shape.isValid() or shape.Volume() <= 0]
        if bad:
            raise SystemExit(f"{name}: not a good solid: {', '.join(bad)}")
        path = write(name, items)
        print(f"{path.relative_to(room.HERE.parents[1])}: {len(items)} solids, {path.stat().st_size // 1024} kB")
    path = room.HERE / "name_plate.stl"                                                    # flat on the print bed
    plate = name_plate().solid.translate((-NAME_PLATE["x"], 0, NAME_PLATE["thick"] - NAME_PLATE["top"]))
    cq.exporters.export(plate, str(path), tolerance=0.05, angularTolerance=0.8)
    path.write_bytes(f"{CREDIT} {LICENSE}".encode()[:80].ljust(80, b" ") + path.read_bytes()[80:])
    print(f"{path.relative_to(room.HERE.parents[1])}: {path.stat().st_size // 1024} kB")


if __name__ == "__main__":
    main()
