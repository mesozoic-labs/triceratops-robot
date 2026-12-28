# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""export.py: parts of the robot as nets of triangles, for the studio.

    python docs/studio/export.py leg head moods rig        in the environment of the CAD programs (cad/README.md)

Writes docs/studio/build/NAME.npz and NAME.json, about a minute for each. Units: millimeters. The leg stands in its own
frame, its pitch axis at zero, all joints at zero. The head stands in the frame of the robot and looks a little down.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from cad.common.drives import Drive                                                 # noqa: E402
from cad.common.fasteners import Screw                                              # noqa: E402
from cad.common.part import Part                                                    # noqa: E402

BOUGHT = {"SHAFT": "steel", "IR-": "steel", "ISO8734": "steel", "NTC": "steel", "BUSH": "bronze", "DIN2098": "spring",
          "ISO4029": "screw", "PU-ROD": "urethane", "XT30": "plug", "WAGO": "clamp"}
CABLES = {"#1f1f1f": "cable black", "#7fa6c9": "cable blue", "#b3261e": "cable red"}
PAINT = {"cut": "anodized", "bought": "steel", "#2c6e49": "board", "#8d2f2f": "spring", "#331708": "eye",
         "#ed851a": "iris", "#141010": "pupil", "#ffffff": "highlight"}
LOOK = {"neck_pitch": 14.0, "left_lid": 26.0, "right_lid": 26.0, "left_brow": 10.0, "right_brow": 10.0}   # degrees


def made(part):
    """How a part that is made for the robot looks."""
    if "alumin" in part.material.lower():
        return "machined" if "as machined" in part.finish else "anodized"
    return "tpu" if "TPU" in part.material else "sole" if "Polyurethane" in part.material else "nylon"


def own_frame(points, loc):
    t = loc.wrapped.Transformation()
    m = np.array([[t.Value(i, j) for j in (1, 2, 3, 4)] for i in (1, 2, 3)])
    return (points - m[:, 3]) @ m[:, :3]


def leg():
    from cad.leg.pictures import whole

    scene = whole()
    for item in scene.items:
        points, triangles = item.shape.tessellate(0.06, 0.13)
        points, own = np.array([p.toTuple() for p in points]), None
        number = getattr(item.thing, "id", "") or item.name
        if isinstance(item.thing, Drive):
            what, own = "drive", own_frame(points, item.loc)                    # to tell the output from the housing
        elif isinstance(item.thing, Screw):
            what = "screw"
        elif isinstance(item.thing, Part):
            what = made(item.thing)
        else:
            what = next((BOUGHT[k] for k in BOUGHT if number.startswith(k)), None)
            what = what or CABLES.get(scene.colors.get(item.name), "plastic")
        yield item.name, item.group, what, points, triangles, own


def head():
    from cad.head import model
    from cad.head.pictures import Scene

    items = {i.name: i for i in model.head().items}
    for name, (net, paint, _) in Scene().show("head", LOOK, eyes="normal").nets.items():
        item = items.get(name)
        thing = getattr(item, "thing", None)
        what = made(thing) if isinstance(thing, Part) else "drive" if "servo" in name else PAINT.get(paint, paint)
        yield name, getattr(item, "group", "spring"), what, net.points, net.triangles, None


def head_board(points):
    """The head's circuit board with its controller, where the plain block with the net `points` stands for it."""
    import boards

    low, high = points.min(0), points.max(0)
    nets, places = boards.board(HERE.parents[1] / "electrical/head/TR-H-703.kicad_pcb")
    (x, y, _), (_, other, _) = places["X1"], places["X2"]
    for more in nets, boards.pico(x - 24.13, (y + other) / 2, boards.THICK + 8.5 + 2.54):
        for color, (net, triangles) in more.items():
            yield color, net + ((low[0] + high[0]) / 2, 0, low[2]), triangles


def moods():
    """The head for its film: every part once, with all joints at zero, and how each group of parts moves in each frame.
    Springs and eyes change their shape, so they come once for each frame. pictures.py puts all that together."""
    import boards
    from cad.head import layout, model
    from cad.head.check import SPRINGS
    from cad.head.pictures import ball_cap, coil, color
    from moods import frames

    different, _ = frames()
    items = [item for item in model.head().items if item.group not in SPRINGS and not item.name.endswith("lens")]
    for item in items:
        points, triangles = item.shape.tessellate(0.06, 0.13)
        points = np.array([p.toTuple() for p in points])
        if item.name == "head board" and boards.there():
            for what, points, triangles in head_board(points):
                yield f"{item.name} {what}", item.group, what, points, triangles, None
            continue
        what = made(item.thing) if isinstance(item.thing, Part) else "drive" if "servo" in item.name else color(item)
        yield item.name, item.group, PAINT.get(what, what), points, triangles, None
    ways = {f"way of {group}": np.array([layout.where(group, pose)[:3] for pose in different])
            for group in dict.fromkeys(item.group for item in items)}
    for name in SPRINGS:
        coils = [coil(name, pose) for pose in different]
        ways |= {f"{name} points": np.array([c.points for c in coils]), f"{name} triangles": coils[0].triangles}
    radius, out = layout.LENS_D / 2, layout.EYE_N
    for k, pose in enumerate(different):
        for side, s in ("left", 1), ("right", -1):
            forward, up = np.radians(12 - s * 0.45 * pose["look_left"]), np.radians(0.6 * pose["look_up"])
            way = np.cos(up) * (np.cos(forward) * out + np.sin(forward) * layout.EYE_U) + np.sin(up) * layout.EYE_V
            for n, (what, axis, wide) in enumerate((("eye", out, 88), ("iris", way, 52), ("pupil", way, pose["pupil"]),
                                                    ("highlight", out + 0.42 * layout.EYE_V + 0.28 * layout.EYE_U, 6))):
                cap = ball_cap(layout.EYE_C, axis, radius + 0.05 + 0.07 * n, wide, out)
                ways |= {f"{side} {what} points {k}": cap.points * (1, s, 1),
                         f"{side} {what} triangles {k}": cap.triangles}
    np.savez_compressed(HERE / "build/moods ways.npz", **{k: np.asarray(v, np.int32 if "triangles" in k else np.float32)
                                                          for k, v in ways.items()})


RIG = {"PROFILE": "anodized", "BRACKET": "anodized", "SHEET-PC": "sheet", "INSULATOR": "insulator", "LOADCELL": "cell",
       "ROD-END": "steel", "reference: stop button box": "yellow", "reference: stop button": "red",
       "reference: tape": "yellow"}


def rig():
    """The motor rig in setup A: the arm presses on the load cell."""
    from cad.rig import model

    for item in model.setup("A", "X4").items:
        points, triangles = item.shape.tessellate(0.06, 0.13)
        points, own = np.array([p.toTuple() for p in points]), None
        number = getattr(item.thing, "id", "") or item.name
        if isinstance(item.thing, Drive):
            what, own = "drive", own_frame(points, item.loc)
        elif isinstance(item.thing, Screw):
            what = "screw"
        elif isinstance(item.thing, Part):
            what = "wood" if "wood" in item.thing.material else "black" if item.name == "plate" else "machined"
        else:
            what = next((RIG[k] for k in RIG if number.startswith(k)), "steel")
        yield item.name, "", what, points, triangles, own


def write(name, parts):
    arrays, index = {}, []
    for n, (part, group, material, points, triangles, own) in enumerate(parts):
        arrays |= {f"p{n}": np.asarray(points, np.float32), f"t{n}": np.asarray(triangles, np.int32)}
        if own is not None:
            arrays[f"l{n}"] = np.asarray(own, np.float32)
        index.append({"name": part, "group": group, "material": material})
    (HERE / "build").mkdir(exist_ok=True)
    np.savez_compressed(HERE / f"build/{name}.npz", **arrays)
    (HERE / f"build/{name}.json").write_text(json.dumps(index))
    print(f"{name}: {len(index)} parts,", sum(len(a) for k, a in arrays.items() if k[0] == "t"), "triangles,",
          sorted({part["material"] for part in index}))


if __name__ == "__main__":
    for name in sys.argv[1:] or sys.exit(__doc__):
        write(name, {"leg": leg, "head": head, "moods": moods, "rig": rig}[name]())
