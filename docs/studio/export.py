# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""export.py: parts of the robot as nets of triangles, for the studio.

    python docs/studio/export.py leg head        in the environment of the CAD programs (cad/README.md)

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
        write(name, {"leg": leg, "head": head}[name]())
