# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Where a face is screwed on, and what moves how. These places stay when the skeleton changes; whoever designs another
face starts here.

    python -m cad.head.mounts           prints both tables of cad/head/INTERFACE.md

What a face must leave free stands in cad/head/room, made by cad/head/sweep.py.

Points and directions are in the robot's frame, all joints at zero, for the left side and the middle. Every pad has a metal
nut inside. The face is not needed for the skeleton to work.
"""

from __future__ import annotations

from typing import NamedTuple

import numpy as np

from cad.common.part import Vec

from . import jaw, layout as L, skull

FRILL_DRIVE = ((285.8, 70.0, 163.3), 126.0, (34.0, 26.0, 20.0))     # middle on the left, way of the long side from x to z, size


class Mount(NamedTuple):
    name: str
    group: str              # what it moves with: neck_roll is the skull, trunk stands still
    at: Vec                 # middle of the pad's face
    out: Vec                # where the pad looks: the face lies on that side
    thread: str
    nut: float              # from the pad's face to the far side of the nut: a screw should reach at least that deep
    most: float             # and never deeper than this
    pad: str                # size of the flat place


def _pair(name: str, group: str, at: Vec, out: Vec, *rest) -> list[Mount]:
    """The pad on the left and its mirror image on the right."""
    return [Mount(f"{side} {name}", group, (at[0], s * at[1], at[2]), (out[0], s * out[1], out[2]), *rest) for side, s in (("left", 1), ("right", -1))]


def mounts() -> list[Mount]:
    front, (x_ear, z_ear) = skull.FRONT_X[1], skull.FRILL_PIVOT
    out: list[Mount] = []
    for y, z in skull.FRONT_PADS:
        out += _pair(f"snout {'lower' if z < 70 else 'upper'}", "neck_roll", (front, y, z), (1, 0, 0), "M3", 6.2, 7.5, "plate 38 × 42")
    x, y = skull.TOP_PADS
    out += _pair("roof", "neck_roll", (x, y, skull.ROOF[1]), (0, 0, 1), "M3", 6.4, 9.0, "10 × 7")
    x, z = skull.TRAY_PAD
    out += _pair("side", "neck_roll", (x, skull.TRAY_PAD_Y, z), (0, 1, 0), "M3", 5.0, 6.4, "Ø10")
    out += _pair("cheek", "neck_roll", skull.BEAM_PAD, skull.BEAM_OUT, "M3", 6.0, 8.0, "15 high, 25 long")
    y = skull.FRILL_Y[1]
    for q, (x, z) in enumerate(skull.FRILL_SCREWS, 1):
        out += _pair(f"frill {q}", "neck_roll", (x, y, z), (0, 1, 0), "M4", 5.8, 8.0, "Ø12")
    out += _pair("frill boss", "neck_roll", (x_ear, y, z_ear), (0, 1, 0), f"bore {skull.FRILL_BORE:g}", 0.0, y - skull.FRILL_Y[0], "Ø27")
    for q, (x, y) in enumerate(jaw.SKIN_PADS, 1):
        out += _pair(f"chin {q}", "jaw", (x, y, jaw.PAD_Z), (0, 0, -1), "M3", 5.4, 9.0, "Ø10")
    return out


def number(q: float) -> str:
    return "0" if abs(q) < 0.0005 else f"{q:.3f}".rstrip("0").rstrip(".")


def axes_table() -> str:
    """Every joint: a point on its axis, the direction of positive turning by the right-hand rule, range and stops."""
    text = {"neck_pitch": "nose down", "neck_yaw": "to its left", "neck_roll": "tips to its right", "jaw": "opens", "left_lid": "closes",
            "right_lid": "closes", "left_brow": "front end up", "right_brow": "front end up"}
    limits = {"jaw": (L.JAW_RANGE, L.JAW_STOP), "left_lid": (L.LID_RANGE, L.LID_STOP), "right_lid": (L.LID_RANGE, L.LID_STOP),
              "left_brow": (L.BROW_RANGE, L.BROW_STOP), "right_brow": (L.BROW_RANGE, L.BROW_STOP)}
    rows = ["| Joint, and name of the group that it moves | Turns against | Point on its axis, x, y, z | Axis | Range | Hard stops | Positive |",
            "| --- | --- | --- | --- | --- | --- | --- |"]
    for name in L.POSE:
        at, axis, parent = L.CHAIN[name]
        lim, stop = limits.get(name) or (L.RANGE[name], L.STOP[name])
        axis = np.array(axis, float) / np.linalg.norm(axis)
        rows.append(f"| `{name}` | `{parent}` | {', '.join(f'{q:.1f}'.replace('.0', '') for q in at)} | {', '.join(map(number, axis))} | "
                    f"{lim[0]:g}° to {lim[1]:g}° | {stop[0]:g}°, {stop[1]:g}° | {text[name]} |")
    return "\n".join(rows)


def table() -> str:
    rows = ["| Pad (left; the right one is its mirror image) | Moves with | Middle of its face, x, y, z | Looks to | Holds | Screw reaches in |",
            "| --- | --- | --- | --- | --- | --- |"]
    for m in mounts():
        if m.name.startswith("left"):
            deep = f"up to {m.most:g}" if not m.nut else f"{m.nut:g} to {m.most:g}"
            rows.append(f"| {m.name[5:]} | `{m.group}` | {', '.join(map(number, m.at))} | {', '.join(map(number, m.out))} | {m.thread} | {deep} |")
    return "\n".join(rows)


if __name__ == "__main__":
    print(axes_table(), table(), sep="\n\n")
