# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Things that the leg's stand has to leave room for, in simple shapes: electronics box and stop buttons.

Everything that the stand is made of comes from cad/common/frame.py, fasteners.py and cad/rig/bought.py.
"""

from __future__ import annotations

from functools import lru_cache

import cadquery as cq

from cad.common.fasteners import Bought

BOX = (500.0, 200.0, 400.0)             # electronics box as it stands: wide, deep, high (electrical/bill.yaml)
BUTTON = (68.0, 53.0)                   # box of a stop button, side and height, from search results, not verified


def shown(name: str, shape: cq.Workplane) -> Bought:
    """Something that the stand has to leave room for. It is on no bill of the stand."""
    return Bought(f"reference: {name}", "", shape)


@lru_cache
def box(door: float = 0.0) -> Bought:
    """The electronics box, standing on z = 0, its door toward +y. door: degrees that it is open, 90 lies flat."""
    wide, deep, high = BOX
    body = cq.Workplane("XY").box(wide, deep - 15, high, centered=(True, False, False)).translate((0, -deep, 0))
    lid = cq.Workplane("XY").box(wide, 15, high, centered=(True, False, False)).translate((0, -15, 0))
    return shown("electronics box", body.union(lid.rotate((0, 0, 0), (1, 0, 0), -door)))


@lru_cache
def button() -> Bought:
    """A stop button in its box, on z = 0."""
    side, high = BUTTON
    shape = cq.Workplane("XY").rect(side, side).extrude(high).edges("|Z").fillet(6)
    stem = cq.Workplane("XY").workplane(offset=high).circle(12).extrude(24.5 - 13)
    head = cq.Workplane("XY").workplane(offset=high + 11.5).circle(20).extrude(14)
    return shown("stop button", shape.union(stem).union(head))
