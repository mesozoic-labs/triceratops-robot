# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Bought parts that only the leg uses. Screws, dowels and bearings come from cad/common/fasteners.py.

Where a size is not confirmed by the maker's own table, the comment says so. The checks leave room for it.
"""

from __future__ import annotations

from dataclasses import replace
from functools import lru_cache

import cadquery as cq

from cad.common.fasteners import Bought
from cad.common.part import Feature

from . import model as M
from .shapes import box, join, ring


@lru_cache
def stop_rod(length: float) -> Bought:
    """A piece of urethane rod for a stop, along z from z = 0."""
    return Bought(
        f"PU-ROD-D{M.STOP_D:g}-95A",
        f"Polyurethane rod, {M.STOP_D:g} mm, 90 to 95 Shore A, a piece {length:g} mm long, cut with a sharp knife",
        ring(M.STOP_D, 0, (0, length)))


WHOLE_ROD = (
    stop_rod(1.0).id,
    f"Polyurethane rod, {M.STOP_D:g} mm, 90 to 95 Shore A, 150 mm or longer: enough for all six stops of a leg")


@lru_cache
def thrust_washer() -> Bought:
    """Plastic washer beside the lower link, on the knee's pin, centered on the origin. Two of them on each side."""
    inside, outside, t = M.WASHER
    return Bought(f"THRUST-{inside:g}x{outside:g}x{t:g}-PLASTIC",
                  f"Thrust washer {inside:g} × {outside:g} × {t:g} mm of bearing plastic (igus GTM-0818-015 or alike)",
                  ring(outside, inside, (-t / 2, t / 2)))


@lru_cache
def bushing(size: tuple[float, float, float] = M.BUSH) -> Bought:
    """Lined plain bushing, centered on the origin."""
    inside, outside, long = size
    return Bought(
        f"BUSH-PTFE-{inside:g}x{outside:g}x{long:g}",
        f"PTFE composite plain bushing {inside:g} × {outside:g} × {long:g} mm, steel or bronze back, static limit "
        f"250 N/mm² (ISO 3547: SKF PCM {inside:02.0f}{outside:02.0f}{long:02.0f} E or the same size of another maker)",
        ring(outside, inside, (-long / 2, long / 2)))


def spare(size: tuple[float, float, float] = M.BUSH) -> Bought:
    """One bushing more than the leg holds, to choose from: pin and bushing can come out too tight or too loose."""
    needed = bushing(size)
    return replace(needed, text=f"The spare one: {needed.text}")


@lru_cache
def axle_ring() -> Bought:
    """The stub axle opposite a drive, along z from z = 0. A screw goes through it."""
    inside, outside, long = M.AXLE
    return Bought(f"IR-{inside:g}x{outside:g}x{long:g}",
                  f"Inner ring for needle roller bearings {inside:g} × {outside:g} × {long:g} mm, hardened and ground "
                  f"(INA or SKF IR {inside:g}X{outside:g}X{long:g}, NTN 1R{inside:g}X{outside:g}X{long:g})",
                  ring(outside, inside, (0, long)).edges().chamfer(0.3),
                  (Feature("hole", (0.0, 0.0, long), (0.0, 0.0, -1.0), inside, long, True, tag="clamp"),))


@lru_cache
def shaft_pin(d: float, length: float) -> Bought:
    """A piece of hardened and ground shaft, centered on the origin, along z."""
    return Bought(f"SHAFT-HARD-{d:g}H6x{length:g}",
                  f"Hardened and ground steel shaft {d:g} mm h6, cut to {length:g} ±0.2 mm, both ends chamfered",
                  ring(d, 0, (-length / 2, length / 2)).edges().chamfer(0.5))


@lru_cache
def set_screw(size: str, length: float) -> Bought:
    """Screw without a head, centered on the origin, along z: it presses on a pin."""
    return Bought(f"ISO4029-{size}x{length:g}-45H", f"Set screw {size} × {length:g} with cup point, hex socket",
                  ring(float(size[1:]) - 0.6, 0, (-length / 2, length / 2)))    # thinner: its thread cuts into metal


@lru_cache
def ankle_spring(length: float = M.SPRING_LONG) -> Bought:
    """Compression spring standing on z = 0, drawn as rings at the length it has in the leg."""
    s = M.SPRING
    turns = s["active"] + 2
    step = (length - s["wire"]) / (turns - 1)
    heights = [*(n * step for n in range(int(turns))), length - s["wire"]]
    rings = [cq.Workplane(obj=cq.Solid.makeTorus(s["mean_d"] / 2, s["wire"] / 2, cq.Vector(0, 0, s["wire"] / 2 + z)))
             for z in heights]
    return Bought(
        f"DIN2098-{s['wire']:g}x{s['mean_d']:g}x{s['free']:g}",
        f"Compression spring, wire {s['wire']:g} mm, mean diameter {s['mean_d']:g} mm, {s['active']:g} active coils, "
        f"free length {s['free']:g} mm, {s['rate']:g} N/mm (DIN 2098)", join(*rings))


@lru_cache
def zero_pin() -> Bought:
    """6 mm h6 ground rod, along z from z = 0."""
    return Bought("ROD-GROUND-6H6x100",
                  "Ground steel rod 6 mm h6, 100 mm long, both ends chamfered (silver steel or a loose-fit gauge pin)",
                  ring(6.0, 0, (0, 100.0)))


def small(id_: str, text: str) -> Bought:
    """Something that no model shows."""
    return Bought(id_, text, ring(1.0, 0, (0, 1.0)))


# What the steps need besides parts and screws: step, quantity, what
EXTRA = (
    ("link", 1, small("RETAINER-STRONG", "Retaining compound for shafts, strong kind, smallest bottle")),
    ("link", 1, small("THREADLOCK-MEDIUM",
                      "Threadlocker, medium strength (undone with hand tools), smallest bottle")),
    ("link", 1, spare(M.ROD_BUSH)),
    ("foot", 1, spare(M.ANKLE_BUSH)),
    ("foot", 2, small("CABLE-TIE-2.5x150", "Cable tie, 2.5 mm wide, 150 mm or longer")),
    ("foot", 1, small("GLUE-CYANOACRYLATE", "Superglue, smallest tube")),
    ("knee drive", 1, spare()),
    ("stops", 1, small("THERMAL-PASTE", "Thermal paste without metal, smallest tube")),
    ("close thigh", 2, small("DIN988-8x14x0.1", "Shim ring 8 × 14 × 0.1 mm, DIN 988")),
    ("close thigh", 1, small("DIN988-8x14x0.2", "Shim ring 8 × 14 × 0.2 mm, DIN 988")),
    ("guards", 1, small("CABLE-TIE-4.8x300", "Cable tie, 4.8 mm wide, 300 mm long")),
    ("bulkhead", 1, spare(M.AXLE_BUSH)),
    ("cables", 15, small("CABLE-TIE-2.5x150", "Cable tie, 2.5 mm wide, 150 mm or longer")),
    ("covers", 1, small("HOOK-LOOP-20x300", "Hook-and-loop tape, 20 mm wide, self-adhesive, 300 mm of both sides")),
    ("zero", 3, zero_pin()))


# --- parts of the harness ---------------------------------------------------------------------------------------------
# They are made and listed in electrical/, not here. The model shows them because they need room. Sizes are estimated:
# the drawings of the plugs could not be read, so the checks use the larger room of `Drive.plug_space`. Frame of plug
# and cover: x away from the drive, z = 0 at the middle of its connector.
ELECTRIC = ("XT30-2P2-F", "XT30-CAP", "NTC-10K-LUG", "WAGO-221-415", "LEG-HARNESS")


@lru_cache
def drive_plug() -> Bought:
    wires = cq.Workplane("YZ").workplane(offset=16.0).circle(3.6).extrude(16.0)
    return Bought("XT30-2P2-F", "Plug of a drive, with the start of its wires",
                  join(box((0, 16), (-9.5, 9.5), (-4, 4)), wires))


@lru_cache
def drive_cap() -> Bought:
    return Bought("XT30-CAP", "Cover on the free plug of a drive",
                  box((0, 9), (-10.5, 10.5), (-5, 5)).edges("|X").fillet(2.0))


@lru_cache
def thermistor() -> Bought:
    """Ring for an M3 screw on z = 0; the leads leave along x. Size as in the maker's sheet for the M3 type, read from a
    shop's text."""
    return Bought(
        "NTC-10K-LUG", "Thermistor on a ring lug",
        join(ring(5.5, 3.2, (0, 0.8)), box((2.2, 9.0), (-2.0, 2.0), (0, 0.8)),
             cq.Workplane("YZ").workplane(offset=9.0).center(0, 0.8).circle(0.8).extrude(12.0)))


@lru_cache
def lever_connector() -> Bought:
    """For five wires, 30 × 18.6 × 8.4 mm. The wires go in along x from x = 9.3. Size of the usual type, to be compared
    with the real one."""
    return Bought("WAGO-221-415", "Lever connector for 5 wires",
                  box((-9.3, 9.3), (-15, 15), (0, 8.4)).edges("|Z").fillet(1.0))


def cable(points, thick: float) -> Bought:
    """A piece of cable along a line of points. Every fourth one is enough for a curve; more of them make it wavy."""
    line = cq.Edge.makeSpline([cq.Vector(*map(float, q)) for q in (points if len(points) < 9 else points[::4])])
    start = cq.Plane(origin=line.startPoint(), normal=line.tangentAt(0))
    return Bought("LEG-HARNESS", "Harness of the leg",
                  cq.Workplane(start).circle(thick / 2).sweep(cq.Workplane(obj=cq.Wire.assembleEdges([line]))))
