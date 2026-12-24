"""Bought parts that only the leg uses. Screws, dowels and bearings come from cad/common/fasteners.py.

Where a size is not confirmed by the maker's own table, the comment says so. The checks leave room for it.
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq

from cad.common.fasteners import Bought, bearing

from . import model as M
from .shapes import box, join, ring


@lru_cache
def rod_end(hand: str) -> Bought:
    """Female rod end M6. The ball's middle is the origin, its bore runs along z and the thread comes in along -x from
    x = 30."""
    e = M.END

    def shaft(d: float, start: float, long: float) -> cq.Workplane:
        return cq.Workplane("YZ").workplane(offset=start).circle(d / 2).extrude(long)
    solid = ring(e["head_d"], 0, (-e["head_t"] / 2, e["head_t"] / 2))
    solid = solid.union(ring(e["bore"] + 2.9, 0, (-e["ball"] / 2, e["ball"] / 2)))
    solid = solid.union(shaft(e["shank_d"], 8.5, e["h"] - 8.5))
    solid = solid.union(shaft(e["collar_d"], e["h"] - e["collar"], e["collar"]))
    solid = solid.cut(shaft(6.0, e["h"] - e["thread"], e["thread"] + 1)).cut(ring(e["bore"], 0, (-10, 10)))
    left = hand == "left"
    return Bought(
        "ROD-END-M6-FEMALE-LEFT" if left else "ROD-END-M6-FEMALE-RIGHT",
        f"Rod end, female M6 {hand}-hand thread, bore 6 mm, 30 mm from ball to end, static rating 8 kN or more "
        f"(DIN ISO 12240-4 series E: SKF {'SIL' if left else 'SI'} 6 E)", solid)


@lru_cache
def jam_nut(hand: str) -> Bought:
    """Thin nut ISO 4035 on z = 0, upward."""
    solid = cq.Workplane("XY").polygon(6, 10.0 / math.cos(math.pi / 6)).circle(3.0).extrude(M.JAM_T)
    left = hand == "left"
    return Bought("ISO4035-M6-LH-04" if left else "ISO4035-M6-04",
                  f"Thin nut M6{' left-hand' if left else ''}, used as a lock nut", solid)


@lru_cache
def plug(length: float) -> Bought:
    """A piece of urethane rod for a stop, along z from z = 0."""
    return Bought(
        f"PU-ROD-D{M.PLUG_D:g}-95A",
        f"Polyurethane rod, {M.PLUG_D:g} mm, 90 to 95 Shore A, a piece {length:g} mm long, cut with a sharp knife",
        ring(M.PLUG_D, 0, (0, length)))


WHOLE_ROD = (
    plug(1.0).id,
    f"Polyurethane rod, {M.PLUG_D:g} mm, 90 to 95 Shore A, 100 mm or longer: enough for all six stops of a leg")


@lru_cache
def shim() -> Bought:
    """Support ring DIN 988, centered on the origin."""
    t = M.SHIM_T
    return Bought(f"DIN988-20x28x{t:g}", f"Shim ring 20 × 28 × {t:g} mm (DIN 988)", ring(28.0, 20.0, (-t / 2, t / 2)))


@lru_cache
def big_washer() -> Bought:
    """Large washer M8, ISO 7093-1, on z = 0. It holds the bearing's inner ring."""
    return Bought("ISO7093-M8-200HV", "Large washer M8, 24 × 8.4 × 2 mm (ISO 7093-1)", ring(24.0, 8.4, (0, 2.0)))


@lru_cache
def bushing() -> Bought:
    """Plain bushing of the ankle, centered on the origin."""
    inside, outside, long = M.BUSH
    return Bought(
        "BUSH-PTFE-8x10x10",
        f"PTFE composite plain bushing {inside:g} × {outside:g} × {long:g} mm, steel or bronze back, static limit "
        "250 N/mm² (ISO 3547: SKF PCM 081010 E or the same size of another maker)",
        ring(outside, inside, (-long / 2, long / 2)))


KNEE_C0 = 2700.0                            # N, static rating of the bearing below, from two shops' data sheets


@lru_cache
def knee_bearing() -> Bought:
    """6804 filled with as many balls as fit. The knee's two bearings carry more than an ordinary 6804 likes."""
    return Bought(
        "6804-2RS-MAX",
        "Deep-groove ball bearing 20 × 32 × 7 mm without cage, largest number of balls, static rating 2.7 kN or more "
        "(Enduro 6804 LLU MAX, a bicycle part)",
        bearing("6804").shape)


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
def disc_spring() -> Bought:
    """Disc spring on z = 0, drawn as a flat ring of its free height."""
    d = M.DISC_SPRING
    return Bought("DIN2093-8x4.2x0.4", "Disc spring 8 × 4.2 × 0.4 mm (DIN EN 16983, before: DIN 2093 A 8)",
                  ring(d["outside"], d["inside"], (0, d["free"])))


@lru_cache
def load_cell() -> Bought:
    """TE FX29, button down: base on z = 0, button toward -z. The place of the button and of the cable is not
    confirmed."""
    solid = join(ring(19.7, 0, (-3.9, 0)), ring(6.0, 0, (-M.CELL_H, -3.8)))
    return Bought(
        "FX29-0200", "TE Connectivity FX29 button load cell, 200 lbf (890 N). Choose the output your electronics "
        "read. Order code not verified", solid)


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
    ("rod", 1, small("GREASE-BEARING", "Bearing grease, smallest tube")),
    ("ankle", 1, small("THREADLOCK-MEDIUM",
                       "Threadlocker, medium strength (undone with hand tools), smallest bottle")),
    ("roll stops", 1, small("GLUE-CYANOACRYLATE", "Superglue, smallest tube")),
    ("bulkhead", 1, small("RETAINER-BEARING",
                          "Retaining compound for bearings, a kind that comes off again with hand tools, smallest "
                          "bottle")),
    ("guards", 1, small("CABLE-TIE-4.8x300", "Cable tie, 4.8 mm wide, 300 mm long")),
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
