# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What one hind leg costs: the made parts estimated from their shape, the bought parts from prices.yaml.

    python -m cad.leg.prices            print the lists and the sums

All amounts are US dollars without tax and shipping, as (low, likely, high). No shop has been asked for a part of the
leg yet. The rule for made parts is good for one thing: to compare two legs. It gave $1,726 for the heavier leg of 24
December 2026.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import yaml

from cad.common.part import Part, bounds

from .strength import markdown, wrapped

Range = tuple[float, float, float]
FILE = Path(__file__).with_name("prices.yaml")

# --- made parts -------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Shop:
    """The rates of a workshop, in dollars. Chosen, not asked for."""

    hour: float                             # an hour of the mill
    part: float                             # programming and the first setup, once for each part number
    side: float                             # each further side from which a tool has to come, once as well
    coat: float                             # anodizing a dm2 of surface
    coat_least: float                       # and at least so much for a piece
    turned: tuple[float, float]             # a turned part: once, and for each piece
    print_piece: float                      # a printed piece
    print_cm3: float                        # and each cm3 of it


SHOPS = (Shop(35.0, 14.0, 9.0, 1.5, 1.5, (14.0, 7.0), 3.0, 0.25),
         Shop(60.0, 30.0, 18.0, 2.5, 3.0, (30.0, 14.0), 5.0, 0.45),
         Shop(100.0, 60.0, 35.0, 4.0, 5.0, (60.0, 25.0), 8.0, 0.80))
METAL = {"6061-T6 aluminium": 12.0, "7075-T6 aluminium": 22.0}      # $ for a kg of cut plate, estimated
PLATES = (3, 4, 5, 6, 8, 10, 12, 15, 16, 20, 25, 30, 35, 40, 50, 60, 80)        # mm, plates that one can buy
MARGIN = 8.0                                # mm of plate lost round a part
ROUGH, FINISH = 9.0, 25.0                   # cm3 and cm2 in a minute, with a cutter of 6 mm
HOLE, FIT, THREAD = 0.12, 0.45, 0.35        # minutes for each hole, each reamed hole and each thread
# A sole, cast at home: a quarter of the two mold halves, which serve for all four feet (62 cm3 of nylon), and 34 g of
# rubber. High: printed in silicone by a service
CAST = (8.0, 15.0, 60.0)
CUT = (4.0, 8.0, 15.0)                      # the knee boot: a piece of wetsuit material, cut by hand


def _key(way: cq.Vector | tuple[float, ...]) -> tuple[int, ...]:
    return tuple(int(round(100 * c)) for c in (way.toTuple() if isinstance(way, cq.Vector) else way))


def sides(part: Part) -> int:
    """From how many directions a tool has to come."""
    solid = part.solid.val()
    box = bounds(solid)
    limits = ((box.xmin, box.xmax), (box.ymin, box.ymax), (box.zmin, box.zmax))
    lengths = (box.xlen, box.ylen, box.zlen)
    thin = lengths.index(min(lengths))
    need: set[tuple[int, ...]] = set()
    for face in solid.Faces():
        if face.geomType() != "PLANE" or face.Area() < 12:
            continue
        way = _key(face.normalAt())
        if way[thin] in (100, -100):        # other walls belong to an outline: the side of the cutter makes them
            edge = limits[thin][way[thin] > 0]
            if abs(face.Center().toTuple()[thin] - edge) > 0.01:
                need.add(way)
    either = []
    for f in part.features:
        way = _key(tuple(-c for c in f.into))
        if f.through and not f.counterbore and not f.countersink:
            either.append(way)
        else:
            need.add(way)
    for way in either:
        if way not in need and tuple(-c for c in way) not in need:
            need.add(way)
    return max(len(need), 1)


def minutes(part: Part, stock_cm3: float) -> float:
    """On the mill, for one piece."""
    kinds = Counter("thread" if f.kind == "tap" else "fit" if f.fit else "hole" for f in part.features)
    solid = part.solid.val()
    return (max(stock_cm3 - solid.Volume() / 1000, 0) / ROUGH + solid.Area() / 100 / FINISH + kinds["hole"] * HOLE
            + kinds["fit"] * FIT + kinds["thread"] * THREAD)


def made_price(part: Part, pieces: int) -> Range:
    """$ for all pieces of a part."""
    if part.process in ("cast", "scissors"):
        return tuple(pieces * v for v in (CAST if part.process == "cast" else CUT))
    if part.process == "print":
        return tuple(pieces * (shop.print_piece + shop.print_cm3 * part.volume_cm3) for shop in SHOPS)
    if part.process == "turn":
        return tuple(once + pieces * each for once, each in (shop.turned for shop in SHOPS))
    solid = part.solid.val()
    box = bounds(solid)
    thin, wide, long = sorted((box.xlen, box.ylen, box.zlen))
    plate = next(t for t in PLATES if t >= thin - 0.01)
    stock = plate * (wide + MARGIN) * (long + MARGIN) / 1000                    # cm3
    metal = METAL[part.material] * stock * part.mass_kg / part.volume_cm3
    time, turns = minutes(part, stock), sides(part) - 1
    coated = solid.Area() / 1e4 if "anodized" in part.finish else 0.0           # dm2
    return tuple(shop.part + shop.side * turns + pieces * (
        metal + shop.hour * time / 60 + (max(shop.coat_least, shop.coat * coated) if coated else 0.0))
        for shop in SHOPS)


# --- bought parts -----------------------------------------------------------------------------------------------------

@lru_cache
def lines() -> list[dict]:
    return yaml.safe_load(FILE.read_text())["leg"]


def add(ranges) -> Range:
    return tuple(sum(column) for column in zip(*ranges)) or (0.0, 0.0, 0.0)


def span(row: dict) -> Range:
    return row["low"], row["price"], row["high"]


def problems(bought: dict[str, dict]) -> list[str]:
    """Each bought part of the bill stands in one line with enough pieces, and no line is left over."""
    out, seen = [], set()
    for row in lines():
        name = ", ".join(row["parts"])
        for key in row["parts"]:
            if key in seen or key not in bought:
                out.append(f"prices.yaml: {key} " + ("stands there twice" if key in seen else "is not in the bill"))
                continue
            seen.add(key)
            need = bought[key]["quantity"]
            if row.get("pieces", need) < need:
                out.append(f"prices.yaml: {row['pieces']} × {key} are too few, {need} are needed")
        if not 0 < row["low"] <= row["price"] <= row["high"]:
            out.append(f"prices.yaml: {name}: low, price and high are not in order")
        if row["basis"] != "estimated" and (row["basis"] not in ("read", "records") or not row["source"]):
            out.append(f"prices.yaml: {name}: where does the price come from?")
    return out + [f"prices.yaml: {key} has no price" for key in bought if key not in seen]


# --- output -----------------------------------------------------------------------------------------------------------

def dollars(*values: float) -> tuple[str, ...]:
    return tuple(f"{v:,.0f}" for v in values)


def sums(parts: list[Part], bill: dict) -> dict[str, Range]:
    """parts: every made part of the leg. bill: what assembly.bill() returns."""
    price = {p.number: made_price(p, bill["made"].get(p.number, 1)) for p in parts}
    printed = {p.number for p in parts if p.process in ("print", "cast", "scissors")}
    out = {"Milled and turned parts": add(v for key, v in price.items() if key not in printed),
           "Printed, cast and cut parts": add(v for key, v in price.items() if key in printed)}
    out["Made parts together"] = add(out.values())
    drives = [row for row in lines() if row["parts"][0].startswith("RMD-")]
    out["Screws, pins, bushings and the rest"] = add(span(row) for row in lines() if row not in drives)
    out["Three drives"] = add(map(span, drives))
    out["One leg"] = add(out[key] for key in list(out)[2:])
    return out


def second_set(parts: list[Part], bill: dict, mirrored: frozenset[str] = frozenset()) -> Range:
    """What the made parts of a second leg add if they are ordered together with the first. mirrored: the numbers of the
    parts that this leg needs as in a mirror. A workshop sets its mill up for them as for new parts."""
    def adds(part: Part, n: int) -> Range:
        if part.number in mirrored:
            return made_price(part, n)
        return tuple(two - one for one, two in zip(made_price(part, n), made_price(part, 2 * n)))
    pieces = bill["made"]
    return add(adds(p, pieces[p.number]) for p in parts if pieces.get(p.number))


def table(parts: list[Part], bill: dict, mirrored: frozenset[str]) -> str:
    """mirrored: the parts that a right leg needs as in a mirror."""
    rows = sums(parts, bill)
    rows["Made parts of the right hind leg, ordered with the left one"] = second_set(parts, bill, mirrored)
    same = len(set(bill["made"]) - mirrored)
    return markdown(("One left hind leg, $", "Low", "Likely", "High"),
                    [(name, *dollars(*v)) for name, v in rows.items()]) + "\n\n" + wrapped(
        f"A right leg shares {same} of the {len(bill['made'])} different parts with the left one. The others are "
        "mirrored, and each of them needs a setup of its own. That is why it saves little to order both together. "
        f"A second set of the same parts would only add about ${dollars(*second_set(parts, bill))[1]}.")


def bought_table(bill: dict) -> str:
    """What to order, in Markdown."""
    rows = []
    for row in lines():
        text = f"{row['basis']}, {row['date']}"
        if row["source"].startswith("http"):
            text = f"[{text}]({row['source']})"
        elif row["source"]:
            text += f", {row['source']}"
        need = ", ".join(f"{bill['bought'][key]['quantity']} × `{key}`" for key in row["parts"])
        rows.append((need, row["buy"], *(f"{v:,.2f}" for v in span(row)), text, row["note"]))
    return markdown(("The leg needs", "Order", "Low", "Likely", "High", "Price from", "Note"), rows)


if __name__ == "__main__":
    from . import build
    from .assembly import bill as assembled

    todays = assembled()
    every = build.groups()["leg"]
    print(markdown(("Number", "Part", "Sides", "Low", "Likely", "High"),
                   [(p.number, p.name, sides(p) if p.process == "mill" else "",
                     *dollars(*made_price(p, todays["made"].get(p.number, 1)))) for p in every]))
    if FILE.exists():
        print(build.price_table(), bought_table(todays), "\n".join(problems(todays["bought"])), sep="\n\n")
