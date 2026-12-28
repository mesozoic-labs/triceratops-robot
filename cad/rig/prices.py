# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What the rig costs: bought parts from prices.yaml, laser-cut parts estimated from their size.

    python -m cad.rig.prices            print the list and the sums

All amounts are US dollars without tax and shipping, as (low, likely, high).
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import yaml

from cad.common.part import Part, bounds
from robot.definition import ROOT

from . import model as m
from .calc import table

Range = tuple[float, float, float]
FILE = Path(__file__).with_name("prices.yaml")
ELECTRICS = ROOT / "electrical/rig/bill.yaml"
TAX, SHIPPING, TARGET = 0.08, 200.0, 3000.0         # sales tax; what the parcels may cost together; the owner's limit
MECHANICS_MOST, BRAKE_MOST = 750.0, 40.0            # what the likely sums may be
EVERYTHING, LEFT = "with 8 % sales tax and $200 for shipping", "left of the $3,000"

# --- laser-cut parts --------------------------------------------------------------------------------------------------
# No quote was asked for. The rates are chosen, not a shop's: 1/4 in plate at retail price ($37.69 for 12 × 12 in of
# 6061 at zoro.com, about $20 assumed for steel), $5 to handle and deburr a piece, $8 for a meter of cut, $2 for a
# thread.
# A laser service shows one example of this kind, a plate of 4 × 2 in from 1/4 in 5052 aluminium: $7.23 for metal and
# cutting, about $13 with its edges deburred and two holes sunk (sendcutsend.com, in a search result of 24 Dec 2026).
# These rates give $10 for such a plate.
SHEET = {"6061-T6 aluminium": 0.041, "S235 steel": 0.022}       # $ per cm2, 6 mm thick
PIECE, CUT, THREAD, MARGIN = 5.0, 0.008, 2.0, 10.0              # $, $ per mm, $; mm of sheet lost around a part
SPREAD = (0.65, 1.0, 1.6)                                       # low, likely, high


def laser_price(width: float, height: float, cut: float, thick: float, material: str, threads: int = 0) -> float:
    """$ for one piece. width, height, cut (length of all edges) and thick in mm."""
    sheet = (width + MARGIN) * (height + MARGIN) / 100 * thick / 6 * SHEET[material]
    return PIECE + sheet + CUT * cut + THREAD * threads


def cut_price(part: Part) -> Range:
    """$ for all pieces of this part."""
    box = bounds(part.solid.val())
    edges = sum(wire.Length() for wire in part.solid.faces("<Z").val().Wires())
    threads = sum(1 for f in part.features if f.kind == "tap")
    one = laser_price(box.xlen, box.ylen, edges, box.zlen, part.material, threads)
    return tuple(part.quantity * one * share for share in SPREAD)


# --- the list ---------------------------------------------------------------------------------------------------------

@lru_cache
def lines() -> dict[str, list[dict]]:
    return yaml.safe_load(FILE.read_text())


def add(ranges) -> Range:
    return tuple(sum(column) for column in zip(*ranges)) or (0.0, 0.0, 0.0)


def span(row: dict) -> Range:
    return row["low"], row["price"], row["high"]


def electrics() -> Range | None:
    """The sum of the electrics' own list. Load cell and drives are not in it."""
    if not ELECTRICS.exists():
        return None
    rows = yaml.safe_load(ELECTRICS.read_text())["electrics"]
    return add(tuple(row["quantity"] * row[key] for key in ("low", "price", "high")) for row in rows)


def sums() -> dict[str, Range]:
    """By group. The brake is an extra: it is not in `mechanics`."""
    groups = lines()
    cut = add(cut_price(part) for part in m.made_parts() if part.process == "cut")
    out = {"laser-cut parts": cut, "bought parts": add(map(span, groups["mechanics"]))}
    out["mechanics"] = add(out.values())
    out["brake"] = add(map(span, groups["brake"]))
    out["drives"] = add(map(span, groups["drives"]))
    return out


def whole_rig() -> dict[str, Range]:
    """Everything a builder has to buy, tools not included."""
    found = sums()
    out = {"mechanics": found["mechanics"], "brake, an extra": found["brake"], "drives": found["drives"]}
    if parts := electrics():
        out["electrics"] = parts
        out["sum"] = add(out.values())
        out[EVERYTHING] = tuple((1 + TAX) * v + SHIPPING for v in out["sum"])
        out[LEFT] = tuple(TARGET - v for v in out[EVERYTHING])
    return out


def problems() -> list[str]:
    """Each bought part of the bill stands in one line, no line is left over, and the sums keep their limits."""
    out, bought, seen = [], m.bill()["bought"], {}
    for group, rows in lines().items():
        for row in rows:
            name = ", ".join(row["parts"])
            for key in row["parts"]:
                if key in seen or key not in bought:
                    out.append(f"prices.yaml: {key} " + ("stands there twice" if key in seen else "is not in the bill"))
                    continue
                seen[key], need = group, bought[key]["quantity"]
                if row.get("pieces", need) < need:
                    out.append(f"prices.yaml: {row['pieces']} × {key} are too few, {need} are needed")
                if (group == "brake") != ("only_for" in bought[key]):
                    out.append(f"prices.yaml: {key} stands in the wrong group")
            if not 0 < row["low"] <= row["price"] <= row["high"]:
                out.append(f"prices.yaml: {name}: low, price and high are not in order")
            if row["basis"] != "estimated" and (row["basis"] not in ("read", "records") or not row["source"]):
                out.append(f"prices.yaml: {name}: where does the price come from?")
    out += [f"prices.yaml: {key} has no price" for key in bought if key not in seen]
    found = sums()
    for what, most in (("mechanics", MECHANICS_MOST), ("brake", BRAKE_MOST)):
        if found[what][1] > most:
            out.append(f"{what}: ${found[what][1]:.0f} are likely, ${most:.0f} are allowed")
    everything = whole_rig().get(EVERYTHING, (0.0, 0.0, 0.0))[1]
    if everything > TARGET:
        out.append(f"the whole rig: ${everything:,.0f} are likely, ${TARGET:,.0f} are allowed")
    return out


# --- output -----------------------------------------------------------------------------------------------------------

def dollars(*values: float) -> tuple[str, ...]:
    return tuple(f"{v:,.2f}" for v in values)


def basis(row: dict) -> str:
    text = f"{row['basis']}, {row['date']}"
    if row["source"].startswith("http"):
        return f"[{text}]({row['source']})" if row["basis"] == "read" else f"{text}, [see]({row['source']})"
    if row["source"]:
        path, rows = row["source"].split(", ", 1)
        return f"{text}, [{Path(path).name}](../../{path}), {rows}"
    return text


def report() -> str:
    """The price lists in Markdown, for cad/rig/README.md."""
    found, out = sums(), ["**Parts that a laser cuts** (estimated, no quote)", ""]
    rows = [(part.number, part.name, part.quantity, *dollars(*cut_price(part)))
            for part in m.made_parts() if part.process == "cut"]
    out.append(table(("Number", "Part", "Pieces", "Low", "Likely", "High"),
                     [*rows, ("", "together", "", *dollars(*found["laser-cut parts"]))]))
    titles = {"mechanics": "Bought parts", "brake": "Only for the brake, setup C (extra)", "drives": "Drives"}
    for group, title in titles.items():
        out += ["", f"**{title}**", ""]
        rows = [(", ".join(f"`{key}`" for key in row["parts"]), row["buy"], *dollars(*span(row)), basis(row),
                 row["note"]) for row in lines()[group]]
        total = found["bought parts" if group == "mechanics" else group]
        out.append(table(("Part", "Order", "Low", "Likely", "High", "Price from", "Note"),
                         [*rows, ("together", "", *dollars(*total), "", "")]))
    out += ["", "**The whole rig**", "", table(("", "Low", "Likely", "High"), [
        (name, *(f"{v:,.0f}".replace("-", "−") for v in values)) for name, values in whole_rig().items()])]
    return "\n".join(out)


if __name__ == "__main__":
    print(report())
    print("\n".join(problems()))
