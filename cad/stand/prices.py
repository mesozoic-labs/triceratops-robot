# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What the stand takes from the motor rig, what must be bought, and what that costs.

    python -m cad.stand.prices          print the lists and the sum

The rig is taken apart when its tests are over. What was bought for it is counted by the packs in cad/rig/prices.yaml.
All amounts are US dollars without tax and shipping, as (low, likely, high).
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import yaml

from cad.rig import model as rig
from cad.rig import prices as rig_prices
from cad.rig.calc import table
from cad.rig.prices import Range, add, basis, dollars, span

from . import model as m

FILE = Path(__file__).with_name("prices.yaml")
# What the rig's lists of parts do not name: two of its four long bars, which stay whole, and what its electronics leave
# of 7.6 m of wire and 280 lugs (electrical/rig/bill.yaml)
ALSO_LEFT = {f"PROFILE-S8-40x40x{m.POST}": 2, "WIRE-14AWG-GREEN-YELLOW": 1, "LUG-M6": 2}


@lru_cache
def left_by_rig() -> dict[str, int]:
    """Pieces of each bought part that are there when the rig is taken apart."""
    need = rig.bill()["bought"]
    out = {key: row.get("pieces", need[key]["quantity"]) for rows in rig_prices.lines().values() for row in rows
           for key in row["parts"]}
    return out | ALSO_LEFT


@lru_cache
def bill() -> dict:
    """The bill of the model, and for each bought part how many come from the rig and how many must be bought."""
    out = m.bill()
    for key, entry in out["bought"].items():
        entry["from_rig"] = 0 if key in m.USED_UP else min(entry["quantity"], left_by_rig().get(key, 0))
        entry["to_buy"] = entry["quantity"] - entry["from_rig"]
    return out


@lru_cache
def lines() -> list[dict]:
    return yaml.safe_load(FILE.read_text())["stand"]


def total() -> Range:
    return add(map(span, lines()))


def saved() -> Range:
    """What the rig's price list asks for everything that the stand uses again, but for the steel disc. Whole packs."""
    again = {"PLYWOOD-18-610x610"} | {key for key, entry in bill()["bought"].items() if entry["from_rig"]}
    return add(span(row) for rows in rig_prices.lines().values() for row in rows if again & set(row["parts"]))


def problems() -> list[str]:
    """Everything that must be bought stands in one line with enough pieces, and nothing else stands there."""
    out, seen = [], set()
    wanted = {key: entry["to_buy"] for key, entry in bill()["bought"].items() if entry["to_buy"]}
    for row in lines():
        name = ", ".join(row["parts"])
        for key in row["parts"]:
            if key in seen or key not in wanted:
                out.append(f"prices.yaml: {key} " + ("stands there twice" if key in seen else "need not be bought"))
                continue
            seen.add(key)
            if row.get("pieces", wanted[key]) < wanted[key]:
                out.append(f"prices.yaml: {row['pieces']} × {key} are too few, {wanted[key]} are needed")
        if not 0 < row["low"] <= row["price"] <= row["high"]:
            out.append(f"prices.yaml: {name}: low, price and high are not in order")
        if row["basis"] != "estimated" and (row["basis"] not in ("read", "records") or not row["source"]):
            out.append(f"prices.yaml: {name}: where does the price come from?")
    return out + [f"prices.yaml: {key} has no price" for key in wanted if key not in seen]


# --- output -----------------------------------------------------------------------------------------------------------

def from_rig() -> str:
    """What the stand uses again, in Markdown."""
    rows = [("`TR-R-141`, `TR-R-142`", "board with its two battens", "1", "gets seven more holes"),
            ("`TR-R-122`", "steel disc", "1", "only as extra weight")]
    for key, entry in bill()["bought"].items():
        if have := entry["from_rig"]:
            all_of_them = have == entry["quantity"]
            rows.append((f"`{key}`", entry["text"], have if all_of_them else f"{have} of {entry['quantity']}",
                         entry["where"]))
    low, likely, high = saved()
    return table(("Part", "What it is", "Quantity", "Where on the stand"), rows) + (
        "\n\nSome parts serve in one setup after the other, so the places add up to more than the quantity. The rig's "
        f"price\nlist asks about ${likely:.0f} for the packs with these parts (${low:.0f} to ${high:.0f}), without the "
        "steel disc.")


def report() -> str:
    """The price list in Markdown."""
    rows = [(", ".join(f"`{key}`" for key in row["parts"]), row["buy"], *dollars(*span(row)), basis(row), row["note"])
            for row in lines()]
    return table(("Part", "Order", "Low", "Likely", "High", "Price from", "Note"),
                 [*rows, ("together", "", *dollars(*total()), "", "")])


if __name__ == "__main__":
    for name, entry in bill()["bought"].items():
        print(f"{entry['quantity']:4} {entry['from_rig']:4} {entry['to_buy']:4}  {name}: {entry['where']}")
    if FILE.exists():
        print(from_rig(), report(), "\n".join(problems()), sep="\n\n")
