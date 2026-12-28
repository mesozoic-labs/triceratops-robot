# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What the head costs: bought parts from prices.yaml, made parts estimated from their size, boards and cables from
electrical/head/parts.yaml, and a guess for the skin.

    python -m cad.head.prices           print the lists and the sums

All amounts are US dollars without tax and shipping, as (low, likely, high). Tools are not in here. What is needed, and the
estimate for each made part, stands in bill.json. cad.head.build writes that file with made_price() and entries().
"""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

import yaml

from .calc import table

Range = tuple[float, float, float]
HERE = Path(__file__).parent
BILL: dict = {}                         # cad.head.build puts its fresh list here before it writes it


def bill() -> dict:
    return BILL or json.loads((HERE / "bill.json").read_text(encoding="utf-8"))

# --- made parts -------------------------------------------------------------------------------------------------------
# No quote was asked for. Printed: so much for a piece and so much for a cm3. What was seen in search results of 24 Dec
# 2026: "from $1.00" for a part at jlc3dp.com; $0.80 for a gram, about a cm3, at a university shop (team.ucdavis.edu); 20
# pence for a cm3 of the part made 3 mm thicker all round at a British shop (the core of the skull would cost about $70
# there); at least $7.50 for any part at shapeways.com. Many small parts in one order make the shop with the high minimum
# a bad choice.
PRINT = ((1.0, 1.5, 3.0), (0.25, 0.42, 0.80))               # $ per piece, $ per cm3
SOFT = 1.4                                                  # TPU costs so many times as much
# Cut from a sheet by a laser or a router: $5 for a piece, $8 for a meter of cut, $2 for a thread, and the sheet. The
# same rates as in cad/rig/prices.py. To compare: a plain steel blank of 14 × 14 × 1/4 inch, about our base plate, costs
# $51.31 at onlinemetals.com (search result of 24 Dec 2026)
SHEET = {"6061-T6 aluminium": 0.041, "S235 steel": 0.022, "plywood": 0.010}     # $ per cm2, 6 mm thick
PIECE, CUT, THREAD, MARGIN = 5.0, 0.008, 2.0, 10.0
SPREAD = (0.65, 1.0, 1.6)
COATED = {"Powder coated": (10.0, 20.0, 40.0), "Zinc plated": (3.0, 8.0, 15.0)}
# Milled and turned: what such a small part usually costs as a single piece from an online shop
MACHINED = {"TR-H-104": (25.0, 45.0, 90.0), "TR-H-106": (20.0, 40.0, 80.0)}


def made_price(part) -> Range:
    """$ for all pieces of a part."""
    n = part.quantity
    if part.number in MACHINED:
        return tuple(n * v for v in MACHINED[part.number])
    if part.process == "print":
        soft = SOFT if "TPU" in part.material else 1.0
        return tuple(n * soft * (piece + part.volume_cm3 * rate) for piece, rate in zip(*PRINT))
    from cad.common.part import bounds
    solid = part.solid.val()
    box = bounds(solid)
    size = sorted((box.xlen, box.ylen, box.zlen))
    thick, high, wide = size
    faces = max((f for f in part.solid.faces("%PLANE").vals()), key=lambda f: f.Area())
    edges = sum(w.Length() for w in (faces.outerWire(), *faces.innerWires()))
    threads = sum(1 for f in part.features if f.kind == "tap")
    one = PIECE + (wide + MARGIN) * (high + MARGIN) / 100 * thick / 6 * SHEET[part.material] + CUT * edges + THREAD * threads
    coat = next((v for k, v in COATED.items() if (part.finish or "").startswith(k)), (0.0, 0.0, 0.0))
    return tuple(n * (one * s + c) for s, c in zip(SPREAD, coat))


# --- the list ---------------------------------------------------------------------------------------------------------

@lru_cache
def lines() -> dict[str, list[dict]]:
    return yaml.safe_load((HERE / "prices.yaml").read_text(encoding="utf-8"))


def add(ranges) -> Range:
    return tuple(sum(column) for column in zip(*ranges)) or (0.0, 0.0, 0.0)


def span(row: dict) -> Range:
    return row["low"], row["price"], row["high"]


TITLES = {"drives": "Servos", "eyes": "Eyes", "skeleton": "Screws, bearings, springs and small things", "stand": "Bought parts of the stand"}


def sums() -> dict[str, Range]:
    out = {TITLES[g]: add(map(span, rows)) for g, rows in lines().items() if g in TITLES}
    for kind, printed in (("Printed parts", True), ("Metal and plywood parts", False)):
        for name, stand in (("skeleton", False), ("stand", True)):
            out[f"{kind}, {name}"] = add(p["usd"] for key, p in bill()["made"].items()
                                         if (p["how"] == "printed") == printed and (key > "TR-H-6") == stand)
    out["together"] = add(out.values())
    return out


# --- robot/expression.yaml ---------------------------------------------------------------------------------------------
# That file lists what the robot carries, one entry for each kind of part. These entries come from here

SERVO_ENTRY = {"pitch servo": "nod_servo", "yaw servo": "turn_servo", "roll servo": "roll_servo", "jaw servo": "jaw_servo",
               "left lid servo": "lid_servos", "right lid servo": "lid_servos", "left brow servo": "brows", "right brow servo": "brows"}
BROWS = {"left_brow", "right_brow", "left crank", "right crank"}


def entry(item) -> str:
    """The entry of robot/expression.yaml in which a thing of the drawing counts."""
    from .check import ON_NECK
    key = getattr(item.thing, "number", None) or item.thing.id
    if item.name in SERVO_ENTRY:
        return SERVO_ENTRY[item.name]
    if key == "TR-H-703":
        return "head_controller"
    if key in ("half-ball-38", "waveshare-1.28-lcd"):
        return "eye_displays"
    if item.group in BROWS:
        return "brows"
    if item.group in ("port", "trunk"):
        return "neck_foot"
    return "neck_mechanics" if item.group in ON_NECK or item.group == "balance spring" else "head_frame"


def entries() -> dict[str, dict[str, float]]:
    """kg and $ of every entry that this folder draws. Screws, bearings and springs are bought in packs: they stand with the neck."""
    from . import model
    from .build import made, weigh
    kg: dict[str, float] = {}
    home: dict[str, str] = {}
    for item in model.unit().items:
        if item.group != "stand":
            name = entry(item)
            kg[name] = kg.get(name, 0.0) + weigh(item)[0]
            home.setdefault(getattr(item.thing, "number", None) or item.thing.id, name)
    usd = dict.fromkeys(kg, 0.0)
    for part in made():
        if part.number in home:
            usd[home[part.number]] += made_price(part)[1]
    for row in (row for group in ("drives", "eyes", "skeleton") for row in lines()[group]):
        name = home.get(row["parts"][0], "eye_displays" if "glue" in row["parts"][0] else "neck_mechanics")
        if row["parts"] == ["XC330-M288-T"]:
            usd["turn_servo"], usd["roll_servo"] = row["price"] / 2, row["price"] / 2
        elif row["parts"] == ["XL330-M288-T"]:
            usd["jaw_servo"], usd["brows"] = row["price"] / 3, usd["brows"] + 2 * row["price"] / 3
        elif row["parts"][0].startswith(("XC", "XL", "half", "wave", "display", "pot-magnet")):
            usd[name] += row["price"]
        else:
            usd["neck_mechanics"] += row["price"]
    return {name: {"kg": round(kg[name], 4), "usd": round(usd[name], 2)} for name in sorted(kg)}


# --- the whole head ---------------------------------------------------------------------------------------------------
SKIN_PIECES = 12                                            # parts of a skin, a guess until it is drawn
NYLON = 1.01e-3                                             # kg per cm3
ON_TOP = (1.08, 1.15, 1.25)                                 # tax and the shipping of about ten orders (estimated)


def electric(sides: tuple[str, ...] = ("head", "stand")) -> Range:
    """What electrical/head orders, for the head, for the stand or for both."""
    rows = yaml.safe_load((HERE.parents[1] / "electrical/head/parts.yaml").read_text(encoding="utf-8"))["parts"]
    return add(tuple(row["quantity"] * q for q in span(row)) for row in rows if row["side"] in sides)


def only_the_desk() -> Range:
    """Stand, voice, buttons and supply, with tax and shipping: what a head does not need that goes straight on the robot."""
    here = sums()
    return tuple(q * more for q, more in zip(add((*(here[name] for name in here if "stand" in name), electric(("stand",)))), ON_TOP))


def whole() -> dict[str, Range]:
    """Everything that a builder pays for the unit on the desk. Estimated where the skin and the shipping are."""
    from .calc import SKIN
    here, boards = sums()["together"], electric()
    size = sum(kg for kg, _ in SKIN.values()) / NYLON
    skin = tuple(SKIN_PIECES * piece + size * rate for piece, rate in zip(*PRINT))
    bare = add((here, boards, skin))
    return {"Skeleton and stand, this folder": here, "Circuit boards, cables, supply (electrical/head)": boards,
            f"Skin, a guess for {SKIN_PIECES} pieces and {size:.0f} cm³ of nylon": skin, "Together, before tax and shipping": bare,
            "With tax and shipping, estimated": tuple(q * more for q, more in zip(bare, ON_TOP))}


def cheaper() -> list[tuple[str, float, str]]:
    """(what to do, $ that it saves, what the head loses). From the likely prices."""
    line = {key: row for rows in lines().values() for row in rows for key in row["parts"]}
    part = {key: p["usd"][1] for key, p in bill()["made"].items()}
    small = line["XL330-M288-T"]["price"] / line["XL330-M288-T"]["pieces"]
    wood = ("TR-H-601", "TR-H-603", "TR-H-604", "TR-H-605", "TR-H-607")
    voice = line["DMA45-4"]["price"] + line["respeaker-lite"]["price"] + part["TR-H-608"] + part["TR-H-609"]
    return [
        ("Build the stand from boards that you have. Only port plate and button panel stay as drawn. It has to weigh 7 kg",
         sum(part[q] for q in wood), "A few hours of your time"),
        ("Leave out loudspeaker, voice board and voice box", voice, "No sounds, and it does not hear"),
        ("XL330-M288-T instead of XC330-M288-T for turn and tilt. Same case, screws and plug", line["XC330-M288-T"]["price"] - 2 * small,
         "About half the strength, plastic gears: slower, only for the desk, with loose brakes. Name the servo in drive.yaml, then the "
         "controller needs a new program file"),
        ("Leave out the brows", 2 * small + 2 * sum(part[f"TR-H-{k}"] / 2 for k in range(406, 409)) + part["TR-H-409"] + part["TR-H-410"],
         "Worried, curious and grumpy look nearly the same")]


def problems() -> list[str]:
    """Each bought part of the bill stands in one line, and no line is left over."""
    out, bought, seen = [], bill()["bought"], set()
    for group, rows in lines().items():
        for row in rows:
            name = ", ".join(row["parts"])
            for key in row["parts"]:
                if key in seen or key not in bought:
                    out.append(f"prices.yaml: {key} " + ("stands there twice" if key in seen else "is not in the bill"))
                    continue
                seen.add(key)
                if row.get("pieces", bought[key]["quantity"]) < bought[key]["quantity"]:
                    out.append(f"prices.yaml: {row['pieces']} × {key} are too few, {bought[key]['quantity']} are needed")
            if group not in TITLES:
                continue
            if not 0 < row["low"] <= row["price"] <= row["high"]:
                out.append(f"prices.yaml: {name}: low, price and high are not in order")
            if row["basis"] != "estimated" and not row["source"]:
                out.append(f"prices.yaml: {name}: where does the price come from?")
    return out + [f"prices.yaml: {key} has no price" for key in bought if key not in seen]


# --- output -----------------------------------------------------------------------------------------------------------

def dollars(*values: float) -> tuple[str, ...]:
    return tuple(f"{v:,.2f}" for v in values)


def report() -> str:
    """The price lists in Markdown, for PARTS.md."""
    bought, out = bill()["bought"], []
    for group, title in TITLES.items():
        rows = []
        for row in lines()[group]:
            what = "<br>".join(f"{bought[key]['quantity']} × {bought[key]['text']}" for key in row["parts"])
            basis = f"[{row['basis']}, {row['date']}]({row['source']})" if row["source"].startswith("http") else f"{row['basis']}, {row['date']}"
            rows.append((what, row["buy"], *dollars(*span(row)), basis, row["note"]))
        out += [f"### {title}", table(("Needed", "Order", "Low", "Likely", "High", "Price from", "Note"),
                                      [*rows, ("together", "", *dollars(*add(map(span, lines()[group]))), "", "")])]
    out += ["### Everything in this folder", table(("", "Low", "Likely", "High"), [(name, *(f"{v:,.0f}" for v in values)) for name, values in sums().items()])]
    return "\n\n".join(out)


def total_table() -> str:
    rows = {**whole(), "Of this for the desk alone: stand, voice, buttons, supply": only_the_desk()}
    return table(("", "Low", "Likely", "High"), [(name, *(f"${v:,.0f}" for v in values)) for name, values in rows.items()])


def cheaper_table() -> str:
    return table(("What to do", "Saves about", "What you lose"), [(what, f"${v:,.0f}", lost) for what, v, lost in cheaper()])


if __name__ == "__main__":
    print(total_table(), cheaper_table(), report(), sep="\n\n")
    print("\n".join(problems()))
