# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes every file that belongs to the skeleton of the head and to its stand.

    python -m cad.head.build            check, then write what has changed (up to half an hour, nearly all of it for the checks)
    python -m cad.head.build --quick    the same without the long checks: all movements, order of assembly, cables
    python -m cad.head.build --check    say which files are out of date; writes nothing

It writes machine/head/ (what a workshop gets), print/head/skeleton/ (what a printing service gets), cad/head/bill.json (what
to make and to buy), masses.json (what weighs how much and where) and the tables in INTERFACE.md, PARTS.md, README.md,
ASSEMBLY.md and CALCULATIONS.md. Text between two marker comments is written by this program: change the model, not the text.
Pictures, the room for a face and the strength have their own commands: cad.head.pictures, cad.head.sweep, cad.head.stress.
"""

from __future__ import annotations

import json
import sys
from collections import Counter
from functools import lru_cache, partial
from pathlib import Path

import numpy as np

from cad.common.assembly import Item
from cad.common.export import slug, write
from cad.common.part import Part
from robot.definition import ROOT

from . import bought as b
from . import cables, calc, check, eyes, model, mounts, neck, order, prices, skull, stand
from . import jaw as j

HERE = Path(__file__).parent
FLAT = frozenset({"TR-H-101", "TR-H-601", "TR-H-602", "TR-H-603", "TR-H-604", "TR-H-605", "TR-H-606"})      # also as DXF
ENGRAVED = frozenset({"TR-H-609"})                          # long texts: smaller files
HOW = {"cut": "laser cut", "mill": "milled", "turn": "turned", "print": "printed"}
PRINTED = "head/skeleton"                                   # folder in print/


@lru_cache
def made() -> tuple[Part, ...]:
    """Every part to make, once, in the order of its number. `quantity` is what one unit needs."""
    parts = [neck.foot_plate(), neck.base(), neck.cradle(), neck.yaw_plate(), neck.tube_block(), neck.roll_tube(), neck.cage(), neck.clutch_disc(),
             neck.clutch_lever(), neck.pitch_link(), neck.yaw_link(), neck.spring_hook(), neck.test_arm(), skull.core(), skull.hub_cap(),
             skull.brake_pad(), j.frame(), j.lever(), j.jaw_link(), eyes.bracket(), eyes.bracket_right(), eyes.lid(), eyes.display_ring(),
             eyes.lid_driver(), eyes.brow_shaft(), eyes.brow_fork(), eyes.brow_crank(), eyes.brow(), eyes.brow_right(), stand.base_plate(),
             stand.port_plate(), stand.cheek(), stand.front_panel(), stand.rear_panel(), stand.button_panel(), stand.corner_block(),
             stand.voice_box(), stand.grille(), stand.board_post()]
    return tuple(sorted(parts, key=lambda p: p.number))


def place(item: Item) -> str:
    """Where the mass of a part counts: with the head, at the foot on the port, or on the stand."""
    return "stand" if item.group == "stand" else "foot" if item.group in ("port", "trunk") else "head"


def weigh(item: Item) -> tuple[float, np.ndarray]:
    """kg and center of mass of one item, in the robot's frame."""
    kg = item.thing.mass_kg if isinstance(item.thing, Part) else b.mass(item.thing)
    return kg, np.array(item.shape.Center().toTuple())


def add(pairs: list[tuple[float, np.ndarray]]) -> dict:
    kg = sum(m for m, _ in pairs)
    return {"kg": round(kg, 5), "center": [round(float(q), 2) for q in sum(m * p for m, p in pairs) / kg]}


@lru_cache
def masses() -> dict:
    """Mass and center of every group that moves, and of the stand."""
    groups: dict[str, list[tuple[float, np.ndarray]]] = {}
    for item in model.unit().items:
        groups.setdefault(item.group, []).append(weigh(item))
    return {"note": "Written by cad/head/build.py. Calculated from the drawing: nothing was weighed. Skin, cables, lights and touch "
                    "pads are not in it, cad/head/calc.py adds them.",
            "head": {name: add(found) for name, found in sorted(groups.items()) if name != "stand"}, "stand": add(groups["stand"])}


SCREWS = {"ISO4762": "Socket head screw {}, ISO 4762", "ISO10642": "Flat head screw {}, hex socket, ISO 10642",
          "ISO7380": "Button head screw {}, ISO 7380", "ISO4026": "Set screw {}, flat end, ISO 4026", "PT": "Self-tapping screw for plastic {}, pan head"}


def words(key: str, thing: object) -> str:
    """How a shop would name a bought thing."""
    if text := getattr(thing, "text", ""):
        return text
    kind, size, *grade = key.split("-")
    if kind == "ISO7379":                                       # ISO7379-6-M5x12-12.9: shoulder, thread x length of the shoulder
        thread, long = grade[0].split("x")
        return f"Shoulder screw, shoulder {size} × {long}, thread {thread}, ISO 7379, {grade[1]}"
    text = SCREWS[kind].format(size.replace("x", " × "))
    return text + (f", {grade[0]}" if grade and grade[0][0].isdigit() and "H" not in grade[0] else "")


@lru_cache
def bill() -> dict:
    """What to make and what to buy, with grams, counted from the drawing."""
    items = model.unit().items
    count: Counter[str] = Counter()
    where: dict[str, Counter[str]] = {}
    things: dict[str, object] = {}
    for item in items:
        key = item.thing.number if isinstance(item.thing, Part) else item.thing.id
        n = getattr(item.thing, "pieces", 1)
        things.setdefault(key, item.thing)
        count[key] += n
        where.setdefault(key, Counter())[place(item)] += n
    out: dict = {"note": "Written by cad/head/build.py from the drawing. Grams are calculated or estimated, nothing was weighed. usd: low, "
                         "likely and high estimate for all pieces, without tax and shipping. entries: what robot/expression.yaml lists.",
                 "made": {}, "bought": {}}
    for part in made():
        n = count.pop(part.number, 0) or (part.quantity if part.number == "TR-H-113" else 0)
        if n != part.quantity:
            raise ValueError(f"{part.number}: the drawing shows {n}, the part says {part.quantity}")
        out["made"][part.number] = {"name": part.name, "quantity": n, "material": part.material, "how": HOW[part.process],
                                    "stock": part.stock or "", "file": f"print/{PRINTED}/{slug(part)}.step" if part.process == "print" else
                                    f"machine/head/{slug(part)}.pdf", "grams_each": round(1000 * part.mass_kg, 1),
                                    "usd": [round(v, 2) for v in prices.made_price(part)], "where": dict(where.get(part.number, {"tool": 1}))}
    for key in sorted(count):
        thing = things[key]
        each = b.mass(thing) / getattr(thing, "pieces", 1)
        out["bought"][key] = {"text": words(key, thing), "quantity": count[key], "grams_each": round(1000 * each, 2), "where": dict(where[key])}
    for key, (text, n, kg, at) in b.LOOSE.items():
        out["bought"][key] = {"text": text, "quantity": n, "grams_each": round(1000 * kg / n, 2), "where": {at: n}, "not_drawn": True}
    out["entries"] = prices.entries()
    return out


# --- Texts ------------------------------------------------------------------------------------------------------------

def made_table() -> str:
    """The parts to make, each with a link to its drawing or to its print file."""
    rows = [(f"[{key}](../../{p['file']})", p["name"], p["quantity"], p["material"], p["how"] + (f", {p['stock']}" if p["stock"] else ""),
             f"{p['grams_each']:,.1f}", f"{p['usd'][1]:,.2f}") for key, p in prices.bill()["made"].items()]
    return calc.table(("Number", "Part", "Quantity", "Material", "How", "Grams each", "Together about, US$"), rows)


def grams_table() -> str:
    """Where the grams of the head are."""
    rows, total = [], {"head": 0.0, "foot": 0.0, "stand": 0.0}
    found = prices.bill()
    for kind in ("made", "bought"):
        for key, row in found[kind].items():
            for at, n in row["where"].items():
                if at in total:
                    total[at] += n * row["grams_each"]
    names = {"head": "moves with the head on the robot", "foot": "foot of the neck with the nod's servo, stays at the port", "stand": "only on the desk"}
    for at, text in names.items():
        rows.append((text, f"{total[at]:,.0f}"))
    return calc.table(("Part of the unit", "Grams, without skin, cables, lights and touch pads"), rows)


PAGES = {"INTERFACE.md": {"axes": mounts.axes_table, "pads": mounts.table, "module": calc.module_table},
         "README.md": {"total": prices.total_table, "cheaper": prices.cheaper_table},
         "PARTS.md": {"made parts": made_table, "grams": grams_table, "prices": prices.report},
         "ASSEMBLY.md": {name: partial(order.table, name) for name in order.ORDER},
         "CALCULATIONS.md": {"calculations": calc.report}}


def texts() -> dict[Path, str]:
    """The text files as they should be."""
    out = {HERE / "bill.json": as_json(bill()), HERE / "masses.json": as_json(masses())}
    for name, tables in PAGES.items():
        page = (HERE / name).read_text(encoding="utf-8")
        for marker, content in tables.items():
            page = calc.fill(page, f"build.py: {marker}", content())
        out[HERE / name] = page
    return out


def as_json(data: dict) -> str:
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def files(only_check: bool) -> list[str]:
    """Writes the files, or with only_check says which are out of date."""
    printed = [p for p in made() if p.process == "print"]
    stale = write([p for p in made() if p.process != "print"], "head", check=only_check, flat=FLAT)
    stale += write(printed, PRINTED, check=only_check, small=ENGRAVED)
    for path, text in texts().items():
        if path.exists() and path.read_text(encoding="utf-8") == text:
            continue
        if only_check:
            stale.append(str(path.relative_to(ROOT)))
        else:
            path.write_text(text, encoding="utf-8")
    return stale


def broken() -> list[str]:
    """Parts whose surface is not closed or that fell into pieces: a workshop could not read them."""
    return [f"{p.number} {p.name} is not one closed solid" for p in made() if not p.solid.val().isValid() or len(p.solid.val().Solids()) != 1]


def old_strength() -> list[str]:
    """Parts that have changed since cad.head.stress calculated them. Half a gram is the measure."""
    now = bill()["made"]
    return [f"{number} weighs {now[number]['grams_each']} g and had {then} g when its strength was calculated: run python -m cad.head.stress"
            for number, then in calc.stresses()["grams"].items() if abs(now[number]["grams_each"] - then) > 0.5]


def main() -> int:
    only_check = "--check" in sys.argv[1:]
    calc.WEIGHED.update(masses())                               # so that nothing is calculated with the numbers of last time
    prices.BILL.update(bill())
    problems = broken() + check.at_rest("unit") + check.springs() + calc.problems() + prices.problems() + old_strength()
    if not only_check and "--quick" not in sys.argv[1:]:
        problems += check.moving() + check.on_the_robot() + order.problems(show=False) + cables.report()
    if problems:
        print("\n".join(problems))
        print("head: nothing written, because these checks failed")
        return 1
    stale = files(only_check)
    if stale and only_check:
        print("out of date, run python -m cad.head.build:\n  " + "\n  ".join(stale))
        return 1
    print("head: all checks passed, files are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
