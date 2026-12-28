# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes every file that belongs to the leg's stand from the model.

    python -m cad.stand.build             run the checks, then write what has changed
    python -m cad.stand.build --check     run the checks and say which files are out of date; writes nothing

It writes machine/stand/ (a drawing of each wooden piece), cad/stand/bill.json (what to make, what comes from the rig,
what to buy), cad/stand/constants.json (numbers for the test programs) and the tables in cad/stand/README.md and
cad/stand/BUILD.md. Text between two marker comments is written by this program: change the model, not the text.

Two things have their own commands: cad.stand.reach moves the real leg on the stand, and cad.stand.pictures draws.
"""

from __future__ import annotations

import sys
from pathlib import Path

from cad.common.export import slug, write
from cad.leg.assembly import as_json
from cad.rig.build import parts_table
from cad.rig.calc import table
from robot.definition import ROOT

from . import calc, check, prices, reach
from . import model as m

HERE = Path(__file__).parent
FACE = {"heel": "heel side", "toe": "toe side"}
UNDER = ("load cell", "rod end", "seat washer", "strip")        # the foot plate keeps the foot away from these


def fill(text: str, name: str, content: str) -> str:
    """Replaces what stands between the two markers of this name."""
    start, end = f"<!-- made by cad/stand/build.py: {name} -->", f"<!-- end: {name} -->"
    before, rest = text.split(start)
    return f"{before}{start}\n\n{content}\n\n{end}{rest.split(end)[1]}"


def made_table() -> str:
    """The parts to make, each with a link to its drawing."""
    rows = []
    for part in m.made_parts():
        size = " × ".join(f"{v:g}" for v in sorted(m.wood_size(part.number), reverse=True))
        rows.append((f"[{part.number}](../../machine/stand/{slug(part)}.pdf)", part.name, part.quantity, size,
                     "the rig's board, more holes" if part.number == m.board().number else part.material))
    return table(("Number", "Part", "Quantity", "Size (mm)", "From"), rows)


def plain(name: str) -> str:
    """A part of the stand in words that a reader without the program understands."""
    if "/hip nut" in name:
        return "a slot nut that holds the leg"
    words = name.partition("/")[0].split()
    what, side = words[0], words[-1]
    if side in FACE:
        return f"the {'carriage' if what == 'bar' else what} on the {FACE[side]}"
    return {"guard": "the clear sheet", "bar": "the base of the bar" if side == "base" else "the bar"}.get(what, name)


def room_table() -> str:
    """How close the real leg comes to the stand in each setup, from reach.json."""
    rows = []
    for letter, heights in reach.stored()["closest"].items():
        for hip, near in heights.items():
            seen: dict[str, str] = {}
            for gap, one, two, _ in near:
                if letter in "AD" or not one.startswith(UNDER):
                    seen.setdefault(plain(one), f"{gap:.0f} mm from {plain(one)} to the {two.split('/')[0]}")
            rows.append((letter, hip, "; ".join(list(seen.values())[:3])))
    return table(("Setup", "Hip over the board (mm)", "Smallest gaps between stand and leg"), rows)


def tight_table() -> str:
    """How tight each kind of screw gets. The numbers are the ones that the calculation counts with."""
    metal, wood, small = calc.rig.TIGHTEN["M8"], calc.TIGHTEN_WOOD, calc.rig.TIGHTEN["M6"]
    return table(("Screw", "Where", "Key", "Tighten to"), [
        ("M8 × 16", "every bracket", "6 mm", f"{metal:g} N·m"),
        ("M8 × 30, M8 × 40", "everything that presses on wood", "6 mm", f"{wood:g} N·m: the large washer just starts "
         "to sink in"),
        ("thin nut M8", "between rod end and load cell", "13 mm wrench", "10 N·m, or firmly by hand"),
        ("M8 × 70", "extra weight", "13 mm wrench", "10 N·m"),
        ("M6 × 12", "earth", "5 mm", f"{small:g} N·m"),
        ("M6 × 12", "leg on the carriage, chapter 11", "5 mm", "10 N·m")])


def texts() -> dict[Path, str]:
    """The text files as they should be."""
    readme, guide = HERE / "README.md", HERE / "BUILD.md"
    page, steps = readme.read_text(), guide.read_text()
    for name, content in (("from the rig", prices.from_rig()), ("prices", prices.report()),
                          ("made parts", made_table()), ("calculations", calc.report()), ("room", room_table()),
                          ("zone", calc.zone_table()), ("knee", calc.knee_table())):
        page = fill(page, name, content)
    for name, content in (("heights", calc.height_table()), ("how tight", tight_table()), ("zone", calc.zone_table())):
        steps = fill(steps, name, content)
    for step, found in m.by_step().items():
        steps = fill(steps, f"parts for step {step}", parts_table(found))
    return {HERE / "bill.json": as_json(prices.bill()), HERE / "constants.json": as_json(calc.constants()),
            readme: page, guide: steps}


def files(only_check: bool) -> list[str]:
    """Writes the files, or with only_check says which are out of date."""
    stale = write(m.made_parts(), "stand", check=only_check)
    for path, text in texts().items():
        if path.exists() and path.read_text() == text:
            continue
        if only_check:
            stale.append(str(path.relative_to(ROOT)))
        else:
            path.write_text(text)
    return stale


def main() -> int:
    only_check = "--check" in sys.argv[1:]
    problems = check.run()
    if problems:
        print("\n".join(problems))
        print("leg stand: nothing written, because these checks failed")
        return 1
    stale = files(only_check)
    if stale:
        print("out of date, run python -m cad.stand.build:\n  " + "\n  ".join(stale))
        return 1
    print("leg stand: all checks passed, files are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
