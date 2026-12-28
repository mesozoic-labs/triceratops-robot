# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes every file that belongs to the motor rig from the model.

    python -m cad.rig.build             run the checks, then write what has changed
    python -m cad.rig.build --check     run the checks and say which files are out of date; writes nothing

It writes machine/rig/ (what a workshop gets, and the plans for the wooden board), cad/rig/bill.json (what to make and
to buy), cad/rig/constants.json (numbers for the test programs), four parts of cad/rig/README.md, the tables in
docs/guide/04-build-the-rig.md and one in docs/guide/09-test-the-motors.md. Text between two marker comments is written
by this program: change the model, not the text. The pictures have their own command, cad.rig.pictures.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from cad.common.export import slug, write
from robot.definition import ROOT

from . import calc, check, prices
from . import model as m

HERE = Path(__file__).parent
GUIDE = ROOT / "docs/guide/04-build-the-rig.md"
TESTS = ROOT / "docs/guide/09-test-the-motors.md"
HOW = {"cut": "laser cut", "hand": "sawn and drilled by hand"}


def fill(text: str, name: str, content: str) -> str:
    """Replaces what stands between the two markers of this name."""
    start, end = f"<!-- made by cad/rig/build.py: {name} -->", f"<!-- end: {name} -->"
    before, rest = text.split(start)
    return f"{before}{start}\n\n{content}\n\n{end}{rest.split(end)[1]}"


def parts_table(found: dict[str, tuple[int, str]]) -> str:
    return calc.table(("Quantity", "Part", "What it is"), [(n, f"`{key}`", text) for key, (n, text) in found.items()])


def made_table() -> str:
    """The parts to make, each with a link to its drawing."""
    rows = [(f"[{part.number}](../../machine/rig/{slug(part)}.pdf)", part.name, part.quantity,
             f"{part.material}, {HOW[part.process]}", part.stock, f"{1000 * part.mass_kg:,.0f} g")
            for part in m.made_parts()]
    return calc.table(("Number", "Part", "Quantity", "Material", "Sheet", "Mass each"), rows)


def texts() -> dict[Path, str]:
    """The text files as they should be."""
    out = {HERE / "bill.json": as_json(m.bill()), HERE / "constants.json": as_json(calc.constants())}
    readme = HERE / "README.md"
    page = readme.read_text()
    for name, content in (("decision", calc.decision()), ("made parts", made_table()), ("prices", prices.report()),
                          ("calculations", calc.report())):
        page = fill(page, name, content)
    guide = fill(GUIDE.read_text(), "tightening", calc.tightening())
    for step, found in m.by_step().items():
        guide = fill(guide, f"parts for step {step}", parts_table(found))
    return out | {readme: page, GUIDE: guide, TESTS: fill(TESTS.read_text(), "answers", calc.answers())}


def as_json(data: dict) -> str:
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def files(only_check: bool) -> list[str]:
    """Writes the files, or with only_check says which are out of date."""
    stale = write(m.made_parts(), "rig", check=only_check, flat=m.FLAT)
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
        print("motor rig: nothing written, because these checks failed")
        return 1
    stale = files(only_check)
    if stale:
        print("out of date, run python -m cad.rig.build:\n  " + "\n  ".join(stale))
        return 1
    print("motor rig: all checks passed, files are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
