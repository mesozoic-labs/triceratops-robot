"""Makes every file that belongs to the bench from the model.

    python -m cad.bench.build            run the checks, then write what has changed
    python -m cad.bench.build --check    run the checks and say which files are out of date; writes nothing

It writes machine/bench/ and print/bench/ (what a workshop gets), cad/bench/bill.json (what to make and to buy),
cad/bench/constants.json (numbers for the test programs), two parts of cad/bench/README.md and the tables in
docs/guide/04-build-the-bench.md. Text between two marker comments is written by this program: change the model, not the
text. The pictures have their own command, cad.bench.pictures.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from cad.common.export import slug, write
from robot.definition import ROOT

from . import calc, check
from . import model as m

HERE = Path(__file__).parent
GUIDE = ROOT / "docs/guide/04-build-the-bench.md"
VIEWS = {"TR-B-111": ("bottom (-z)",), "TR-B-112": ("bottom (-z)",)}


def fill(text: str, name: str, content: str) -> str:
    """Replaces what stands between the two markers of this name."""
    start, end = f"<!-- made by cad/bench/build.py: {name} -->", f"<!-- end: {name} -->"
    before, rest = text.split(start)
    return f"{before}{start}\n\n{content}\n\n{end}{rest.split(end)[1]}"


def parts_table(found: dict[str, tuple[int, str]]) -> str:
    return calc.table(("Quantity", "Part", "What it is"), [(n, f"`{key}`", text) for key, (n, text) in found.items()])


def made_table() -> str:
    """The parts to make, each with a link to its drawing or, if it is printed, to the mesh that GitHub shows in 3D."""
    how = {"mill": "milled", "turn": "turned", "cut": "laser cut", "rout": "routed", "print": "printed"}
    rows = []
    for part in m.made_parts():
        printed = part.process == "print"
        link = f"../../print/bench/{slug(part)}.stl" if printed else f"../../machine/bench/{slug(part)}.pdf"
        rows.append((f"[{part.number}]({link})", part.name, part.quantity, f"{part.material}, {how[part.process]}",
                     f"{1000 * part.mass_kg:,.0f} g"))
    return calc.table(("Number", "Part", "Quantity", "Material", "Mass each"), rows)


def texts() -> dict[Path, str]:
    """The text files as they should be."""
    readme = HERE / "README.md"
    page = fill(fill(readme.read_text(), "made parts", made_table()), "calculations", calc.report())
    out = {HERE / "bill.json": as_json(m.bill()), HERE / "constants.json": as_json(calc.constants()), readme: page}
    if GUIDE.exists():                  # the model does not need the chapter
        out[GUIDE] = fill(GUIDE.read_text(), "tightening", calc.tightening())
        for step, found in m.by_step().items():
            out[GUIDE] = fill(out[GUIDE], f"parts for step {step}", parts_table(found))
    return out


def as_json(data: dict) -> str:
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def files(only_check: bool) -> list[str]:
    """Writes the files, or with only_check says which are out of date."""
    stale = write(m.made_parts(), "bench", check=only_check, flat=m.FLAT, views=VIEWS)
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
        print("bench: nothing written, because these checks failed")
        return 1
    stale = files(only_check)
    if stale:
        print("out of date, run python -m cad.bench.build:\n  " + "\n  ".join(stale))
        return 1
    print("bench: all checks passed, files are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
