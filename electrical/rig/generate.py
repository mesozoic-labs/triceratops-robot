# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Writes every picture and every table of the motor rig's wiring that is made from the data in this folder.

    python -m electrical.rig.generate             about 30 seconds
    python -m electrical.rig.generate --check     write nothing, fail if a file is out of date

Tables stand in the documents between <!-- table: NAME --> and <!-- end -->. Everything outside these marks is written
by hand.
"""

from __future__ import annotations

import re
import sys
from collections.abc import Callable, Iterator
from concurrent.futures import ProcessPoolExecutor

from electrical.rig import circuits, overview, pictures, tables
from electrical.rig.net import load_rig
from robot.definition import ROOT

PICTURES = "docs/guide/images/rig-wiring"
DOCUMENTS = ("docs/guide/05-wire-the-rig.md", "electrical/rig/README.md")
MARK = re.compile(r"(<!-- table: ([\w-]+) -->\n)(.*?)(<!-- end -->)", re.S)


def drawings() -> dict[str, Callable[[], str]]:
    w = load_rig()
    steps = {f"step-{s['id']}": lambda n=s["id"]: pictures.step(w, n) for s in w.data["steps"]}
    return steps | {
        "blocks": lambda: overview.blocks(w, "The motor rig: what is joined with what"),
        "table": lambda: overview.table(w, "Where everything stands on the table, seen from above"),
        "plug": lambda: overview.plug("The motor's two plugs, XT30(2+2)"),
        "box-layout": lambda: pictures.layout(w, "The mounting plate, seen from the front. Sizes in mm"),
        "box-holes": lambda: pictures.holes(w, "Holes in the walls and in the door, seen from inside the open box"),
        "all-wires": lambda: pictures.whole(w, "plate", "All wires inside the box"),
        "circuit-48v": lambda: circuits.power(w, "48 V: from the supply to the motor").s.render(),
        "circuit-stop": lambda: circuits.stop(w, "24 V: stop button, relays and the contactor's coil").s.render(),
        "circuit-teensy": lambda: circuits.teensy(w, "The Teensy and its modules").s.render(),
    }


def picture(name: str) -> str:
    return drawings()[name]()


def documents() -> Iterator[tuple[str, str]]:
    """The documents with fresh tables."""
    fresh = tables.tables()
    for path in DOCUMENTS:
        text = (ROOT / path).read_text()

        def new(m: re.Match) -> str:
            if m[2] not in fresh:
                raise ValueError(f"{path}: there is no table {m[2]}")
            return f"{m[1]}{fresh[m[2]]()}\n{m[4]}"
        yield path, MARK.sub(new, text)


def outputs() -> Iterator[tuple[str, str]]:
    with ProcessPoolExecutor(2) as pool:
        for name, text in zip(drawings(), pool.map(picture, drawings())):
            yield f"{PICTURES}/{name}.svg", text
    yield from documents()


def main() -> int:
    check, stale = "--check" in sys.argv, []
    for path, text in outputs():
        target = ROOT / path
        if target.exists() and target.read_text() == text:
            continue
        stale.append(path)
        print(f"{'OUT OF DATE' if check else 'wrote'} {path}")
        if not check:
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(text)
    if not stale:
        print("everything is up to date")
    elif check:
        print("\nRun `python -m electrical.rig.generate` and commit the result.")
    return 1 if check and stale else 0


if __name__ == "__main__":
    sys.exit(main())
