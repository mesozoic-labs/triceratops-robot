"""Looks up every part in the open copy of the catalog that the maker JLCPCB fits boards from, and writes catalog.yaml.

    git clone --depth 1 --branch gh-pages https://github.com/yaqwsx/jlcparts FOLDER
    python -m electrical.pcb.catalog FOLDER

catalog.yaml is the evidence that a part number exists, is still made and is in stock, and what a part costs. Run this
again before an order: stock and prices change every day.
"""

from __future__ import annotations

import gzip
import json
import subprocess
import sys
from functools import lru_cache
from pathlib import Path

import yaml

from electrical.boards import types

CATALOG = Path(__file__).with_name("catalog.yaml")
HEAD = """\
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

# What the catalog of LCSC and JLCPCB says about every part that parts.yaml names. Written by electrical/pcb/catalog.py.
# class:  Basic and Preferred parts stand ready at the machine. Extended ones cost a fee per type and order.
# status: Active means that the maker still makes the part.
# price:  US dollars for one piece, from this quantity on.
# says:   the ratings in the words of the catalog.
"""


def wanted() -> dict[str, str]:
    """Supplier's number -> maker's number, for the parts on the board and the plugs that go on them."""
    out = {t["lcsc"]: t["number"] for t in types().values() if "lcsc" in t}
    return out | {t["mate"]["lcsc"]: t["mate"]["number"] for t in types().values() if "mate" in t}


@lru_cache
def load_catalog() -> dict:
    return yaml.safe_load(CATALOG.read_text())


def main() -> int:
    folder = Path(sys.argv[1])
    words = json.loads(gzip.decompress((folder / "data/attributes-lut.json.gz").read_bytes()))
    left, found = wanted(), {}
    for file in sorted(folder.glob("data/components-*.jsonl.gz")):
        lines = gzip.open(file, "rt")
        place = json.loads(next(lines))             # name of a field: its place in the lines that follow
        for line in lines:
            if line[2:line.index('"', 2)] not in left:
                continue
            part = json.loads(line)
            told = {}
            for n in part[place["attributes"]]:
                name, what = words[n]
                told[name] = next(iter(what["values"].values()))[0] if isinstance(what, dict) else what
            steps = {p["qFrom"]: p["price"] for p in part[place["price"]] if p["qFrom"] <= 1000}
            found[part[place["lcsc"]]] = {
                "number": part[place["mfr"]], "maker": told.get("Manufacturer", ""),
                "class": told.get("Basic/Extended", ""),
                "status": told.get("Status", ""), "package": str(told.get("Package", "")),
                "stock": part[place["stock"]], "price": steps, "says": " ".join(part[place["description"]].split())}
    commit = subprocess.run(["git", "-C", folder, "log", "-1", "--format=%h %cs"], capture_output=True,
                            text=True).stdout.split()
    data = {"source": "https://github.com/yaqwsx/jlcparts", "commit": commit[0], "date": commit[1],
            "parts": {n: found[n] for n in sorted(found, key=lambda n: int(n[1:]))}}
    CATALOG.write_text(HEAD + yaml.safe_dump(data, sort_keys=False, allow_unicode=True, width=1000,
                                             default_flow_style=None))
    for n in sorted(set(left) - set(found)):
        print(f"{n} ({left[n]}) is not in the catalog")
    print(f"{len(found)} of {len(left)} parts found, catalog of {commit[1]}")
    return 0 if len(found) == len(left) else 1


if __name__ == "__main__":
    sys.exit(main())
