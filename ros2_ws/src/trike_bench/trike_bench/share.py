# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""share: puts everything that a rig or a robot has measured into measurements/NAME/, ready to be sent to the project.

It copies the calibration file, the report and all recordings (packed) and removes nothing. No program reads anything from
that folder by itself, so nobody who downloads the project works with somebody else's numbers by mistake.
"""

from __future__ import annotations

import gzip
import re
import shutil
from pathlib import Path

from .board import Trouble
from .book import Book, load

EVERYBODY = ("rig", "my-rig", "leg", "my-leg", "robot", "practice", "test", "template")      # names from our own texts
PIECES = ("run.yaml", "result.yaml", "events.csv")
FORM = "https://github.com/mesozoic-labs/triceratops-robot/issues/new/choose"
FORM_TAKES = 25             # MB. GitHub takes no larger ZIP file in a form


def options(parser) -> None:
    parser.add_argument("--as", dest="new_name", default="", help="the name under which it goes to the project, such as "
                        "rig-blue")


def renamed(text: str, name: str) -> str:
    return re.sub(r"(?m)^robot: .*$", f"robot: {name}", text, count=1)


def goal(book: Book, home: Path, new_name: str) -> Path:
    """measurements/NAME, if this name may be used."""
    if not book.path.exists():
        raise Trouble(f"There is no {book.path}. Is the name right?")
    if book.content.get("synthetic"):
        raise Trouble("These numbers come from the virtual board. They say nothing about a real motor, so keep them.")
    if not book.is_ours():
        raise Trouble(f"{book.path} was not made on this computer. Whoever measured it should send it.")
    name = new_name or book.path.stem
    if name.lower() in EVERYBODY or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{2,39}", name):
        raise Trouble(f"Everybody's rig may be called '{name}'. Choose a name of 3 to 40 letters, digits and hyphens that "
                      "nobody else has, for example: python -m trike_bench share --as rig-blue")
    place = home / "measurements" / name
    if place.exists() and not ((place / f"{name}.yaml").exists() and
                               book.is_ours(load(place / f"{name}.yaml"))):
        raise Trouble(f"{place} holds measurements of somebody else. Choose another name: --as NAME")
    return place


def share(book: Book, runs: Path, home: Path, new_name: str, report: str) -> str:
    """Copies everything and says how to send it."""
    place = goal(book, home, new_name)
    name, copied = place.name, 0
    place.mkdir(parents=True, exist_ok=True)
    (place / f"{name}.yaml").write_text(renamed(book.path.read_text(encoding="utf-8"), name), encoding="utf-8")
    (place / "report.md").write_text(report.replace(f"calibration/{book.path.name}", f"{name}.yaml"), encoding="utf-8")
    for run in sorted(p.parent for p in runs.glob("*/run.yaml")):
        there = place / run.name
        if load(run / "run.yaml").get("synthetic"):
            continue
        copied += not there.exists()
        there.mkdir(exist_ok=True)
        for piece in PIECES:        # every time: somebody may have written a note into run.yaml since then
            if (run / piece).exists():
                text = (run / piece).read_text(encoding="utf-8")
                (there / piece).write_text(renamed(text, name) if piece == "run.yaml" else text, encoding="utf-8")
        if (there / "samples.csv.gz").exists():
            continue
        if (run / "samples.csv").exists():
            with (run / "samples.csv").open("rb") as plain, (there / "samples.csv.gz").open("wb") as file:
                # Without name and time, so that the same recording always gives the same file
                with gzip.GzipFile("", "wb", 6, file, mtime=0) as packed:
                    shutil.copyfileobj(plain, packed)
        elif (run / "samples.csv.gz").exists():
            shutil.copy(run / "samples.csv.gz", there)
    size = sum(f.stat().st_size for f in place.rglob("*") if f.is_file()) / 1e6
    who = book.content.get("who")
    lines = [f"Copied into {place}: the calibration file, the report and {copied} new recordings. In all {size:.0f} MB.",
             "Everything in it becomes public" + (f", also the name '{who}'." if who else ".")
             + " Look through it. If something was unusual in a run, write it into its run.yaml in bench_data/, under note, "
             "and do `share` once more.",
             "With Git: put this folder on a branch of your own and open a pull request.",
             f"Without Git: pack the folder as a ZIP file and drop it into the form \"Test results\": {FORM}"]
    if size > FORM_TAKES:
        big = sorted(place.glob("*/samples.csv.gz"), key=lambda p: -p.stat().st_size)[:5]
        lines.append(f"The form takes {FORM_TAKES} MB. Leave these recordings out there, and say so: "
                     + ", ".join(p.parent.name for p in big))
    return "\n".join(lines)
