# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Keeps the tables of README.md and INTERFACE.md equal to the data that they come from.

    python3 -m electrical.head.pages            writes the tables anew
    python3 -m electrical.head.pages --check    says whether they are of today

A table stands between two marks: <!-- made by pages.py: NAME --> and <!-- end: NAME -->.
"""

from __future__ import annotations

import sys

from electrical.head import bill, check, eyes, order
from electrical.head.circuit import HERE, load
from firmware.head import generate

MARK, END = "<!-- made by pages.py: {} -->", "<!-- end: {} -->"


def rows(head: str, lines: list[str], right: int = 0) -> str:
    """A table in Markdown. right: so many columns at the end are numbers."""
    count = head.count("|") + 1
    sides = ["---"] * (count - right) + ["---:"] * right
    return "\n".join([f"| {head} |", f"| {' | '.join(sides)} |", *(f"| {line} |" for line in lines)])


def loads() -> str:
    tight = sorted(check.loads() + check.faults(), key=lambda r: r.factor / r.needs)[:14]
    return rows("Part | What | Load | Allowed | Factor | We ask for",
                [f"{r.board} {r.ref} | {r.what} | {r.load:.3g} {r.unit} | {r.limit:.3g} {r.unit} | {r.factor:.2f} | "
                 f"{r.needs:.2f}" for r in tight], 4)


def failures() -> str:
    return rows("What is broken | STOP cuts the power | Stays off when STOP is released | The daily test shows it in",
                [f"{what} | {'yes' if cuts else '**no**'} | {'yes' if stays else '**no**'} | {seen}"
                 for what, cuts, stays, seen in check.failures()])


def converters() -> str:
    return rows("Converter | Crossover | Phase margin | In the worst case",
                [f"{name} | {f / 1000:.1f} kHz | {usual:.0f}° | {worst:.0f}°"
                 for name, f, usual, worst in check.loop_cases()], 3)


def fitted() -> str:
    """What the board maker asks for."""
    lines = []
    for count in (2, 5):
        both = [sum(order.price(board, count).values()) for board in load().values()]
        lines.append(f"{count} fitted, 3 bare" if count == 2 else f"{count} fitted")
        lines[-1] += f" | ${both[0]:.0f} | ${both[1]:.0f} | ${sum(both):.0f}"
    return rows("Of five boards of each kind | " + " | ".join(load()) + " | together", lines, 3)


def forces() -> str:
    """How strong a joint gets, with the servo that sits there and with the others that may."""
    data = generate.load()
    safety, own = data["head"]["safety"], data["head"]["joints"]
    lines, seen = [], set()
    for joint in data["joints"]:
        name = joint["name"].removeprefix("left_").removeprefix("right_")
        if name in seen:
            continue
        seen.add(name)
        kinds = own[joint["name"]]["types"]
        for kind in sorted(kinds, key=lambda k: k != joint["model"]):
            force, amps = [*kinds[kind], 0][:2]
            hold, robot = (share * force for share in joint["hold"])
            title = f"`{joint['name']}`" + (f", `right_{name}`" if name != joint["name"] else "")
            title, servo = (title, kind) if kind == joint["model"] else ("", f"or {kind}")
            lines.append(f"{title} | {servo} | {f'{amps:g} A' if amps else 'cannot be limited'} | {force:g} | "
                         f"{hold:.2g} | {robot:.2g} | {safety['held']['soft'] * force:.2g}")
    return rows("Joint | Servo | Its current at most | N·m while it moves fast | while it holds or moves slowly | "
                "while it holds on the robot | after it was held", lines, 5)


def port() -> str:
    """What the head takes out of its port, beside what robot/expression.yaml gives there."""
    amps, head, rails = check.currents(), load()["TR-H-703"], check.EXPRESSION["power"]["rails"]

    def microfarads(net: str) -> float:
        return sum(float(p.what.removesuffix("u")) for p in head.parts.values()
                   if p.symbol.startswith("Device:C") and p.what.endswith("u") and net in p.nets.values())

    lines = []
    for rail, key, more in (("SERVO_12V", "servos", f"{microfarads('SWITCHED_12V'):g} µF behind the head's own switch"),
                            ("ON_5V", "eyes", "what controller, eyes and lights bring along")):
        gives = rails[rail]["ports"]["neck"]
        lines.append(f"`{rail}` | {amps[key]:.2f} A | {gives['amps']:g} A, behind a fuse of {gives['fuse']:g} A | "
                     f"{microfarads(rail):g} µF, and {more} | {'goes' if rails[rail]['stop'] == 'off' else 'stays'}")
    return rows("Rail | The head takes at most | The robot gives | Capacitors in the head | At a stop it", lines)


PAGES = {
    "README.md": {"bill": bill.table, "loads": loads, "failures": failures, "converters": converters,
                  "eyes": eyes.table, "fitted": fitted},
    "INTERFACE.md": {"port": port, "forces": forces},
}


def renewed(page: str) -> str:
    text = (HERE / page).read_text(encoding="utf-8")
    for name, make in PAGES[page].items():
        mark, end = MARK.format(name), END.format(name)
        if text.count(mark) != 1 or text.count(end) != 1:
            raise ValueError(f"{page}: the marks of the table {name} are missing or there twice")
        before, rest = text.split(mark)
        text = f"{before}{mark}\n{make()}\n{end}{rest.split(end)[1]}"
    return text


def stale() -> list[str]:
    return [f"{page} is not of today: run python3 -m electrical.head.pages" for page in PAGES
            if (HERE / page).read_text(encoding="utf-8") != renewed(page)]


def main() -> int:
    if "--check" in sys.argv:
        print("\n".join(stale() or ["up to date"]))
        return 1 if stale() else 0
    for page in PAGES:
        (HERE / page).write_text(renewed(page), encoding="utf-8")
        print(f"wrote {page}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
