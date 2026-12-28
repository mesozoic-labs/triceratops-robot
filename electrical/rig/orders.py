# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Every order of switching. Whoever sits at the rig may do any of ACTIONS at any time. This program walks through every
state that the rig can get into that way, and looks at each step.

    python -m electrical.rig.orders             the healthy rig, a few seconds
    python -m electrical.rig.orders --failures  the same with every single failure of failures.py, about ten minutes

machine.py plays the rig. It knows only what is steady in the end, so a wrong order that harms by its speed alone (START
while OUTPUT is on) does not show here. mistakes.yaml names it.
"""

from __future__ import annotations

import sys
from collections.abc import Callable

from electrical.rig import failures
from electrical.rig.machine import LIT, Failure, Machine
from electrical.rig.net import Rig, load_rig


def away(m: Machine, what: str, gone: bool) -> Machine:
    """A supply, or the computer's cable, goes away or comes back."""
    now = set(m.failure.off) - {what} | ({what} if gone else set())
    return m.breaks(m.failure.without(tuple(sorted(now))))


def motor(m: Machine, plug: bool) -> Machine:
    m.plug = plug
    return m.settle()


ACTIONS: dict[str, Callable[[Machine], Machine]] = {
    "USB in": lambda m: away(m, "USB", False), "USB out": lambda m: away(m, "USB", True),
    "computer back": lambda m: away(m, "computer", False), "computer frozen": lambda m: away(m, "computer", True),
    "24 V on": lambda m: away(m, "PS2", False), "24 V off": lambda m: away(m, "PS2", True),
    "48 V supply on": lambda m: away(m, "PS1", False), "48 V supply off": lambda m: away(m, "PS1", True),
    "OUTPUT on": lambda m: m.switch(True), "OUTPUT off": lambda m: m.switch(False),
    "permit": Machine.select, "permit back": Machine.deselect, "clear the fault": Machine.clear, "arm": Machine.arm,
    "START down": lambda m: m.press("S2"), "START up": lambda m: m.release("S2"),
    "red button pressed": lambda m: m.press("S0"), "red button back": lambda m: m.release("S0"),
    "motor plugged in": lambda m: motor(m, True), "motor pulled out": lambda m: motor(m, False)}


# With a failure in the rig these four are left out. The first two do the same as OUTPUT, and the motor stays plugged in
DULL = ("48 V supply on", "48 V supply off", "motor plugged in", "motor pulled out")


def look(before: Machine, m: Machine) -> list[str]:
    """What must never happen, whatever somebody does."""
    out = []
    there = m.power or m.voltmeter > LIT
    if there and "S0" in m.moved | m.hands:
        out.append("power while the red button is pressed")
    if there and not m.permit:
        out.append("power without the board's permit")
    if "K1" in m.moved and "K1" not in before.moved and "S2" not in m.hands:
        out.append("the contactor closes without a hand on START")
    if m.chatters:
        out.append("the contactor chatters")
    if m.blown - before.blown:
        out.append(f"{', '.join(sorted(m.blown - before.blown))} blows")
    if m.net.limited:
        out.append(f"{', '.join(sorted(m.net.limited))} at its current limit")
    if "CONTACTOR_STUCK" in m.faults and "CONTACTOR_STUCK" not in before.faults:
        out.append("the board reports CONTACTOR_STUCK")
    return out + m.too_much()


def walk(w: Rig, failure: Failure = Failure(), enough: float = float("inf")) -> tuple[int, dict[str, tuple[str, ...]]]:
    """The number of states, and for each thing that must never happen the shortest way that leads to it. The walk ends
    when it has found `enough` of them."""
    def name(m: Machine) -> tuple:
        return (frozenset(m.moved), frozenset(m.hands), frozenset(m.blown), m.mode, m.faults, m.opened, m.jammed,
                m.output, m.failure.off, m.plug)
    healthy = failure == Failure()
    actions = {n: act for n, act in ACTIONS.items() if healthy or n not in DULL}
    first = Machine(failure.without(("PS1", "PS2", "USB") if healthy else ("PS2", "USB")), w, plug=not healthy)
    todo, known, found = [(first, ())], {name(first)}, {}
    while todo and len(found) < enough:
        after = []
        for m, way in todo:
            for action, act in actions.items():
                then = act(m.twin())
                for text in look(m, then):
                    found.setdefault(text, (*way, action))
                if name(then) not in known:
                    known.add(name(then))
                    after.append((then, (*way, action)))
        todo = after
    return len(known), found


def main() -> int:
    w, bad = load_rig(), 0
    some = [Failure()]
    if "--failures" in sys.argv[1:]:                    # supplies that are off and cables that are out: see ACTIONS
        some += [f for f in failures.list_of_failures(w) if not f.off]
    for f in some:
        states, found = walk(w, f)
        bad += f == Failure() and bool(found)
        print(f"{f.text}: {states} states", *(f"   {what}: {', '.join(way)}" for what, way in found.items()), sep="\n",
              flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
