# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""One failure at a time: every wire, contact, relay, fuse, resistor and module of the rig, and every two cores that can
touch. What happens to the motor's power, does the emergency stop still cut it, and who notices?

    python -m electrical.rig.failures           the table, and what is wrong with it

machine.py plays the rig. Four questions for every failure:
  works     A motor works when it happens. Is the power still on?
  stop      The emergency stop is pressed. The power must go, except for the cases in EXCEPTIONS.
  again     It is released and the fault cleared. The power must stay away until START.
  harm      Does the Teensy get more than it stands, then, during the day's test or when the 24 V come (awake)?
And then the day's test (DAY) with this failure in the rig: the first step that looks different is where it is found.
What that test cannot see must be found by the tests without power.
"""

from __future__ import annotations

import sys
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations

from electrical.rig import meter, solve
from electrical.rig.machine import Failure, Machine
from electrical.rig.net import Rig, load_rig

MAINS = (("K1.1", "K1.2"), ("K1.3", "K1.4"), ("K1.5", "K1.6"))
OUTSIDE = ("C03", "C21", "C09", "C10")                  # cables that can be crushed or cut. Their cores may touch

# Failures that the emergency stop does not cover, with the reason. The chapter and README.md name them.
EXCEPTIONS = {
    "K1 stays closed: welded or jammed": "the only contactor of the rig",
    "The button of S0 turns, but its two contacts do not follow": "both contacts hang on one button",
}

# The test at the start of a day. (name, what to do, what must be seen). watch.py leads through it.
DAY: tuple[tuple[str, Callable[[Machine], Machine], str], ...] = (
    ("switch on", lambda m: m, "stop: no, contactor: open"),
    ("START without permit", lambda m: m.start(), "nothing moves"),
    ("permit", lambda m: m.select(), "one relay clicks, the contactor stays open"),
    ("START", lambda m: m.start(), "the contactor closes"),
    ("permit taken back", lambda m: m.deselect(), "the contactor opens"),
    ("permit and START again", lambda m: m.select().start(), "the contactor closes"),
    ("OUTPUT on", lambda m: m.switch(True), "voltmeter and board show 48 V"),
    ("emergency stop", lambda m: m.press("S0"), "the contactor opens, the voltmeter goes dark, stop: yes"),
    ("release it", lambda m: m.release("S0"), "nothing starts, stop: no"),
)


@dataclass(frozen=True)
class Result:
    failure: Failure
    works: str                      # what happens while a motor works
    stopped: bool                   # the emergency stop takes the power
    stays_off: bool                 # and it does not come back by itself
    harm: dict[str, tuple[float, float]]        # terminals of the Teensy that get more than they stand: V, and A
    found: str                      # the step of DAY, or the tests without power that find it


def list_of_failures(w: Rig) -> Iterator[Failure]:
    for x in w.wires.values():
        if x.awg == 28:
            continue                                    # the USB cable: see below
        yield Failure(f"{x.id}", cut=(x.id,), group="wire")
    yield Failure("USB cable pulled, or the computer is off", off=("USB",), group="part")
    yield Failure("The computer freezes, or its program is killed", off=("computer",), group="part")
    for c in w.contacts():
        pair = (c.a, c.b)
        if pair in MAINS:                               # one that welds holds the other two: "K1 stays closed" below
            yield Failure(f"{c.name} does not close", opened=(pair,), group="contact")
            continue
        yield Failure(f"{c.name} stays open", opened=(pair,), group="contact")
        yield Failure(f"{c.name} stays closed", closed=(pair,), group="contact",
                      shown="no test: boiling water, once a year" if c.by == "TH1" else "")
    yield Failure("K1 stays closed: welded or jammed", held=("K1",), group="part")
    yield Failure("K1 does not close any more", dead=("K1",), group="part")
    yield Failure("The button of S0 turns, but its two contacts do not follow", dead=("S0",),
                  closed=(("S0.11", "S0.12"), ("S0.21", "S0.22")), group="part")
    for n, job in (("1", "stop request"), ("2", "feedback"), ("3", "permit")):
        yield Failure(f"Relay {n} ({job}) stays on", held=(f"KR.{n}",), group="part")
        yield Failure(f"Relay {n} ({job}) stays off", dead=(f"KR.{n}",), group="part")
    for d, v in w.devices.items():
        if v["kind"] == "resistor":
            yield Failure(f"{d} is broken", ohms=((d, 1e12),), group="part")
            yield Failure(f"{d} has a short", ohms=((d, 0.01),), group="part")
        if v["kind"] == "fuse":
            yield Failure(f"{d} blows", blown=(d,), group="part")
    yield Failure("D1 is broken", ohms=(("D1", 1e12),), group="part")
    yield Failure("D1 has a short", parts=(solve.Part("resistor", "D1.+", "D1.-", 0.02),), group="part")
    yield Failure("The voltmeter H3 stays dark", dead=("H3",), group="part")
    yield Failure("The 24 V adapter gives nothing", off=("PS2",), group="part")
    yield Failure("The 48 V supply gives nothing", off=("PS1",), group="part")
    yield Failure("Somebody turns the supply up to 60 V, and its own limit of 52 V fails", supply=60.0, group="part")
    yield Failure("The Teensy hangs, its permit stays on", stuck=True, group="part")
    yield Failure("The Teensy hangs, its permit is off", stuck=False, group="part")
    short = solve.Part("resistor", "U2.BR2", "U2.OUT-", 0.02)
    yield Failure("The clamp's switch has a short: the brake resistor is always on", parts=(short,), group="part")
    yield Failure("The clamp's diode has a short", parts=(solve.Part("resistor", "U2.IN+", "U2.OUT+", 0.002),),
                  group="part")
    yield Failure("The clamp lets nothing through", parts=(), cut=(701,), group="part")
    yield Failure("The clamp burns nothing: broken, or switched off by its own temperature switch", group="part",
                  shown="no test: the first braking, see above")
    # two cores of a cable outside the box, a core and the frame
    for cable in OUTSIDE:
        cores = [x for x in w.wires.values() if x.cable == cable]
        for a, b in combinations(cores, 2):
            yield Failure(f"{cable}: {a.id} touches {b.id}", shorts=((a.start, b.start),), group="core")
        for a in cores:
            if a.start not in ("PS1.EARTH",):
                yield Failure(f"{cable}: {a.id} touches the frame", shorts=((a.start, "FRAME.stud"),), group="core")
    # neighbors in one row of terminals, as they stand on the real part
    for d in ("K1", "XS", "XM", "TA"):
        for side in ("top", "bottom"):
            row = [str(t) for t in w.devices[d].get(side, [])]
            for a, b in zip(row, row[1:]):
                if w.at(f"{d}.{a}") and w.at(f"{d}.{b}"):
                    one, two = (a, b) if d != "K1" else sorted((a, b), key=lambda t: (t[0] == "A", len(t), t))
                    yield Failure(f"{d}: {one} touches {two}", shorts=((f"{d}.{a}", f"{d}.{b}"),), group="neighbor")
    # The relay module: nobody knows which terminals are neighbors, so every two on its input and on its output side
    own = w.terminals("KR")
    for row in ([t for t in own if "-" not in t], [t for t in own if "-" in t]):
        for a, b in combinations(row, 2):
            if not {w.net(f"KR.{a}"), w.net(f"KR.{b}")} == {w.net(f"KR.{a}")}:
                yield Failure(f"KR: {a} touches {b}", shorts=((f"KR.{a}", f"KR.{b}"),), group="neighbor")


@lru_cache
def healthy(w: Rig) -> Machine:
    """The rig with a working motor."""
    m = Machine(w=w).select().start().switch(True).arm()
    if not (m.power and m.mode == "ACTIVE"):
        raise ValueError("the healthy rig does not start")
    return m


def at_work(failure: Failure, w: Rig) -> Machine:
    """A motor works, and then the failure comes."""
    return healthy(w).twin().breaks(failure)


def in_words(m: Machine) -> str:
    if m.chatters:
        return "the contactor chatters"
    if not m.power:
        return "power goes off"
    if m.failure.stuck:                                 # no more messages, and then the chip's watchdog restarts it
        return "motor stops, power goes off after 1 s"
    if m.mode == "FAULT" or not m.answers:              # without messages the motor cuts itself off after 50 ms
        return "motor stops, power stays on"
    return "nothing, it goes on working"


@lru_cache
def healthy_day() -> tuple:
    return day(Failure(), load_rig())


def day(failure: Failure, w: Rig) -> tuple:
    return play(failure, w)[0]


def play(failure: Failure, w: Rig) -> tuple[tuple, Machine]:
    """The day's test with this failure in the rig from the start: what is seen in each step, and the rig after it."""
    m, out = Machine(failure, w), []
    for _, action, _ in DAY:
        out.append(action(m).seen())
    return tuple(out), m


def awake(failure: Failure, w: Rig) -> Machine:
    """The failure is there from the start. The 24 V come while the red button is pressed and START held, then somebody
    turns the button back. Relays 1 and 2 leave the pins 2 and 3 of the Teensy open for a moment, and whatever touches
    these wires reaches the pins. orders.py --failures finds no other way that does more harm."""
    m = Machine(failure.without(("PS2",)), w).press("S0").press("S2")
    return m.breaks(failure).select().release("S0").release("S2")


def study(failure: Failure, w: Rig) -> Result:
    m = at_work(failure, w)
    works = in_words(m)
    m.press("S0")
    stopped = not m.power
    m.release("S0")
    off = not m.power
    m.clear()
    off &= not m.power
    looks, after = play(failure, w)
    harm: dict[str, tuple[float, float]] = {}
    for t, one in (pair for x in (m, after, awake(failure, w)) for pair in x.over.items()):
        harm[t] = max(harm.get(t, (0.0, 0.0)), one, key=lambda x: abs(x[0]))
    different = [name for (name, _, _), a, b in zip(DAY, looks, healthy_day()) if a != b]
    if different:
        found = different[0]
    else:
        rows = list(dict.fromkeys(r.row["id"] for r in meter.cold(w, failure) if not r.good))
        found = ", ".join(rows)
    return Result(failure, works, stopped, off, harm, found)


def problems(r: Result) -> list[str]:
    out = []
    if not r.stopped and r.failure.text not in EXCEPTIONS:
        out.append(f"{r.failure.text}: the emergency stop does not take the power")
    if r.stopped and r.failure.text in EXCEPTIONS:
        out.append(f"{r.failure.text}: is listed as an exception, but the emergency stop works")
    return out


@lru_cache
def results() -> tuple[Result, ...]:
    w = load_rig()
    return tuple(study(f, w) for f in list_of_failures(w))


def main() -> int:
    bad = 0
    for r in results():
        harm = ", ".join(f"{t}: {volt:.1f} V, {1000 * amps:.3g} mA" for t, (volt, amps) in r.harm.items())
        print(f"{r.failure.group:8} {r.failure.text:72.72} {r.works:28} stop {'ok' if r.stopped else 'NO'}  "
              f"again {'no' if r.stays_off else 'YES'}  {r.found or '-'}{'   ' + harm if harm else ''}")
        for p in problems(r):
            bad += 1
            print("   PROBLEM", p)
    print(f"{len(results())} failures, {bad} problems")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
