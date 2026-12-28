# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""stops: press the stop button twenty times.

The button cuts the power at once, on the motor rig and on the leg's stand, whatever the board does. That is the test.

The robot needs a delay, or it would fall at every stop: there the board sits down first, brakes every joint for a
second and lets go, and the stop relay cuts the 48 V a little later. A leg that stands and carries weight shows once
that this works (--standing --sit-down). For that its stop relay is set to 1.5 s. Every joint must be at rest before the
power goes, with some time to spare. A leg that hangs may swing longer than that, also a healthy one.

A press counts if the board has seen the button and every joint moved before it. A pin that is still in, or a stop that
the board made by itself, would look like a good one.
"""

from __future__ import annotations

import contextlib
import math
from collections import deque

import numpy as np

from . import leg
from . import link_messages as msg
from .board import Stopped, Trouble
from .kinematics import Angles
from .leg import power_off
from .legmove import Mover
from .log import Run
from .person import between
from .robot import CONTROL, JOINTS
from .session import RPM, Session, smooth, speed

# s in which the contactors have to open without a delay: on the rig one coil and its spring (estimated), on the leg the
# stop relay and two contactors, 0.07 s at the slowest (calculated, electrical/stop_circuit.md)
AT_ONCE = 0.2
SPARE = 0.2                         # s between rest and the end of the power (bench plan, B8)
DELAY = CONTROL["sit_time"] + SPARE, 1.8    # s: what a stop relay may take that is set to 1.5 s, as in chapter 12
MOVED, LATELY = math.radians(2.0), 2.0      # every joint has to move by so much in the last 2 s before the press
REST = math.radians(1.0)            # a joint rests while it stays this close to where it is when the power goes
SWAY = math.radians(6.0)


def options(parser) -> None:
    parser.add_argument("--times", type=between(1, 100, int), default=20, help="how often you press (20)")
    parser.add_argument("--button", default="red button", help="which one, if there are several, in quotes")
    parser.add_argument("--sit-down", action="store_true", help="with --standing: the leg's stop relay is set to "
                        "1.5 s, as on the robot, and every joint has to be at rest before the power goes")
    parser.add_argument("--standing", action="store_true", help="with --sit-down, in setup C of the stand: the leg "
                        "stands up and carries the carriage before each press")


# --- what the person and the leg do -----------------------------------------------------------------------------------


def measure(s: Session, o) -> None:
    bench = s.profile == "bench"
    if bench:
        from . import rig
        if o.standing or o.sit_down:
            raise Trouble("--standing and --sit-down are for a leg.")
        rig.begin(s, "free")
        what, go = "The bare face plate turns to and fro with 10 rpm", turn
    elif o.standing:
        if not o.sit_down:
            raise Trouble("Without its delay the stop relay lets the standing leg drop at every press. Set the relay "
                          "to 1.5 s and add --sit-down.")
        s.power()
        leg.check(s)
        what, go = "The leg stands up and carries the carriage. Its four screws are loose (setup C)", stand
    elif o.sit_down:
        raise Trouble("--sit-down goes with --standing, in setup C: python -m trike_bench stops --profile leg "
                      "--standing --sit-down --times 10. A leg that hangs may still swing when the power goes, also a "
                      "healthy one.")
    else:
        s.power()
        what, go = "The leg holds where it is and sways by a few degrees", sway
    relay = "" if bench else f"The stop relay is set to {'1.5' if o.sit_down else '0'} s. "
    again = "OUTPUT off, red button back, START, OUTPUT on" if bench else "you turn it back and press START"
    s.person.confirm(f"{relay}{what}. The program tells you when to press the {o.button}, {o.times} times. Wait a "
                     f"little, now longer, now shorter. After each press: {again}.")
    s.record("free" if bench else "C" if o.standing else "A", button=o.button, times=o.times,
             **({} if bench else {"sit_down": o.sit_down}))
    if not bench:
        while_limp(s, o)
    number, by_itself = 1, 0
    while number <= o.times:
        s.person.tell(f"\n{number} of {o.times}: it {'stands up' if o.standing else 'moves'} now.")
        with contextlib.nullcontext() if bench else leg.clamp_watched(s):
            kind = press(s, o, number, go)
        number += kind in ("seen", "unseen")
        by_itself += kind == "none"
        if by_itself == 3:
            raise Trouble("The board has stopped three times without a button. First find out why.")
        if number <= o.times:
            s.recover()


def while_limp(s: Session, o) -> None:
    """Nothing moves yet. This shows the stop relay alone: the board keeps its permit while the motors are limp."""
    board = s.board
    s.person.tell(f"\nOnce while nothing works, the leg is limp: PRESS THE {o.button.upper()}.")
    s.mark("TRIAL", "number=0")
    if not board.run(120.0, lambda: board.sees(msg.Input.STOP_REQUESTED)):
        raise Trouble("Nobody pressed the button for two minutes, or the board does not see it.")
    seconds, volts = power_off(s)
    s.mark("TRIAL_END", f"number=0 button=seen volts={volts:.1f}")
    part_e = "No motor has moved, and none should before this is right: chapter 12 of docs/guide, part E."
    if seconds > (DELAY[1] if o.sit_down else AT_ONCE):
        waits = "The stop relay still waits. Its switch t belongs on 0 s. " if DELAY[0] < seconds < DELAY[1] else ""
        raise Trouble(f"TOO LATE: the power went off {seconds:.1f} s after the button. {waits}{part_e}")
    if o.sit_down and seconds < DELAY[0]:
        raise Trouble(f"The power went off {seconds:.2f} s after the button. For this test the stop relay has to wait "
                      f"1.5 s, or the leg drops at every press. Its switch t: step E5. {part_e}")
    s.recover()


def press(s: Session, o, number: int, go) -> str:
    """One press. What came of it: seen (by the board), unseen, early (nothing had moved yet), none (nobody pressed)."""
    ready, seen, why = Ready(s, o), False, ""
    s.mark("TRIAL", f"number={number}")
    try:
        with s.armed():
            try:
                go(s, ready)
            except Stopped:
                s.board.run(0.03)       # on the rig the contactor's contact may tell a moment before the button's
                seen = msg.Fault.STOP_REQUEST in msg.Fault(s.board.status.faults)
                raise
            raise Trouble("Nobody pressed the button for two minutes.")
    except Stopped as stopped:          # or the drives have not even started
        why, seen = str(stopped), seen or msg.Fault.STOP_REQUEST in stopped.faults
    _, volts = power_off(s)
    if not ready.asked:
        kind = "early" if seen else "none"
    else:
        kind = "seen" if seen else "unseen" if s.person.yes(f"{why} Did you press the button?") else "none"
    s.mark("TRIAL_END", f"number={number} button={kind} volts={volts:.1f}")
    if kind == "early":
        s.person.tell("That was too early: not every joint had moved. This press does not count.")
    elif kind == "none":
        s.person.tell(f"{why} It was not the button, so it does not count. Look for the reason.")
    return kind


class Ready:
    """Watches the joints while the leg begins to move, and asks for the press as soon as each of them has moved."""

    def __init__(self, s: Session, o) -> None:
        self.s, self.button, self.asked = s, o.button.upper(), False
        self.on_its_way = o.standing            # until it stands
        names = [name for name, _, _ in s.board.slots]
        # The hip roll joint does nothing while a leg stands up
        self.joints = {name: i for i, name in enumerate(names)
                       if s.board.ready([i]) and not (o.standing and roll(name))}
        self.patience = 8.0
        self.seen: deque[tuple[float, list[float]]] = deque()

    def __call__(self) -> bool:
        if self.asked:
            return False
        board, now = self.s.board, self.s.board.port.now()
        self.seen.append((now, [board.angle(i) for i in self.joints.values()]))
        if self.on_its_way:
            return False
        ways = np.ptp([angles for _, angles in self.seen], axis=0)
        still = [name for name, way in zip(self.joints, ways) if way < MOVED]
        if not still:
            self.asked = True
            self.s.mark("READY")
            self.s.person.tell(f"PRESS THE {self.button}.")
        elif now - self.seen[0][0] > self.patience:
            why = ("It stands as high as before. Did it not go down after the last press? The four screws of the "
                   "carriage have to be loose." if len(self.joints) < len(board.slots) else "Is a pin still in?")
            raise Trouble(f"{', '.join(still)} did not move. {why} A press would say nothing about it.")
        return False


def roll(name: str) -> bool:
    return name.endswith("roll")


def turn(s: Session, ready: Ready) -> None:
    """The motor on the rig to and fro."""
    s.move(120.0, lambda t: speed(10.0 * RPM * math.cos(t)), ready)


def stand(s: Session, ready: Ready) -> None:
    """The foot goes straight down until every joint is at zero, and stays there."""
    move = Mover(s)
    limits = [[math.radians(v) for v in JOINTS[name]["soft_deg"]] for name in move.names]
    begin = Angles(*(min(max(a, low + 0.02), high - 0.02) for a, (low, high) in zip(move.angles(), limits)))
    move.to(begin, until=ready)
    x, z = move.leg.in_plane(begin.pitch, begin.flexion)[1]
    top = move.leg.in_plane(0.0, 0.0)[1][1]
    move.path(3.0, lambda t: move.reach(x, smooth(t, z, top, 3.0))._replace(roll=begin.roll), until=ready)
    move.stay(1.0, until=ready)
    ready.on_its_way = False
    move.stay(120.0, until=ready)


def sway(s: Session, ready: Ready) -> None:
    """Every joint of the leg a few degrees to and fro, inside its limits, softly at first."""
    base = s.board.hold()()
    here = [(slot.position, slot.mode) for slot in base.slots[:len(s.board.slots)]]
    middle = []
    for (name, _, _), (angle, _) in zip(s.board.slots, here):
        low, high = (math.radians(v) for v in JOINTS[name]["soft_deg"])
        middle.append(min(max(angle, low + 1.5 * SWAY), high - 1.5 * SWAY))

    begin = s.board.port.now()

    def stream() -> msg.Command:
        t = s.board.port.now() - begin
        for slot, (angle, mode), center in zip(base.slots, here, middle):
            if mode == msg.Mode.IMPEDANCE:
                slot.position = smooth(t, angle, center, 2.0) + SWAY * smooth(t, 0.0, 1.0, 3.0) * math.sin(1.5 * t)
        return base

    s.board.stream = stream
    s.board.run(120.0, lambda: s.board.check(msg.State.ACTIVE) or ready())


# --- what the recording says ------------------------------------------------------------------------------------------


def trials(run: Run) -> list[dict]:
    """Of each press: how long until the contactors were open, and what the joints did before and after it. Number 0 is
    the one with limp motors."""
    waits, standing = run.about["settings"].get("sit_down", False), run.about.get("setup") == "C"
    t_us, names = run["t_us"], list(dict.fromkeys(run["joint"]))
    marks = {name: run.marks(name) for name in ("TRIAL", "TRIAL_END", "INPUT")}
    found = []
    for (begin, _), (end, details) in zip(marks["TRIAL"], marks["TRIAL_END"]):
        told = dict(word.split("=") for word in details.split())
        number, volts = int(told["number"]), float(told["volts"])
        row = {"number": number, "ok": False}
        if told["button"] not in ("seen", "unseen"):
            continue
        found.append(row)
        inputs = [(t, d) for t, d in marks["INPUT"] if begin <= t <= end]
        at = next((t for t, d in inputs if d == "STOP_REQUESTED on"), None)
        gone = next((t for t, d in inputs if d == "CONTACTOR_CLOSED off"), None)
        if at is None or gone is None or told["button"] == "unseen":
            row["problem"] = "the contactors did not open" if gone is None else "the board did not see the button"
            continue
        off = max(gone - at, 0) * 1e-6
        row |= {"power_off_s": float(off), "volts": volts}
        if number == 0:
            row["ok"] = bool(DELAY[0] <= off <= DELAY[1] if waits else off <= AT_ONCE)
            continue

        before, went_on, rest = {}, {}, 0.0
        for name in names:
            mine = (run["joint"] == name) & (t_us >= begin) & (t_us <= end) & ~np.isnan(run["actual_pos_rad"])
            t, angle = t_us[mine], np.unwrap(run["actual_pos_rad"][mine])
            early = (t <= at) & (standing | (t >= at - LATELY * 1e6))
            # A motor without power does not answer any more. Only what it said while it had power counts
            late = (t >= at) & (t <= gone)
            before[name] = math.degrees(np.ptp(angle[early])) if early.any() else 0.0
            if late.any():
                went_on[name] = round(math.degrees(np.abs(angle[t >= at] - angle[late][0]).max()), 1)
                away = np.abs(angle[late] - angle[late][-1]) > REST
                rest = max(rest, (t[late][away].max() - at) * 1e-6 if away.any() else 0.0)
        still = [name for name in names if before[name] < math.degrees(MOVED) and not (standing and roll(name))]
        if still or not names:
            row["problem"] = f"{', '.join(still) or 'no joint'} did not move before the press"
            continue
        row["went_on_deg"] = went_on
        if waits:
            row |= {"rest_s": float(rest), "spare_s": float(off - rest)}
            row["ok"] = bool(CONTROL["sit_time"] <= off <= DELAY[1] and off - rest >= SPARE)
        else:
            row["ok"] = bool(off <= AT_ONCE)
    return found


def analyze(run: Run) -> dict:
    rows, settings = trials(run), run.about["settings"]
    presses = [r for r in rows if r["number"] > 0]
    limp = len(rows) > len(presses) or run.about["profile"] == "bench"
    why = ([] if len(presses) >= settings["times"] else [f"only {len(presses)} of {settings['times']} presses"]) + (
        [] if limp else ["no press while the leg was limp"])
    bad = [r for r in rows if not r["ok"]]
    rises = [float(details.split("rise=")[1]) for _, details in run.marks("BUS")]       # only of a leg
    return {"good": not why, "why": why, "button": settings["button"],
            **({"sit_down": settings["sit_down"]} if "sit_down" in settings else {}), "trials": rows,
            **({"bus_rise_V": max(rises)} if rises else {}),
            "by_itself": sum("button=none" in details for _, details in run.marks("TRIAL_END")),
            "failed": len(bad), "passed": not bad and not why}


def say(r: dict) -> list[str]:
    lines = []
    for t in r["trials"]:
        if "problem" in t:
            text = t["problem"].upper()
        else:
            text = f"power off after {t['power_off_s']:.2f} s"
            if "rest_s" in t:
                text = f"at rest after {t['rest_s']:.2f} s, {text}, {t['spare_s']:.2f} s to spare"
            if t.get("went_on_deg"):
                text += f". The joints went on by {max(t['went_on_deg'].values()):.0f}° at most"
            if not t["ok"]:
                early = r.get("sit_down") and t["power_off_s"] < CONTROL["sit_time"]
                text += ("   TOO EARLY: the leg was still sitting down" if early else
                         "   NOT ENOUGH" if "rest_s" in t and t["power_off_s"] <= DELAY[1] else "   TOO LATE")
        lines.append(f"{t['number'] or 'limp':>4}: {text}")
    presses = [t["ok"] for t in r["trials"] if t["number"]]
    lines.append(f"{sum(presses)} of {len(presses)} presses of the {r['button']} are right."
                 + (" Passed." if r["passed"] else " NOT PASSED. No motor moves again before you know why."
                    if r["failed"] else ""))
    if r.get("by_itself"):
        lines.append(f"The board also stopped {r['by_itself']} times by itself. That needs a reason, too.")
    if "bus_rise_V" in r:
        lines.append(f"The bus voltage rose by {r['bus_rise_V']:.1f} V at most.")
    if r.get("sit_down"):
        if r["failed"]:
            lines.append("Does the carriage slide by hand without a jerk? If it rubs with about 15 N, a third of its "
                         "weight, the hip sinks late, and a good leg fails.")
        lines.append("This was the stop of the robot, with a stop relay that waits 1.5 s. On the leg's stand it must "
                     "not wait. SET ITS SWITCH t BACK TO 0 s NOW.")
    return lines
