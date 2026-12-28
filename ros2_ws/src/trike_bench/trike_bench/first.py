# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""first-motion: the very first run of a motor.

Everything that comes later rests on three things that only the motor itself can show. It tells its angle while it gets
orders. It comes to rest when it is told to let go, whatever it was doing. And it switches itself off when nobody talks
to it. Until they are written down, the tools do nothing else with this motor, and the board holds it to its first
limit, 3 N·m (X4) or 6 N·m (X6), and to 20 rpm.
"""

from __future__ import annotations

import functools
import math
from collections import deque
from collections.abc import Callable

import numpy as np

from . import link_messages as msg
from . import rig
from .arm import NOMINAL, motion, provisional, readings
from .board import Stopped, Trouble
from .book import Book, Grave
from .log import Run
from .robot import CONTROL
from .session import RPM, Session, first_torque, smooth, speed, torque

TURNING = 0.5       # rad/s, 5 rpm. Then the motor is told to let go
STILL = 0.005       # rad within a quarter of a second. The motor's own angle comes in steps of 0.0002
CREEP = 0.06        # rad/s, half an rpm. The motor tells its speed in steps of 0.017
COAST = 2.0         # s within which friction has stopped a free motor. The easiest one needs 0.3 (calculated)
FIT = 0.05          # that the change of the angle and the motor's own speed may differ over two turns
TOLD = 0.3          # share of the way by its speed that its angle must have changed in the short first push
SILENT = 0.01       # share of answers that may be missing
NOTHING_ELSE = "Do nothing else with this motor, and send us the folder of this run."
MAY_BE_FINE = ("The motor may be fine. Put right what stands above, then do `first-motion` once more. If it says the same "
               "again, send us the folder of this run.")


def turning(s: Session) -> float:
    return abs(s.board.status.slots[0].velocity)


def standing(s: Session) -> Callable[[], bool]:
    """For run(..., until): has the face plate stopped? Both its angle and its speed have to say so, because one of them
    may be an old number. Both are NaN when the motor does not answer, and then nobody knows."""
    seen: deque[tuple[float, float, float]] = deque()

    def check() -> bool:
        now = s.board.port.now()
        seen.append((now, s.board.angle(0), turning(s)))
        while now - seen[0][0] > 0.3:
            seen.popleft()
        _, angles, speeds = zip(*seen)
        return (now - seen[0][0] > 0.25 and float(np.ptp(angles)) < STILL and float(np.mean(speeds)) < CREEP)
    return check


def let_go(s: Session, by: str, ways: list) -> None:
    """A push that grows until the motor turns. Then it is told to let go, and friction has to stop it."""
    most = first_torque(s.motor) - 0.1
    for way in ways:
        push = way()
        with s.armed():
            if not rig.piece(s, "PUSH", most + 0.3, lambda t, push=push: push(min(t, most)),
                             until=lambda: turning(s) > TURNING, by=by):
                continue
            s.board.stream = None
            s.mark("COAST", f"by={by}")
            s.board.request(msg.Action.LIMP)
            stands = s.board.run(COAST, standing(s))
            s.mark("COAST_END")
            s.board.check()
            if not stands:
                raise Grave("PRESS THE RED BUTTON. The motor was told to let go, and it goes on turning. "
                            + NOTHING_ELSE, f"told to let go ({by}), it went on turning", of_motor=True)
        return
    raise Trouble(f"The motor does not turn with {most:g} N·m. Red button, OUTPUT off. When the voltmeter is dark, "
                  "turn the face plate by hand, ten times both ways. Does something hold it, or rub? If it turns, the "
                  "grease was stiff: do `first-motion` once more.")


def in_motion_mode(s: Session, scales: dict, most: float):
    """Unlocks the motor's own motion mode, in which the motor works out the torque. What its numbers mean is not known
    yet. `most`: what the largest number for the torque may mean."""
    provisional(s, scales | {"torque_range": most})
    return lambda value: motion(extra=value, kd=0.5)


def measure(s: Session, o) -> None:
    rig.begin(s, "free", first=True)
    s.person.confirm("The first run of a motor. It turns the bare face plate slowly, a few times, for a minute in all. "
                     f"The board allows it {first_torque(s.motor):g} N·m and 20 rpm, not more. The clear sheet is in its "
                     "place. Keep a hand at the red button, and press it as soon as anything happens that you do not "
                     "expect.")
    s.record("free")
    s.book.take_back(s.serial, ["first_motion"], s.log.folder.name)     # if this run goes wrong, no older one counts
    s.person.tell("First a push that grows until the motor turns. Then it is told to let go. Twice.")
    let_go(s, "torque", [lambda: torque])
    rig.unwind(s)
    choices = readings(rig.model(s))        # the reading that gives the least torque comes first
    scales = {name: values[0] for name, values in choices.items()} | {"velocity_range": NOMINAL["velocity_range"]}
    let_go(s, "motion", [functools.partial(in_motion_mode, s, scales, most) for most in choices["torque_range"]])
    s.drive_on_rig()                        # without the motion mode again
    rig.feel(s, "free", first=True)

    s.person.tell("Next the board falls silent for a fifth of a second while the motor turns, three times. The motor "
                  "has to stop by itself.")
    for _ in range(3):
        with s.armed():
            # Slow, because a heavy rotor without power coasts on for a moment, and that must not look like a failure.
            s.move(2.0, lambda t: speed(min(t, 1.0) * 0.2))
            ack = s.board.request(msg.Action.TEST_TIMEOUT, 0)
            if ack.result != msg.Result.OK:
                raise Trouble(f"The board does not start this test: {msg.Result(ack.result).name}.")
            if not s.board.run(4.0, lambda: s.board.state in (msg.State.OFF, msg.State.FAULT)):
                raise Stopped("The board did not finish the test.")
            s.board.check()

    s.person.tell("At last 5, 10 and 19 rpm, to both sides. Listen.")
    with s.armed():
        for rpm in (5.0, 10.0, 19.0):
            for way in (1.0, -1.0):
                rig.piece(s, "TURN", 3.0, lambda t, v=way * rpm * RPM: speed(smooth(t, 0.0, v, 0.5)), wanted=way * rpm)
                s.move(0.6, lambda t: speed(0.0))
    s.mark("ANSWER", "fine" if s.person.yes("Did it turn evenly to its end each time, without scraping, clicking or "
                                            "knocking?") else "bad")


def share(pieces: list[dict]) -> float:
    """How far it turned by its angle, for each radian by the sum of its speeds."""
    by_angle = sum(abs(d["actual_pos_rad"][-1] - d["actual_pos_rad"][0]) for d in pieces)
    by_speed = sum(abs(np.sum(d["actual_speed_rad_s"][1:] * np.diff(d["t"]))) for d in pieces)
    return float(by_angle / by_speed) if by_speed else math.nan


def switched_off(run: Run, coasts: list[dict]) -> list[bool]:
    """Did it let go by itself each time when the board fell silent? A motor that still works keeps its speed. One that has
    let go is as slow afterwards as when it was told to: a heavy rotor in an easy gear coasts on for a while, and that is
    no fault. The board itself only sees whether three quarters of the speed are gone, and then it says 1."""
    t, heard, turns, found = run["t_us"], run["rx_us"], np.abs(run["actual_speed_rad_s"]), []
    for when, details in run.marks("TIMEOUT_TESTED"):
        last = heard[min(int(np.searchsorted(t, when - 50_000)), len(t) - 1)]       # µs, its last answer before
        before = turns[(heard <= last) & (heard > last - 50_000)].mean()
        again = int(np.argmax(heard > last))
        alone = 1e-6 * (heard[again] - last) - CONTROL["drive_timeout"]
        ordinary = []
        for d in coasts:
            v = np.abs(d["actual_speed_rad_s"])
            since = d["t"] - max(d["t"][v >= before], default=math.nan)
            ordinary += list(v[np.abs(since - alone) < 0.01])
        found.append(details.endswith("1") or bool(turns[again] < 0.5 * (before + np.mean(ordinary or [0.0]))))
    return found


def analyze(run: Run) -> dict:
    why, proven, rows = [], [], []              # proven: this motor is dangerous. why: it may be the rig, or us
    turns = [d for _, d in rig.parts(run, "TURN")]
    pushes = [d for settings, d in rig.parts(run, "PUSH") if settings["by"] == "torque"]
    for settings, d in rig.parts(run, "TURN"):
        late = d["t"] > 1.0
        rows.append({"wanted_rpm": settings["wanted"], "rpm": float(d["actual_speed_rad_s"][late].mean() / RPM),
                     "current_A": float(d["current_A"][late].mean())})
    slow = [r for r in rows if abs(r["rpm"] - r["wanted_rpm"]) > 0.1 * abs(r["wanted_rpm"]) + 0.3]
    if slow:
        why.append("asked for " + ", ".join(f"{r['wanted_rpm']:g}" for r in slow) + " rpm, it turned with "
                   + ", ".join(f"{r['rpm']:.1f}" for r in slow) + ". Something rubs. With the voltmeter dark, turn the "
                   "face plate by hand, ten times both ways: does it touch the sheet, or a screw?")
    told = switched_off(run, [d for _, d in rig.parts(run, "COAST")])
    off = sum(told)
    if len(rows) < 6 or len(told) < 3:
        why.append("it did not come to its end")
        return {"good": False, "why": why, "turns": rows, "stop_here": False}

    # While it gets orders for its torque or its speed, the board asks for its angle in between.
    missing = sum(float(np.ptp(d["drop_count"])) for d in turns + pushes) / sum(len(d["t"]) for d in turns + pushes)
    if missing > SILENT:
        why.append(f"{100 * missing:.1f} of 100 answers are missing. Look at the motor's plug and at the CAN wires")
    if not share(pushes) > TOLD:
        proven.append("while it got orders for its torque, it turned and did not tell its angle")
    fit = share(turns)
    if not abs(fit - 1.0) < FIT:
        proven.append(f"it turned {fit:.2f} times as far as its own speed says. We read one of the two in a wrong scale")
    stops = {}
    for settings, d in rig.parts(run, "COAST"):
        away = np.abs(d["actual_pos_rad"] - d["actual_pos_rad"][-1]) > STILL
        stops[settings["by"]] = float(d["t"][away][-1]) if away.any() else 0.0
        # The run ended when it had stood for 0.25 s by the computer's clock. The board's clock is some ms away from it.
        # With the same 0.25 s here, a good motor of our campaign was "proven" dangerous
        if not np.ptp(d["actual_pos_rad"][d["t"] > d["t"][-1] - 0.2]) < STILL:      # also if it did not answer
            proven.append(f"told to let go ({settings['by']}), it went on turning")
    if off < len(told):
        proven.append("it went on turning when the board fell silent")
    if run.marks("ANSWER")[-1:] and run.marks("ANSWER")[-1][1] != "fine":
        why.append("you heard or saw something that should not be there. Look whether the face plate or a screw touches "
                   "something. If the sound comes out of the motor itself, send us a film of it before you go on")
    return {"good": not why and not proven, "why": proven + why, "stop_here": bool(proven), "trouble": "; ".join(proven),
            "missing_answers_percent": 100.0 * missing, "angle_by_speed": fit, "rest_after_s": stops, "switched_off": off,
            "tries": len(told), "ms": round(1000 * CONTROL["drive_timeout"]), "turns": rows}


def say(r: dict) -> list[str]:
    lines = [f"{t['wanted_rpm']:+5.0f} rpm asked for: {t['rpm']:+.1f} rpm, {t['current_A']:+.2f} A" for t in r["turns"]]
    if "angle_by_speed" in r:
        rest = r["rest_after_s"]
        lines += [
            f"1. It tells its angle while it gets orders: {r['missing_answers_percent']:.1f} of 100 answers missing, "
            f"and it turned {r['angle_by_speed']:.2f} times as far as its speed says.",
            "2. It comes to rest when it is told to let go: " + " and ".join(
                f"{seconds:.1f} s after {'a torque' if by == 'torque' else 'its motion mode'}"
                for by, seconds in rest.items()) + ". The program sees only that it stands, not whether it is limp or "
            "holds its place. So no hand goes past the clear sheet before the voltmeter is dark.",
            f"3. It switched itself off when the board fell silent, {r['switched_off']} times out of {r['tries']}."]
    return lines + ([] if r["good"] else [f"STOP HERE. {NOTHING_ELSE}"] if r["stop_here"] else [MAY_BE_FINE])


def keep(book: Book, run: Run, r: dict) -> None:
    book.note(run.about["drive"]["serial"], "first_motion", {"ms": r["ms"]}, run.folder)
