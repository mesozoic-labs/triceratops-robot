# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The free motor: direction, remember and quiet. Which way is plus, does it know where it stands, and can it creep?"""

from __future__ import annotations

import math
import random

import numpy as np

from . import link_messages as msg
from . import rig
from .board import Trouble
from .book import Book
from .log import Run
from .robot import CONTROL
from .session import Session, speed

DEGREE = math.radians(1.0)


# --- direction --------------------------------------------------------------------------------------------------------

def measure_direction(s: Session, o) -> None:
    if not s.person.yes("With the power off: stick a piece of tape on the rim of the face plate, so that you see it "
                        "turn, and put the sheet back. Is it there?"):
        raise Trouble("Without the tape nobody sees which way the plate turns.")
    rig.begin(s, "free")
    s.person.confirm("The motor turns the bare face plate five times by a quarter of a turn, with 7 rpm, sometimes to "
                     "one side and sometimes to the other. Each time you say which way it went.")
    s.record("free", direction_assumed=int(s.board.calibration(0).direction))
    rig.feel(s, "free")
    ways = [1, 1, -1, -1, random.choice((1, -1))]
    random.shuffle(ways)
    for way in ways:
        with s.armed():
            rig.piece(s, "TURN", 2.2, lambda t, way=way: speed(way * 0.75 * min(1.0, t / 0.2)), way=way)
            s.move(0.3, lambda t: speed(0.0))
        answer = s.person.choose("Seen from the side of the face plate, did it turn against the clock (a) or with the "
                                 "clock (c)?", ["a", "c"])
        s.mark("ANSWER", answer)


def analyze_direction(run: Run) -> dict:
    turned = [run.about["settings"]["direction_assumed"] * float(d["actual_pos_rad"][-1] - d["actual_pos_rad"][0])
              for _, d in rig.parts(run, "TURN")]
    answers = [1 if details == "a" else -1 for _, details in run.marks("ANSWER")]
    found = {int(math.copysign(1.0, angle)) * answer for angle, answer in zip(turned, answers)}
    why = []
    if len(answers) < 4 or min(abs(a) for a in turned) < 20 * DEGREE:
        why.append("the motor did not turn as far as it should")
    if len(found) != 1:
        why.append("the answers contradict each other. Take it again, and look at the tape on the face plate")
    return {"good": not why, "why": why, "value": found.pop() if len(found) == 1 else 0, "turns": len(answers)}


def say_direction(r: dict) -> list[str]:
    if not r["value"]:
        return ["Which way is plus is not known."]
    return [f"The motor counts {'up' if r['value'] > 0 else 'down'} when its output turns against the clock, seen from "
            f"the output side: direction {r['value']:+d}."]


def keep_direction(book: Book, run: Run, r: dict) -> None:
    book.note(run.about["drive"]["serial"], "direction", {"value": r["value"]}, run.folder)


# --- remember ---------------------------------------------------------------------------------------------------------

SAME = 0.5                  # degrees that the angle may differ after a power cut (our choice)


def measure_remember(s: Session, o) -> None:
    if not s.person.yes("With the power off: draw a fine pencil line across the rim of the face plate and onto the "
                        "plate behind it, and put the sheet back. Is it there?"):
        raise Trouble("The line is needed. Without it nobody sees whether the motor is wrong.")
    rig.begin(s, "free")
    s.record("free")
    before = rig.own_angle(s)
    s.mark("ANGLE", f"before={before:.6f}")
    s.person.tell("First: does it know its angle after a power cut? Do not touch the face plate.")
    s.off_and_on()
    if not s.board.run(6.0, lambda: s.board.ready([0])):
        raise Trouble("The motor does not answer after the power cut.")
    s.drive_on_rig()
    s.mark("ANGLE", f"after={rig.own_angle(s):.6f}")

    s.person.enter("Second: does it notice when somebody turns it meanwhile? Switch OUTPUT off and press the red "
                   "button. When the voltmeter is dark, lift the sheet out and turn the face plate by hand, by about a "
                   "quarter of a turn. Put the sheet back.")
    s.recover()
    now = rig.own_angle(s)
    s.mark("ANGLE", f"turned={now:.6f}")
    s.mark("QUARTER", "yes" if s.person.yes("Did you turn it about as far as from 12 to 3 on a clock?") else "no")
    s.person.confirm("The motor turns the face plate slowly back to where it believes the line is.")
    rig.feel(s, "free")
    way = s.board.calibration(0).direction * math.remainder(before - rig.own_angle(s), math.tau)
    target = s.board.angle(0) + way
    with s.armed():
        rig.piece(s, "BACK", 30.0, lambda t: speed(max(-0.3, min(0.3, 3.0 * (target - s.board.angle(0))))),
                  until=lambda: abs(target - s.board.angle(0)) < 0.1 * DEGREE)
        s.move(0.5, lambda t: speed(0.0))
    s.mark("ANGLE", f"back={rig.own_angle(s):.6f}")
    s.mark("ANSWER", "fits" if s.person.yes("Do the two halves of the pencil line meet again, to a millimeter?")
           else "off")


def analyze_remember(run: Run) -> dict:
    angles = {k: float(v) for k, v in (details.split("=") for _, details in run.marks("ANGLE"))}
    answers = [details for _, details in run.marks("ANSWER")]
    if len(angles) < 4 or not answers:
        raise Trouble(f"{run.folder} is not complete. Take the test again.")
    turned = abs(math.degrees(math.remainder(angles["turned"] - angles["before"], math.tau)))
    moved = abs(math.degrees(math.remainder(angles["after"] - angles["before"], math.tau)))
    why = []
    if moved > SAME:
        why.append(f"after the power cut it told another angle, {moved:.1f} degrees away")
    quarter = any(details == "yes" for _, details in run.marks("QUARTER"))
    if turned < 20.0 and quarter:
        why.append(f"you turned it by about 90 degrees, and it tells {turned:.1f}. It lost count of its turns while it had "
                   "no power")
    elif turned < 20.0:
        why.append("it was not turned far enough for the second half to prove anything. Take it again, and turn it by "
                   "about a quarter of a turn")
    elif answers[-1] != "fits":
        why.append("it did not find the line again")
    return {"good": not why, "why": why, "after_power_cut_deg": moved, "turned_by_hand_deg": turned,
            "line_fits": answers[-1] == "fits", "lost_count": moved > SAME or turned < 20.0 and quarter
            or turned >= 20.0 and answers[-1] != "fits"}


def say_remember(r: dict) -> list[str]:
    lines = [f"After a power cut it told the same angle, to {r['after_power_cut_deg']:.2f} degrees."
             if r["after_power_cut_deg"] <= SAME else
             f"After a power cut its angle was {r['after_power_cut_deg']:.1f} degrees away."]
    if r["lost_count"]:
        return [*lines, f"While it had no power you turned it by hand, and then it told {r['turned_by_hand_deg']:.0f} "
                "degrees" + (", but it did not find the line again." if r["turned_by_hand_deg"] >= 20.0 else "."),
                "IT DOES NOT KNOW HOW FAR IT WAS TURNED WHILE IT HAD NO POWER. That is no fault of this motor, and you can "
                "go on with it. But a leg with such a motor needs its pins and `zero` again after every time that it "
                "moved without power. Tell us: python -m trike_bench share"]
    if r["turned_by_hand_deg"] < 20.0:
        return lines
    return [*lines, f"You turned it by {r['turned_by_hand_deg']:.0f} degrees while it had no power. It noticed, and found "
            "the line again.", "So the zero of a joint holds, also when a leg moves while everything is off."]


# --- quiet ------------------------------------------------------------------------------------------------------------

SPEEDS = (3.0, 10.0, 30.0)      # degrees per second. A breathing or bowing robot moves its joints like that
HEARD = {"0": "nothing", "1": "a whisper", "2": "clearly", "3": "it would disturb"}


def measure_quiet(s: Session, o) -> None:
    rig.begin(s, "free")
    if not s.full:
        s.person.tell("This motor is not calibrated yet. So the board makes its stiffness, more coarsely than the "
                      "motor itself will on the robot. Take this test again after setup A: only that result counts.")
    gains = CONTROL["gains"]["stand"] if s.full else {"kp": 60.0, "kd": 1.0}
    s.person.confirm("The motor creeps with 3, 10 and 30 degrees per second, to both sides, a minute in all. Go one "
                     "meter away and listen. Switch off what hums in the room.")
    s.record("free", **gains, full=s.full)
    rig.feel(s, "free")
    for rate in SPEEDS:
        seconds = {3.0: 10.0, 10.0: 6.0, 30.0: 4.0}[rate]
        with s.armed():
            for way in (1.0, -1.0):
                here = s.board.angle(0)
                v = way * rate * DEGREE

                def creep(t: float, here=here, v=v, seconds=seconds) -> msg.SlotCommand:
                    on = 0.0 < t < seconds
                    return msg.SlotCommand(mode=msg.Mode.IMPEDANCE, position=here + v * min(t, seconds),
                                           velocity=v if on else 0.0, **gains)

                rig.piece(s, "CREEP", seconds, creep, wanted=way * rate)
                s.move(0.5, lambda t, creep=creep, seconds=seconds: creep(seconds))
        heard = s.person.choose(f"{rate:g} degrees per second. What did you hear from one meter away? 0: nothing, 1: a "
                                "whisper, 2: I heard it clearly, 3: it would disturb", list(HEARD))
        even = s.person.yes("Did it creep evenly, without jerks?")
        s.mark("ANSWER", f"rate={rate:g} heard={heard} even={int(even)}")


def analyze_quiet(run: Run) -> dict:
    answers = {}
    for _, details in run.marks("ANSWER"):
        a = dict(word.split("=") for word in details.split())
        answers[float(a["rate"])] = (int(a["heard"]), a["even"] == "1")
    rows = []
    for settings, d in rig.parts(run, "CREEP"):
        wanted, late = settings["wanted"], d["t"] > 0.5
        t, angle = d["t"][late], np.degrees(d["actual_pos_rad"][late])
        if len(t) < 200:
            raise Trouble(f"{run.folder} is not complete. Take the test again.")
        window = max(1, round(0.1 / float(np.median(np.diff(t)))))      # a tenth of a second: steps of the reading fade
        pace = (angle[window:] - angle[:-window]) / (t[window:] - t[:-window])
        slope, start = np.polyfit(t, angle, 1)
        rows.append({"wanted": wanted, "speed": float(slope), "ripple_percent": 100.0 * float(pace.std()) / abs(wanted),
                     "stands_percent": 100.0 * float((np.abs(pace) < 0.2 * abs(wanted)).mean()),
                     "off_the_line_deg": float(np.abs(angle - slope * t - start).max()),
                     "current_A": float(d["current_A"][late].mean()),
                     "current_ripple_A": float(d["current_A"][late].std()),
                     "heard": answers.get(abs(wanted), (None, None))[0],
                     "looked_even": answers.get(abs(wanted), (None, None))[1]})
    worst = max(rows, key=lambda r: r["ripple_percent"])
    even = all(r["stands_percent"] < 1.0 and r["ripple_percent"] < 25.0 and r["looked_even"] for r in rows)
    quiet = all(r["heard"] is not None and r["heard"] <= 1 for r in rows)
    full = bool(run.about["settings"]["full"])
    return {"good": full, "why": [] if full else ["the motor was not calibrated yet, so it ran as it never will later"],
            "creeps": rows, "even": even, "quiet": quiet, "worst_ripple_percent": worst["ripple_percent"],
            "worst_at": worst["wanted"]}


def say_quiet(r: dict) -> list[str]:
    lines = [f"{c['wanted']:+4.0f} °/s: ripple {c['ripple_percent']:2.0f} %, stood still {c['stands_percent']:2.0f} % "
             f"of the time, {c['off_the_line_deg']:.2f}° off, {c['current_A']:+.2f} A, you heard: "
             f"{HEARD.get(str(c['heard']), 'not asked')}" for c in r["creeps"]]
    return [*lines, "It creeps " + ("evenly" if r["even"] else "in jerks") + " and " +
            ("quietly" if r["quiet"] else "not quietly") + ". " +
            ("Slow gestures are possible with it." if r["even"] and r["quiet"] else
             "That spoils slow gestures. Compare it with the other kind of motor before you order more of them.")]


def keep_quiet(book: Book, run: Run, r: dict) -> None:
    book.note(run.about["drive"]["serial"], "quiet", {k: r[k] for k in ("even", "quiet", "worst_ripple_percent")},
              run.folder)
