"""stops: press the stop button twenty times.

On the leg two things begin when the button is pressed. The board sits down: it brakes every joint for a second and lets
go. A relay with a delay cuts the 48 V a little later, whatever the board does. The motors must be at rest before that,
with some time to spare: first with a leg that hangs free, then with one that carries weight (--standing). The motor rig
has no such delay: there the button cuts the power at once, and that is the test.
"""

from __future__ import annotations

import math

import numpy as np

from . import leg
from . import link_messages as msg
from .board import Stopped, Trouble
from .kinematics import Angles
from .legmove import Mover
from .log import Run
from .person import between
from .robot import JOINTS
from .session import RPM, Session, smooth, speed

SPARE = 0.2         # s that must be left between rest and the end of the power (bench plan, B8)
AT_ONCE = 0.2       # s in which the contactor of the rig has to open (estimated: its coil and its spring)
# rad/s. Below this a joint counts as at rest. The brake is soft: a leg in the air still sinks at up to 0.25
# (simulated). One that goes down under its load does 1 to 2 (estimated).
SLOW = 0.5
SWAY = math.radians(6.0)


def options(parser) -> None:
    parser.add_argument("--times", type=between(1, 100, int), default=20, help="how often you press (20)")
    parser.add_argument("--button", default="red button", help="which one, if there are several, in quotes")
    parser.add_argument("--standing", action="store_true", help="a leg in setup C of its stand: it stands up and "
                        "carries the carriage before each press")


def measure(s: Session, o) -> None:
    board = s.board
    if s.profile == "bench":
        from . import rig
        if o.standing:
            raise Trouble("--standing is for a leg.")
        rig.begin(s, "free")
        what, now = "The bare face plate turns to and fro with 10 rpm", "it moves now. PRESS"
    elif o.standing:
        s.power()
        leg.check(s)
        what = "The leg stands up and carries the carriage. The four screws of the carriage are loose (setup C)"
        now = "it stands up now. When it stands still, PRESS"
    else:
        s.power()
        what, now = "The leg holds where it is and sways by a few degrees", "it moves now. PRESS"
    s.person.confirm(f"{what}. You press the {o.button}, {o.times} times, whenever you like. After each time you turn "
                     "it back and press START.")
    s.record("free" if s.profile == "bench" else "C" if o.standing else "A", button=o.button, times=o.times)
    for number in range(1, o.times + 1):
        s.person.tell(f"\n{number} of {o.times}: {now} THE {o.button.upper()}.")
        try:
            with s.armed():
                if s.profile == "bench":
                    s.move(120.0, lambda t: speed(10.0 * RPM * math.cos(t)))
                elif o.standing:
                    stand(s)
                else:
                    sway(s)
                raise Trouble("Nobody pressed the button for two minutes.")
        except Stopped:
            board.run(2.5, lambda: not board.sees(msg.Input.CONTACTOR_CLOSED))
            board.run(0.3)
        s.mark("TRIAL_END", f"number={number}")
        if number < o.times:
            s.recover()


def stand(s: Session) -> None:
    """The foot goes straight down until every joint is at zero, and stays there."""
    move = Mover(s)
    limits = [[math.radians(v) for v in JOINTS[name]["soft_deg"]] for name in move.names]
    begin = Angles(*(min(max(a, low + 0.02), high - 0.02) for a, (low, high) in zip(move.angles(), limits)))
    move.to(begin)
    x, z = move.leg.in_plane(begin.pitch, begin.flexion)[1]
    top = move.leg.in_plane(0.0, 0.0)[1][1]
    move.path(3.0, lambda t: move.reach(x, smooth(t, z, top, 3.0))._replace(roll=begin.roll))
    move.stay(120.0)


def sway(s: Session) -> None:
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
    s.board.run(120.0, lambda: s.board.check(msg.State.ACTIVE))


def trials(run: Run) -> list[dict]:
    """Of each press: when the board saw it, when the last motor stood still, when the contactor opened, in s."""
    bench = run.about["profile"] == "bench"
    pressed = [t for t, d in run.marks("INPUT") if d == "STOP_REQUESTED on"]
    opened = [t for t, d in run.marks("INPUT") if d == "CONTACTOR_CLOSED off"]
    t_us, speed_now = run["t_us"], np.abs(run["actual_speed_rad_s"])
    found = []
    for number, (end, _) in enumerate(run.marks("TRIAL_END")):
        press = [t for t in pressed if t < end]
        gone = [t for t in opened if press and press[-1] < t <= end + 1]
        if not press or not gone:
            found.append({"number": number + 1, "ok": False, "problem": "the contactor did not open"})
            continue
        # A drive without power does not answer any more. Only what it said while it had power counts.
        during = (t_us >= press[-1]) & (t_us <= gone[0]) & ~np.isnan(speed_now)
        moving = t_us[during][speed_now[during] > SLOW]
        rest = (moving.max() - press[-1]) * 1e-6 if len(moving) else 0.0
        off = (gone[0] - press[-1]) * 1e-6
        found.append({"number": number + 1, "power_off_s": float(off), "ok": off <= AT_ONCE} if bench else
                     {"number": number + 1, "rest_s": float(rest), "power_off_s": float(off),
                      "spare_s": float(off - rest), "ok": bool(off - rest >= SPARE)})
    return found


def analyze(run: Run) -> dict:
    rows, wanted = trials(run), run.about["settings"]["times"]
    bad = [r for r in rows if not r["ok"]]
    why = [f"only {len(rows)} of {wanted} presses"] if len(rows) < wanted else []
    return {"good": not why, "why": why, "button": run.about["settings"]["button"], "trials": rows, "failed": len(bad),
            "passed": not bad and not why}


def say(r: dict) -> list[str]:
    lines = []
    for t in r["trials"]:
        text = (t["problem"].upper() if "problem" in t else f"power off after {t['power_off_s']:.2f} s"
                if "rest_s" not in t else f"at rest after {t['rest_s']:.2f} s, power off after {t['power_off_s']:.2f} "
                f"s, {t['spare_s']:.2f} s to spare")
        lines.append(f"{t['number']:3}: {text}" + ("" if t["ok"] or "problem" in t else "   NOT ENOUGH"
                                                  if "rest_s" in t else "   TOO LATE"))
    done = len(r["trials"])
    lines.append(f"{done - r['failed']} of {done} presses of the {r['button']} are right."
                 + (" Passed." if r["passed"] else " NOT PASSED. No motor moves again before you know why."
                    if r["failed"] else ""))
    return lines
