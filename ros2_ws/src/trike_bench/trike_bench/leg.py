# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""direction, zero and load for a leg or for the robot: which motor sits in which joint, and what the board has to know
about it. The motors stay limp. A person moves the joints and puts the pins in.

Also two rules for all programs of a leg: hands only behind the red button, and a clamp that burns what the leg gives
back."""

from __future__ import annotations

import contextlib
import math
from collections.abc import Callable, Iterator

import numpy as np

from . import link_messages as msg
from .board import Stopped, Trouble
from .book import Book, Grave, today
from .disc import MOST_RISE, Peak, rest_voltage
from .log import Run
from .robot import JOINTS
from .session import Session

Flag, Action, Result = msg.SlotFlag, msg.Action, msg.Result
DEGREE = math.radians(1.0)
FAR = 5.0           # degrees that a joint has to be moved by hand
SHAKE = 0.7         # degrees that a joint may move with its pin in. The pin and its holes allow about 0.1
QUIET = 0.03        # degrees that an angle may change although nobody shakes: the motors tell steps of 0.01 to 0.02
OFF = 2.0           # degrees that the middle between the two rubber stops may be off, before the zero counts as wrong.
                    # A hand presses about one degree into the rubber: 3 to 6 N·m do that (calculated)
SHORT, LONG = 1.5, 3.0      # degrees that the way from stop to stop may be shorter or longer than drawn
PATIENCE = 45       # times 20 s to move every joint from stop to stop
SELDOM = 25         # statuses in one row of the recording. Nothing is fast here, and somebody may take his time
EMPTY, VOLTS = 2.0, 20.0    # s after the contactors have opened, and V that the bus may still have (chapter 12)
WAITING = 600.0             # s until somebody has pressed a red button
MOVES = {       # which way it is by the signs of robot.yaml, and what the person does. A limp leg has room that way
    "roll": (1, "Swing the whole leg OUTWARD, away from the robot's middle, by about a hand's breadth"),
    "pitch": (-1, "Pull the knee FORWARD, toward the head, by about a hand's breadth, and let the foot follow"),
    "flexion": (1, "Bend the knee MORE by about a hand's breadth: lift the foot, and keep the upper leg still")}
THROUGH = {"roll": "swing the whole leg sideways, as far as it goes to both sides",
           "pitch": "swing the upper leg as far forward and as far back as it goes",
           "flexion": "bend the knee as far as it goes, and stretch it as far as it goes"}


def options(parser) -> None:
    parser.add_argument("--leg", choices=("fl", "fr", "rl", "rr"), help="only this leg of the robot")


# --- hands at the leg, and the clamp ----------------------------------------------------------------------------------

def grave(s: Session, text: str, said: str) -> Grave:
    """A contactor or a clamp that has failed once. No motor gets power before `stops` has gone well again."""
    return Grave(text, said, "stops" if s.profile == "bench" else f"stops --profile {s.profile}", nothing_moves=True)


def power_off(s: Session) -> tuple[float, float]:
    """After a press: s until the contactors are open, and the lowest voltage in the two seconds after that. NaN if
    somebody presses START before the bus is empty."""
    board, begin, volts = s.board, s.board.port.now(), [math.inf]

    def closed_again() -> bool:
        volts.append(board.status.bus_voltage)
        return board.sees(msg.Input.CONTACTOR_CLOSED)

    off = ("SWITCH OUTPUT OFF NOW, and keep your hands out until the voltmeter is dark. Then look for the reason: "
           f"chapter {'5' if s.profile == 'bench' else '12'} of docs/guide.")
    if not board.run(3.0, lambda: not board.sees(msg.Input.CONTACTOR_CLOSED)):
        raise grave(s, f"THE CONTACTOR DOES NOT OPEN. {off}", "after the red button the contactor stayed closed")
    seconds, again = board.port.now() - begin, board.run(EMPTY, closed_again)
    if min(volts) >= VOLTS and not again:
        still = f"{EMPTY:g} s later there {{}} still {min(volts):.0f} V"
        raise grave(s, f"The contactor says that it is open, but {still.format('are')}. Either it is not open, or the "
                       f"clamp does not work. {off}",
                    f"after the red button the power did not go away: {still.format('were')}")
    return seconds, min(volts) if min(volts) < VOLTS else math.nan


@contextlib.contextmanager
def hands(s: Session, needed: list[int] | None = None, back: bool = True) -> Iterator[None]:
    """Whatever somebody does at the leg happens in here: behind the red button, with the contactor open and the bus
    empty. The program sees that. Only where a motor has to tell its angle meanwhile there is power, and then the
    motors are limp, or held to 3 N·m: Safety in chapter 13 of docs/guide names these places. needed: the slots that
    work afterwards. back: whether the 48 V are needed again.

    The board gives no permit meanwhile, so nobody can switch the power on with START. That is not only for the
    forgetful: before the first START of a day the stop relay looks as if a red button were pressed."""
    board = s.board
    s.person.tell("Hands at the leg only behind the red button. PRESS A RED BUTTON, switch OUTPUT off, and wait until "
                  "BUS LIVE is dark.")
    if not board.run(WAITING, lambda: board.sees(msg.Input.STOP_REQUESTED)):
        raise Trouble(f"Nobody has pressed a red button for {WAITING / 60:.0f} minutes.")
    if board.state == msg.State.FAULT:
        board.request(Action.CLEAR)
    board.choose("")
    power_off(s)
    yield
    board.choose(s.profile)
    if back:
        s.person.tell("Everybody comes out of the yellow tape.")
        s.recover(needed)


@contextlib.contextmanager
def clamp_watched(s: Session) -> Iterator[None]:
    """A leg that brakes gives current back, and the clamp has to burn it. A leg gives too little to prove that the
    clamp works (chapter 12, F3), but a bus that rises too far proves that it does not, also when the board has
    stopped the leg for it."""
    rest, peak = rest_voltage(s), Peak(s)
    rise = lambda: max(peak.volts - rest, 0.0)                                  # noqa: E731
    try:
        yield
    except Stopped:
        if rise() <= MOST_RISE:
            raise
    finally:
        peak.close()
        s.mark("BUS", f"rest={rest:.2f} rise={rise():.2f}")
    if rise() > MOST_RISE:
        rose = f"the bus rose by {rise():.1f} V"
        raise grave(s, f"THE CLAMP DOES NOT BURN THE ENERGY: {rose}, and {MOST_RISE:g} V are the most. A dead clamp "
                       "can destroy the motors. No motor of this leg works before it is repaired: chapter 12 of "
                       "docs/guide, F3.", f"{rose}: the clamp did not burn what the leg gave back")


def chosen(s: Session, o) -> list[int]:
    """The slots that this command is about."""
    leg = getattr(o, "leg", None)
    slots = [i for i, (name, _, _) in enumerate(s.board.slots) if not leg or JOINTS[name]["leg"] == leg]
    if not slots:
        raise Trouble(f"The profile {s.profile} has no leg {leg}.")
    return slots


def own_angles(s: Session, slots: list[int]) -> Callable[[msg.Status], list[float]]:
    """Reads the drives' own angles in rad from a status, whatever the board has been told about them."""
    known = [(i, JOINTS[s.board.slots[i][0]]["sign"], s.board.calibration(i)) for i in slots]
    return lambda status: [sign * c.direction * status.slots[i].position
                           + (c.drive_zero if c.flags & Flag.ZEROED else 0.0) for i, sign, c in known]


def raw_angles(s: Session, slots: list[int], seconds: float) -> tuple[dict[int, float], dict[int, float]]:
    """The drives' own angles in rad: mean, and largest minus smallest."""
    own, rows = own_angles(s, slots), []
    listen = lambda status, _: rows.append(own(status))     # noqa: E731
    s.board.listeners.append(listen)
    try:
        s.board.run(seconds)
    finally:
        s.board.listeners.remove(listen)
    seen = np.array(rows)
    seen = seen[~np.isnan(seen).any(axis=1)]
    if len(seen) < 10:
        raise Trouble("A motor does not tell its angle.")
    return dict(zip(slots, seen.mean(axis=0).tolist())), dict(zip(slots, np.ptp(seen, axis=0).tolist()))


def motor_in(s: Session, slot: int) -> str:
    """Serial number of the motor in this joint. The person confirms it, because no motor tells it. What the rig has
    found out about it comes along."""
    s.book.ask_source(s.person)
    name, node, _ = msg.PROFILES[s.profile][1][slot]        # without a permit the board has no profile
    drives = {n: d for n, files in s.book.others().items() for d in files.values()} | s.book.content["drives"]
    before = s.book.content["joints"].get(name, {}).get("drive")
    likely = [n for n in (before, *(n for n, d in drives.items() if d.get("for") == name and d.get("can_id") == node))
              if n in drives]
    if likely and s.person.yes(f"Is the motor {likely[0]} in the joint {name}? Its label says it, and "
                               f"\"CAN {node}\"."):
        serial = likely[0]
    else:
        while (serial := s.person.ask(f"What is the serial number of the motor in {name}?")) not in drives:
            s.person.tell(f"{s.book.path.parent} knows {', '.join(drives) or 'no motor yet'}. A new motor needs "
                          "chapter 8 first: python -m trike_bench setup-drive")
    for line in s.book.take(serial):
        s.person.tell(line)
    return serial


def tell_board(s: Session, slots: list[int], serials: dict[int, str], zeros: dict[int, float]) -> None:
    for i in slots:
        s.board.calibrate(s.book.message(i, s.board.slots[i][1], serials[i], zeros.get(i, math.nan)))


def save(s: Session, slots: list[int]) -> None:
    """Into the board's permanent memory, and back to compare."""
    board = s.board
    wanted = {i: board.calibration(i) for i in slots}
    ack = board.request(Action.SAVE_CALIBRATION, seconds=3.5)
    if ack.result != Result.OK:
        raise Trouble(f"The board did not save: {Result(ack.result).name}.")
    board.run(0.6)          # about once in a hundred times it stands still for 0.4 s, and the contactor opens
    for i, before in wanted.items():
        now = board.calibration(i)
        if bytes(now)[:-4] != bytes(before)[:-4]:
            raise Trouble(f"The board tells something else about {board.slots[i][0]} than it was given. Do it again.")
    if not board.powered():
        s.person.tell("The contactor opened while the board was saving. That happens. Press START again when you need "
                      "the motors.")


def check(s: Session) -> None:
    """Before a leg works: the board believes the same as the calibration file, and allows full torque and speed."""
    for i, (name, node, _) in enumerate(s.board.slots):
        joint = s.book.content["joints"].get(name)
        if not joint:
            raise Trouble(f"{s.book.path} has no zero for {name}. First: python -m trike_bench zero --profile "
                          f"{s.profile}")
        wanted, there = s.book.message(i, node, str(joint["drive"]), joint["zero"]), s.board.calibration(i)
        if any(abs(getattr(wanted, n) - getattr(there, n)) > 1e-4 * (1 + abs(getattr(wanted, n)))
               for n, _ in msg.Calibration._fields_ if n not in ("flags", "date", "config_hash")):
            raise Trouble(f"The board and {s.book.path} do not agree about {name}. First: python -m trike_bench load "
                          f"--profile {s.profile}")
        if Flag.FULL_LIMITS not in s.board.flags(i):
            raise Trouble(f"The board holds {name} to 3 N·m and 20 rpm, because its motor is not calibrated: "
                          + ("; ".join(g for g in s.book.missing(s.profile) if g.startswith(name)) or "use load")
                          + ". Chapter 9 of docs/guide.")


def say_angles(s: Session, slots: list[int]) -> None:
    s.person.tell("The joints say now: " + ", ".join(f"{s.board.slots[i][0]} {math.degrees(s.board.angle(i)):+.2f}°"
                                                     for i in slots))


# --- direction --------------------------------------------------------------------------------------------------------

def measure_direction(s: Session, o) -> None:
    slots = chosen(s, o)
    with hands(s, slots):
        serials = {i: motor_in(s, i) for i in slots}
    s.person.tell("The motors have power and stay limp. You move one joint after the other by hand, slowly. If one "
                  "pushes back, or springs back when you let go, its motor does not let go: press the red button.")
    s.record("", every=SELDOM, drives={s.board.slots[i][0]: serials[i] for i in slots},
             known={s.board.slots[i][0]: s.book.drive(serials[i]).get("direction", {}).get("value") for i in slots})
    for i in slots:
        name = s.board.slots[i][0]
        s.person.enter(f"{name}: let the leg hang still.")
        before, _ = raw_angles(s, slots, 0.5)
        s.person.enter(f"{name}: {MOVES[JOINTS[name]['kind']][1]}. Hold it there.")
        after, _ = raw_angles(s, slots, 0.5)
        turned = {s.board.slots[k][0]: math.degrees(math.remainder(after[k] - before[k], math.tau)) for k in slots}
        s.mark("MOVED", f"joint={name} " + " ".join(f"{n}={v:.2f}" for n, v in turned.items()))
        s.person.tell(", ".join(f"{n} {v:+.0f}°" for n, v in turned.items()) + " (the motors' own angles)")


def analyze_direction(run: Run) -> dict:
    k, joints, why = run.about["settings"], {}, []
    for _, details in run.marks("MOVED"):
        words = dict(word.split("=") for word in details.split())
        name = words.pop("joint")
        turned = {n: float(v) for n, v in words.items()}
        most = max(turned, key=lambda n: abs(turned[n]))
        if abs(turned[name]) < FAR:
            why.append(f"{name} moved by only {abs(turned[name]):.0f}°"
                       + (f", but {most} by {abs(turned[most]):.0f}°. Are their CAN numbers swapped?" if most != name
                          and abs(turned[most]) >= FAR else ". Move it farther"))
            continue
        value = JOINTS[name]["sign"] * MOVES[JOINTS[name]["kind"]][0] * int(math.copysign(1, turned[name]))
        known = k["known"][name]
        joints[name] = {"drive": k["drives"][name], "value": value, "moved_deg": turned[name], "known": known}
        if known not in (None, value):
            why.append(f"{name} counts the other way than motor {k['drives'][name]} did on the rig. Is it another "
                       "motor? Or did you move the joint the other way?")
    if len(joints) < len(k["drives"]) and not why:
        why.append("not every joint was moved")
    return {"good": not why, "why": why, "joints": joints}


def say_direction(r: dict) -> list[str]:
    return [f"{name}: motor {j['drive']}, direction {j['value']:+d}"
            + (", as on the rig" if j["known"] == j["value"] else "") for name, j in r["joints"].items()]


def keep_direction(book: Book, run: Run, r: dict) -> None:
    for j in r["joints"].values():
        if j["known"] is None:
            book.note(j["drive"], "direction", {"value": j["value"]}, run.folder)


# --- zero -------------------------------------------------------------------------------------------------------------

def by_the_stops(name: str, low: float, high: float) -> str:
    """What is wrong with a zero by which this joint goes from `low` to `high` degrees when a hand moves it from one
    rubber stop to the other. Empty if nothing is."""
    first, last = JOINTS[name]["stop_deg"]
    seen = (f"{name} goes from {low:+.1f}° to {high:+.1f}° by hand, and its rubber stops sit at {first:+g}° and "
            f"{last:+g}°")
    if high - low > last - first + LONG:
        return f"{seen}: it goes {high - low - last + first:.0f}° too far. Is the rubber of a stop missing?"
    off = 0.5 * (low + high - first - last)
    if abs(off) <= OFF:
        return ""
    if abs(-high - first) <= OFF and abs(-low - last) <= OFF:
        return f"{seen}: its motor counts the other way. Do python -m trike_bench direction again."
    return (f"{seen}: its zero is wrong by {abs(off):.0f}°. Was its pin through both plates, all the time? Or is this "
            "another motor?")


def from_stop_to_stop(s: Session, slots: list[int], serials: dict[int, str],
                      zeros: dict[int, float]) -> dict[int, tuple[float, float]]:
    """The person moves every limp joint through its whole way. The two ends in degrees, by these zeros. Only half
    seconds count in which a joint stands still: a leg that somebody swings runs deeper into its rubber."""
    names = [s.board.slots[i][0] for i in slots]
    way = np.array([JOINTS[n]["sign"] * s.book.drive(serials[i])["direction"]["value"] for i, n in zip(slots, names)])
    stops = np.array([JOINTS[n]["stop_deg"] for n in names], dtype=float)
    own, rows, start = own_angles(s, slots), [], np.array([zeros[i] for i in slots])
    ends = np.array([[math.inf, -math.inf]] * len(slots))
    last, turned, grew, told = start, np.zeros(len(slots)), np.zeros(len(slots)), set()

    def listen(status: msg.Status, _: int) -> None:
        nonlocal last, turned
        raw = np.array(own(status))
        if np.isnan(raw).any():
            return
        turned = turned + way * np.degrees(np.remainder(raw - last + math.pi, math.tau) - math.pi)
        last = raw
        rows.append(turned)
        if len(rows) < 250:         # half a second
            return
        seen = np.array(rows)
        rows.clear()
        still, middle = np.ptp(seen, axis=0) < 0.5, seen.mean(axis=0)
        before = ends.copy()
        ends[still, 0], ends[still, 1] = np.minimum(ends[:, 0], middle)[still], np.maximum(ends[:, 1], middle)[still]
        grew[:] = np.where(np.abs(ends - before).max(axis=1, initial=0.0, where=np.isfinite(before)) > 0.1, 0, grew + 1)

    def through() -> bool:
        for k, name in enumerate(names):
            if name not in told and ends[k, 1] - ends[k, 0] > stops[k, 1] - stops[k, 0] - SHORT and grew[k] >= 3:
                told.add(name)
                s.person.tell(f"{name}: both ends felt." + ("" if len(told) < len(slots) else " Let the leg go."))
        return len(told) == len(slots)

    s.person.tell("Move each joint slowly by hand, one after the other, until its rubber stops hold it. Press a little "
                  "at each end, and stay there for two seconds:\n  "
                  + "\n  ".join(f"{n}: {THROUGH[JOINTS[n]['kind']]}" for n in names))
    s.board.listeners.append(listen)
    try:
        for _ in range(PATIENCE):
            if s.board.run(20.0, through):
                return {i: (float(low), float(high)) for i, (low, high) in zip(slots, ends)}
            gone = {n: max(ends[k, 1] - ends[k, 0], 0.0) for k, n in enumerate(names) if n not in told}
            s.person.tell("Still missing: " + ", ".join(
                f"{n} (it went through {gone[n]:.0f}° of {np.ptp(stops[names.index(n)]):g}°"
                + (", is its pin still in?)" if gone[n] < SHAKE else ")") for n in gone))
    finally:
        s.board.listeners.remove(listen)
    raise Trouble("Not every joint went from one stop to the other. Is something in its way? Nothing was saved.")


def measure_zero(s: Session, o) -> None:
    slots = chosen(s, o)
    names = {i: s.board.slots[i][0] for i in slots}
    with hands(s, slots):
        serials = {i: motor_in(s, i) for i in slots}
        for i in slots:
            if "direction" not in s.book.drive(serials[i]):
                raise Trouble(f"Nobody knows yet which way motor {serials[i]} counts. First: python -m trike_bench "
                              f"direction --profile {s.profile}")
        s.person.tell("Put the zero pin into every joint" + (f" of {o.leg}" if getattr(o, "leg", None) else "")
                      + ". It must go in without force.")
        for name in names.values():
            if not s.person.yes(f"Is the pin in {name}, through both plates?"):
                raise Trouble("Without its pin a joint has no zero.")
    s.record("", every=SELDOM, drives={names[i]: serials[i] for i in slots},
             nodes={names[i]: s.board.slots[i][1] for i in slots})
    shaken = dict.fromkeys(slots, 0.0)
    while max(shaken.values()) < QUIET * DEGREE:
        s.person.enter("The motors have power and stay limp. Take hold of the foot. After Enter you shake the leg "
                       "for eight seconds, every way, not hard.")
        _, shaken = raw_angles(s, slots, 8.0)
        if max(shaken.values()) < QUIET * DEGREE and s.person.yes(
                "No motor has felt anything. Did you shake the leg? The play in the gears can hide it"):
            break
    s.person.tell("Thank you. Let it go now.")
    s.board.run(1.5)
    zeros, still = raw_angles(s, slots, 2.0)
    for i in slots:
        s.mark("ZERO", f"joint={names[i]} raw={zeros[i]:.6f} shaken_deg={shaken[i] / DEGREE:.3f} "
                       f"still_deg={still[i] / DEGREE:.3f}")
    loose = [names[i] for i in slots if shaken[i] > SHAKE * DEGREE]
    if loose:
        raise Trouble(f"{', '.join(loose)} moved by more than {SHAKE:g}° although the pin is in. Is it through both "
                      "plates? Nothing was saved.")

    with hands(s, slots):
        s.person.enter(f"TAKE ALL {len(slots)} PINS OUT. Lay them side by side where you see them.")
    s.person.enter("Now the proof that every pin was in its place. The motors have power and stay limp. Somebody goes "
                   "to the leg.")
    ends = from_stop_to_stop(s, slots, serials, zeros)
    for i, (low, high) in ends.items():
        s.mark("STOPS", f"joint={names[i]} low_deg={low:.2f} high_deg={high:.2f}")
    wrong = [text for i, (low, high) in ends.items() if (text := by_the_stops(names[i], low, high))]
    if wrong:
        raise Trouble("\n".join(wrong) + "\nNothing was saved. Put the pins in and start once more.")

    before = {name: s.book.content["joints"].get(name) for name in names.values()}
    for i in slots:
        name, old = names[i], before[names[i]]
        if old and old["drive"] == serials[i]:
            moved = math.degrees(math.remainder(zeros[i] - old["zero"], math.tau))
            s.person.tell(f"{name}: the zero moved by {moved:+.2f}° since {old['date']}.")
    if s.board.state == msg.State.OFF and any(s.board.calibration(i).flags & Flag.ZEROED for i in slots):
        for i in slots:         # what belonged to a motor that sat here before must not stay behind
            s.board.request(Action.ERASE_CALIBRATION, i)
    tell_board(s, slots, serials, zeros)
    s.board.run(0.1)
    say_angles(s, slots)
    save(s, slots)
    for i in slots:
        s.book.content["joints"][names[i]] = {"drive": serials[i], "can_id": s.board.slots[i][1], "zero": zeros[i],
                                              "date": today(), "run": s.log.folder.name}
    s.book.save()
    s.person.tell(f"The board has saved it, and it is written into {s.book.path}")


def analyze_zero(run: Run) -> dict:
    joints: dict[str, dict[str, float]] = {}
    for what in ("ZERO", "STOPS"):
        for _, details in run.marks(what):
            words = dict(word.split("=") for word in details.split())
            joints.setdefault(words.pop("joint"), {}).update({name: float(v) for name, v in words.items()})
    why = [f"{name} moved by {j['shaken_deg']:.1f}° with its pin in" for name, j in joints.items()
           if j["shaken_deg"] > SHAKE]
    why += [text for name, j in joints.items() if "low_deg" in j
            and (text := by_the_stops(name, j["low_deg"], j["high_deg"]))]
    if not why and not (joints and all("low_deg" in j for j in joints.values())):
        why = ["it did not come to the end"]
    return {"good": not why, "why": why, "joints": joints}


def say_zero(r: dict) -> list[str]:
    return [f"{name}: the motor's own angle is {j['raw']:.4f} rad at zero. With the pin in it moved by "
            f"{j['shaken_deg']:.2f}° when shaken."
            + (f" By hand it went from {j['low_deg']:+.1f}° to {j['high_deg']:+.1f}°. Its rubber stops are drawn at "
               "{:+g}° and {:+g}°.".format(*JOINTS[name]["stop_deg"]) if "low_deg" in j else "")
            for name, j in r["joints"].items()]


# --- load -------------------------------------------------------------------------------------------------------------

def measure_load(s: Session, o) -> None:
    """Sends the calibration file to the board, after its program was flashed again or the Teensy was changed."""
    slots = chosen(s, o)
    names = [s.board.slots[i][0] for i in slots]
    joints = s.book.content["joints"]
    without = [n for n in names if n not in joints]
    if without:
        raise Trouble(f"{s.book.path} has no zero for {', '.join(without)}. First: python -m trike_bench zero "
                      f"--profile {s.profile}")
    gaps = [g for g in s.book.missing(s.profile) if g.split(":")[0] in names]
    if gaps:
        s.person.tell("Still missing, so the board will hold these joints to 3 N·m and 20 rpm:\n  " + "\n  ".join(gaps))
    if not s.person.yes("Are the motors still in the joints where the file has them, and is none of them exchanged?"):
        raise Trouble("Then their zeros are wrong. Do python -m trike_bench direction and zero again.")
    tell_board(s, slots, {i: str(joints[n]["drive"]) for i, n in zip(slots, names)},
               {i: joints[n]["zero"] for i, n in zip(slots, names)})
    save(s, slots)
    s.person.tell(f"The board has the calibration of {', '.join(names)} from {s.book.path}, and has saved it.")
    s.power(slots)
    say_angles(s, slots)
    s.person.tell("Do these angles look right? All zero means: lower legs and feet as in the picture of chapter 13.")
