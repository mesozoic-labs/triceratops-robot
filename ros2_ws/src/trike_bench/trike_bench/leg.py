"""direction, zero and load for a leg or for the robot: which motor sits in which joint, and what the board has to know
about it. The motors stay limp. A person moves the joints and puts the pins in."""

from __future__ import annotations

import math

import numpy as np

from . import link_messages as msg
from .board import Trouble
from .book import Book, today
from .log import Run
from .robot import JOINTS
from .session import Session

Flag, Action, Result = msg.SlotFlag, msg.Action, msg.Result
DEGREE = math.radians(1.0)
FAR = 5.0           # degrees that a joint has to be moved by hand
SHAKE = 0.7         # degrees that a joint may move with its pin in. The pin and its holes allow about 0.1
MOVES = {       # which way it is by the signs of robot.yaml, and what the person does. A limp leg has room that way
    "roll": (1, "Swing the whole leg OUTWARD, away from the robot's middle, by about a hand's breadth"),
    "pitch": (-1, "Pull the knee FORWARD, toward the head, by about a hand's breadth, and let the foot follow"),
    "flexion": (1, "Bend the knee MORE by about a hand's breadth: lift the foot, and keep the upper leg still")}


def options(parser) -> None:
    parser.add_argument("--leg", choices=("fl", "fr", "rl", "rr"), help="only this leg of the robot")


def chosen(s: Session, o) -> list[int]:
    """The slots that this command is about."""
    leg = getattr(o, "leg", None)
    slots = [i for i, (name, _, _) in enumerate(s.board.slots) if not leg or JOINTS[name]["leg"] == leg]
    if not slots:
        raise Trouble(f"The profile {s.profile} has no leg {leg}.")
    return slots


def raw_angles(s: Session, slots: list[int], seconds: float) -> tuple[dict[int, float], dict[int, float]]:
    """The drives' own angles in rad, whatever the board has been told about them: mean, and largest minus smallest."""
    known = {i: s.board.calibration(i) for i in slots}
    rows: list[list[float]] = []
    listen = lambda status, _: rows.append([status.slots[i].position for i in slots])     # noqa: E731
    s.board.listeners.append(listen)
    try:
        s.board.run(seconds)
    finally:
        s.board.listeners.remove(listen)
    seen = np.array(rows)
    seen = seen[~np.isnan(seen).any(axis=1)]
    if len(seen) < 10:
        raise Trouble("A motor does not tell its angle.")
    mean, spread = {}, {}
    for column, i in enumerate(slots):
        c = known[i]
        way = JOINTS[s.board.slots[i][0]]["sign"] * c.direction
        mean[i] = way * float(seen[:, column].mean()) + (c.drive_zero if c.flags & Flag.ZEROED else 0.0)
        spread[i] = float(np.ptp(seen[:, column]))
    return mean, spread


def motor_in(s: Session, slot: int) -> str:
    """Serial number of the motor in this joint. The person confirms it, because no motor tells it. What the rig has
    found out about it comes along."""
    name, node, _ = s.board.slots[slot]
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
    s.power(slots)
    s.person.tell("The motors stay limp. You move one joint after the other by hand, slowly.")
    serials = {i: motor_in(s, i) for i in slots}
    s.record("", drives={s.board.slots[i][0]: serials[i] for i in slots},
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

def measure_zero(s: Session, o) -> None:
    slots = chosen(s, o)
    s.power(slots)
    serials = {i: motor_in(s, i) for i in slots}
    for i in slots:
        if "direction" not in s.book.drive(serials[i]):
            raise Trouble(f"Nobody knows yet which way motor {serials[i]} counts. First: python -m trike_bench "
                          f"direction --profile {s.profile}")
    s.person.tell("The motors stay limp. Put the zero pin into every joint"
                  + (f" of {o.leg}" if getattr(o, "leg", None) else "") + ". It must go in without force.")
    names = {i: s.board.slots[i][0] for i in slots}
    for name in names.values():
        if not s.person.yes(f"Is the pin in {name}, through both plates?"):
            raise Trouble("Without its pin a joint has no zero.")
    s.record("", drives={names[i]: serials[i] for i in slots}, nodes={names[i]: s.board.slots[i][1] for i in slots})
    s.person.enter("Take hold of the foot. After Enter you shake the leg for eight seconds, every way, not hard.")
    _, shaken = raw_angles(s, slots, 8.0)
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
    s.person.enter(f"TAKE ALL {len(slots)} PINS OUT NOW. Lay them side by side where you see them.")


def analyze_zero(run: Run) -> dict:
    joints = {}
    for _, details in run.marks("ZERO"):
        words = dict(word.split("=") for word in details.split())
        name = words.pop("joint")
        joints[name] = {what: float(v) for what, v in words.items()}
    why = [f"{name} moved by {j['shaken_deg']:.1f}° with its pin in" for name, j in joints.items()
           if j["shaken_deg"] > SHAKE]
    return {"good": bool(joints) and not why, "why": why or ([] if joints else ["it did not come to the end"]),
            "joints": joints}


def say_zero(r: dict) -> list[str]:
    return [f"{name}: the motor's own angle is {j['raw']:.4f} rad at zero. With the pin in it moved by "
            f"{j['shaken_deg']:.2f}° when shaken." for name, j in r["joints"].items()]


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
