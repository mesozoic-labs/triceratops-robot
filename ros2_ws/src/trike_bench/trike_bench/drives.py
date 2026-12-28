# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""find and setup-drive: which motors are there, and who are they?"""

from __future__ import annotations

import datetime
import re
from typing import TYPE_CHECKING

from . import link_messages as msg
from .board import HAND_IN, Board, Trouble
from .book import RESULTS, model_of, today
from .robot import CONTROL, DRIVES, JOINTS

if TYPE_CHECKING:
    from .session import Session

BOOT = 2.0          # s that a drive may need after power on until it answers. Estimated
AFTER_ROM = 0.3     # s that a drive may be deaf after it has written its memory


def ask(board: Board, bus: int, node: int, *data: int, seconds: float = 0.6) -> bytes | None:
    return board.order(bus, node, bytes(data) + bytes(8 - len(data)), seconds)


def number(reply: bytes | None) -> int | None:
    return None if reply is None else int.from_bytes(reply[4:8], "little")


def name_of(board: Board, bus: int, node: int) -> str:
    """What the drive says it is (0xB5). Since protocol V4.4 five letters at a time, before that seven at once."""
    letters = b""
    for part in (1, 2, 3):
        reply = ask(board, bus, node, 0xB5, 1, part)
        if reply is None:
            break
        if reply[1] != 1:
            letters = reply[1:]
            break
        letters += reply[3:]
    text = letters.split(b"\0")[0].decode("ascii", "replace")
    return "".join(c if c.isprintable() else " " for c in text).strip()


def version_of(board: Board, bus: int, node: int) -> int | None:
    """The date of the maker's program inside it."""
    return number(ask(board, bus, node, 0xB2))


def search(s: Session) -> list[tuple[int, int]]:
    """(bus, CAN number) of every motor that answers. Three seconds for each bus."""
    found = []
    for bus in sorted({bus for _, _, bus in s.board.slots}):
        for node in range(1, 33):
            if ask(s.board, bus, node, 0x9A) is not None:
                found.append((bus, node))
    return found


def measure_find(s: Session, o) -> None:
    """Every drive on the cables, whatever its number is."""
    s.power([])
    s.board.run(BOOT)
    names = {node: name for name, node, _ in s.board.slots}
    found = search(s)
    for bus, node in found:
        state = ask(s.board, bus, node, 0x9A)
        heat = int.from_bytes(state[1:2], "little", signed=True)
        volts, errors = int.from_bytes(state[4:6], "little") / 10, int.from_bytes(state[6:8], "little")
        s.person.tell(f"Bus {bus}, CAN number {node:2} ({names.get(node, 'no place in this profile')}): "
                      f"{name_of(s.board, bus, node) or 'tells no name'}, {heat} °C, {volts:.1f} V"
                      + (f", errors {', '.join(e.name for e in msg.DriveError if errors & e)}" if errors else ""))
    s.person.tell(f"{len(found)} motor{'' if len(found) == 1 else 's'} found. Two motors with the same number answer "
                  "at the same time and may look like one or like none." if found else
                  "No motor answers. Its plug, the CAN wires, or two motors with the same number.")


def setup_options(parser) -> None:
    place = parser.add_mutually_exclusive_group()
    place.add_argument("--for", dest="joint", choices=list(JOINTS), help="give the motor the CAN number of this joint")
    place.add_argument("--number", type=int, choices=range(1, 33), metavar="1-32", help="give it this CAN number. The "
                       "motor rig looks for number 1")
    parser.add_argument("--long-timeout", action="store_true", help="for the maker's own setup program, which may talk "
                        "too seldom: the motor waits a whole second before it switches itself off")


def measure_setup(s: Session, o) -> None:
    """Reads who the one motor on the cable is, sets its timeout and, if asked to, its number. Nothing turns."""
    s.person.tell("The motor stays limp. It must be the only one on the CAN cable: new motors all have the number 1.")
    s.power([])
    s.board.run(BOOT)
    found = search(s)
    if len(found) != 1:
        raise Trouble("No motor answers. See T52 to T55 and V31 in chapter 5 of docs/guide." if not found else
                      f"There is more than one motor: {', '.join(str(n) for _, n in found)}. {HAND_IN} Then unplug all "
                      "but one.")
    bus, node = found[0]
    name = name_of(s.board, bus, node)
    version, minutes = version_of(s.board, bus, node), (number(ask(s.board, bus, node, 0xB1)) or 0) / 60000
    s.person.tell(f"Found: CAN number {node}, name '{name}', program of {version}, {minutes:.0f} minutes since it was "
                  "switched on." if name else f"Found: CAN number {node}. It tells no name.")
    book = s.book
    while True:
        serial = s.person.ask("What is the serial number on its label? Look at your photo of it, not at the motor: "
                              "that has power. If there is no number, choose a short name. You write it on the motor "
                              "later, when the power is off.")
        if not re.fullmatch(r"[\w.-]{1,40}", serial):
            s.person.tell("Letters, digits, dots and hyphens, please. No spaces.")
        elif not (known := book.known(serial)) or s.person.yes(
                f"{book.path.name} knows a motor {serial} already, with {known}. All of that will count for this motor. Is "
                "it the same one?"):
            break
        else:
            s.person.tell("Then this one needs a name of its own. You write it on the motor later, when the power is "
                          "off.")
    kind, by_label = model_of(name), False
    # The name that a motor tells is too short to know its kind: an X6-P20-50 may begin with the same letters
    if kind and not s.person.yes(f"Does its label say {DRIVES[kind]['sku']}? Your photo shows it."):
        raise Trouble(f"The motor tells the name '{name}', and all limits and the table of decisions are for the "
                      f"{DRIVES[kind]['sku']}. Others are weaker, or nobody has checked them for these plates. Ask the "
                      "shop before you use this one.")
    if not kind:
        kind = s.person.choose("What does its label say? Your photo shows it.", ["X4", "X6", "neither"])
        by_label = True
        if kind == "neither":
            raise Trouble("These tools know only the two motors of this robot.")

    drive = book.content["drives"].setdefault(serial, {})
    if drive.get("model", kind) != kind:
        raise Trouble(f"{book.path} says that {serial} is an {drive['model']}.")
    if known and drive.get("version") and version and drive["version"] != version:
        s.person.tell(f"The program inside {serial} is of {version} now, it was of {drive['version']}. So nothing that was "
                      "measured before counts any more. Begin with chapter 9 again.")
        drive.pop("feels", None)
        book.take_back(serial, list(RESULTS), f"{datetime.datetime.now():%Y-%m-%d_%H%M%S}_{s.command}")
    drive |= {"model": kind, "name": name, "version": version, "can_id": node, "seen": today()}
    if by_label:
        from .session import first_torque, limits       # that file needs this one
        drive["label_read"] = True
        s.person.tell(f"The board does not know the name '{name}'. That is no fault of the motor. But the board holds such "
                      f"a motor to the limits of the smallest one: {first_torque(drive):g} N·m until it is calibrated, "
                      f"{limits(drive, True)[0]:g} N·m later." + (" For an X6 with much friction that may be too little to "
                      "get through `torque-constant`." if kind == "X6" else "") + " Its name has to go into "
                      "firmware/core/src/rmd.cpp. Send us what `python -m trike_bench find` shows.")
    if "as_delivered" not in drive:     # nobody can ask for it later: the board changes the timeout at its first start
        questions = [(0x30, i) for i in (1, 2, 4, 5, 7, 8, 9)] + [(0x42, i) for i in range(4)] + [(0x62, 0), (0x70, 0)]
        answers = {f"{a:02X} {b:02X}": ask(s.board, bus, node, a, b) for a, b in questions}
        drive["as_delivered"] = {k: v.hex(" ") for k, v in answers.items() if v is not None}
    s.serial = serial
    if s.profile == "bench":
        book.content["on_rig"] = serial
    book.save()

    # A second is the longest that the board lets through. Without any timeout the motor would be unprotected.
    limit = 1000 if o.long_timeout else round(1000 * CONTROL["drive_timeout"])
    if ask(s.board, bus, node, 0xB3, 0, 0, 0, *limit.to_bytes(4, "little"), seconds=2.0) is None:
        raise Trouble("The motor did not answer when it was told after how much silence to switch itself off (0xB3).")
    s.board.run(AFTER_ROM)
    s.person.tell(f"It was told to switch itself off {limit} ms after the last command. " + (
                  "Our board shortens that again before it starts the motor the next time." if o.long_timeout else
                  "Whether it does, `python -m trike_bench first-motion` will show."))
    wanted = o.number or (JOINTS[o.joint]["node"] if o.joint else node)
    if wanted != node:
        renumber(s, bus, node, wanted)
        drive["can_id"] = wanted
    if o.joint:
        if JOINTS[o.joint]["drive"] != kind:
            s.person.tell(f"Careful: {o.joint} is made for an {JOINTS[o.joint]['drive']}, and this is an {kind}.")
        drive["for"] = o.joint
    book.save()
    s.person.tell(f"Written into {book.path}. {HAND_IN} Then write \"CAN {wanted}\" on the motor.")


def renumber(s: Session, bus: int, node: int, wanted: int) -> None:
    if not s.person.yes(f"Change its CAN number from {node} to {wanted}?"):
        raise Trouble("The number stays as it was.")
    # 0x20 with index 5. It is written into the drive's memory and counts after the next start (manual, 2.36).
    if ask(s.board, bus, node, 0x20, 5, 0, 0, *wanted.to_bytes(4, "little"), seconds=2.0) is None:
        raise Trouble("The motor did not answer. Look with python -m trike_bench find which number it has now.")
    s.board.run(AFTER_ROM)
    s.off_and_on()
    s.board.run(BOOT)
    now = [n for _, n in search(s)]
    if now != [wanted]:
        raise Trouble(f"The motor should have number {wanted} now, but these answer: {now or 'none'}.")
    s.person.tell(f"The motor has the number {wanted} now.")
