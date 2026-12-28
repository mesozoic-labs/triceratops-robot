# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""watch: what the board sees, once a second. No drive is armed here.

With a profile it takes the board for that long: the board gives its permit for the 48 V, so START works, and takes the
permit back when this program ends. Without a profile it only listens. It sends nothing at all, so it changes nothing.
"""

from __future__ import annotations

import datetime
import math
from collections.abc import Callable

from . import framing
from . import link_messages as msg
from .board import DEAF, Board, Gone, why
from .ports import open_port, who
from .robot import BUS_VOLTAGE

Input, Flag, State = msg.Input, msg.SlotFlag, msg.State
SLOTS = {number: slots for number, slots in msg.PROFILES.values()}
OTHER_VERSION = ("Bytes come from the board, but no message that this computer understands. Board and computer are "
                 "from different versions of the repository, or another device has this name. Chapter 7 of docs/guide.")


AROUND = ("THE CONTACTOR SAYS THAT IT IS OPEN, BUT THE MOTORS HAVE POWER. Then no red button can cut it. SWITCH "
          "OUTPUT OFF NOW, and keep your hands out until the voltmeter is dark. A wire leads around the contactor, or "
          "the line that watches it is broken: chapter {} of docs/guide.")
LONG = 3        # lines, one a second. The bus is below 40 V 1.1 s after a stop, even if the clamp is dead


def options(parser) -> None:
    parser.add_argument("--profile", choices=("bench", "leg", "robot"),
                        help="hold the permit for the 48 V for this machine. Without it the program only listens")


def drives(status: msg.Status, slots: list) -> str:
    """Every drive that belongs to this profile, whether it answers, and the angle of a joint that has its zero."""
    said = []
    for (name, node, _), slot in zip(slots, status.slots):
        flags = Flag(slot.flags)
        here = Flag.ONLINE in flags
        angle = f"{math.degrees(slot.position):+.1f}°, " if Flag.ZEROED in flags else ""
        what = ("silent" if not here else "WRONG TYPE" if slot.temperature and Flag.MODEL_MATCHES not in flags
                else f"{angle}{slot.temperature:.0f} °C")
        said.append(f"{name} ({node}) {what}")
    return ", ".join(said)


def thermistors(status: msg.Status) -> str:
    """Our own thermometers. They also work while the motors have no power, and then nobody else knows what is hot."""
    warm = [f"{i} {t:.0f} °C" for i, t in enumerate(status.case_temperature, 1) if not math.isnan(t)]
    return f"thermistors: {', '.join(warm)}" if warm else ""


def line(status: msg.Status, slots: list) -> str:
    inputs = Input(status.inputs)
    parts = [f"{datetime.datetime.now():%H:%M:%S}  {State(status.state).name:8}",
             "stop line OPEN  " if Input.STOP_REQUESTED in inputs else "stop line closed",
             "contactor CLOSED" if Input.CONTACTOR_CLOSED in inputs else "contactor open  ",
             "permit yes" if Input.CONTACTOR_PERMITTED in inputs else "permit no ",
             "bus  --   " if math.isnan(status.bus_voltage) else f"bus {status.bus_voltage:4.1f} V"]
    if status.profile:
        parts += [drives(status, slots), thermistors(status)]
    if status.faults:
        parts.append(f"STOPPED: {why(status.faults)}")
    return "  ".join(part for part in parts if part)


def hold(board: Board, tell: Callable[[str], None], profile: str, end: Callable[[], bool] = lambda: False) -> None:
    """Holds the permit and shows a line a second, until `end` or an exception."""
    board.begin()
    if board.cleared:
        tell(f"The board had stopped before: {board.cleared}. That is cleared now.")
    try:
        board.choose(profile)
        tell(f"The board gives its permit for the {profile}. START closes the contactor. No drive will move. The stop "
             "line is open while a stop button is pressed, and after that until START. End with Ctrl-C: then the board "
             "takes its permit back, and the contactor opens.")
        told, live = False, 0
        while not end():
            board.run(1.0)
            tell(line(board.status, board.slots))
            if board.status.faults and not told:
                tell("The board stays like that. When you know why, end this program and start it again.")
            told = bool(board.status.faults)
            power = board.status.bus_voltage > BUS_VOLTAGE["min"]
            live = live + 1 if power and not board.sees(Input.CONTACTOR_CLOSED) else 0
            if live == LONG:
                tell(AROUND.format("5" if profile == "bench" else "12"))
    finally:
        try:
            gone = board.release()
        except Gone:
            gone = False
        tell("The board has taken its permit back." if gone else
             "THE BOARD DID NOT SAY THAT IT HAS TAKEN ITS PERMIT BACK. Press the red button and switch the supply off.")


def listen(port, tell: Callable[[str], None], end: Callable[[], bool] = lambda: False) -> None:
    """Never writes a byte."""
    decoder = framing.Decoder()
    status, came, heard = None, 0, port.now()
    next_line = heard + 1.0
    while not end():
        try:
            data = port.read()
        except OSError as error:
            raise Gone(f"The board has gone: {error}. Is its USB cable in?") from None
        now = port.now()
        came += len(data)
        for packet in decoder.feed(data):
            if isinstance(packet.message, msg.Status):
                status, heard = packet.message, now
        if now < next_line:
            continue
        next_line = now + 1.0
        if now - heard > DEAF:
            status = None
        if status:
            tell(line(status, SLOTS.get(status.profile, [])))
        else:
            tell(OTHER_VERSION if came else "The board says nothing.")
        came = 0


def watch(profile: str | None, port_name: str | None,
          tell: Callable[[str], None] = lambda text: print(text, flush=True)) -> None:
    port = open_port(port_name)
    tell(who(port.name))
    try:
        if profile:
            hold(Board(port), tell, profile)
        else:
            listen(port, tell)
    finally:
        port.close()
