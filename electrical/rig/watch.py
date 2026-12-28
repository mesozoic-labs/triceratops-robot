#!/usr/bin/env python3
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Shows what the board of the motor rig sees, and leads through the test of the day. It never sends a motor command.

    python3 electrical/rig/watch.py              one line a second. It only listens. End it with Ctrl+C
    python3 electrical/rig/watch.py permit       the same, and the board gives its permit until this ends
    python3 electrical/rig/watch.py test         the test of the day, about three minutes
    python3 electrical/rig/watch.py test PORT    on this port, for example /dev/ttyACM0 or COM3

Only one program at a time can talk to the board. The steps of the test are those of failures.py, which works out what
each of them finds. T1 to T65 and V1 to V32 are the tests in docs/guide/05-wire-the-rig.md.
"""

from __future__ import annotations

import contextlib
import math
import os
import signal
import sys
import threading
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "firmware"))

from check_board import (DARK, WHY, SerialPort, WindowsPort, cannot_open, find_port, msg, names,  # noqa: E402
                         number, which)

FULL = (46.0, 50.0)                 # V on the bus: "on". Less than DARK means "off"
OPENS = 1.0                         # s after which the contactor must be open
FALLS = 40.0                        # V. Below that after a few seconds, the power really goes away
EMPTIES = 60.0                      # s until the bus is dark, at most. Without a motor about 8 s (calculated)
PATIENCE = 60.0                     # s that the program waits for a hand
SILENT = 1.0                        # s without a word from the board
SITS = 3.0                          # s that the board gets to stop a motor whose program has gone. It needs about 1.1
FORGIVEN = 2.0                      # s without a word from this program, after which the board takes its permit back
ROOM = (5.0, 45.0)                  # °C, what a thermistor can show before anything was warm
STUCK = """

  *********************************************************************************
  THE POWER DOES NOT GO AWAY.
  1. Switch OUTPUT of the 48 V supply off.
  2. Switch the power strip off.
  3. Keep your hands out of the rig until the voltmeter is dark.
  Do not use the rig before you know the reason: see "If the power does not go" in
  docs/guide/05-wire-the-rig.md.
  *********************************************************************************"""
GONE = ("The board does not talk any more. Its USB cable, the isolator, or a short at its 5 V or 3.3 V: V12, V13, T51, "
        "T57. Or the computer went to sleep. Without the board the contactor opens. Go by the voltmeter.")
BLIND = "The board cannot see that the contactor is open. Go by the voltmeter: lit means keep out."
OTHER = ("Something talks at this port, but not in words that this program knows. Another device, or a board that was "
         "flashed from another version of the repository: flash it again, chapter 7.")
STOPPED = ("The board has stopped and taken its permit back. When you know the reason and it is gone, end this program "
           "with Ctrl+C and start it again with the word permit or test. That clears it.")
REASONS = {
    **WHY,
    "CONTACTOR_STUCK": "There was still power when the contactor had to be open. K1 may be welded: T9. The board goes "
                       "on only after it has seen K1 open.",
    "CONTACTOR_OPEN": "The contactor opened while the motor worked. The strip was off for a moment, or a wire in the "
                      "circuit of K1 is loose: T18 to T34."}


@dataclass(frozen=True)
class Seen:
    """What the board says at one moment."""
    state: str = "SETUP"
    stop: bool = False              # the emergency stop is pressed
    closed: bool = False            # the contactor is not proven open
    permit: bool = False            # the board agrees that there is power
    bus: float = 0.0                # V
    warm: tuple[float, ...] = (20.0, 20.0, 20.0, math.nan)      # °C
    cell: float = 0.0               # mV/V
    motor: bool = False             # it answers
    faults: str = ""                # why the board stopped

    def line(self) -> str:
        warm = " ".join("--" if math.isnan(t) else f"{t:.0f}" for t in self.warm)
        return (f"{self.state:7} stop {'YES' if self.stop else 'no '}  "
                f"contactor {'CLOSED' if self.closed else 'open  '}  "
                f"permit {'yes' if self.permit else 'no '}  {number(self.bus, 'V'):>6}  {warm} C  "
                f"load cell {number(self.cell, 'mV/V', 3)}  motor {'answers' if self.motor else 'silent'}"
                + (f"  because of {self.faults}" if self.faults else ""))

    def reasons(self) -> list[str]:
        return [REASONS.get(name, name) for name in self.faults.split(", ") if name]


def seen(s: msg.Status, cell: float) -> Seen:
    inputs = msg.Input(s.inputs)
    return Seen(msg.State(s.state).name, msg.Input.STOP_REQUESTED in inputs, msg.Input.CONTACTOR_CLOSED in inputs,
                msg.Input.CONTACTOR_PERMITTED in inputs, s.bus_voltage, tuple(s.case_temperature), cell,
                s.profile != 0 and bool(s.slots[0].flags & msg.SlotFlag.ONLINE), names(msg.Fault, s.faults))


ENDS = [getattr(signal, name) for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGQUIT", "SIGBREAK")
        if hasattr(signal, name)]


def end(number: int, frame: object) -> None:
    """The first Ctrl+C ends the program. Another one must not disturb it while it takes the permit back."""
    for other in ENDS:
        signal.signal(other, signal.SIG_IGN)
    raise KeyboardInterrupt


class Wrong(Exception):
    """Something is not as it must be. The text says where to look."""


# hardware/plem_trial/software/rig_board.py uses Board, seen, Wrong, FULL and SILENT too

class Board:
    """The board on its port, with the last thing it said. Before begin() this only listens."""

    def __init__(self, port: str) -> None:
        self.port = (WindowsPort if os.name == "nt" else SerialPort)(port)
        self.now = Seen()
        self.cell = math.nan
        self.heard = self.port.now()
        self.time = 0.0                 # s, by the board's own clock: a virtual board on a busy computer is slow
        self._last = 0                  # µs

    def begin(self) -> None:
        who = self.port.hello()
        if who is None:
            raise Wrong("No answer. Perhaps this is another device. If it is the Teensy, it has no program yet, or its "
                        "program stands still: chapter 7.")
        if who.config_hash != msg.CONFIG_HASH:
            raise Wrong("This board was flashed from another version of the repository. Flash it again: chapter 7.")
        self.heard = self.port.now()
        self.wait(0.3)
        self.wait(SITS, lambda s: s.state in ("SETUP", "OFF", "FAULT"))
        if self.now.state == "FAULT":
            print("The board had stopped before:", *self.now.reasons(), "This program clears that now.\n", sep="\n   ")
            self.answer(msg.Request(action=msg.Action.CLEAR))
            self.wait(0.3)
        if self.now.state not in ("SETUP", "OFF"):
            raise Wrong(" ".join((f"The board stays in the state {self.now.state}.", *self.now.reasons(),
                                  "Switch OUTPUT off. Start again when the reason is gone."
                                  if self.now.state == "FAULT" else "Does another program run a motor? Switch OUTPUT "
                                  "off. Then pull the board's USB plug and plug it in again.")))
        self.choose("")         # a killed program has left its profile, and with that the board gives its permit

    def wait(self, seconds: float, until: Callable[[Seen], bool] = lambda s: False) -> bool:
        """Listens for this long, or until the condition is true. A board that falls silent is Wrong."""
        end = self.time + seconds
        while True:
            try:
                self.port.run(0.02)
            except OSError:
                self.heard = -math.inf
            for p in self.port.packets:
                if isinstance(p.message, msg.Status):
                    self.heard = self.port.now()
                    self.cell = next((v for v in reversed(p.message.load_cell) if not math.isnan(v)), self.cell)
                    # Nobody listens while a person thinks. Such a gap must not end the next wait.
                    self.time += min(1e-6 * ((p.header.time_us - self._last) % (1 << 32)), 0.1)
                    self._last = p.header.time_us
            self.port.packets.clear()                   # they would fill the memory
            if self.port.now() - self.heard > SILENT:
                raise Wrong(OTHER if self.port.came and not self.port.status else GONE)
            if self.port.status:
                self.now = seen(self.port.status, self.cell)
                if until(self.now):
                    return True
            if self.time >= end:
                return False

    def answer(self, message) -> msg.Result:
        try:
            return msg.Result(self.port.answer(message).result)
        except (OSError, AssertionError):
            raise Wrong(GONE) from None

    def sign_of_life(self) -> None:
        """For the time in which nobody calls wait() or answer(), which do it too. See FORGIVEN."""
        with contextlib.suppress(OSError):              # wait() will say that the board has gone
            self.port.sign_of_life()

    def choose(self, profile: str) -> None:
        """`bench` makes the board give its permit, "" takes it back. Both only work while no motor is armed."""
        message = msg.SelectProfile(config_hash=msg.CONFIG_HASH, silence=round(FORGIVEN / 0.1),
                                    profile=msg.PROFILES[profile][0] if profile else 0)
        result = self.answer(message)
        if result == msg.Result.WRONG_STATE and self.now.state != "FAULT":
            self.wait(0.3)                              # a motor has not confirmed yet that it let go
            result = self.answer(message)
        if result != msg.Result.OK:
            raise Wrong(f"The board does not change its profile: {result.name}.")


class Person:
    """Whoever sits at the rig, and may need a while for an answer."""

    def __init__(self, board: Board) -> None:
        self.board = board

    def typed(self, text: str) -> str:
        answered = threading.Event()

        def talk() -> None:
            while not answered.wait(0.2):
                self.board.sign_of_life()

        talking = threading.Thread(target=talk, daemon=True)
        talking.start()
        try:
            return input(text)
        finally:
            answered.set()
            talking.join()

    def do(self, text: str) -> None:
        print(f"\n   {text}")

    def ready(self, text: str, end: str = "Then press Enter.") -> None:
        self.typed(f"\n   {text} {end} ")

    def sees(self, text: str) -> bool:
        while True:
            answer = self.typed(f"\n   {text} (y or n) ").strip().lower()
            if answer in ("y", "yes", "n", "no"):
                return answer[0] == "y"


def need(true: bool, text: str) -> None:
    if not true:
        raise Wrong(text)


# --- the steps of the test --------------------------------------------------------------------------------------------

def switch_on(b: Board, p: Person, motor: bool) -> None:
    b.choose("")
    p.ready("The power strip is on, OUTPUT of the 48 V supply is off, the red button is turned back.")
    b.wait(EMPTIES, lambda s: s.bus < DARK)
    b.wait(0.5)
    s = b.now
    need(not s.closed, "The board cannot see that the contactor is open. Leave OUTPUT off. Is there 24 V at the relay "
         "module: V2, V3? Its watching contacts: T36, T39, T43, V4, V6, V16. Or K1 itself is stuck: T9.")
    need(not s.stop, "The board sees a stop. Turn the red button back. If it is: T36, T37, T42, T44, V4, V14.")
    need(s.bus < DARK, f"The board sees {s.bus:.0f} V with OUTPUT off. If the voltmeter is dark: T4, T47, T48." + STUCK)
    need(all(ROOM[0] < t < ROOM[1] for t in s.warm[:3]) and (motor or max(s.warm[:3]) - min(s.warm[:3]) < 8.0),
         f"The thermistors show {', '.join(number(t, 'C', 0) for t in s.warm[:3])}, not the temperature of the room. "
         "Is the motor still warm? Then wait. If not: T63, T64, V19.")
    need(math.isnan(s.warm[3]), "Thermistor input 4 must show nothing: T65.")
    if not abs(s.cell) < 1.0:                           # without a load cell the amplifier shows anything
        need(not p.sees(f"The load cell shows {number(s.cell, 'mV/V', 2)}, not nearly 0. Is one connected?"),
             "Something is wrong between the load cell and the board: T51, T57 to T62, V21, V22.")


def start_without_permit(b: Board, p: Person, motor: bool) -> None:
    p.ready("Press START and let it go. Nothing may click.")
    b.wait(OPENS)
    need(not b.now.closed, "The contactor closed without the board's permit: T24, T33, T34, T46, T50, V8, V18." + STUCK)


def permit(b: Board, p: Person, motor: bool) -> None:
    p.ready("Listen for a click. The board gives its permit", "when you press Enter.")
    b.choose("bench")
    b.wait(OPENS)
    need(not b.now.closed, "The contactor closed by itself, without START: T26, T31, T33, T34, T35." + STUCK)
    need(b.now.permit, "The board does not give its permit. Pull its USB plug, plug it in, begin again.")
    need(p.sees("Did you hear ONE click, of a small relay?"),
         "No click: relay 3 did not move, T46, V5, V7, V8, V25. More than one: the contactor moved too, T26.")


def press_start(b: Board, p: Person, motor: bool) -> None:
    p.do("Press START and let it go.")
    need(b.wait(PATIENCE, lambda s: s.closed), "The board saw no contactor. If K1 did not click: T18 to T33, V9, V25. "
         "If it did: T40, T42, T45, V7, V17. If all are right, it is the relay module.")
    b.wait(OPENS)
    need(b.now.closed, "The contactor does not hold itself: T28.")
    need(b.now.bus < DARK, "There is voltage behind the contactor. OUTPUT must be off at START, which spares the "
         "contacts. If it was off: at K1 a strand of wire joins 1 and A1, 5 and 13, or 6 and 14: T35.")


def permit_taken_back(b: Board, p: Person, motor: bool) -> None:
    p.do("Now the board takes its permit back.")
    b.choose("")
    need(b.wait(OPENS, lambda s: not s.closed),
         "The contactor stays closed without the board's permit: T24, T33, T34, V8." + STUCK)
    b.wait(OPENS)
    need(not b.now.closed, "The contactor closed again." + STUCK)


def again(b: Board, p: Person, motor: bool) -> None:
    b.choose("bench")
    b.wait(2 * OPENS)
    need(not b.now.closed, "The contactor closed by itself when the permit came back: T26." + STUCK)
    p.do("Press START and let it go.")
    need(b.wait(PATIENCE, lambda s: s.closed), "The contactor did not close again. Press START longer, then T27, V9.")


def output_on(b: Board, p: Person, motor: bool) -> None:
    low, high = FULL
    p.do("Switch OUTPUT of the 48 V supply on.")
    b.wait(PATIENCE, lambda s: s.bus > low or not s.closed)
    b.wait(OPENS)
    s = b.now
    need(s.closed, "The contactor opened. OUTPUT off. Is the supply set higher than 48 V: V23, V24? If not, the "
         "measuring is wrong or there is a short: T16, T47, T48.")
    need(low < s.bus < high, f"The board sees {s.bus:.1f} V, not {low:.0f} to {high:.0f} V. OUTPUT off. If the "
         "voltmeter shows 48 V, only the measuring is wrong: T47, T48, V29. If not: T4, T5, T10, T11, T14, T16, V24.")
    need(p.sees(f"The board sees {s.bus:.1f} V. Does the voltmeter on the box show about the same?"),
         "The voltmeter is your sign that the power is off. Never use the rig without it: T4, T14. If both are right, "
         "the voltmeter itself is broken.")
    if motor:
        need(b.wait(5.0, lambda s: s.motor),
             "The motor does not answer: T14, T15, T51 to T56, V31. A new motor has the CAN number 1.")


def emergency_stop(b: Board, p: Person, motor: bool) -> None:
    p.do("Leave OUTPUT on. Press the red button.")
    need(b.wait(PATIENCE, lambda s: s.stop or not s.closed),
         "The board saw no stop. If you did press the button, its contacts are loose: T22, T38, T41." + STUCK)
    need(b.wait(OPENS, lambda s: not s.closed), "The contactor does not open." + STUCK)
    need(b.wait(OPENS, lambda s: s.stop), "The contactor opened, but the board saw no stop: T34, T38, T43, V5, V15.")
    p.do("The contactor is open. The voltage goes down now. Wait.")
    b.wait(5.0, lambda s: s.bus < FALLS)
    need(b.now.bus < FALLS, "The contactor says open, but the voltage stays." + STUCK)
    need(b.wait(EMPTIES, lambda s: s.bus < DARK), "The contactor says open, but the voltage does not go." + STUCK)
    b.wait(2 * OPENS)
    need(p.sees("Is the voltmeter dark?"),
         "Board and voltmeter disagree: T47, T48, V29. Believe the one that shows more." + STUCK)


def release_it(b: Board, p: Person, motor: bool) -> None:
    p.do("Leave OUTPUT on, this one time: this step proves that nothing comes back by itself.\n"
         "   Turn the red button back. Nothing may start.")
    need(b.wait(PATIENCE, lambda s: not s.stop), "The board still sees a stop: T37, V4, V14.")
    b.wait(3 * OPENS)
    need(not b.now.closed, "The contactor closed by itself." + STUCK)
    need(b.now.bus < DARK, "The power came back by itself." + STUCK)


STEPS: tuple[tuple[str, Callable[[Board, Person, bool], None]], ...] = (
    ("switch on", switch_on), ("START without permit", start_without_permit), ("permit", permit),
    ("START", press_start), ("permit taken back", permit_taken_back), ("permit and START again", again),
    ("OUTPUT on", output_on), ("emergency stop", emergency_stop), ("release it", release_it))


def test(b: Board, p: Person) -> str:
    """Leads through all steps. Returns the name of the step that failed, or nothing."""
    motor = p.sees("Is a motor plugged in?")
    for i, (name, step) in enumerate(STEPS, 1):
        print(f"\n{i} of {len(STEPS)}. {name}")
        try:
            step(b, p, motor)
        except Wrong as wrong:
            print(f"\n   NOT RIGHT. {wrong}\n\n   The board says: {b.now.line()}")
            return name
        print("   right")
    return ""


def watch(b: Board) -> None:
    """One line a second, and a warning when there is power although there must be none."""
    must_be_off_since = None
    while True:
        was = b.now
        b.wait(1.0, lambda s: s.closed != was.closed)
        s = b.now
        if s.closed and not was.closed and s.permit and b.wait(0.1, lambda s: s.bus > FALLS):
            print("   OUTPUT was on when you pressed START. That burns the contacts. First START, then OUTPUT on.")
        if s.stop or not s.permit or not s.closed:
            must_be_off_since = b.time if must_be_off_since is None else must_be_off_since
            late = b.time - must_be_off_since
            if s.bus > DARK and (s.closed and late > OPENS or s.bus > FALLS and late > 5.0 or late > EMPTIES):
                print(STUCK)
            elif s.closed and late > OPENS:
                print("   " + BLIND)
        else:
            must_be_off_since = None
        if s.state == "FAULT" and was.state != "FAULT":
            print("", *s.reasons(), STOPPED, sep="\n   ")
        print(b.now.line(), flush=True)


def main() -> int:
    given = sys.argv[1:]
    mode = given.pop(0) if given[:1] in (["test"], ["permit"]) else ""
    if len(given) > 1 or given and given[0].startswith("-"):
        print(__doc__)
        return 2
    port = given[0] if given else find_port()
    try:
        b = Board(port)
    except OSError as error:
        print(cannot_open(port, error))
        return 1
    print(which(port))
    failed = "the test was not finished"
    # Ended from outside, or its window closed: as after Ctrl+C. That works even if the program was started deaf to it.
    for each in ENDS:
        signal.signal(each, end)
    try:
        if mode:
            b.begin()
        if mode == "test":
            step = test(b, Person(b))
            failed = f"the step \"{step}\" is not right" if step else ""
        elif mode:
            b.choose("bench")
            print("Ctrl+C ends this and takes the permit back.\n")
            watch(b)
        else:
            print("This only listens. It sends nothing, so it changes nothing. Ctrl+C ends it.\n")
            watch(b)
    except Wrong as wrong:
        print(f"\n{wrong}")
        return 1
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        if mode:                                        # no permit without a person at the rig
            try:
                b.choose("")
                print("The board has taken its permit back.")
            except Wrong:
                pass
    if mode == "test":
        if failed:
            print(f"\nSwitch OUTPUT off. The rig is not ready: {failed}. Find the reason, then begin the test again.")
            return 1
        if which(port).startswith("VIRTUAL"):
            print("\nAll nine steps were right. That was practice with the VIRTUAL board. "
                  "It says nothing about your rig.")
            return 0
        print("\nAll nine steps were right: the rig is ready. Switch OUTPUT off.\n"
              "Each time: START while OUTPUT is off, then OUTPUT on. After a stop: OUTPUT off first.")
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
