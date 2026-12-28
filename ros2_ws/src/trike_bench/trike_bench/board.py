# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""One conversation with the board: who it is, what it sees, power, arming, and an end that is safe.

    board = Board(Port(name))
    board.begin()                       is it the right one?
    board.choose("bench")               from here on it gives its permit for the 48 V, as long as this program lives
    board.arm()                         every joint holds where it is
    board.run(2.0, stream=...)          moves
    board.release()                     sits down and takes the permit back

One thread at a time may use a Board. run() is the only place that listens and speaks.
"""

from __future__ import annotations

import contextlib
import math
from collections.abc import Callable

from . import framing
from . import link_messages as msg

SILENCE = 2.0       # s without a word from this program, after which the board takes its permit back (motors off)
ALIVE = 0.5         # s between two signs of life
DEAF = 1.0          # s without a word from the board, after which it counts as gone
LET_GO = 0.6        # s that the board may need until each motor has confirmed that it let go
FULL = (46.0, 50.0)     # V on the bus: "the 48 V are there"
HOLD = {"bench": (5.0, 0.3), "leg": (100.0, 3.0), "robot": (150.0, 5.0)}    # kp, kd with which a drive waits

State, Mode, Action, Result, Flag, Input = msg.State, msg.Mode, msg.Action, msg.Result, msg.SlotFlag, msg.Input


class Trouble(Exception):
    """Something is not as it must be. The text is for the person at the bench."""


class Gone(Trouble):
    """The board does not talk any more."""


class Stopped(Trouble):
    """The board has stopped the drives by itself. faults: its reasons at that moment."""

    def __init__(self, text: str, faults: int = 0) -> None:
        super().__init__(text)
        self.faults = msg.Fault(faults)


# The words before and after a hand goes behind the clear sheet: the same on every screen and in every chapter
HAND_IN, HAND_OUT = "Red button. When the voltmeter is dark, OUTPUT off.", "Hand out, button back."

REASONS = {     # what a person can do about it. How the power comes back is said by Session.power() alone, in its order
    "STOP_REQUEST": "somebody pressed the red button, or the stop circuit opened",
    "HOST_TIMEOUT": "this program was silent for too long: the computer is too busy",
    "DRIVE_LOST": "a drive does not answer: its plug, its power, its CAN wires",
    "DRIVES_LOST": "several drives, or the only one that worked, do not answer: plugs, power, CAN wires",
    "DRIVE_ERROR": "a drive reports an error. It may keep it until it has been without power",
    "DRIVE_HOT": "a drive is too hot. Let it cool down",
    "BUS_OVERVOLTAGE": "the bus voltage was too high: the clamp did not burn what the drive gave back",
    "BUS_UNDERVOLTAGE": "there are no 48 V. Is OUTPUT on?",
    "POSITION_LIMIT": "a joint passed its limit",
    "OVERSPEED": "a drive turned much too fast",
    "BAD_COMMAND": "a command was not a number, or the first one was too far away or too strong",
    "LOOP_LATE": "the board's control loop was late",
    "WRONG_DRIVE": "a drive is not the model that belongs here, or two motors on the cable have the same number. See "
                   "python -m trike_bench setup-drive",
    "CAN_ERROR": "the CAN bus does not work: wires, terminating resistors",
    "CONTACTOR_OPEN": "the contactor is open",
    "SENSOR_LOST": "a sensor stopped answering, a motor stopped telling its angle, or its angle and its speed do not "
                   "fit together. In the first run of a motor that can mean that we read its speed in a wrong scale",
    "INTERNAL": "the firmware found a mistake of its own. Please report it",
    "CONTACTOR_STUCK": "THE POWER DID NOT GO WHEN THE CONTACTOR HAD TO BE OPEN. Switch the supply off and keep out "
                       "until you know why",
    "DRIVE_NOT_LIMP": "A MOTOR WAS TOLD TO LET GO AND DID NOT CONFIRM IT. Do not go on with it before you know why",
    "JOINT_BLOCKED": "a joint did not get where it should, although its motor pushed hard. Is a pin still in, is "
                     "something in its way, does it carry too much, or does its zero belong to another motor?",
}


def names(kind, bits: int) -> list[str]:
    return [item.name for item in kind if bits & item]


def why(faults: int) -> str:
    return "; ".join(REASONS.get(name, name) for name in names(msg.Fault, faults)) or "the board gave no reason"


class Board:
    def __init__(self, port) -> None:
        self.port = port
        self.identity: msg.Identity | None = None
        self.status: msg.Status | None = None
        self.time = 0                           # the board's clock at the last status, µs. It never jumps back to 0
        self.profile = ""
        self.cleared = ""                       # why the board had stopped before this program came
        self.listeners: list[Callable[[msg.Status, int], None]] = []    # called with each status and its time
        self.notices: list[Callable[[msg.Notice, int], None]] = []
        self.answers: list[Callable[[framing.Packet, float], None]] = []    # called with all else, and when it came
        self.said: list[Callable[[msg.Command, float], None]] = []      # called with each command and its time
        self.stream: Callable[[], msg.Command] | None = None            # gives the next command
        self.every = 0.01                       # s between two commands. 0: one for each status
        self._decoder = framing.Decoder()
        self._answers: list[framing.Packet] = []
        self._sequence = self._stamp = 0
        self._last_clock: int | None = None
        self._next = self._spoke = -math.inf
        self._heard = port.now()
        self._warned = False

    # --- listening and speaking ---------------------------------------------------------------------------------------

    def _awake(self, now: float) -> None:
        """After too long a silence the motors are off, and the board has forgotten the one on the rig."""
        pause = now - self._spoke
        if self.profile and pause > 0.9 * SILENCE:
            self._spoke = now
            raise Trouble(f"This program was held up for {pause:.0f} seconds, and so the board has taken its permit "
                          "back. Did the computer sleep, or does it have too much else to do? Start again.")

    def send(self, message) -> int:
        self._awake(self.port.now())
        self._sequence = (self._sequence + 1) & 0xFFFF
        self._spoke = self.port.now()
        self._stamp = max(int(self._spoke * 1e6), self._stamp + 1)      # never twice the same, as in delay.py
        try:
            self.port.write(framing.encode(message, self._sequence, self._stamp))
        except OSError as error:
            raise Gone(f"The board has gone: {error}. Is its USB cable in?") from None
        return self._sequence

    def _command(self) -> None:
        command = self.stream()
        now = self.port.now()
        self.send(command)
        for listener in self.said:
            listener(command, now)

    def run(self, seconds: float, until: Callable[[], bool] = lambda: False) -> bool:
        """Listens and streams for this long, or until the condition is true after a new status."""
        end = self.port.now() + seconds
        while True:
            now = self.port.now()
            self._awake(now)
            if self.stream and self.every > 0.0 and now >= self._next:
                self._next = max(self._next + self.every, now - self.every)
                self._command()
            if now - self._spoke >= ALIVE:
                self.send(msg.Hello())
            try:
                data = self.port.read()
            except OSError as error:
                raise Gone(f"The board has gone: {error}. Is its USB cable in?") from None
            came, news = self.port.now(), False
            for packet in self._decoder.feed(data):
                self._heard = came
                if isinstance(packet.message, msg.Status):
                    self._take(packet)
                    news = True
                elif isinstance(packet.message, msg.Notice):
                    for listener in self.notices:
                        listener(packet.message, self.time)
                    self._twins(packet.message)
                else:
                    self._answers.append(packet)
                    for listener in self.answers:
                        listener(packet, came)
            if news and until():
                return True
            if now - self._heard > DEAF:
                raise Gone("The board does not talk any more. Its USB cable, or the computer went to sleep.")
            if now >= end:
                return False

    def _twins(self, notice: msg.Notice) -> None:
        """Two motors with one number obey together, and one of them may lie loose on the table."""
        if notice.event == getattr(msg.Event, "SAME_ID", None) and not self._warned:
            self._warned = True                 # once is enough: the end of the program listens too
            raise Trouble(f"Two motors answer to the CAN number {notice.value:.0f}. {HAND_IN} Then look along every "
                          "cable, and unplug all of them but one.")

    def _take(self, packet: framing.Packet) -> None:
        clock = packet.header.time_us
        if self._last_clock is not None:        # it wraps after 71 minutes, and may fall back a little after a SAVE
            self.time += (clock - self._last_clock + (1 << 31)) % (1 << 32) - (1 << 31)
        self._last_clock = clock
        self.status = packet.message
        for listener in self.listeners:
            listener(self.status, self.time)
        if self.stream and self.every <= 0.0:
            self._command()

    def ask(self, message, kind=msg.Ack, seconds: float = 0.7, tries: int = 3):
        """Sends until the answer is there. The board sends each answer only once, and it can get lost."""
        for _ in range(tries):
            self._answers.clear()
            sequence = self.send(message)
            found = []

            def answered(number=sequence, box=found) -> bool:
                box[:] = [p.message for p in self._answers if isinstance(p.message, kind)
                          and (kind is not msg.Ack or p.message.sequence == number)]
                return bool(box)

            if self.run(seconds, answered) or answered():
                return found[-1]
        raise Gone(f"The board does not answer {type(message).__name__}.")

    # --- who is there? ------------------------------------------------------------------------------------------------

    def begin(self) -> msg.Identity:
        """The first words. What comes before the answer may be left over from an earlier program."""
        self.port.write(b"\0")
        self._heard = self.port.now()
        try:
            self.identity = self.ask(msg.Hello(), msg.Identity, 0.4, 5)
        except Gone:
            raise Gone("No answer. Either another program uses this board, or it has no firmware yet: chapter 7 of "
                       "docs/guide.") from None
        if self.identity.config_hash != msg.CONFIG_HASH:
            raise Trouble("This board was flashed from another version of the repository. Flash it again: chapter 7 of "
                          "docs/guide.")
        self.status = None
        self.run(1.0, lambda: True)
        # A program that died while a motor worked: the board needs about a second to sit down.
        self.run(3.0, lambda: self.state in (State.SETUP, State.OFF, State.FAULT))
        if self.state == State.FAULT:
            self.cleared = why(self.status.faults)
            self.request(Action.CLEAR)
            self.run(1.0, lambda: self.state != State.FAULT)
        if self.state not in (State.SETUP, State.OFF):
            raise Trouble(f"The board stays in the state {self.state.name}: {why(self.status.faults)}.")
        return self.identity

    @property
    def virtual(self) -> bool:
        return bool(self.identity and self.identity.virtual_board)

    @property
    def state(self) -> State:
        return State(self.status.state)

    def sees(self, item: Input) -> bool:
        return bool(self.status and self.status.inputs & item)

    @property
    def slots(self) -> list[tuple[str, int, int]]:
        """(name, CAN ID, bus) of each drive of the profile."""
        return msg.PROFILES[self.profile][1] if self.profile else []

    def flags(self, slot: int) -> Flag:
        return Flag(self.status.slots[slot].flags)

    def angle(self, slot: int) -> float:
        return self.status.slots[slot].position

    # --- profile, power, arming ---------------------------------------------------------------------------------------

    def request(self, action: Action, argument: int = 0, seconds: float = 1.2) -> msg.Ack:
        return self.ask(msg.Request(action=action, argument=argument), seconds=seconds)

    def patiently(self, message, kind=msg.Ack, **options):
        """Asks again while a motor has not confirmed yet that it let go. A refused message has done nothing."""
        end = self.port.now() + LET_GO
        while (answer := self.ask(message, kind, **options)).result == Result.WRONG_STATE and self.port.now() < end:
            self.run(0.05)
        return answer

    def choose(self, profile: str) -> None:
        """"" takes the permit back. The board does that by itself when it hears nothing for SILENCE."""
        number = msg.PROFILES[profile][0] if profile else 0
        ack = self.patiently(msg.SelectProfile(config_hash=msg.CONFIG_HASH, profile=number,
                                               silence=round(SILENCE / 0.1)))
        if ack.result != Result.OK:
            raise Trouble(f"The board does not change its profile: {Result(ack.result).name}.")
        self.profile = profile

    def powered(self) -> bool:
        """A contactor without its permit is about to open: after a fault only START brings the power back."""
        return (self.sees(Input.CONTACTOR_CLOSED) and self.sees(Input.CONTACTOR_PERMITTED)
                and not self.sees(Input.STOP_REQUESTED) and self.status.bus_voltage > FULL[0])

    def ready(self, needed: list[int] | None = None) -> bool:
        """Power is there, and each drive answers. needed: slots, all of them if None."""
        slots = range(len(self.slots)) if needed is None else needed
        return self.powered() and all(Flag.ONLINE in self.flags(i) for i in slots)

    def calibration(self, slot: int) -> msg.Calibration:
        """What the board believes about this drive."""
        return self.ask(msg.ReadCalibration(slot=slot), msg.Calibration)

    def calibrate(self, calibration: msg.Calibration) -> None:
        ack = self.ask(calibration)
        if ack.result != Result.OK:
            raise Trouble(f"The board does not take this calibration: {Result(ack.result).name}.")

    def order(self, bus: int, node: int, data: bytes, seconds: float = 0.6) -> bytes | None:
        """One raw command to a drive, for setting it up. None if no drive answers. Never repeated once it was passed
        on: some of these write to the drive's memory, which wears out."""
        message = msg.DriveAccess(bus=bus, node=node)
        message.data[:] = data
        reply = self.patiently(message, msg.DriveReply, seconds=seconds, tries=1)
        if reply.result == Result.NO_REPLY:
            return None
        if reply.result != Result.OK:
            raise Trouble(f"The board does not pass the command {data.hex(' ')} on: {Result(reply.result).name}.")
        return bytes(reply.data)

    def hold(self, **targets: msg.SlotCommand) -> Callable[[], msg.Command]:
        """A stream that keeps every joint where it is now, except for those named."""
        kp, kd = HOLD[self.profile]
        command = msg.Command()
        for i, (name, _, _) in enumerate(self.slots):
            here = self.angle(i)
            command.slots[i] = targets.get(name) or (
                msg.SlotCommand(mode=Mode.IDLE) if math.isnan(here)
                else msg.SlotCommand(mode=Mode.IMPEDANCE, position=here, kp=kp, kd=kd))
        return lambda: command

    def arm(self) -> None:
        """OFF to ACTIVE. Every joint holds where it is, until somebody changes the stream."""
        self.every = 0.01
        self.stream = self.hold()
        ack = self.request(Action.ARM, seconds=2.5)
        if ack.result != Result.OK and self.state not in (State.ARMING, State.ACTIVE):     # or an answer got lost
            self.stream = None
            raise Trouble(self.refusal(ack))
        # The angles of this moment count: a limp joint may have moved while the board checked.
        self.run(1.0, lambda: self.state == State.ARMING)
        self.stream = self.hold()
        if not self.run(3.0, lambda: self.state not in (State.OFF, State.ARMING)) or self.state != State.ACTIVE:
            raise Stopped(f"The drives did not start: {why(self.status.faults)}.", self.status.faults)

    def refusal(self, ack: msg.Ack) -> str:
        """Why it does not arm."""
        who = ", ".join(name for i, (name, _, _) in enumerate(self.slots) if ack.detail >> i & 1)
        result = Result(ack.result)
        text = {
            Result.NOT_READY: why(ack.detail),
            Result.NOT_CALIBRATED: f"not calibrated: {who}",
            Result.NO_REPLY: f"no answer from {who}",
            Result.TIMEOUT_UNPROVEN: f"nobody has seen that {who} switches itself off when the board falls silent: "
                                     "python -m trike_bench first-motion, on the rig",
            Result.ANGLES_DISAGREE: f"{who} reports two different angles. Take the zero again",
        }.get(result, result.name)
        return f"The board does not start the drives: {text}."

    def check(self, *fine: State) -> None:
        """Raises if the board has stopped by itself, or is in another state than one of these."""
        if self.state == State.FAULT or fine and self.state not in fine:
            raise Stopped(f"The board has stopped: {why(self.status.faults)}.", self.status.faults)

    def sit(self) -> None:
        """Damping only, then limp. Also right when nothing moves."""
        self.stream = None
        if self.state in (State.ARMING, State.ACTIVE):
            self.request(Action.SIT, seconds=0.4)
        self.run(2.5, lambda: self.state in (State.SETUP, State.OFF, State.FAULT))

    def release(self) -> bool:
        """The end of every program: no motor works, and the board takes its permit back. False if nobody knows."""
        self.stream = None
        for _ in range(3):
            with contextlib.suppress(Trouble, OSError):
                self.port.write(b"\0")          # we may have been stopped in the middle of a message
                self._heard = self.port.now()
                self.run(0.05)
                self.sit()
                if self.state in (State.SETUP, State.OFF):
                    self.choose("")
                if self.run(0.5, lambda: not self.sees(Input.CONTACTOR_PERMITTED)):
                    self.profile = ""
                    return True
        return False
