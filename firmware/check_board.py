#!/usr/bin/env python3
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Asks a board who it is and what it sees. Nothing moves, and afterwards the board gives no permit for the 48 V.

    python3 firmware/check_board.py                      the only Teensy, or the virtual board
    python3 firmware/check_board.py /dev/ttyACM0         this port

It ends with 1 if something is wrong. Computer, below, is the smallest program that can talk to the board. The tests and
electrical/rig/watch.py use it too.
"""

from __future__ import annotations

import contextlib
import errno
import glob
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/trike_bench"))

from trike_bench import framing, link_messages as msg  # noqa: E402

PLACES = ("/dev/serial/by-id/usb-Teensyduino*", "/dev/cu.usbmodem*", "/dev/ttyACM*")    # of a Teensy
VIRTUAL = "/tmp/trike_board"
OTHER = ("This board was flashed from another version of the repository, so nothing will arm. "
         "Build and flash it again.")
ALIVE = 0.5     # s from one sign of life to the next. A silent computer loses the board's permit: `silence` in LINK.md
DEAF = 2.0      # s without a word from the board, after which no answer will come
DARK = 10.0     # V on the bus: less than that means "off"
WHY = {
    "STOP_REQUEST": "Somebody pressed a stop button, or a wire of the stop circuit is loose.",
    "HOST_TIMEOUT": "The program that moved the motors fell silent. Did it end, or was the computer too busy?",
    "DRIVE_LOST": "A motor does not answer. Look at its plug, its power and its CAN wires.",
    "DRIVES_LOST": "Several motors do not answer, or the only one that worked. Look at plugs, power and CAN wires.",
    "DRIVE_ERROR": "A motor reports an error. It may keep it until it has been without power.",
    "DRIVE_HOT": "A motor is too hot. Let it cool down.",
    "BUS_OVERVOLTAGE": "The bus voltage was too high. Is the supply set to 48 V, and does the brake clamp work?",
    "BUS_UNDERVOLTAGE": "The bus voltage was too low while a motor worked.",
    "POSITION_LIMIT": "A joint went past its limit.",
    "OVERSPEED": "A motor turned much too fast.",
    "BAD_COMMAND": "A program sent a number that is not allowed, or its first command was too far away or too strong.",
    "LOOP_LATE": "The board's program was late.",
    "WRONG_DRIVE": "A motor is not the model that belongs there, or two motors have the same CAN number.",
    "CAN_ERROR": "A CAN bus does not work. Look at its wires and its terminating resistors.",
    "CONTACTOR_OPEN": "The contactor opened while a motor worked.",
    "SENSOR_LOST": "A sensor fell silent. Or a motor does not tell its angle any more, or tells one that does not fit "
                   "its speed. In the first run of a motor that can mean that we read its speed in the wrong scale.",
    "INTERNAL": "The board's program found a mistake of its own. Please report it.",
    "CONTACTOR_STUCK": "There was still power when the contactor had to be open. It may be welded, or a wire leads "
                       "around it. Switch the 48 V supply off, and keep out until you know why.",
    "DRIVE_NOT_LIMP": "A motor did not confirm that it lets go. Do not use it before you know why.",
    "JOINT_BLOCKED": "A joint did not get where it should, although its motor pushed. Is a pin still in, is something "
                     "in the way, or does its zero belong to another motor?"}


class Computer:
    """One end of the link. A subclass knows the cable: write(), read() and now(). It says nothing by itself before the
    first send(): who never calls that only listens, and changes nothing."""

    def __init__(self) -> None:
        self.decoder = framing.Decoder()
        self.sequence = 0
        self.packets: list[framing.Packet] = []
        self.status: msg.Status | None = None
        self.clock = 0          # µs, the board's clock when it sent that
        self.stream = None      # gives the next Command, every 10 ms
        self.came = 0           # bytes, understood or not
        self._next = 0.0
        self._said: float | None = None     # when it said something for the last time
        self._heard = 0.0                   # and when the board did

    def write(self, data: bytes) -> None:
        raise NotImplementedError

    def read(self) -> bytes:
        """What has come. Waits for up to 2 ms if there is nothing. An OSError means that the board has gone."""
        raise NotImplementedError

    def now(self) -> float:
        """Seconds."""
        raise NotImplementedError

    def send(self, message) -> int:
        if self._said is None:
            self.write(b"\0")               # ends whatever another program may have begun
        self.sequence = (self.sequence + 1) & 0xFFFF
        self._said = self.now()
        self.write(framing.encode(message, self.sequence, int(self.now() * 1e6)))
        return self.sequence

    def sign_of_life(self) -> None:
        """Says something again if it has said nothing for a while. run() does that by itself."""
        if self._said is not None and self.now() - self._said >= ALIVE:
            self.send(msg.Hello())

    def run(self, seconds: float, until=lambda: False) -> bool:
        end = self.now() + seconds
        while self.now() < end:
            if self.stream and self.now() >= self._next:
                self._next = max(self._next + 0.01, self.now() - 0.01)
                self.send(self.stream())
            self.sign_of_life()
            data = self.read()
            self.came += len(data)
            for packet in self.decoder.feed(data):
                self._heard = self.now()
                self.packets.append(packet)
                if isinstance(packet.message, msg.Status):
                    self.status, self.clock = packet.message, packet.header.time_us
            if until():
                return True
        return False

    def all(self, kind) -> list:
        return [p.message for p in self.packets if isinstance(p.message, kind)]

    def hello(self) -> msg.Identity | None:
        """What comes before the answer may be left over from an earlier program: it is thrown away."""
        for _ in range(5):
            self.packets.clear()
            self.send(msg.Hello())
            if self.run(0.3, lambda: bool(self.all(msg.Identity))):
                return self.all(msg.Identity)[-1]
        return None

    def answer(self, message, seconds: float = 10.0) -> msg.Ack:
        """A board answers at once, but on a busy computer the virtual one may be slow."""
        sequence = self.send(message)
        self._heard = self.now()
        found: list[msg.Ack] = []

        def arrived() -> bool:
            found[:] = [a for a in self.all(msg.Ack) if a.sequence == sequence]
            return bool(found) or self.now() - self._heard > DEAF

        self.run(seconds, arrived)
        if not found:
            raise AssertionError(f"no answer to {type(message).__name__}")
        return found[0]

    def patiently(self, message, seconds: float = 0.5) -> msg.Ack:
        """The same, and it asks again while the board waits for a motor that has not confirmed yet that it let go."""
        end = self.now() + seconds
        while (ack := self.answer(message)).result == msg.Result.WRONG_STATE and self.now() < end:
            self.run(0.02)
        return ack


class SerialPort(Computer):
    """For itself alone. A second program would take half of the answers away, and both could move the motors."""

    def __init__(self, port: str | Path) -> None:
        import fcntl
        import termios
        import tty
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)     # as pyserial does with exclusive=True
            tty.setraw(self.fd)
        except (OSError, termios.error) as error:
            os.close(self.fd)
            raise error if isinstance(error, OSError) else OSError(errno.ENOTTY, "It is no serial port") from None
        super().__init__()

    def close(self) -> None:
        os.close(self.fd)

    def write(self, data: bytes) -> None:
        import select
        while data:
            select.select([], [self.fd], [], 1.0)
            data = data[os.write(self.fd, data):]

    def read(self) -> bytes:
        import select
        if not select.select([self.fd], [], [], 0.002)[0]:
            return b""
        try:
            data = os.read(self.fd, 65536)
        except BlockingIOError:         # the virtual board has just thrown away what nobody had read for 0.1 s
            return b""
        if not data:                    # it said that there was something: this is the end of the line
            raise OSError("the cable was pulled out")
        return data

    def now(self) -> float:
        return time.monotonic()


class WindowsPort(Computer):
    """The same with pyserial, for systems without /dev."""

    def __init__(self, port: str | Path) -> None:
        import serial
        self.port = serial.Serial(str(port), timeout=0.002, write_timeout=1.0)
        super().__init__()

    def close(self) -> None:
        self.port.close()

    def write(self, data: bytes) -> None:
        self.port.write(data)

    def read(self) -> bytes:
        return self.port.read(4096)

    def now(self) -> float:
        return time.monotonic()


def which(port: str | Path) -> str:
    """The first line of every tool. Who practices with the virtual board must see it when the real one answers."""
    virtual = os.path.realpath(port).startswith(("/dev/pts/", "/dev/ttys"))     # Linux, macOS: no real port
    return f"{'VIRTUAL board' if virtual else 'Teensy'} at {port}"


def boards() -> list[str]:
    if os.name == "nt":
        from serial.tools import list_ports
        return [p.device for p in list_ports.comports() if p.vid == 0x16C0]
    teensys = next((found for place in PLACES if (found := sorted(glob.glob(place)))), [])
    return teensys + [VIRTUAL] * os.path.exists(VIRTUAL)


def find_port() -> str:
    """The port of the only board. Without one, or with several, the program ends here."""
    found = boards()
    if not found:
        sys.exit("There is no board. Is the USB cable plugged in, and is it one that carries data? "
                 "See docs/guide/07-flash-the-teensy.md.")
    if len(found) > 1:
        sys.exit("There is more than one board. Start this again with the port of the one that you mean:\n"
                 + "\n".join(f"  {port}    {which(port)}" for port in found))
    return found[0]


def cannot_open(port: str | Path, error: OSError) -> str:
    text = error.strerror or str(error)
    if error.errno in (errno.EAGAIN, errno.EBUSY) or "PermissionError" in text:     # the last one is Windows
        text = "Another program uses it. End that one first"
    return f"{port} cannot be opened: {text}. See docs/guide/07-flash-the-teensy.md."


def number(value: float, unit: str, digits: int = 1) -> str:
    return "none" if math.isnan(value) else f"{round(value, digits) + 0.0:.{digits}f} {unit}"    # + 0.0: no "-0.0"


def name(kind, value: int) -> str:
    """A board from another version may know more than we do."""
    return next((member.name for member in kind if member == value), str(value))


def drives(s: msg.Status) -> str:
    """Which drives answer. The board asks for those of the profile that a program has chosen."""
    if s.profile == 0:
        return "not asked, because no profile is chosen"
    there, silent = [], []
    for (joint, node, _), slot in zip(dict(msg.PROFILES.values()).get(s.profile, []), s.slots):
        (there if msg.SlotFlag.ONLINE in msg.SlotFlag(slot.flags) else silent).append(f"{node} {joint}")
    return (", ".join(there) or "none") + (f". No answer: {', '.join(silent)}" if silent else "")


def names(kind, bits: int) -> str:
    return ", ".join(member.name for member in kind if bits & member)


def complaints(who: msg.Identity, s: msg.Status) -> list[str]:
    said = [f"{fault.name}: {WHY.get(fault.name, '')}" for fault in msg.Fault if s.faults & fault]
    if who.reset_cause in (msg.ResetCause.WATCHDOG, msg.ResetCause.CRASH):
        said.append("The board's program had stopped, and has started again by itself. That should never happen: "
                    "please report it with everything that this program shows.")
    if msg.State(s.state) == msg.State.FAULT:
        said.append("The board gives no permit until a program clears that. Then somebody has to press START.")
    inputs = msg.Input(s.inputs)
    alone = msg.Input.CONTACTOR_CLOSED in inputs and msg.Input.CONTACTOR_PERMITTED not in inputs
    if alone and s.bus_voltage > DARK:
        said.append("THE CONTACTOR IS CLOSED ALTHOUGH THE BOARD GIVES NO PERMIT, AND THERE IS POWER BEHIND IT. Switch "
                    "the 48 V supply off, and keep out until you know why.")
    elif alone:
        said.append("The board cannot see that the contactor is open. Is the 24 V supply on? Go by the voltmeter.")
    return said


def report(board: Computer) -> int:
    who = board.hello()
    if who is None:
        print("No answer. Perhaps this is another device. If it is the Teensy, it has no program yet, or its program "
              "stands still: see docs/guide/07-flash-the-teensy.md.")
        return 1
    same = who.config_hash == msg.CONFIG_HASH
    print(f"Board            {'VIRTUAL board' if who.virtual_board else 'Teensy'}, firmware {who.firmware.decode()}")
    print(f"Configuration    0x{who.config_hash:08X}, {'the same as here' if same else 'NOT the same as here'}")
    board.packets.clear()
    board.run(1.0)
    seen = [p for p in board.packets if isinstance(p.message, msg.Status)]
    if len(seen) < 2:
        print("\nIts messages cannot be read here. " + (OTHER if not same else "Flash it again."))
        return 1
    # By the board's own clock: this computer may be busy
    cycles = seen[-1].message.loop_count - seen[0].message.loop_count
    took = (seen[-1].header.time_us - seen[0].header.time_us) % (1 << 32)
    rate = 1e6 * cycles / max(took, 1)
    steady = abs(rate - msg.LOOP_HZ) < 0.01 * msg.LOOP_HZ
    longest = max(p.message.loop_late_us + p.message.loop_time_us for p in seen)
    s = seen[-1].message
    inputs = msg.Input(s.inputs)
    print(f"Running for      {who.uptime_ms / 1000:.0f} s, started by {name(msg.ResetCause, who.reset_cause)}")
    print(f"Control cycles   {rate:.0f} per second{'' if steady else f', it should be {msg.LOOP_HZ}'}, "
          f"the longest took {longest} us")
    print(f"State            {name(msg.State, s.state)}{', because of ' * bool(s.faults)}{names(msg.Fault, s.faults)}")
    print(f"Warnings         {names(msg.Warning, s.warnings) or 'none'}")
    print(f"Stop requested   {'yes' if msg.Input.STOP_REQUESTED in inputs else 'no'}")
    print(f"Contactor        {'closed' if msg.Input.CONTACTOR_CLOSED in inputs else 'open'}, "
          f"permit {'yes' if msg.Input.CONTACTOR_PERMITTED in inputs else 'no'}")
    print(f"Bus voltage      {number(s.bus_voltage, 'V')}")
    print(f"Bus current      {number(s.bus_current, 'A')}")
    cell = next((v for p in reversed(seen) for v in p.message.load_cell if not math.isnan(v)), math.nan)
    print(f"Load cell        {number(cell, 'mV/V', 3)}")
    print(f"Thermistors      {', '.join(number(t, 'C') for t in s.case_temperature)}")
    print(f"Drives           {drives(s)}")
    wrong = complaints(who, s) + [OTHER] * (not same)
    if wrong:
        print("", *wrong, sep="\n")
    if s.state != msg.State.FAULT:          # no profile, no permit. In FAULT there is none, and the reason may stay
        with contextlib.suppress(AssertionError):
            board.patiently(msg.SelectProfile(config_hash=who.config_hash))
    return 0 if steady and not wrong else 1


def main() -> int:
    if len(sys.argv) > 2 or sys.argv[1:] and sys.argv[1].startswith("-"):
        print(__doc__)
        return 2
    port = sys.argv[1] if len(sys.argv) == 2 else find_port()
    try:
        board = (WindowsPort if os.name == "nt" else SerialPort)(port)
    except OSError as error:
        print(cannot_open(port, error))
        return 1
    print(f"Port             {which(port)}")
    try:
        return report(board)
    except OSError:
        print("The board has gone away in the middle of an answer. Plug the USB cable in again and ask once more.")
        return 1
    finally:
        board.close()


if __name__ == "__main__":
    sys.exit(main())
