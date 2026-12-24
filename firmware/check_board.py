#!/usr/bin/env python3
"""Asks a board who it is and what it sees. It only asks: nothing moves.

    python3 firmware/check_board.py                      the first Teensy it finds, or the virtual board
    python3 firmware/check_board.py /dev/ttyACM0         this port

Computer, below, is the smallest program that can talk to the board. The end-to-end tests use it too.
"""

from __future__ import annotations

import glob
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/trike_bench"))

from trike_bench import framing, link_messages as msg  # noqa: E402

PLACES = ("/dev/serial/by-id/usb-Teensyduino*", "/dev/cu.usbmodem*", "/dev/ttyACM*", "/tmp/trike_board")
OTHER = ("This board was flashed from another version of the repository, so nothing will arm. "
         "Build and flash it again.")
ALIVE = 0.5     # s from one sign of life to the next. A silent computer loses the board's permit: `silence` in LINK.md


class Computer:
    """One end of the link. A subclass knows the cable: write(), read() and now()."""

    def __init__(self) -> None:
        self.decoder = framing.Decoder()
        self.sequence = 0
        self.packets: list[framing.Packet] = []
        self.status: msg.Status | None = None
        self.stream = None      # gives the next Command, every 10 ms
        self._next = 0.0
        self._said = -math.inf  # when it said something for the last time
        self.write(b"\0")       # ends whatever another program may have begun

    def write(self, data: bytes) -> None:
        raise NotImplementedError

    def read(self) -> bytes:
        """What has come. Waits for up to 2 ms if there is nothing. An OSError means that the board has gone."""
        raise NotImplementedError

    def now(self) -> float:
        """Seconds."""
        raise NotImplementedError

    def send(self, message) -> int:
        self.sequence = (self.sequence + 1) & 0xFFFF
        self._said = self.now()
        self.write(framing.encode(message, self.sequence, int(self.now() * 1e6)))
        return self.sequence

    def sign_of_life(self) -> None:
        """Says something if it has said nothing for a while. run() does that by itself."""
        if self.now() - self._said >= ALIVE:
            self.send(msg.Hello())

    def run(self, seconds: float, until=lambda: False) -> bool:
        end = self.now() + seconds
        while self.now() < end:
            if self.stream and self.now() >= self._next:
                self._next = max(self._next + 0.01, self.now() - 0.01)
                self.send(self.stream())
            self.sign_of_life()
            for packet in self.decoder.feed(self.read()):
                self.packets.append(packet)
                if isinstance(packet.message, msg.Status):
                    self.status = packet.message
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

    def answer(self, message, seconds: float = 2.0) -> msg.Ack:
        sequence = self.send(message)
        found: list[msg.Ack] = []

        def arrived() -> bool:
            found[:] = [a for a in self.all(msg.Ack) if a.sequence == sequence]
            return bool(found)

        if not self.run(seconds, arrived):
            raise AssertionError(f"no answer to {type(message).__name__}")
        return found[0]


class SerialPort(Computer):
    def __init__(self, port: str | Path) -> None:
        import tty
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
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
        self.port = serial.Serial(str(port), timeout=0.002)
        super().__init__()

    def close(self) -> None:
        self.port.close()

    def write(self, data: bytes) -> None:
        self.port.write(data)

    def read(self) -> bytes:
        return self.port.read(4096)

    def now(self) -> float:
        return time.monotonic()


def find_port() -> str:
    if os.name == "nt":
        from serial.tools import list_ports
        return next((p.device for p in list_ports.comports() if p.vid == 0x16C0), "")
    return next((found for place in PLACES for found in sorted(glob.glob(place))), "")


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


def report(board: Computer) -> int:
    who = board.hello()
    if who is None:
        print("No answer. Either another program runs on this board, or it stands still: flash it again.")
        return 1
    same = who.config_hash == msg.CONFIG_HASH
    board.packets.clear()
    begun = board.now()
    board.run(1.0)
    seen = board.all(msg.Status)
    rate = len(seen) / (board.now() - begun)
    steady = abs(rate - msg.LOOP_HZ) < 0.1 * msg.LOOP_HZ
    busy = who.virtual_board and rate < msg.LOOP_HZ     # that is this computer's fault, not the board's
    pace = "" if steady else f", it should be {msg.LOOP_HZ}{': this computer is busy' if busy else ''}"
    print(f"Board            {'virtual board' if who.virtual_board else 'Teensy'}, firmware {who.firmware.decode()}")
    print(f"Configuration    0x{who.config_hash:08X}, {'the same as here' if same else 'NOT the same as here'}")
    if not seen:
        print("\nIts messages cannot be read here. " + (OTHER if not same else "Flash it again."))
        return 1
    s = seen[-1]
    inputs = msg.Input(s.inputs)
    print(f"Running for      {who.uptime_ms / 1000:.0f} s, started by {name(msg.ResetCause, who.reset_cause)}")
    print(f"Control cycles   {rate:.0f} per second{pace}, "
          f"the longest took {max(p.loop_time_us for p in seen)} us")
    print(f"State            {name(msg.State, s.state)}")
    print(f"Stop requested   {'yes' if msg.Input.STOP_REQUESTED in inputs else 'no'}")
    print(f"Contactor        {'closed' if msg.Input.CONTACTOR_CLOSED in inputs else 'open'}")
    print(f"Bus voltage      {number(s.bus_voltage, 'V')}")
    print(f"Bus current      {number(s.bus_current, 'A')}")
    cell = next((v for p in reversed(seen) for v in p.load_cell if not math.isnan(v)), math.nan)
    print(f"Load cell        {number(cell, 'mV/V', 3)}")
    print(f"Thermistors      {', '.join(number(t, 'C') for t in s.case_temperature)}")
    print(f"Drives           {drives(s)}")
    if not same:
        print("\n" + OTHER)
    return 0 if same and (steady or busy) else 1


def main() -> int:
    if len(sys.argv) > 2 or sys.argv[1:] and sys.argv[1].startswith("-"):
        print(__doc__)
        return 2
    port = sys.argv[1] if len(sys.argv) == 2 else find_port()
    if not port:
        print("There is no board. Is the USB cable plugged in, and is it one that carries data? "
              "See docs/guide/07-flash-the-teensy.md.")
        return 1
    try:
        board = (WindowsPort if os.name == "nt" else SerialPort)(port)
    except OSError as error:
        print(f"{port} cannot be opened: {error.strerror or error}. See chapter 07 of docs/guide.")
        return 1

    print(f"Port             {port}")
    try:
        return report(board)
    except OSError:
        print("The board has gone away in the middle of an answer. Plug the USB cable in again and ask once more.")
        return 1
    finally:
        board.close()


if __name__ == "__main__":
    sys.exit(main())
