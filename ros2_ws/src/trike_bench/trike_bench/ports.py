# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The cable to the board: a Teensy at a USB port, or the virtual board at its pseudo-terminal."""

from __future__ import annotations

import errno
import os
import time
from pathlib import Path

import serial
from serial.tools import list_ports

from .board import Trouble

TEENSY = 0x16C0                         # USB vendor number
VIRTUAL = Path("/tmp/trike_board")      # where firmware/start_virtual_board.sh opens its port


class Port:
    """What Board needs of a port. An OSError from any of these means that the board has gone."""

    def __init__(self, name: str) -> None:
        self.name = name
        # A second program would take half of the answers. Windows never lets one in, elsewhere one has to ask for that.
        alone = {} if os.name == "nt" else {"exclusive": True}
        self._line = serial.Serial(name, timeout=0.002, write_timeout=0.5, **alone)     # a dead board must not hang us

    def read(self) -> bytes:
        """What has come. Waits up to 2 ms if there is nothing."""
        return self._line.read(max(1, self._line.in_waiting))

    def write(self, data: bytes) -> None:
        self._line.write(data)

    def now(self) -> float:
        return time.monotonic()

    def wait(self, seconds: float) -> None:
        time.sleep(seconds)

    def close(self) -> None:
        self._line.close()


def boards() -> list[str]:
    """Every Teensy, and the virtual board if it runs."""
    found = sorted(p.device for p in list_ports.comports() if p.vid == TEENSY)
    return found + ([str(VIRTUAL)] if VIRTUAL.exists() else [])


def who(name: str) -> str:
    """For the first line of every tool: somebody who practices must see it when the real rig answers."""
    virtual = os.path.realpath(name).startswith(("/dev/pts/", "/dev/ttys"))     # Linux, macOS: not a real port
    return f"{'VIRTUAL board' if virtual else 'Teensy'} at {name}"


def open_port(name: str | None = None) -> Port:
    """This port, or the one where a board is. What is in the way is said in words that help."""
    if not name:
        found = boards()
        if not found:
            raise Trouble("There is no board. Is its USB cable in? If you know its name, add --port NAME.")
        if len(found) > 1:
            raise Trouble("There is more than one board. Say which one you mean, or end or unplug the other:\n"
                          + "\n".join(f"  --port {name}    {who(name)}" for name in found))
        name = found[0]
    try:
        return Port(name)
    except OSError as error:
        number = error.errno or 0
        if number in (errno.EAGAIN, errno.EBUSY):
            raise Trouble(f"Another program uses {name}. End that one first.") from None
        if number in (errno.EACCES, errno.EPERM) or isinstance(error.__context__, PermissionError):
            raise Trouble(f"This computer does not let you use {name}. Either another program has it, or the rule for "
                          "the board's port is missing: chapter 6 of docs/guide.") from None
        if number == errno.ENOENT:
            raise Trouble(f"There is no {name}. Is the board's USB cable in?") from None
        raise Trouble(f"{name} cannot be opened: {error}. See chapter 6 of docs/guide.") from None
