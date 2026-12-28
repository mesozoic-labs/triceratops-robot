# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Packets to and from the head, and a small client. Python alone is enough for a simulated head over TCP. A real head
needs the package `pyserial` too.

    with Head.open() as head:                 # the only head on this computer. Or "COM5", "/dev/trike-neck",
        head.wake()                           # "tcp://localhost:7060"
        head.move({"neck_yaw": 20}, gaze=(10, 0))
        print(head.status.position[:])
"""

from __future__ import annotations

import ctypes
import errno
import os
import socket
import time
import zlib
from collections import deque
from typing import Callable, Iterable, NamedTuple

from . import messages as msg

MAX_PACKET = 2048
USB_NAME, USB_NUMBERS = "Triceratops head", (0x2E8A, 0x0009)  # the numbers are those of every program for this chip


class HeadError(Exception):
    """The head cannot be reached, or it said no."""


class Packet(NamedTuple):
    header: msg.Header
    message: ctypes.Structure


def cobs_encode(data: bytes) -> bytes:
    out, run = bytearray(), bytearray()
    for byte in data:
        if byte:
            run.append(byte)
        if not byte or len(run) == 254:
            out.append(len(run) + 1)
            out += run
            run.clear()
    out.append(len(run) + 1)
    return bytes(out + run)


def cobs_decode(data: bytes) -> bytes:
    out, at = bytearray(), 0
    while at < len(data):
        code = data[at]
        end = at + code
        if code == 0 or end > len(data):
            raise ValueError("broken packet")
        out += data[at + 1:end]
        at = end
        if code != 0xFF and at < len(data):
            out.append(0)
    return bytes(out)


def encode(message: ctypes.Structure, sequence: int = 0, time_us: int = 0) -> bytes:
    header = msg.Header(type=msg.TYPE_OF[type(message)], version=msg.VERSION, sequence=sequence & 0xFFFF,
                        time_us=time_us & 0xFFFFFFFF)
    body = bytes(header) + bytes(message)
    return cobs_encode(body + zlib.crc32(body).to_bytes(4, "little")) + b"\0"


class PacketReader:
    """Feed it whatever the port delivers. It gives back the packets that are whole and correct."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.dropped = 0

    def feed(self, data: bytes) -> list[Packet]:
        self._buffer += data
        *parts, rest = self._buffer.split(b"\0")
        self._buffer = bytearray(rest if len(rest) <= MAX_PACKET else b"")
        packets = [self._parse(bytes(part)) for part in parts if part]
        self.dropped += packets.count(None) + (len(rest) > MAX_PACKET)
        return [packet for packet in packets if packet]

    @staticmethod
    def _parse(part: bytes) -> Packet | None:
        try:
            raw = cobs_decode(part)
        except ValueError:
            return None
        body, crc = raw[:-msg.CRC_SIZE], raw[-msg.CRC_SIZE:]
        if len(body) < msg.HEADER_SIZE or zlib.crc32(body) != int.from_bytes(crc, "little"):
            return None
        header = msg.Header.from_buffer_copy(body)
        kind = msg.MESSAGES.get(header.type)
        payload = body[msg.HEADER_SIZE:]
        if header.version != msg.VERSION or kind is None or len(payload) != ctypes.sizeof(kind):
            return None
        return Packet(header, kind.from_buffer_copy(payload))


class _Tcp:
    def __init__(self, address: str) -> None:
        host, _, port = address.removeprefix("tcp://").rpartition(":")
        try:
            self._socket = socket.create_connection((host or "localhost", int(port)), timeout=5)
        except OSError as error:
            raise HeadError(f"No simulated head at {address}: {error}") from error
        self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def read(self, seconds: float) -> bytes:
        self._socket.settimeout(max(seconds, 0.0001))
        try:
            data = self._socket.recv(4096)
        except (TimeoutError, BlockingIOError):
            return b""
        except OSError as error:
            raise HeadError(f"The head is gone: {error}") from error
        if not data:
            raise HeadError("The simulated head has ended the connection")
        return data

    def write(self, data: bytes) -> None:
        try:
            self._socket.sendall(data)
        except OSError as error:
            raise HeadError(f"The head is gone: {error}") from error

    def close(self) -> None:
        self._socket.close()


class _Serial:
    def __init__(self, name: str) -> None:
        serial = _pyserial()
        try:
            # A second program would take half of the answers. Windows never lets one in, others have to be asked
            self._port = serial.Serial(name, 115200, timeout=0, write_timeout=1, exclusive=True)
        except (OSError, ValueError) as error:
            taken = getattr(error, "errno", None) in (errno.EAGAIN, errno.EBUSY)
            if taken or (os.name == "nt" and "PermissionError(13" in str(error)):
                raise HeadError(f"Another program has {name} open. Close that one first") from error
            raise HeadError(f"Cannot open {name}: {error}") from error

    def read(self, seconds: float) -> bytes:
        try:
            self._port.timeout = seconds
            return self._port.read(max(1, self._port.in_waiting))
        except OSError as error:
            raise HeadError(f"The head is gone, is its cable in? {error}") from error

    def write(self, data: bytes) -> None:
        try:
            self._port.write(data)
        except OSError as error:
            raise HeadError(f"The head is gone, is its cable in? {error}") from error

    def close(self) -> None:
        self._port.close()


def _pyserial():
    try:
        import serial
        import serial.tools.list_ports  # noqa: F401
    except ImportError as error:
        raise HeadError("The package pyserial is missing. On Ubuntu: sudo apt install python3-serial. For others see "
                        "\"Set up the computer\" in firmware/head/README.md") from error
    return serial


def find_ports() -> list[str]:
    """The serial ports with a head, by its USB name. Windows does not tell the name, there the USB numbers count."""
    ports = _pyserial().tools.list_ports.comports()
    named = [p.device for p in ports if USB_NAME.lower() in f"{p.product} {p.description}".lower()]
    return named or [p.device for p in ports if (p.vid, p.pid) == USB_NUMBERS]


class Head:
    """One head. Call `poll` often, it reads what has arrived: `status` is always the newest one."""

    def __init__(self, port, clock: Callable[[], float] = time.monotonic, where: str = "") -> None:
        self._port, self._clock, self.where = port, clock, where
        self._reader, self._sequence, self._token = PacketReader(), 0, 0
        self.time = 0.0  # seconds since the first packet, by the head's own clock
        self._time_us: int | None = None
        self.identity: msg.Identity | None = None
        self.status: msg.Status | None = None
        self.settings: msg.Settings | None = None
        self.servos: dict[int, msg.Servo] = {}
        self.events: deque[msg.EventNote] = deque(maxlen=200)
        self._acks: deque[msg.Ack] = deque(maxlen=20)

    @classmethod
    def open(cls, where: str | None = None, same_files: bool = True) -> Head:
        """The head at `where`, or the only one there is. Without same_files one with other firmware is fine, too."""
        if where is None:
            ports = find_ports()
            if len(ports) != 1:
                raise HeadError("No head found. Is its USB cable in?" if not ports else
                                f"More than one head: {', '.join(ports)}. Say which one")
            where = ports[0]
        head = cls(_Tcp(where) if where.startswith("tcp://") else _Serial(where), where=where)
        head.greet(same_files=same_files)
        return head

    def __enter__(self) -> Head:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def __str__(self) -> str:
        """With whom this program talks: a real head or a simulated one, and where."""
        build = self.identity.build.decode(errors="replace") if self.identity else ""
        which = "SIMULATED head" if build == "simulated" else "Head"
        name = f" {bytes(self.identity.serial).hex()}, firmware {build}" if self.identity and which == "Head" else ""
        return f"{which}{name} at {self.where}"

    def close(self) -> None:
        self._port.close()

    def greet(self, seconds: float = 2.0, same_files: bool = True) -> msg.Identity:
        """Says Hello and checks that firmware and program were made from the same files."""
        self._port.write(b"\0")  # ends whatever an earlier program has left behind
        self._until(lambda: self.identity, seconds, again=lambda: self.send(msg.Hello(config=msg.FINGERPRINT)))
        if self.identity is None:
            raise HeadError(f"No head answers at {self.where}")
        if same_files and self.identity.config != msg.FINGERPRINT:
            raise HeadError(f"Head and program do not belong together (fingerprint {self.identity.config:08X}, here "
                            f"{msg.FINGERPRINT:08X}). Load the firmware file that came with this program")
        return self.identity

    def send(self, message: ctypes.Structure) -> None:
        self._sequence += 1
        self._port.write(encode(message, self._sequence, int(self._clock() * 1e6)))

    def poll(self, seconds: float = 0.0) -> list[ctypes.Structure]:
        """Everything that arrives within `seconds`, or at once if something is there."""
        packets = self._reader.feed(self._port.read(seconds))
        for packet in packets:
            passed = (packet.header.time_us - (self._time_us or packet.header.time_us)) & 0xFFFFFFFF
            self.time += passed / 1e6 if passed < 60e6 else 0.0  # its clock starts anew with its controller
            self._time_us = packet.header.time_us
        arrived = [packet.message for packet in packets]
        for message in arrived:
            if isinstance(message, msg.Status):
                self.status = message
            elif isinstance(message, msg.Identity):
                self.identity = message
            elif isinstance(message, msg.Settings):
                self.settings = message
            elif isinstance(message, msg.Servo):
                self.servos[message.joint] = message
            elif isinstance(message, msg.EventNote):
                self.events.append(message)
            elif isinstance(message, msg.Ack):
                self._acks.append(message)
        return arrived

    def request(self, action: msg.Action, argument: int = 0, seconds: float = 1.0) -> msg.Ack:
        """Asks for something and waits for the answer. A refusal comes back as HeadError."""
        end = self.time + seconds
        while True:
            self._token += 1
            self.send(msg.Request(action=action, argument=argument, token=self._token))
            ack = self._until(lambda: next((a for a in self._acks if a.token == self._token), None), seconds)
            if ack is None:
                raise HeadError(f"No answer to {msg.Action(action).name}")
            if ack.result != msg.Result.NOT_READY or ack.detail or self.time > end:
                break
            self._until(lambda: None, 0.05)  # right after LIMP the servos still lose their power
        if ack.result != msg.Result.OK:
            raise HeadError(f"{msg.Action(action).name}: {msg.Result(ack.result).name}{_reasons(ack)}")
        return ack

    def wake(self, seconds: float = 90.0) -> None:
        """Wakes the head and comes back when it follows this program. Otherwise HeadError says why it does not."""
        end, heard, old = self.time + seconds, self._clock(), self.status
        while True:
            if self.poll(0.02):
                heard = self._clock()
            if self.time > end or self._clock() > heard + 5.0:
                raise HeadError("The head did not wake in time" if self.time > end else "The head has fallen silent")
            if self.status is old:  # that may be from before the last request
                continue
            state = self.status.state
            if state == msg.State.FOLLOWING:
                return
            if state == msg.State.FAULT:
                raise HeadError(f"The head has stopped because of {self.faults()}. Its eyes say it, too")
            if state not in (msg.State.CHECKING, msg.State.WAKING):
                self.request(msg.Action.WAKE)
                old = self.status
            self.move({})

    def faults(self) -> str:
        """What is wrong, in the words of the description, and at which joint."""
        names = ", ".join(f.name for f in msg.Fault if self.status and self.status.faults & f)
        joint = self.status.fault_joint if names else len(msg.JOINTS)
        return (names or "none") + (f" ({msg.JOINTS[joint].name})" if joint < len(msg.JOINTS) else "")

    def move(self, joints: dict[str, float], gaze: tuple[float, float] | None = None, pupil: float = 0.5,
             flags: msg.MoveFlag = msg.MoveFlag.BLINK | msg.MoveFlag.BREATHE | msg.MoveFlag.LIGHTS) -> None:
        """Where the head shall be now. Joints that are not named stay. Without `gaze` the eyes look by themselves."""
        message = msg.Move(pupil=pupil, flags=int(flags | (msg.MoveFlag.GAZE if gaze is None else 0)))
        for name, angle in joints.items():
            index = msg.JOINT_INDEX[name]
            message.joints |= 1 << index
            message.position[index] = angle
        message.gaze_side, message.gaze_up = gaze or (0.0, 0.0)
        self.send(message)

    def lights(self, colors: Iterable[tuple[int, int, int]]) -> None:
        values = [channel for color in colors for channel in color]
        if len(values) != 3 * msg.LIGHTS:
            raise ValueError(f"{msg.LIGHTS} colors are needed")
        self.send(msg.Lights(rgb=(ctypes.c_uint8 * len(values))(*values)))

    def mood(self, mood: msg.Mood, strength: float = 1.0, hold: float = 0.0) -> None:
        """strength: 0 none, 1 full. hold: after so many seconds it goes back to CALM. 0: it stays."""
        if not (0.0 <= strength <= 1.0 and 0.0 <= hold < float("inf")):
            raise ValueError("strength goes from 0 to 1, and hold is a time in seconds")
        self.send(msg.SetMood(mood=mood, strength=strength, hold=hold))

    def _until(self, ready: Callable, seconds: float, again: Callable | None = None):
        """Waits so long by the head's clock: a busy computer lets both sides wait. By ours if nothing arrives."""
        end, heard, repeat = self.time + seconds, self._clock(), 0.0
        give_up = heard + 20 * seconds
        while not (result := ready()) and self.time < end and self._clock() < min(heard + seconds, give_up):
            if again and self._clock() >= repeat:
                again()
                repeat = self._clock() + 0.3
            if self.poll(0.02):
                heard = self._clock()
        self.poll(0.0)  # what came while this program was not allowed to run
        return result or ready()


def _reasons(ack: msg.Ack) -> str:
    if ack.result == msg.Result.PRESS_START:
        return ". Look at the head, press STOP, turn it until it jumps out, then press START"
    if ack.result == msg.Result.NO_POWER:
        return ". The servos have no power: STOP is pressed, or nobody has pressed START"
    if ack.result == msg.Result.NOT_READY and ack.detail:
        return " because of " + ", ".join(f.name for f in msg.Fault if ack.detail & f)
    return ""
