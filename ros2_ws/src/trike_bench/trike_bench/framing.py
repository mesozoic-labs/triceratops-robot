"""Packets on the USB serial line: COBS( header | payload | crc32 ) 0x00. The same format as firmware/core/src/link.cpp."""

from __future__ import annotations

import ctypes
import zlib
from dataclasses import dataclass

from . import link_messages as msg

MAX_PACKET = 2048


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
            raise ValueError("broken COBS packet")
        out += data[at + 1:end]
        at = end
        if code != 0xFF and at < len(data):
            out.append(0)
    return bytes(out)


def encode(message: ctypes.Structure, sequence: int, time_us: int) -> bytes:
    header = msg.Header(type=msg.TYPE_OF[type(message)], version=msg.VERSION, sequence=sequence & 0xFFFF,
                        time_us=time_us & 0xFFFFFFFF)
    body = bytes(header) + bytes(message)
    return cobs_encode(body + zlib.crc32(body).to_bytes(4, "little")) + b"\0"


@dataclass
class Packet:
    header: msg.Header
    message: ctypes.Structure


class Decoder:
    """Feed it whatever the port delivers. It gives back the packets that are whole and correct."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.dropped = 0

    def feed(self, data: bytes) -> list[Packet]:
        self._buffer += data
        *parts, rest = self._buffer.split(b"\0")
        self._buffer = bytearray(rest)
        packets = []
        if len(self._buffer) > MAX_PACKET:          # no end in sight: noise, or a port at the wrong setting
            self._buffer.clear()
            self.dropped += 1
        for part in parts:
            packet = self._parse(bytes(part)) if part else None
            if packet:
                packets.append(packet)
            elif part:
                self.dropped += 1
        return packets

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
        return Packet(header, kind.from_buffer_copy(payload) if payload else kind())
