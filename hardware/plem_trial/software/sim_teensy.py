#!/usr/bin/env python3
"""A simulated Teensy of the motor rig, for trying record_delay.py without a rig.

    python3 sim_teensy.py $SIM_DIR        prints the name of its port and runs until Ctrl-C

It takes the torque from the simulated bus (simulated_bus.cpp), waits for it if PLEM does not run yet, and speaks the
link of firmware/LINK.md. START and OUTPUT are pressed as soon as it gives its permit. While there is a file
"red_button" in the folder, that is pressed too. Its clock starts anywhere, runs 80 millionths fast and jumps to 0 after
8 s, so that a mistake with the clocks shows.
"""

from __future__ import annotations

import math
import mmap
import os
import random
import struct
import sys
import time
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "ros2_ws/src/trike_bench"))
from trike_bench import framing, link_messages as msg  # noqa: E402

CURVE = struct.Struct("<Qqddd")     # struct Curve in simulated_bus.cpp
CYCLE = 0.002                       # s: the board answers and reports once per control cycle
SAMPLE_US = 505.9                   # the load cell's converter (firmware/teensy/load_cell.cpp)
FAST = 80e-6
PER_NM = 0.02                       # mV/V per N·m. Any number will do
NOISE = 0.0002                      # mV/V, 0.01 N·m


class SimTeensy:
    def __init__(self, folder: Path, drive: int = 0) -> None:
        self._folder, self._drive, self._curve, self._profile = folder, drive, None, 0
        self._start = time.monotonic_ns()
        self.port, other = os.openpty()
        tty.setraw(other)
        self.name = os.ttyname(other)
        os.set_blocking(self.port, False)
        self._decoder, self._sequence = framing.Decoder(), 0
        self._next_sample = self.elapsed_us()

    def elapsed_us(self) -> float:
        return (time.monotonic_ns() - self._start) / 1000 * (1 + FAST)

    def board_us(self, elapsed: float) -> int:
        return int(elapsed - 8e6) % (1 << 32)

    def torque(self, elapsed: float) -> float:
        if self._curve is None:
            path = self._folder / "torque"
            if not path.exists() or path.stat().st_size < (self._drive + 1) * CURVE.size:
                return 0.0
            with path.open("rb") as file:
                self._curve = mmap.mmap(file.fileno(), 0, prot=mmap.PROT_READ)
        when = self._start + elapsed / (1 + FAST) * 1000
        while True:
            writes, t0, before, after, rise = CURVE.unpack_from(self._curve, self._drive * CURVE.size)
            if writes % 2 == 0 and writes == CURVE.unpack_from(self._curve, self._drive * CURVE.size)[0]:
                break
        return before if when <= t0 or not rise else after + (before - after) * math.exp(-(when - t0) / 1e9 / rise)

    def send(self, message) -> None:
        self._sequence += 1
        try:
            os.write(self.port, framing.encode(message, self._sequence, self.board_us(self.elapsed_us())))
        except BlockingIOError:
            pass                    # nobody reads

    def cycle(self) -> None:
        try:
            received = self._decoder.feed(os.read(self.port, 4096))
        except OSError:             # nothing came, or nobody has the port open
            received = []
        for packet in received:
            if isinstance(packet.message, msg.Hello):
                self.send(msg.Identity(virtual_board=1, config_hash=msg.CONFIG_HASH))
            elif isinstance(packet.message, msg.SelectProfile):
                self._profile = packet.message.profile
                self.send(msg.Ack(sequence=packet.header.sequence, type=packet.header.type, result=msg.Result.OK))
        red_button = (self._folder / "red_button").exists()
        power = self._profile and not red_button
        status = msg.Status(load_cell_period_us=SAMPLE_US, profile=self._profile, bus_voltage=48.0 if power else 0.0,
                            state=msg.State.OFF if self._profile else msg.State.SETUP)
        status.inputs = (msg.Input.STOP_REQUESTED * red_button | msg.Input.CONTACTOR_PERMITTED * bool(self._profile)
                         | msg.Input.CONTACTOR_CLOSED * bool(power))
        status.case_temperature[:] = [25.0, 25.0, 25.0, math.nan]
        if self.elapsed_us() - self._next_sample > 20_000:      # a busy computer. A real converter does not wait either
            self._next_sample = self.elapsed_us()
        values = [math.nan] * 4
        for i in range(4):
            if self._next_sample > self.elapsed_us():
                break
            values[i] = PER_NM * self.torque(self._next_sample) + random.gauss(0, NOISE)
            status.load_cell_us = self.board_us(self._next_sample)
            self._next_sample += SAMPLE_US
        status.load_cell[:] = values
        self.send(status)

    def run(self) -> None:
        while True:
            self.cycle()
            behind = self.elapsed_us() - self._next_sample > 2 * SAMPLE_US
            time.sleep(0 if behind else CYCLE)


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3) or sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    board = SimTeensy(Path(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) == 3 else 0)
    print(board.name, flush=True)
    try:
        board.run()
    except KeyboardInterrupt:
        pass
