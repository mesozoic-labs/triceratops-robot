"""The motor rig's Teensy while PLEM moves the motor. It gives the permit for the 48 V, reads the load cell and tells
its time. It cannot command the motor, and nothing but this program looks at what it reports about heat.

Take the two CAN wires of the motor lead off first (713 and 714 of electrical/rig). The Teensy switches a drive that it
does not use off, again and again.
"""

from __future__ import annotations

import random
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from electrical.rig import watch  # noqa: E402
from electrical.rig.watch import Wrong, msg  # noqa: E402

HOT = 50.0          # °C on a housing. These tests hardly warm it, so more means that something is wrong
ASK = 0.02          # s, about, from one question for the board's time to the next
PATIENCE = 0.3      # s to wait for an answer, and then to let a late one pass


def trouble(status: msg.Status) -> str:
    """Why the motor has to stop, or nothing."""
    seen = watch.seen(status, 0.0)
    warmest = max((t for t in seen.warm if t == t), default=0.0)
    if not seen.permit:                     # first, because the board reports a stop as well then
        return f"the Teensy has taken its permit back: {seen.faults or seen.state}"
    if seen.stop:
        return "somebody pressed the red button"
    if not seen.closed:
        return "the contactor has opened"
    if seen.bus < watch.FULL[0]:            # a board that measures too little would miss too high a voltage as well
        return f"the Teensy measures only {seen.bus:.0f} V. Is OUTPUT on? If it is, a measuring wire is loose"
    if warmest > HOT:
        return f"a motor is {warmest:.0f} °C warm"
    return ""


class RigBoard(threading.Thread):
    def __init__(self, port: str) -> None:
        super().__init__(daemon=True)
        try:
            self._board = watch.Board(port)
        except OSError as error:
            raise Wrong(watch.cannot_open(port, error)) from None
        print(watch.which(port))
        self._board.begin()
        self._running = True
        self.problem = ""                               # if there is one, the motor has to stop
        self.cell: list[tuple[int, float]] = []         # board's µs, mV/V
        self.clock: list[tuple[int, int, int]] = []     # asked at ns, board's µs, answered at ns

    def power_on(self, seconds: float = 120) -> None:
        self._board.choose("bench")
        print("The Teensy gives its permit. OUTPUT of the 48 V supply off. Press START and let it go. Then switch OUTPUT "
              "on.")
        if not self._board.wait(seconds, lambda s: s.closed and s.bus > watch.FULL[0]):
            raise Wrong("There is no 48 V behind the contactor. python3 electrical/rig/watch.py test finds the reason.")
        self.start()

    def power_off(self) -> None:
        """Without the permit the contactor opens."""
        self._running = False
        if self.is_alive():
            self.join()
        for _ in range(3):
            try:
                self._board.choose("")
            except Wrong:       # it refuses after a fault, when the permit is gone already. Or its answer got lost
                pass
            self._board.heard = self._board.port.now()
            try:
                if self._board.wait(0.3, lambda s: not s.permit):
                    print("The Teensy has taken its permit back. Switch OUTPUT off.")
                    return
            except Wrong:       # its port is gone
                break
        print("The Teensy does not answer. PRESS THE RED BUTTON, then switch OUTPUT off.")

    def forget(self) -> None:
        self.cell.clear()
        self.clock.clear()

    def run(self) -> None:
        port, asked, next_time, heard = self._board.port, None, time.monotonic(), time.monotonic()
        try:
            while self._running:
                if asked is None and time.monotonic() >= next_time:
                    asked = time.monotonic_ns()
                    port.send(msg.Hello())
                received = port.read()
                arrived = time.monotonic_ns()
                heard = time.monotonic() if received else heard
                for packet in port.decoder.feed(received):
                    if isinstance(packet.message, msg.Identity) and asked:
                        self.clock.append((asked, packet.header.time_us, arrived))
                        asked = None
                        next_time = time.monotonic() + ASK * random.uniform(0.5, 1.5)   # meets every part of its cycle
                    elif isinstance(packet.message, msg.Status):
                        self._take(packet.message)
                if asked and arrived - asked > PATIENCE * 1e9:      # a busy computer loses some answers
                    asked, next_time = None, time.monotonic() + PATIENCE
                if time.monotonic() - heard > watch.SILENT:
                    raise OSError("it is silent")
        except OSError as error:
            self.problem = f"the Teensy is gone: {error}"

    def _take(self, status: msg.Status) -> None:
        values = [v for v in status.load_cell if v == v]    # the samples since the last message, oldest first, then NaN
        for back, value in zip(range(len(values) - 1, -1, -1), values):
            self.cell.append(((status.load_cell_us - round(back * status.load_cell_period_us)) % (1 << 32), value))
        self.problem = self.problem or trouble(status)
