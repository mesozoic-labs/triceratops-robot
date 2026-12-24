#!/usr/bin/env python3
"""How long did the motor go on pushing when PLEM could no longer stop it? Works it out from a recording.

    python3 last_push.py recording/

record_stop.py makes the recording. It has the four tables of delay.py, and steps.csv has three rows: from when the load
cell shows its zero, when the motor began to push, and when it happened.
"""

from __future__ import annotations

import statistics
import sys
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path

from delay import GAP, BoardClock, Recording, mean

LIMIT = 120         # ms until the force has to be gone: 100 for the watchdog, 20 for drive and arm. See stops.md
PATIENCE = 1000     # ms until record_stop.py lets PLEM go on, or opens the contactor. Then it was not the drive's doing


@dataclass
class LastPush:
    """In ms after it happened. None means never."""

    half: float | None          # half of the force is gone
    gone: float | None          # only 10 % are left
    missing: float              # so long before that no sample came. Half a ms is normal
    back: float | None          # the force is there again
    watched: float
    clock_error: float

    def in_words(self) -> str:
        if self.gone is None:
            return f"THE FORCE WAS STILL THERE AFTER {PATIENCE / 1000:.0f} s. The drive does not stop by itself."
        return (f"Half of the force was gone after {self.half:.1f} ms, and nearly all after {self.gone:.1f} ms. "
                f"The clocks agree within {self.clock_error:.2f} ms.\n"
                + (f"No sample came for {self.missing:.0f} ms before that. So it may have ended sooner.\n"
                   if self.missing > GAP / 1e6 else "")
                + (f"It did not come back within {self.watched / 1000:.0f} s." if self.back is None else
                   f"IT CAME BACK after {self.back:.0f} ms."))

    def good(self) -> bool:
        return self.gone is not None and self.gone <= LIMIT and self.back is None

    def verdict(self) -> str:
        if self.good():
            return "This is within our limit."
        if self.back is None and self.missing > GAP / 1e6 and self.gone - self.missing <= LIMIT:
            return "Too many samples are missing to judge this. Do it again."
        return "STOP THE TRIAL HERE and read stops.md: this must not happen."


def last_push(recording: Recording) -> LastPush:
    clock, samples = BoardClock(list(recording.clock)), list(recording.cell)        # copies: they may still grow
    times, cell = [clock(us) for us, _ in samples], [value for _, value in samples]
    (zero, *_), (push, *_), (event, *_) = recording.steps
    rest = [value for at, value in zip(times, cell) if zero <= at < push]
    none, full = mean(times, cell, zero, push), mean(times, cell, event - 300e6, event)
    if len(rest) < 100 or full is None or abs(full - none) <= 10 * statistics.pstdev(rest):
        raise ValueError("The load cell does not see the torque. Is the output locked on the lever arm?")
    # 1 is the force before it happened. The middle one of three neighbors, so that a single wrong sample does not count
    force = [(statistics.median(cell[max(0, i - 1):i + 2]) - none) / (full - none) for i in range(len(times))]

    def left(share: float) -> int | None:
        """The first sample with no more than this share. If samples are missing, the time is too long, never short."""
        return next((i for i in range(bisect_left(times, event), len(times))
                     if force[i] <= share and times[i] - event <= 0.9e6 * PATIENCE), None)

    half, gone = (None if i is None else (times[i] - event) / 1e6 for i in (left(0.5), left(0.1)))
    missing = 0.0 if gone is None else (times[left(0.1)] - times[left(0.1) - 1]) / 1e6
    back = None
    if gone is not None:
        # Means of 50 ms, so that a swinging arm or a knock at the table does not count.
        at = event + (gone + 50) * 1e6
        while back is None and at + 50e6 < times[-1]:
            back = (at - event) / 1e6 if (mean(times, force, at, at + 50e6) or 0) > 0.3 else None
            at += 50e6
    return LastPush(half, gone, missing, back, (times[-1] - event) / 1e6, clock.error_at(samples[-1][0]) / 1e6)


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    result = last_push(Recording.read(Path(sys.argv[1])))
    print(result.in_words(), result.verdict(), sep="\n")
