#!/usr/bin/env python3
"""How long from a command to the torque? Works it out from a recording, for both paths with the same rules.

    python3 delay.py recording/

A recording is a folder with four tables. record_delay.py writes them while PLEM drives the motor. measure-delay.md
says which numbers go into them when the Teensy drives it over CAN.

    steps.csv    command_ns, from_nm, to_nm       when the program gave a new torque. The last one only marks the end
    frames.csv   sent_ns, sent_nm, reported_nm    each command on the cable, and the torque the drive last reported
    cell.csv     board_us, value                  each sample of the load cell, in the board's time
    clock.csv    asked_ns, board_us, answered_ns  "what time is it?", asked of the board again and again

All ..._ns are one clock: CLOCK_MONOTONIC of the computer that gives the command. board_us is the Teensy's micros().
It begins again at 0 every 71 minutes.
"""

from __future__ import annotations

import csv
import statistics
import sys
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path

DRIFT = 200e-6       # so far, at most, the two clocks run apart: 100 millionths for each crystal (assumed)
SETTLED = 0.05       # s after a command until the torque counts as steady. As long before it counts as "before"
GAP = 2e6            # ns between two samples of the load cell. They come every 0.5 ms, so then some are missing


class BoardClock:
    """Turns the board's time into the computer's.

    The board read its clock after the question left and before the answer came. So each exchange gives a lower and an
    upper bound for the difference between the clocks, and all of them together a narrow one."""

    def __init__(self, exchanges: list[tuple[int, int, int]]) -> None:
        if not exchanges:
            raise ValueError("The board never told its time.")
        self._first = exchanges[0][1]
        exchanges = sorted(exchanges, key=lambda e: self.board_ns(e[1]))
        self._when = [self.board_ns(board) for _, board, _ in exchanges]
        self._low = [asked - when for (asked, _, _), when in zip(exchanges, self._when)]
        self._high = [answered - when for (_, _, answered), when in zip(exchanges, self._when)]
        # What one exchange says also holds for the next and the one before, less what the clocks drift in between.
        for order in (range(1, len(exchanges)), range(len(exchanges) - 2, -1, -1)):
            for i in order:
                j = i - order.step
                drift = DRIFT * abs(self._when[i] - self._when[j])
                self._low[i] = max(self._low[i], self._low[j] - drift)
                self._high[i] = min(self._high[i], self._high[j] + drift)
        if any(low > high for low, high in zip(self._low, self._high)):
            raise ValueError("The two clocks contradict each other. One of the times in clock.csv is wrong.")

    def board_ns(self, board_us: int) -> int:
        """Undoes the jump to 0. Right for readings less than 35 minutes from the first exchange."""
        return ((board_us - self._first + (1 << 31)) % (1 << 32) - (1 << 31)) * 1000

    def error_at(self, board_us: int) -> float:
        return self._offset(self.board_ns(board_us))[1]

    def __call__(self, board_us: int) -> int:
        """The computer's time in ns."""
        at = self.board_ns(board_us)
        return at + round(self._offset(at)[0])

    def _offset(self, at: int) -> tuple[float, float]:
        i = bisect_left(self._when, at)
        near = [(k, DRIFT * abs(at - self._when[k])) for k in (i - 1, i) if 0 <= k < len(self._when)]
        low = max(self._low[k] - drift for k, drift in near)
        high = min(self._high[k] + drift for k, drift in near)
        return (low + high) / 2, (high - low) / 2


def crossing(times: list[int], values: list[float], level: float, rising: bool, start: int,
             gap: float = float("inf")) -> float | None:
    """When the values first pass the level after start. Between two samples a straight line is assumed. None if they
    never do, or if the two samples are further apart than gap: then nobody knows when."""
    for i in range(max(1, bisect_left(times, start)), len(times)):
        if (values[i] >= level) if rising else (values[i] <= level):
            if times[i] - times[i - 1] > gap:
                return None
            a, b = values[i - 1], values[i]
            share = min(1.0, max(0.0, (level - a) / (b - a))) if a != b else 1.0
            return times[i - 1] + share * (times[i] - times[i - 1])
    return None


def mean(times: list[int], values: list[float], begin: float, end: float) -> float | None:
    chosen = values[bisect_left(times, begin):bisect_left(times, end)]
    return statistics.fmean(chosen) if chosen else None


@dataclass
class Recording:
    steps: list[tuple[int, float, float]]
    frames: list[tuple[int, float, float]]
    cell: list[tuple[int, float]]
    clock: list[tuple[int, int, int]]

    TABLES = {"steps": ("command_ns", "from_nm", "to_nm"), "frames": ("sent_ns", "sent_nm", "reported_nm"),
              "cell": ("board_us", "value"), "clock": ("asked_ns", "board_us", "answered_ns")}

    def write(self, folder: Path) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        for name, head in self.TABLES.items():
            with (folder / f"{name}.csv").open("w", newline="", encoding="utf-8") as file:
                csv.writer(file).writerows([head, *getattr(self, name)])

    @classmethod
    def read(cls, folder: Path) -> Recording:
        tables = {}
        for name, head in cls.TABLES.items():
            with (folder / f"{name}.csv").open(newline="", encoding="utf-8") as file:
                rows = csv.DictReader(file)
                tables[name] = [tuple(int(row[c]) if c.endswith(("_ns", "_us")) else float(row[c]) for c in head)
                                for row in rows]
        return cls(**tables)


@dataclass
class Delay:
    """One step, in ms."""

    program_to_frame: float
    frame_to_report: float       # the drive's own torque, 50 % of the step
    frame_to_cell_10: float
    frame_to_cell_50: float
    program_to_cell_50: float
    clock_error: float


def delays(recording: Recording) -> tuple[list[Delay], int]:
    """The delay of every step, and how many steps could not be read."""
    clock = BoardClock(recording.clock)
    cell_times = [clock(us) for us, _ in recording.cell]
    cell = [value for _, value in recording.cell]
    sent_times = [ns for ns, _, _ in recording.frames]
    reported = [nm for _, _, nm in recording.frames]
    found, lost = [], 0
    for (command, before, after), (end, _, _) in zip(recording.steps, recording.steps[1:]):
        begin, settled = command - SETTLED * 1e9, command + SETTLED * 1e9
        first = next((ns for ns, nm, _ in recording.frames[bisect_left(sent_times, command):]
                      if ns < end and abs(nm - after) < abs(nm - before)), None)
        cell_low, cell_high = mean(cell_times, cell, begin, command), mean(cell_times, cell, settled, end)
        low, high = mean(sent_times, reported, begin, command), mean(sent_times, reported, settled, end)
        if first is None or None in (cell_low, cell_high, low, high) or cell_low == cell_high or low == high:
            lost += 1
            continue
        times = [crossing(cell_times, cell, cell_low + share * (cell_high - cell_low), cell_high > cell_low, command,
                          GAP) for share in (0.1, 0.5)]
        own = crossing(sent_times, reported, (low + high) / 2, high > low, command)
        if None in times or own is None or max(*times, own) > end:
            lost += 1
            continue
        error = clock.error_at(recording.cell[bisect_left(cell_times, times[1]) - 1][0])
        found.append(Delay(*(ns / 1e6 for ns in (first - command, own - first, times[0] - first, times[1] - first,
                                                times[1] - command, error))))
    return found, lost


ROWS = (
    ("program_to_frame", "program to cable", "PLEM: ROS 2 and a wait for the next cycle. CAN: USB and such a wait"),
    ("frame_to_report", "cable to the drive's own report, 50 %", "cable, drive, and the wait until it is read"),
    ("frame_to_cell_10", "cable to load cell, 10 %", "cable, and the drive until its torque begins"),
    ("frame_to_cell_50", "cable to load cell, 50 %", "cable, drive, lever arm, load cell"),
    ("program_to_cell_50", "program to load cell, 50 %", "everything: compare this one between the paths"),
)


def summary(found: list[Delay], lost: int) -> str:
    if len(found) < 2:
        return f"{len(found)} steps could be read, {lost} could not. Is the output locked? Does the load cell see it?"
    lines = [f"{len(found)} steps, {lost} could not be read. The clocks agree within "
             f"{max(d.clock_error for d in found):.2f} ms: no load cell row is better than that.", "",
             f"{'ms':40}{'middle':>8}{'5 %':>8}{'95 %':>8}{'longest':>9}   what is in it"]
    for name, label, inside in ROWS:
        values = sorted(getattr(d, name) for d in found)
        parts = statistics.quantiles(values, n=20, method="inclusive")
        numbers = f"{statistics.median(values):8.2f}{parts[0]:8.2f}{parts[-1]:8.2f}{values[-1]:9.2f}"
        lines.append(f"{label:40}{numbers}   {inside}")
    return "\n".join(lines)


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    print(summary(*delays(Recording.read(Path(sys.argv[1])))))
