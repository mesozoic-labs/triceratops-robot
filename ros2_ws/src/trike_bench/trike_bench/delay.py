"""delay: how long from a command to the torque? Setup A, steps of torque against the load cell.

The board's clock and the computer's are brought together without a wire: the program asks the board again and again
what time it is. Its answer was written after the question left and before the answer came. The recording holds four
tables more than other runs, in the format of hardware/plem_trial/software/measure-delay.md:

    steps.csv    command_ns, from_nm, to_nm       just before a new torque goes to the USB port. The last marks the end
    frames.csv   sent_ns, sent_nm, reported_nm    each command on the CAN cable, and the torque that the drive reports
    cell.csv     board_us, value                  each sample of the load cell, mV/V, in the board's time
    clock.csv    asked_ns, board_us, answered_ns  "what time is it?"

_ns is the computer's monotonic clock.
"""

from __future__ import annotations

import csv
import math
import random
from pathlib import Path

import numpy as np

from . import link_messages as msg
from . import rig
from .arm import arm, lever_options, motion
from .board import Trouble
from .log import Run
from .person import between
from .session import Session, limits, torque

TABLES = {"steps": ("command_ns", "from_nm", "to_nm"), "frames": ("sent_ns", "sent_nm", "reported_nm"),
          "cell": ("board_us", "value"), "clock": ("asked_ns", "board_us", "answered_ns")}
DRIFT = 600e-6          # so far, at most, the two clocks run apart: two crystals, and the network time, which may pull
                        # the computer's clock by 500 ppm
LIMIT_MS = 10.0         # from command to torque, for 99 of 100 steps (decision D9)
PERIOD = 0.3            # s from one step to the next
LOW = 2.0               # N·m from which a step starts, so that all play is closed


def options(parser) -> None:
    lever_options(parser)
    parser.add_argument("--low", type=between(0, 40), default=LOW, help="N·m before a step (2)")
    parser.add_argument("--high", type=between(1, 50), help="N·m after it. Without it 8 for an X4 and 14 for an X6")
    parser.add_argument("--steps", type=between(10, 2000, int), default=200, help="how many steps, up and down (200)")
    parser.add_argument("--by", choices=("motion", "torque"), default="motion", help="motion: in the drive's motion "
                        "mode, as the robot moves. torque: as a current")


class Tables:
    """Gathers the four tables while the motor steps."""

    def __init__(self, s: Session) -> None:
        self.board = s.board
        self.steps: list[tuple] = []
        self.clock: list[tuple] = []
        self.cell: list[tuple] = []
        self.sent: list[tuple] = []         # board µs, N·m, N·m
        self._asked = -1.0
        self._pause = 0.0
        s.board.listeners.append(self._status)
        s.board.answers.append(self._answer)

    def _status(self, status: msg.Status, _: int) -> None:
        slot = status.slots[0]
        self.sent.append((slot.sent_us, slot.target_torque, slot.torque))
        values = [v for v in status.load_cell if v == v]
        for back, value in enumerate(reversed(values)):
            self.cell.append((round(status.load_cell_us - back * status.load_cell_period_us) % (1 << 32), value))
        now = self.board.port.now()
        if self._asked < 0.0 and now >= self._pause:
            self._asked = self.board.port.now()
            self.board.send(msg.Hello())
        elif self._asked >= 0.0 and now - self._asked > 0.3:
            self._asked, self._pause = -1.0, now + 0.3      # lost. A late answer must not be taken for the next one

    def _answer(self, packet, came: float) -> None:
        if isinstance(packet.message, msg.Identity) and self._asked >= 0.0:
            self.clock.append((round(self._asked * 1e9), packet.header.time_us, round(came * 1e9)))
            self._asked, self._pause = -1.0, came + random.uniform(0.01, 0.03)

    def close(self) -> None:
        self.board.listeners.remove(self._status)
        self.board.answers.remove(self._answer)

    def write(self, folder: Path) -> None:
        def table(name: str, rows) -> None:
            with (folder / f"{name}.csv").open("w", newline="", encoding="utf-8") as file:
                csv.writer(file, lineterminator="\n").writerows([TABLES[name], *rows])

        table("steps", self.steps)
        table("clock", self.clock)
        clock = Clock(self.clock)
        table("cell", [(us, f"{value:.6f}") for us, value in sorted(set(self.cell), key=lambda c: clock.unwrap(c[0]))])
        frames, last = [], None
        for sent_us, asked, told in self.sent:
            if sent_us != last:
                frames.append((clock(sent_us), f"{asked:.5f}", f"{told:.5f}"))
                last = sent_us
        table("frames", frames)


class Clock:
    """The board's µs as the computer's ns. Each exchange bounds the difference from both sides. All of them together,
    with what two crystals may drift apart meanwhile, bound it closely."""

    def __init__(self, exchanges: list[tuple[int, int, int]]) -> None:
        if not exchanges:
            raise Trouble("The board never told its time.")
        self._first = int(exchanges[0][1])
        rows = sorted((self.unwrap(int(us)), int(asked), int(answered)) for asked, us, answered in exchanges)
        self.when = np.array([r[0] * 1000 for r in rows], dtype=np.int64)
        low = np.array([r[1] for r in rows], dtype=np.int64) - self.when
        high = np.array([r[2] for r in rows], dtype=np.int64) - self.when
        for order in (range(1, len(rows)), range(len(rows) - 2, -1, -1)):
            for i in order:
                j = i - order.step
                drift = int(DRIFT * abs(self.when[i] - self.when[j]))
                low[i], high[i] = max(low[i], low[j] - drift), min(high[i], high[j] + drift)
        if (low > high).any():
            raise Trouble("The clocks of the board and of the computer contradict each other. Take the test again. "
                          "The virtual board does this when the computer has too much else to do.")
        self.offset, self.error_ms = (low + high) // 2, float((high - low).max()) * 0.5e-6

    def unwrap(self, board_us: int) -> int:
        """The board's clock begins again at 0 every 71 minutes."""
        return (int(board_us) - self._first + (1 << 31)) % (1 << 32) - (1 << 31)

    def __call__(self, board_us: int) -> int:
        at = self.unwrap(board_us) * 1000
        return at + int(self.offset[min(int(np.searchsorted(self.when, at)), len(self.when) - 1)])


def measure(s: Session, o) -> None:
    rig.begin(s, "A")
    kind = rig.model(s)
    most, _ = limits(s.motor, s.full)
    jump = rig.RIG["most_jump"][kind]
    high = o.high or min(LOW + 0.75 * jump, most - 0.1)
    if high - o.low > jump or high > most or not 0.0 <= o.low < high:
        raise Trouble(f"A step may be {jump:g} N·m high at most and end at {most:g}: after a step the arm swings on by "
                      "nearly as much again.")
    mode = o.by if s.full else "torque"
    cell = arm(s, o.hole)
    s.person.confirm(f"The motor presses the arm up, {o.steps} times in turn with {o.low:g} and {high:g} N·m. It "
                     f"knocks. It takes {o.steps * PERIOD + 5:.0f} seconds.")
    log = s.record("A", **cell.settings(), low=o.low, high=high, steps=o.steps, by=mode)
    make = (lambda v: motion(extra=v)) if mode == "motion" else torque
    port = s.board.port
    with s.armed():
        rig.push(s, cell)
        s.move(0.5, lambda t: make(o.low * min(t / 0.3, 1.0)))
        tables = Tables(s)
        state = {"value": o.low, "next": port.now() + PERIOD, "left": o.steps}

        def step(t: float) -> msg.SlotCommand:
            if port.now() >= state["next"] and state["left"] >= 0:
                port.wait(random.uniform(0.0, 0.002))       # not always at the same moment of the board's cycle
                before = state["value"]
                state["value"] = high if before == o.low else o.low
                if state["left"] > 0:
                    tables.steps.append((round(port.now() * 1e9), f"{before:g}", f"{state['value']:g}"))
                else:
                    tables.steps.append((round(port.now() * 1e9), f"{before:g}", f"{before:g}"))
                    state["value"] = before
                state["left"] -= 1
                state["next"] = port.now() + PERIOD + random.uniform(0.0, 0.02)
                if mode == "motion":
                    # The board draws a straight line from one command to the next, as long as the time between them.
                    # Two commands a moment apart make a step of it.
                    command = s.board.hold()()
                    command.slots[0] = make(state["value"])
                    s.board.send(command)
            return make(state["value"])

        s.move((o.steps + 3) * (PERIOD + 0.03), step, until=lambda: state["left"] < 0,
               every=0.01 if mode == "motion" else 0.0)
        s.move(0.3, lambda t: make(o.low * (1.0 - min(t / 0.3, 1.0))))
        tables.close()
    tables.write(log.folder)


def load(folder: Path) -> dict[str, np.ndarray]:
    found = {}
    for name in TABLES:
        with (folder / f"{name}.csv").open(newline="", encoding="utf-8") as file:
            rows = list(csv.reader(file))[1:]
        whole = [c.endswith(("_ns", "_us")) for c in TABLES[name]]
        found[name] = [np.array([int(v) if w else float(v) for v in column]) for w, column in zip(whole, zip(*rows))]
    return found


def crossing(t: np.ndarray, y: np.ndarray, level: float) -> float:
    """When y first passes the level, between two samples on a straight line. NaN if never."""
    above = np.flatnonzero(y >= level)
    if len(above) == 0 or above[0] == 0:
        return math.nan
    i = above[0]
    return float(t[i - 1] + (level - y[i - 1]) / (y[i] - y[i - 1]) * (t[i] - t[i - 1]))


def shape(t: np.ndarray, begin: float, swing: float, fade: float, height: float = 1.0) -> np.ndarray:
    """What the load cell feels of a step at `begin`: the arm is a spring with some damping, and the rotor is on it."""
    t = np.maximum(t - begin, 0.0)
    return height * (1.0 - np.exp(-fade * t) * (np.cos(swing * t) - fade / swing * np.sin(swing * t)))


def fit(t: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, float]:
    """The numbers of `shape` that come closest, and how far off it is (rms). Levenberg and Marquardt's way.

    Only the first swing counts, up to its highest point. Until there friction always acts the same way. After it the
    arm may stick somewhere, and that is no spring any more.
    """
    top = int(np.argmax(np.where(t < 0.06, y, -np.inf)))
    use = (t > -0.005) & (t <= t[top])
    start = crossing(t, y, 0.1)
    swing = math.pi / max(float(t[top]) - start + 2e-3, 1e-3)
    t, y = t[use], y[use]
    size = np.array([1e-3, swing, swing, 1.0])              # of each number, so that all steps are about alike
    best = np.array([start - 0.4 / swing, swing, 0.05 * swing, 0.5 * y.max()])
    caution, rest = 1e-2, y - shape(t, *best)
    for _ in range(80):
        slopes = np.stack([(shape(t, *(best + size * 1e-4 * e)) - shape(t, *best)) / 1e-4 for e in np.eye(4)], axis=1)
        normal = slopes.T @ slopes
        step = np.linalg.solve(normal + caution * np.diag(np.diag(normal) + 1e-9), slopes.T @ rest)
        new = y - shape(t, *(best + size * step))
        better = new @ new < rest @ rest
        if better:
            best, rest = best + size * step, new
        caution = float(np.clip(caution * (0.3 if better else 4.0), 1e-9, 1e6))
    return best, float(np.sqrt(np.mean(rest ** 2)))


def analyze(run: Run) -> dict:
    data = load(run.folder)
    clock = Clock(list(zip(*data["clock"])))
    cell_ns = np.array([clock(us) for us in data["cell"][0]])
    value = data["cell"][1]
    sent, asked, _ = data["frames"]
    begin, before, after = data["steps"]
    usb, first10, total, shapes = [], [], [], []
    grid = np.arange(-0.02, 0.1, 0.00025)
    for i in range(len(begin) - 1):
        mine = (sent >= begin[i]) & (sent < begin[i + 1]) & (np.abs(asked - after[i]) < np.abs(asked - before[i]))
        if not mine.any():
            continue
        frame = sent[int(np.argmax(mine))]
        near = (cell_ns > begin[i] - 5e7) & (cell_ns < begin[i + 1])
        t, y = (cell_ns[near] - frame) * 1e-9, value[near]
        low, high = y[t < 0.0].mean(), y[t > 0.12].mean()
        if len(t) < 100 or np.diff(t).max() > 0.004 or abs(high - low) < 1e-3:
            continue
        y = (y - low) / (high - low)
        ten, half = crossing(t[t > 0], y[t > 0], 0.1), crossing(t[t > 0], y[t > 0], 0.5)
        if math.isnan(ten) or math.isnan(half):
            continue
        usb.append((frame - begin[i]) * 1e-6)
        first10.append(1e3 * ten)
        total.append(usb[-1] + 1e3 * ten)
        shapes.append(np.interp(grid, t, y))
    wanted = len(begin) - 1
    if len(usb) < 10:
        return {"good": False, "why": [f"only {len(usb)} of {wanted} steps could be read"], "steps": len(usb)}
    # The arm gives way like a spring. So the force comes later than the torque, and that is not the motor's fault.
    (_, swing, fade, height), off = fit(grid, np.mean(shapes, axis=0))
    fine = np.arange(-0.001, 0.05, 1e-5)
    arm_ms = 1e3 * crossing(fine, shape(fine, 0.0, swing, fade, height), 0.1)
    own = np.array(first10) - arm_ms

    def three(values) -> dict:
        return {"middle": float(np.median(values)), "p95": float(np.percentile(values, 95)),
                "p99": float(np.percentile(values, 99)), "longest": float(np.max(values))}

    whole = three(np.array(total) - arm_ms)
    why = [] if len(usb) >= 0.9 * wanted else [f"only {len(usb)} of {wanted} steps could be read"]
    if off > 0.05 or not 5.0 < swing / math.tau < 300.0:
        why.append("the arm does not swing like a spring. Is a bolt loose, or a rod end?")
    return {"good": not why, "why": why, "steps": len(usb), "by": run.about["settings"]["by"],
            "swing_Hz": swing / math.tau, "damping": fade / swing, "arm_ms": arm_ms,
            "clock_error_ms": clock.error_ms, "program_to_cable_ms": three(usb), "cable_to_torque_ms": three(own),
            "program_to_torque_ms": whole, "within_limit": whole["p99"] <= LIMIT_MS}


def say(r: dict) -> list[str]:
    if "swing_Hz" not in r:
        return ["No result."]

    def row(name: str, v: dict) -> str:
        return f"{name:28}{v['middle']:8.2f}{v['p95']:8.2f}{v['p99']:8.2f}{v['longest']:9.2f}"

    return [f"{r['steps']} steps. The arm swings with {r['swing_Hz']:.0f} Hz, which adds {r['arm_ms']:.2f} ms. That is "
            f"subtracted. The clocks are known to {r['clock_error_ms']:.2f} ms.",
            f"{'ms':28}{'middle':>8}{'95 %':>8}{'99 %':>8}{'longest':>9}",
            row("program to cable", r["program_to_cable_ms"]), row("cable to torque", r["cable_to_torque_ms"]),
            row("program to torque", r["program_to_torque_ms"]),
            f"The limit is {LIMIT_MS:g} ms for 99 of 100 steps (decision D9): "
            + ("met." if r["within_limit"] else "NOT MET."),
            "The recording is in the format of hardware/plem_trial/software: delay.py there reads this folder as well."]
