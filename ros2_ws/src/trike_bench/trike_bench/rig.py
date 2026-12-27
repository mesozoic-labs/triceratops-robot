"""What the tests on the motor rig have in common: how the rig stands, what its load cell says, a careful first push."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import link_messages as msg
from .board import Trouble
from .log import Run, cell_mean
from .robot import CONTROL, RIG
from .session import Session, speed, torque

SETUPS = {
    "free": "nothing sits on the face plate",
    "A": "the lever arm sits on the face plate and is tied to the front rail through the load cell",
    "B": "the disc sits on the face plate",
    "C": "the disc stands still, held by the load cell, and a spring presses it on the cork ring",
}
WHERE = "Another setup: docs/guide/04-build-the-rig.md shows how to change it. Power off first."
OTHER = "Another motor needs this first: python -m trike_bench setup-drive"


def begin(s: Session, *setups: str, first: bool = False) -> str:
    """Asks how the rig stands, then for power, and tells the board what is known about the motor. Returns the setup.
    first: this is the first run of a motor, on which everything else rests."""
    motor = s.book.in_words(s.serial or s.book.on_rig())
    if not first and "first_motion" not in s.book.drive(s.serial or s.book.on_rig()):
        raise Trouble(f"Nobody has seen yet whether {motor} lets go when it is told to. That comes before everything "
                      "else: python -m trike_bench first-motion")
    if len(setups) > 1:
        s.person.tell(f"Is another motor than {motor} on the rig? Then stop here with Ctrl-C. {OTHER}")
        setup = s.person.choose("How does the rig stand? "
                                + "; ".join(f"{name}: {SETUPS[name]}" for name in setups) + ".", list(setups))
    else:
        setup = setups[0]
        alone = ", and no other motor has a cable in it" if first else ""   # new motors all obey the same number
        if not s.person.yes(f"Is this so: {motor} is on the rig, and {SETUPS[setup]}{alone}?"):
            raise Trouble(f"This test needs it.\n{WHERE}\n{OTHER}")
    s.power([0])
    s.drive_on_rig()
    return setup


def own_angle(s: Session) -> float:
    """What the motor itself counts, in rad: without our direction and zero."""
    s.board.run(0.3)
    known = s.board.calibration(0)
    return known.direction * s.board.angle(0) + (known.drive_zero if known.flags & msg.SlotFlag.ZEROED else 0.0)


def unwind(s: Session, room: float = 1.0) -> None:
    """The motion mode knows only two turns to each side of the motor's own zero. After a long run a motor may count far
    away from it, and then the board silently works without that mode. So a free motor turns back first, slowly.
    room: rad that the test itself will turn it."""
    count = own_angle(s)
    if abs(count) < CONTROL["motion_mode_nominal"]["position_range"] - 1.0 - room:
        return
    target = s.board.angle(0) - s.board.calibration(0).direction * count
    s.person.tell(f"The motor has counted {count / math.tau:.0f} turns. It turns back first.")
    with s.armed():
        s.move(abs(count) / 1.5 + 5.0, lambda t: speed(max(-1.8, min(1.8, target - s.board.angle(0)))),
               until=lambda: abs(target - s.board.angle(0)) < 0.1)


def model(s: Session) -> str:
    return s.book.drive(s.serial)["model"]


@dataclass
class Cell:
    """The load cell of the rig. Turning anticlockwise, seen from the output side, the arm pulls at it: plus."""

    zero: float             # mV/V, with nothing on it
    newton: float           # N for each mV/V
    lever: float            # m
    weight: float           # N·m with which the arm itself presses down, which the motor has to carry
    calibrated: bool

    def torque(self, reading):
        """N·m that the motor makes, anticlockwise plus."""
        return (reading - self.zero) * self.newton * self.lever + self.weight

    def settings(self) -> dict:
        return {"cell_zero_mV_per_V": self.zero, "newton_per_mV_per_V": self.newton, "lever_m": self.lever,
                "arm_weight_torque_Nm": self.weight, "load_cell_calibrated": self.calibrated}


def load_cell(s: Session, lever: float, weight: float) -> Cell:
    """With its own calibration if there is one. Without it, with the figure of the data sheet."""
    known = s.book.content.get("load_cell")
    if not s.board.sees(msg.Input.LOADCELL_PRESENT):
        raise Trouble("The load cell does not answer. Check T57 to T62 in chapter 5 of docs/guide.")
    if known:
        return Cell(known["zero"], known["newton_per_mV_per_V"], lever, 0.0 if s.board.virtual else weight, True)
    if not s.board.virtual:
        s.person.tell("Nobody has calibrated the load cell yet (python -m trike_bench load-cell). The figure of its "
                      "data sheet is used, and its zero is not known.")
    sheet = RIG["load_cell"]
    return Cell(0.0, sheet["rated_load"] / sheet["rated_output_mv_per_v"], lever, 0.0 if s.board.virtual else weight,
                False)


def reading(s: Session, seconds: float) -> tuple[float, float]:
    """The load cell's mean over this time and its spread, in mV/V."""
    values: list[float] = []
    listen = lambda status, _: values.append(cell_mean(status))    # noqa: E731
    s.board.listeners.append(listen)
    try:
        s.board.run(seconds)
    finally:
        s.board.listeners.remove(listen)
    good = np.array([v for v in values if not math.isnan(v)])
    if len(good) < 10:
        raise Trouble("The load cell gives no numbers. Check its plug and its cable: on the rig T57 to T62 in chapter "
                      "5 of docs/guide, on the leg step 21 of chapter 12.")
    return float(good.mean()), float(good.std())


LOOSE = math.radians(2.0)       # a locked arm turns by a tenth of that at the highest torque


def push(s: Session, cell: Cell) -> None:
    """The first push against the arm, up and down. Is the arm tied, and does the load cell feel it?"""
    here, value, felt = s.board.angle(0), 2.5, []
    for way in (value, -value):
        if s.move(1.0, lambda t, way=way: torque(way * min(t / 0.6, 1.0)),
                  until=lambda: abs(s.board.angle(0) - here) > LOOSE):
            raise Trouble("The arm moves. It is not tied to the load cell, or a screw is loose. The test has stopped.")
        felt.append(cell.torque(reading(s, 0.3)[0]))
    s.move(0.3, lambda t: torque(0.0))
    span = abs(felt[0] - felt[1]) / 2.0
    s.mark("PUSH", f"{value:g} N·m up and down moves the load cell by {span:.3f} N·m")
    # Friction may swallow half of an X4's push, and all of an X6's.
    if span > 1.6 * value or (span < 0.2 and model(s) == "X4"):
        raise Trouble(f"The motor pushed with {value:g} N·m, and the load cell felt {span:.2f} N·m. Something else "
                      "holds the arm, or the load cell's wires or its calibration are wrong.")


def triangle(t: float, most: float, rate: float) -> float:
    """From 0 up to most, down to -most and back again, `rate` N·m every second."""
    return most * (1.0 - abs((t * rate / most + 1.0) % 4.0 - 2.0))


def rising(t, most: float, rate: float):
    """Is the triangle on its way up (+1) or down (-1)?"""
    return np.where((t * rate / most + 1.0) % 4.0 < 2.0, 1.0, -1.0)


def parts(run: Run, name: str) -> list[tuple[dict, dict]]:
    """The pieces of a run between the events `name` and `name_END`: ({setting: value}, {column: values})."""
    found = []
    ends = [t for t, _ in run.marks(name + "_END")]
    for begin_us, details in run.marks(name):
        end_us = next((t for t in ends if t > begin_us), None)
        if end_us is None:
            continue
        inside = (run["t_us"] >= begin_us) & (run["t_us"] <= end_us)
        settings = {}
        for word in details.split():
            key, _, value = word.partition("=")
            try:
                settings[key] = float(value)
            except ValueError:
                settings[key] = value
        found.append((settings, {k: v[inside] for k, v in run.samples.items()} | {"t": (run["t_us"][inside] - begin_us)
                                                                                  * 1e-6}))
    return found


def piece(s: Session, name: str, seconds: float, target, until=None, every: float = 0.01, **settings) -> bool:
    """Moves like Session.move, and marks the piece in the log, so that parts() finds it again."""
    s.mark(name, " ".join(f"{k}={v}" for k, v in settings.items()))
    try:
        return s.move(seconds, target, until, every)
    finally:
        s.mark(name + "_END")


def line(x: np.ndarray, y: np.ndarray, side: np.ndarray) -> dict:
    """y = slope x + offset + half side, least squares. `side` is +1 on the way up and -1 on the way down, so `half` is
    half of what friction holds back."""
    table = np.column_stack([x, np.ones_like(x), side])
    solution, *_ = np.linalg.lstsq(table, y, rcond=None)
    rest = y - table @ solution
    spread = float(rest.std())
    free = np.linalg.inv(table.T @ table)[0, 0]
    # Neighboring samples are not independent of each other. Count one in fifty: about ten a second.
    return {"slope": float(solution[0]), "offset": float(solution[1]), "half": float(solution[2]), "rest": spread,
            "slope_error": float(2.0 * spread * math.sqrt(free * 50.0))}
