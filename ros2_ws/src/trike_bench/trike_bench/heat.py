# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What does a motor hold for good? The answer out of a run that ended before the motor stood still at its last degree.

`hold` on the motor rig and `warm` on the leg's stand both ask here. Two things make the simple way wrong. A plate of
aluminium needs hours until it gets no warmer at all, so whoever waits until the curve looks flat stops too early and
reads too much. And copper resists more when it is hot, by 0.39 % for each K, so twice the heat is not twice the torque
squared.

So the whole curve is used. With T the torque, the heat in the winding is  u = T² (1 + a (motor - 25)).  The motor
follows it slowly:  motor - slow(room) = S slow(u) + what is left from the beginning, which dies away.  `slow` is a lag
of one time constant, or of two, because arm and face plate get warm later than the drive's own plate. Nobody knows the
time constants beforehand. So all of them are tried, and each counts by how well it fits. What they do not agree about
is the error.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .board import Trouble
from .robot import DRIVES, RIG, TEMPERATURE

RISE = RIG["needed"]["motor_rise"]      # K above the room that the motor may get
COPPER = 0.00393        # 1/K, by which the winding's resistance grows, from 25 °C
MAGNETS = 0.0006        # 1/K, by which an ampere gives less torque when it gets warmer: 0 to twice that
AIR = 0.035             # Warmer plates give off more for each K: torque ~ rise ** (0.5 + 0 to twice that)
SENSOR = 1.0            # K, that the motor's sensor and the one for the room may differ by
SKIP = 5.0              # minutes until the winding itself has its distance from the case
STEP, STAY = 0.2, 0.35  # K, how well the moment is known at which the sensor counts one on, and what it says meanwhile
LAGS = np.geomspace(3.0, 240.0, 48)     # minutes
SECOND = ((0.0, 1.0, 1.0), (0.1, 2.5, 0.4), (0.2, 3.0, 0.3), (0.1, 5.0, 0.2))   # share, times slower, how likely
INSIDE = (0.45, 0.2)    # share of the rise between winding and case, and how far it may lie from that
QUICK = 1.0             # minutes that the winding needs to get away from its case
CLOSE = 0.012           # of the torque: with a smaller doubt about the end the run has lasted long enough
TARGET = TEMPERATURE["limit"] - 7.0     # °C, that a motor is kept at. The board stops it at the limit
AHEAD, RUNS = 0.3, 3.0  # minutes that the thermostat looks ahead, and K beyond the target that make it let go quickly
COLDER, WHILE = 5.0, 1.0    # K that a motor may seem colder than the metal around it, and for how many minutes
MOVES = 1.5             # K, by which a thermometer has to change to be called alive
FINGER, AHEAD_OF_ALL = 2.0, 1.0     # K that a thermistor gains between two fingers, and by which it leads all the others
RIG_ENDS = "XM and XD4 (step 13 of chapter 5 of docs/guide)"


@dataclass(frozen=True)
class ForGood:
    torque: float         # N·m, what the motor holds for good when it may get 71 K warmer than the room
    low: float            # ends of the error, about 95 of 100 cases lie between them
    high: float
    end_rise: float       # K, where the rise would have ended
    tau_minutes: float    # how slowly the last part of the rise went
    settled: bool         # False: the run says too little, `why` says why
    why: str


def find_by_finger(s, number: int, place: str, ends: str = RIG_ENDS) -> None:
    """All thermistors look alike. With two that had changed places `hold` was 12 to 19 % too good (simulated). So
    somebody holds the one at this place between two fingers: does this number get warm, and no other? It needs no 48 V,
    so it comes inside of hands(). place: where it sits. ends: where the leads of all of them end."""
    s.board.run(0.2)
    first = np.array(s.board.status.case_temperature, float)
    gains = lambda: np.nan_to_num(np.array(s.board.status.case_temperature, float) - first, nan=-99.0)   # noqa: E731

    def one_leads() -> bool:
        *_, second, best = sorted(gains())
        return best > FINGER and best - second > AHEAD_OF_ALL

    s.person.tell(f"Now take the end of thermistor {number}, {place}, between two dry fingers. Hold it until the "
                  "program says which one gets warm.")
    if not s.board.run(120.0, one_leads):
        raise Trouble(f"No thermistor got {FINGER:g} K warmer than before. Hold the very end of number {number}, where the "
                      "two wires meet. In a room above 30 °C fingers do not warm it enough: wait for a cooler hour.")
    warm = int(np.argmax(gains())) + 1
    if warm != number:
        raise Trouble(f"Number {warm} gets warm, and you hold number {number}, {place}. So their leads have changed places "
                      f"at {ends}. Put each one where it belongs, then start again.")
    s.person.tell(f"Right, number {number} gets warm. Let go of it.")


def rms(model: str, per_amp: float) -> float:
    """What turns the amperes that a motor tells into amperes rms. Some of these motors count peak amperes: then one makes
    only 0.71 times the torque that the maker promises for one ampere rms."""
    return math.sqrt(0.5) if per_amp < 0.84 * DRIVES[model]["torque_per_phase_arms"] else 1.0      # halfway between them


def burned(model: str, amps_rms, motor_C):
    """W that the windings of a motor turn into heat."""
    return 1.5 * DRIVES[model]["line_resistance"] * amps_rms ** 2 * (1.0 + COPPER * (motor_C - 25.0))


def cannot_be(watts: float, model: str, amps_rms: float, motor_C: float) -> str:
    """watts: what the supply gave, as somebody has read it. Returns why that cannot be right, or nothing. It finds a
    decimal point in the wrong place, not a slip in the last digit. Copper may resist less than the maker says."""
    copper = burned(model, amps_rms, motor_C)
    if 0.5 * copper < watts < 2.0 * copper + 15.0:
        return ""
    return f"The supply would have given {watts:.0f} W then, and the windings alone turned {copper:.0f} W into heat."


class Keeper:
    """Finds the torque with which a motor stays as warm as it is. It warms up with `first`. As soon as its own sensor
    counts beyond the target, the torque goes down, slowly, so that the sensor flickers between the target and one more.
    What the torque does then says much sooner where it ends than a temperature that creeps up for hours.

    A weak motor that is still warm from the last run gets warmer by 20 K in a minute. So the thermostat looks ahead, and
    lets go quickly while the motor is about to run far beyond the target. Without that, the board stopped 2 to 9 of 100
    good X6 at 85 °C (simulated)."""

    def __init__(self, first: float, target: float = TARGET) -> None:
        self.torque, self.target, self.reached = first, target, False      # N·m, °C
        self._most = self._share = first ** 2           # heat goes with the square of the torque
        self._seen: list[tuple[float, float]] = []      # (minute, °C), as far back as it looks ahead

    def __call__(self, minutes: float, motor_C: float) -> float:
        """The torque from now on. Call it every two seconds or so."""
        pause = minutes - self._seen[-1][0] if self._seen else 0.0
        self._seen = [x for x in self._seen if x[0] > minutes - AHEAD] + [(minutes, motor_C)]
        since, was = self._seen[0]
        beyond = motor_C - self.target + (AHEAD * (motor_C - was) / (minutes - since) if minutes > since else 0.0)
        self.reached |= motor_C > self.target or beyond > RUNS
        if self.reached:
            short = self.target + 0.5 - motor_C
            change = -0.3 * beyond if beyond > RUNS else min(max(0.12 * short, -0.6), 0.3)      # share of the heat, 1/min
            self._share = min(self._share * max(1.0 + change * pause, 0.5), self._most)
            now = self._share * (1.0 + 0.03 * min(max(short, -4.0), 4.0))
            self.torque = math.sqrt(min(max(now, 0.0), self._most))
        return self.torque


class Witness:
    """The board stops a motor that gets too hot, and `hold` keeps it at 78 °C. Both go by the motor's own thermometer.
    If that stands still, nothing stops a motor that burns. But a winding that makes heat is never colder than the metal
    around it, and on that metal sit thermistors of ours. where: what they sit on, one word for each."""

    def __init__(self, *where: str) -> None:
        self.where = where
        self._around = np.full(len(where), math.nan)        # °C, what they showed at first
        self._low = self._high = math.nan                   # °C, the motor's ends since then
        self._since: float | None = None

    def before(self, motor_C: float, *around_C: float) -> str:
        """The same question before anything moves: all of them have been equally cold."""
        hotter = np.array(around_C) > motor_C + COLDER
        return self._say(motor_C, around_C, hotter) if hotter.any() else ""

    def __call__(self, minutes: float, motor_C: float, *around_C: float) -> str:
        """Call it every two seconds or so while the motor presses. Returns what is wrong, or nothing."""
        around = np.array(around_C)
        self._around = np.where(np.isnan(self._around), around, self._around)
        self._low, self._high = np.fmin(self._low, motor_C), np.fmax(self._high, motor_C)
        hotter = around > motor_C + COLDER
        self._since = None if not hotter.any() else minutes if self._since is None else self._since
        # Beyond the target the program itself takes torque away and keeps it there. Then it may well stand still
        stands = self._high - self._low < MOVES and self._high <= TARGET and (around > self._around + COLDER).any()
        if not stands and (self._since is None or minutes - self._since < WHILE):
            return ""
        return self._say(motor_C, around_C, hotter | (around > self._around + MOVES),
                         f"In {minutes:.0f} minutes it has not moved. " if stands else "")

    def _say(self, motor_C: float, around_C: tuple[float, ...], against: np.ndarray, first: str = "") -> str:
        seen = " and ".join(f"on its {place} {x:.0f} °C" for place, x in zip(self.where, around_C) if not math.isnan(x))
        return (f"THE MOTOR'S OWN THERMOMETER SEEMS WRONG. It shows {motor_C:.0f} °C, our own thermistors show {seen}. "
                f"{first}A motor that works is never colder than the metal around it. The board protects it by this same "
                "thermometer, so it may be much hotter than anybody sees. "
                + ("All of our thermistors speak against it. Do not let this motor press again, and show the seller these "
                   "numbers." if against.all() and len(against) > 1 else
                   f"Look first at the thermistor on its {self.where[int(np.argmax(against))]}: its two leads, and what it "
                   "touches. If nothing is wrong there, it is the motor. Then do not let it press again, and show the "
                   "seller these numbers."))


def nothing(why: str) -> ForGood:
    return ForGood(math.nan, math.nan, math.nan, math.nan, math.nan, False, why)


def even(minutes, *columns, most: int = 300) -> tuple[np.ndarray, list[np.ndarray]]:
    """The same in at most so many even pieces, each one the mean of its rows."""
    t = np.asarray(minutes, float)
    known = np.isfinite(t)
    for c in columns:
        known &= np.isfinite(np.asarray(c, float))
    t = t[known]
    if len(t) < 3 or t[-1] <= t[0]:
        return np.empty(0), [np.empty(0) for _ in columns]
    t = t - t[0]
    count = min(most, len(t))
    where = np.minimum((t / t[-1] * count).astype(int), count - 1)
    rows = np.bincount(where, minlength=count)
    full = rows > 0
    mean = lambda x: np.bincount(where, np.asarray(x, float)[known], minlength=count)[full] / rows[full]    # noqa: E731
    return np.bincount(where, t, minlength=count)[full] / rows[full], [mean(c) for c in columns]


def moments(t: np.ndarray, motor: np.ndarray) -> list[tuple[float, float, float]]:
    """(minute, °C, how well it is known). The sensor counts whole degrees. What it says exactly is when it counts one
    on: then the motor stands in the middle between two of them. In between it only says that no step has come."""
    found = []
    level = np.floor(motor + 0.5)
    for k in range(int(level.min()), int(level.max())):
        middle = k + 0.5
        side = motor > middle
        turns = np.flatnonzero(side[1:] != side[:-1])
        if len(turns) == 0:
            continue
        # A reading that flickers crosses more than once. Crossings that lie close together are one.
        groups = np.split(turns, np.flatnonzero(np.diff(t[turns]) > 0.02 * t[-1] + 1e-9) + 1)
        for group in groups:
            i = group[len(group) // 2]
            low, high = motor[i], motor[i + 1]
            part = (middle - low) / (high - low) if high != low else 0.5
            found.append((float(t[i] + part * (t[i + 1] - t[i])), middle, STEP))
    marks = sorted([0.0, *(m for m, _, _ in found), float(t[-1])])
    for a, b in zip(marks, marks[1:]):
        if b - a > 0.08 * t[-1]:        # long without a step
            inside = (t >= a) & (t <= b)
            if inside.sum() > 2:
                for x in (a + 0.5 * (b - a), b) if b == marks[-1] else (a + 0.5 * (b - a),):
                    found.append((float(x), float(np.median(motor[inside])), STAY))
    return sorted(found)


def lagging(t: np.ndarray, x: np.ndarray, lags: np.ndarray, first: np.ndarray | float) -> np.ndarray:
    """x as it arrives behind a lag, for each of the lags: rows by time, columns by lag."""
    out = np.empty((len(t), len(lags)))
    out[0] = first
    keep = np.exp(-np.diff(t)[:, None] / lags[None, :])
    for i in range(1, len(t)):
        out[i] = 0.5 * (x[i] + x[i - 1]) + (out[i - 1] - 0.5 * (x[i] + x[i - 1])) * keep[i - 1]
    return out


def for_good(minutes, motor_C, room_C, torque_Nm) -> ForGood:
    """Arrays of the whole run, from the moment at which the torque came. The torque without the gear's friction."""
    torque = np.broadcast_to(np.asarray(torque_Nm, float), np.shape(minutes))
    t, (motor, room, held) = even(minutes, motor_C, room_C, np.abs(torque))
    if len(t) < 10:
        return nothing("no temperatures")
    skip = min(SKIP, 0.25 * t[-1])
    points = [p for p in moments(t, motor) if p[0] >= skip]
    if len(points) < 3:
        some = np.linspace(np.searchsorted(t, skip), len(t) - 1, 4).astype(int)
        points = sorted(points + [(float(t[i]), float(motor[i]), STAY) for i in some])
    when, degrees, known = (np.array(x) for x in zip(*points))

    late = t > t[-1] - max(0.12 * t[-1], min(6.0, 0.5 * t[-1]))
    now = math.sqrt(float(np.mean(held[late] ** 2)))
    if now <= 0.0:
        return nothing("no torque")
    heat = (held / now) ** 2 * (1.0 + COPPER * (motor - 25.0))
    lags = np.array([lag for _ in SECOND for lag in LAGS])
    share, times, likely = (np.repeat([x[i] for x in SECOND], len(LAGS)) for i in range(3))
    first = np.r_[lags, QUICK]
    rows = np.clip(np.searchsorted(t, when), 1, len(t) - 1)
    part = ((when - t[rows - 1]) / (t[rows] - t[rows - 1]))[:, None]
    at = lambda table: table[rows - 1] + part * (table[rows] - table[rows - 1])     # noqa: E731
    heat_1, heat_2 = at(lagging(t, heat, first, 0.0)), at(lagging(t, heat, lags * times, 0.0))
    room_1, room_2 = at(lagging(t, room, lags, room[0])), at(lagging(t, room, lags * times, room[0]))
    mix = lambda one, two: (1.0 - share) * one + share * two        # noqa: E731
    slow = mix(heat_1[:, :-1], heat_2)
    left = mix(np.exp(-when[:, None] / lags), np.exp(-when[:, None] / (lags * times)))
    # motor - room = S slow + A (quick - slow) + c left. Of the whole rise, A is the winding's own distance from its case
    x = np.stack([slow, heat_1[:, -1:] - slow, left], axis=2) / known[:, None, None]
    y = (degrees[:, None] - mix(room_1, room_2)) / known[:, None]
    about = float((motor[late].mean() - room[late].mean()) / heat[late].mean())
    wish = np.array([-INSIDE[0], 1.0, 0.0]) / (INSIDE[1] * max(about, 1e-6))
    square = np.einsum("pgi,pgj->gij", x, x) + np.outer(wish, wish) + np.diag([0.0, 0.0, 1e-9])
    inverse = np.linalg.inv(square)
    found = np.einsum("gij,pgj,pg->gi", inverse, x, y)
    chi = np.sum((y - np.einsum("pgi,gi->pg", x, found)) ** 2, axis=0) + (found @ wish) ** 2
    slope, spread = found[:, 0], inverse[:, 0, 0]
    # Steps of the sensor that lie side by side err together. Four of them count as one.
    scale = 4.0 * max(1.0, float(chi.min()) / max(len(when) - 4, 1))
    weight = np.where(slope > 0.0, likely, 0.0) * np.exp(-0.5 * (chi - chi.min()) / scale)
    if weight.sum() <= 0.0:
        return nothing("the temperatures do not look like a motor that gets warm")
    weight /= weight.sum()
    warm = float(room[late].mean())
    s = float(weight @ slope)
    doubt = math.sqrt(float(weight @ (4.0 * spread + (slope - s) ** 2))) / s        # of the rise, one sigma

    back = s * COPPER
    end = s * (1.0 + COPPER * (warm - 25.0)) / (1.0 - back) if back < 0.95 else math.inf
    if end > 400.0:
        return nothing("with this torque the motor would never stop getting warmer")
    copper = lambda rise: 1.0 + COPPER * (warm + rise - 25.0)       # noqa: E731
    far = math.log(RISE / end)
    good = now * math.sqrt(RISE / end * copper(end) / copper(RISE)) * math.exp(AIR * far) * (1.0 - MAGNETS * (RISE - end))
    fit = doubt         # two sigma, and the torque goes with the root
    error = math.sqrt(fit ** 2 + (0.5 * SENSOR / end) ** 2 + (AIR * far) ** 2 + (MAGNETS * (RISE - end)) ** 2)
    why = ""
    if end < 15.0:
        why = f"the motor would get only {end:.0f} K warmer. That says too little about {RISE:g} K: take more torque"
    elif fit > CLOSE:
        why = f"the run was too short: where the rise ends is still open by {100 * 2 * fit:.0f} %"
    return ForGood(good, good * (1.0 - error), good * (1.0 + error), end, float(weight @ lags), not why, why)
