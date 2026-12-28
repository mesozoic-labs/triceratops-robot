# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What the tests on the motor rig have in common: how the rig stands, what its load cell says, a careful first push."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import link_messages as msg
from .board import HAND_IN, Trouble
from .book import Grave, today
from .log import Run, cell_mean
from .robot import CONTROL, DRIVES, RIG
from .session import Session, first_torque, limits, speed, torque

SETUPS = {
    "free": "nothing sits on the face plate",
    "A": "the lever arm sits on the face plate and is tied to the front rail through the load cell",
    "B": "the disc sits on the face plate",
    "C": "the disc stands still, held by the load cell, and a spring presses it on the cork ring",
}
WHERE = f"Another setup? {HAND_IN} Then docs/guide/04-build-the-rig.md shows how to change it."
OTHER = "Another motor needs this first: python -m trike_bench setup-drive"


def stands(s: Session, *setups: str, first: bool = False) -> str:
    """Asks how the rig stands, before the power comes. Returns the setup. first: this is the first run of a motor, on
    which everything else rests."""
    serial = s.serial = s.serial or s.book.on_rig()
    motor = s.book.in_words(serial)
    for t in [] if first else s.book.troubles(serial, still_open=True):
        if t["test"] == "first-motion":
            raise Trouble(f"In {t['run']} this went wrong with {motor}: {t['said']}. Nothing else before that is cleared "
                          "up: python -m trike_bench first-motion")
    if not first and "first_motion" not in s.book.drive(serial):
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
    return setup


def begin(s: Session, *setups: str, first: bool = False) -> str:
    """The same, then it asks for power and tells the board what is known about the motor."""
    setup = stands(s, *setups, first=first)
    s.power([0])
    s.drive_on_rig()
    return setup


SWINGS, TURNS = 1.5, 8      # rad/s, to which the motor swings while a program feels what sits on it, and how often it
                    # turns round
SLIDES = 0.25       # rad/s, from which on friction no longer sticks
MORE = 0.5          # N·m above what it takes to move it
TURNED = math.radians(3.0)      # no gear has so much play, and an arm that is tied does not give so much
DISC = RIG["sheet"]["metric"]["added_inertia"]["disc_with_ring_and_screws"]     # kg·m²


def feel(s: Session, setup: str, first: bool = False) -> None:
    """What sits on the face plate, before anything else moves? The push grows until the motor turns. Then it swings to and
    fro, slowly. How many amperes it needs to change its speed tells the disc from the bare plate, and what does not
    turn at all is held. So a wrong answer to the question how the rig stands ends here. first: this is `first-motion`,
    with nothing on the plate. All later ones are compared with it."""
    most, seen, here = first_torque(s.motor) - 0.1, [], s.board.angle(0)
    push, way, turns, last = 0.0, 1.0, 0, 0.0

    def swing(t: float) -> msg.SlotCommand:
        nonlocal push, way, turns, last
        slot = s.board.status.slots[0]
        seen.append((1e-6 * s.board.time, slot.velocity, slot.current))
        if abs(slot.velocity) < 0.2:        # it stands, or it turns round
            push = min(push + 4.0 * (t - last), most)
        elif way * slot.velocity > SWINGS:
            way, turns = -way, turns + 1
        last = t
        return torque(way * min(push + MORE * moved(), most))

    def moved() -> bool:
        return turns > 0 or abs(s.board.angle(0) - here) > TURNED

    s.person.tell("First the motor moves a little to and fro: the program feels what sits on the face plate.")
    with s.armed():
        piece(s, "FEEL", 10.0, swing, every=0.0, until=lambda: turns >= TURNS or push >= most and not moved())
        s.move(0.3, lambda t: speed(0.0, most))
    said = f"You said: {SETUPS[setup]}. But the motor"
    if turns < TURNS:
        raise Trouble(f"{said} does not turn with {push:.1f} N·m. Is the lever arm on it and tied to the front rail, or "
                      f"does something else hold the plate? The test has not begun.\n{WHERE}")
    amps, drive = needs(np.array(seen)), s.motor
    if first:
        drive["feels"] = {"amps": amps, "date": today(), "run": s.log.folder.name}
        s.book.save()
    ampere = drive.get("torque_per_amp", {}).get("value") or DRIVES[drive["model"]]["torque_per_phase_arms"]
    more = ampere * (amps - drive.get("feels", {}).get("amps", math.nan)) / DISC       # 0: the bare motor, 1: the disc
    s.mark("FELT", f"amps={amps:.6f} discs={more:.3f}")
    if setup == "B" and more < 0.5:
        raise Trouble(f"{said} feels as light as in `first-motion`, with the bare face plate. The test has not begun. If "
                      "the disc is on it now, it was on it then, too: do `first-motion` once more, without it.\n" + WHERE)
    if setup == "free" and more > 0.5:
        raise Trouble(f"{said} feels as heavy as if the steel disc were on it. The test has not begun.\n{WHERE}")
    if setup == "free" and more < -0.5:
        raise Trouble("The motor feels much lighter than in `first-motion`. So something was on it then, perhaps the disc. "
                      "Do `first-motion` once more, with the bare face plate.")


def needs(seen: np.ndarray) -> float:
    """A for each rad/s² by which the motor changes its speed, from its swings: s, rad/s, A. Friction holds back who
    speeds up and helps who brakes, one way perhaps more than the other. So it takes no part in the result."""
    t, v, amps = seen.T
    step, way = np.diff(t, prepend=t[0]), np.where(np.abs(v) > SLIDES, np.sign(v), 0.0)
    cuts, rows = np.flatnonzero(np.diff(way)) + 1, []
    for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(t)]):
        if way[a] and b - a >= 4:
            part = np.column_stack([v[a:b], np.cumsum(amps[a:b] * step[a:b]), t[a:b] * (way[a] > 0),
                                    t[a:b] * (way[a] < 0)])
            rows.append(part - part.mean(axis=0))
    table = np.concatenate(rows)
    each, *_ = np.linalg.lstsq(table[:, 1:], table[:, 0], rcond=None)
    return 1.0 / abs(each[0])


def own_angle(s: Session) -> float:
    """What the motor itself counts, in rad: without our direction and zero."""
    s.board.run(0.3)
    return s.own(s.board.angle(0))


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


def heaviest(drive: dict) -> float | None:
    """kg·m², the rotor's inertia at the end of its error that asks for more. None: nobody knows it."""
    known = drive.get("rotor_inertia", {})
    return known["value"] + known.get("error", 0.0) if "value" in known else None


def heavy(inertia: float) -> bool:
    """Which column of the table of decisions counts? inertia: as heaviest() gives it."""
    return inertia > RIG["needed"]["light_rotor"]["inertia"]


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


def doubt(settings: dict) -> float:
    """How far everything that the load cell says may be off, as a share: weights, lever and rod ends (cad/rig/README.md:
    0.4 to 0.9 %), and the scale that weighed the weights, as far as the steel disc does not notice it (disc.SCALE). Or,
    if nobody has calibrated it, its data sheet."""
    return math.hypot(0.009, 0.015) if settings["load_cell_calibrated"] else 0.05


NOT_CALIBRATED = "Nobody has calibrated the load cell (python -m trike_bench load-cell), so it may be 5 % off."


def load_cell(s: Session, lever: float, weight: float) -> Cell:
    """With its own calibration if there is one. Without it, with the figure of the data sheet."""
    known = s.book.content.get("load_cell")
    if not s.board.sees(msg.Input.LOADCELL_PRESENT):
        raise Trouble("The load cell does not answer. Check T57 to T62 in chapter 5 of docs/guide.")
    weight = 0.0 if s.board.virtual else weight
    if known:
        return Cell(known["zero"], known["newton_per_mV_per_V"], lever, weight, True)
    s.person.tell(f"{NOT_CALIBRATED} The figure of its data sheet is used, and every result of today says so.")
    sheet = RIG["load_cell"]
    return Cell(0.0, sheet["rated_load"] / sheet["rated_output_mv_per_v"], lever, weight, False)


def means(s: Session, seconds: float) -> tuple[float, float, float, float]:
    """The load cell's mean over this time and its spread, in mV/V, the motor's amperes and its angle in rad."""
    values: list[tuple[float, float, float]] = []
    listen = lambda status, _: values.append((cell_mean(status), status.slots[0].current,    # noqa: E731
                                              status.slots[0].position))
    s.board.listeners.append(listen)
    try:
        s.board.run(seconds)
    finally:
        s.board.listeners.remove(listen)
    good = np.array([v for v in values if not math.isnan(v[0])])
    if len(good) < 10:
        raise Trouble("The load cell gives no numbers. Check its plug and its cable: on the rig T57 to T62 in chapter "
                      "5 of docs/guide, on the leg step 21 of chapter 12.")
    return float(good[:, 0].mean()), float(good[:, 0].std()), *(float(x) for x in good[:, 1:].mean(axis=0))


def reading(s: Session, seconds: float) -> tuple[float, float]:
    """The load cell's mean over this time and its spread, in mV/V."""
    return means(s, seconds)[:2]


def hardest(s: Session, cell: Cell) -> float:
    """N·m that the motor may press with now while the arm is tied. In the short hole, which was made for an X4, no motor
    pulls harder at the load cell than an X4 at its limit does."""
    most = limits(s.motor, s.full)[0]
    return min(most, RIG["most_torque"]["X4"]) if cell.lever <= RIG["lever"]["X4"] else most


LOOSE = math.radians(2.0)       # a locked arm turns by a tenth of that at the highest torque
MOVED = 5.0                     # N that the zero may move since the calibration: 1 % of what the cell carries (our choice)
HOLES = (110, 160)              # mm from the axis
SLOWLY = 8.0                    # s, for one slow way up and down against the arm


def against_the_arm(s: Session, seconds: float, target) -> None:
    """Moves like Session.move, and stops if the arm gives way."""
    here = s.board.angle(0)
    if s.move(seconds, target, until=lambda: abs(s.board.angle(0) - here) > LOOSE):
        raise Trouble("The arm moves. It is not tied to the load cell, or a screw is loose. The test has stopped.")


def push_seconds(s: Session) -> float:
    """How long the first push takes."""
    return 5.0 + (SLOWLY if s.motor.get("torque_per_amp") else 0.0)


def push(s: Session, cell: Cell) -> dict:
    """The first push against the arm, up and down. Is the arm tied, does the load cell feel it, the right way round
    and as much as the amperes promise, and where is its zero? Returns what it saw. The angle is the arm's while the
    motor presses upward, as the motor itself counts it: the board counts from where it stood at the start."""
    value, saw = first_torque(s.motor) - 0.5, []
    for way in (value, -value):
        against_the_arm(s, 1.0, lambda t, way=way: torque(way * min(t / 0.6, 1.0)))
        saw.append(means(s, 0.3))
    s.move(0.3, lambda t: torque(0.0))
    up, down = (cell.torque(x[0]) for x in saw)
    felt, middle, amps = (up - down) / 2.0, (up + down) / 2.0, abs(saw[0][2] - saw[1][2]) / 2.0
    angle = s.own(saw[0][3])
    s.mark("PUSH", f"asked={value:g} felt={felt:.3f} middle={middle:.3f} amps={amps:.3f} angle={angle:.5f}")
    known = s.motor.get("torque_per_amp", {})
    if abs(felt) < 0.02:
        raise Trouble(f"The motor pushed with {value:g} N·m up and down, and the reading of the load cell did not "
                      "change. Is the cable of the load cell connected (XM 5 to 8)? Is the load line hung in?")
    if felt < -0.1 and known:
        raise Trouble("The load cell feels the push the other way round" + (
            f": its two signal wires are swapped, green and white (terminals XM 7 and 8). {HAND_IN} Then swap them. "
            "The motor is fine." if "direction" in s.motor else ", and nobody knows yet which way this motor turns. "
            "That comes first: python -m trike_bench direction, with nothing but the face plate on the motor."))
    if abs(felt) > 1.6 * value:
        raise Trouble(f"The motor pushed with {value:g} N·m, and the load cell felt {abs(felt):.2f} N·m. That is more "
                      "than any reading of the manual explains. Look first whether the load line hangs in the hole "
                      f"that you named ({1000 * cell.lever:.0f} mm). Then take the zero and the weights of the load "
                      "cell again: python -m trike_bench load-cell")
    friction = known.get("friction", max(0.0, value - abs(felt)))
    if known:
        # Not from these two pushes: a gear that sticks lets the arm stand anywhere within its friction. That looked like
        # the other hole with 2 of 35 good X6, and hid the other hole with 7 of 70 motors (simulated)
        share = slowly(s, cell, value) / known["value"]
        problem = fits(cell, share) if share else ""
        if problem and s.command != "torque-constant":
            raise Trouble(problem)
        if problem and not s.changed:       # nobody has said yet why a new number should take the place of the old one
            raise Grave(f"{problem}\n{s.book.path} keeps the number of {known.get('date', 'before')}. Find out which of the "
                        "two was wrong, then take `torque-constant` again. It asks what you have changed.",
                        f"the load cell felt {share:.2f} times what the motor's amperes promise", of_motor=True)
    # A gear that sticks, and that rubs more one way than the other, moves the middle too: by up to 0.7 of its friction.
    # `torque-constant` sees the zero better, because it goes up and down slowly
    if cell.calibrated and abs(middle) > MOVED * cell.lever + 0.7 * friction:
        raise Trouble(f"With nothing pressing, the load cell reads {middle / cell.lever:+.1f} N. When it was calibrated "
                      f"it was nothing. More than {MOVED:g} N mean that something pulled too hard at it, or that its "
                      "cable pulls now. Look at the cable. Then take its zero again, off the rig: python -m "
                      "trike_bench load-cell --zero")
    return {"middle": middle, "angle": angle}


def slowly(s: Session, cell: Cell, most: float) -> float:
    """N·m at the load cell for each of the motor's amperes, once slowly up and down. 0: it does not show, because the
    gear holds nearly everything back. That happens to an X6 that gets 3 N·m only, because the board does not know it."""
    seen, begin, rate = [], s.board.time, 4.0 * most / SLOWLY
    listen = lambda status, time_us: seen.append((1e-6 * (time_us - begin), status.slots[0].current,     # noqa: E731
                                                  cell.torque(cell_mean(status))))
    s.board.listeners.append(listen)
    try:
        against_the_arm(s, SLOWLY, lambda t: torque(triangle(t, most, rate)))
    finally:
        s.board.listeners.remove(listen)
    t, amps, felt = np.array(seen).T
    found = loop(t, amps, felt, rising(t, most, rate))
    return abs(found["slope"]) if found["error"] < 0.5 * abs(found["slope"]) else 0.0


def fits(cell: Cell, share: float) -> str:
    """share: the torque that the load cell feels, for each N·m that the motor's amperes promise. With the load line
    in the hole that the person named, now and in `torque-constant`, it is 1. Returns what is wrong."""
    if 0.8 < share < 1.25:
        return ""
    mine = round(1000 * cell.lever)
    other = next((h for h in HOLES if h != mine), mine)
    felt = f"The load cell feels {share:.2f} times what the motor's amperes promise."
    if 0.85 < share * other / mine < 1.18:
        return (f"{felt} So the load line hangs in the {other} mm hole, not in the {mine} mm hole. Look, and start again. "
                "When it asks for the hole, answer what you see.")
    if 0.85 < share * mine / other < 1.18:
        return (f"{felt} If the load line really hangs in the {mine} mm hole, it hung in the {other} mm hole when "
                "`torque-constant` was taken, and nobody noticed. Then do `torque-constant` once more.")
    return (f"{felt} In `torque-constant` both agreed. Look whether the load line hangs free, whether the six screws of "
            "the arm are tight, and whether another motor or another load cell came onto the rig since then.")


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


LOAD, LOAD_UNSURE = 0.02, 0.02  # share of the load that the gear's friction grows with: expected, and how sure
SLIP = 0.012                    # s, by which a slip of the gear on the locked arm is over
TOGETHER = 50.0                 # samples that count as one, because neighbors are not independent of each other
SLIPS_UNSURE = 0.15             # share by which a slip may lie off our picture of it: damping ends it sooner
FRICTION_UNSURE = 0.05          # share by which the friction may be off anyway: a filter in the box rounds the turns


def loop(t: np.ndarray, x: np.ndarray, y: np.ndarray, side: np.ndarray, bends: bool = False) -> dict:
    """The slope of y, the torque at the load cell, over x, what pushes, in a loop that friction opens. side: +1 while
    the push rises. bends: iron full of field gives less at the top.

    A gear that slides lies on two lines, one up and one down, but for the way after each turn, until friction has
    changed its side. A gear that sticks makes stairs: it waits until the push is ahead by what friction holds, slips
    too far, and waits again. Then only the last moment before each slip lies on a line. A plain fit through stairs was
    up to 38 % wrong with an X6 that rubs with 1.8 N·m, this one 1 %."""
    keep = np.isfinite(x) & np.isfinite(y)
    t, x, y, side = t[keep], x[keep], y[keep], side[keep]
    cuts = np.flatnonzero((np.diff(side) != 0) | (np.diff(t) > 0.05)) + 1
    ways = [(a, b) for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(t)]) if b - a > 30]
    span = float(np.ptp(y)) if ways else 0.0
    side = side * (math.copysign(1.0, sum(side[a] * (y[b - 1] - y[a]) for a, b in ways)))
    quiet = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(y, 2, mode="edge"), 5), axis=1)
    noise = 1.05 * float(np.median(np.abs(np.diff(y)))) if len(y) > 1 else 0.0
    pace = np.median([abs(y[b - 1] - y[a]) / (t[b - 1] - t[a]) for a, b in ways]) if ways else 0.0
    slides, stairs, after, slipped, whole = np.zeros(len(t), bool), [], [], 0.0, 1e-9
    for a, b in ways:
        z, clock = side[a] * quiet[a:b], t[a:b]
        slides[a:b] = np.maximum.accumulate(z - z[0] > 0.1 * span)
        ahead = np.minimum(np.searchsorted(clock, clock + SLIP), b - a - 1)
        fast = np.flatnonzero(z[ahead] - z > max(6.0 * noise, 3.0 * SLIP * pace))
        whole += max(z[-1] - z[0], 0.0)
        for slip in np.split(fast, np.flatnonzero(np.diff(fast) > 1) + 1) if len(fast) else []:
            k, end = slip[0], ahead[slip[-1]]
            slipped += z[end] - z[k]
            if k >= 8:
                stairs.append(a + k)
                after.append(z[end] - z[k] - pace * (clock[end] - clock[k]))        # the push went on rising
    sticks = (slipped > 0.4 * whole and len(stairs) >= 5 and len(set(side[stairs])) == 2
              and np.ptp(x[stairs]) > 0.2 * np.ptp(x))
    use, each = (np.array(stairs), 1.0) if sticks else (np.flatnonzero(slides), TOGETHER)
    if len(use) < 5 * each:
        return {"slope": 0.0, "error": math.inf, "span": span}
    x, y, way = x[use], quiet[use], side[use]
    columns = [x, np.ones_like(x), way, -way * np.abs(y)] + [x ** 3 / np.abs(x).max() ** 2] * bends
    believed = np.diag([0.0, 0.0, 0.0, LOAD_UNSURE ** -2, *[(0.1 * span / np.ptp(x)) ** -2] * bends])
    table, pull = np.column_stack(columns), believed @ np.array([0.0, 0.0, 0.0, LOAD, 0.0][:len(columns)])
    good, sigma = np.ones(len(y), bool), 0.05 * span
    for _ in range(15):
        weight = 1.0 / (sigma ** 2 * each)
        spread = np.linalg.pinv(weight * table[good].T @ table[good] + believed)
        solution = spread @ (weight * table[good].T @ y[good] + pull)
        rest = y - table @ solution
        free = max(good.sum() / each - 3.0, 1.0)
        before, sigma = sigma, max(math.sqrt(float((rest[good] ** 2).sum()) / each / free), 0.004 * span)
        # Not the moments in which the teeth strike because the torque goes through zero
        now = np.abs(rest) < max(4.4 * np.median(np.abs(rest[good])), 0.01 * span)     # three times a bell curve
        if (now == good).all() and abs(sigma / before - 1.0) < 0.01:
            break
        good = now if now.sum() > 5 * each or not sticks else good
    bend = float(solution[4]) if bends else 0.0
    of = np.array([1.0, 0.0, 0.0, 0.0, 0.5][:len(columns)])
    holds, load, less, unsure = -float(solution[2]), float(solution[3]), 0.0, 0.0
    if sticks:      # A slip ends about as far behind the middle as it began ahead. Both grow with the load
        each_slip = 0.5 * np.array(after)[good] / np.maximum(holds + load * np.abs(y[good]), 0.01 * span)
        less = min(float(np.median(each_slip)), 1.0)
        unsure = 2.0 * float(np.median(np.abs(each_slip - less))) / math.sqrt(good.sum()) + SLIPS_UNSURE * less
    return {"slope": float(solution[0]) + 0.5 * bend, "error": 2.0 * math.sqrt(float(of @ spread @ of)), "bend": bend,
            "small": float(solution[0]), "offset": float(solution[1]), "load": load, "span": span,
            "rest": float(rest[good].std()), "left_out": float(1.0 - good.mean()), "sticks": bool(sticks),
            # Without a load: while it slides, and until it breaks loose
            "friction": holds * (1.0 - less), "holds": holds,
            "friction_error": 2.0 * math.sqrt(float(spread[2, 2])) * (1.0 - less) + abs(holds) * (unsure + FRICTION_UNSURE)}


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
