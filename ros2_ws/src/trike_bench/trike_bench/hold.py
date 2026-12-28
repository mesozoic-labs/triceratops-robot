# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""hold: how much torque does the motor hold for good at standstill? Setup A, half an hour to one and a half hours."""

from __future__ import annotations

import math
import threading

import numpy as np

from . import drives, heat, rig
from .arm import LEFT_OUT, amperes, arm, lever_options, sweep
from .board import HAND_IN, Trouble
from .book import Book
from .disc import need_full
from .log import Run, older
from .person import between
from .rig import heaviest
from .robot import DRIVES, RIG, TEMPERATURE
from .session import Session, smooth, torque

FIRST = {"X4": 10.0, "X6": 15.0}    # N·m, to warm it up. Not the maker's figure: see cad/rig/README.md, Holding torque
LEAST, MOST = 30.0, 90.0            # minutes
END_AT = TEMPERATURE["limit"] - 3.0     # °C, before the board stops a motor by itself. `warm` ends there
RISE = heat.RISE
POSITIONS = {"built": "as in chapter 4", "out": "one full turn farther out than in chapter 4",
             "in": "one full turn farther in than in chapter 4"}
TURN = 0.00125                      # m that a full turn moves the rod end: M8
UNEVEN = 0.03                       # by which a rotor angle that nobody tried may be worse than the worst of three
# By which the lower end goes down for what nobody at the rig can see and what makes the answer too good: a thermometer
# that does not follow the winding all the way, moving air, a thermistor 3 that catches some of the motor's warmth. From
# 44 virtual motors of each kind that had a little of it all
UNSEEN = {"X4": 0.03, "X6": 0.04}
OFFSET = 0.05                       # A that a motor may tell while it is limp, and nobody minds
COLD = 45.0                         # °C, below which hands may go to the motor again
OTHER = 0.12                        # by which N·m per ampere may have changed before an older run no longer counts
# The three thermistors of the rig, step 13 of chapter 5: where they sit, and between which °C they can be right
THERMISTORS = (("on the motor", 0.0, 90.0), ("on its plate", 0.0, 90.0), ("in the air", 5.0, 45.0))
AROUND = ("housing (number 1)", "plate (number 2)")
# K by which the plate has to be warmer than the air, and may be warmer than the housing, and by which the air may climb.
# In healthy virtual motors the plate leads the air by 7 K or more from the tenth minute on
ORDER, CLIMB, SETTLED = 3.0, 4.0, 10.0
AGAIN = (f"Nobody touches motor, plate or arm yet. {HAND_IN} Then wait until motor and plate both show less than "
         f"{COLD:g} °C, the first two temperatures in the line of electrical/rig/watch.py. That can take an hour.")


def options(parser) -> None:
    lever_options(parser)
    parser.add_argument("--torque", type=between(1, 50), help="N·m to warm it up with. Without it 10 for an X4 and 15 "
                        "for an X6")
    parser.add_argument("--minutes", type=between(1, 600), default=MOST, help=f"the longest time ({MOST:g})")
    parser.add_argument("--heat-speed", type=between(1, 1000), default=1.0, help="only with a virtual board that was "
                        "started with the same option: its motor gets warm that many times faster")


# --- what the answers decide ------------------------------------------------------------------------------------------

def tables(kind: str, inertia: float | None, needed: dict) -> list[tuple[str, list[tuple[float, str]]]]:
    """The rows of the table in cad/rig/README.md, 'What the answers decide', for this motor: (which robot, [(N·m that
    it takes, what follows)]), the best first. Two tables as long as nobody knows the X4's rotor. What nobody has
    worked out for this weight is left out."""
    about = f"a robot of {needed['robot_mass']:g} kg"
    if kind == "X6":
        knee, front = needed.get("X6_at_hind_knee"), needed["light_rotor"]["front_knee"]
        both = [(knee["cool"], "an X6 is enough at front and hind knees"),
                (knee["least"], "an X6 is enough at a front knee, and at a hind knee only with rests in between")
                ] if knee else []
        return [(about, [*both,
                         (front["cool"], "an X6 is enough at the front knees" + (" only" if knee else "")),
                         (front["least"], "an X6 is enough at the front knees only, and with rests in between"),
                         (0.0, "an X6 is NOT ENOUGH, not even at a front knee")])]
    found = []
    for name in ("light", "heavy"):
        rotor = needed.get(f"{name}_rotor")
        if not rotor or inertia is not None and rig.heavy(inertia) != (name == "heavy"):
            continue
        knee, hip = rotor["hind_knee"], rotor["hind_hip_pitch"]
        found.append((f"{about} and an X4 with a {name} rotor",
                      [(knee["cool"], "X4 on all six joints, as planned"),
                       (knee["least"], "X4 on all six, but the robot has to rest in between, or weigh less"),
                       (hip["least"], "X6 on the two hind knees"),
                       (0.0, "X6 on the two hind hips as well, or a robot that only crawls")]))
    return found


def of_both(kind: str, inertia: float | None) -> list[tuple[str, list[tuple[float, str]]]]:
    """The rows for the robot as it is planned and for the heavier one."""
    return [x for needed in (RIG["needed"], RIG["needed_heavier"]) for x in tables(kind, inertia, needed)]


def verdict(kind: str, low: float, high: float, inertia: float | None, final: bool = True) -> list[str]:
    """What the numbers between low and high decide. The lower end counts."""
    lines = []
    for robot, rows in of_both(kind, inertia):
        bad, best = (next(i for i, (least, _) in enumerate(rows) if value >= least) for value in (low, high))
        asks = ", ".join(f"{least:g}" for least, _ in rows if least)
        text = f"For {robot} the table asks for {asks} N·m. "
        if bad == best:
            lines.append(text + f"So: {rows[bad][1]}.")
        else:
            limit = " and ".join(f"{least:g}" for least, _ in rows[best:bad])
            lies = "lies" if bad == best + 1 else "lie"
            lines.append(text + f"TOO CLOSE TO CALL: {limit} N·m {lies} inside the error. Either: {rows[best][1]}. Or: "
                         f"{rows[bad][1]}. Plan with the second one"
                         + (", or with the larger motor, until the first leg on its stand has shown more." if final else
                            "."))
    heavier = RIG["needed_heavier"]
    if kind == "X4" and "heavy_rotor" not in heavier and (inertia is None or rig.heavy(inertia)):
        knee = RIG["needed"]["heavy_rotor"]["hind_knee"]
        lines.append(f"For a robot of {heavier['robot_mass']:g} kg and an X4 with a heavy rotor nobody has worked out the "
                     f"table. Its numbers are higher than {knee['cool']:g} and {knee['least']:g} N·m.")
    return lines


def undecided(kind: str, low: float, high: float, inertia: float | None, other: float) -> bool:
    """Does a limit of the tables lie inside the error? other: what the weakest position up to now holds at most. What
    lies above it does not matter any more."""
    return any(low * 0.995 < least < min(high * 1.005, other) for _, rows in of_both(kind, inertia)
               for least, _ in rows if least)


def ends(kind: str, answer: heat.ForGood, doubt: float, climbs: float) -> tuple[float, float]:
    """The least and the most N·m that the motor holds for good. doubt: share of the torque that may be wrong. climbs:
    share of the motor's rise by which the air got warmer, or the thermistor in it did because the motor warms it."""
    far = math.hypot((answer.high - answer.low) / (2.0 * answer.torque), doubt)
    return answer.torque * (1.0 - math.hypot(far, 0.5 * climbs) - UNSEEN[kind]), answer.torque * (1.0 + far)


def offset(limp_A: float, amps: float) -> float:
    """Share by which the torque may be off, because the motor tells a current while it is limp. Nobody knows whether it
    tells as much too much, or too little, while it works."""
    return abs(limp_A) / amps if abs(limp_A) > OFFSET else 0.0


def misplaced(warm, before: float) -> str:
    """While a motor holds, its housing is warmer than its plate, and the plate is warmer than the air. warm: °C of the
    three thermistors. before: °C of the air at first. Returns what does not fit."""
    housing, plate, room = warm
    if plate > housing + ORDER or room > plate - ORDER:
        return (f"Thermistors 1, 2 and 3 show {housing:.0f}, {plate:.0f} and {room:.0f} °C. While a motor presses, its "
                "housing (1) is the warmest, its plate (2) comes next, and the air (3) stays cool. So one has come off, or "
                f"two have changed places. Look where each of them sits, and at their leads at {heat.RIG_ENDS}.")
    if room > before + CLIMB:
        return (f"Thermistor 3, in the air, has climbed from {before:.0f} to {room:.0f} °C. So it hangs above the motor or "
                "touches something warm, or the whole room gets warm too quickly.")
    return ""


# --- the run ----------------------------------------------------------------------------------------------------------

class Watch:
    """Looks at the temperatures, says which torque comes next, and when it is enough."""

    def __init__(self, s: Session, keeper: heat.Keeper, speed: float, longest: float, per_amp: float, doubt: float,
                 limp_A: float, other: float) -> None:
        self.s, self.keeper, self.speed, self.longest = s, keeper, speed, longest
        self.per_amp, self.doubt, self.limp_A, self.other = per_amp, doubt, limp_A, other
        self.kind, self.inertia, self.witness = rig.model(s), heaviest(s.motor), heat.Witness(*AROUND)
        self.begin = s.board.port.now()
        self.rows: list[tuple[float, float, float, float]] = []     # minutes, motor, room, N·m from the amperes
        self._gathered: list[tuple[float, ...]] = []
        self._next, self._ask, self._tell, self._fine = 0.0, LEAST, 5.0, 0.0        # minutes
        self._work: threading.Thread | None = None
        self.answer: heat.ForGood | None = None
        self.end = ""

    def minutes(self) -> float:
        return (self.s.board.port.now() - self.begin) / 60.0 * self.speed

    def _think(self) -> None:
        t, motor, room, held = np.array(self.rows).T
        self.answer = heat.for_good(t, motor, room, held)

    def __call__(self) -> bool:
        status, now = self.s.board.status, self.minutes()
        slot = status.slots[0]
        self._gathered.append((float(slot.temperature), abs(slot.current), *status.case_temperature[:3]))
        if now < self._next:
            return False
        self._next = now + 1.0 / 30.0
        rows = np.array(self._gathered)
        self._gathered.clear()
        there = np.isfinite(rows)
        motor, amps, *warm = np.where(there, rows, 0.0).sum(axis=0) / np.where(there.any(axis=0), there.sum(axis=0), np.nan)
        room = warm[2]
        if not (problem := broken(warm)):
            self._fine = now
            self.rows.append((now, motor, room, amps * self.per_amp))
        elif now - self._fine > heat.WHILE:         # not for a loose contact of some seconds, after an hour of work
            raise Trouble(f"{problem} The motor is limp, and it is hot. {AGAIN}")
        if problem := self.witness(now, motor, *warm[:2]):
            raise Trouble(f"{problem} It is limp now. {AGAIN}")
        self.keeper(now, motor)
        if now >= self._ask and not (self._work and self._work.is_alive()):
            self._ask = now + 1.0
            # Beside the loop, because the board wants to hear a command every tenth of a second
            self._work = threading.Thread(target=self._think, daemon=True)
            self._work.start()
            if self.speed > 1.0:
                self._work.join()
        if now >= self._tell:
            self._tell += 5.0
            self._say(now, motor, warm[1], room)
            if now >= SETTLED and not broken(warm) and (problem := misplaced(warm, self.rows[0][2])):
                raise Trouble(f"{problem} This run does not count. The motor is limp now. {AGAIN}")
        low, high = self.between()
        if self.answer and not undecided(self.kind, low, high, self.inertia, self.other):
            self.end = "decided"
        elif now >= self.longest:
            self.end = "time is over"
        return bool(self.end)

    def between(self) -> tuple[float, float]:
        """What it holds for good, at least and at most, as far as one can say now."""
        a = self.answer
        if a is None or math.isnan(a.torque):
            return 0.0, math.inf
        _, motor, room, held = self.rows[-1]
        doubt = math.hypot(self.doubt, offset(self.limp_A, held / self.per_amp))
        return ends(self.kind, a, doubt, max(room - self.rows[0][2], 0.0) / max(motor - room, 1.0))

    def _say(self, now: float, motor: float, plate: float, room: float) -> None:
        low, high = self.between()
        self.s.person.tell(f"{now:4.0f} min: motor {motor:.0f} °C, plate {plate:.0f} °C, room {room:.1f} °C, it presses "
                           f"with {self.keeper.torque:.1f} N·m"
                           + (f". For good: between {low:.1f} and {high:.1f} N·m" if low and high < 100.0 else ""))


def where(s: Session, done: dict[str, dict]) -> str:
    """Asks for the position of the rod end. The rotor's angle decides how unevenly the three windings get warm."""
    due = next((p for p in POSITIONS if p not in done), "")
    if done:
        s.person.tell("Done before: " + "; ".join(f"{p}, {r['for_good']:.1f} N·m" for p, r in done.items()) + "."
                      + (f" Next comes `{due}`: {POSITIONS[due]}" + (", so two full turns in from where it was for "
                                                                     "`out`." if due == "in" and "out" in done else ".")
                         if due else " All three positions are done."))
    place = s.person.choose("How does the upper rod end sit? " + "; ".join(f"{p}: {t}" for p, t in POSITIONS.items())
                            + ".", list(POSITIONS), due)
    if place in done and not s.person.yes(f"`{place}` has been measured. The lower one of both results will count. "
                                          "Measure it once more?"):
        raise Trouble(f"{AGAIN} After that turn the rod end, and start again.")
    return place


def same_place(s: Session, place: str, angle: float, lever: float, done: dict[str, dict]) -> None:
    """One turn of the rod end moves the arm by half a degree. The motor sees whether that has happened."""
    turn = math.atan(TURN / lever)
    round_trip = math.tau / DRIVES[rig.model(s)]["gear_ratio"]      # without power it may forget the turns of its rotor
    for other, r in done.items():
        if other == place or "angle_rad" not in r or abs(r.get("lever_m", lever) - lever) > 0.001:
            continue
        away = abs((angle - r["angle_rad"] + round_trip / 2.0) % round_trip - round_trip / 2.0)
        if away < 0.4 * turn:
            raise Trouble(f"The arm stands within {math.degrees(away):.2f} degrees of where it stood for `{other}`, and "
                          f"a full turn of the rod end moves it by {math.degrees(turn):.2f}. So nobody has turned the "
                          f"rod end, and this would be `{other}` once more. Nothing was measured.\n{AGAIN}\nThen turn it "
                          f"for `{place}`: {POSITIONS[place]}.")


def broken(warm) -> str:
    """warm: what the three thermistors show, °C. Returns which one cannot be right, or nothing."""
    for number, (where, low, high) in enumerate(THERMISTORS, 1):
        shows = warm[number - 1]
        if not low <= shows <= high:
            said = "gives no number: a wire is broken or loose, or both touch" if math.isnan(shows) else (
                f"shows {shows:.0f} °C, and that cannot be right")
            return (f"Thermistor {number}, {where}, {said}. Its two leads end at XM: {number} and XD4: {number + 4} (step "
                    "13 of chapter 5 of docs/guide, tests T63 and T64).")
    return ""


def all_three(s: Session) -> None:
    """An hour hangs on the thermistors, and the motor. Does each one give a number, and one that can be right?"""
    s.board.run(0.2)
    if problem := broken(s.board.status.case_temperature):
        raise Trouble(f"{problem} Nothing has moved. {HAND_IN} Then look.")


def limp_current(s: Session) -> float:
    """A that the motor tells while it is limp. The board does not ask a limp one for it, so this does (0x9C)."""
    _, node, bus = s.board.slots[0]
    replies = [drives.ask(s.board, bus, node, 0x9C) for _ in range(10)]
    told = [0.01 * int.from_bytes(r[2:4], "little", signed=True) for r in replies if r]
    return sum(told) / len(told) if told else 0.0


def measure(s: Session, o) -> None:
    if o.heat_speed != 1.0 and not s.board.virtual:
        raise Trouble("--heat-speed is for the virtual board. A real motor gets warm at its own speed.")
    all_three(s)
    if not s.older("hold", s.book.on_rig()):
        with s.hands(back=False):
            heat.find_by_finger(s, 3, "the one in the air")
    rig.begin(s, "A")
    need_full(s)
    all_three(s)
    if problem := heat.Witness(*AROUND).before(float(s.board.status.slots[0].temperature),
                                               *s.board.status.case_temperature[:2]):
        raise Trouble(f"{problem} Nothing has moved.")
    kind, drive = rig.model(s), s.motor
    cell = arm(s, o.hole)
    first, most = o.torque or FIRST[kind], rig.hardest(s, cell)
    if not 0.5 < first <= most:
        raise Trouble(f"The rig takes up to {most:g} N·m with the load line in this hole.")
    known = drive.get("torque_per_amp", {})
    per_amp = known.get("value") or DRIVES[kind]["torque_per_phase_arms"]
    done = found(s.older("hold", s.serial), per_amp, cell.calibrated)
    place = where(s, done)
    if not s.person.yes("Is the air still? Every fan, heater and air conditioner is off, window and door are closed. Moving "
                        "air cools the motor, and then the answer is up to 8 % too good."):
        raise Trouble("The air has to stand still during the whole test. Nothing has moved.")
    idle, limp = s.person.number("What does the supply show now, in amperes?", 0.0, 10.0), limp_current(s)
    takes = (f"{LEAST:.0f} to {o.minutes:.0f} minutes" if o.minutes > LEAST else
             f"{o.minutes:.0f} minutes" + " and does not count: it is only practice" * (o.minutes < LEAST))
    s.person.confirm(f"The motor presses on the locked arm, with {first:g} N·m at first. When its own sensor shows "
                     f"{heat.TARGET:.0f} °C, the torque goes down so that it stays that warm. That takes {takes}, and "
                     "then it stops by itself. Stay near it. Motor and plate get up to 85 °C hot. Whenever you look, write "
                     "down the amperes that the supply shows.")
    s.record("A", every=max(1, round(50 / o.heat_speed)), **cell.settings(), torque=first, position=place, idle_A=idle,
             heat_speed=o.heat_speed, longest=o.minutes, rotor_inertia=heaviest(drive), limp_A=limp,
             known={x: known[x] for x in ("value", "error", "motor_C") if x in known})
    with s.armed():
        seen = rig.push(s, cell)
        same_place(s, place, seen["angle"], cell.lever, done)
        keeper = heat.Keeper(first)
        s.move(1.5, lambda t: torque(smooth(t, 0.0, first, 1.5)))
        s.mark("HOLD")
        look = Watch(s, keeper, o.heat_speed, o.minutes, per_amp, rig.doubt(cell.settings()), limp,
                     min((r["high"] for r in done.values()), default=math.inf))
        s.move(60.0 * o.minutes / o.heat_speed + 5.0, lambda t: torque(keeper.torque), until=look)
        s.mark("HOLD_END", look.end)
        s.log.every = 1
        # The gear's friction carries a part of the load, or adds to it. Once down and up again shows both sides
        sweep(s, cell, "PRESS", keeper.torque, keeper.torque / 1.5, 1, torque, top=True)
    question = ("It is over, and the motor is limp. Which amperes did you write down last, while it still pressed? 0 if you "
                "did not look.")
    for _ in range(2):
        amps = s.person.number(question, 0.0, 15.0)
        watts = s.board.status.bus_voltage * (amps - idle)
        wrong = heat.cannot_be(watts, kind, heat.rms(kind, per_amp) * keeper.torque / per_amp,
                               s.board.status.slots[0].temperature) if amps else ""
        if not wrong:
            break
        question = f"{wrong} That does not fit. Look at your note once more: which amperes? 0 if you are not sure."
    if wrong:
        s.person.tell("Then nobody uses these amperes. The torque does not need them.")
    elif amps:
        s.mark("SUPPLY", f"watts={watts:.3f}")
    s.person.tell(f"The motor shows {s.board.status.slots[0].temperature:.0f} °C, its plate "
                  f"{s.board.status.case_temperature[1]:.0f} °C. {AGAIN}")


def warm_ampere(run: Run, motor_C: float) -> dict:
    """What an ampere makes in the warm motor, without the friction of the gear: from the last press, and from what
    `torque-constant` found in the cold one. A gear that sticks and slips lets the load cell rise in steps, and then the
    press alone says too little. Warm magnets give less, but nobody knows how much in this motor."""
    press, known = amperes(run, "PRESS"), run.about["settings"]["known"]
    value, own = press["value"], press["own_error"]
    if "error" in known:
        less = heat.MAGNETS * (motor_C - known.get("motor_C", 25.0))
        cold, doubt = known["value"] * (1.0 - less), math.hypot(known["error"], known["value"] * less)
        apart = abs(value - cold) / math.hypot(own, doubt)
        weights = np.array([own ** -2, doubt ** -2])
        value = float(weights @ [value, cold] / weights.sum())
        own = max(1.0, apart) / math.sqrt(weights.sum())
    return press | {"value": value, "own_error": own,
                    "error": math.hypot(own, rig.doubt(run.about["settings"]) * value)}


def analyze(run: Run) -> dict:
    k = run.about["settings"]
    held, ended = run.marks("HOLD"), run.marks("HOLD_END")
    if not held or not ended:
        return {"good": False, "why": ["the motor stopped before the end"], "position": k["position"]}
    on = (run["t_us"] > held[-1][0]) & (run["t_us"] <= ended[-1][0])
    t = (run["t_us"][on] - held[-1][0]) / 60e6 * k["heat_speed"]
    motor, housing, plate, room = (run[c][on] for c in ("drive_temp_C", "case_C", "plate_C", "room_C"))
    late, before = t > t[-1] - 3.0, float(room[t < 2.0].mean())
    press = warm_ampere(run, float(motor[late].mean()))
    answer = heat.for_good(t, motor, room, np.abs(run["current_A"][on]) * press["value"])
    result = {"position": k["position"], "torque": float(np.abs(run["current_A"][on][late]).mean() * press["value"]),
              "friction": press["friction"], "motor_C": float(motor[late].mean()), "plate_C": float(plate[late].mean()),
              "room_C": float(room[late].mean()), "minutes": float(t[-1]), "ended": ended[-1][1],
              "current_A": float(np.abs(run["current_A"][on][late]).mean()), "torque_per_amp": press["value"],
              "lever_m": k["lever_m"]}
    result["rise_K"], result["air_climbed_K"] = result["motor_C"] - result["room_C"], result["room_C"] - before
    pushed = [dict(word.split("=") for word in d.split()) for _, d in run.marks("PUSH")]
    if pushed:
        result["angle_rad"] = float(pushed[-1]["angle"])
    why = []
    if result["minutes"] < LEAST:
        why.append(f"this was practice and does not count: the motor has pressed for {result['minutes']:.0f} minutes, and "
                   f"it takes at least {LEAST:.0f}")
    if problem := misplaced((float(housing[late].mean()), result["plate_C"], result["room_C"]), before):
        why.append(problem.rstrip("."))
    if press["left_out"] > LEFT_OUT or press["own_error"] > 0.08 * press["value"]:
        why.append("the points of the last press lie far off the line: something slips or touches. Look at the six screws "
                   "of the arm and at the two rod ends")
    if math.isnan(answer.torque) or answer.end_rise < 15.0:
        why.append(answer.why)
    if not math.isnan(answer.torque):
        limp = offset(k.get("limp_A", 0.0), result["current_A"])
        low, high = ends(run.about["drive"]["model"], answer, math.hypot(press["error"] / press["value"], limp),
                         max(result["air_climbed_K"], 0.0) / max(result["rise_K"], 1.0))
        result |= {"for_good": answer.torque, "error": high - answer.torque, "low": low, "high": high,
                   "measured_low": low + UNSEEN[run.about["drive"]["model"]] * answer.torque,       # `warm` compares with it
                   "limp_A": k.get("limp_A", 0.0) if limp else 0.0}
    supply = [float(d.split("=")[1]) for _, d in run.marks("SUPPLY")]
    if supply and supply[-1] > 1.0 and "for_good" in result:
        result |= ways_of_the_heat(supply[-1], result)
    return {"good": not why, "why": why} | result


def ways_of_the_heat(watts: float, r: dict) -> dict:
    """How well the heat gets from the winding to the plate and from there into the air. After half an hour the plate may
    still be getting warmer. Then the motor needs less from minute to minute to stay as warm as it is, and `for_good`
    tells how little in the end. Until then either all of the change goes into the plate, or none: two ends for each
    number, and the truth lies between them."""
    def heat_of(torque: float, motor_C: float) -> float:
        return torque ** 2 * (1.0 + heat.COPPER * (motor_C - 25.0))

    rise, inside = r["rise_K"], r["motor_C"] - r["plate_C"]
    at_the_end = min(rise / RISE * heat_of(r["for_good"], r["room_C"] + RISE) / heat_of(r["torque"], r["motor_C"]), 1.0)
    plate = [max(rise - x, 1.0) for x in (inside * at_the_end, inside)]                     # K above the room
    to_plate, to_air = [inside / watts, inside / watts / at_the_end], [watts * at_the_end / x for x in plate]
    # Two readings of the supply to 0.02 A, two sensors to 1 K, and the motor's own to 2
    return {"watts": watts, "winding_to_plate_K_per_W": sum(to_plate) / 2.0, "mount_to_air_W_per_K": sum(to_air) / 2.0,
            "winding_to_plate_error": abs(to_plate[1] - to_plate[0]) / 2.0
            + to_plate[1] * math.hypot(1.4 / watts, 2.2 / max(inside, 1.0)),
            "mount_to_air_error": abs(to_air[1] - to_air[0]) / 2.0 + to_air[1] * math.hypot(1.4 / watts, 1.4 / plate[1])}


def found(runs: list[Run], per_amp: float | None, calibrated: bool = False) -> dict[str, dict]:
    """{position: result} of the good runs. Where one was measured twice, the lower result counts. per_amp: N·m per
    ampere, as `torque-constant` says now. A run that believed in quite another number had the load line in the wrong
    hole, or a load cell with a wrong factor. All its torques are wrong. calibrated: only runs with a calibrated load cell.
    As soon as they cover all three positions, the others do not count any more."""
    if not calibrated and len(sure := found(runs, per_amp, True)) == len(POSITIONS):
        return sure
    best: dict[str, dict] = {}
    for run in runs:
        r, believed = run.result, believed_in(run)
        if (r.get("good") and "low" in r and r.get("position") in POSITIONS
                and (not calibrated or run.about["settings"].get("load_cell_calibrated"))
                and not (per_amp and believed and abs(believed / per_amp - 1.0) > OTHER)):
            r, place = r | {"sure": bool(run.about["settings"].get("load_cell_calibrated"))}, r["position"]
            if place not in best or r["for_good"] < best[place]["for_good"]:
                best[place] = r | {"times": best.get(place, {}).get("times", 0) + 1}
            else:
                best[place]["times"] += 1
    return {p: best[p] for p in POSITIONS if p in best}


def believed_in(run: Run) -> float | None:
    """N·m per ampere, as the calibration file said when the run began."""
    return (run.about["settings"].get("known") or {}).get("value")


def three_positions(result: dict, run: Run) -> dict:
    """The rotor's angle decides how unevenly the windings get warm. The weakest of three positions counts."""
    if not result["good"]:
        return result
    before = [r for r in older(run.folder.parent, "hold", [run.about.get("made_on")], run.about["drive"]["serial"])
              if r.folder != run.folder]
    all_of_them = found([*before, Run(run.folder, run.about, {}, [], result)], believed_in(run))
    missing = [p for p in POSITIONS if p not in all_of_them]
    worst = min(r["for_good"] for r in all_of_them.values())

    def least(end: str) -> float:       # An angle that nobody tried may be a little worse still
        return worst - math.hypot(worst - min(r.get(end, r["low"]) for r in all_of_them.values()), UNEVEN * worst)

    low, high = least("low"), min(r["high"] for r in all_of_them.values())
    kind, inertia = run.about["drive"]["model"], run.about["settings"]["rotor_inertia"]
    lowest = all(high < rows[-2][0] for _, rows in of_both(kind, inertia))
    more = {"twice": all_of_them[result["position"]]["times"] > 1,
            "unsure": [p for p, r in all_of_them.items() if not r["sure"]]}
    return result | more | {
        "positions": {p: {k: r[k] for k in ("for_good", "low", "high")} for p, r in all_of_them.items()},
        "missing": missing, "worst_for_good": worst, "worst_low": low, "worst_high": high,
        "worst_measured_low": least("measured_low"),
        "verdict": verdict(kind, low, high, inertia) if not missing or lowest else []}


def up_to_date(r: dict, drive: dict) -> dict:
    """The verdict in the column of the rotor that `inertia` has found since then. drive: what the file knows now."""
    if not r.get("verdict"):
        return r
    return r | {"verdict": verdict(drive["model"], r["worst_low"], r["worst_high"], heaviest(drive))}


def say(r: dict) -> list[str]:
    if "for_good" not in r:
        return ["No result."]
    lines = [f"After {r['minutes']:.0f} minutes it pressed with {r['torque']:.2f} N·m, without the friction of its gear. "
             f"Motor {r['motor_C']:.0f} °C, plate {r['plate_C']:.0f} °C, room {r['room_C']:.1f} °C: {r['rise_K']:.0f} K "
             "warmer than the room.",
             f"With {heat.RISE:g} K it holds {r['for_good']:.2f} N·m for good in this position ({r['position']}), between "
             f"{r['low']:.2f} and {r['high']:.2f}.",
             f"The friction in the gear is {r['friction']:.2f} N·m. It would hide so much if one pressed from below only."]
    if r.get("limp_A"):
        lines.append(f"The motor told {r['limp_A']:+.2f} A while it was limp. Nobody knows whether its amperes are wrong by "
                     "as much while it works. So that is in the error.")
    if r.get("ended") == "time is over":
        lines.append("It ended because the time was over. A limit of the table still lies inside the error.")
    if "watts" in r:
        lines.append(f"{r['watts']:.0f} W became heat: {r['winding_to_plate_K_per_W']:.2f} ± "
                     f"{r['winding_to_plate_error']:.2f} K/W from the winding to the plate, "
                     f"{r['mount_to_air_W_per_K']:.2f} ± {r['mount_to_air_error']:.2f} W/K from the plate to the air.")
    if r.get("twice"):
        lines.append(f"`{r['position']}` was measured more than once. The lowest result counts: "
                     f"{r['positions'][r['position']]['for_good']:.2f} N·m.")
    if (unsure := r.get("unsure")) and len(unsure) < len(r["positions"]):
        lines.append("Nobody had calibrated the load cell yet for " + " and ".join(f"`{p}`" for p in unsure) + ". Take "
                     + ("it" if len(unsure) == 1 else "them") + " once more. Then only the runs with a calibration count.")
    if r.get("missing"):
        lines.append("Still to do: " + " and ".join(f"`{p}`, the rod end {POSITIONS[p]}" for p in r["missing"]) + ".")
    if "worst_for_good" in r and (not r["missing"] or r["verdict"]):
        lines += [f"The weakest position counts: {r['worst_for_good']:.2f} N·m for good, between {r['worst_low']:.2f} and "
                  f"{r['worst_high']:.2f}.", *r["verdict"]]
        if r["missing"]:
            lines.append("The other positions can only make it less.")
    return lines


def keep(book: Book, run: Run, r: dict) -> None:
    book.note(run.about["drive"]["serial"], "hold", {
        "for_good": r["worst_for_good"], "low": r["worst_low"], "high": r["worst_high"],
        "measured_low": r["worst_measured_low"],
        "positions": {place: x["for_good"] for place, x in r["positions"].items()}}, run.folder)
