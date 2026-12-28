# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""first-braking, inertia and speed: the tests that let the motor run fast, bare and with the disc."""

from __future__ import annotations

import math

import numpy as np

from . import heat, rig
from . import link_messages as msg
from .board import HAND_IN, Stopped, Trouble
from .book import NEEDED, RESULTS, Book, Grave, today
from .log import Run
from .person import between
from .robot import DRIVES, RIG
from .session import RPM, Session, limits, speed, torque

BRAKE = 2.0                 # N·m. Harder braking burns more in the windings and hides a dead clamp at first
SPEED_UP = 5.0              # N·m. The gear of an X6 alone may eat 2 of them
MOST_RISE = 3.0             # V. A clamp that works stays below that. See electrical/rig/README.md, the first braking
TOO_MUCH = MOST_RISE + 1.0  # V, the same for hard braking
# What the box that feeds the motor does with the energy. capacitor: F on its bus at most, with the motor's own. The
# clamp of the rig has 0.8 mF (not measured), the leg's box 4.7 mF more. proof: times MOST_RISE that the bus would have to
# rise without a clamp, before we say that it works. alone: V that it may rise when the red button has cut the supply
BOXES = {"rig": {"capacitor": 0.0012, "proof": 3.0, "alone": MOST_RISE},
         "leg": {"capacitor": 0.0055, "proof": 2.0, "alone": 2.0}}
AGREE = 0.05                # share by which the torque from the disc may differ from the one by `torque-constant`
SCALE = 0.02                # share by which the disc's weight may differ from what its thickness says
CREEP = 0.8                 # rad/s. Below this the motor is stopped by its own speed loop
DEAD = ("THE CLAMP DOES NOT BURN THE ENERGY. Do not let this motor run faster. Check the clamp: F1 to F4 in chapter 5 "
        "of docs/guide, for the box of the leg F3 in chapter 12. A dead clamp can destroy the motor.")


def need_full(s: Session) -> None:
    """The board gives a motor its full torque and speed only when it knows all its numbers. Which one is missing?"""
    if s.full:
        return
    if waits := [t for t in s.book.troubles(s.serial, still_open=True) if t["run"] not in s.book.answered]:
        raise Trouble(f"The board still holds this motor to 20 rpm, because a trouble is open, from {waits[0]['run']}: "
                      f"{waits[0]['said']}. First: python -m trike_bench {waits[0]['test']}")
    open_tests = []
    for command in (RESULTS[what] for what in NEEDED if what not in s.motor):
        tries = [r for r in s.older(command, s.serial) if not r.result.get("good", True)]
        if tries:
            day, clock = tries[-1].folder.name.split("_")[:2]
            open_tests.append(f"`{command}` was taken on {day} at {clock[:2]}:{clock[2:4]} and not accepted, because "
                              + "; ".join(tries[-1].result.get("why") or ["it did not come to its end"]))
        else:
            open_tests.append(f"`{command}` has not been done yet")
    if not open_tests:
        raise Trouble(f"The board holds this motor to {limits(s.motor, True)[0]:g} N·m and 20 rpm, because it does not "
                      f"know the name that it tells: {s.motor.get('name') or 'none'}. That is no fault of the motor. The "
                      "name has to go into firmware/core/src/rmd.cpp. Send us what `python -m trike_bench find` shows.")
    raise Trouble("The board still holds this motor to 20 rpm, because it does not know all its numbers.\n"
                  + ".\n".join(open_tests) + ".\nThe order in setup A is: torque-constant, scaling, torque-constant.")


def velocity(s: Session) -> float:
    return s.board.status.slots[0].velocity


def spin(s: Session, rpm: float, seconds: float, most: float = SPEED_UP) -> None:
    """Up to this speed with at most this torque, and stays there."""
    s.move(seconds, lambda t: speed(rpm * RPM, most))


def brake(s: Session, value: float, name: str, **settings) -> None:
    """Brakes with this torque down to a creep, and stops."""
    way = math.copysign(1.0, velocity(s))
    # Every 2 ms, because a light rotor changes its speed by 4 rpm in that time
    rig.piece(s, name, 6.0, lambda t: torque(-way * value) if way * velocity(s) > CREEP else speed(0.0, value),
              until=lambda: way * velocity(s) < CREEP, every=0.0, torque=value, **settings)
    s.move(0.5, lambda t: speed(0.0, value))


class Peak:
    """The highest bus voltage, and the hardest braking while the motor still turned. Two readings in a row, so that one
    wrong one does not count."""

    def __init__(self, s: Session) -> None:
        self.board, self.last, self.volts, self.before, self.torque = s.board, 0.0, 0.0, 0.0, 0.0
        self.board.listeners.append(self)

    def __call__(self, status: msg.Status, _: int) -> None:
        self.volts = max(self.volts, min(self.last, status.bus_voltage))
        self.last = status.bus_voltage
        way, motor = math.copysign(1.0, status.slots[0].velocity), status.slots[0]
        braking = -way * motor.torque if abs(motor.velocity) > 2.0 * CREEP else 0.0
        self.torque = max(self.torque, min(self.before, braking))
        self.before = braking

    def close(self) -> None:
        self.board.listeners.remove(self)


# --- first-braking ----------------------------------------------------------------------------------------------------

def braking_options(parser) -> None:
    parser.add_argument("--button", action="store_true", help="the second row: you press the red button at each speed")
    parser.add_argument("--to", type=between(5, 200), help="rpm of the last step, for a first try. Only a row up to the "
                        "motor's limit proves that the clamp works")
    parser.add_argument("--box", choices=list(BOXES), default="rig", help="which box feeds the motor (rig). The one of "
                        "the leg has much larger capacitors")


def steps(top: float) -> list[float]:
    """5 rpm and each time a quarter faster."""
    found, rpm = [], 5.0
    while rpm < top / 1.02:
        found.append(rpm)
        rpm *= 1.25
    return [*found, top]


def rest_voltage(s: Session) -> float:
    values: list[float] = []
    listen = lambda status, _: values.append(status.bus_voltage)      # noqa: E731
    s.board.listeners.append(listen)
    s.board.run(0.5)
    s.board.listeners.remove(listen)
    return float(np.mean(values))


def measure_braking(s: Session, o) -> None:
    setup = rig.begin(s, "free", "B")
    need_full(s)
    last, box = 0.98 * limits(s.motor, True)[1] / RPM, BOXES[o.box]
    top, most = min(o.to or 1e9, last), box["alone"] if o.button else MOST_RISE
    rows = steps(top)
    s.person.confirm(f"The motor turns with 5 rpm and brakes with {BRAKE:g} N·m, then each time a quarter faster, up "
                     f"to {top:.0f} rpm, {len(rows)} times. " + (
                         "This time YOU stop it, each time with the red button." if o.button else
                         "The bus voltage shows whether the clamp burns what the motor gives back. The program stops "
                         f"when it rises by more than {most:g} V."))
    s.record(setup, button=bool(o.button), brake_torque=BRAKE, most_rise=most, last_rpm=last, box=o.box,
             capacitor=box["capacitor"], proof=box["proof"])
    rig.feel(s, setup)
    for rpm in rows:
        rest = rest_voltage(s)
        rise = press_button(s, rpm, rest) if o.button else brake_from(s, rpm, rest)
        s.mark("STEP", f"rpm={rpm:.2f} rest={rest:.3f} rise={rise:.3f}")
        s.person.tell(f"{rpm:5.1f} rpm: {rest:.1f} V at rest, {rise:+.1f} V while braking")
        if rise > most:
            s.person.tell(f"STOP. {DEAD}")
            return
        if o.button and rpm != rows[-1]:
            s.recover()


def still_alive(s: Session, top: float) -> None:
    """A clamp may have died since its first braking, or somebody has built another one in. So every test that makes the
    motor fast begins with gentle stops, each from a higher speed, and ends as soon as the bus rises too far."""
    for rpm in steps(top)[3:]:
        rest = rest_voltage(s)
        rise = brake_from(s, rpm, rest)
        s.mark("ALIVE", f"rpm={rpm:.2f} rest={rest:.3f} rise={rise:.3f}")
        if rise > MOST_RISE:
            text = f"t {rpm:.0f} rpm the bus rose by {rise:.1f} V"
            raise Grave(f"A{text}. {DEAD}", f"a{text}: the clamp did not burn what the motor gave back", "first-braking")


def need_clamp(s: Session, disc_on: bool = True) -> None:
    """A clamp that was dead once stops every fast test until somebody has said what was changed. With the disc a motor
    gives back enough to destroy itself. So there both rows of `first-braking` have to be good, since the last trouble,
    without the red button and with it: a clamp may work only as long as the supply is on. Of each row the newest one
    on this rig counts, whatever motor made it and whatever came out. And this motor needs a good one of its own."""
    clamp = [t for t in s.book.troubles() if t["test"] == "first-braking"]
    if clamp and not clamp[-1].get("closed"):
        raise Trouble(f"In {clamp[-1]['run']} this went wrong: {clamp[-1]['said']}. No fast test before the clamp is "
                      "repaired and has shown it: python -m trike_bench first-braking")
    done = [r for r in s.older("first-braking") if r.about["setup"] == "B" and r.about["settings"].get("box") != "leg"
            and r.folder.name > (clamp[-1]["run"] if clamp else "")]
    for button in (False, True) if disc_on else ():
        command = "python -m trike_bench first-braking" + " --button" * button
        row = [r for r in done if bool(r.about["settings"].get("button")) == button]
        last = row[-1] if row else None
        if last and not last.result["good"]:
            raise Trouble(f"The last first braking with the disc{' and the red button' if button else ''}, on "
                          f"{last.about['date'][:10]} with motor {last.about['drive']['serial']}, was not good: "
                          f"{'; '.join(last.result['why'])}. Put right what it names, then take it again: {command}")
        if not any(r.about["drive"]["serial"] == s.serial and r.result.get("clamp", "").startswith("works") for r in row):
            raise Trouble(f"First the first braking with the disc and this motor, up to its last speed: {command}. This "
                          "test brakes hard and often, and with a dead clamp that destroys the motor.")


def brake_from(s: Session, rpm: float, rest: float) -> float:
    with s.armed():
        spin(s, rpm, 1.5)
        peak = Peak(s)
        brake(s, BRAKE, "BRAKE", rpm=rpm)
        s.move(0.3, lambda t: speed(0.0, BRAKE))
        peak.close()
    return peak.volts - rest


def press_button(s: Session, rpm: float, rest: float) -> float:
    board, peak = s.board, Peak(s)
    try:
        with s.armed():
            spin(s, rpm, 1.5)
            s.person.tell(f"The motor turns with {rpm:.0f} rpm. PRESS THE RED BUTTON.")
            if s.move(120.0, lambda t: speed(rpm * RPM, BRAKE), until=lambda: board.sees(msg.Input.STOP_REQUESTED)):
                raise Stopped
            raise Trouble("Nobody pressed the button for two minutes.")
    except Stopped:
        s.goes_dark()
        board.run(0.5)
    finally:
        peak.close()
    return peak.volts - rest


def analyze_braking(run: Run) -> dict:
    rows = [{k: float(v) for k, v in (word.split("=") for word in details.split())}
            for _, details in run.marks("STEP")]
    if not rows:
        raise Trouble(f"{run.folder} is not complete. Take the test again.")
    k, disc_on = BOXES["rig"] | run.about["settings"], run.about["setup"] == "B"
    model, known = run.about["drive"]["model"], run.about.get("known", {}).get("dut", {})
    to_rms = heat.rms(model, known.get("torque_per_amp") or DRIVES[model]["torque_per_phase_arms"])
    for row, (_, d) in zip(rows, rig.parts(run, "BRAKE")):
        burned = heat.burned(model, to_rms * d["current_A"], np.nan_to_num(d["drive_temp_C"], nan=25.0))
        row["without_clamp"] = without_clamp(d, burned, row["rest"], k["capacitor"])
    most, would = max(r["rise"] for r in rows), max(r.get("without_clamp", 0.0) for r in rows)
    # Only the disc gives back so much that nobody can mistake a dead clamp for one that works. With the red button the
    # brake is short, and only the last speeds show it
    enough = rows[-1]["rpm"] > 0.97 * k.get("last_rpm", 0.0) if k["button"] is True else would > k["proof"] * MOST_RISE
    clamp = ("dead" if most > k["most_rise"] else "not needed yet" if not (disc_on and enough) else
             "works alone" if k["button"] is True else "works")
    dead = f"at {rows[-1]['rpm']:.0f} rpm the bus rose by {most:.1f} V: the clamp did not burn what the motor gave back"
    return {"good": clamp != "dead", "why": [dead] if clamp == "dead" else [], "button": k["button"],
            "setup": run.about["setup"], "steps": rows, "highest_rise_V": most, "without_clamp_V": would, "clamp": clamp,
            "trouble": dead if clamp == "dead" else "", "to_rpm": rows[-1]["rpm"]}


def without_clamp(d: dict, burned: np.ndarray, rest: float, capacitor: float) -> float:
    """V by which this braking would have lifted the bus, had nothing burned the energy: what the motor took out of the
    motion, less what its windings burned (W)."""
    given = -d["torque_drive_Nm"] * d["actual_speed_rad_s"] - burned
    joule = float(np.sum(np.maximum(given[1:], 0.0) * np.diff(d["t"])))
    return math.sqrt(rest ** 2 + 2.0 * joule / capacitor) - rest


def say_braking(r: dict) -> list[str]:
    rose, disc_on = f"rose by {r['highest_rise_V']:.1f} V at most", r["setup"] == "B"
    alone = "Without the supply the bus " if r["button"] is True else "The bus "
    first = f"{alone}{rose}, up to {r['to_rpm']:.0f} rpm."
    if r["clamp"] == "dead":
        return [first, DEAD]
    if r["clamp"] == "works alone":
        return [f"{first[:-1]}: the clamp also works alone."]
    if r["clamp"] == "works":
        return [first, f"The clamp works: without it the bus would have risen by {r['without_clamp_V']:.0f} V "
                "(calculated).", "Now the same row with the red button: add --button."]
    if disc_on:
        return [first, "The motor gave back too little to prove that the clamp works. Take the row up to its last speed, "
                "without --to."]
    return [first, "The clamp has not been needed yet. With the disc this row comes once more, and asks much more of it."]


# --- inertia ----------------------------------------------------------------------------------------------------------

TURN_AT = 60.0 * RPM        # there the torque turns round
USE = (5.0 * RPM, 50.0 * RPM)
SETTLE = 0.020              # s after each turn that nobody uses: delays and filters in the drive
STICKS = 1.9                # times its friction that a gear may hold at rest: 1.5, and 1.25 one way. Assumed
RING = 0.00032              # kg·m², ring, screws and small holes of the disc (cad/rig/README.md)
RUBS_FASTER = 0.05          # A for each rad/s, by which friction may grow with the speed. Virtual motors: 0.01 to 0.06


def inertia_options(parser) -> None:
    parser.add_argument("--torque", type=between(0.5, RIG["most_jump"]["X4"]), action="append", help="N·m, once or "
                        "more. Without it the program chooses two that suit the rotor")


def disc(s: Session) -> dict:
    """What the person measured on the steel disc. It is kept only when the test has shown that it is right. Every torque
    rests on the scale that weighed the weights for `load-cell`, and nothing else on the rig would notice that it is wrong.
    So its thickness says what the disc has to weigh."""
    known, plan = s.book.content.get("disc"), RIG["sheet"]["metric"]["disc"]
    if known and "thick_mm" in known and s.person.yes(
            f"Is it still the disc of {known['mass']:g} kg, {known['outside_mm']:g} mm wide and "
            f"{known['thick_mm']:g} mm thick?"):
        return known
    s.person.tell("Now the four numbers of the disc, from your note of before it went on the rig. No note? "
                  f"{HAND_IN} Then take it off and measure it.")
    while True:
        known = {"mass": s.person.number("What does the steel disc weigh, in kg? Weigh it without the ring, on the scale "
                                         "that weighed the weights for `load-cell`.", 1.0, 8.0),
                 "outside_mm": s.person.number("How many mm is it wide? Measure it twice, crosswise.", 200.0, 400.0),
                 "hole_mm": s.person.number("How wide is the hole in its middle, in mm?", 0.0, 60.0),
                 "thick_mm": s.person.number("How many mm is it thick? Measure it with the calipers at four places, about "
                                             "20 mm inside the rim, and type their mean.", 2.0, 15.0), "date": today()}
        right = plan["kg_per_mm"] * known["thick_mm"] * (known["outside_mm"] / plan["outer_diameter"] / 1000.0) ** 2
        off = known["mass"] / right - 1.0
        differ = (f"Steel that wide and {known['thick_mm']:g} mm thick weighs {right:.2f} kg. Your scale says "
                  f"{known['mass']:g} kg, {100.0 * off:+.1f} %.")
        if abs(off) <= SCALE:
            s.person.tell(f"{differ} That fits: up to {100.0 * SCALE:g} % may lie between them.")
            return known
        if not s.person.yes(f"{differ} Up to {100.0 * SCALE:g} % may lie between them. Is there a slip in one of the four "
                            "numbers, or the ring still on the disc? Then the questions come once more."):
            raise Trouble("Then the scale is wrong, and with it every torque, because it weighed the weights for "
                          "`load-cell`. Weigh the disc on another scale. If that one fits, weigh the three weights on it, "
                          "too, and do python -m trike_bench load-cell again, then `torque-constant`, `scaling`, "
                          "`torque-constant` and `hold`. If one of them CONTRADICTS WHAT IS KNOWN, do it once more and "
                          "tell it: another scale. Nothing was kept.")


def feels_like(known: dict) -> float:
    """kg·m² of the disc with its ring and screws."""
    return known["mass"] * (known["outside_mm"] ** 2 + known["hole_mm"] ** 2) * 1e-6 / 8.0 + RING


def swing(s: Session, value: float, turns: int) -> None:
    """Up to +60 rpm and down to -60 rpm with the same torque, again and again."""
    state = {"way": 1.0, "turns": 0}

    def target(t: float) -> msg.SlotCommand:
        if state["way"] * velocity(s) > TURN_AT:
            state["way"], state["turns"] = -state["way"], state["turns"] + 1
        return torque(state["way"] * value)

    if not rig.piece(s, "SWING", 60.0, target, until=lambda: state["turns"] >= turns, every=0.0, torque=value):
        most = RIG["most_jump"]["X4"]
        raise Trouble(f"With {value:g} N·m the motor does not come to 60 rpm. Does something touch the face plate, or "
                      "is something else on it? If not, its gear only rubs more than others. Then give it more: "
                      f"--torque {min(value + 1.5, most - 1.5):.1f} --torque {min(1.5 * value + 2.0, most):.1f}")
    brake(s, BRAKE, "BRAKE")


def measure_inertia(s: Session, o) -> None:
    setup = rig.stands(s, "free", "B")
    need_clamp(s, setup == "B")
    known = disc(s) if setup == "B" else None       # before the power comes: who has no note measures it now
    s.power([0])
    s.drive_on_rig()
    need_full(s)
    kind = rig.model(s)
    added = feels_like(known) if known else 0.0
    before = s.older("inertia", s.serial)
    chosen = o.torque or next(([p["torque"] for p in r.result["parts"]] for r in reversed(before)
                               if setup == "B" and r.about["setup"] == "free" and r.result.get("good")), None)
    # Less would leave a gear standing that sticks, or never bring it to 60 rpm
    least = STICKS * s.motor["torque_per_amp"].get("friction", 0.0) + 0.3
    heavy = [round(x * max(3.0, least), 1) for x in (1.0, 1.5)]
    s.person.confirm("First some gentle stops, each from a higher speed, up to 60 rpm: does the clamp burn what the motor "
                     "gives back? Then the motor swings " + ("the disc" if setup == "B" else "the bare face plate") +
                     f" to and fro, up to 60 rpm each way, twelve times with each of two torques (1 to "
                     f"{max(chosen or heavy):g} N·m).")
    # Its share of the face plate and spacers, which are not on the robot. The virtual motor has none.
    plate = 0.0 if s.board.virtual else RIG["sheet"]["metric"]["added_inertia"][f"adapter_{kind}"]
    s.record(setup, added_inertia=added, disc=known, face_plate_inertia=plate, turn_at_rpm=60.0,
             torque_per_amp=s.book.drive(s.serial)["torque_per_amp"]["value"])
    rig.feel(s, setup)
    still_alive(s, TURN_AT / RPM)
    with s.armed():
        if not chosen:
            chosen = heavy
            if kind == "X4":            # is its rotor a light one, which 3 N·m would throw about?
                begin, light = s.board.port.now(), [round(x * max(1.2, least), 1) for x in (1.4, 1.0)]
                s.move(3.0, lambda t: torque(light[0]), until=lambda: velocity(s) > 0.8 * TURN_AT, every=0.0)
                chosen = heavy if s.board.port.now() - begin > 0.2 else light
                brake(s, BRAKE, "BRAKE")
        for value in chosen:
            swing(s, value, 12)
            s.move(1.0, lambda t: speed(0.0, BRAKE))


def trend(t: np.ndarray, v: np.ndarray, use: np.ndarray, low: float, high: float) -> tuple[float, np.ndarray] | None:
    """rad/s², and the readings that count, between two speeds. After each turn the disc shakes in the gear's play, and
    the readings swing around the trend. So the trend says which of them lie between both speeds, not they themselves,
    and the first and the last count least."""
    part = use & (v > low) & (v < high)
    for _ in range(4):
        if part.sum() < 5 or np.ptp(v[part]) < 10.0 * RPM:
            return None
        x = t[part]
        soft = np.sin(np.pi * (x - x[0] + 0.001) / (x[-1] - x[0] + 0.002))
        slope, start = np.polyfit(x, v[part], 1, w=soft)
        if slope <= 0.0:
            return None
        found, part = part, use & (t >= (low - start) / slope) & (t <= (high - start) / slope)
    return float(slope), found


def swings(d: dict, value: float) -> list[tuple[float, float, float, float, float]]:
    """Every piece in which the motor speeds up (1) or is braked (-1) with the same torque: (which of the two, which way
    it turns, A, rad/s in the middle, rad/s²)."""
    way = np.sign(d["cmd_torque_Nm"])
    turns = np.flatnonzero(np.diff(way)) + 1
    pieces = []
    for a, b in zip(np.r_[0, turns], np.r_[turns, len(way)]):
        t, v = d["t"][a:b] - d["t"][a], d["actual_speed_rad_s"][a:b] * way[a]
        # The board gives less along the motion near its speed limit. Only the full torque counts.
        whole = (t > SETTLE) & (np.abs(d["cmd_torque_Nm"][a:b]) > 0.99 * value)
        for side, low, high in ((1.0, *USE), (-1.0, -USE[1], -USE[0])):
            if (read := trend(t, v, whole, low, high)):
                pieces.append((side, side * way[a], float(np.abs(d["current_A"][a:b][read[1]]).mean()),
                               float(np.abs(v[read[1]]).mean()), read[0]))
    return pieces


def without_friction(parts: list[dict]) -> dict | None:
    """rad/s² for each ampere, if nothing rubbed. Friction slows down who speeds up and helps who brakes. It may differ
    between both ways and grow with the speed. A light rotor in a gear that rubs stops before anybody can read how fast
    it brakes. But it speeds up long enough, and two torques show the same. Returns nothing if there is too little."""
    side, way, amps, speed, change = np.array([x for p in parts for x in p["swings"]]).T
    which = np.array([k for k, p in enumerate(parts) for _ in p["swings"]])
    up = [amps[(which == k) & (side > 0)] for k in range(len(parts))]
    if min(len(x) for x in up) < 5 or (side < 0).sum() < 5 and max(map(np.mean, up)) < 1.2 * min(map(np.mean, up)):
        return None
    table = np.column_stack([amps, -side, -side * way, -side * speed])
    rough = float((change / amps).mean())
    believed = np.diag([0.0, 1e-9, 1e-9, (RUBS_FASTER * rough) ** -2])     # friction that grows more is not a gear's
    good, sigma = np.ones(len(change), bool), 0.05 * rough * amps.mean()
    for _ in range(10):
        spread = np.linalg.inv(table[good].T @ table[good] / sigma ** 2 + believed)
        solution = spread @ (table[good].T @ change[good] / sigma ** 2)
        rest = change - table @ solution
        good = np.abs(rest) < max(4.4 * np.median(np.abs(rest)), 1e-6)      # three times a bell curve
        sigma = max(float(rest[good].std()), 2e-3 * rough * amps.mean())
    each = [float(rest[good & (which == k)].mean()) if (good & (which == k)).any() else 0.0 for k in range(len(parts))]
    return {"each": float(solution[0]), "error": 2.0 * math.sqrt(spread[0, 0]), "left": each,
            "friction": float(solution[1] + solution[3] * speed.mean())}


def analyze_inertia(run: Run) -> dict:
    k, why, rows = run.about["settings"], [], []
    parts = [{"torque": settings["torque"], "swings": swings(d, settings["torque"]),
              "motor_C": float(np.nanmean(d["drive_temp_C"]))} for settings, d in rig.parts(run, "SWING")]
    fit = without_friction(parts) if parts and all(p["swings"] for p in parts) else None
    if not fit:
        why.append("too few swings could be read with " + " and ".join(f"{p['torque']:g}" for p in parts) + " N·m. "
                   "Take two torques, one half as large again as the other, and both smaller: --torque, twice")
    for x, left in zip(parts, fit["left"] if fit else []):
        amps = float(np.mean([a for _, _, a, _, _ in x["swings"]]))
        push, change = amps * k["torque_per_amp"], fit["each"] * amps + left
        rows.append({"torque": x["torque"], "acceleration": change, "error": fit["error"] / fit["each"],
                     "current_A": amps, "motor_torque": push, "friction": fit["friction"] * push / change,
                     "inertia_with_everything": push / change, "motor_C": x["motor_C"]})
    result = {"setup": run.about["setup"], "parts": rows, "good": not why, "why": why}
    if rows:
        whole = float(np.mean([r["inertia_with_everything"] for r in rows]))
        result["rotor"] = whole - k["added_inertia"] - k["face_plate_inertia"]
    return result


def with_the_disc(result: dict, runs: list[Run]) -> dict:
    """Bare plate and disc together give the inertia without knowing the torque, and the torque as a check."""
    if not result["good"]:
        return result
    this = "B" if result["setup"] == "B" else "free"
    others = [r for r in runs if r.result.get("good") and r.about["setup"] != this]
    if not others:
        return result
    other = others[-1]
    bare, loaded = (other.result, result) if this == "B" else (result, other.result)
    added = next(r for r in runs if (r.about["setup"] == "B")
                 and r.result.get("parts") == loaded["parts"]).about["settings"]
    rows, pairs = [], []
    for light in bare["parts"]:
        slow = min(loaded["parts"], key=lambda p: abs(p["torque"] - light["torque"]))
        a1, a2 = light["acceleration"], slow["acceleration"] * light["current_A"] / slow["current_A"]
        pairs.append((a1, a2, light["error"], slow["error"]))
        rows.append({"torque": light["torque"], "inertia": added["added_inertia"] * a2 / (a1 - a2),
                     "motor_torque": added["added_inertia"] * a1 * a2 / (a1 - a2),
                     "torque_by_ampere": light["motor_torque"],
                     "warmer_by": abs(light["motor_C"] - slow["motor_C"])})
    plate = added["face_plate_inertia"]
    values = [r["inertia"] - plate for r in rows]
    agree = max((r["motor_torque"] / r["torque_by_ampere"] for r in rows), key=lambda x: abs(math.log(x)))
    # The heavier the rotor, the less the disc changes, and the more an error of both accelerations counts
    accelerations_off = max(a / (a - b) * math.hypot(x, y) for a, b, x, y in pairs)
    value = float(np.mean(values))
    result = result | {"other_run": other.folder.name, "pairs": rows, "rotor": value,
                       "rotor_error": 0.5 * float(np.ptp(values)) + value * math.hypot(0.03, accelerations_off),
                       "torques_differ_percent": 100.0 * (agree - 1.0)}
    if abs(agree - 1.0) > AGREE + accelerations_off:
        disc_now = added.get("disc") or {}
        hole = ("The factor fits a load line that hung in the other hole during `torque-constant`: look there first. "
                if 0.62 < agree < 0.76 or 1.31 < agree < 1.61 else "")
        result |= {"good": False, "why": [
            f"the torque that follows from the disc is {agree:.2f} times the one by `torque-constant`. Up to "
            f"{100 * AGREE:.0f} % apart would be fine. {hole}Look at the disc: does it weigh {disc_now.get('mass', 0):g} "
            f"kg and is it {disc_now.get('outside_mm', 0):g} mm wide? Then take `torque-constant` once more, and look in "
            "which hole the load line hangs"]}
    return result


def say_inertia(r: dict) -> list[str]:
    if "rotor" not in r:
        return ["No result."]
    limit, most = RIG["needed"]["light_rotor"]["inertia"], r["rotor"] + r.get("rotor_error", 0.0)
    lines = [f"With {p['torque']:g} N·m the speed changes by {p['acceleration']:.1f} rad/s². Friction: "
             f"{p['friction']:.2f} N·m." for p in r["parts"]]
    if "pairs" not in r:
        return [*lines, f"From the torque per ampere, the rotor feels like {r['rotor']:.4f} kg·m² at the output. Now "
                "the same with " + ("the disc" if r["setup"] == "free" else "the bare face plate") + ". Both together "
                "are the result."]
    lines.append(f"The rotor feels like {r['rotor']:.4f} kg·m² at the output, give or take {r['rotor_error']:.4f}. The "
                 f"torque that follows differs by {r['torques_differ_percent']:+.1f} % from the one by torque-constant. "
                 f"Up to {100 * AGREE:.0f} % is fine.")
    lines.append("In the table of decisions this is a " + ("HEAVY" if rig.heavy(most) else "LIGHT") + " rotor "
                 f"(limit: {limit} kg·m²)." + (" The limit lies inside the error, and then the table for the heavy rotor "
                                              "counts." if r["rotor"] <= limit < most else ""))
    return lines


def keep_inertia(book: Book, run: Run, r: dict) -> None:
    if "pairs" in r:
        book.note(run.about["drive"]["serial"], "rotor_inertia", {"value": r["rotor"], "error": r["rotor_error"]},
                  run.folder)
        if run.about["settings"].get("disc"):
            book.content["disc"] = run.about["settings"]["disc"]


# --- speed ------------------------------------------------------------------------------------------------------------

def speed_options(parser) -> None:
    parser.add_argument("--to", type=between(20, 200), help="rpm of the last step. Without it, the maker's limit")
    parser.add_argument("--brake", type=between(3, 50), help="N·m of the hardest braking. Without it, 80 %% of the "
                        "rig's limit")


def measure_speed(s: Session, o) -> None:
    rig.begin(s, "B")
    need_full(s)
    most, fastest = limits(s.motor, True)
    limit = fastest / RPM
    top = o.to or 0.98 * limit
    if top > limit:
        raise Trouble(f"An {rig.model(s)} may turn with {limit:g} rpm at most. Nothing in this robot needs more.")
    need_clamp(s)
    hardest = min(o.brake or 0.8 * most, most)
    plan = [r for r in (20.0, 40.0, 60.0) if r < 0.9 * top] + [top]
    brakes = [b for b in (3.0, 5.0, 8.0, 12.0, 17.0, 23.0, 30.0) if b < hardest] + [hardest]
    rotor = s.motor.get("rotor_inertia", {}).get("value") or RIG["needed"]["heavy_rotor"]["inertia"]
    energy = 0.5 * (RIG["sheet"]["metric"]["added_inertia"]["disc_with_ring_and_screws"] + rotor) * (top * RPM) ** 2
    s.person.confirm("First some gentle stops, each from a higher speed: does the clamp burn what the motor gives back? "
                     f"Then the disc turns with up to {top:.0f} rpm, three seconds at each of {len(plan)} speeds, and "
                     f"brakes harder and harder, up to {hardest:.0f} N·m.\nRotor and disc then hold {energy:.0f} J: "
                     "enough to break a finger. Press the red button at the first strange noise.")
    s.record("B", to=top, hardest=hardest)
    rig.feel(s, "B")
    still_alive(s, top)
    with s.armed():
        rest = rest_voltage(s)
        for rpm in plan:
            for way in (1.0, -1.0):
                spin(s, way * rpm, 1.5)
                rig.piece(s, "SPEED", 3.0, lambda t, v=way * rpm: speed(v * RPM, SPEED_UP), wanted=way * rpm)
                brake(s, BRAKE, "SLOW_DOWN", rpm=rpm)
        for value in brakes:
            spin(s, top, 2.5)
            peak = Peak(s)
            brake(s, value, "BRAKE", rpm=top)
            peak.close()
            s.mark("STEP", f"torque={value:g} reached={peak.torque:.2f} rise={peak.volts - rest:.3f}")
            s.person.tell(braked({"torque": value, "reached": peak.torque, "rise": peak.volts - rest}) + ".")
            if peak.volts - rest > TOO_MUCH:
                s.person.tell("That is too much for the clamp. No harder braking.")
                break
            if peak.torque < 0.7 * value:
                s.person.tell("It stands still before the torque has grown that far. It cannot brake harder.")
                break


def braked(b: dict) -> str:
    return f"Braked with {b['reached']:.0f} N·m ({b['torque']:g} asked for): the bus rose by {b['rise']:.1f} V"


def analyze_speed(run: Run) -> dict:
    rows = [{"wanted_rpm": k["wanted"], "rpm": float(d["actual_speed_rad_s"].mean() / RPM),
             "ripple_rpm": float(d["actual_speed_rad_s"].std() / RPM), "current_A": float(d["current_A"].mean()),
             "bus_V": float(d["bus_V"].mean()), "motor_C": float(d["drive_temp_C"][-1])}
            for k, d in rig.parts(run, "SPEED")]
    stops = [{k: float(v) for k, v in (w.split("=") for w in details.split())} for _, details in run.marks("STEP")]
    why = [f"asked for {r['wanted_rpm']:.0f} rpm, it turned with {r['rpm']:.0f}" for r in rows
           if abs(r["rpm"] - r["wanted_rpm"]) > 0.05 * abs(r["wanted_rpm"])]
    why += [f"when it braked with {b['reached']:.0f} N·m the bus rose by {b['rise']:.1f} V: too much for the clamp"
            for b in stops if b["rise"] > TOO_MUCH]
    if not rows or not stops:
        why.append("it did not finish")
    return {"good": not why, "why": why, "speeds": rows, "braking": stops,
            "highest_rpm": max((r["rpm"] for r in rows), default=0.0)}


def say_speed(r: dict) -> list[str]:
    return ([f"{x['wanted_rpm']:+5.0f} rpm: {x['rpm']:+.1f} rpm, {x['current_A']:+.2f} A, bus {x['bus_V']:.1f} V, "
             f"motor {x['motor_C']:.0f} °C" for x in r["speeds"]]
            + [braked(b) for b in r["braking"]])
