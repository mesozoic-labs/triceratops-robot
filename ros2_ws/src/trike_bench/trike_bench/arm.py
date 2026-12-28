# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Setup A, the locked arm: load-cell, torque-constant, scaling and gear. What an ampere makes and what a gain means."""

from __future__ import annotations

import math

import numpy as np

from . import link_messages as msg
from . import rig
from .board import HAND_IN, Trouble
from .disc import need_full
from .log import Run, cell_mean, felt
from .person import between
from .robot import CONTROL, DRIVES, RIG
from .session import Session, first_torque, smooth, torque

G = 9.80665     # m/s². It is 0.3 % less at the equator and 0.3 % more at the poles
Flag, Mode = msg.SlotFlag, msg.Mode


def lever_options(parser) -> None:
    parser.add_argument("--hole", type=int, choices=rig.HOLES, help="mm from the axis to the hole of the arm in which "
                        "the load line hangs. Without it the program asks")


def sweep_options(parser) -> None:
    lever_options(parser)
    parser.add_argument("--most", type=between(1, 50), help="N·m, if less than the rig's limit is wanted")


def arm(s: Session, hole: int | None) -> rig.Cell:
    """Asks in which hole the load line hangs. No sensor sees it before the torque per ampere is known, and a wrong
    answer makes every torque a third too small or half too large."""
    drive, kind = s.motor, rig.model(s)
    usual = drive.get("load_line_mm") or round(1000 * RIG["lever"][kind])
    hole = hole or int(s.person.choose("Look at the lever arm: in which hole does the load line hang? It is so many mm "
                                       "from the axis.", [str(h) for h in rig.HOLES], str(usual)))
    if drive.get("load_line_mm") != hole:
        drive["load_line_mm"] = hole
        s.book.save()
    s.person.tell(f"{s.book.in_words(s.serial)}, load line in the {hole} mm hole.")
    return rig.load_cell(s, hole / 1000.0, RIG["weight_torque"]["X4" if hole == 110 else "X6"])


# --- load-cell --------------------------------------------------------------------------------------------------------

def cell_options(parser) -> None:
    parser.add_argument("--zero", action="store_true", help="only read its zero again, before it goes back to the rig")


def steady(s: Session, name: str, kilograms: float) -> float:
    """Reads until nothing swings any more. Returns mV/V."""
    for _ in range(12):
        mean, spread = rig.reading(s, 3.0)
        if spread < 0.002:
            s.mark(name, f"kg={kilograms:.4f} reading={mean:.6f} spread={spread:.6f}")
            s.person.tell(f"{mean:+.4f} mV/V")
            return mean
        s.person.tell("It still swings. Wait.")
    raise Trouble("The reading does not come to rest. Is something touching the load?")


def measure_cell(s: Session, o) -> None:
    s.person.tell("No motor and no 48 V are needed. The load cell is off the rig, and its cable is connected.")
    known = s.book.content.get("load_cell")
    if o.zero and not known:
        raise Trouble("This load cell has not been calibrated yet: the same command without --zero.")
    s.record(load="nothing" if o.zero else "weights on a scale", known=known)
    s.person.enter("Lay the load cell on its side, with nothing on it.")
    steady(s, "ZERO", 0.0)
    if o.zero:
        return
    s.person.enter("Hang it by one of its rod ends from a hook in a ceiling beam, or from a pull-up bar, made for 50 kg "
                   "or more. Not in plasterboard, not a lamp hook, and not on the rig.")
    empty = steady(s, "WEIGHT", 0.0)
    for about in (5, 10, 20):
        weight = s.person.number(f"Weigh about {about} kg, hook and string too, and hang it from the other rod end, a "
                                 "hand's width above the floor. How many kilograms are it exactly?", 0.5, 25.0)
        reading = steady(s, "WEIGHT", weight)
        expected = weight * G / (RIG["load_cell"]["rated_load"] / RIG["load_cell"]["rated_output_mv_per_v"])
        if abs(reading - empty) < 0.1 * expected:
            raise Trouble("The reading does not change with the weight. Is the cable of the load cell connected, all four "
                          "wires (terminals XM 5 to 8)?" + (" The virtual board cannot feel a weight. This command cannot "
                                                            "be practiced on it." if s.board.virtual else ""))
    s.person.enter("Take the weight off again.")
    steady(s, "WEIGHT", 0.0)


def analyze_cell(run: Run) -> dict:
    def numbers(name: str) -> np.ndarray:
        found = [dict(word.split("=") for word in details.split()) for _, details in run.marks(name)]
        return np.array([[float(f["kg"]) * G, float(f["reading"])] for f in found])

    zero, weights = numbers("ZERO"), numbers("WEIGHT")
    if not len(weights):
        known, now = run.about["settings"]["known"], float(zero[:, 1].mean())
        moved = (now - known.get("calibrated_zero", known["zero"])) * known["newton_per_mV_per_V"]
        why = [f"it has moved by {moved:+.1f} N since the day of the calibration. The load cell may have been "
               "overloaded. Calibrate it with weights again"] if abs(moved) > rig.MOVED else []
        return {"good": not why, "why": why, "zero": now, "moved_N": moved}
    slope, start = np.polyfit(weights[:, 0], weights[:, 1], 1)
    rest = np.abs(weights[:, 1] - slope * weights[:, 0] - start).max() / np.ptp(weights[:, 1])
    sheet = RIG["load_cell"]["rated_load"] / RIG["load_cell"]["rated_output_mv_per_v"]
    newton = 1.0 / slope
    why = []
    if slope < 0.0:
        why.append("the reading falls when something pulls: green and white are swapped (terminals XM 7 and 8)")
    if not 0.95 < abs(newton) / sheet < 1.05:
        why.append(f"the data sheet of a 50 kg cell says {sheet:.1f} N per mV/V. Another cell, or a wrong weight?")
    if rest > 0.003:
        why.append(f"the readings are up to {100 * rest:.1f} % off a straight line")
    return {"good": not why, "why": why, "newton_per_mV_per_V": newton, "zero": float(zero[:, 1].mean()),
            "off_the_line_percent": 100.0 * rest, "of_the_data_sheet": newton / sheet}


def say_cell(r: dict) -> list[str]:
    if "moved_N" in r:
        return [f"Its zero is {r['zero']:+.4f} mV/V, {r['moved_N']:+.2f} N away from the one of the day when it was "
                f"calibrated. Up to {rig.MOVED:g} N is fine."]
    return [f"One mV/V are {r['newton_per_mV_per_V']:.2f} N ({r['of_the_data_sheet']:.3f} of the data sheet's figure). "
            f"Its zero is {r['zero']:+.4f} mV/V.",
            f"The weights lie within {r['off_the_line_percent']:.2f} % of a straight line. Up to 0.3 % is fine."]


# --- torque-constant and gear: slowly up and down against the arm -----------------------------------------------------

def sweep(s: Session, cell: rig.Cell, name: str, most: float, rate: float, turns: int, target, top: bool = False,
          **settings) -> tuple[float, float]:
    """Goes from +most to -most and back, `turns` times. target(value) makes a command from the torque in N·m. Returns
    how much of it the load cell felt, without the friction, and at most how much. top: the motor presses with +most
    already, and does so again at the end."""
    here, felt, force, last = s.board.angle(0), [0.0, 0.0], 0.0, s.board.time
    begin, seen = s.board.time, []

    def wrong() -> bool:
        nonlocal force, last
        now = cell.torque(cell_mean(s.board.status)) - cell.weight
        if now == now:
            # The mean of about a tenth of a second. If the computer pauses for a moment, the arm swings, and for some
            # milliseconds the cell feels twice as much. That is no wrong scale.
            force += min((s.board.time - last) / 1e5, 1.0) * (now - force)
            felt[:] = min(felt[0], force), max(felt[1], force)
            seen.append(((s.board.time - begin) / 1e6, now))
        last = s.board.time
        return abs(s.board.angle(0) - here) > rig.LOOSE or felt[1] - felt[0] > 3.2 * most

    later = most / rate if top else 0.0
    if rig.piece(s, name, turns * 4.0 * most / rate, lambda t: target(rig.triangle(t + later, most, rate)), wrong,
                 most=most, rate=rate, later=later, **settings):
        if abs(s.board.angle(0) - here) > rig.LOOSE:
            raise Trouble("The arm has moved by more than two degrees: a screw is loose, or the face plate slips on "
                          "the output (step 5 of chapter 4).")
        raise Trouble(f"The load cell felt {felt[0]:.1f} to {felt[1]:.1f} N·m where the motor was asked for no more than "
                      f"{most:.1f}. The motor is limp. No reading of the manual explains that much. Look whether the load "
                      f"line hangs in the hole that you named ({1000 * cell.lever:.0f} mm), then take the test once more. "
                      "If it comes again, leave this motor off the rig and send us the folder of this run. The motor may "
                      "be fine, but nobody knows yet how it counts.")
    if top:
        s.move(1.0, lambda t: target(smooth(t, most, 0.0, 1.0)))
    else:
        s.move(0.3, lambda t: target(0.0))
    clock, cell_torque = np.array(seen).T
    r = rig.loop(clock, np.array([rig.triangle(t + later, most, rate) for t in clock]), cell_torque,
                 rig.rising(clock + later, most, rate))
    return r["slope"], r["slope"] + (r["error"] if r["slope"] else 0.0)


def measure_sweep(s: Session, o) -> None:
    rig.begin(s, "A")
    if s.command == "gear":
        need_full(s)
    cell = arm(s, o.hole)
    most = rig.hardest(s, cell)
    most = min(most - 0.05, o.most or most)
    rate, turns = most / 2.0, 3         # not slower: with its full torque an X6 gets 20 K warmer in these 24 seconds
    # Friction shows best where the motor pushes little and slowly. With the full torque a gear sticks at the top only
    little = min(first_torque(s.motor) - 0.05, most) if s.full and s.command == "torque-constant" else 0.0
    more = "" if s.full else ("\nIt is held to the limits for new motors. After `scaling`, do this once more with the "
                              "full torque.")
    s.person.confirm(f"The motor presses the arm up and down against the load cell, "
                     f"{f'once with {little:.0f} N·m, then ' if little else ''}{turns} times slowly, with up to "
                     f"{most:.0f} N·m. The arm moves by less than half a degree. It takes "
                     f"{turns * 4 * most / rate + (8 if little else 0) + rig.push_seconds(s):.0f} seconds.{more}")
    s.record("A", **cell.settings(), most=most, rate=rate, full=s.full,
             torque_per_amp=s.motor.get("torque_per_amp", {}).get("value"))
    with s.armed():
        rig.push(s, cell)
        if little:
            sweep(s, cell, "LITTLE", little, little / 2.0, 1, torque)
        sweep(s, cell, "SWEEP", most, rate, turns, torque)


def torque_of(run: Run, column: np.ndarray) -> np.ndarray:
    """N·m at the output, from the load cell."""
    return felt(run.about["settings"], column)


def whole(run: Run, name: str) -> tuple[dict, dict]:
    """The last sweep of this name with `side`, `wanted` and `cell`, with everything after its turns."""
    found = rig.parts(run, name)
    if not found:
        raise Trouble(f"{run.folder} holds no complete sweep. Take the test again.")
    settings, d = found[-1]
    most, rate, clock = settings["most"], settings["rate"], d["t"] + settings.get("later", 0.0)
    d |= {"side": rig.rising(clock, most, rate), "wanted": np.array([rig.triangle(t, most, rate) for t in clock]),
          "cell": torque_of(run, d["load_cell_mV_per_V"])}
    return settings, d


def sweeps(run: Run, name: str) -> tuple[dict, dict]:
    """The same without what follows each turn: friction first has to change its side, and until then the load cell
    feels nothing new. That is everything up to the point where the reading has moved by a tenth of its range."""
    settings, d = whole(run, name)
    most, rate = settings["most"], settings["rate"]
    good = np.isfinite(d["cell"]) & (d["t"] + settings.get("later", 0.0) > most / rate)
    since = most + d["side"] * d["wanted"]                      # N·m asked for since the last turn
    keep = np.zeros_like(good)
    for way in (1.0, -1.0):
        mine = good & (d["side"] == way)
        bins = np.linspace(0.0, 2.0 * most, 41)
        path = np.array([d["cell"][mine & (since >= a) & (since < b)].mean() for a, b in zip(bins, bins[1:])])
        moved = np.abs(path - path[0]) > 0.1 * np.ptp(d["cell"][good])
        begins = bins[int(np.argmax(moved)) + 1] if moved.any() else 0.0
        keep |= mine & (since > begins)
    return settings, {k: v[keep] for k, v in d.items()}


def amperes(run: Run, name: str) -> dict:
    """What an ampere makes at the output, from the sweep of this name. Friction holds back on the way up and helps on
    the way down, a part of it grows with the load, and iron that is full of field gives less at the top. The zero of
    the load cell does not matter: only what the torque changes counts."""
    settings, d = whole(run, name)
    r = rig.loop(d["t"], d["current_A"], d["cell"], d["side"], bends=settings["most"] > 15.0)
    if not r["slope"]:
        raise Trouble("The load cell did not follow the motor's amperes. Does the load line hang in the lever arm, and is "
                      "its cable connected (XM 5 to 8)?")
    value, bend = abs(r["slope"]), r["bend"] * math.copysign(1.0, r["slope"])
    # One value for all torques: what the motor loses at the top is no chance, so it counts in full
    error = 0.5 * abs(bend) + math.hypot(r["error"], rig.doubt(run.about["settings"]) * value)
    return {"value": value, "small": value - 0.5 * bend, "at_the_top": value + 0.5 * bend, "error": error,
            "own_error": r["error"], "direction": 1 if r["slope"] > 0 else -1, "friction": r["friction"],
            "friction_error": r["friction_error"],
            "holds": r["holds"], "sticks": r["sticks"], "friction_of_the_load": r["load"], "offset": r["offset"],
            "rest": r["rest"], "left_out": r["left_out"], "most": 0.5 * r["span"],
            "motor_C": float(np.nanmean(d["drive_temp_C"]))}


OFF_THE_LINE = 0.05         # share of the torque that the points may lie off the line
FIRST_UNSURE = 0.12         # share by which the value with the first limit may be off: enough to go on with `scaling`
UNSURE = 0.03               # the same with the full torque, where friction counts little
LEFT_OUT = 0.4              # share of the points that may lie far off: play takes up to a quarter with the first limit
PEAK = (0.62, 0.8)          # times the maker's figure: peak amperes, 1 / sqrt(2). Or 110 mm / 160 mm
BY_HAND = (f"{HAND_IN} Then turn the bare motor by hand ten times both ways: that spreads the grease. After that take "
           "it again")


def analyze_constant(run: Run) -> dict:
    k, drive = run.about["settings"], run.about["drive"]
    a, full = amperes(run, "SWEEP"), bool(k["full"])
    little = amperes(run, "LITTLE") if rig.parts(run, "LITTLE") else a
    value, most, why = a["value"], a["most"], []
    sheet = DRIVES[drive["model"]]["torque_per_phase_arms"]
    if not 0.5 * sheet < value < 1.3 * sheet:
        why.append(f"the maker says {sheet} N·m per ampere, and the board does not accept less than half of that or "
                   "more than 1.3 times that. Look first whether the load line hangs in the hole that you named "
                   f"({round(1000 * k['lever_m'])} mm)")
    if full and a["rest"] > OFF_THE_LINE * most or a["left_out"] > LEFT_OUT:
        why.append(f"the points lie {a['rest']:.2f} N·m off the line, and {100 * a['left_out']:.0f} % of them far off: "
                   "something slips or touches. Look at the six screws of the arm and at the two rod ends, then take it "
                   "again")
    elif a["own_error"] > (UNSURE if full else FIRST_UNSURE) * value:
        why.append(f"friction hides too much: the value is {100 * a['own_error'] / value:.0f} % uncertain. {BY_HAND}")
    return {"good": not why, "why": why, "value": value, "error": a["error"], "direction": a["direction"],
            "friction": little["friction"], "friction_error": little["friction_error"], "holds": little["holds"],
            "friction_of_the_load": a["friction_of_the_load"],
            "most": most, "of_the_maker": value / sheet, "at_the_top": a["at_the_top"], "small": a["small"],
            "bends_percent": 100.0 * (a["at_the_top"] / a["small"] - 1.0), "full_torque": full,
            "zero_N": a["offset"] / k["lever_m"], "motor_C": a["motor_C"], "hole_mm": round(1000 * k["lever_m"])}


def say_constant(r: dict) -> list[str]:
    lines = [f"One ampere makes {r['value']:.3f} N·m at the output, give or take {r['error']:.3f}, with the load line in "
             f"the {r['hole_mm']} mm hole and the motor at {r['motor_C']:.0f} °C. That is {r['of_the_maker']:.2f} times "
             "the maker's figure.",
             f"The friction in the gear holds back {r['friction']:.2f} N·m while it moves, give or take "
             f"{r['friction_error']:.2f}, and {r['holds']:.2f} N·m until it moves."]
    if PEAK[0] < r["of_the_maker"] < PEAK[1]:
        lines.insert(1, "A factor near 0.71 means that the motor counts peak amperes" + (
            ". Or that the load line hangs in the 160 mm hole and not in the 110 mm hole. Look now: which hole is it?"
            if r["hole_mm"] == min(rig.HOLES) else ", not rms. That is no fault."))
    if abs(r["zero_N"]) > rig.MOVED + 0.15 * r["friction"] / (1e-3 * r["hole_mm"]) and "load_cell_calibrated" not in r:
        lines.append(f"With nothing pressing, the load cell would show {r['zero_N']:+.1f} N. When it was calibrated it was "
                     "nothing. This result does not depend on it. But something pulled too hard at the cell, or its cable "
                     "pulls now. Look at the cable, then take the zero again: python -m trike_bench load-cell --zero")
    if r["full_torque"]:
        lines.append(f"At {r['most']:.0f} N·m an ampere makes {r['bends_percent']:+.1f} % compared with a small torque.")
    else:
        lines.append(f"Taken with up to {r['most']:.0f} N·m only. After `scaling`, take it once more with the full "
                     "torque.")
    return lines


def analyze_gear(run: Run) -> dict:
    """The angle over the torque of the load cell. A play shows as a step where the torque goes through zero."""
    settings, d = sweeps(run, "SWEEP")
    x, y = d["cell"], np.degrees(d["actual_pos_rad"])
    loaded = np.abs(x) > max(1.0, 0.08 * settings["most"])
    way = np.sign(x[loaded])
    table = np.column_stack([x[loaded], np.ones(loaded.sum()), 0.5 * way, d["side"][loaded]])
    solution, *_ = np.linalg.lstsq(table, y[loaded], rcond=None)
    rest = y[loaded] - table @ solution
    error = 2.0 * rest.std() * math.sqrt(np.linalg.inv(table.T @ table)[0, 0] * 50.0)
    k, why = run.about["settings"], []
    if settings["most"] < 10.0:
        why.append("the full torque is needed: do `scaling` first")
    if k.get("torque_per_amp"):         # the result takes both holes, and nothing else shows which one it was
        share = amperes(run, "SWEEP")["value"] / k["torque_per_amp"]
        if not 0.85 < share < 1.15:
            why.append(f"the load cell felt {share:.2f} times what the amperes promise. The load line hung in the other "
                       f"hole, not in the {round(1000 * k['lever_m'])} mm hole")
    # A positive slope: the angle follows the torque, whatever the drive's direction, because both are joint angles.
    return {"good": not why, "why": why,
            "hole_mm": round(1000 * k["lever_m"]), "deg_per_Nm": float(solution[0]),
            "error": error, "play_deg": float(solution[2]), "rubs_deg": float(abs(solution[3])),
            "off_the_line_deg": float(rest.std())}


def both_holes(result: dict, runs: list[Run]) -> dict:
    """Adds what follows from this run and the newest good one of the same motor with the other hole."""
    others = [r for r in runs if r.result.get("good") and r.result.get("hole_mm") not in (None, result["hole_mm"])]
    if not others or not result["good"]:
        return result
    other = others[-1].result
    short, long = (result, other) if result["hole_mm"] == 110 else (other, result)
    gear = 2.0 * long["deg_per_Nm"] - short["deg_per_Nm"]
    error = math.hypot(2.0 * long["error"], short["error"])
    return result | {
        "other_run": others[-1].folder.name, "gear_deg_per_Nm": gear, "gear_error": error,
        "gear_stiffness_Nm_per_rad": math.degrees(1.0) / gear if gear > error else None,
        "rig_deg_per_Nm": short["deg_per_Nm"] - long["deg_per_Nm"],
        "play_deg": 0.5 * (short["play_deg"] + long["play_deg"]),
        "reads": "rotor" if gear > max(3.0 * error, 0.0015) else "output"}


def say_gear(r: dict) -> list[str]:
    expected = math.degrees(1.0) / RIG["locked_stiffness"][f"X4, {r['hole_mm']} mm lever"]
    lines = [f"With the {r['hole_mm']} mm hole the angle gives {r['deg_per_Nm']:.4f} degrees for each N·m, give or "
             f"take {r['error']:.4f}. The rig alone gives about {expected:.4f} (calculated).",
             f"Where the torque goes through zero, the angle steps by {r['play_deg']:.3f} degrees: the play."]
    if "gear_deg_per_Nm" not in r:
        return [*lines, f"The other half comes last in setup A, after `delay` and the three `hold`: hang the load line "
                f"into the {270 - r['hole_mm']} mm hole and take this test again."]
    lines.append(f"Both holes together (2 b - a): the gear gives {r['gear_deg_per_Nm']:.4f} degrees for each N·m, give "
                 f"or take {r['gear_error']:.4f}. The rig gives {round(r['rig_deg_per_Nm'], 4) + 0.0:.4f} with the "
                 "long lever.")
    if r["reads"] == "rotor":
        lines.append(f"That is a stiffness of {r['gear_stiffness_Nm_per_rad']:.0f} N·m/rad. The estimate was 8600. It "
                     "decides how hard the gear is hit when a foot stumbles.")
    else:
        lines.append("That is next to nothing. So the drive reads its angle behind the gear, and the gear stays "
                     "unknown. The controller sees less of the rotor's swing then. Say so when you send your results.")
    return lines


# --- scaling: which reading of the manual is true? --------------------------------------------------------------------

NOMINAL = CONTROL["motion_mode_nominal"]
# What the manuals say, in different places. The largest comes first: if the true scale is smaller, the motor does less
# than it is told, never more.
READINGS = {"position_range": (12.566, 12.5), "kp_max": (1000.0, 500.0), "kd_max": (50.0, 5.0)}


def readings(kind: str) -> dict:
    drive = DRIVES[kind]
    return READINGS | {"torque_range": tuple(sorted({drive["stall_torque"], drive["peak_torque"], 24.0}, reverse=True))}


def provisional(s: Session, scales: dict) -> msg.Calibration:
    """Unlocks the motion mode with these scales, but keeps the limits for new motors: TORQUE_CONFIRMED stays away."""
    before = s.board.calibration(0)
    message = s.book.message(0, s.board.slots[0][1], s.serial, zero=before.drive_zero)
    for name, value in scales.items():
        setattr(message, f"motion_{name}", value)
    message.flags = (message.flags | Flag.MOTION_CONFIRMED) & ~Flag.TORQUE_CONFIRMED
    s.board.calibrate(message)
    s.board.run(0.1)
    return message


def mean_angle(s: Session, seconds: float = 0.4) -> float:
    values: list[float] = []
    listen = lambda status, _: values.append(status.slots[0].position)     # noqa: E731
    s.board.listeners.append(listen)
    try:
        s.board.run(seconds)
    finally:
        s.board.listeners.remove(listen)
    return float(np.nanmean(values))


def motion(position: float = 0.0, velocity: float = 0.0, extra: float = 0.0, kp: float = 0.0, kd: float = 0.0
           ) -> msg.SlotCommand:
    return msg.SlotCommand(mode=Mode.IMPEDANCE, position=position, velocity=velocity, torque=extra, kp=kp, kd=kd)


def measure_scaling(s: Session, o) -> None:
    if rig.begin(s, "A", "free") == "free":
        return measure_scaling_free(s)
    cell = arm(s, o.hole)
    # The board keeps to the first limit here, whatever it knows: half of the readings below are wrong
    most, choices = first_torque(s.motor) - 0.1, readings(rig.model(s))
    s.person.confirm(f"The motor presses the arm up and down with up to {most:.0f} N·m, in three ways: with a torque, "
                     "with a stiffness and with a damping. The arm moves by less than half a degree. It takes one to "
                     "two minutes.")
    scales = {name: choices[name][0] for name in choices} | {"velocity_range": NOMINAL["velocity_range"]}
    calibration = provisional(s, scales)
    # With that damping the target stays below 20 rpm, the limit until now
    kp, kd, rate, turns = 60.0, round(most / 1.6, 1), most / 3.0, 2
    s.record("A", **cell.settings(), most=most, full=s.full, position_assumed=scales["position_range"],
             velocity_assumed=scales["velocity_range"], direction=int(calibration.direction),
             zero=float(calibration.drive_zero), kp=kp, kd=kd)
    first = True
    for name, part in (("torque_range", "TORQUE"), ("kp_max", "STIFFNESS"), ("kd_max", "DAMPING")):
        for scale in choices[name]:
            scales[name] = scale
            provisional(s, scales)
            with s.armed():
                if first:
                    rig.push(s, cell)
                    first = False
                s.move(0.3, lambda t: motion())
                here = s.board.angle(0)
                target = {"TORQUE": lambda v: motion(extra=v),
                          "STIFFNESS": lambda v, here=here: motion(here + v / kp, kp=kp),
                          "DAMPING": lambda v: motion(velocity=v / kd, kd=kd)}[part]
                _, at_most = sweep(s, cell, part, most, rate, turns, target, scale=scale)
            # If the true scale were one of the smaller ones, the motor would make 0.65 of what it is asked for at most.
            # Never try a smaller one when that is not sure: the motor would do up to ten times what it is told
            if at_most > 0.65:
                break


def measure_scaling_free(s: Session) -> None:
    """The part that needs a turning motor: the scales of position and velocity."""
    drive = s.book.drive(s.serial)
    scales = ({name: values[0] for name, values in readings(rig.model(s)).items()}
              | {k: v for k, v in drive.get("motion", {}).items() if k in ("torque_range", "kp_max", "kd_max")}
              | {"velocity_range": NOMINAL["velocity_range"]})
    s.person.confirm("The motor turns the bare face plate slowly to both sides, up to one turn each way, and stops in "
                     "six places. Not faster than 15 rpm. It takes a minute.")
    calibration = provisional(s, scales)
    s.record("free", full=s.full, position_assumed=scales["position_range"], velocity_assumed=scales["velocity_range"],
             direction=int(calibration.direction), zero=float(calibration.drive_zero))
    rig.feel(s, "free")
    with s.armed():
        here = s.board.angle(0)
        for turn in (0.5, 1.0, 0.0, -0.5, -1.0, 0.0):
            start, end = here, turn * math.tau
            pace = 1.2 if turn > 0 else 0.7
            seconds = abs(end - start) / pace
            rig.piece(s, "TURN", seconds, lambda t, a=start, b=end, p=pace: motion(
                a + math.copysign(min(p * t, abs(b - a)), b - a), math.copysign(p, b - a), kp=20.0, kd=1.0), pace=pace)
            s.move(0.6, lambda t, b=end: motion(b, kp=20.0, kd=1.0))
            inside = mean_angle(s)
            s.move(0.4, lambda t: msg.SlotCommand(mode=Mode.SPEED))
            s.mark("ANGLES", f"0x92={mean_angle(s):.6f} motion={inside:.6f}")
            here = end


def nearest(value: float, choices: tuple[float, ...]) -> float:
    return min(choices, key=lambda c: abs(math.log(value / c)))


def analyze_scaling(run: Run) -> dict:
    if run.about["setup"] == "free":
        return analyze_scaling_free(run)
    why: list[str] = []
    k, model = run.about["settings"], run.about["drive"]["model"]
    choices, measured, errors, sign = readings(model), {}, {}, 0.0
    for name, part in (("torque_range", "TORQUE"), ("kp_max", "STIFFNESS"), ("kd_max", "DAMPING")):
        settings, d = whole(run, part)
        # What the board asked for, at the angle where the arm really was
        wanted = d["wanted"] if part != "STIFFNESS" else k["kp"] * (d["cmd_pos_rad"] - d["actual_pos_rad"])
        r = rig.loop(d["t"], wanted, d["cell"], d["side"])
        if not r["slope"]:
            raise Trouble(f"The arm did not feel the motor in the part {part}. {BY_HAND}.")
        sign += math.copysign(1.0, r["slope"])
        measured[name] = settings["scale"] * abs(r["slope"])
        errors[name] = r["error"] / abs(r["slope"])
    # The motor has its own idea of what an ampere makes, and that goes into all three. The readings of stiffness and
    # damping are a factor of 2 and 10 apart, so they show it whatever it is. Only then the torque range is clear, whose
    # readings lie as close as a fifth together.
    true = {name: nearest(measured[name], choices[name]) for name in ("kp_max", "kd_max")}
    weight = {name: 1.0 / (errors[name] + 0.005) ** 2 for name in true}
    idea = sum(weight[n] * measured[n] / true[n] for n in true) / sum(weight.values())
    true = {"torque_range": nearest(measured["torque_range"] / idea, choices["torque_range"])} | true
    left = {name: measured[name] / true[name] for name in true}
    common, error = float(np.median(list(left.values()))), max(errors.values()) + 0.005
    if abs(sign) != 3.0 or sign < 0.0:
        why.append("the arm went down where it should go up. `direction` is wrong, or the load cell counts backward")
    if error > 0.08:
        why.append(f"friction hides too much: {100 * error:.0f} % uncertain. {BY_HAND}")
    why += [f"{name} fits none of the manual's readings: measured {measured[name]:.4g}, and with the factor {common:.2f} "
            f"that all three share {measured[name] / common:.4g}. Take it once more. If it stays so, send us the folder: "
            "the maker has changed his program" for name, factor in left.items() if not 0.92 < factor / common < 1.08]
    if not 0.8 < common < 1.2:
        why.append(f"all torques are {common:.2f} times what the manual promises, and the board accepts only 0.8 to 1.2. "
                   "Look first whether the load line hangs in the hole that you named "
                   f"({round(1000 * k['lever_m'])} mm)")
    return {"setup": "A", "unclear": ["position_range", "velocity_range"], "readings": true, "measured": measured,
            "common_factor": common, "error": error, **{name: value * common for name, value in true.items()},
            "good": not why, "why": why}


def analyze_scaling_free(run: Run) -> dict:
    """The scales of position and speed. On the locked arm the play of the gear moves the angle, so only a free motor
    shows them."""
    k, why, result = run.about["settings"], [], {"setup": "free", "unclear": []}
    raw = np.array([[k["direction"] * float(word.split("=")[1]) + k["zero"] for word in details.split()]
                    for _, details in run.marks("ANGLES")])         # the drive's own angle: by 0x92, by the motion mode
    if len(raw) == 0:
        raise Trouble(f"{run.folder} is not complete. Take the test again.")
    # Telling 12.5 from 12.566 takes an angle of some size, because the difference is half a percent of it.
    if float(np.abs(raw[:, 0]).max()) > 0.35:
        measured = k["position_assumed"] * float((raw[:, 0] @ raw[:, 0]) / (raw[:, 0] @ raw[:, 1]))
        result["position_measured"] = measured
        result["position_range"] = nearest(measured, READINGS["position_range"])
        if abs(measured / result["position_range"] - 1.0) > 0.003:
            why.append(f"the position scale fits none of the manual's readings: {measured:.3f} rad")
    else:
        result["unclear"].append("position_range")
    return result | scaling_of_speed(run, result.get("position_range", k["position_assumed"]), why)


def scaling_of_speed(run: Run, position_range: float, why: list[str]) -> dict:
    """The speed that the motion mode tells, beside the change of the angle."""
    k, rates = run.about["settings"], []
    for _, d in rig.parts(run, "TURN"):
        late = d["t"] > 0.3
        rates.append((np.polyfit(d["t"][late], d["actual_pos_rad"][late], 1)[0], d["actual_speed_rad_s"][late].mean()))
    real, told = np.array(rates).T
    measured = k["velocity_assumed"] * position_range / k["position_assumed"] * float((real @ told) / (told @ told))
    nominal = NOMINAL["velocity_range"]
    if abs(measured / nominal - 1.0) > 0.03:
        why.append(f"the velocity scale is {measured:.1f} rad/s, and every manual says {nominal}")
    return {"velocity_range": nominal, "velocity_measured": measured, "good": not why, "why": why}


def say_scaling(r: dict) -> list[str]:
    lines = []
    if "readings" in r:
        x = r["readings"]
        lines.append(f"The motion mode counts torque up to {x['torque_range']:g} N·m, stiffness up to {x['kp_max']:g} "
                     f"N·m/rad and damping up to {x['kd_max']:g} N·m·s/rad.")
        lines.append(f"All three come out {r['common_factor']:.3f} times as strong as they say. The board gets the "
                     "numbers with this factor in them.")
    if "position_range" in r:
        lines.append(f"It counts angles up to {r['position_range']:g} rad (measured: {r['position_measured']:.3f}).")
    if "velocity_measured" in r:
        lines.append(f"It counts speeds up to {r['velocity_range']:g} rad/s (measured: {r['velocity_measured']:.1f}).")
    if r["unclear"]:
        lines.append("Not decided here: " + ", ".join(r["unclear"]) + ". Take `scaling` once more when the rig is free "
                     "again.")
    return lines
