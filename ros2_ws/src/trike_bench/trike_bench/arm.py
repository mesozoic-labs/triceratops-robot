"""Setup A, the locked arm: load-cell, torque-constant, scaling and gear. What an ampere makes and what a gain means."""

from __future__ import annotations

import math

import numpy as np

from . import link_messages as msg
from . import rig
from .board import Trouble
from .log import Run, cell_mean, summary
from .person import between
from .robot import CONTROL, DRIVES, RIG
from .session import Session, limits, torque

G = 9.80665     # m/s². It is 0.3 % less at the equator and 0.3 % more at the poles
Flag, Mode = msg.SlotFlag, msg.Mode
HOLES = {110: 0.110, 160: 0.160}


def lever_options(parser) -> None:
    parser.add_argument("--hole", type=int, choices=sorted(HOLES), help="mm from the axis to the hole of the arm that "
                        "carries the load line. Without it: 110 for an X4, 160 for an X6")


def sweep_options(parser) -> None:
    lever_options(parser)
    parser.add_argument("--most", type=between(1, 50), help="N·m, if less than the rig's limit is wanted")


def arm(s: Session, hole: int | None) -> rig.Cell:
    kind = rig.model(s)
    lever = HOLES[hole] if hole else RIG["lever"][kind]
    weight = RIG["weight_torque"]["X4" if lever == HOLES[110] else "X6"]
    return rig.load_cell(s, lever, weight)


# --- load-cell --------------------------------------------------------------------------------------------------------

MOVED = 5.0                 # N that the zero may move between two days: 1 % of what the cell carries (our choice)


def cell_options(parser) -> None:
    parser.add_argument("--zero", action="store_true", help="only read its zero again, before it goes back to the rig")


def steady(s: Session, name: str, kilograms: float) -> None:
    """Reads until nothing swings any more."""
    for _ in range(12):
        mean, spread = rig.reading(s, 3.0)
        if spread < 0.002:
            s.mark(name, f"kg={kilograms:.4f} reading={mean:.6f} spread={spread:.6f}")
            s.person.tell(f"{mean:+.4f} mV/V")
            return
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
    s.person.enter("Hang it from a hook by one of its rod ends.")
    steady(s, "WEIGHT", 0.0)
    for about in (5, 10, 20):
        weight = s.person.number(f"Weigh about {about} kg, hook and string too, and hang it from the other rod end. "
                                 "How many kilograms are it exactly?", 0.5, 45.0)
        steady(s, "WEIGHT", weight)
    s.person.enter("Take the weight off again.")
    steady(s, "WEIGHT", 0.0)


def analyze_cell(run: Run) -> dict:
    def numbers(name: str) -> np.ndarray:
        found = [dict(word.split("=") for word in details.split()) for _, details in run.marks(name)]
        return np.array([[float(f["kg"]) * G, float(f["reading"])] for f in found])

    zero, weights = numbers("ZERO"), numbers("WEIGHT")
    if not len(weights):
        known, now = run.about["settings"]["known"], float(zero[:, 1].mean())
        moved = (now - known["zero"]) * known["newton_per_mV_per_V"]
        why = [f"it has moved by {moved:+.1f} N. The load cell may have been overloaded. Calibrate it with weights "
               "again"] if abs(moved) > MOVED else []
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
        return [f"Its zero is {r['zero']:+.4f} mV/V, {r['moved_N']:+.2f} N away from the last one. Up to {MOVED:g} N "
                "is fine."]
    return [f"One mV/V are {r['newton_per_mV_per_V']:.2f} N ({r['of_the_data_sheet']:.3f} of the data sheet's figure). "
            f"Its zero is {r['zero']:+.4f} mV/V.",
            f"The weights lie within {r['off_the_line_percent']:.2f} % of a straight line. Up to 0.3 % is fine."]


# --- torque-constant and gear: slowly up and down against the arm -----------------------------------------------------

def sweep(s: Session, cell: rig.Cell, name: str, most: float, rate: float, turns: int, target, **settings) -> float:
    """Goes from +most to -most and back, `turns` times. target(value) makes a command from the torque in N·m. Returns
    the share of it that the load cell felt."""
    here, felt, force, last = s.board.angle(0), [0.0, 0.0], 0.0, s.board.time

    def wrong() -> bool:
        nonlocal force, last
        now = cell.torque(cell_mean(s.board.status)) - cell.weight
        if now == now:
            # The mean of about a tenth of a second. If the computer pauses for a moment, the arm swings, and for some
            # milliseconds the cell feels twice as much. That is no wrong scale.
            force += min((s.board.time - last) / 1e5, 1.0) * (now - force)
            felt[:] = min(felt[0], force), max(felt[1], force)
        last = s.board.time
        return abs(s.board.angle(0) - here) > rig.LOOSE or felt[1] - felt[0] > 3.2 * most

    if rig.piece(s, name, turns * 4.0 * most / rate, lambda t: target(rig.triangle(t, most, rate)), wrong,
                 most=most, rate=rate, **settings):
        if abs(s.board.angle(0) - here) > rig.LOOSE:
            raise Trouble("The arm has moved by more than two degrees: a screw is loose, or the face plate slips on "
                          "the output (step 5 of chapter 4).")
        raise Trouble(f"The load cell felt {felt[0]:.1f} to {felt[1]:.1f} N·m where the motor was asked for "
                      f"{most:.1f}. Nothing in the manual explains that much. Do not go on with this motor. Ask first.")
    s.move(0.3, lambda t: target(0.0))
    return (felt[1] - felt[0]) / (2.0 * most)


def measure_sweep(s: Session, o) -> None:
    rig.begin(s, "A")
    cell = arm(s, o.hole)
    most, _ = limits(rig.model(s), s.full)
    most = min(most - 0.05, o.most or most)
    rate = min(1.5 if not s.full else 10.0, most)
    turns = 3
    more = "" if s.full else ("\nIt is held to the limits for new motors. After `scaling`, do this once more with the "
                              "full torque.")
    s.person.confirm(f"The motor presses the arm up and down against the load cell, {turns} times slowly, with up to "
                     f"{most:.0f} N·m. The arm moves by less than half a degree. It takes "
                     f"{turns * 4 * most / rate + 5:.0f} seconds.{more}")
    s.record("A", **cell.settings(), most=most, rate=rate, full=s.full)
    with s.armed():
        rig.push(s, cell)
        sweep(s, cell, "SWEEP", most, rate, turns, torque)


def torque_of(run: Run, column: np.ndarray) -> np.ndarray:
    """N·m at the output, from the load cell."""
    k = run.about["settings"]
    return (column - k["cell_zero_mV_per_V"]) * k["newton_per_mV_per_V"] * k["lever_m"] + k["arm_weight_torque_Nm"]


def sweeps(run: Run, name: str) -> tuple[dict, dict]:
    """The last sweep of this name, with `side` (+1 upward), `wanted` (N·m) and `cell` (N·m).

    After each turn, friction first has to change its side, and until then the load cell feels nothing new. These
    moments are left out: everything up to the point where the reading has moved by a tenth of its range.
    """
    found = rig.parts(run, name)
    if not found:
        raise Trouble(f"{run.folder} holds no complete sweep. Take the test again.")
    settings, d = found[-1]
    most, rate = settings["most"], settings["rate"]
    d["side"] = rig.rising(d["t"], most, rate)
    d["wanted"] = np.array([rig.triangle(t, most, rate) for t in d["t"]])
    d["cell"] = torque_of(run, d["load_cell_mV_per_V"])
    good = np.isfinite(d["cell"]) & (d["t"] > most / rate)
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


def analyze_constant(run: Run) -> dict:
    settings, d = sweeps(run, "SWEEP")
    most = float(np.abs(d["cell"]).max())
    fit = rig.line(d["current_A"], d["cell"], d["side"])
    value = abs(fit["slope"])
    # The same for the lower and the upper half of the torque: does it get weaker?
    high = np.abs(d["cell"]) > 0.6 * most
    bends = (abs(rig.line(d["current_A"][high], d["cell"][high], d["side"][high])["slope"]) / value - 1.0) * 100.0
    systematic = 0.005 if run.about["settings"]["load_cell_calibrated"] else 0.02     # lever, weights, data sheet
    error = math.hypot(fit["slope_error"], systematic * value)
    sheet = DRIVES[run.about["drive"]["model"]]["torque_per_phase_arms"]
    why = []
    if not 0.5 * sheet < value < 1.3 * sheet:
        why.append(f"the maker says {sheet} N·m per ampere, and the board does not accept less than half of that or "
                   "more than 1.3 times that")
    if fit["rest"] > 0.05 * most:
        why.append(f"the points lie {fit['rest']:.2f} N·m off the line: something slips or touches")
    full = bool(run.about["settings"]["full"])
    return {"good": not why, "why": why, "value": value, "error": error, "direction": 1 if fit["slope"] > 0 else -1,
            "friction": abs(fit["half"]), "most": most, "of_the_maker": value / sheet, "bends_percent": bends,
            "full_torque": full, "offset": fit["offset"], "motor_C": float(np.nanmean(d["drive_temp_C"]))}


def say_constant(r: dict) -> list[str]:
    lines = [f"One ampere makes {r['value']:.3f} N·m at the output, give or take {r['error']:.3f}. That is "
             f"{r['of_the_maker']:.2f} times the maker's figure"
             + (". A factor near 0.71 means that the motor counts peak amperes." if 0.62 < r["of_the_maker"] < 0.8
                else "."),
             f"Between going up and going down, friction holds back {r['friction']:.2f} N·m."]
    if r["full_torque"]:
        lines.append(f"Near {r['most']:.0f} N·m an ampere makes {r['bends_percent']:+.1f} % compared with the mean.")
    else:
        lines.append("Taken with 3 N·m. After `scaling`, take it once more with the full torque.")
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
    enough = settings["most"] > 10.0
    # A positive slope: the angle follows the torque, whatever the drive's direction, because both are joint angles.
    return {"good": enough, "why": [] if enough else ["the full torque is needed: do `scaling` first"],
            "hole_mm": round(1000 * run.about["settings"]["lever_m"]), "deg_per_Nm": float(solution[0]),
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
        return [*lines, f"Now hang the load line into the {270 - r['hole_mm']} mm hole and take this test again."]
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
    most, choices = CONTROL["bringup_limits"]["torque"] - 0.1, readings(rig.model(s))
    s.person.confirm(f"The motor presses the arm up and down with up to {most:.0f} N·m, in three ways: with a torque, "
                     "with a stiffness and with a damping. The arm moves by less than half a degree. It takes one to "
                     "two minutes.")
    scales = {name: choices[name][0] for name in choices} | {"velocity_range": NOMINAL["velocity_range"]}
    calibration = provisional(s, scales)
    kp, kd, rate, turns = 60.0, 1.8, 1.0, 2     # with that damping the target stays below 20 rpm, the limit until now
    s.record("A", **cell.settings(), most=most, full=s.full, position_assumed=scales["position_range"],
             velocity_assumed=scales["velocity_range"], direction=int(calibration.direction),
             zero=float(calibration.drive_zero), kp=kp, kd=kd)
    outside, inside = [mean_angle(s)], []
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
                inside.append(mean_angle(s))
                here = s.board.angle(0)
                target = {"TORQUE": lambda v: motion(extra=v),
                          "STIFFNESS": lambda v, here=here: motion(here + v / kp, kp=kp),
                          "DAMPING": lambda v: motion(velocity=v / kd, kd=kd)}[part]
                felt = sweep(s, cell, part, most, rate, turns, target, scale=scale)
            if felt > 0.5:      # or else friction swallows too much of it: the true scale is one of the smaller ones
                break
    s.board.run(0.5)
    outside.append(mean_angle(s))
    s.mark("ANGLES", f"0x92={np.mean(outside):.6f} motion={np.mean(inside):.6f}")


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
    k, why = run.about["settings"], []
    raw = np.array([[k["direction"] * float(word.split("=")[1]) + k["zero"] for word in details.split()]
                    for _, details in run.marks("ANGLES")])         # the drive's own angle: by 0x92, by the motion mode
    if len(raw) == 0:
        raise Trouble(f"{run.folder} is not complete. Take the test again.")
    result: dict = {"setup": run.about["setup"], "unclear": []}
    # Telling 12.5 from 12.566 takes an angle of some size, because the difference is half a percent of it.
    if float(np.abs(raw[:, 0]).max()) > 0.35:
        measured = k["position_assumed"] * float((raw[:, 0] @ raw[:, 0]) / (raw[:, 0] @ raw[:, 1]))
        result["position_measured"] = measured
        result["position_range"] = nearest(measured, READINGS["position_range"])
        if abs(measured / result["position_range"] - 1.0) > 0.003:
            why.append(f"the position scale fits none of the manual's readings: {measured:.3f} rad")
    else:
        result["unclear"].append("position_range")
    if run.about["setup"] == "free":
        return result | scaling_of_speed(run, result.get("position_range", k["position_assumed"]), why)

    result["unclear"].append("velocity_range")
    choices, measured, errors, sign = readings(run.about["drive"]["model"]), {}, [], 0.0
    for name, part in (("torque_range", "TORQUE"), ("kp_max", "STIFFNESS"), ("kd_max", "DAMPING")):
        settings, d = sweeps(run, part)
        # What the board asked for, at the angle where the arm really was
        wanted = d["wanted"] if part != "STIFFNESS" else k["kp"] * (d["cmd_pos_rad"] - d["actual_pos_rad"])
        fit = rig.line(wanted, d["cell"], d["side"])
        sign += math.copysign(1.0, fit["slope"])
        measured[name] = settings["scale"] * abs(fit["slope"])
        errors.append(fit["slope_error"] / max(abs(fit["slope"]), 0.01))
    true = {name: nearest(value, choices[name]) for name, value in measured.items()}
    # What is left over must be the same for all three: the motor's own idea of its torque per ampere.
    left = {name: measured[name] / true[name] for name in true}
    common, error = float(np.median(list(left.values()))), max(errors) + 0.005
    if abs(sign) != 3.0 or sign < 0.0:
        why.append("the arm went down where it should go up. `direction` is wrong, or the load cell counts backward")
    if error > 0.05:
        why.append(f"friction hides too much: {100 * error:.0f} % uncertain")
    why += [f"{name} fits none of the manual's readings: measured {measured[name]:.4g}"
            for name, factor in left.items() if not 0.9 < factor / common < 1.1]
    if not 0.75 < common < 1.25:
        why.append(f"all torques are {common:.2f} times what the manual promises")
    return result | {"readings": true, "measured": measured, "common_factor": common, "error": error,
                     **{name: value * common for name, value in true.items()}, "good": not why, "why": why}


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


def newest(folder, command: str, serial: str) -> list[Run]:
    """All runs of this command with this motor that have a result, the oldest first."""
    found = []
    for place in sorted(folder.glob(f"*_{command}*")):
        if (place / "result.yaml").exists():
            found.append(summary(place))
    return [r for r in found if (r.about.get("drive") or {}).get("serial") == serial]
