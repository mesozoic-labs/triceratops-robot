"""brake: setup C, an extra. What the motor holds while it turns: torque and current against the cork, up to 30 rpm."""

from __future__ import annotations

import math

import numpy as np

from . import rig
from .disc import need_full
from .log import Run
from .person import between
from .robot import RIG
from .session import RPM, Session, limits, speed

FASTEST = 30.0      # rpm. Above it the cork gets too hot
MOST = 12.0         # N·m. For more the face plate of the rig was not calculated in this setup


def options(parser) -> None:
    parser.add_argument("--rpm", type=between(1, FASTEST), action="append", help="once or more. Without it 5, 10, 20 "
                        "and 30")
    parser.add_argument("--seconds", type=between(2, 60), default=10.0, help="at each speed, each way (10)")


def measure(s: Session, o) -> None:
    rig.begin(s, "C")
    need_full(s)
    most = min(MOST, limits(rig.model(s), True)[0])
    plan = o.rpm or [5.0, 10.0, 20.0, 30.0]
    s.person.confirm(f"The motor turns against the brake, both ways, {len(plan)} speeds up to {max(plan):g} rpm, with "
                     f"{most:g} N·m at most. The disc and the cork get hot. Stop if it smells burnt or grabs.")
    cell = rig.load_cell(s, RIG["lever"]["brake"], RIG["weight_torque"]["brake"])
    s.record("C", **cell.settings(), most=most)
    with s.armed():
        for rpm in plan:
            for way in (1.0, -1.0):
                s.move(1.0, lambda t, v=way * rpm: speed(min(t / 0.5, 1.0) * v * RPM, most))
                rig.piece(s, "BRAKE", o.seconds, lambda t, v=way * rpm: speed(v * RPM, most), wanted=way * rpm)
                s.move(0.5, lambda t: speed(0.0, most))


def analyze(run: Run) -> dict:
    k, rows = run.about["settings"], []
    known = run.about["drive"]
    for settings, d in rig.parts(run, "BRAKE"):
        late = d["t"] > 0.3 * d["t"][-1]
        cell = d["load_cell_mV_per_V"][late]
        load = (cell - k["cell_zero_mV_per_V"]) * k["newton_per_mV_per_V"] * k["lever_m"] + k["arm_weight_torque_Nm"]
        amps, rpm = d["current_A"][late].mean(), d["actual_speed_rad_s"][late].mean() / RPM
        rows.append({"wanted_rpm": settings["wanted"], "rpm": float(rpm), "torque": float(load.mean()),
                     "torque_ripple": float(load.std()), "current_A": float(amps),
                     "torque_per_amp": abs(float(load.mean() / amps)) if abs(amps) > 0.05 else math.nan,
                     "motor_C": float(np.nanmean(d["drive_temp_C"][late]))})
    turned = [r for r in rows if abs(r["rpm"]) > 0.5 * abs(r["wanted_rpm"])]
    why = [] if rows and len(turned) == len(rows) else ["the cork held the motor fast. Power off, then loosen the nut"]
    return {"good": not why, "why": why, "drive": known["serial"], "speeds": rows}


def say(r: dict) -> list[str]:
    return [f"{v['wanted_rpm']:+5.0f} rpm: {v['torque']:+.2f} N·m (ripple {v['torque_ripple']:.2f}), "
            f"{v['current_A']:+.2f} A, {v['torque_per_amp']:.2f} N·m/A while turning, motor {v['motor_C']:.0f} °C"
            for v in r["speeds"]]
