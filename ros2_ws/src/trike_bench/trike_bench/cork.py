# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""brake: setup C, an extra. What the motor holds while it turns: torque and current against the cork, up to 30 rpm."""

from __future__ import annotations

import numpy as np

from . import rig
from .board import HAND_IN, Trouble
from .disc import need_full
from .log import Run, felt
from .person import between
from .robot import RIG
from .session import RPM, Session, limits, speed

FASTEST = 30.0      # rpm. Above it the cork gets too hot
APART = 0.1         # so far, as a share, the torque may lie from what the amperes promise (our choice). Friction that
                    # grows with the load, warm magnets and the grabbing of the cork are in it
GROWS = 0.1         # N·m for each rad/s, by which the friction in a healthy gear may grow with the speed. Assumed
LEAST = 0.5         # N·m. A cork that brakes less is not pressed on the disc
MOST = 12.0         # N·m. For more the face plate of the rig was not calculated in this setup


def options(parser) -> None:
    parser.add_argument("--rpm", type=between(1, FASTEST), action="append", help="once or more. Without it 5, 10, 20 "
                        "and 30")
    parser.add_argument("--seconds", type=between(2, 60), default=10.0, help="at each speed, each way (10)")


def measure(s: Session, o) -> None:
    rig.begin(s, "C")
    need_full(s)
    most = min(MOST, limits(s.motor, True)[0])
    plan = o.rpm or [5.0, 10.0, 20.0, 30.0]
    s.person.confirm(f"The motor turns against the brake, both ways, {len(plan)} speeds up to {max(plan):g} rpm, with "
                     f"{most:g} N·m at most. The disc and the cork get hot. Stop if it smells burnt or grabs.")
    cell = rig.load_cell(s, RIG["lever"]["brake"], RIG["weight_torque"]["brake"])
    known = s.motor.get("torque_per_amp", {})
    s.record("C", **cell.settings(), most=most, torque_per_amp=known.get("value"), friction=known.get("friction"))
    with s.armed():
        for rpm in plan:
            pull = []
            for way in (1.0, -1.0):
                s.move(1.0, lambda t, v=way * rpm: speed(min(t / 0.5, 1.0) * v * RPM, most))
                rig.piece(s, "BRAKE", o.seconds, lambda t, v=way * rpm: speed(v * RPM, most), wanted=way * rpm)
                pull.append(cell.torque(rig.means(s, 0.5)[0]))      # at the end: against a strong cork it turns round slowly
                s.move(0.5, lambda t: speed(0.0, most))
            if abs(pull[0] - pull[1]) < 2.0 * LEAST:
                raise Trouble(f"You said: {rig.SETUPS['C']}. But the load cell feels no cork while the motor turns. "
                              f"{rig.WHERE}")


def analyze(run: Run) -> dict:
    k, rows = run.about["settings"], []
    for settings, d in rig.parts(run, "BRAKE"):
        late = d["t"] > 0.3 * d["t"][-1]
        load, amps = felt(k, d["load_cell_mV_per_V"][late]), d["current_A"][late].mean()
        rows.append({"wanted_rpm": settings["wanted"], "rpm": float(d["actual_speed_rad_s"][late].mean() / RPM),
                     "torque": float(load.mean()), "torque_ripple": float(load.std()), "current_A": float(amps),
                     "motor_C": float(np.nanmean(d["drive_temp_C"][late]))})
    turned = [r for r in rows if abs(r["rpm"]) > 0.5 * abs(r["wanted_rpm"])]
    why = [] if rows and len(turned) == len(rows) else [
        f"the cork held the motor fast. {HAND_IN} Then loosen the nut"]
    # Both ways together: then it does not matter where the zero of the load cell is. The gear's friction takes its part
    # before the cork does, and at a small torque that is a large part
    both = []
    for rpm in sorted({abs(r["wanted_rpm"]) for r in turned}):
        pair = [r for r in turned if abs(r["wanted_rpm"]) == rpm]
        torque, amps = (float(np.mean([abs(r[name]) for r in pair])) for name in ("torque", "current_A"))
        promised = max(amps, 0.05) * k["torque_per_amp"]
        both.append({"rpm": rpm, "torque": torque, "current_A": amps, "in_the_gear": promised - torque,
                     "of_promised": (torque + k["friction"]) / promised,
                     "least": 1.0 - APART - GROWS * rpm * RPM / promised})
    far = [r for r in both if not r["least"] <= r["of_promised"] <= 1.0 + APART]
    if far:
        why.append(f"with {far[0]['rpm']:g} rpm the motor makes {far[0]['of_promised']:.2f} times the torque that its "
                   "amperes promise. Look whether the disc or the ring rubs somewhere else than on the cork, and whether "
                   "the load line hangs free. If all is well there, take `torque-constant` again")
    return {"good": not why, "why": why, "drive": run.about["drive"]["serial"], "speeds": rows, "both_ways": both,
            "friction": k["friction"], "grows": both[-1]["in_the_gear"] - both[0]["in_the_gear"] if both else None}


def say(r: dict) -> list[str]:
    both = r["both_ways"]
    lines = ([f"{v['wanted_rpm']:+5.0f} rpm: {v['torque']:+.2f} N·m (ripple {v['torque_ripple']:.2f}), "
              f"{v['current_A']:+.2f} A, motor {v['motor_C']:.0f} °C" for v in r["speeds"]]
             + [f"{v['rpm']:g} rpm, both ways together: {v['torque']:.2f} N·m at the cork and {r['friction']:.2f} N·m in "
                f"the gear are {v['of_promised']:.2f} times what {v['current_A']:.2f} A promise. {v['least']:.2f} to "
                f"{1 + APART:.2f} is fine at this speed." for v in both])
    if len(both) > 1:
        lines.append(f"From {both[0]['rpm']:g} to {both[-1]['rpm']:g} rpm the gear takes {r['grows']:.2f} N·m more. Up "
                     f"to {GROWS * (both[-1]['rpm'] - both[0]['rpm']) * RPM:.2f} is what we expect of a healthy one.")
    return lines
