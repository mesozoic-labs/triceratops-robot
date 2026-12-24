"""export: runs of the bench as one file for the training project, format mesozoic.robot-bench/v1.

That project fits the losses and the warming of a motor to it, and compares them with what the policy asks for. You say
in a plan which runs count for what: bench_data/README.md shows one. Nothing is filled in here that nobody measured.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from .board import Trouble
from .book import load
from .log import Run, read

SCHEMA = "mesozoic.robot-bench/v1"
TOP = ("species", "embodiment", "physics_revision", "hardware_digest", "hardware_id", "ambient_c", "soc",
       "excluded_loads")
GROUP = ("id", "component", "actuators", "mount", "enclosure", "source", "tolerances")
KINDS = ("hold", "acceleration", "braking", "motion", "cooling")
STILL = 0.02        # rad/s, slower than this is standing still: the drives count in steps
GAP = 25            # rows that noise may take out of a stretch


def blocks(run: Run, columns: dict[str, np.ndarray], dt: float, whole: bool = True) -> dict[str, np.ndarray]:
    """The mean of every stretch of dt seconds, because the format wants one even step. `whole`: the run belongs
    together from its first to its last sample. Otherwise only the stretches count that are full."""
    index = np.floor(run.seconds / dt + 1e-9).astype(int)
    count = np.bincount(index)
    if whole and (count == 0).any():
        raise Trouble(f"{run.folder.name} has gaps longer than {dt:g} s. Choose a longer `dt_s` in the plan.")
    full = count > 0 if whole else count > 0.9 * count.max()
    return {k: np.bincount(index, weights=v)[full] / count[full] for k, v in columns.items()}


def part(run: Run, kind: str) -> np.ndarray:
    """Which samples belong to this kind of trial."""
    torque, speed = run["torque_drive_Nm"], run["actual_speed_rad_s"]
    works = run["status"] == "ACTIVE"
    if kind == "hold":
        return works & (np.abs(speed) < STILL) & (np.abs(torque) > 0.5)
    if kind == "cooling":
        return (run["status"] == "OFF") & (run["t_us"] > run["t_us"][works].max())
    power = torque * speed
    return works & (power > 0.0 if kind == "acceleration" else power < 0.0 if kind == "braking" else True)


def trial(folder: Path, entry: dict, dt: float, ambient: float) -> dict:
    """One trial of the plan: {run: folder, joint: rl_pitch or dut, kind: hold, …}."""
    kind = entry["kind"]
    if kind not in KINDS:
        raise Trouble(f"`{kind}` is no kind of trial. There are: {', '.join(KINDS)}.")
    whole = read(folder / entry["run"])
    if whole.about["synthetic"]:
        entry["synthetic"] = True
    run = whole.of(entry.get("joint", "dut"))
    if not len(run["t_us"]):
        raise Trouble(f"{entry['run']} has no samples of {entry.get('joint', 'dut')}.")
    inside = part(run, kind)
    if not inside.any():
        raise Trouble(f"{entry['run']} has nothing that is `{kind}`.")
    # Heat needs every moment in between: the longest stretch without a gap. Loads alone do not.
    whole_stretch = kind in ("hold", "motion", "cooling")
    if whole_stretch:
        at = np.flatnonzero(inside)
        longest = max(np.split(at, np.flatnonzero(np.diff(at) > GAP) + 1), key=len)
        inside = (np.arange(len(inside)) >= longest[0]) & (np.arange(len(inside)) <= longest[-1])
    run = Run(run.folder, run.about, {k: v[inside] for k, v in run.samples.items()}, run.events)
    # Tests that take an hour are recorded with ten rows a second
    dt = max(dt, round(2.0 * float(np.median(np.diff(run.seconds))), 3)) if len(run["t_us"]) > 1 else dt
    found = {"id": f"{entry['run']}/{entry.get('joint', 'dut')}/{kind}", "kind": kind, "dt_s": dt, "ambient_c": ambient}
    case = "case_C" if whole.about["profile"] == "bench" else "plate_C"
    if kind == "cooling":
        mean = blocks(run, {"case": run[case]}, dt)
        return found | {"loss_w": [0.0] * (len(mean["case"]) - 1), "case_c": mean["case"].tolist()}
    volts, amps = run["bus_V"], run["bus_signed_A"]
    if np.isnan(amps).all() and "supply_a" in entry:
        if kind != "hold":
            raise Trouble("One number for the supply's current is only true while the motor stands still (hold).")
        amps = np.full(len(volts), float(entry["supply_a"]))
    if np.isnan(amps).any():
        raise Trouble(f"{entry['run']} has no current from the 48 V supply. The motor rig does not measure it. For a "
                      "`hold` write into the plan what the supply showed for this motor alone: supply_a.")
    if kind == "braking" and not (amps < 0.0).any():
        raise Trouble(f"{entry['run']}: the motor brakes, but no current flows back. The leg's sensor sits in front of "
                      "the clamp's diode and cannot see it. This kind needs a sensor in the lead of the motor itself.")
    speed, torque = run["actual_speed_rad_s"], run["torque_drive_Nm"]
    amps = amps - float(entry.get("others_a", 0.0))         # what flows into the other motors and into the board
    mean = blocks(run, {"torque_nm": torque, "speed_rad_s": np.zeros(len(speed)) if kind == "hold" else speed,
                        "voltage_v": volts, "phase_a": np.abs(run["current_A"]), "bus_a": amps,
                        "power": torque * speed, "case": run[case]}, dt, whole_stretch)
    mean["loss_w"] = np.maximum(mean["voltage_v"] * mean["bus_a"] - mean.pop("power"), 0.0)
    warm = mean.pop("case")
    if kind in ("hold", "motion") and not np.isnan(warm).any():
        found["case_c"] = [*warm.tolist(), float(warm[-1])]
    return found | {k: v.tolist() for k, v in mean.items()}


def export(plan_path: Path) -> dict:
    """The whole file. The plan lies in the folder with the runs that it names."""
    plan = load(plan_path)
    missing = [k for k in (*TOP, "groups") if not isinstance(plan, dict) or plan.get(k) in (None, "", [])]
    if missing:
        raise Trouble(f"{plan_path} does not say: {', '.join(missing)}.")
    bundle = {"schema": SCHEMA, "load_frame": "joint_output"} | {k: plan[k] for k in TOP}
    synthetic, groups = False, []
    for group in plan["groups"]:
        gaps = [k for k in GROUP if not group.get(k)] + [k for k in ("fit", "validation") if not group.get(k)]
        if gaps:
            raise Trouble(f"Group {group.get('id', '?')} in {plan_path} does not say: {', '.join(gaps)}.")
        made = {k: group[k] for k in GROUP} | {"limits_c": group.get("limits_c", {})}
        for split in ("fit", "validation"):
            made[split] = [trial(plan_path.parent, e, float(plan.get("dt_s", 0.02)), float(plan["ambient_c"]))
                           for e in group[split]]
            synthetic = synthetic or any(e.get("synthetic") for e in group[split])
        groups.append(made)
    bundle["evidence"] = "synthetic" if synthetic else "bench"
    return bundle | {"groups": groups}


def write(plan_path: Path, out: Path) -> dict:
    bundle = export(plan_path)

    def clean(value):
        if isinstance(value, float):
            if not math.isfinite(value):
                raise Trouble("There is a gap in the measured values. Choose another run.")
            return round(value, 6)
        if isinstance(value, dict):
            return {k: clean(v) for k, v in value.items()}
        return [clean(v) for v in value] if isinstance(value, list) else value

    out.write_text(json.dumps(clean(bundle)), encoding="utf-8")
    return bundle
