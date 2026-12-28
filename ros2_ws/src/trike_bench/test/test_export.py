# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The file for the training project. Its data here are made by a formula, so that we know what has to come out."""

import csv
import json
import os
import sys

import numpy as np
import pytest
import yaml

from trike_bench import export
from trike_bench.board import Trouble
from trike_bench.log import EVENTS, SAMPLES

VOLTS, PER_AMP, LOSSES = 48.0, 1.8, (2.0, 0.12, 0.1, 0.08, 0.12)      # W: always, by torque², speed², power out, in
FRICTION = 0.4


def make_run(folder, name, seed, seconds=6.0, profile="leg", per_amp=PER_AMP, joint="rl_flexion", **more):
    """A swinging joint, and in its last second one that holds. The motor tells its torque before its friction."""
    place = folder / name
    place.mkdir(parents=True)
    t = np.arange(0.0, seconds, 0.002)
    swing = t < seconds - 1.0
    speed = np.where(swing, (7.0 + seed) * np.sin(4.0 * t), 0.0)
    torque = np.where(swing, (16.0 - 2 * seed) * np.sin(4.0 * t + 1.2), 4.0 + seed)
    power = torque * speed
    loss = (LOSSES[0] + LOSSES[1] * torque ** 2 + LOSSES[2] * speed ** 2
            + np.where(power > 0, LOSSES[3], -LOSSES[4]) * power)
    told = torque + FRICTION * np.sign(speed)
    values = {"t_us": (1e6 * t).astype(int), "joint": joint, "node": 9, "bus": 1, "status": "ACTIVE",
              "actual_speed_rad_s": speed, "torque_drive_Nm": told, "current_A": told / per_amp, "bus_V": VOLTS,
              "bus_signed_A": (power + loss) / VOLTS + 0.1} | more
    with (place / "samples.csv").open("w", newline="", encoding="utf-8") as file:
        rows = csv.writer(file)
        rows.writerow(SAMPLES)
        for i in range(len(t)):
            rows.writerow([v[i] if isinstance(v := values.get(c, ""), np.ndarray) else v for c in SAMPLES])
    (place / "events.csv").write_text(",".join(EVENTS) + "\n", encoding="utf-8")
    known = {joint: {"drive": "V9", "torque_per_amp": per_amp, "error": 0.02 * per_amp, "friction": FRICTION,
                     "friction_error": 0.05}}
    (place / "run.yaml").write_text(yaml.safe_dump({"synthetic": True, "profile": profile, "known": known}), "utf-8")


@pytest.fixture
def plan(tmp_path):
    make_run(tmp_path, "one", 0)
    make_run(tmp_path, "two", 1)
    content = {
        "species": "triceratops_horridus", "embodiment": "robot", "physics_revision": 2, "hardware_digest": "unknown",
        "hardware_id": "formula", "ambient_c": 22.0, "soc": 1.0, "dt_s": 0.02, "excluded_loads": ["computer"],
        "groups": [{
            "id": "knee", "component": "X4", "actuators": ["rl_flexion", "rr_flexion"], "mount": "hind leg",
            "enclosure": "open", "source": "a formula",
            "tolerances": {"phase_a": 0.3, "bus_a": 0.1, "loss_w": 3.0, "case_c": 5.0, "winding_c": 5.0},
            **{split: [{"run": run, "joint": "rl_flexion", "kind": kind, "others_a": 0.1}
                       for kind in ("hold", "acceleration", "braking")]
               for split, run in (("fit", "one"), ("validation", "two"))}}]}
    path = tmp_path / "export.yaml"
    path.write_text(yaml.safe_dump(content), encoding="utf-8")
    return path


def change(path, **values):
    content = yaml.safe_load(path.read_text(encoding="utf-8"))
    content.update(values)
    path.write_text(yaml.safe_dump(content), encoding="utf-8")


def test_the_file(plan, tmp_path):
    export.write(plan, tmp_path / "out.json")
    bundle = json.loads((tmp_path / "out.json").read_text(encoding="utf-8"))
    assert bundle["schema"] == "mesozoic.robot-bench/v1" and bundle["evidence"] == "synthetic"
    for split in ("fit", "validation"):
        trials = {t["kind"]: t for t in bundle["groups"][0][split]}
        assert set(trials) == {"hold", "acceleration", "braking"}
        for kind, t in trials.items():
            torque, speed, amps, volts, loss = (np.array(t[k]) for k in ("torque_nm", "speed_rad_s", "bus_a",
                                                                         "voltage_v", "loss_w"))
            assert len({len(torque), len(speed), len(amps), len(volts), len(loss), len(t["phase_a"])}) == 1
            power = torque * speed
            assert {"hold": (speed == 0), "acceleration": power > 0, "braking": power < 0}[kind].all()
            assert np.abs(volts * amps - power - loss).max() < 1.5
            wanted = LOSSES[0] + LOSSES[1] * torque ** 2 + LOSSES[2] * speed ** 2
            wanted += np.where(power > 0, LOSSES[3], -LOSSES[4]) * power
            assert np.abs(loss - wanted).max() < 1.5
            assert np.abs(np.array(t["phase_a"]) - np.abs(torque) / PER_AMP).max() < 0.1 + FRICTION / PER_AMP
            assert "less the 0.4 N·m" in t["torque_from"] and "divided by 1.8 N·m per ampere" in t["phase_from"]
            # Nobody knows which way it holds at rest. And 2 % of the torque per ampere, up to 3 % that grow with the load
            wrong = (FRICTION if kind == "hold" else 0.05) + 0.05 * np.abs(torque).mean()
            assert t["torque_error_nm"] == pytest.approx(wrong, abs=0.03)


@pytest.mark.parametrize(("per_amp", "rms"), [(1.8, 1.0), (1.65, 1.0), (1.8 / 2 ** 0.5, 2 ** -0.5), (1.4, 2 ** -0.5)])
def test_amperes_are_rms(tmp_path, per_amp, rms):
    """The training project works out the heat from them. A motor that counts peak amperes would seem to lose twice as
    much."""
    make_run(tmp_path, "one", 0, per_amp=per_amp)
    t = export.trial(tmp_path, {"run": "one", "joint": "rl_flexion", "kind": "hold"}, 0.02, 25.0, "X4")
    assert np.mean(t["phase_a"]) == pytest.approx(rms * 4.0 / per_amp, rel=1e-3)
    assert ("peak" in t["phase_from"]) == (rms < 1.0)


@pytest.mark.parametrize("kind", ["hold", "acceleration"])
def test_two_swapped_wires_at_the_current_sensor(tmp_path, kind):
    """Every loss became 0, without a word."""
    make_run(tmp_path, "one", 0, bus_signed_A=-0.5)
    with pytest.raises(Trouble, match="Wires 112 and 113 are swapped"):
        export.trial(tmp_path, {"run": "one", "joint": "rl_flexion", "kind": kind}, 0.02, 25.0, "X4")


def test_the_load_cell_counts_where_there_is_one(tmp_path):
    make_run(tmp_path, "one", 0, joint="dut", profile="bench", bus_signed_A="", torque_measured_Nm=3.7, case_C=30.0)
    t = export.trial(tmp_path, {"run": "one", "kind": "hold", "supply_a": 0.4}, 0.02, 25.0, "X4")
    assert np.mean(t["torque_nm"]) == pytest.approx(3.7) and t["torque_from"] == "load cell at the output"


@pytest.mark.parametrize("typed", [4.0, 0.004])
def test_amperes_of_the_supply_that_cannot_be_right(tmp_path, typed):
    """Somebody types them into the plan, and all heat of the training project rests on them."""
    make_run(tmp_path, "one", 0, joint="dut", profile="bench", bus_signed_A="", torque_measured_Nm=3.7, case_C=30.0)
    with pytest.raises(Trouble, match="supply_a cannot be right. The supply would have given"):
        export.trial(tmp_path, {"run": "one", "kind": "hold", "supply_a": typed}, 0.02, 25.0, "X4")


def test_friction_that_nobody_knows(tmp_path):
    make_run(tmp_path, "one", 0)
    about = tmp_path / "one/run.yaml"
    about.write_text(yaml.safe_dump({"synthetic": True, "profile": "leg"}), encoding="utf-8")
    entry = {"run": "one", "joint": "rl_flexion", "kind": "acceleration"}
    with pytest.raises(Trouble, match="friction_nm"):
        export.trial(tmp_path, dict(entry), 0.02, 25.0, "X4")
    assert export.trial(tmp_path, entry | {"friction_nm": 0.4}, 0.02, 25.0, "X4")["torque_nm"]


def test_nothing_is_made_up(plan, tmp_path):
    content = yaml.safe_load(plan.read_text(encoding="utf-8"))
    change(plan, ambient_c=None)
    with pytest.raises(Trouble, match="ambient_c"):
        export.export(plan)
    change(plan, ambient_c=22.0)
    # the leg as it is: its sensor never sees a current that flows back
    samples = tmp_path / "one/samples.csv"
    at = SAMPLES.index("bus_signed_A")
    rows = list(csv.reader(samples.open(encoding="utf-8")))
    with samples.open("w", newline="", encoding="utf-8") as file:
        csv.writer(file).writerows([rows[0], *([*r[:at], str(max(float(r[at]), 0.0)), *r[at + 1:]] for r in rows[1:])])
    with pytest.raises(Trouble, match="no current flows back"):
        export.export(plan)
    # the motor rig: no sensor at all
    with samples.open("w", newline="", encoding="utf-8") as file:
        csv.writer(file).writerows([rows[0], *([*r[:at], "", *r[at + 1:]] for r in rows[1:])])
    content["groups"][0]["fit"][0] |= {"supply_a": 0.4}
    change(plan, **content)
    with pytest.raises(Trouble, match="no current from the 48 V supply"):
        export.export(plan)


@pytest.mark.skipif("TRIKE_TRAINING_PROJECT" not in os.environ, reason="the training project is another repository")
def test_the_training_project_takes_it(plan, tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "dont_write_bytecode", True)
    monkeypatch.syspath_prepend(os.environ["TRIKE_TRAINING_PROJECT"])
    from environments.shared.robot_calibration import fit_calibration
    from environments.shared.tests.test_robot_calibration import TRIKE

    export.write(plan, tmp_path / "out.json")
    bundle = json.loads((tmp_path / "out.json").read_text(encoding="utf-8"))
    bundle.pop("hardware_digest")           # only a file with real measurements has to have it
    fitted = fit_calibration(bundle, TRIKE, 2)["groups"][0]["electrical"]["coefficients"]
    assert fitted["phase_a_per_nm"] == pytest.approx(1.0 / PER_AMP, rel=0.02)
    assert list(fitted.values())[:5] == pytest.approx(LOSSES, rel=0.15)
