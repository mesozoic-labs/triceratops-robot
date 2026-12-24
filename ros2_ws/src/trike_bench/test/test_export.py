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


def make_run(folder, name, seed, seconds=6.0, profile="leg"):
    """A swinging joint, and in its last second one that holds."""
    place = folder / name
    place.mkdir(parents=True)
    t = np.arange(0.0, seconds, 0.002)
    swing = t < seconds - 1.0
    speed = np.where(swing, (7.0 + seed) * np.sin(4.0 * t), 0.0)
    torque = np.where(swing, (16.0 - 2 * seed) * np.sin(4.0 * t + 1.2), 4.0 + seed)
    power = torque * speed
    loss = (LOSSES[0] + LOSSES[1] * torque ** 2 + LOSSES[2] * speed ** 2
            + np.where(power > 0, LOSSES[3], -LOSSES[4]) * power)
    values = {"t_us": (1e6 * t).astype(int), "joint": "rl_flexion", "node": 9, "bus": 1, "status": "ACTIVE",
              "actual_speed_rad_s": speed, "torque_drive_Nm": torque, "current_A": torque / PER_AMP, "bus_V": VOLTS,
              "bus_signed_A": (power + loss) / VOLTS + 0.1}
    with (place / "samples.csv").open("w", newline="", encoding="utf-8") as file:
        rows = csv.writer(file)
        rows.writerow(SAMPLES)
        for i in range(len(t)):
            rows.writerow([v[i] if isinstance(v := values.get(c, ""), np.ndarray) else v for c in SAMPLES])
    (place / "events.csv").write_text(",".join(EVENTS) + "\n", encoding="utf-8")
    (place / "run.yaml").write_text(yaml.safe_dump({"synthetic": True, "profile": profile}), encoding="utf-8")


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
    content["groups"][0]["fit"][0] |= {"supply_a": 0.7}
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
