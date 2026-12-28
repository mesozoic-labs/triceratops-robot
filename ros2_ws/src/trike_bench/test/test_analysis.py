# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Analyses that the virtual board cannot prove, because it has no soft gear, no play and no weights on a hook: here the
log is made up from numbers that are known."""

import copy
import math
import shutil

import numpy as np
import pytest
from bench import Bench

from trike_bench import arm, free, leg, stops
from trike_bench.log import Run, older, read
from trike_bench.robot import RIG

GEAR, RIG_GIVES, PLAY = 0.0067, 0.0044, 0.05      # degrees per N·m of the gear and of the rig at 110 mm, and degrees


@pytest.fixture(scope="module")
def sweep(tmp_path_factory):
    """A run of `gear` from the virtual board, whose gear does not give at all."""
    bench = Bench(tmp_path_factory.mktemp("gear"), 1)
    bench.know("direction", "torque_per_amp", "motion")
    bench.run("gear", bench="arm", answers={"Which hole": "110"})
    return read(next((bench.folder / "runs").iterdir()))


def with_soft_gear(run, hole, rng):
    """The same run with a gear that gives and has play, on a rig that gives. The motor's sensor sits at the rotor."""
    run = copy.deepcopy(run)
    run.samples["load_cell_mV_per_V"] = run["load_cell_mV_per_V"] * run.about["settings"]["lever_m"] * 1000 / hole
    run.about["settings"]["lever_m"] = hole / 1000
    torque = arm.torque_of(run, run["load_cell_mV_per_V"])
    gives = GEAR + RIG_GIVES / (1.0 if hole == 110 else 2.0)        # half at the outer hole, says cad/rig/README.md
    angle = np.radians(gives * torque + 0.5 * PLAY * np.sign(torque))
    run.samples["actual_pos_rad"] = angle + rng.normal(0.0, 5e-6, len(torque))
    return run


def test_old_runs_are_found_without_their_recordings(sweep, tmp_path):
    """Two hours of `hold` take seconds to read. A tool that did so while the motor has power would lose its permit."""
    shutil.copytree(sweep.folder, tmp_path / sweep.folder.name, ignore=shutil.ignore_patterns("*.csv"))
    (old,) = older(tmp_path, "gear", [sweep.about["made_on"]], sweep.about["drive"]["serial"])
    assert not older(tmp_path, "gear", ["another computer"], sweep.about["drive"]["serial"])
    assert old.result["deg_per_Nm"] == sweep.result["deg_per_Nm"]


def test_gear_and_play_from_both_holes(sweep):
    rng, results = np.random.default_rng(1), []
    for hole in (110, 160):
        run = with_soft_gear(sweep, hole, rng)
        result = arm.analyze_gear(run)
        assert result["good"], result["why"]
        assert result["hole_mm"] == hole
        assert result["play_deg"] == pytest.approx(PLAY, abs=0.004)
        results.append(Run(run.folder, run.about, run.samples, run.events, result))
    both = arm.both_holes(results[1].result, results[:1])
    assert both["gear_deg_per_Nm"] == pytest.approx(GEAR, abs=0.0004)
    assert both["rig_deg_per_Nm"] == pytest.approx(RIG_GIVES / 2.0, abs=0.0004)
    assert both["reads"] == "rotor"
    assert both["gear_stiffness_Nm_per_rad"] == pytest.approx(math.degrees(1.0) / GEAR, rel=0.06)
    assert arm.say_gear(both)


def cell_run(newton, zero=0.013, kinked=0.0):
    weights = [0.0, 5.02, 10.11, 19.87, 0.0]
    reading = [zero + 0.001 + kg * 9.80665 / newton * (1.0 + (kinked if kg > 15 else 0.0)) for kg in weights]
    events = [{"t_us": 0, "event": "ZERO", "details": f"kg=0.0 reading={zero}"}]
    events += [{"t_us": i + 1, "event": "WEIGHT", "details": f"kg={kg} reading={r}"}
               for i, (kg, r) in enumerate(zip(weights, reading))]
    return Run(None, {"settings": {}}, {}, events)


def test_load_cell():
    sheet = RIG["load_cell"]["rated_load"] / RIG["load_cell"]["rated_output_mv_per_v"]
    good = arm.analyze_cell(cell_run(1.02 * sheet))
    assert good["good"], good["why"]
    assert good["newton_per_mV_per_V"] == pytest.approx(1.02 * sheet, rel=1e-3)
    assert good["zero"] == pytest.approx(0.013)
    for bad, why in ((cell_run(-sheet), "swapped"), (cell_run(2.0 * sheet), "50 kg"),
                     (cell_run(sheet, kinked=0.02), "straight line")):
        result = arm.analyze_cell(bad)
        assert not result["good"] and any(why in w for w in result["why"]), result
        assert arm.say_cell(result)


def test_every_analysis_can_speak_of_nothing():
    """A run that somebody ended at once must not crash the program that looks at it."""
    empty = Run(None, {"profile": "bench", "settings": {"times": 3, "button": "red button"}, "drive": {"model": "X4"}},
                {name: np.array([]) for name in ("t_us", "actual_speed_rad_s", "status", "joint", "current_A")}, [])
    for module, analyze, say in ((stops, stops.analyze, stops.say), (free, free.analyze_direction, free.say_direction),
                                 (leg, leg.analyze_zero, leg.say_zero)):
        result = analyze(copy.deepcopy(empty))
        assert not result.get("good", False), module.__name__
        assert isinstance(say(result), list), module.__name__
