# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Checks of the shared robot definition. Run from the root of the repository: python -m pytest robot/tests

The feet are checked here with a small kinematic model of their own, written apart from the firmware's and from ROS 2's.
"""

import copy
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from robot import link as link_file  # noqa: E402
from robot.definition import DefinitionError, check, config_hash, load, profile_slots  # noqa: E402

D = load()
JOINTS = {j["name"]: j for j in D["joints"]}
FOOT = D["geometry"]["foot"]
SHIN_HALF_WIDTH = 0.018


# --- the file itself -------------------------------------------------------------------------------------------------

def changed(path: str, value):
    """A copy of the definition with one value replaced. path looks like "joints.3.node"."""
    data = copy.deepcopy(D)
    *parents, last = [int(p) if p.isdigit() else p for p in path.split(".")]
    target = data
    for key in parents:
        target = target[key]
    target[last] = value
    return data


@pytest.mark.parametrize("path, value", [
    ("joints.3.node", 1),                       # the same CAN ID twice
    ("joints.3.bus", 1),                        # five drives on one bus
    ("joints.0.torque_limit", 25.0),            # above 70 % of the drive's peak
    ("joints.1.soft_deg", [-39, 36]),           # the firmware's limit behind the rubber stop
    ("joints.6.stop_deg", [-18.5, 24]),         # a stop outside the range the policy was trained in
    ("joints.0.output_normal", [0, 1, 0]),      # a drive that does not turn about its joint
    ("geometry.hind.rod_length", 0.100),        # not a parallelogram any more
    ("geometry.fore.upper_length", 0.160),      # the older 160 mm foreleg
    ("chassis.origin_height", 0.330),           # feet above the floor
    ("bus_voltage.trip", 56.0),                 # above what the drives survive
    ("controller.pins.fan", 2),                 # a pin used twice
    ("profiles.bench.limits.torque.X6", 61.0),  # more than the drive can do: then it is no limit
    ("profiles.bench.limits.jump.X4", 22.0),    # a jump beyond the limit
    ("profiles.bench.limits.rise_time", 0.0),   # the torque of the rig would jump again
    ("profiles.bench.limits.first_torque.X4", 6.0),  # too much for a drive that nobody has measured
])
def test_a_wrong_value_is_refused(path, value):
    with pytest.raises(DefinitionError):
        check(changed(path, value))


def test_a_stronger_drive_in_a_hind_leg_gets_no_more_than_the_leg_stands():
    knee = next(i for i, j in enumerate(D["joints"]) if j["name"] == "rl_flexion")
    stronger = changed(f"joints.{knee}.drive", "X6")
    stronger["joints"][knee]["torque_limit"] = D["leg_strength"]["hind"]
    check(stronger)
    stronger["joints"][knee]["torque_limit"] += 0.1
    with pytest.raises(DefinitionError):
        check(stronger)


def test_the_motor_rig_gets_no_more_than_its_parts_were_calculated_for():
    parts = json.loads((ROOT / "cad/rig/constants.json").read_text())
    limits = D["profiles"]["bench"]["limits"]
    for drive in D["drives"]:
        assert limits["torque"][drive] == parts["most_torque"][drive]
        assert limits["jump"][drive] == parts["most_jump"][drive]


def test_fingerprint_follows_the_design_but_not_the_progress():
    assert config_hash(changed("measured", True)) == config_hash(changed("status", "bench")) == config_hash(D)
    assert config_hash(changed("joints.0.torque_limit", 20.0)) != config_hash(D)


def test_generated_files_are_up_to_date():
    run = subprocess.run([sys.executable, "robot/generate.py", "--check"], cwd=ROOT, capture_output=True, text=True)
    assert run.returncode == 0, run.stdout + run.stderr


def test_profiles():
    assert [s["node"] for s in profile_slots(D, "leg")] == [JOINTS[n]["node"] for n in ("rl_roll", "rl_pitch", "rl_flexion")]
    assert len(profile_slots(D, "robot")) == 12


def test_messages_fit_together():
    link_file.load()


@pytest.mark.skipif(not shutil.which("g++"), reason="needs g++")
def test_firmware_header_compiles_without_warnings(tmp_path):
    source = tmp_path / "t.cpp"
    source.write_text('#include "trike/robot_config.hpp"\n#include "trike/link_messages.hpp"\nint main() { return 0; }\n')
    run = subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-fsyntax-only",
                          f"-I{ROOT}/firmware/core/include", str(source)], capture_output=True, text=True)
    assert run.returncode == 0, run.stderr


# --- the pushrod -----------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("end, joint", [("fore", "fl_flexion"), ("hind", "rl_flexion")])
def test_pushrod_keeps_its_length_and_its_angle(end, joint):
    """Both cranks turn together, so the rod keeps its length. Its angle to the crank never falls below 40 degrees."""
    g = D["geometry"][end]
    drive, knee = np.array(g["drive_axis"]), np.array(g["knee"])
    along = (knee - drive) / np.linalg.norm(knee - drive)
    normal = np.array([-along[1], along[0]])
    for flexion in np.radians(np.linspace(*JOINTS[joint]["stop_deg"], 84)):
        crank = g["crank_radius"] * (np.cos(flexion) * normal + np.sin(flexion) * along)
        rod = (knee + crank) - (drive + crank)
        assert np.linalg.norm(rod) == pytest.approx(g["rod_length"], abs=2e-5)
        angle = math.degrees(math.acos(abs(rod @ crank) / np.linalg.norm(rod) / g["crank_radius"]))
        assert angle > 40


# --- do the feet meet? -----------------------------------------------------------------------------------------------

def turn(axis: str, angle: np.ndarray) -> np.ndarray:
    c, s, one, zero = np.cos(angle), np.sin(angle), np.ones_like(angle), np.zeros_like(angle)
    rows = ([[one, zero, zero], [zero, c, -s], [zero, s, c]] if axis == "x"
            else [[c, zero, s], [zero, one, zero], [-s, zero, c]])
    return np.stack([np.stack(r, -1) for r in rows], -2)


def leg_points(leg: str, angles: dict) -> dict:
    """Knee, ankle and both ends of the sole's centre line in the chassis frame, for many poses at once."""
    base = D["legs"][leg]
    g = D["geometry"][base["end"]]
    sign = {k: sum(JOINTS[f"{leg}_{k}"]["axis"]) for k in ("roll", "pitch", "flexion")}

    def at(rotation, x, y, z):
        return np.einsum("nij,j->ni", rotation, np.array([x, y, z], float))

    r = turn("x", sign["roll"] * angles["roll"])
    hip = np.array(base["hip"]) + at(r, 0, base["side"] * D["geometry"]["leg_plane_offset"], 0)
    r = r @ turn("y", sign["pitch"] * angles["pitch"])
    knee = hip + at(r, g["knee"][0], 0, g["knee"][1])
    r = r @ turn("y", sign["flexion"] * angles["flexion"])
    ankle = knee + at(r, g["ankle"][0], 0, g["ankle"][1])
    r = r @ turn("y", angles["ankle"])
    half, down = FOOT["sole_straight"] / 2, -FOOT["sole_centre_below_ankle"]
    return {"knee": knee, "ankle": ankle, "toe": ankle + at(r, half, 0, down), "heel": ankle + at(r, -half, 0, down)}


def segment_gap(p1, q1, p2, q2):
    """Distance between two line segments, for many pairs at once."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = (d1 * d1).sum(-1), (d2 * d2).sum(-1), (d2 * r).sum(-1)
    c, b = (d1 * r).sum(-1), (d1 * d2).sum(-1)
    det = a * e - b * b
    safe = np.where(det > 1e-12, det, 1)
    s = np.where(det > 1e-12, np.clip((b * f - c * e) / safe, 0, 1), 0)
    t = np.clip((b * s + f) / e, 0, 1)
    s = np.clip((t * b - c) / a, 0, 1)
    return np.linalg.norm(p1 + d1 * s[:, None] - p2 - d2 * t[:, None], axis=-1)


def foot_gap(one: dict, other: dict) -> np.ndarray:
    """Smallest air gap between two lower legs: sole to sole, and the sole of each to the shin of the other."""
    radius = FOOT["sole_radius"]
    return np.minimum.reduce([
        segment_gap(one["toe"], one["heel"], other["toe"], other["heel"]) - 2 * radius,
        segment_gap(one["toe"], one["heel"], other["knee"], other["ankle"]) - radius - SHIN_HALF_WIDTH,
        segment_gap(one["knee"], one["ankle"], other["toe"], other["heel"]) - radius - SHIN_HALF_WIDTH])


def poses(leg: str, limit: str, count: int, rng, corner: dict) -> dict:
    """Random poses. Half of them crowd into the corner where a clash is expected: joint -> which end of its range."""
    out = {}
    for joint in ("roll", "pitch", "flexion", "ankle"):
        low, high = np.radians(FOOT["ankle_range_deg"] if joint == "ankle" else JOINTS[f"{leg}_{joint}"][limit])
        out[joint] = rng.uniform(low, high, count)
        if joint in corner:
            near = np.abs(rng.normal(0, 0.12 * (high - low), count // 2))
            out[joint][:count // 2] = np.clip(low + near if corner[joint] == 0 else high - near, low, high)
    return out


@pytest.mark.parametrize("left, right", [("fl", "fr"), ("rl", "rr")])
def test_left_and_right_feet_never_meet(left, right):
    """Even with both inward roll stops fully squashed and both legs stretched."""
    rng = np.random.default_rng(3)
    corner = {"roll": 0, "flexion": 0}
    gap = foot_gap(*(leg_points(leg, poses(leg, "hard_deg", 300_000, rng, corner)) for leg in (left, right)))
    assert gap.min() > 0.005


def side_view_distance(one: dict, other: dict) -> np.ndarray:
    """leg_clash_guard's own measure: distance of the two knee-to-ankle lines in the x-z plane."""
    a, b, c, d = (p[:, [0, 2]] for p in (one["knee"], one["ankle"], other["knee"], other["ankle"]))

    def point_to_line(p, start, end):
        along = end - start
        t = np.clip(((p - start) * along).sum(-1) / (along * along).sum(-1), 0, 1)
        return np.linalg.norm(p - start - along * t[:, None], axis=-1)

    def side(p, q, r):
        return (q[:, 0] - p[:, 0]) * (r[:, 1] - p[:, 1]) - (q[:, 1] - p[:, 1]) * (r[:, 0] - p[:, 0])

    apart = np.minimum.reduce([point_to_line(a, c, d), point_to_line(b, c, d), point_to_line(c, a, b), point_to_line(d, a, b)])
    crossing = (side(a, b, c) * side(a, b, d) < 0) & (side(c, d, a) * side(c, d, b) < 0)
    return np.where(crossing, 0, apart)


@pytest.mark.parametrize("limit", ["soft_deg", "hard_deg"])
def test_clash_guard_keeps_front_and_hind_foot_apart(limit):
    rng = np.random.default_rng(4)
    front = leg_points("fl", poses("fl", limit, 400_000, rng, {"pitch": 1, "flexion": 0}))
    hind = leg_points("rl", poses("rl", limit, 400_000, rng, {"pitch": 0, "flexion": 0}))
    gap, allowed = foot_gap(front, hind), side_view_distance(front, hind) >= D["leg_clash_guard"]["min_distance"]
    assert (gap < 0).any(), "the sample must contain clashes, or this test proves nothing"
    assert gap[allowed].min() > 0.010


def test_clash_guard_leaves_walking_alone():
    """Feet 120 mm forward and back of the hip at every phase, on the floor and lifted by 40 mm."""
    def bend(fore: bool, x: float, drop: float) -> tuple[float, float]:
        g = D["geometry"]["fore" if fore else "hind"]
        side, a, b = g["knee"][0], -g["knee"][1], -g["ankle"][1]
        l1, l2, r, sign = g["upper_length"], g["lower_length"], math.hypot(x, drop), 1 if fore else -1
        alpha = math.acos((l1 * l1 + r * r - l2 * l2) / (2 * l1 * r))
        beta = math.acos((r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2))
        return (math.atan2(side, a) - math.atan2(x, drop) + sign * alpha,
                beta - math.atan2(abs(side), a) - math.atan2(abs(side), b))

    steps = [(x, lift) for x in np.linspace(-0.12, 0.12, 13) for lift in (0.0, 0.04)]

    def points(leg: str, fore: bool, drop: float) -> dict:
        angles = np.array([bend(fore, x, drop - lift) for x, lift in steps])
        zero = np.zeros(len(steps))
        p = leg_points(leg, {"roll": zero, "pitch": angles[:, 0], "flexion": angles[:, 1], "ankle": zero})
        assert np.allclose(p["ankle"][:, 0] - D["legs"][leg]["hip"][0], [x for x, _ in steps], atol=1e-6)
        return p

    front, hind = points("fl", True, 0.244), points("rl", False, 0.284)
    n = len(steps)
    every_front = {k: np.repeat(v, n, 0) for k, v in front.items()}
    every_hind = {k: np.tile(v, (n, 1)) for k, v in hind.items()}
    assert side_view_distance(every_front, every_hind).min() > D["leg_clash_guard"]["min_distance"] + 0.05
