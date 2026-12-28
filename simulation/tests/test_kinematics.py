# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Do simulation, firmware and training model mean the same place when they name the same three angles?

And the other half of the question: do the limits of the design keep the simulated legs off each other?
"""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest
import yaml

from robot.definition import load
from robot.generators import mujoco_model
from simulation import december

ROOT = Path(__file__).resolve().parents[2]
CORE = ROOT / "firmware" / "core"
ROBOT = load()
LEGS = list(ROBOT["legs"])
JOINTS = {j["name"]: j for j in ROBOT["joints"]}
KINDS = ("roll", "pitch", "flexion")
GOOD = 1e-4                         # m: a tenth of a millimeter

PROGRAM = """
#include <cstdio>
#include "trike/kinematics.hpp"
int main() {
  float a[12];
  while (true) {
    for (float& v : a) if (std::scanf("%f", &v) != 1) return 0;
    trike::LegPose p[4];
    for (int i = 0; i < 4; ++i) {
      p[i] = trike::forward(trike::config::kLegs[i], {a[3 * i], a[3 * i + 1], a[3 * i + 2]});
      std::printf("%.7f %.7f %.7f %.7f %.7f %.7f ", p[i].knee.x, p[i].knee.y, p[i].knee.z, p[i].ankle.x, p[i].ankle.y,
                  p[i].ankle.z);
    }
    std::printf("%.7f %.7f\\n", trike::side_view_distance(p[0], p[2]), trike::side_view_distance(p[1], p[3]));
  }
}
"""


@pytest.fixture(scope="module")
def model() -> mj.MjModel:
    return mj.MjModel.from_xml_path(str(ROOT / mujoco_model.OUTPUT))


def limits(which: str) -> np.ndarray:
    """Lowest and highest angle of the twelve leg joints in radians, in the order of the firmware."""
    return np.radians([[JOINTS[f"{leg}_{kind}"][which][end] for leg in LEGS for kind in KINDS] for end in (0, 1)])


@pytest.fixture(scope="module")
def poses() -> np.ndarray:
    """Leg angles in radians, one row for each pose: 5000 anywhere between the stops, and every joint at its stops."""
    low, high = limits("stop_deg")
    rng = np.random.default_rng(60)
    corners = np.where(rng.integers(0, 2, (1000, 12)), low, high)
    return np.vstack([rng.uniform(low, high, (5000, 12)), corners])


@pytest.fixture(scope="module")
def firmware(poses, tmp_path_factory) -> np.ndarray:
    """The same poses through the program that runs on the Teensy: knee and ankle of each leg, then the guard."""
    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        pytest.skip("no C++ compiler here")
    folder = tmp_path_factory.mktemp("firmware")
    (folder / "main.cpp").write_text(PROGRAM)
    subprocess.run([compiler, "-std=c++17", "-O1", f"-I{CORE / 'include'}", str(folder / "main.cpp"),
                    str(CORE / "src" / "kinematics.cpp"), "-o", str(folder / "poses")], check=True)
    asked = "\n".join(" ".join(f"{v:.9g}" for v in row) for row in poses)
    out = subprocess.run([str(folder / "poses")], input=asked, capture_output=True, text=True, check=True).stdout
    return np.array([[float(v) for v in line.split()] for line in out.splitlines()])


def pose_legs(m: mj.MjModel, d: mj.MjData, row: np.ndarray) -> None:
    """Puts the leg angles into the model with the chassis at the origin and everything else at zero."""
    d.qpos[:] = m.qpos0
    d.qpos[:3] = 0
    for i, leg in enumerate(LEGS):
        for k, kind in enumerate(KINDS):
            d.qpos[m.joint(f"{leg}_{kind}").qposadr[0]] = row[3 * i + k]


def test_feet_are_where_the_firmware_thinks_they_are(model, poses, firmware):
    d, worst = mj.MjData(model), 0.0
    for row, there in zip(poses, firmware):
        pose_legs(model, d, row)
        mj.mj_kinematics(model, d)
        for i, leg in enumerate(LEGS):
            knee, ankle = d.body(f"{leg}_lower_link").xpos, d.body(f"{leg}_foot").xpos
            worst = max(worst, np.abs(np.r_[knee, ankle] - there[6 * i:6 * i + 6]).max())
    assert worst < GOOD, f"{1000 * worst:.4f} mm"


def test_feet_are_where_the_training_model_had_them(model, poses):
    data = yaml.safe_load(december.DATA.read_text(encoding="utf-8"))
    old = mj.MjModel.from_xml_string(mujoco_model.model(data["robot"], data["expression"], data, data["meshes"]))
    one, two, worst = mj.MjData(model), mj.MjData(old), 0.0
    for row in poses:
        for m, d in ((model, one), (old, two)):
            pose_legs(m, d, row)
            mj.mj_kinematics(m, d)
        for leg in LEGS:
            for of in ("lower_link", "foot"):
                worst = max(worst, np.abs(one.body(f"{leg}_{of}").xpos - two.body(f"{leg}_{of}").xpos).max())
            worst = max(worst, np.abs(one.site(f"{leg}_toe").xpos - two.site(f"{leg}_toe").xpos).max())
    assert worst < GOOD, f"{1000 * worst:.4f} mm"


# --- does anything touch? ---------------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def touching(model) -> tuple[np.ndarray, list[set[tuple[str, str]]]]:
    """8000 poses up to where metal meets metal, ankles anywhere: the guard's distance, and which shapes touch."""
    low, high = limits("hard_deg")
    rng = np.random.default_rng(110)
    rows = rng.uniform(low, high, (8000, 12))
    at_stops = rng.random(rows.shape) < 0.4
    rows = np.where(at_stops, np.where(rng.random(rows.shape) < 0.5, low, high), rows)
    guard, pairs, d = [], [], mj.MjData(model)
    for row in rows:
        pose_legs(model, d, row)
        d.qpos[2] = 5                                                       # far above the floor
        for leg, angle in zip(LEGS, rng.uniform(*np.radians(ROBOT["geometry"]["foot"]["ankle_range_deg"]), 4)):
            d.joint(f"{leg}_ankle").qpos[0] = angle
        mj.mj_kinematics(model, d)
        mj.mj_comPos(model, d)
        mj.mj_collision(model, d)
        guard.append(min(side_view(d, "fl", "rl"), side_view(d, "fr", "rr")))
        pairs.append({tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name))) for c in d.contact[:d.ncon]})
    return np.array(guard), pairs


def side_view(d: mj.MjData, one: str, other: str) -> float:
    """Distance between two lower legs seen from the side. Worked out in small steps, unlike the firmware does it."""
    def points(leg: str) -> np.ndarray:
        knee, ankle = (d.body(f"{leg}_{part}").xpos[[0, 2]] for part in ("lower_link", "foot"))
        return knee + np.linspace(0, 1, 41)[:, None] * (ankle - knee)
    return float(np.linalg.norm(points(one)[:, None] - points(other)[None], axis=2).min())


def test_limits_and_guard_keep_the_legs_apart(touching):
    guard, pairs = touching
    kept = guard >= ROBOT["leg_clash_guard"]["min_distance"]
    assert kept.sum() > 5000
    hit = {pair for ok, found in zip(kept, pairs) if ok for pair in found}
    assert not hit, hit


def test_without_the_guard_front_and_hind_legs_would_touch(touching):
    """So the shapes can meet, and the test above means something. Left and right never do, whatever the angles."""
    hit = {pair for found in touching[1] for pair in found}
    assert ("fl_sole", "rl_sole") in hit
    assert all({a[:2], b[:2]} in ({"fl", "rl"}, {"fr", "rr"}) for a, b in hit), hit
