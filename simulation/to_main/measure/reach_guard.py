"""How close can a front and a hind lower leg come with the targets that the training model allows?

    python reach_guard.py --tree WORK/repo

Seen from the side, between the lines from knee to ankle, as the robot's own controller measures it. The body is level
and the roll joints stand at zero, where both legs of a side lie in one plane.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np


def nearest(model: mujoco.MjModel, steps: int = 41) -> tuple[float, list[float]]:
    """The shortest distance in meters over the whole reach of pitch and flexion, and the four angles in degrees."""
    data = mujoco.MjData(model)
    ends = {}
    for leg in ("fl", "rl"):
        pitch, flexion = (model.actuator(f"{leg}_{kind}").id for kind in ("pitch", "flexion"))
        joints = [model.jnt_qposadr[model.actuator_trnid[a, 0]] for a in (pitch, flexion)]
        grids = [np.linspace(*model.actuator_ctrlrange[a], steps) for a in (pitch, flexion)]
        knee, ankle = model.body(f"{leg}_lower_link").id, model.body(f"{leg}_foot").id
        points, angles = [], []
        for p in grids[0]:
            for f in grids[1]:
                mujoco.mj_resetData(model, data)
                data.qpos[joints] = p, f
                mujoco.mj_kinematics(model, data)
                points.append((data.xpos[knee][[0, 2]].copy(), data.xpos[ankle][[0, 2]].copy()))
                angles.append((p, f))
        ends[leg] = np.array(points), np.degrees(angles)
    front, hind = ends["fl"][0], ends["rl"][0]
    best, where = np.inf, None
    for i, (knee, ankle) in enumerate(front):
        apart = _apart(knee, ankle, hind[:, 0], hind[:, 1])
        j = int(apart.argmin())
        if apart[j] < best:
            best, where = float(apart[j]), [*ends["fl"][1][i], *ends["rl"][1][j]]
    return best, [round(float(a), 1) for a in where]


def _apart(a: np.ndarray, b: np.ndarray, c: np.ndarray, d: np.ndarray) -> np.ndarray:
    """From the segment a-b to each of the segments c-d. 0 where they cross."""

    def to(p, q, r):
        along = r - q
        t = np.clip(((p - q) * along).sum(-1) / (along * along).sum(-1), 0, 1)
        return np.linalg.norm(p - (q + t[..., None] * along), axis=-1)

    def side(p, q, r):
        return (q[..., 0] - p[..., 0]) * (r[..., 1] - p[..., 1]) - (q[..., 1] - p[..., 1]) * (r[..., 0] - p[..., 0])

    gap = np.min([to(a, c, d), to(b, c, d), to(c, a, b), to(d, a, b)], axis=0)
    cross = (side(a, b, c) * side(a, b, d) < 0) & (side(c, d, a) * side(c, d, b) < 0)
    return np.where(cross, 0.0, gap)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tree", type=Path, required=True)
    args = parser.parse_args()
    asset = args.tree / "environments/triceratops_horridus/robot/assets/triceratops_horridus_robot.xml"
    print(
        "%.1f mm at pitch and flexion %s degrees, front then hind"
        % ((lambda r: (1000 * r[0], r[1]))(nearest(mujoco.MjModel.from_xml_path(str(asset)))))
    )
