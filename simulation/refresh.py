# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Brings everything in this folder up to date after a change in the design, and tests it.

    python -m simulation.refresh

If a drawn part or the place of a part has changed, the robot is weighed again first. That takes a few minutes and needs
the CAD packages (cad/README.md) in the same environment. Everything else needs simulation/requirements.txt only.

The firmware's virtual board takes its legs from the same masses. Its tests need a C++ compiler, so they are not run
here: the last line says how.
"""

from __future__ import annotations

import subprocess
import sys

from simulation.bodies import ROOT, moved_on

PICTURE = ["curious", "bow", "yawn", "sit"]                 # in README.md, two in a row
STEPS = [["robot/generate.py"], ["-m", "simulation.changes"],
         ["-m", "simulation.view", "--picture", "simulation/robot.png", *PICTURE],
         ["-m", "pytest", "-q", "simulation/tests", "robot/tests"]]


def main() -> int:
    old = moved_on()
    for step in ([["-m", "simulation.bodies"]] if old else []) + STEPS:
        print(f"\n> python {' '.join(step)}", flush=True)
        if subprocess.run([sys.executable, *step], cwd=ROOT).returncode:
            if "--picture" not in step:
                return 1
            print("No picture. Without a screen put MUJOCO_GL=egl or MUJOCO_GL=osmesa in front of the command.")
    print("\nDone. If robot/bodies.yaml has changed, test the firmware with the new legs too, in the folder firmware:\n"
          "  cmake --workflow --preset host")
    return 0


if __name__ == "__main__":
    sys.exit(main())
