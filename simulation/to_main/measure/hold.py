"""Let the robot stand at zero action, judged by the main repository's own six-heading hold gate.

    python hold.py --tree WORK/repo --out WORK/results/trial/hold --mass planned

The mass case fixes what each place of the reserve weighs (see cases.py). Everything else is drawn as in the official
panel: friction, the mass of every other body, gains, torque limits and sensor noise. "as-is" changes nothing.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--tree", type=Path, required=True, help="checkout of the main repository to measure")
parser.add_argument("--out", type=Path, required=True, help="folder for the report")
parser.add_argument("--mass", default="as-is", help="mass case, see cases.py")
parser.add_argument("--seed", type=int, default=3042)
parser.add_argument(
    "--headings", choices=("all", "0"), default="all", help="0: only straight ahead, a sixth of the time"
)


def main() -> int:
    args = parser.parse_args()
    sys.path[:0] = [str(args.tree.resolve())]
    if args.headings == "0":
        # Before the modules that copy the list. The statue reads the same at every heading, to the last digit.
        from environments.shared.curriculum import stance_heading_gate

        stance_heading_gate.HEADING_GRID_DEG = (0.0,)
    from environments.shared.scripts import stance_gate_report
    from environments.triceratops_horridus.robot.env import TriceratopsHorridusRobotEnv

    import cases

    if args.mass != "as-is":

        def ranges(self):
            out = {}
            for place, kind in cases.MASS_CASES[args.mass].items():
                planned, most = self.model.numeric(f"reserve_{place}_kg").data
                factor = {"empty": 0.0, "planned": 1.0, "most": most / planned}[kind]
                out[self.model.body(f"reserve_{place}").id] = (factor, factor)
            return out

        TriceratopsHorridusRobotEnv._randomized_mass_ranges = ranges
    args.out.mkdir(parents=True, exist_ok=True)
    sys.argv = ["stance_gate_report", "--species", "triceratops_horridus", "--embodiment", "robot", "--stage", "1"]
    trials = min(40, int(os.environ.get("BENCH_FIRST", 40)))  # see bench.py
    sys.argv += ["--zero-action", "--episodes", str(trials), "--seed", str(args.seed), "--out-dir", str(args.out)]
    return stance_gate_report.main()


if __name__ == "__main__":
    raise SystemExit(main())
