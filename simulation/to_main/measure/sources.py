"""The files of the robot's repository that a training model was made from.

    python sources.py --tree WORK/repo --robot-repo /path/to/triceratops-robot --into WORK/trees/ID

The model itself is made from triceratops60.xml alone. The tables about its weight also need the parts, and those about
its controller the definition. --into keeps copies beside the frozen model, because the robot's files go on changing
while its walks are simulated.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

RECORD = "environments/triceratops_horridus/data/robot_model_provenance.json"
MODEL, BESIDE = "simulation/triceratops60.xml", ("robot/bodies.yaml", "robot/expression.yaml")
KEPT = "robot-source"
HERE = Path(__file__).resolve().parents[3]


def read(tree: Path | None, name: str) -> bytes:
    """One of the kept copies, for example robot/bodies.yaml. Without a tree it is the file of this repository."""
    return ((tree / KEPT if tree else HERE) / name).read_bytes()


def keep(tree: Path, robot_repo: Path, target: Path) -> None:
    source = json.loads((tree / RECORD).read_text(encoding="utf-8"))["source"]
    for name in (MODEL, *BESIDE):
        if source["commit"]:
            show = ["git", "-C", str(robot_repo), "show", f"{source['commit']}:{name}"]
            data = subprocess.run(show, check=True, capture_output=True).stdout
        else:
            data = (robot_repo / name).read_bytes()
        if name == MODEL and hashlib.sha256(data).hexdigest() != source["sha256"]:
            raise SystemExit(
                f"{robot_repo / name} is not the file that this model was made from. Derive the model again"
            )
        path = target / KEPT / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--robot-repo", type=Path, required=True)
    parser.add_argument("--into", type=Path, required=True)
    args = parser.parse_args()
    keep(args.tree, args.robot_repo, args.into)
