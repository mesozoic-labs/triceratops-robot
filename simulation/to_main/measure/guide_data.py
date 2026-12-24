"""The main repository's data/robot_guide_panels.json and its table in ROBOT_PILOT.md, filled from the bench.

    python guide_data.py --tree WORK/repo --results WORK/results --model ID [--check N]

guide_panels.py of the main repository makes the same file by itself, in about an hour of processor time. The bench has
rolled these episodes already. --check N rolls N of every filling with that script and compares them, number by number.
If episodes are missing it says so, writes nothing and ends with exit code 3.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tomllib
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--tree", type=Path, required=True)
parser.add_argument("--results", type=Path, required=True)
parser.add_argument("--model", required=True)
parser.add_argument("--check", type=int, default=0)

#: The names of the bench for the panels and fillings of guide_panels.py.
PANELS = {"follow": "follow", "locomote": "locomote", "follow, fresh seeds": "wide"}
CASES = {
    "empty": "empty",
    "planned": "planned",
    "full": "full",
    "back and tail full": "tail-and-back",
    "head full": "head-only",
}


class Missing(Exception):
    pass


def rows(path: Path, count: int) -> list[dict]:
    found = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    if len(found) != count or len({r["seed"] for r in found}) != count:
        raise Missing(f"{path} holds {len(found)} episodes, {count} are needed")
    return [
        {
            "seed": r["seed"],
            "passed": r["passed"],
            "reasons": r["reasons"],
            "fell": not r["survived"],
            "speed_mps": r["speed_along"],
            "alternation": r["alternation"],
            "hottest": r["hottest"],
            "load": r["hottest_load"],
            "load_1s": r["hottest_1s"],
        }
        for r in sorted(found, key=lambda r: r["seed"])
    ]


def main() -> int:
    args = parser.parse_args()
    tree, old, new = args.tree.resolve(), args.results / "old", args.results / args.model
    sys.path.insert(0, str(tree))
    from environments.shared.plant_contract import current_plant_identity
    from environments.triceratops_horridus.scripts import guide_panels as main_repo

    try:
        for case in CASES.values():
            for name, mine in PANELS.items():
                rows(new / case / f"{mine}.jsonl", main_repo.PANELS[name][2])
    except Missing as what:
        print(f"{main_repo.RESULTS.name} and its table are not written: {what}")
        return 3
    if args.check:
        for filling, case in CASES.items():
            for panel, first in (("follow, fresh seeds", 80000), ("locomote", 3042)):
                subprocess.run(
                    [
                        sys.executable,
                        str(Path(__file__).with_name("check_guide_panels.py")),
                        str(tree),
                        str(new / case),
                        filling,
                        panel,
                        str(first),
                        str(args.check),
                    ],
                    check=True,
                )

    def panels(folder: Path) -> dict:
        return {
            name: main_repo.summary(rows(folder / f"{mine}.jsonl", main_repo.PANELS[name][2]))
            for name, mine in PANELS.items()
        }

    masses = json.loads((new / "model.json").read_text())["masses"]
    was = json.loads((old / "model.json").read_text())["masses"]
    was = was.get("planned", was["as-is"])  # a robot without a mass reserve walks as it is
    versions = tomllib.loads((old.resolve().parents[1] / "old/configs/plant_versions.toml").read_text(encoding="utf-8"))
    before = versions["plants"]["triceratops_horridus"]["robot"]["physics_revision"]
    identity = current_plant_identity(main_repo.ROBOT)
    results = {
        "schema": main_repo.SCHEMA,
        **main_repo.ROBOT.record(),
        "physics_revision": identity.physics_revision,
        "policy_interface_revision": identity.policy_interface_revision,
        "physics_sha256": identity.physics_sha256,
        "simulation_only": True,
        "reference": {"name": f"Revision {before}", "kg": round(was["kg"], 3), "panels": panels(old / "panels")},
        "fillings": {
            name: {"kg": round(masses[case]["kg"], 3), "panels": panels(new / case)} for name, case in CASES.items()
        },
    }
    target = tree / main_repo.RESULTS.relative_to(main_repo.FOLDER.parents[1])
    target.write_text(json.dumps(results, indent=1, allow_nan=False) + "\n", encoding="utf-8")
    report = tree / main_repo.REPORT.relative_to(main_repo.FOLDER.parents[1])
    report.write_text(main_repo.with_table(report.read_text(encoding="utf-8"), results), encoding="utf-8")
    print(f"wrote {target} and the table in {report.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
