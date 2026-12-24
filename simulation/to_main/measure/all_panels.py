"""Every simulated walk and stand of one model, two jobs at a time.

    python all_panels.py --tree WORK/trees/ID --old WORK/old --results WORK/results walks [--short]
    python all_panels.py --tree WORK/trees/ID --old WORK/old --results WORK/results causes
    python all_panels.py --tree WORK/trees/ID --old WORK/old --results WORK/results holds
    python all_panels.py --tree WORK/old --old WORK/old --results WORK/results old

WORK is the folder that setup.sh makes. The results of a model stand in results/ID, so that an older model's results are
never mixed with them. "old" is the robot before the bundle, with which report.py compares. Its results stand in
results/old. Finished episodes are not rolled again: after an interruption the same command goes on where it stopped.

--short rolls the walks that decide: every filling of the mass reserve on the official panels, all errors and
disturbances with the planned parts, and the hardest of them with the worst filling. Enough while a design still
changes. The bundle itself takes them all.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from model_id import ASSET, model_id

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--tree", type=Path, required=True)
parser.add_argument("--results", type=Path, required=True)
parser.add_argument("--robot-repo", type=Path, default=Path(__file__).resolve().parents[3])
parser.add_argument("--jobs", type=int, default=2)
parser.add_argument("--old", type=Path, required=True, help="checkout with the old robot")
parser.add_argument("--short", action="store_true", help="only the walks that decide")
parser.add_argument("what", choices=("walks", "causes", "holds", "masses", "old"))

OFFICIAL = ("follow", "locomote", "wide")
#: The errors and disturbances that trouble the robot most.
HARDEST = ("push-1", "push-1-by-speed", "stiffness-60", "payload-2kg", "bad-build", "bumps-20mm", "gestures", "zero-1")
#: In this order: what decides comes first.
WALKS = [
    ("planned", OFFICIAL),
    ("full", OFFICIAL),
    ("tail-and-back", OFFICIAL),
    ("planned", ("gestures", "gestures-standing", "zeros")),
    ("empty", OFFICIAL),
    ("head-only", OFFICIAL),
    ("planned", ("conditions",)),
    ("planned", ("floors", "top-speed")),
    ("tail-and-back", HARDEST),
]
#: Without --short also these, the filling with the warmest drives first.
MORE = [
    ("tail-and-back", ("conditions",)),
    ("tail-and-back", ("floors", "zeros", "gestures")),
    ("full", ("conditions",)),
    ("full", ("floors", "zeros", "gestures", "gestures-standing")),
    ("empty", ("conditions",)),
    ("head-only", ("conditions",)),
]
#: The old robot, with its parts as planned if its model knows a mass reserve.
OLD = (*OFFICIAL, "zeros", "conditions", "floors", "gestures", "gestures-standing")
#: Run once more with a walk that is stiffer by the same share as the new robot is heavier. Its stiffness was chosen for
#: the old robot, so this says whether the walk is only too soft for the new weight.
STIFFER = ("stiffness-60", "push-1", "normal")
#: The training's own draw of the reserve at all six headings, then each filling. The statue reads the same at every
#: heading to the last digit, so one heading is enough for the fillings.
HOLDS = [("as-is", "all"), ("planned", "0"), ("full", "0"), ("empty", "0"), ("tail-and-back", "0"), ("head-only", "0")]
#: The rows of report.py's table "causes" that are worth their time on every new design.
CAUSES = [
    "old",
    "new",
    "old, scaled to the new weight",
    "new, scaled to the old weight",
    "new, leg parts 30 % lighter",
    "new, center of mass 10 mm forward",
    "new, leg parts 30 % lighter, center of mass 10 mm forward",
    "new, X6 at the hind knees",
    "new, stiffer by its extra weight",
    "new, all feet 10 mm back",
    "new, front end 4 mm higher",
    "new, front end 8 mm higher",
    "new, center of mass 10 mm forward, front end 4 mm higher",
    "new, leg parts 30 % lighter, center of mass 10 mm forward, front end 4 mm higher",
]


def masses(tree: Path) -> dict:
    """What the robot weighs with each filling of the reserve, and where its center of mass sits over the feet."""
    import mujoco

    import cases

    out = {}
    for case in ("as-is", *cases.MASS_CASES):
        env = SimpleNamespace(model=mujoco.MjModel.from_xml_path(str(tree / ASSET)))
        model = env.model
        if case != "as-is" and not cases.has_reserve(model):
            continue
        cases.fill(env, case)
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        torso = model.body("torso").id
        feet = [data.xpos[model.body(f"{leg}_foot").id][0] for leg in ("fl", "fr", "rl", "rr")]
        out[case] = {
            "kg": round(float(model.body_subtreemass[torso]), 3),
            "center_ahead_of_feet_mm": round(1000 * float(data.subtree_com[torso][0] - sum(feet) / 4), 1),
            "center_height_mm": round(1000 * float(data.subtree_com[torso][2]), 1),
        }
    return out


def usual(found: dict) -> str:
    """How full the reserve is in the walks that count: as planned. A model without a reserve walks as it is."""
    return "planned" if "planned" in found else "as-is"


def stiffer(tree: Path, old: Path, kg: float) -> int:
    """The walk's stiffness in N·m/rad, raised by the same share as the weight."""
    sys.path.insert(0, str(tree))
    from environments.triceratops_horridus.robot.reference import WALK_KP

    before = masses(old)
    return round(WALK_KP * kg / before[usual(before)]["kg"])


def run(name: str, command: list[str], logs: Path) -> tuple[str, int]:
    logs.mkdir(parents=True, exist_ok=True)
    started = time.time()
    with (logs / f"{name}.log").open("a") as log:
        code = subprocess.run([sys.executable, *command], cwd=HERE, stdout=log, stderr=subprocess.STDOUT).returncode
    print(f"{time.strftime('%H:%M:%S')} {name}: exit {code} after {(time.time() - started) / 60:.0f} min", flush=True)
    return name, code


def main() -> int:
    args = parser.parse_args()
    tree = args.tree.resolve()
    if (args.what == "old") != (tree == args.old.resolve()):
        parser.error("old is for the checkout with the old robot, everything else for the new one")
    out = args.results.resolve() / ("old" if args.what == "old" else model_id(tree))
    out.mkdir(parents=True, exist_ok=True)
    record = {"model": model_id(tree), "masses": masses(tree)}
    provenance = tree / "environments/triceratops_horridus/data/robot_model_provenance.json"
    record["source"] = json.loads(provenance.read_text())["source"] if provenance.exists() else None
    (out / "model.json").write_text(json.dumps(record, indent=1) + "\n")
    jobs = []
    if args.what == "walks":
        for case, panels in WALKS if args.short else WALKS + MORE:
            jobs.append(
                (
                    f"{case} {' '.join(panels)}",
                    [
                        "bench.py",
                        "--tree",
                        str(tree),
                        "--out",
                        str(out / case),
                        "--mass",
                        case,
                        "--robot-repo",
                        str(args.robot_repo.resolve()),
                        *panels,
                    ],
                )
            )
        stiffness = stiffer(tree, args.old.resolve(), record["masses"]["planned"]["kg"])
        jobs.append(
            (
                f"stiffer {' '.join(STIFFER)}",
                [
                    "bench.py",
                    "--tree",
                    str(tree),
                    "--out",
                    str(out / "stiffer"),
                    "--mass",
                    "planned",
                    "--walk-kp",
                    str(stiffness),
                    "--robot-repo",
                    str(args.robot_repo.resolve()),
                    *STIFFER,
                ],
            )
        )
    elif args.what == "causes":
        for name in CAUSES:
            jobs.append(
                (
                    f"cause {name}",
                    [
                        "causes.py",
                        "--tree",
                        str(tree),
                        "--old",
                        str(args.old.resolve()),
                        "--out",
                        str(out / "causes"),
                        name,
                    ],
                )
            )
    elif args.what == "holds":
        for case, headings in HOLDS:
            if (out / "hold" / case / "hold_heading_report.json").exists():
                continue
            jobs.append(
                (
                    f"hold {case}",
                    [
                        "hold.py",
                        "--tree",
                        str(tree),
                        "--out",
                        str(out / "hold" / case),
                        "--mass",
                        case,
                        "--headings",
                        headings,
                    ],
                )
            )
    elif args.what == "old":
        jobs.append(
            (
                "panels",
                [
                    "bench.py",
                    "--tree",
                    str(tree),
                    "--out",
                    str(out / "panels"),
                    "--mass",
                    usual(record["masses"]),
                    "--robot-repo",
                    str(args.robot_repo.resolve()),
                    *OLD,
                ],
            )
        )
        if not (out / "hold_official" / "hold_heading_report.json").exists():
            jobs.append(("hold", ["hold.py", "--tree", str(tree), "--out", str(out / "hold_official")]))
    failed = []
    with ThreadPoolExecutor(args.jobs) as pool:
        for name, code in pool.map(lambda job: run(*job, out / "logs"), jobs):
            # The hold's exit code 1 says "gate failed", which is a result and stands in its report.
            report = out / ("hold_official" if name == "hold" else f"hold/{name[5:]}") / "hold_heading_report.json"
            if code and name.startswith("hold") and report.exists():
                print(f"{name}: the official standing test is not passed. See {report.with_suffix('.txt')}")
            elif code:
                failed.append(name)
    if failed:
        print("did not finish:", ", ".join(failed))
    return int(bool(failed))


if __name__ == "__main__":
    raise SystemExit(main())
