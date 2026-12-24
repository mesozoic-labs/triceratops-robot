"""Does main's guide_panels.py give the same numbers as the fast bench?

    python check_guide_panels.py WORK/trees/ID WORK/results/ID/planned planned follow 3042 2

The arguments are the checkout, the folder with the finished panels, the filling, the panel ("follow", "locomote" or
"follow, fresh seeds"), the first seed and the number of episodes. It fails when the walks are not the same: then
something in main has changed them since they were simulated, or they were simulated with another model.
"""

import json
import sys
import time
from pathlib import Path

tree, out, filling, panel, first, count = sys.argv[1:7]
sys.path.insert(0, tree)
from environments.triceratops_horridus.scripts import guide_panels

name = {"follow": "follow", "locomote": "locomote", "follow, fresh seeds": "wide"}[panel]
started = time.process_time()
rows = guide_panels.roll(filling, panel, range(int(first), int(first) + int(count)))
slow = time.process_time() - started
bench = {row["seed"]: row for row in map(json.loads, (Path(out) / f"{name}.jsonl").read_text().splitlines())}


def missing(number: float | None) -> bool:
    return number is None or number != number


STALE = "walks differently now than in these results. Delete them and let it walk again"
worst = 0.0
for a in rows:
    b = bench[a["seed"]]
    theirs = (b["passed"], b["reasons"], not b["survived"], b["hottest"])
    if (a["passed"], a["reasons"], a["fell"], a["hottest"]) != theirs:
        raise SystemExit(f"{filling}, {panel}, seed {a['seed']}: {STALE}\n{a}\n{b}")
    pairs = {"speed_mps": "speed_along", "alternation": "alternation", "load": "hottest_load", "load_1s": "hottest_1s"}
    for key, other in pairs.items():
        if missing(a[key]) or missing(b[other]):
            worst = max(worst, float("inf") if missing(a[key]) != missing(b[other]) else 0.0)
        else:
            worst = max(worst, abs(a[key] - b[other]))
print(
    f"{filling}, {panel}: {len(rows)} episodes, largest difference {worst:.3g}, "
    f"{slow / len(rows):.1f} s of processor time each"
)
if worst > 1e-3:  # rounding alone makes about 1e-9
    raise SystemExit(f"{filling}, {panel}: {STALE}")
