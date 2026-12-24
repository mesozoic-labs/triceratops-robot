"""Do the loop in C and the loop in Python give the same record, bit by bit? Usage: check_inner.py TREE PANEL SEED..."""

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

tree, panel, *seeds = sys.argv[1:]
sys.path[:0] = [str(Path(tree).resolve())]
sys.argv = ["bench.py", "--tree", tree, "--out", ".", panel]
import bench
import lean

args = SimpleNamespace(tree=Path(tree), out=Path("."), mass="as-is", robot_repo=Path(__file__).resolve().parents[3])
compiled, records = lean.INNER, {}
for inner in (None, compiled):
    lean.INNER = inner
    _, roll = bench.make(panel, args)
    for seed in seeds:
        t = time.process_time()
        record = json.dumps(roll(int(seed)), allow_nan=True)
        records.setdefault(seed, []).append(record)
        print(seed, "C" if inner else "Python", round(time.process_time() - t, 2), "s CPU", flush=True)
different = [seed for seed, (a, b) in records.items() if a != b]
print("all the same" if not different else f"DIFFERENT: {different}")
raise SystemExit(bool(different))
