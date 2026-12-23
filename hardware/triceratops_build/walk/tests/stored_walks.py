"""The stored walk episodes as the code that stored them computes them on this machine (see ../../old_code.py)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from old_code import old_result  # noqa: E402

STORED_BY = "2958f5e1f4584cd55bc1c11da17e7d36d1d8bde2"  # a mesozoic-labs commit whose code gives every stored episode
FILES = ("sim/generated/trike60_C_closed_ankleroll.xml", "sim/generated/trike60_C_closed_capsule_fore128.xml",
         "rl/trike_env.py", "rl/gait_metrics.py", "rl/analysis/gait_pipe1.py", "rl/robustness/sweep.py",
         "walk/walk60.py", "walk/judge_walk60.py", "walk/sweep_walk60.py", "walk/fore128_walk60.py",
         "walk/fore128_slow_gait.py")
START = """import json, sys
sys.path.insert(0, "walk")
import fore128_slow_gait as SG, fore128_walk60 as F, judge_walk60 as JW
SW, S = F.SW, F.S
plant, imp = JW.JUDGED["J1"][1:]
"""


def here(episode: str, folder: Path):
    """``episode``: lines that set ``r`` with the names above."""
    return old_result(STORED_BY, FILES, START + episode + "\nprint(json.dumps(r))", folder)
