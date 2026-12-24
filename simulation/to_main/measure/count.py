"""How many walks the plan of all_panels.py has, and how many are still missing.

python count.py --results WORK/results --model ID
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import all_panels
import bench

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--results", type=Path, required=True)
parser.add_argument("--model", required=True)


def names(groups):
    return [panel for group in groups for panel in bench.GROUPS.get(group, [group])]


def main() -> None:
    args = parser.parse_args()
    folder = args.results / args.model
    for title, plan in {"--short": all_panels.WALKS, "all": all_panels.WALKS + all_panels.MORE}.items():
        total = there = 0
        wishes = [*plan, ("stiffer", all_panels.STIFFER)]
        for case, panel in {(case, panel) for case, groups in wishes for panel in names(groups)}:
            path, wanted = folder / case / f"{panel}.jsonl", len(bench.PANELS[panel][1])
            total += wanted
            there += min(wanted, len(path.read_text().splitlines())) if path.exists() else 0
        hours = (total - there) * 4.5 / 3600
        print(f"{title}: {total} walks, {total - there} missing, about {hours:.1f} hours of processor time")
    print(f"causes: {16 * len(all_panels.CAUSES)} walks")


if __name__ == "__main__":
    main()
