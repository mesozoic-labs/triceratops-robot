# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Write every file that is derived from robot.yaml.

    python robot/generate.py            write them
    python robot/generate.py --check    fail if one is out of date (CI runs this)

Each module in robot/generators/ has OUTPUT (a path from the repository root) and render(definition) -> str.
"""

from __future__ import annotations

import argparse
import importlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from definition import ROOT, load  # noqa: E402
from headers import lines_for, with_header  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="compare only, write nothing")
    args = parser.parse_args()
    definition = load()
    stale = []
    for source in sorted((HERE / "generators").glob("[a-z]*.py")):
        module = importlib.import_module(f"generators.{source.stem}")
        target = ROOT / module.OUTPUT
        text = with_header(module.render(definition), lines_for(module.OUTPUT))
        if target.exists() and target.read_text(encoding="utf-8") == text:
            print(f"up to date  {module.OUTPUT}")
        elif args.check:
            stale.append(module.OUTPUT)
            print(f"OUT OF DATE {module.OUTPUT}")
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(text, encoding="utf-8")
            print(f"wrote       {module.OUTPUT}")
    if stale:
        print("\nRun `python robot/generate.py` and commit the result.")
    return 1 if stale else 0


if __name__ == "__main__":
    sys.exit(main())
