"""Print the short name under which the walks of a checkout's robot are kept.

    python model_id.py WORK/repo [--among WORK/trees]

It is the checksum of the robot model. If the scripted walk or the settings of its episodes differ from those that main
had when this bundle began, a checksum of them follows after a dash. So results of two robots or two walks never mix.

--among looks for a frozen model that has the same numbers, but for noise in the last digits, as another computer or
another version of the CAD may leave. Then its name is printed, because its walks are as good for this one.
"""

import argparse
import hashlib
import json
import math
import re
import tomllib
from pathlib import Path

ASSET = "environments/triceratops_horridus/robot/assets/triceratops_horridus_robot.xml"
WALK = "environments/triceratops_horridus/robot/reference.py"
RECIPES = "configs/triceratops_horridus/robot"
#: The walk "heavy-four-beat/v3+per-physics-step-target-ramp" and its settings at main ea308d8.
MAIN_WALK = "bdc7f3eef4144508d14ea98eeb76e819312612aaab648324aa94c92bb94bce7d"
MAIN_SETTINGS = "2605bce52a5e"
#: Numbers count as the same within a millionth, and below this size (kg·m², m, kg, rad) always.
RELATIVE, NOTHING = 1e-6, 1e-9
NUMBER = re.compile(r"[-+]?\d+\.?\d*(?:[eE][-+]?\d+)?")


def body(tree: Path) -> bytes:
    """The model without its first line, which only names where the file came from."""
    data = (Path(tree) / ASSET).read_bytes()
    first, _, rest = data.partition(b"\n")
    return rest if first.lstrip().startswith(b"<!--") and first.rstrip().endswith(b"-->") else data


def asset_id(tree: Path) -> str:
    """This id stands in the record of every walk."""
    return hashlib.sha256(body(tree)).hexdigest()[:16]


def walk_id(tree: Path) -> str:
    """The rest of the name: empty for main's walk with main's settings."""
    walk = hashlib.sha256((Path(tree) / WALK).read_bytes()).hexdigest()
    recipes = {
        path.stem: tomllib.loads(path.read_text(encoding="utf-8")).get("env")
        for path in sorted((Path(tree) / RECIPES).glob("*.toml"))
    }
    settings = hashlib.sha256(json.dumps(recipes, sort_keys=True).encode()).hexdigest()[:12]
    if (walk, settings) == (MAIN_WALK, MAIN_SETTINGS):
        return ""
    return "-" + hashlib.sha256((walk + settings).encode()).hexdigest()[:6]


def model_id(tree: Path) -> str:
    return asset_id(tree) + walk_id(tree)


def same_numbers(a: Path, b: Path) -> bool:
    one, other = (body(tree).decode("utf-8") for tree in (a, b))
    if NUMBER.sub("#", one) != NUMBER.sub("#", other):
        return False
    return all(
        math.isclose(float(x), float(y), rel_tol=RELATIVE, abs_tol=NOTHING)
        for x, y in zip(NUMBER.findall(one), NUMBER.findall(other))
    )


def known(tree: Path, trees: Path) -> str:
    """The name of a frozen model with the same numbers and the same walk, or the name that this one gets."""
    name = model_id(tree)
    if (trees / name).exists():
        return name
    for frozen in sorted(trees.iterdir()) if trees.exists() else []:
        if (
            (frozen / ASSET).exists()
            and frozen.name == model_id(frozen)
            and walk_id(frozen) == walk_id(tree)
            and same_numbers(tree, frozen)
        ):
            return frozen.name
    return name


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("tree", type=Path)
    parser.add_argument("--among", type=Path, help="folder with frozen models")
    args = parser.parse_args()
    print(known(args.tree, args.among) if args.among else model_id(args.tree))
