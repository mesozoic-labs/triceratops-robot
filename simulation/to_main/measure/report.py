"""Tables from the finished panels: old robot against new robot, side by side.

    python report.py --results WORK/results --model ID                            print every table
    python report.py --results WORK/results --model ID --into FILE [FILE...]      fill the marked blocks of these files
    python report.py --results WORK/results --model ID --json summary.json        the same numbers for programs

ID is what model_id.py prints. The old robot's results stand in results/old, the new one's in results/ID. The frozen
checkouts that they came from are WORK/old and WORK/trees/ID.

A block in a file starts with <!-- BEGIN GENERATED: name --> and ends with <!-- END GENERATED: name -->. The names are
the keys of TABLES. Whatever depends on the robot's weight comes from here, sentences too. A table that lacks a panel
says so; it never leaves the panel out silently. A panel counts when all its episodes are there. --partial shows
unfinished ones too, only on the screen.

What a program cannot write stands between <!-- BY HAND for model ID --> and <!-- END BY HAND -->. When the robot has
changed since somebody wrote it, --into puts a warning in front of it and names the place. Whoever reads it again and
puts the new ID into the mark gets rid of the warning.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import tomllib
from collections import Counter
from math import comb
from pathlib import Path

import numpy as np

import sources
from bench import PANELS
from model_id import ASSET

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--results", type=Path, required=True)
parser.add_argument("--model", required=True)
parser.add_argument("--into", type=Path, nargs="+", default=[])
parser.add_argument("--json", type=Path)
parser.add_argument("--only", nargs="+", help="print only these tables")
parser.add_argument("--partial", action="store_true", help="also show panels that are not finished, only on the screen")
parser.add_argument("--robot-repo", type=Path, default=Path(__file__).resolve().parents[3])

#: The errors and disturbances of "What the walk tolerates" in ROBOT_PILOT.md, rebuilt from its text.
ZEROS = {
    "zero-0.25": "Joint zeros off by up to 0.25°",
    "zero-0.5": "Joint zeros off by up to 0.5°",
    "zero-1": "Joint zeros off by up to 1°",
}
CONDITIONS = {
    "normal": "Normal",
    "friction-0.25": "Friction 0.25",
    "friction-0.4": "Friction 0.4",
    "friction-1.2": "Friction 1.2",
    "delay-30ms": "Commands 30 ms late",
    "delay-50ms": "Commands 50 ms late",
    "force-70": "Torque limits at 70 %",
    "stiffness-60": "Stiffness at 60 %",
    "payload-2kg": "2 kg more on the trunk",
    "inertia-2.7": "Rotors 2.7 times as heavy, all but the front knees",
    "bad-build": "Rotors 2.7 times as heavy, zeros off by up to 1°, friction 1.2",
    "push-0.5": "Pushes at half the capture speed, every 5 s",
    "push-1": "Pushes at the capture speed, every 5 s",
    "push-1-by-speed": "Pushes at the capture speed, less torque the faster a drive turns",
    "board-control": "Torques worked out on the board: 150 N·m/rad, 3 ms late",
}
FLOORS = {
    "bumps-5mm": "Bumps up to 5 mm",
    "bumps-10mm": "Bumps up to 10 mm",
    "bumps-20mm": "Bumps up to 20 mm",
    "rolling-3deg": "Rolling ground, up to 3°",
    "rolling-6deg": "Rolling ground, up to 6°",
}
#: How causes.py calls a change, how the table calls it, and how a sentence does.
CAUSES = {
    "old": ("Old robot", ""),
    "new": ("New robot", ""),
    "old, scaled to the new weight": ("Old robot, every part heavier until it weighs as much as the new one", ""),
    "new, scaled to the old weight": ("New robot, every part lighter until it weighs as much as the old one", ""),
    "new, leg parts 30 % lighter": (
        "New robot, all parts of the legs but the drives 30 % lighter",
        "legs 30 % lighter, not counting the drives",
    ),
    "new, center of mass 10 mm forward": (
        "New robot, center of mass 10 mm further forward",
        "a center of mass 10 mm further forward",
    ),
    "new, center of mass 10 mm back": (
        "New robot, center of mass 10 mm further back",
        "a center of mass 10 mm further back",
    ),
    "new, X4 at the front elbows, center of mass 24 mm ahead": (
        "New robot, the smaller X4 at the front knees instead of the X6, center of mass 24 mm ahead",
        "the smaller X4 at the front knees",
    ),
    "new, X6 at the hind knees, center of mass 26 mm ahead": (
        "New robot, the larger X6 at the hind knees instead of the X4, center of mass 26 mm ahead",
        "the larger X6 at the hind knees",
    ),
    "new, trunk with today's electric parts, center of mass 26 mm ahead": (
        "New robot, 2 kg more in the trunk, as with the electric parts chosen so far, center of mass 26 mm ahead",
        "electric parts as chosen so far, 2 kg heavier",
    ),
    "new, stiffer by its extra weight": (
        "New robot, a walk that is stiffer by the same share as the robot is heavier",
        "a walk that is stiffer by the same share as the robot is heavier",
    ),
    "new, all feet 10 mm back": ("New robot, all feet 10 mm further back", "all feet 10 mm further back"),
    "new, front end 4 mm higher": (
        "New robot, the walk carries its front end 4 mm higher",
        "a walk that carries its front end 4 mm higher",
    ),
    "new, front end 8 mm higher": (
        "New robot, the walk carries its front end 8 mm higher",
        "a walk that carries its front end 8 mm higher",
    ),
}
CASES = {
    "empty": "empty",
    "planned": "with the planned parts",
    "full": "whole reserve",
    "tail-and-back": "only tail and back full",
    "head-only": "only head full",
}


class Missing(Exception):
    pass


def episodes(folder: Path, panel: str) -> list[dict]:
    path = folder / f"{panel}.jsonl"
    if not path.exists():
        raise Missing(f"{folder.name}/{panel}")
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    if len({r["seed"] for r in rows}) != len(rows):
        raise SystemExit(f"{path} holds a seed twice")
    if len(rows) < len(PANELS[panel][1]) and not args.partial:
        raise Missing(f"{folder.name}/{panel}, only {len(rows)} of {len(PANELS[panel][1])} episodes")
    return rows


def mean(rows: list[dict], key: str) -> float:
    values = [
        r[key] for r in rows if r[key] is not None and r[key] == r[key]
    ]  # an episode that only stands has no speed
    return float(np.mean(values)) if values else float("nan")


#: What the test finds wrong with a walk, in words.
CHECKS = {
    "min_pair_alternation_index": "uneven steps left and right",
    "min_follow_turn_settle_fraction": "turns that settle too slowly",
    "min_follow_stop_settle_fraction": "stops that settle too slowly",
    "min_follow_event_settle_fraction": "requests that it follows too slowly",
    "min_follow_tracking_fraction": "speed or direction off for too long",
    "min_cruise_tracking_fraction": "speed off for too long",
    "min_cruise_speed_ratio": "too little speed",
    "heading_settle": "a wrong direction for too long after the start",
    "horizon": "falls",
}


def misses(why: dict[str, int], most: int = 99) -> str:
    """How often each check was missed, the most frequent first. A check without words keeps its own name."""
    found = [
        f"{CHECKS.get(name, f'`{name}`')} ({count})"
        for name, count in sorted(why.items(), key=lambda item: (-item[1], item[0]))
    ]
    return listed(found if len(found) <= most else [*found[:most], "others"])


def stats(rows: list[dict]) -> dict:
    hottest = max(rows, key=lambda r: r["hottest_load"])
    return {
        "n": len(rows),
        "passed": sum(r["passed"] for r in rows),
        "falls": sum(not r["survived"] for r in rows),
        "speed": mean(rows, "speed_along"),
        "asked": mean(rows, "asked_along"),
        "speed_error": 1000 * mean(rows, "speed_error"),
        "slip": 1000 * mean(rows, "slip"),
        "alternation": mean(rows, "alternation"),
        "roll": mean(rows, "roll_range"),
        "hottest": mean(rows, "hottest_load"),
        "worst": hottest["hottest_load"],
        "worst_drive": hottest["hottest"],
        "worst_seed": hottest["seed"],
        "over": sum(r["hottest_1s"] > 1 for r in rows),
        "over_whole": sum(r["hottest_load"] > 1 for r in rows),
        "second": max(r["hottest_1s"] for r in rows),
        "torque_used": max((max(r["board_use"]) for r in rows if "board_use" in r), default=float("nan")),
        "guard_mm": min(r["guard_mm"] for r in rows),
        "reasons": dict(Counter(why for r in rows for why in r["reasons"])),
    }


def passes(s: dict, panel: str) -> str:
    """How many episodes passed. The row's name says of how many, so an unfinished panel has to say it itself."""
    return str(s["passed"]) + (f" of {s['n']} so far" if s["n"] < len(PANELS[panel][1]) else "")


def enough(trials: int, share: float) -> int | None:
    """How many trials have to pass, so that more than this share would pass in the long run, with 95 % certainty."""

    def luck(passed: int) -> float:  # a robot that just reaches the share passes this often or more
        return sum(comb(trials, n) * share**n * (1 - share) ** (trials - n) for n in range(passed, trials + 1))

    return next((passed for passed in range(trials + 1) if luck(passed) <= 0.05), None)


def holds(folder: Path) -> dict:
    """The official six-heading report of one hold."""
    path = folder / "hold_heading_report.json"
    if not path.exists():
        raise Missing(str(folder.name))
    report = json.loads(path.read_text())
    rows = list(csv.DictReader((folder / "hold_heading_panel_selected.csv").open()))
    out = {
        "passed": report["passed"],
        "clean": report["result"]["n_clean_seeds"],
        "seeds": report["result"]["n_seeds"],
        "bound": report["result"]["clean_seed_lcb"],
        "may_move_mm": 1000 * report["thresholds"]["max_window_displacement_m"],
    }
    # With fewer trials than the test asks for, nobody can pass it.
    official = out["seeds"] >= report["thresholds"]["min_eval_episodes"]
    out["needed"] = enough(out["seeds"], report["thresholds"]["min_clean_hold_lcb"]) if official else None
    for name, key, best in (("moved_mm", "window_displacement_m", max), ("share", "min_foot_load_share", min)):
        if rows and key in rows[0]:
            out[name] = best(float(r[key]) for r in rows) * (1000 if name == "moved_mm" else 100)
    return out


def row(name: str, cells: list[str]) -> str:
    return f"| {name} | " + " | ".join(cells) + " |"


def table(head: list[str], rows: list[tuple[str, list[str]]], measured: int = 0) -> str:
    """measured: the rows from this one on come from panels. A column without any of them is left out, named below."""
    empty = [i for i in range(len(head) - 1) if all(cells[i] == NOT_RUN for _, cells in rows[measured:])]
    if len(empty) == len(head) - 1:
        return "Not measured yet."
    left = [i for i in range(len(head) - 1) if i not in empty]
    lines = [row(head[0], [head[1:][i] for i in left]), "|---|" + "---:|" * len(left)]
    lines += [row(name, [cells[i] for i in left]) for name, cells in rows]
    if empty:
        lines += ["", "Not run: " + "; ".join(head[1:][i] for i in empty) + "."]
    return "\n".join(lines)


NOT_RUN = "not run"


def each(folders: list[Path], work) -> list[str]:
    cells = []
    for folder in folders:
        try:
            cells.append(work(folder))
        except Missing:
            cells.append(NOT_RUN)
    return cells


def size(panel: str) -> int:
    """How many episodes a panel has."""
    return len(PANELS[panel][1])


def masses(folder: Path) -> dict[str, dict]:
    """What the robot weighs in every case and where its center of mass sits (all_panels.py writes it)."""
    path = folder / "model.json"
    if not path.exists():
        raise SystemExit(f"{path} is missing: run all_panels.py ... masses")
    return json.loads(path.read_text())["masses"]


def before(old: Path) -> dict:
    """The old robot as it walked: with its planned parts, or as it is if its model has no mass reserve."""
    found = masses(old)
    return found.get("planned", found["as-is"])


def mass_cases(old: Path, new: Path) -> str:
    """The walk and the hold with every filling of the mass reserve."""
    was, now = before(old), masses(new)
    folders = [old / "panels", *(new / case for case in CASES)]
    head = ["", "Old robot", *(f"New robot, {text}" for text in CASES.values())]

    def walk(folder, panel):
        return stats(episodes(folder, panel))

    cases = [was, *(now[case] for case in CASES)]
    rows = [
        ("Mass", [f"{c['kg']:.1f} kg" for c in cases]),
        ("Center of mass ahead of the middle of the feet", [f"{c['center_ahead_of_feet_mm']:.0f} mm" for c in cases]),
        (f"Follow, {size('follow')} episodes: passed", each(folders, lambda f: passes(walk(f, "follow"), "follow"))),
        (
            f"Locomote, {size('locomote')} episodes: passed",
            each(folders, lambda f: passes(walk(f, "locomote"), "locomote")),
        ),
        (f"Follow, {size('wide')} other episodes: passed", each(folders, lambda f: passes(walk(f, "wide"), "wide"))),
        (
            "Falls in all of them",
            each(folders, lambda f: str(sum(walk(f, p)["falls"] for p in ("follow", "locomote", "wide")))),
        ),
        ("Mean speed", each(folders, lambda f: f"{walk(f, 'wide')['speed']:.3f} m/s")),
        ("Mean speed error while it walks", each(folders, lambda f: f"{walk(f, 'wide')['speed_error']:.0f} mm/s")),
        ("Slip", each(folders, lambda f: f"{walk(f, 'wide')['slip']:.1f} mm/s")),
        ("Left-right alternation index", each(folders, lambda f: f"{walk(f, 'wide')['alternation']:.3f}")),
        ("Mean roll range", each(folders, lambda f: f"{walk(f, 'wide')['roll']:.1f}°")),
        ("**Load of the hottest drive, mean**", each(folders, lambda f: f"**{walk(f, 'wide')['hottest']:.2f}**")),
        (
            "**Load of the hottest drive, worst of all episodes**",
            each(
                folders, lambda f: "**{:.2f}**".format(max(walk(f, p)["worst"] for p in ("follow", "locomote", "wide")))
            ),
        ),
        (
            f"Other {size('wide')}: a drive over its rating for 1 s",
            each(folders, lambda f: str(walk(f, "wide")["over"])),
        ),
        (
            f"Other {size('wide')}: a drive over its rating for the whole episode",
            each(folders, lambda f: str(walk(f, "wide")["over_whole"])),
        ),
    ]
    hold = [old / "hold_official", *(new / "hold" / case for case in CASES)]
    done = [holds(f) for f in hold if (f / "hold_heading_report.json").exists()]
    trials, needed = ({h[key] for h in done if h[key]} for key in ("seeds", "needed"))
    rows.append(
        (
            f"Standing still, {' or '.join(map(str, sorted(trials))) or 'some'} trials: passed"
            + (f" ({needed.pop()} have to)" if len(needed) == 1 and len(trials) == 1 else ""),
            each(hold, lambda f: str(holds(f)["clean"])),
        )
    )
    return table(head, rows, measured=2)


def robots(old: Path, new: Path) -> dict[str, Path]:
    """The columns of the tables about disturbances: the old robot, then every filling of the new one."""
    return {
        "Old robot": old / "panels",
        "New robot, planned parts": new / "planned",
        "Whole reserve": new / "full",
        "Only tail and back full": new / "tail-and-back",
        "Only head full": new / "head-only",
        "Empty": new / "empty",
    }


def disturbances(old: Path, new: Path, cell) -> str:
    folders = robots(old, new)
    rows = [
        (name, each(list(folders.values()), lambda f: cell(stats(episodes(f, panel)))))
        for group in (ZEROS, CONDITIONS)
        for panel, name in group.items()
    ]
    return table(["", *folders], rows)


def conditions(old: Path, new: Path) -> str:
    """How many walks pass with a wrong build, on other floors, with delays, loads and pushes."""
    return disturbances(
        old, new, lambda s: f"{s['passed']} of {s['n']}" + (f", {s['falls']} fell" if s["falls"] else "")
    )


def condition_loads(old: Path, new: Path) -> str:
    """The same walks: load of the hottest drive, mean and worst episode."""
    return disturbances(old, new, lambda s: f"{s['hottest']:.2f} / {s['worst']:.2f}")


#: The short version of all disturbances, for people who do not want every row.
TOLERANCE = {
    "Joint zeros off by up to 1°": [*ZEROS],
    "Slippery and sticky floors": ["friction-0.25", "friction-0.4", "friction-1.2"],
    "Commands 30 and 50 ms late": ["delay-30ms", "delay-50ms"],
    "Weaker or softer drives": ["force-70", "stiffness-60", "board-control"],
    "2 kg more on the trunk": ["payload-2kg"],
    "Rotors 2.7 times as heavy, also with wrong zeros": ["inertia-2.7", "bad-build"],
    "Pushes from all sides": ["push-0.5", "push-1"],
    "Bumps up to 20 mm, rolling ground up to 6°": [*FLOORS],
    "Head, neck and tail at their fastest": ["gestures", "gestures-standing"],
}


def tolerance(old: Path, new: Path) -> str:
    """All disturbances in nine rows: walks that pass, falls, and the hottest drive of the worst walk."""
    folders = {
        "Old robot": old / "panels",
        "New robot, planned parts": new / "planned",
        "New robot, only tail and back full": new / "tail-and-back",
    }

    def cell(folder: Path, panels: list[str]) -> str:
        found = [panel for panel in panels if (folder / f"{panel}.jsonl").exists()]
        s = stats([r for panel in found or panels for r in episodes(folder, panel)])
        return (
            f"{s['passed']} of {s['n']} pass, "
            + (f"{s['falls']} fall, " if s["falls"] else "")
            + f"load up to {s['worst']:.2f}"
            + (" *" if len(found) < len(panels) else "")
        )

    text = table(
        ["", *folders],
        [(name, each(list(folders.values()), lambda f: cell(f, panels))) for name, panels in TOLERANCE.items()],
    )
    return text + (
        "\n\n\\* Only the hardest of these conditions were walked with this filling." if " * |" in text else ""
    )


def harder(old: Path, new: Path) -> list[tuple[str, str, dict, dict]]:
    """Every error and disturbance that both robots walked with: the filling, its name, the old robot, the new one."""
    names = {
        **ZEROS,
        **CONDITIONS,
        **{panel: f"{name}, straight ahead at top speed" for panel, name in FLOORS.items()},
        "gestures": "Head, neck and tail at their fastest, walking",
        "gestures-standing": "Head, neck and tail at their fastest, standing",
    }
    was, *fillings = robots(old, new).items()
    found = []
    for filling, folder in fillings:
        for panel, name in names.items():
            try:
                found.append((filling, name, stats(episodes(was[1], panel)), stats(episodes(folder, panel))))
            except Missing:
                continue  # the tables say what was not run
    return found


def falls_later(old: Path, new: Path) -> str:
    """A sentence on the falls with errors and disturbances, or nothing if there were no such walks."""
    pairs = harder(old, new)
    if not pairs:
        return ""
    count, walks = (sum(now[key] for *_, now in pairs) for key in ("falls", "n"))
    before = {name: was for _, name, was, _ in pairs}.values()
    if not count:
        return f"With errors and disturbances on top it did not fall either, in {walks} walks."
    return (
        f"With errors and disturbances on top it fell in {count} of {walks} walks, the robot before in "
        f"{sum(was['falls'] for was in before) or 'none'} of {sum(was['n'] for was in before)}."
    )


def filled(filling: str) -> str:
    """How a sentence names the filling of the mass reserve. Nothing for the usual one."""
    words = filling.removeprefix("New robot, ")
    return "" if words == "planned parts" else f" and {words[0].lower() + words[1:]}"


def warmest(old: Path, new: Path) -> tuple[str, float, float]:
    """The error or disturbance with the hottest drive of all: its name, the worst walk of the new and the old robot."""
    pairs = harder(old, new)
    if not pairs:
        raise Missing("errors and disturbances")
    filling, name, was, now = max(pairs, key=lambda pair: pair[3]["worst"])
    return f'"{name}"{filled(filling)}', now["worst"], was["worst"]


def stiffer(new: Path) -> str:
    """The same walks with a walk that is stiffer by the same share as the robot is heavier. Empty if not run."""
    try:
        normal = episodes(new / "stiffer", "normal")
        pairs = {
            CONDITIONS[path.stem]: (
                stats(episodes(new / "planned", path.stem)),
                stats(episodes(new / "stiffer", path.stem)),
            )
            for path in sorted((new / "stiffer").glob("*.jsonl"))
        }
    except Missing:
        return ""
    stiffness = re.search(r"walking stiffness ([\d.]+)", normal[0]["guide"])[1]
    calm, firm = pairs.pop(CONDITIONS["normal"])
    told = [
        f'{after["passed"]} of {after["n"]} instead of {before["passed"]} with "{name}"'
        + (f", with {after['falls']} falls" if after["falls"] else "")
        for name, (before, after) in pairs.items()
    ]
    if not told:
        return ""
    better = any(after["passed"] >= before["passed"] + 2 for before, after in pairs.values())

    def pulls(rows: list[dict]) -> str:
        """For how long the busiest drive of the worst walk is at its torque limit."""
        return f"{100 * max(max(r['at_limit']) for r in rows):.2f} %"

    return (
        f"- **With a walk that is stiffer by the same share as the robot is heavier** ({stiffness} N·m/rad) it passes "
        f"{listed(told)}. In normal walks its hottest drive has {firm['hottest']:.2f} on average instead of "
        f"{calm['hottest']:.2f}, and in the worst walk a drive is at its torque limit for {pulls(normal)} of the time "
        f"instead of {pulls(episodes(new / 'planned', 'normal'))}. "
        + (
            "So the walk that was made for the old robot is too soft for the new weight."
            if better
            else "So more stiffness alone does not help."
        )
    )


def weaker(old: Path, new: Path) -> str:
    """Every fall, and every error or disturbance that the new robot bears worse than the old one, by name."""
    pairs = harder(old, new)
    if not pairs:
        raise Missing("errors and disturbances")
    # One walk more or less in twelve is chance.
    weak = [
        (filling, name, was, now)
        for filling, name, was, now in pairs
        if now["falls"] > was["falls"] or now["passed"] / now["n"] < was["passed"] / was["n"] - 0.1
    ]

    def cell(s: dict) -> str:
        return f"{s['passed']} of {s['n']}" + (f", {s['falls']} fell" if s["falls"] else "")

    lines = []
    if weak:
        lines += [
            "| Error or disturbance | Mass reserve | Old robot passes | New robot passes | What the test finds |",
            "|---|---|---:|---:|---|",
        ]
        lines += [
            f"| {name} | {filling.removeprefix('New robot, ').lower()} | {cell(was)} | {cell(now)} | "
            f"{misses({why: n for why, n in now['reasons'].items() if why != 'horizon'}, 2)} |"
            for filling, name, was, now in weak
        ]
        lines += ["", "With all others it passes as often or more often, give or take one walk in twelve.", ""]
    else:
        lines += [
            "It does not fall in any of them, and none costs it more than one walk in twelve against the old robot.",
            "",
        ]
    if firmer := stiffer(new):
        lines += [*wrapped(firmer, indent="  ")]
    name, now, was = warmest(old, new)
    lines += wrapped(
        f"- **The hottest drive of all** has a load of {now:.2f}, in the worst walk with {name}. The old robot "
        f"had {was:.2f} there.",
        indent="  ",
    )
    return "\n".join(lines)


def floors(old: Path, new: Path) -> str:
    """Uneven floors: straight ahead at top speed for 12 s."""
    folders = [old / "panels", new / "planned", new / "full", new / "tail-and-back"]
    rows = [
        (
            f"Falls, {sum(map(size, FLOORS))} walks",
            each(folders, lambda f: str(sum(stats(episodes(f, p))["falls"] for p in FLOORS))),
        ),
        (
            "Shortest way of a walk",
            each(folders, lambda f: "{:.1f} m".format(min(r["travel"] for p in FLOORS for r in episodes(f, p)))),
        ),
    ]
    rows += [
        (f"{name}: roll range", each(folders, lambda f: f"{stats(episodes(f, panel))['roll']:.1f}°"))
        for panel, name in FLOORS.items()
    ]
    rows += [
        (
            f"{name}: load, mean / worst",
            each(folders, lambda f: "{hottest:.2f} / {worst:.2f}".format(**stats(episodes(f, panel)))),
        )
        for panel, name in FLOORS.items()
    ]
    each_floor = max(map(size, FLOORS))
    head = [
        f"{each_floor} walks on each floor",
        "Old robot",
        "New robot, planned parts",
        "Whole reserve",
        "Only tail and back full",
    ]
    return table(head, rows)


def gestures(old: Path, new: Path) -> str:
    """Head, neck and tail do their fastest gestures without a pause."""
    folders = [old / "panels", new / "planned", new / "full", new / "tail-and-back"]
    rows = []
    for panel, what in {"gestures": "Walking", "gestures-standing": "Standing"}.items():
        name = f"{what}, {size(panel)} episodes"

        def passed(folder):
            s = stats(episodes(folder, panel))
            return passes(s, panel) + (f", {s['falls']} fell" if s["falls"] else "")

        rows.append((f"{name}: passed", each(folders, passed)))
        rows.append((f"{name}: roll range", each(folders, lambda f: f"{stats(episodes(f, panel))['roll']:.1f}°")))
        rows.append(
            (
                f"{name}: load, mean / worst",
                each(folders, lambda f: "{hottest:.2f} / {worst:.2f}".format(**stats(episodes(f, panel)))),
            )
        )
    head = [
        "Head, neck and tail at their fastest",
        "Old robot",
        "New robot, planned parts",
        "Whole reserve",
        "Only tail and back full",
    ]
    return table(head, rows)


def studied(new: Path) -> dict[str, dict]:
    """What causes.py found for each change, over its Follow and its Locomote seeds."""
    out = {}
    for name in CAUSES:
        path = new / "causes" / f"{name}.jsonl"
        if not path.exists():
            continue
        data = [json.loads(line) for line in path.read_text().splitlines()]
        both = [stats(part) for panel in ("follow", "locomote") if (part := [r for r in data if r["panel"] == panel])]
        out[name] = {
            "n": sum(s["n"] for s in both),
            "passed": sum(s["passed"] for s in both),
            "worst": max(s["worst"] for s in both),
            **{key: float(np.mean([s[key] for s in both])) for key in ("hottest", "slip", "roll", "speed")},
        }
    if not out:
        raise Missing(f"{new.name}/causes")
    return out


def causes(old: Path, new: Path) -> str:
    """What makes the drives warm and what helps."""
    found = studied(new)
    rows = [
        (
            CAUSES[name][0],
            [
                f"{s['passed']} of {s['n']}",
                f"{s['hottest']:.2f}",
                f"{s['worst']:.2f}",
                f"{s['slip']:.1f}",
                f"{s['roll']:.1f}",
                f"{s['speed']:.3f}",
            ],
        )
        for name, s in found.items()
    ]
    head = [
        f"{max(s['n'] for s in found.values())} episodes each",
        "Passed",
        "Hottest drive, mean",
        "Hottest drive, worst",
        "Slip, mm/s",
        "Roll, °",
        "Speed, m/s",
    ]
    return table(head, rows)


def listed(items: list[str]) -> str:
    return items[0] if len(items) == 1 else ", ".join(items[:-1]) + " and " + items[-1]


def reasons(old: Path, new: Path) -> str:
    """The table of causes in words. The words follow from the numbers, so they change when the robot does."""
    found = studied(new)
    needed = ("old", "new", "old, scaled to the new weight", "new, scaled to the old weight")
    if missing := [name for name in needed if name not in found]:
        raise Missing(f"causes: {', '.join(missing)}")
    was, now, loaded, light = (found[name]["hottest"] for name in needed)
    more = now - was
    if more < 0.03:
        conclusion = "The new robot's drives are no warmer than the old one's."
    elif loaded - was >= 0.7 * more and now - light >= 0.7 * more:
        conclusion = "So it is the weight, more than where the weight sits."
    else:
        conclusion = "So the weight explains only a part of it. Where it sits matters too."
    out = [
        "- **Weight.** The old robot, loaded until it weighs as much as the new one, has its hottest drive at "
        f"{loaded:.2f} on average. The new robot, made as light as the old one, has it at {light:.2f}. As they are, "
        f"the old one has {was:.2f} and the new one {now:.2f}. {conclusion}"
    ]
    base, options = found["new"], {name: s for name, s in found.items() if CAUSES[name][1]}

    def told(names, end):
        return listed([f"{CAUSES[name][1]} ({end(options[name])})" for name in names])

    # One walk more or less is chance.
    whole = [name for name, s in options.items() if s["passed"] >= base["passed"] * s["n"] / base["n"] - 1]
    helps = sorted((n for n in whole if options[n]["hottest"] < now - 0.03), key=lambda n: options[n]["hottest"])
    idle = [n for n in whole if options[n]["hottest"] >= now - 0.03]
    if helps:
        out.append(
            "- **What cools the hottest drive and loses at most one walk**, the best first: "
            f"{told(helps, lambda s: format(s['hottest'], '.2f'))}."
        )
    if idle:
        out.append(f"- **What changes little or makes it worse:** {told(idle, lambda s: format(s['hottest'], '.2f'))}.")
    if loses := [n for n in options if n not in whole]:
        passed = told(loses, lambda s: f"{s['passed']} of {s['n']} pass, {s['hottest']:.2f}")
        out.append(f"- **What costs the walk its rhythm:** {passed}.")
    return "\n".join(line for item in out for line in wrapped(item, indent="  "))


OFFICIAL = ("follow", "locomote", "wide")
NUMBERS = {1: "one way", 2: "two ways", 3: "three ways", 4: "four ways", 5: "five ways"}
DRIVES = {"roll": "hip roll drive", "pitch": "hip pitch drive", "flexion": "knee"}


def drive_name(actuator: str) -> str:
    """rl_flexion: a hind knee."""
    leg, joint = actuator.split("_")
    return f"a {'front' if leg[0] == 'f' else 'hind'} {DRIVES[joint]}"


def standing(old: Path, new: Path) -> tuple[bool, str]:
    """Does it pass the official test of standing still with every filling that was tried, and a sentence about it."""
    found = {}
    for case in CASES:
        try:
            found[case] = holds(new / "hold" / case)
        except Missing:
            continue
    found = {case: h for case, h in found.items() if h["needed"]}
    if not found:
        return True, ""
    fails = {case: h for case, h in found.items() if not h["passed"]}
    if not fails:
        worst = min(found.values(), key=lambda h: h["clean"])
        return True, (
            f"It also passes the test of standing still. With every filling at least {worst['clean']} of "
            f"{worst['seeds']} trials pass, and {worst['needed']} have to."
        )
    worst = min(fails.values(), key=lambda h: h["clean"])
    words = listed([f"{CASES[case]} {h['clean']} of {h['seeds']}" for case, h in fails.items()])
    text = (
        f"**The robot does not pass the test of standing still:** {words} trials pass, and {worst['needed']} have to."
    )
    if (moved := max(h["moved_mm"] for h in fails.values())) > worst["may_move_mm"]:
        text += f" Its trunk drifts by up to {moved:.1f} mm, and {worst['may_move_mm']:.1f} mm are allowed."
    try:
        was = holds(old / "hold_official")
        text += f" The robot before this change passed {was['clean']} of {was['seeds']}."
    except Missing:
        pass
    return False, text


def verdict(old: Path, new: Path) -> str:
    """The result in words, with the weak side first. The words follow from the numbers, so a refresh cannot leave them
    behind."""
    walks = {}
    for case in CASES:
        try:
            walks[case] = [r for panel in OFFICIAL for r in episodes(new / case, panel)]
        except Missing:
            if case == "planned":
                raise
    earlier = [r for panel in OFFICIAL for r in episodes(old / "panels", panel)]
    everything = [r for rows in walks.values() for r in rows]
    falls, passed = sum(not r["survived"] for r in everything), sum(r["passed"] for r in everything)

    def loads(rows: list[dict]) -> dict:
        """The worst of all walks, and the mean of the widest panel, as in the table of the fillings."""
        return {**stats(rows), "hottest": stats([r for r in rows if r["panel"] == "wide"])["hottest"]}

    planned, was = loads(walks["planned"]), loads(earlier)
    case = max(walks, key=lambda c: stats(walks[c])["worst"])
    top = loads(walks[case])
    heat = (planned["hottest"] / was["hottest"]) ** 2 - 1
    drives = {drive_name(r["hottest"]) for r in walks["planned"]}
    which = drives.pop() if len(drives) == 1 else "not always the same one"
    first = (
        f"**The robot falls in {falls} of {len(everything)} simulated walks.**"
        if falls
        else "**The robot walks, and in the official test it never fell.**"
    )
    first += (
        f" {passed} of {len(everything)} simulated walks pass the test, with {NUMBERS[len(walks)]} to fill the mass "
        "reserve."
    )
    if why := stats(everything)["reasons"]:
        first += f" The others have {misses(why)}."
    first += f" The robot before this change passed {sum(r['passed'] for r in earlier)} of {len(earlier)}."

    def share(rows: list[dict]) -> float:
        return sum(r["passed"] for r in rows) / len(rows)

    # One walk in twenty fewer than before is worth a sentence, for each filling on its own: a mean would hide it.
    if weaker := [case for case in walks if share(walks[case]) < share(earlier) - 0.05]:
        words = [f"{CASES[case]} {sum(r['passed'] for r in walks[case])} of {len(walks[case])}" for case in weaker]
        first += f" **It passes less often than before:** {listed(words)}."
    if later := falls_later(old, new):
        first += f" {later}"
    stands, words = standing(old, new)
    if words:  # what fails comes first
        first = f"{first} {words}" if stands else f"{words}\n\n{first}"
    if planned["worst"] > 1:
        second = "**But a drive gets too warm.**"
    elif top["worst"] > 1:
        second = "**A drive gets too warm only if the reserve is filled in the worst way.**"
    elif heat > 0.05:
        second = "**Its hottest drive works harder than before, but stays below its rating.**"
    else:
        second = "**Its drives stay as cool as before.**"
    numbers = (
        f"With the planned parts on board the hottest drive, {which}, works at {planned['hottest']:.2f} of its "
        f"provisional continuous rating on average and at {planned['worst']:.2f} in the worst walk. "
    )
    if case != "planned":
        numbers += (
            f"With the reserve filled in the worst way ({CASES[case]}) these are {top['hottest']:.2f} and "
            f"{top['worst']:.2f}. "
        )
    numbers += f"The robot before this change had {was['hottest']:.2f} and {was['worst']:.2f}. "
    if harder(old, new):
        name, hot, there = warmest(old, new)
        if hot > max(top["worst"], 1):
            numbers += f"The worst walk of all, with {name}, has {hot:.2f}, before {there:.2f}. "
    numbers += (
        f"Heat grows with the square of these numbers, so with the planned parts the hottest drive makes "
        f"{abs(100 * heat):.0f} % {'more' if heat > 0 else 'less'} heat than before."
    )
    if kg := weight_kinds(old, new)[1].get("aim"):
        numbers += (
            f" **{kg:.1f} kg of its weight are only an aim:** these parts are not designed yet. All numbers here "
            "hold only if the finished robot keeps to it."
        )
    return "\n\n".join("\n".join(wrapped(part)) for part in [*first.split("\n\n"), f"{second} {numbers}"])


def wrapped(text: str, width: int = 120, indent: str = "") -> list[str]:
    import textwrap

    return textwrap.wrap(text, width, subsequent_indent=indent, break_long_words=False, break_on_hyphens=False)


def trees(old: Path, new: Path) -> tuple[Path, Path]:
    """The checkouts that the results came from."""
    base = old.resolve().parents[1]
    return base / "old", base / "trees" / new.name


def limits(old: Path, new: Path) -> str:
    """What the robot's own controller refuses, and whether the training has to know it."""
    import limits as program

    program.CALLED.update({**ZEROS, **CONDITIONS, **FLOORS, "gestures": "Head, neck and tail at their fastest"})
    _, tree = trees(old, new)
    try:
        return program.everything(tree, args.robot_repo, [new / case for case in CASES if (new / case).exists()])[0]
    except LookupError as missing:
        return f"Not compared: {missing}."


def models(old: Path, new: Path) -> list:
    import mujoco

    return [mujoco.MjModel.from_xml_path(str(tree / ASSET)) for tree in trees(old, new)]


#: The two ends of the robot, and the leg that stands for both of its legs in a comparison.
ENDS = {"front": "fl", "hind": "rl"}
JOINTS = {"roll": "hip roll", "pitch": "hip pitch", "flexion": "knee", "ankle": "ankle"}


def anatomy(model) -> dict[str, tuple[str, np.ndarray, str]]:
    """Every number of legs, drives and soles that decides how the robot moves, but for the masses: what it is, the
    number and its unit, by a short key that begins with its kind."""
    found = {}
    for end, leg in ENDS.items():
        for part, name in {
            "roll_yoke": "Place of the {} hips",
            "upper_link": "Distance from roll to pitch axis, {} hips",
            "lower_link": "Length of the {} upper legs",
            "foot": "Length of the {} lower legs",
        }.items():
            found[f"length {end} {part}"] = (name.format(end), 1000 * model.body(f"{leg}_{part}").pos, "mm")
        for joint, name in JOINTS.items():
            hinge = model.joint(f"{leg}_{joint}")
            dof = hinge.dofadr[0]
            name = f"{end} {name}s"
            found[f"stops {end} {joint}"] = (f"Stops of the {name}", np.degrees(hinge.range), "°")
            for field, words, unit in (
                ("dof_armature", "Rotor inertia", "kg·m²"),
                ("dof_damping", "Damping", "N·m·s/rad"),
                ("dof_frictionloss", "Friction", "N·m"),
            ):
                found[f"{field} {end} {joint}"] = (f"{words} of the {name}", getattr(model, field)[dof : dof + 1], unit)
            if joint == "ankle":
                found[f"spring {end} {joint}"] = (f"Spring of the {name}", np.array(hinge.stiffness), "N·m/rad")
                continue
            drive = model.actuator(f"{leg}_{joint}")
            found[f"drive {end} {joint} torque"] = (f"Greatest torque of the {name}", drive.forcerange[1:], "N·m")
            found[f"drive {end} {joint} gain"] = (
                f"Stiffness of the {name} while it stands",
                drive.gainprm[:1],
                "N·m/rad",
            )
        sole = model.geom(f"{leg}_sole")
        found[f"sole {end} size"] = (f"Size of the {end} soles", 1000 * sole.size[:2], "mm")
        found[f"sole {end} grip"] = (f"Friction of the {end} soles", sole.friction[:1], "")
        found[f"soft {end}"] = (f"Contact of the {end} soles", np.concatenate([sole.solref, sole.solimp]), "")
    found["creep"] = ("How much harder friction is than the soles", np.array([model.opt.impratio]), "times")
    return found


def standing_dent(model) -> float:
    """The deepest point of all four soles after two seconds of standing, in mm."""
    import mujoco

    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    for _ in range(round(2 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return -1000 * min(contact.dist for contact in data.contact)


def moved(old: Path, new: Path) -> dict[str, tuple[str, np.ndarray, np.ndarray, str]]:
    """What of :func:`anatomy` differs between the two robots."""
    was, now = (anatomy(model) for model in models(old, new))
    return {
        key: (name, value, now[key][1], unit)
        for key, (name, value, unit) in was.items()
        if not np.allclose(value, now[key][1], rtol=1e-6, atol=1e-9)
    }


def glance(old: Path, new: Path) -> str:
    """The two models side by side: the numbers that decide how the robot moves. What has rows of its own stands there
    in any case. Everything else that differs gets a row too, so that no change goes without a word."""
    import mujoco

    pair = models(old, new)
    was, now = before(old), masses(new)["planned"]

    def both(work) -> list[str]:
        return [work(model) for model in pair]

    def bodies(*names):
        return lambda m: f"{sum(float(m.body(n).mass[0]) for n in names):.2f} kg"

    def stops(joint):
        return lambda m: "{:g}° to {:g}°".format(*(round(float(x), 1) for x in np.degrees(m.joint(joint).range)))

    def hinges(m):
        return str(sum(int(kind) == int(mujoco.mjtJoint.mjJNT_HINGE) for kind in m.jnt_type))

    def reserve(m):
        places = [m.numeric(i).data for i in range(m.nnumeric) if m.numeric(i).name.startswith("reserve_")]
        return f"{sum(p[0] for p in places):.2f} of {sum(p[1] for p in places):.2f} kg" if places else "none"

    leg = lambda side: [f"{side}_{part}" for part in ("roll_yoke", "upper_link", "lower_link", "foot")]
    aim = weight_kinds(old, new)[1].get("aim")
    rows = [
        ("Weight, with the planned parts for its expression", [f"{was['kg']:.1f} kg", f"{now['kg']:.1f} kg"]),
        *([("Of that only an aim, for parts that are not designed yet", ["", f"{aim:.1f} kg"])] if aim else []),
        ("Mass reserve on board, and the most it may hold", both(reserve)),
        ("One front leg below its first drive", both(bodies(*leg("fl")))),
        ("One hind leg below its first drive", both(bodies(*leg("rl")))),
        ("Trunk without legs, head and tail", both(bodies("torso"))),
        (
            "Center of mass ahead of the middle of the feet",
            [f"{c['center_ahead_of_feet_mm']:.0f} mm" for c in (was, now)],
        ),
        ("Height of the center of mass", [f"{c['center_height_mm']:.0f} mm" for c in (was, now)]),
        ("Roll stops of the front legs", both(stops("fl_roll"))),
        ("Roll stops of the hind legs", both(stops("rl_roll"))),
        ("How far the soles give way while it stands", both(lambda m: f"{standing_dent(m):.2f} mm")),
        ("Joints that move", both(hinges)),
        ("Drives that a policy commands", both(lambda m: str(m.nu))),
        ("Values that a policy reads", [str(inputs(tree)) for tree in trees(old, new)]),
    ]
    for key, (name, *values, unit) in moved(old, new).items():
        if not key.startswith(("soft ", "stops front roll", "stops hind roll")):
            rows.append((name, [f"{', '.join(f'{x:.4g}' for x in value)} {unit}".strip() for value in values]))
    names = (f"{which} robot, revision {revision(tree)}" for which, tree in zip(("Old", "New"), trees(old, new)))
    return table(["", *names], rows)


LEGS = {"The two front legs": ("fl_", "fr_"), "The two hind legs": ("rl_", "rr_")}
HEAD = ("head", "head_yaw", "head_roll", "jaw", "left_lid", "right_lid", "left_brow", "right_brow")


def place(body: str, part: str = "") -> str:
    """The group that a part of robot/bodies.yaml belongs to."""
    for name, legs in LEGS.items():
        if body.startswith(legs):
            return name
    if part.startswith(sum(LEGS.values(), ())):
        return "The four hips, with their roll drives"
    return "Head and neck" if body in HEAD else "Tail" if body == "tail" else "The rest of the trunk"


def weight_kinds(old: Path, new: Path) -> tuple[dict[str, dict[str, float]], dict[str, float], bool]:
    """How sure the kilograms are: by group of parts and kind, then the sums by kind, and whether it has been weighed.
    The kinds are those of ``budget`` in robot/bodies.yaml. An aim counts as one too when only a part's text says so."""
    import yaml

    data = yaml.safe_load(sources.read(trees(old, new)[1], "robot/bodies.yaml"))
    found: dict[str, dict[str, float]] = {}
    for name, body in data["bodies"].items():
        for part in body["parts"]:
            texts = " ".join(str(part.get(key, "")) for key in ("name", "from", "budget", "note"))
            kind = "aim" if re.search(r"\baims?\b", texts, re.IGNORECASE) else part["budget"]
            group = found.setdefault(place(name, part["name"]), {})
            group[kind] = group.get(kind, 0.0) + part["kg"]
    found["Parts planned for its expression"] = {"estimated": data["budget"]["planned"]}
    total: dict[str, float] = {}
    for group in found.values():
        for kind, kg in group.items():
            total[kind] = total.get(kind, 0.0) + kg
    return found, total, bool(data["measured"])


def weights(old: Path, new: Path) -> str:
    """Which kilograms are drawn, which are guessed, and which are only an aim that somebody still has to reach."""
    found, total, measured = weight_kinds(old, new)
    kinds = {
        "known": "Drawn, or from the maker",
        "estimated": "Estimated",
        "allowance": "Set aside for what is not drawn",
        "aim": "Aim of the weight budget",
    }
    kinds |= {
        kind: str(kind).capitalize() for kind in total if kind not in kinds
    }  # one that this program does not know
    kg = sum(total.values())
    if abs(kg - masses(new)["planned"]["kg"]) > 0.01:
        raise SystemExit(
            f"robot/bodies.yaml adds up to {kg:.3f} kg, the model weighs {masses(new)['planned']['kg']} kg"
        )
    used = [kind for kind in kinds if total.get(kind, 0) > 0]

    def cells(group):
        return [f"{group[kind]:.2f} kg" if group.get(kind) else "" for kind in used] + [f"{sum(group.values()):.2f} kg"]

    order = [
        *LEGS,
        "The four hips, with their roll drives",
        "The rest of the trunk",
        "Head and neck",
        "Tail",
        "Parts planned for its expression",
    ]
    rows = [(name, cells(found[name])) for name in order if name in found]
    text = table(["", *(kinds[kind] for kind in used), "Together"], [*rows, ("**The whole robot**", cells(total))])
    weighed = "" if measured else " Nothing has been weighed."
    words = f"{100 * total['known'] / kg:.0f} % of the weight is drawn or given by a maker.{weighed}"
    if total.get("aim"):
        words += (
            f" **{total['aim']:.1f} kg are an aim:** these parts are not designed yet, and the budget says what they "
            "may weigh. If the finished robot misses it, the model changes once more."
        )
    return text + "\n\n" + "\n".join(wrapped(words))


def differences(old: Path, new: Path) -> str:
    """The differences that the owner has to know, in words: weight, balance, stops and soles."""
    was, now = models(old, new)

    def groups(model) -> dict[str, float]:
        legs = trunk = rest = extra = 0.0
        for i in range(1, model.nbody):
            name, kg = model.body(i).name, float(model.body_mass[i])
            if name.startswith("reserve_"):
                extra += kg
            elif name.startswith(sum(LEGS.values(), ())):
                legs += kg
            elif name == "torso":
                trunk += kg
            else:
                rest += kg
        return {"legs": legs, "trunk": trunk, "head and tail": rest, "parts planned for its expression": extra}

    a, b = groups(was), groups(now)
    more = sum(b.values()) - sum(a.values())
    word = "heavier" if more > 0 else "lighter"
    change = {name: b[name] - a[name] for name in a}
    if a["parts planned for its expression"] == 0:
        del change["parts planned for its expression"]
    parts = [
        f"{abs(kg):.1f} kg {'more' if kg > 0 else 'less'} in {'the ' if name != 'head and tail' else ''}{name}"
        for name, kg in sorted(change.items(), key=lambda item: -abs(item[1]))
        if abs(kg) >= 0.05
    ]
    if (extra := b["parts planned for its expression"]) and not a["parts planned for its expression"]:
        parts.append(f"{extra:.1f} kg for the parts planned for its expression")
    points = [
        f"**It is {abs(more):.1f} kg {word}, {abs(100 * more / sum(a.values())):.0f} %.** "
        f"{listed(parts)[0].upper()}{listed(parts)[1:]}."
    ]
    there, here = before(old)["center_ahead_of_feet_mm"], masses(new)["planned"]["center_ahead_of_feet_mm"]
    if abs(here - there) >= 3:
        points.append(
            f"**Its weight sits {abs(here - there):.0f} mm further {'forward' if here > there else 'back'}**, "
            f"{here:.0f} mm ahead of the middle of the feet."
        )
    changed = moved(old, new)
    inner = {
        end: (abs(changed[key][1][0]), abs(changed[key][2][0]))
        for end in ENDS
        if (key := f"stops {end} roll") in changed
    }
    if inner:
        earlier = [now < was for was, now in inner.values()]
        how = "earlier" if all(earlier) else "in other places" if any(earlier) else "later"
        places = listed([f"the {end} ones at {now:.3g}° instead of {was:.3g}°" for end, (was, now) in inner.items()])
        points.append(
            f"**The legs meet their inner stops {how}**, as drawn: {places}."
            + (" The old model allowed angles that the robot cannot reach." if all(earlier) else "")
        )
    if any(key.startswith("soft ") for key in changed):
        first, then = (standing_dent(model) for model in (was, now))
        points.append(
            f"**The soles are {'softer' if then > first else 'harder'}.** They give way by {then:.2f} mm while the "
            f"robot stands, {first:.2f} mm before."
        )
    return "\n".join(line for point in points for line in wrapped(f"- {point}", indent="  "))


def same(old: Path, new: Path) -> str:
    """What the change leaves alone, as far as the two models and their settings say so."""
    changed = moved(old, new)
    before, after = trees(old, new)

    def equal(path: str, what=lambda text: text) -> bool:
        return what((before / path).read_text(encoding="utf-8")) == what((after / path).read_text(encoding="utf-8"))

    robot = "configs/triceratops_horridus/robot"
    kept = {
        "the length of the legs": not any(key.startswith("length ") for key in changed),
        "the twelve drives with their torque and stiffness": not any(key.startswith("drive ") for key in changed),
        "the walking pattern": equal("environments/triceratops_horridus/robot/reference.py"),
        "the test that a walk has to pass": equal(
            f"{robot}/locomote.toml", lambda text: tomllib.loads(text)["curriculum"]
        ),
    }
    words = (
        f"What stays the same: {listed([name for name, unchanged in kept.items() if unchanged])}."
        if any(kept.values())
        else ""
    )
    return "\n".join(wrapped(words))


def fast(old: Path, new: Path) -> str:
    """A drive gives less torque the faster it turns. How near do the walks come to that?"""
    import limits as program

    _, tree = trees(old, new)
    try:
        rows = program.everything(tree, args.robot_repo, [new / case for case in CASES if (new / case).exists()])[2]
    except LookupError as missing:
        return f"Not compared: {missing}."
    near, cut = max(rows, key=lambda r: r["board_use"]), max(rows, key=lambda r: r["board_cuts"])
    if cut["board_cuts"]:
        words = (
            f"In the worst undisturbed walk the {program.called(cut['joint'])} asks for more than its drive can give "
            f"in {100 * cut['board_cuts']:.2g} % of the time."
        )
    else:
        words = (
            f"The undisturbed walks stay inside: the {program.called(near['joint'])} comes nearest, with "
            f"{100 * near['board_use']:.0f} % of what its drive can give at that speed."
        )
    text = (
        "- **A real drive gives less torque the faster it turns.** The training model gives all of it at any speed. "
        f"{words} {pushed(old, new)}This belongs in the second bundle, with the measured motor data."
    )
    return "\n".join(wrapped(text, indent="  "))


def pushed(old: Path, new: Path) -> str:
    """The hard pushes, once with full torque at any speed and once with what the controller allows at that speed."""
    try:
        found = [
            [stats(episodes(folder, panel)) for panel in ("push-1", "push-1-by-speed")]
            for folder in (new / "planned", old / "panels")
        ]
        fastest, held = (
            max(max(e["peak_rpm"]) for e in episodes(new / "planned", panel)) for panel in ("push-1", "push-1-by-speed")
        )
    except Missing:
        return ""

    def said(s: dict) -> str:
        return f"{s['passed']} of {s['n']} pass and {s['falls'] or 'none'} {'falls' if s['falls'] == 1 else 'fall'}"

    (full, real), (was_full, was_real) = found
    others = ""
    for case, name in CASES.items():
        if case != "planned" and all(
            (new / case / f"{panel}.jsonl").exists() for panel in ("push-1", "push-1-by-speed")
        ):
            a, b = (stats(episodes(new / case, panel)) for panel in ("push-1", "push-1-by-speed"))
            others += f"With {name}: {said(a)}, then {said(b)}. "
    return (
        f"After the hardest pushes a leg swings so fast that this matters. With the planned parts on board a joint "
        f"turns with up to {fastest:.0f} rpm. With full torque {said(full)}. With only the torque that the robot's "
        f"controller allows at that speed, {said(real)}, and no joint turns faster than {held:.0f} rpm. {others}"
        f"The old robot: {said(was_full)}, then {said(was_real)}. "
    )


def revision(tree: Path) -> int:
    """The physics revision of the robot in a checkout."""
    versions = tomllib.loads((tree / "configs" / "plant_versions.toml").read_text(encoding="utf-8"))
    return int(versions["plants"]["triceratops_horridus"]["robot"]["physics_revision"])


def inputs(tree: Path) -> int:
    """How many values the policy reads, from the catalog that belongs to the checkout."""
    catalog = json.loads((tree / "media" / "species.generated.json").read_text())
    (robot,) = (m for m in catalog["models"] if (m["species"], m["embodiment"]) == ("triceratops_horridus", "robot"))
    return int(robot["environment"]["observation_dim"])


TABLES = {
    "verdict": verdict,
    "glance": glance,
    "differences": differences,
    "same": same,
    "weights": weights,
    "mass cases": mass_cases,
    "causes": causes,
    "reasons": reasons,
    "tolerance": tolerance,
    "weaker": weaker,
    "conditions": conditions,
    "condition loads": condition_loads,
    "floors": floors,
    "gestures": gestures,
    "fast": fast,
    "limits": limits,
}


def block(name: str, old: Path, new: Path) -> str:
    try:
        return TABLES[name](old, new)
    except Missing as panel:
        return f"Not measured yet: {panel}."


HAND = re.compile(r"(<!-- BY HAND for model (\S+) -->\n)(.*?)(<!-- END BY HAND -->)", re.S)
OUTDATED = "> **Read this again: it was written for an earlier state of the robot.**\n\n"


def by_hand(path: Path, text: str, model: str) -> str:
    """Put a warning in front of every passage that somebody wrote for another robot."""

    def mark(m: re.Match) -> str:
        words = m[3].removeprefix(OUTDATED)
        if m[2] == model:
            return m[1] + words + m[4]
        line = text[: m.start()].count("\n") + 1
        print(f"{path}:{line}: written by hand for model {m[2]}. Read it, correct it, then write {model} into its mark")
        return m[1] + OUTDATED + words + m[4]

    return HAND.sub(mark, text)


def fill(path: Path, old: Path, new: Path) -> None:
    text = by_hand(path, path.read_text(encoding="utf-8"), new.name)
    names = re.findall(r"<!-- BEGIN GENERATED: (.+?) -->", text)
    if not names:
        raise SystemExit(f"{path} has no marked block")
    for name in names:
        if name not in TABLES:
            print(f"{path.name}: {name!r} is not one of this program's tables, left as it is")
            continue
        marks = re.compile(
            rf"(<!-- BEGIN GENERATED: {re.escape(name)} -->).*?(<!-- END GENERATED: {re.escape(name)} -->)", re.S
        )
        text, count = marks.subn(lambda m: f"{m[1]}\n{block(name, old, new)}\n{m[2]}", text)
        if count != 1:
            raise SystemExit(f"{path}: {name!r} needs one begin and one end mark")
    path.write_text(text, encoding="utf-8")
    print(f"filled {', '.join(name for name in names if name in TABLES)} in {path}")


def main() -> int:
    global args
    args = parser.parse_args()
    if args.partial and (args.into or args.json):
        parser.error("--partial is only for the screen")
    old, new = args.results / "old", args.results / args.model
    for path in args.into:
        fill(path, old, new)
    if args.into:
        names = sorted({words[0].lower() + words[1:] for words, *_ in moved(old, new).values()})
        print(
            f"Besides masses, reserve and head this differs from the old robot: {', '.join(names) or 'nothing'}.\n"
            "Does the newest note in configs/plant_versions.toml say so, with the reason?"
        )
    if args.json:
        data = {}
        for group, folder in {"old": old / "panels", **{case: new / case for case in CASES}}.items():
            data[group] = {}
            for path in sorted(folder.glob("*.jsonl")):
                try:
                    data[group][path.stem] = stats(episodes(folder, path.stem))
                except Missing as panel:
                    print(f"left out of {args.json.name}: {panel}")
        clean = json.loads(
            json.dumps(data), parse_constant=lambda _: None
        )  # no mean, for example of a robot that stands
        args.json.write_text(json.dumps(clean, indent=1, allow_nan=False) + "\n")
    if not args.into and not args.json:
        for name in args.only or TABLES:
            print(f"\n{name}\n\n{block(name, old, new)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
