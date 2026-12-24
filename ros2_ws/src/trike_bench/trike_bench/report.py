"""report: what is known about every motor and about the leg, on one page, from the newest good run of each test."""

from __future__ import annotations

from pathlib import Path

from .book import NEEDED, Book, load
from .robot import DRIVES

EXAMPLE = "example-virtual"     # its motor has the same serial number as the one that everybody practices with


def results(folder: Path, synthetic: bool) -> list[dict]:
    """Every run with a result, the oldest first. Without the samples: a year of them would take long to read. A motor
    comes from the rig into the leg, so its runs may lie in another folder beside this one."""
    found = []
    for place in sorted((p.parent for p in folder.parent.glob("*/*/result.yaml")), key=lambda p: p.name):
        about, result = load(place / "run.yaml"), load(place / "result.yaml")
        serial = (about.get("drive") or {}).get("serial", "")
        here = place.parent == folder
        ours = here or serial and place.parent.name != EXAMPLE
        if ours and bool(about.get("synthetic")) == synthetic:
            found.append({"folder": place.name if here else f"{place.parent.name}/{place.name}", "about": about,
                          "result": result, "serial": serial})
    return found


def kinds(runs: list[dict]) -> list[list[dict]]:
    """Runs of one command that answer the same question. Each stop button has to pass by itself, and so has a leg that
    carries weight."""
    groups: dict[tuple, list[dict]] = {}
    for run in runs:
        about = run["about"]
        same = (about["settings"].get("button"), about["setup"]) if about["command"] == "stops" else ()
        groups.setdefault(same, []).append(run)
    return list(groups.values())


def chapter(title: str, runs: list[dict], commands: dict, wanted: list[str]) -> list[str]:
    """The newest good run of each command, in the words of the command itself."""
    lines, open_tests = [title, ""], []
    for name in wanted:
        done = False
        for same in kinds([r for r in runs if r["about"]["command"] == name]):
            good = [r for r in same if r["result"].get("good", True)]
            if not good:
                continue
            run, done = good[-1], True
            lines += [f"**{name}**, {run['about']['date'][:10]}, `{run['folder']}`", ""]
            lines += [f"- {line}" for line in commands[name].say(run["result"]) if line.strip()] + [""]
        if not done:
            tried = any(r["about"]["command"] == name for r in runs)
            open_tests.append(name + (" (tried, not good enough)" if tried else ""))
    if open_tests:
        lines += [f"Not done yet: {', '.join(open_tests)}.", ""]
    return lines


def report(book: Book, folder: Path, commands: dict) -> str:
    content = book.content
    runs = results(folder, bool(content.get("synthetic")))
    on_rig = [n for n, c in commands.items() if c.say and "bench" in c.profiles]
    in_leg = ["foot-plate", *(n for n, c in commands.items() if c.say and "leg" in c.profiles)]
    out = [f"# What we know about {content['robot']}", ""]
    if content.get("synthetic"):
        out += ["**Made with the virtual board. No motor was there. These numbers say nothing about a real one.**", ""]
    out += ["Written by `python -m trike_bench report`. The numbers that the robot uses are in "
            f"`calibration/{book.path.name}`.", ""]
    for serial, drive in content["drives"].items():
        kind = DRIVES.get(drive["model"], {})
        gaps = [n for n in NEEDED if n not in drive]
        out += chapter(f"## Motor {serial}: {drive.get('name') or kind.get('name', drive['model'])}, CAN number "
                       f"{drive.get('can_id', '?')}", [r for r in runs if r["serial"] == serial], commands, on_rig)
        out += [f"The board holds this motor to 3 N·m and 20 rpm, until it has: {', '.join(gaps)}." if gaps else
                "Calibrated: the board allows its full torque and speed.", ""]
    others = [r for r in runs if not r["serial"] and r["about"]["command"] in in_leg]
    if others or content["joints"]:
        out += chapter("## The leg", others, commands, in_leg)
        gaps = book.missing("leg")
        out += ["Still missing for a whole leg:", "", *(f"- {g}" for g in gaps), ""] if gaps else [
            "All three joints are calibrated.", ""]
    return "\n".join(out).rstrip() + "\n"
