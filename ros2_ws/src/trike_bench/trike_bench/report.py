# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""report: what is known about every motor and about the leg, on one page. Of each test the run that counts, and before
it a newer one that went wrong: a dead clamp must not hide behind a good day."""

from __future__ import annotations

from pathlib import Path

from . import hold
from .book import NEEDED, RESULTS, Book
from .log import summary
from .robot import DRIVES
from .session import first_torque

EXAMPLE = "example-virtual"     # its motor has the same serial number as the one that everybody practices with


def results(folder: Path, synthetic: bool, made_on: list[str]) -> list[dict]:
    """Every run that was made on these computers, the oldest first, also one that did not come to its end. Without the
    samples: a year of them would take long to read. A motor comes from the rig into the leg, so its runs may lie in
    another folder beside this one."""
    found = []
    for place in sorted((p.parent for p in folder.parent.glob("*/*/run.yaml")), key=lambda p: p.name):
        run = summary(place)
        serial = (run.about.get("drive") or {}).get("serial", "")
        here = place.parent == folder
        ours = run.about.get("made_on") in made_on and (here or serial and place.parent.name != EXAMPLE)
        if ours and bool(run.about.get("synthetic")) == synthetic:
            found.append({"folder": place.name if here else f"{place.parent.name}/{place.name}", "about": run.about,
                          "result": run.result, "serial": serial})
    return found


def question(run: dict) -> tuple:
    """Runs of one command with the same setup answer the same question. Each stop button has to pass by itself, so has
    the red button at the first braking, and so has a leg that carries weight. A stop that lets the leg sit down first
    says nothing about one that cuts the power at once."""
    about, settings = run["about"], run["about"].get("settings") or {}
    alone = {"stops": (settings.get("button"), settings.get("sit_down"), about["setup"]),
             "first-braking": (about["setup"], settings.get("button")),
             "scaling": (about["setup"],), "gear": (settings.get("lever_m"),), "hold": (settings.get("position"),)}
    return alone.get(about["command"], ())


def kinds(runs: list[dict]) -> list[list[dict]]:
    groups: dict[tuple, list[dict]] = {}
    for run in runs:
        groups.setdefault(question(run), []).append(run)
    return list(groups.values())


def counts(same: list[dict], kept: str) -> dict | None:
    """The run whose numbers the robot uses: the one that the calibration file names. Else the newest good one."""
    good = [r for r in same if r["result"].get("good", True)]
    named = [r for r in good if r["folder"].split("/")[-1] == kept]
    return (named or good or [None])[-1]


def chapter(title: str, runs: list[dict], commands: dict, wanted: list[str], drive: dict) -> list[str]:
    """Each command in its own words."""
    lines, open_tests = [title, ""], []
    for name in wanted:
        done = [r for r in runs if r["about"]["command"] == name]
        kept = next((drive[what].get("run", "") for what, command in RESULTS.items()
                     if command == name and isinstance(drive.get(what), dict)), "")
        said: list[str] = []
        for same in kinds(done):
            run = counts(same, kept)
            later = [r for r in same if run is None or same.index(r) > same.index(run)]
            wrong = [r for r in later if not r["result"].get("good", True)]
            if wrong:
                last = wrong[-1]
                said += [f"**{name}: the last try was not good.** {last['about']['date'][:10]}, `{last['folder']}`: "
                         + "; ".join(last["result"].get("why") or ["no reason"]) + ". "
                         + ("What counted before:" if run else "There is no good one."), ""]
            if run is None:
                continue
            said += [f"**{name}**, {run['about']['date'][:10]}, `{run['folder']}`", ""]
            result = hold.up_to_date(run["result"], drive) if name == "hold" else run["result"]
            said += [f"- {line}" for line in commands[name].words(result) if line.strip()]
            better = [r for r in later if r["result"].get("good", True)]
            if better:
                said.append(f"- A newer run went well, too, but the calibration file still names this one: "
                            f"`{better[-1]['folder']}`. `analyze` with `--keep` would take it over.")
            said.append("")
        if not any(r["result"].get("good", True) for r in done):
            open_tests.append(name + (" (tried, not good enough)" if done else ""))
        lines += said
    if open_tests:
        lines += [f"Not done yet: {', '.join(open_tests)}.", ""]
    return lines


def troubles(book: Book, serial: str = "") -> list[str]:
    """What once went wrong with a motor or with the rig stands here for ever, also after it was put right."""
    return [f"- **{'Put right' if t.get('closed') else 'STILL OPEN'}**, {t.get('date')}, `{t['run']}`: {t['said']}. "
            + (f"You changed: {t.get('changed')}. After that `{t['closed']}` went well." if t.get("closed") else
               f"The next run of `{t['test']}` asks what you have changed.") for t in book.troubles(serial)]


def report(book: Book, folder: Path, commands: dict) -> str:
    content = book.content
    runs = results(folder, bool(content.get("synthetic")), [*book.marks(), content.get("made_on")])
    on_rig = [n for n, c in commands.items() if c.say and "bench" in c.profiles]
    in_leg = ["foot-plate", *(n for n, c in commands.items() if c.say and "leg" in c.profiles)]
    out = [f"# What we know about {content['robot']}", ""]
    if content.get("synthetic"):
        out += ["**Made with the virtual board. No motor was there. These numbers say nothing about a real one.**", ""]
    out += ["Written by `python -m trike_bench report`. The numbers that the robot uses are in "
            f"`calibration/{book.path.name}`.", ""]
    if of_the_rig := troubles(book):
        out += ["## What once went wrong with the rig", "", *of_the_rig, ""]
    for serial, drive in content["drives"].items():
        kind = DRIVES.get(drive["model"], {})
        gaps = [n for n in NEEDED if n not in drive]
        out += chapter(f"## Motor {serial}: {drive.get('name') or kind.get('name', drive['model'])}, CAN number "
                       f"{drive.get('can_id', '?')}", [r for r in runs if r["serial"] == serial], commands, on_rig, drive)
        if of_the_motor := troubles(book, serial):
            out += ["What once went wrong with it:", "", *of_the_motor, ""]
        gaps += ["what was changed since the trouble above"] * bool(book.troubles(serial, still_open=True))
        out += [f"The board holds this motor to {first_torque(drive):g} N·m and 20 rpm, until it has: "
                f"{', '.join(RESULTS.get(g, g) for g in gaps)}." if gaps else
                "Calibrated: the board allows its full torque and speed.", ""]
    others = [r for r in runs if not r["serial"] and r["about"]["command"] in in_leg]
    if others or content["joints"]:
        out += chapter("## The leg", others, commands, in_leg, {})
        gaps = book.missing("leg")
        out += ["Still missing for a whole leg:", "", *(f"- {g}" for g in gaps), ""] if gaps else [
            "All three joints are calibrated.", ""]
    return "\n".join(out).rstrip() + "\n"
