# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""python -m trike_bench <command>: the measuring tools for the motor rig and the first leg.

A measuring command asks first and moves then. It writes what it saw into bench_data/<robot>/<date>_<command>/, works
out the result, and keeps what belongs to the motor in calibration/<robot>.yaml. However it ends, the drives are limp
and the board has taken its permit for the 48 V back.
"""

from __future__ import annotations

import argparse
import sys
import traceback
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

from . import arm, cork, delay, disc, drives, export, first, foot, free, hold, leg, rig, share, stops, stumble, watch
from .board import Trouble
from .book import Book, load, when
from .log import Run, older, read, summary
from .person import Person, signals
from .report import report
from .session import Session, choose_book, home, write_result


@dataclass
class Command:
    """One measuring command. Measuring and analyzing are apart, so that an old log can be analyzed again."""

    help: str
    measure: Callable[[Session, argparse.Namespace], None]
    analyze: Callable[[Run], dict] | None = None
    say: Callable[[dict], list[str]] | None = None
    keep: Callable[[Book, Run, dict], None] | None = None       # what goes into the calibration file
    more: Callable[[dict, Run], dict] | None = None             # what follows together with older runs
    options: list[Callable[[argparse.ArgumentParser], None]] = field(default_factory=list)
    profiles: tuple[str, ...] = ("bench",)      # "": no motors, and no permit
    trouble: str = ""           # whose trouble it is when the result holds one: the motor's or the rig's

    def words(self, result: dict) -> list[str]:
        """The result in words, with the doubt that goes for everything that came from the load cell."""
        return self.say(result) + [rig.NOT_CALIBRATED] * (result.get("load_cell_calibrated") is False)


def keep_cell(book: Book, run: Run, r: dict) -> None:
    known, name = book.content.get("load_cell") or {}, run.folder.name
    if "moved_N" not in r:
        found = {"newton_per_mV_per_V": r["newton_per_mV_per_V"], "zero": r["zero"], "calibrated_zero": r["zero"]}
        if str(known.get("zero_run") or "") > name:         # somebody has read the zero again since that day
            found |= {k: known[k] for k in ("zero", "zero_date", "zero_run")}
        return book.note("", "load_cell", found, run.folder)
    last = max(str(known.get("run") or ""), str(known.get("zero_run") or ""))
    if last > name:
        raise Trouble(f"{book.path} has a newer zero, from {last}. The one of {name} does not replace it. Nothing was "
                      "written into the file.")
    known |= {"calibrated_zero": known.get("calibrated_zero", known["zero"]), "zero": r["zero"],
              "zero_date": when(name)[0], "zero_run": name}


def keep_constant(book: Book, run: Run, r: dict) -> None:
    serial = run.about["drive"]["serial"]
    known = book.drive(serial).get("direction")
    if known and known["value"] != r["direction"]:
        raise Trouble("The arm went down where it should go up. Either an answer in `direction` was wrong, or the load "
                      "cell counts backward. Nothing was written into the calibration file.")
    book.note(serial, "torque_per_amp", {k: r[k] for k in ("value", "error", "most", "friction", "friction_error",
                                                           "motor_C")}, run.folder)


def keep_scaling(book: Book, run: Run, r: dict) -> None:
    serial = run.about["drive"]["serial"]
    motion = dict(book.drive(serial).get("motion", {}))
    names = ("position_range", "velocity_range", "torque_range", "kp_max", "kd_max")
    motion |= {k: r[k] for k in names if k in r}
    motion.setdefault("position_range", arm.NOMINAL["position_range"])
    motion.setdefault("velocity_range", arm.NOMINAL["velocity_range"])
    if "torque_range" not in motion:
        raise Trouble("Begin with `scaling` in setup A.")
    decided = set(motion.get("decided", [])) | {k for k in names if k in r}
    motion["decided"] = [k for k in names if k in decided]
    book.note(serial, "motion", motion, run.folder, adds=True)


def before(run: Run) -> list[Run]:
    """What the same command has found out about the same motor before, on the same rig."""
    return [r for r in older(run.folder.parent, run.about["command"], [run.about.get("made_on")],
                             run.about["drive"]["serial"]) if r.folder != run.folder]


def with_other_hole(result: dict, run: Run) -> dict:
    return arm.both_holes(result, before(run))


def with_both_setups(result: dict, run: Run) -> dict:
    return disc.with_the_disc(result, [*before(run), Run(run.folder, run.about, run.samples, run.events, result)])


def direction_on(profile: str):
    """On the rig the motor turns by itself, in a leg a person moves the joints."""
    return free if profile == "bench" else leg


COMMANDS: dict[str, Command] = {
    "find": Command("list every motor on the cables, whatever its number is", drives.measure_find,
                    profiles=("bench", "leg", "robot")),
    "setup-drive": Command("one new motor: who is it, its timeout, its CAN number", drives.measure_setup,
                           options=[drives.setup_options], profiles=("bench", "leg")),
    "first-motion": Command("free: the very first run of a motor. Does it tell its angle, does it let go when it is "
                            "told to, and does it switch itself off when nobody talks to it?", first.measure,
                            first.analyze, first.say, first.keep, trouble="motor"),
    "direction": Command("free: which way does the motor count? In a leg you move the joints by hand",
                         lambda s, o: direction_on(s.profile).measure_direction(s, o),
                         lambda run: direction_on(run.about["profile"]).analyze_direction(run),
                         lambda r: (leg if "joints" in r else free).say_direction(r),
                         lambda book, run, r: direction_on(run.about["profile"]).keep_direction(book, run, r),
                         options=[leg.options], profiles=("bench", "leg", "robot")),
    "remember": Command("free: does it still know where it stands after the power was off?", free.measure_remember,
                        free.analyze_remember, free.say_remember),
    "load-cell": Command("calibrate the load cell with weights, off the rig and without 48 V", arm.measure_cell,
                         arm.analyze_cell, arm.say_cell, keep_cell, options=[arm.cell_options],
                         profiles=("",)),
    "torque-constant": Command("setup A: how much torque an ampere makes", arm.measure_sweep, arm.analyze_constant,
                               arm.say_constant, keep_constant, options=[arm.sweep_options]),
    "scaling": Command("setup A, then free: what the numbers of the motor's motion mode mean", arm.measure_scaling,
                       arm.analyze_scaling, arm.say_scaling, keep_scaling, options=[arm.lever_options]),
    "gear": Command("setup A with both holes: how much the gear gives, and its play", arm.measure_sweep,
                    arm.analyze_gear, arm.say_gear, more=with_other_hole, options=[arm.sweep_options]),
    "delay": Command("setup A: how long from a command to the torque?", delay.measure, delay.analyze, delay.say,
                     options=[delay.options]),
    "hold": Command("setup A: how much torque does it hold for good? An hour or more for each of three positions",
                    hold.measure, hold.analyze, hold.say, hold.keep, more=hold.three_positions, options=[hold.options]),
    "quiet": Command("free: can it creep evenly and quietly, as slow gestures need it?", free.measure_quiet,
                     free.analyze_quiet, free.say_quiet, free.keep_quiet),
    "first-braking": Command("free and with the disc: does the clamp burn what a braking motor gives back?",
                             disc.measure_braking, disc.analyze_braking, disc.say_braking,
                             options=[disc.braking_options], trouble="rig"),
    "inertia": Command("free, then with the disc: how heavy does the rotor feel at the output?", disc.measure_inertia,
                       disc.analyze_inertia, disc.say_inertia, disc.keep_inertia, more=with_both_setups,
                       options=[disc.inertia_options]),
    "zero": Command("a leg with the pins in: where is the zero of each joint?", leg.measure_zero, leg.analyze_zero,
                    leg.say_zero, options=[leg.options], profiles=("leg", "robot")),
    "load": Command("send calibration/ROBOT.yaml to the board again, after its program was flashed", leg.measure_load,
                    options=[leg.options], profiles=("leg", "robot")),
    "foot-plate": Command("calibrate the plate under the foot of a leg with a weight, without 48 V", foot.measure_plate,
                          foot.analyze_plate, foot.say_plate, foot.keep_plate, profiles=("",)),
    "press": Command("a leg on its stand, setup B: does the plate feel what the motors say?", foot.measure_press,
                     foot.analyze_press, foot.say_press, options=[foot.press_options], profiles=("leg",)),
    "warm": Command("a leg on its stand, setup B: how warm do the motors get in their own places?", foot.measure_warm,
                    foot.analyze_warm, foot.say_warm, options=[foot.warm_options], profiles=("leg",)),
    "stumble": Command("a leg on its stand, setup D, the last test: the foot runs against a bar. It may break a motor",
                       stumble.measure, stumble.analyze, stumble.say, options=[stumble.options], profiles=("leg",)),
    "stops": Command("press the stop button twenty times: is everything at rest before the power goes?",
                     stops.measure, stops.analyze, stops.say, options=[stops.options], profiles=("bench", "leg")),
    "brake": Command("setup C, an extra: torque and current while it turns against the brake", cork.measure,
                     cork.analyze, cork.say, options=[cork.options]),
    "speed": Command("with the disc, last of all: up to the highest speed, then harder and harder braking",
                     disc.measure_speed, disc.analyze_speed, disc.say_speed, options=[disc.speed_options]),
}


def finish(name: str, folder: Path, person: Person, book: Book | None) -> dict:
    """Works out the result of a run, writes it beside the log and says it. With a book, it is kept there."""
    command = COMMANDS[name]
    try:
        run = read(folder)
        result = command.analyze(run)
        if (run.about.get("settings") or {}).get("load_cell_calibrated") is False:
            result = result | {"load_cell_calibrated": False}
    except FileNotFoundError as problem:
        ended = summary(folder).about.get("ended", "the computer or the program crashed")
        raise Trouble(f"{Path(problem.filename).name} is missing in {folder}. "
                      + ("" if ended == "complete" else f"The test was not finished: {ended}. ")
                      + "Nothing can be worked out from it, and nothing was kept.") from problem
    except (ArithmeticError, LookupError, TypeError, ValueError) as problem:
        ours = [f for f in traceback.extract_tb(problem.__traceback__) if Path(f.filename).parent.name == __package__]
        raise Trouble(f"The recording {folder} cannot be worked out: {type(problem).__name__} in "
                      f"{Path(ours[-1].filename).name}, line {ours[-1].lineno}. Either a part of it is missing, or "
                      "this program has a mistake. If the test went well, send us the folder.") from problem
    ended = run.about.get("ended", "the computer or the program crashed")
    if ended != "complete":         # what is missing at its end may be what matters
        result = result | {"good": False, "why": [*result.get("why", []), f"the test was not finished: {ended}"]}
    if command.more:
        result = command.more(result, run)
    write_result(folder, ({"synthetic": True} if run.about.get("synthetic") else {}) | result)
    person.tell("\n" + "\n".join(command.words(result)))
    if not result.get("good", True):
        person.tell("This result is not good enough to be used: " + "; ".join(result["why"]) + ".")
        if book and command.trouble and result.get("trouble"):
            serial = run.about["drive"]["serial"] if command.trouble == "motor" else ""
            book.trouble(name, result["trouble"], folder.name, serial)
            person.tell(f"That is written into {book.path}, and it stays there. The next run of `{name}` asks what you "
                        "have changed.")
    elif book:
        stay = book.settle(run.about, folder.name) if result.get("passed", True) else []
        if stay:
            person.tell(f"THE TROUBLE STAYS OPEN, from {', '.join(t['run'] for t in stay)}: {stay[-1]['said']}. This run "
                        "was good, but nobody has said what was changed since then, and what goes wrong only sometimes is "
                        "worse than what always does. If you do not find the reason, send us the folders of all these "
                        f"runs: {share.FORM}")
        elif command.keep:
            command.keep(book, run, result)
            person.tell(f"Written into {book.path}")
        book.save()
    return result


def perform(name: str, options: argparse.Namespace, book: Book, person: Person | None = None, port=None,
            out: Path | None = None) -> dict:
    """One measuring command from the first question to the result."""
    command = COMMANDS[name]
    person = person or Person()
    book.ask_whose(person)
    book.clock()
    runs = out or home() / "bench_data" / book.path.stem
    book.same_as_recorded([runs, runs.parent / str(book.content.get("motors_from") or book.path.stem)])
    profile = getattr(options, "profile", None) or command.profiles[0]
    with Session(name, profile, book, person, port or getattr(options, "port", None), out,
                 getattr(options, "note", "") or "", getattr(options, "button", False) is True) as s:
        command.measure(s, options)
        folder = s.log.folder if s.log else None
    person.board = None
    return finish(name, folder, person, book) if folder and command.analyze else {}


def parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(prog="python -m trike_bench", description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = top.add_subparsers(dest="command", metavar="command", required=True)
    p = commands.add_parser("watch", help="show what the board sees. No motor moves", description=watch.__doc__,
                            formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", help="the board's serial port, if it is not found by itself")
    watch.options(p)
    for name, command in COMMANDS.items():
        p = commands.add_parser(name, help=command.help, description=command.help)
        p.add_argument("--robot", default="", help="whose calibration: calibration/ROBOT.yaml")
        p.add_argument("--port", help="the board's serial port, if it is not found by itself")
        p.add_argument("--note", help="a remark that goes into the log")
        if len(command.profiles) > 1:
            p.add_argument("--profile", choices=command.profiles, default=command.profiles[0])
        for add in command.options:
            add(p)
    p = commands.add_parser("analyze", help="work out the result of an old run again. No board is needed")
    p.add_argument("folder", type=Path, help="bench_data/ROBOT/<date>_<command>")
    p.add_argument("--keep", action="store_true", help="also write the result into calibration/ROBOT.yaml")
    p = commands.add_parser("report", help="everything that is known about each motor, on one page")
    p.add_argument("--robot", default="", help="whose motors: calibration/ROBOT.yaml")
    p = commands.add_parser("share", help="copy everything that was measured into measurements/NAME, ready to be sent",
                            description=share.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot", default="", help="whose measurements: calibration/ROBOT.yaml")
    share.options(p)
    p = commands.add_parser("export", help="write runs as one file for the training project",
                            description=export.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("plan", type=Path, help="bench_data/ROBOT/export.yaml, which says what each run is for")
    return top


def at_the_desk(options: argparse.Namespace) -> bool:
    """The commands that need no board. False if it is none of them."""
    if options.command == "analyze":
        about = load(options.folder / "run.yaml")
        if not COMMANDS[about["command"]].analyze:
            raise Trouble(f"There is nothing to work out in a run of `{about['command']}`.")
        book = Book.open(home() / "calibration" / f"{about['robot']}.yaml") if options.keep else None
        if book and not book.is_ours(about):
            raise Trouble(f"{options.folder} was not made on this computer. So its numbers do not go into {book.path}. "
                          "Without --keep you can look at them.")
        finish(about["command"], options.folder, Person(), book)
    elif options.command == "report":
        book = Book.open(choose_book(options.robot))
        if not book.path.exists():
            raise Trouble(f"There is no {book.path}. Is the name right? The first measurement makes this file.")
        folder = home() / "bench_data" / book.path.stem
        text = report(book, folder, COMMANDS)
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "report.md").write_text(text, encoding="utf-8")
        print(f"{text}\nWritten into {folder / 'report.md'}")
    elif options.command == "share":
        book = Book.open(choose_book(options.robot))
        runs = home() / "bench_data" / book.path.stem
        print(share.share(book, runs, home(), options.new_name, report(book, runs, COMMANDS)))
    elif options.command == "export":
        out = options.plan.with_name("robot-bench.json")
        export.write(options.plan, out)
        print(f"Written: {out}")
    else:
        return False
    return True


def main(argv: list[str] | None = None) -> int:
    options = parser().parse_args(argv)
    try:
        with signals():
            if options.command == "watch":
                watch.watch(options.profile, options.port)
            elif not at_the_desk(options):
                perform(options.command, options, Book.open(choose_book(options.robot)))
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130
    except (Trouble, OSError) as problem:
        print(f"\n{problem}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
