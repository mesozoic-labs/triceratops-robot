# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The calibration file of one robot, or of one motor rig: calibration/<name>.yaml. calibration/README.md explains it.

What belongs to a motor (direction, torque per ampere, scales) is kept by its serial number and goes with it from the
rig into the robot. What belongs to a joint (its zero) is kept by the joint's name.

Such a file is true for one machine only. So each computer writes a number of its own into every file and every
recording that it makes, and asks before it believes one that carries another number.
"""

from __future__ import annotations

import datetime
import math
import re
import secrets
from pathlib import Path

import yaml

from . import link_messages as msg
from .board import Trouble
from .robot import DRIVES, JOINTS

SCHEMA = "triceratops.calibration/v1"
HEAD = """\
# Measured on one real robot or rig, and only true for it. The tools of trike_bench write this file and throw away
# comments: put your own words under `notes`. calibration/README.md explains every line.
"""
SCALES = ("position_range", "velocity_range", "torque_range", "kp_max", "kd_max")
NEEDED = ("first_motion", "direction", "torque_per_amp", "motion")      # before a motor gets its full limits
# What stands about a motor in the file, and the command that finds it out
RESULTS = {"first_motion": "first-motion", "direction": "direction", "torque_per_amp": "torque-constant",
           "motion": "scaling", "quiet": "quiet", "rotor_inertia": "inertia", "hold": "hold"}
OF_THE_RIG = {"load_cell": "load-cell", "foot_plate": "foot-plate"}     # the same without a motor
# What a number in the file may be, for people who change it by hand: far more than any motor and any rig needs. The
# torque per ampere is told as a share of the maker's. The board takes no other (firmware/core/src/calibration.cpp)
RANGES = {"load_cell": {"newton_per_mV_per_V": (150, 350), "zero": (-1, 1), "calibrated_zero": (-1, 1)},
          "foot_plate": {"newton_per_mV_per_V": (-1000, 1000)},     # the hinges carry a part, and it may hang either way
          "disc": {"mass": (1, 8), "outside_mm": (200, 400), "hole_mm": (0, 60), "thick_mm": (2, 15)}}
RANGES_DRIVE = {"direction": {"value": (-1, 1)},
                "torque_per_amp": {"value": (0.5, 1.3), "error": (0, 1), "friction": (0, 10),
                                   "friction_error": (0, 10)},
                "motion": {"position_range": (1, 200), "velocity_range": (1, 500), "torque_range": (1, 200),
                           "kp_max": (1, 5000), "kd_max": (0.1, 500)},
                "first_motion": {"ms": (1, 1000)}, "rotor_inertia": {"value": (0.0001, 1), "error": (0, 1)},
                "hold": {"for_good": (0, 60), "low": (0, 60), "measured_low": (0, 60), "high": (0, 60)}}
# Older files do not have them
MAY_MISS = ("error", "friction", "friction_error", "calibrated_zero", "low", "measured_low", "high", "thick_mm")
# What a result is called in the recording that it came from, where that is not its name in the file
IN_RUN = {"rotor_inertia": {"value": "rotor", "error": "rotor_error"},
          "hold": {"for_good": "worst_for_good", "low": "worst_low", "measured_low": "worst_measured_low",
                   "high": "worst_high"}}
# How far a repeat may lie from the number in the file, as a share, where the file tells no error for it. Two weighings
# with the same scale, and the readings of the manual, which lie a fifth apart
AGAIN = {"newton_per_mV_per_V": 0.02, "torque_range": 0.1, "kp_max": 0.1, "kd_max": 0.1}
UNITS = {"torque_per_amp": "N·m for each ampere", "rotor_inertia": "kg·m²", "load_cell": "N for each mV/V",
         "direction": "for the way in which it counts"}
MARK = ".this-computer"     # beside the calibration files: the number of this computer. Private, git leaves it alone
WHEN = re.compile(r"(\d{4}-\d\d-\d\d)_\d{6}")     # so begins the name of every run
Flag = msg.SlotFlag


class Grave(Trouble):
    """What nobody may forget: a motor that did not let go, a clamp that did not burn. The session writes it into the
    calibration file. said: one sentence for it. test: the command that asks about it the next time, if that is not
    the one that found it. of_motor: it goes with the motor, not with the rig. nothing_moves: until somebody has said
    what was changed, no motor gets any power."""

    def __init__(self, text: str, said: str, test: str = "", of_motor: bool = False,
                 nothing_moves: bool = False) -> None:
        super().__init__(text)
        self.said, self.test, self.of_motor, self.nothing_moves = said, test, of_motor, nothing_moves


def today() -> str:
    return datetime.date.today().isoformat()


def plain(value, digits: int = 17):
    """numpy's numbers as Python's, so that YAML can write them. digits: how many of them say something."""
    if isinstance(value, dict):
        return {str(k): plain(v, digits) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v, digits) for v in value]
    if hasattr(value, "item"):
        value = value.item()
    if isinstance(value, float):
        return None if math.isnan(value) else float(f"{value:.{digits}g}")
    return value


def load(path: Path):
    """What is in a YAML file. People change some of them by hand."""
    try:
        with path.open("rb") as file:           # not its text, so that the message names the file
            return yaml.safe_load(file)
    except yaml.YAMLError as problem:
        raise Trouble(f"{path} cannot be read. Has somebody changed it by hand?\n{problem}") from None


def dates(content) -> list[str]:
    """Every date in a file, the oldest first."""
    found = []
    for key, value in content.items() if isinstance(content, dict) else ():
        found += [str(value)] if key == "date" and value else dates(value)
    return sorted(found)


def when(entry: dict | str) -> tuple[str, str]:
    """Day and run of an entry, or of the name of a run, which begins with its time. The larger one is the newer one."""
    return (entry[:10], entry) if isinstance(entry, str) else (str(entry.get("date", "")), str(entry.get("run", "")))


def apart(what: str, kept: dict, found: dict) -> str:
    """Does a repeat contradict what is known, so that the errors of both do not reach each other? In words."""
    for name in ("value", *AGAIN):
        a, b = kept.get(name), found.get(name)
        if a is None or b is None or name in kept.get("decided", name) and name not in found.get("decided", name):
            continue
        reach = (AGAIN[name] * abs(a) if name in AGAIN else        # an old file may tell no error
                 (kept.get("error") or 0.02 * abs(a)) + (found.get("error") or 0.02 * abs(b)))
        if abs(a - b) > reach:
            return f"{a:.4g} on {kept.get('date', 'an unknown day')} and {b:.4g} now {UNITS.get(what, 'for ' + name)}"
    return ""


def check(path: Path, content: dict) -> None:
    """A slip of the finger in a file that people may change by hand must not reach a motor."""
    def wrong(where: str, name: str, what: str) -> Trouble:
        return Trouble(f"{path}, {where}{name}: {what}. Somebody has changed this file by hand. "
                       "calibration/template.yaml shows how it looks. Put the old number back, or take the test again.")

    def numbers(where: str, entry: dict, ranges: dict) -> None:
        for name, (least, most) in ranges.items():
            if name not in entry:
                if name in MAY_MISS:
                    continue
                raise wrong(where, name, "this line is missing")
            value = entry[name]
            if value is None:
                raise wrong(where, name, "there is no number behind it")
            if isinstance(value, bool) or not isinstance(value, (int, float)) or value != value:
                raise wrong(where, name, f"`{value}` is no number"
                            + (". Write a point, not a comma" if "," in str(value) else ""))
            if not least <= value <= most:
                raise wrong(where, name, f"{value:g} cannot be right. It lies between {least:g} and {most:g}")

    for part, ranges in RANGES.items():
        if isinstance(content.get(part), dict):
            numbers(f"{part}, ", content[part], ranges)
    for serial, drive in content["drives"].items():
        where, model = f"motor {serial}, ", drive.get("model")
        if model not in DRIVES:
            raise wrong(where, "model", f"`{model}` is neither {' nor '.join(DRIVES)}")
        for part, ranges in RANGES_DRIVE.items():
            if not isinstance(drive.get(part), dict):
                if part in drive:
                    raise wrong(where, part, "it does not look as in the template")
                continue
            if part == "torque_per_amp":
                maker = DRIVES[model]["torque_per_phase_arms"]
                ranges = ranges | {"value": tuple(maker * share for share in ranges["value"])}
            numbers(f"{where}{part}, ", drive[part], ranges)
        if drive.get("direction", {}).get("value") not in (None, 1, -1):
            raise wrong(where, "direction", "it is 1 or -1")
    for name, joint in content["joints"].items():
        if "zero" in joint:
            numbers(f"joint {name}, ", joint, {"zero": (-200, 200)})


class Book:
    def __init__(self, path: Path, content: dict) -> None:
        self.path, self.content = path, content
        self.answered: set[str] = set()     # runs whose open trouble somebody has had words for in this sitting

    @classmethod
    def open(cls, path: Path) -> Book:
        """A new one if there is no such file."""
        if not path.exists():
            return cls(path, {"schema": SCHEMA, "robot": path.stem, "who": "", "notes": "", "synthetic": False,
                              "made_on": None, "drives": {}, "joints": {}})
        content = load(path)
        if not isinstance(content, dict) or content.get("schema") != SCHEMA:
            raise Trouble(f"{path} is no calibration file: it does not say `schema: {SCHEMA}`.")
        for part in ("drives", "joints"):
            entries = content.get(part) or {}
            if not isinstance(entries, dict) or not all(isinstance(entry, dict) for entry in entries.values()):
                raise Trouble(f"{path} is damaged: `{part}` does not look as in calibration/template.yaml.")
            content[part] = {str(k): v for k, v in entries.items()}
        for place in (content, *content["drives"].values()):
            troubles, back = place.get("troubles") or [], place.get("taken_back") or {}
            if (not isinstance(troubles, list) or not isinstance(back, dict)
                    or not all(isinstance(t, dict) and {"test", "said", "run"} <= t.keys() for t in troubles)):
                raise Trouble(f"{path} is damaged: `troubles` or `taken_back` does not look as in calibration/"
                              "template.yaml.")
        content["robot"] = path.stem        # also in a file that somebody has copied
        check(path, content)
        return cls(path, content)

    # --- whose it is --------------------------------------------------------------------------------------------------

    def marks(self) -> list[str]:
        """The number of this computer, and those of others whose files the person has called her own."""
        path = self.path.parent / MARK
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f"c{secrets.token_hex(4)}\n", encoding="utf-8")
        return path.read_text(encoding="utf-8").split()

    def is_ours(self, about: dict | None = None) -> bool:
        """Was this file made here, or the recording whose run.yaml says `about`?"""
        if about is None and not self.path.exists():
            return True
        return (self.content if about is None else about).get("made_on") in self.marks()

    def ask_whose(self, person) -> None:
        """A load cell, a clamp and a motor's direction of somebody else can break this rig. So a file that was not made
        here is asked for once, by its name and its date."""
        if self.is_ours():
            return
        last, who = (dates(self.content) or ["no date"])[-1], self.content.get("who") or "nobody has written who"
        motors = ", ".join(self.content["drives"]) or "none yet"
        if not person.yes(f"{self.path} was not made on this computer. Its last entry is of {last}, by: {who}. Motors: "
                          f"{motors}. Did you make it yourself, with exactly this rig or robot, its load cell and these "
                          "motors?"):
            raise Trouble("Then its numbers belong to another machine, and they could break yours. Give yours a name "
                          "that is not taken: export TRIKE_ROBOT=NAME. The tools begin a new file for it.")
        if self.content.get("made_on"):
            with (self.path.parent / MARK).open("a", encoding="utf-8") as file:
                file.write(f"{self.content['made_on']}\n")
        else:
            self.content["made_on"] = self.marks()[0]
            self.save()

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if not self.path.exists() and not self.content.get("made_on"):
            self.content["made_on"] = self.marks()[0]
        text = HEAD + yaml.safe_dump(plain(self.content), sort_keys=False, allow_unicode=True, width=118)
        beside = self.path.with_name(self.path.name + ".new")       # so that a power cut leaves the old file or the new
        beside.write_text(text, encoding="utf-8")
        beside.replace(self.path)

    def same_as_recorded(self, folders: list[Path]) -> None:
        """Every result names the run that it came from. Where that run still lies in one of these folders, both have to
        say the same. A number that two fingers have swapped looks like any other."""
        for serial, drive in self.content["drives"].items():
            for part, entry in drive.items():
                run = entry.get("run") if isinstance(entry, dict) and part in RESULTS else None
                places = [folder / str(run) for folder in folders if run]
                place = next((p for p in places if (p / "result.yaml").exists()), None)
                recorded = load(place / "result.yaml") if place else None
                if not isinstance(recorded, dict):
                    continue
                for name in RANGES_DRIVE.get(part, {}):
                    mine, theirs = entry.get(name), recorded.get(IN_RUN.get(part, {}).get(name, name))
                    if (isinstance(mine, (int, float)) and isinstance(theirs, (int, float))
                            and not math.isclose(mine, theirs, rel_tol=1e-4, abs_tol=1e-6)):
                        raise Trouble(f"{self.path}, motor {serial}, {part}, {name}: {mine:g}. But the run that it names "
                                      f"has found {theirs:g}. Somebody has changed one of them by hand, or worked out that "
                                      "run again and not kept it. This makes both anew from the recording:\n"
                                      f"python -m trike_bench analyze {place} --keep")

    def clock(self) -> None:
        """What is newer counts. That only works while the computer knows what day it is."""
        last = (dates(self.content) or [""])[-1]
        if last > today():
            raise Trouble(f"This computer believes that today is {today()}, but the last entry in {self.path} is of "
                          f"{last}. Set the clock of the computer, then start again.")

    # --- motors -------------------------------------------------------------------------------------------------------

    def drive(self, serial: str) -> dict:
        try:
            return self.content["drives"][serial]
        except KeyError:
            raise Trouble(f"{self.path} does not know a motor {serial}. Begin with: python -m trike_bench setup-drive"
                          ) from None

    def on_rig(self) -> str:
        """Serial number of the motor that setup-drive saw last on the rig."""
        serial = str(self.content.get("on_rig") or "")
        if not serial:
            raise Trouble("Which motor is on the rig? Begin with: python -m trike_bench setup-drive")
        self.drive(serial)
        return serial

    def known(self, serial: str) -> str:
        """What has been measured on this motor and when, in words. Empty if nothing has."""
        drive = self.content["drives"].get(serial, {})
        done = [f"{command} ({drive[what].get('date', 'no date')})" for what, command in RESULTS.items()
                if isinstance(drive.get(what), dict)]
        return ", ".join(done)

    def in_words(self, serial: str) -> str:
        drive = self.drive(serial)
        return f"motor {serial} ({drive['model']}, CAN number {drive.get('can_id', '?')})"

    def note(self, serial: str, what: str, values: dict, run: Path, adds: bool = False) -> None:
        """Writes one result of a run, with its day and its folder: about a motor, or, without a serial number, about the
        rig. adds: it leaves in place what other runs have found."""
        place = self.drive(serial) if serial else self.content
        self.gate(serial, what, values, run, adds)
        day = WHEN.match(run.name)
        place[what] = {**values, "date": day[1] if day else today(), "run": run.name}
        back = place.get("taken_back") or {}
        if back.pop(what, "") and not back:
            del place["taken_back"]

    def gate(self, serial: str, what: str, values: dict, run: Path, adds: bool = False) -> None:
        """The one place that decides whether a run may write its result. Newer knowledge is never replaced by older.
        What has been taken back stays away. And a repeat that contradicts what is known needs somebody who says what
        was changed in between."""
        place = self.drive(serial) if serial else self.content
        about = load(run / "run.yaml") if (run / "run.yaml").exists() else {}
        changed, command = about.get("changed") or {}, (RESULTS | OF_THE_RIG).get(what, what)
        kept, back = place.get(what) or {}, (place.get("taken_back") or {}).get(what, "")
        nothing = "Nothing was written into the file."
        timed = WHEN.match(run.name)
        if timed and not adds and WHEN.match(str(kept.get("run", ""))) and str(kept["run"]) > run.name:
            raise Trouble(f"{self.path} has a newer result for this, from {kept['run']}. The one of {run.name} does "
                          f"not replace it. {nothing}")
        if timed and back and when(back) > when(run.name):
            raise Trouble(f"{back} has taken back what was known about this. The older {run.name} does not bring it "
                          f"back: take the test again. {nothing}")
        old, now = (about.get("drive") or {}).get("version"), place.get("version")
        if serial and old and now and old != now:
            raise Trouble(f"In {run.name} the program inside the motor was of {old}, now it is of {now}. What was "
                          f"measured with another program does not count: take the test again. {nothing}")
        for t in self.troubles(serial, still_open=True):
            if t["run"] not in changed and (timed and t["run"] > run.name or t["test"].split()[0] == command):
                raise Trouble(f"A trouble is still open, from {t['run']}: {t['said']}. {run.name} does not count until "
                              f"`{t['test']}` has gone well after somebody has said what was changed. {nothing}")
        found = apart(what, kept, values) if kept.get("run") != run.name else ""
        if found and not any(t["run"] in changed for t in self.troubles(serial) if t["test"].split()[0] == command):
            self.trouble(command, f"two runs contradict each other: {found}", run.name, serial)
            raise Trouble(f"THIS CONTRADICTS WHAT IS KNOWN: {found}, and the errors of the two do not reach each other. "
                          f"One of them is wrong. {self.path} keeps the old number. Look for what was different: the hole "
                          "of the load line, a screw, the disc, another motor or load cell. Then take the test again. It "
                          "asks what you have changed.")

    # --- what must not be forgotten -----------------------------------------------------------------------------------

    def troubles(self, serial: str = "", still_open: bool = False) -> list[dict]:
        """What once went wrong with this motor, or, without one, with the rig itself, the oldest first."""
        place = self.content["drives"].get(serial, {}) if serial else self.content
        return [t for t in place.get("troubles") or [] if not (still_open and t.get("closed"))]

    def trouble(self, test: str, said: str, run: str, serial: str = "", nothing_moves: bool = False) -> None:
        """Writes down for good that something went wrong. It stays open until a good run of the same test, whose person
        had words for what was changed."""
        place, day = self.drive(serial) if serial else self.content, WHEN.match(run)
        known = place["troubles"] = list(place.get("troubles") or [])
        if not any(t["run"] == run and t["test"] == test for t in known):
            known.append({"test": test, "said": said, "date": day[1] if day else today(), "run": run}
                         | ({"nothing_moves": True} if nothing_moves else {}))
            known.sort(key=lambda t: t["run"])
        self.save()

    def settle(self, about: dict, run: str) -> list[dict]:
        """After a good run. It closes each trouble of its test for which its person had words. Returns the others."""
        words, stay = about.get("changed") or {}, []
        for serial in {"", (about.get("drive") or {}).get("serial") or ""}:
            for t in self.troubles(serial, still_open=True):
                if not asks(t, about["command"], (about.get("settings") or {}).get("button")) or t["run"] >= run:
                    continue
                if words.get(t["run"]):
                    t |= {"changed": words[t["run"]], "closed": run}
                else:
                    stay.append(t)
        return stay

    def take_back(self, serial: str, results: list[str], run: str) -> None:
        """These results do not count any more since this run, also not when somebody works out an old one again."""
        drive = self.drive(serial)
        for what in results:
            drive.pop(what, None)
        drive["taken_back"] = (drive.get("taken_back") or {}) | dict.fromkeys(results, run)
        self.save()

    def beside(self, person=None) -> dict[Path, Book]:
        """The other files of this folder that know a motor: real ones beside a real one, virtual beside virtual. One
        with a typing error is left out, and the person hears of it, unless this file has named it as its source."""
        found = {}
        for path in sorted(self.path.parent.glob("*.yaml")):
            if path.name in (self.path.name, "template.yaml"):
                continue
            try:
                book = Book.open(path)
            except Trouble as problem:
                if path.stem == self.content.get("motors_from"):
                    raise
                if person:
                    person.tell(f"{problem}\nSo nothing of that file counts here.")
                continue
            if book.content["drives"] and bool(book.content.get("synthetic")) == bool(self.content.get("synthetic")):
                found[path] = book
        return found

    def ask_source(self, person) -> None:
        """A leg's motors were measured on the rig. The person says once in which file, and this file remembers it."""
        files = {path.stem: book for path, book in self.beside(person).items()}
        if self.content.get("motors_from") in files or not files:
            return
        mine = [name for name, book in files.items() if book.is_ours()]
        newest = max(mine, key=lambda name: dates(files[name].content)[-1:], default="")
        for name, book in files.items():
            person.tell(f"{name}: motors {', '.join(book.content['drives'])}; last entry of "
                        f"{(dates(book.content) or ['no date'])[-1]}"
                        + ("" if book.is_ours() else ". It was not made on this computer") + ".")
        while (name := person.ask("Which of these files has the results of your motor rig?"
                                  + (f" Only Enter means {newest}." if newest else "")) or newest) not in files:
            person.tell(f"There are: {', '.join(files)}.")
        files[name].ask_whose(person)
        self.content["motors_from"] = name

    def others(self) -> dict[str, dict[Path, dict]]:
        """What the file of the rig knows about motors, by serial number. Until the person has named that file: what
        this computer's own files know. Never somebody else's."""
        found: dict[str, dict[Path, dict]] = {}
        source = self.content.get("motors_from")
        for path, book in self.beside().items():
            if path.stem == source if source else book.is_ours():
                for serial, drive in book.content["drives"].items():
                    found.setdefault(serial, {})[path] = drive
        return found

    def take(self, serial: str) -> list[str]:
        """Brings what this file knows about a motor up to date. Returns what it took from which file."""
        said = []
        for path, theirs in self.others().get(serial, {}).items():
            mine = self.content["drives"].get(serial, {})
            both = later(mine, theirs)
            new = [what for what, value in both.items() if isinstance(value, dict) and mine.get(what) != value
                   and what != "taken_back"]
            gone = [command for what, command in RESULTS.items() if what in mine and what not in both]
            if both != mine:
                self.content["drives"][serial] = both
                said.append(f"Taken over from {path} for motor {serial}: {', '.join(new) or 'its name and number'}.")
            if gone:
                said.append(f"{path} has taken back what `{'`, `'.join(gone)}` once found out about motor {serial}. So it "
                            "does not count here any more either.")
        return said + [f"Motor {serial} has an open trouble, from {t['run']}: {t['said']}."
                       for t in self.troubles(serial, still_open=True)]

    # --- what the board gets ------------------------------------------------------------------------------------------

    def message(self, slot: int, node: int, serial: str | None, zero: float = math.nan) -> msg.Calibration:
        """serial: None for a motor of which nothing is known. zero: the drive's own angle at the joint's zero."""
        c = msg.Calibration(slot=slot, node=node, direction=1, config_hash=msg.CONFIG_HASH,
                            date=int(today().replace("-", "")))
        drive = self.drive(serial) if serial else {}
        flags = Flag(0)
        if not math.isnan(zero):
            c.drive_zero = zero
            flags |= Flag.ZEROED
        if "direction" in drive:
            c.direction = drive["direction"]["value"]
            flags |= Flag.DIRECTION_CONFIRMED
        wait = [t for t in self.troubles(serial or "", still_open=True) if t["run"] not in self.answered]
        if "torque_per_amp" in drive and "first_motion" in drive and not wait:      # this one opens the full limits
            c.torque_per_amp = drive["torque_per_amp"]["value"]
            flags |= Flag.TORQUE_CONFIRMED
        if "motion" in drive:
            for scale in SCALES:
                setattr(c, f"motion_{scale}", drive["motion"][scale])
            flags |= Flag.MOTION_CONFIRMED
        if "first_motion" in drive:
            flags |= Flag.TIMEOUT_CONFIRMED
        if drive.get("label_read"):             # a person read the label, for a motor that does not tell its name
            flags |= Flag.MODEL_MATCHES
        c.flags = flags
        return c

    def missing(self, profile: str) -> list[str]:
        """What a leg or a robot still needs before the board opens its full limits."""
        gaps = []
        for name, node, _ in msg.PROFILES[profile][1]:
            joint = self.content["joints"].get(name)
            if not joint:
                gaps.append(f"{name}: no motor and no zero")
                continue
            if joint.get("can_id") != node:
                gaps.append(f"{name}: its zero was taken with CAN ID {joint.get('can_id')}, it has to be {node}")
            drive = self.drive(str(joint["drive"]))
            if drive["model"] != JOINTS[name]["drive"]:
                gaps.append(f"{name}: motor {joint['drive']} is an {drive['model']}, not an {JOINTS[name]['drive']}")
            gaps += [f"{name}: motor {joint['drive']} has no {what}" for what in NEEDED if what not in drive]
            gaps += [f"{name}: motor {joint['drive']} has an open trouble, from {t['run']}: {t['said']}. First, on the "
                     f"rig: python -m trike_bench {t['test']}"
                     for t in self.troubles(str(joint["drive"]), still_open=True)]
        return gaps


def asks(trouble: dict, command: str, button) -> bool:
    """Is it a run of this command that asks about that trouble? button: with the option --button."""
    name, *options = trouble["test"].split()
    return name == command and ("--button" not in options or button is True)


def later(mine: dict, theirs: dict) -> dict:
    """Two notes about the same motor in one: of each result the later one, the rest from the file that saw it last. What
    one of them has taken back is gone from both, and a trouble that one of them knows stands in both."""
    last, first = (theirs, mine) if str(theirs.get("seen", "")) > str(mine.get("seen", "")) else (mine, theirs)
    both = {**first, **last}
    for what in both:
        if isinstance(first.get(what), dict) and isinstance(last.get(what), dict):
            both[what] = first[what] if when(first[what]) > when(last[what]) else last[what]
    back = {what: max((d.get("taken_back") or {}).get(what, "") for d in (first, last)) for what in RESULTS}
    for what in [what for what in RESULTS if what in both and back[what] and when(back[what]) > when(both[what])]:
        del both[what]
    both["taken_back"] = {what: run for what, run in back.items() if run and what not in both}
    known = {(t["run"], t["test"], bool(t.get("closed"))): t for d in (first, last) for t in d.get("troubles") or []}
    both["troubles"] = [t for (run, test, closed), t in sorted(known.items(), key=lambda x: x[0])
                        if closed or (run, test, True) not in known]
    return {what: value for what, value in both.items() if value or what not in ("taken_back", "troubles")}


def model_of(name: str) -> str:
    """X4 or X6, from a label or from what the drive says about itself. Empty for anything else."""
    return next((model for model in DRIVES if model in name.upper()), "")
