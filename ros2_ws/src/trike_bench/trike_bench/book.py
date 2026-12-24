"""The calibration file of one robot, or of one motor rig: calibration/<name>.yaml. calibration/README.md explains it.

What belongs to a motor (direction, torque per ampere, scales) is kept by its serial number and goes with it from the
rig into the robot. What belongs to a joint (its zero) is kept by the joint's name.
"""

from __future__ import annotations

import datetime
import math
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
Flag = msg.SlotFlag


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


class Book:
    def __init__(self, path: Path, content: dict) -> None:
        self.path, self.content = path, content

    @classmethod
    def open(cls, path: Path) -> Book:
        """A new one if there is no such file."""
        if not path.exists():
            return cls(path, {"schema": SCHEMA, "robot": path.stem, "who": "", "notes": "", "synthetic": False,
                              "drives": {}, "joints": {}})
        content = load(path)
        if not isinstance(content, dict) or content.get("schema") != SCHEMA:
            raise Trouble(f"{path} is no calibration file: it does not say `schema: {SCHEMA}`.")
        for part in ("drives", "joints"):
            entries = content.get(part) or {}
            if not isinstance(entries, dict) or not all(isinstance(entry, dict) for entry in entries.values()):
                raise Trouble(f"{path} is damaged: `{part}` does not look as in calibration/template.yaml.")
            content[part] = {str(k): v for k, v in entries.items()}
        content["robot"] = path.stem        # also in a file that somebody has copied
        return cls(path, content)

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        text = HEAD + yaml.safe_dump(plain(self.content), sort_keys=False, allow_unicode=True, width=118)
        beside = self.path.with_name(self.path.name + ".new")       # so that a power cut leaves the old file or the new
        beside.write_text(text, encoding="utf-8")
        beside.replace(self.path)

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

    def note(self, serial: str, what: str, values: dict, run: Path | None = None) -> None:
        """Writes one result about a motor, with its date and the folder of the run."""
        self.drive(serial)[what] = {**values, "date": today(), **({"run": run.name} if run else {})}

    def others(self) -> dict[str, dict[Path, dict]]:
        """What the other files of this folder know about motors, by serial number: a leg finds the rig's results."""
        found: dict[str, dict[Path, dict]] = {}
        for path in sorted(self.path.parent.glob("*.yaml")):
            if path.name in (self.path.name, "template.yaml"):
                continue
            content = Book.open(path).content
            if bool(content.get("synthetic")) == bool(self.content.get("synthetic")):
                for serial, drive in content["drives"].items():
                    found.setdefault(serial, {})[path] = drive
        return found

    def take(self, serial: str) -> list[str]:
        """Brings what this file knows about a motor up to date. Returns what it took from which file."""
        said = []
        for path, theirs in self.others().get(serial, {}).items():
            mine = self.content["drives"].get(serial, {})
            both = later(mine, theirs)
            new = [what for what, value in both.items() if isinstance(value, dict) and mine.get(what) != value]
            if both != mine:
                self.content["drives"][serial] = both
                said.append(f"Taken over from {path} for motor {serial}: {', '.join(new) or 'its name and number'}.")
        return said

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
        if "torque_per_amp" in drive and "first_motion" in drive:       # this one opens the full limits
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
        return gaps


def later(mine: dict, theirs: dict) -> dict:
    """Two notes about the same motor in one: of each result the later one, the rest from the file that saw it last."""
    def when(result: dict) -> tuple[str, str]:
        return str(result.get("date", "")), str(result.get("run", ""))      # the name of a run begins with its time

    last, first = (theirs, mine) if str(theirs.get("seen", "")) > str(mine.get("seen", "")) else (mine, theirs)
    both = {**first, **last}
    for what in both:
        if isinstance(first.get(what), dict) and isinstance(last.get(what), dict):
            both[what] = first[what] if when(first[what]) > when(last[what]) else last[what]
    return both


def model_of(name: str) -> str:
    """X4 or X6, from a label or from what the drive says about itself. Empty for anything else."""
    return next((model for model in DRIVES if model in name.upper()), "")
