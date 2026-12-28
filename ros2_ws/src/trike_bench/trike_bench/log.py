# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""A run on disk: a folder with run.yaml (who, what, when, with what), samples.csv and events.csv, later result.yaml.

The columns are those of the bench plan (hardware/triceratops_build/bench/BENCH_PLAN_FORELEG.md), and five more at the
end. An empty cell means that nobody measured it. bench_data/README.md explains every column.
"""

from __future__ import annotations

import csv
import gzip
import math
import queue
import threading
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from . import link_messages as msg
from .board import Trouble
from .book import load

SAMPLES = ("t_us seq bus node joint tick_us tx_us rx_us feedback_sample_us cmd_pos_rad actual_pos_rad "
           "actual_speed_rad_s current_A torque_measured_Nm bus_V bus_signed_A case_C drive_temp_C status drop_count "
           "cmd_torque_Nm torque_drive_Nm load_cell_mV_per_V plate_C room_C").split()
EVENTS = "t_us source event state seq details".split()
WORDS = {"joint", "status", "source", "event", "state", "details"}
MEANS = {"actual_pos_rad", "actual_speed_rad_s", "current_A", "torque_measured_Nm", "bus_V", "bus_signed_A", "case_C",
         "drive_temp_C", "cmd_torque_Nm", "torque_drive_Nm", "load_cell_mV_per_V", "plate_C", "room_C"}
DIGITS = {"bus_V": 2, "case_C": 2, "drive_temp_C": 2, "plate_C": 2, "room_C": 2, "bus_signed_A": 3, "current_A": 3}
FORMATS = [f"%.{DIGITS.get(column, 5)}f" for column in SAMPLES]


def cell_mean(status: msg.Status) -> float:
    """The load cell's samples since the last status, in mV/V."""
    values = [v for v in status.load_cell if v == v]
    return sum(values) / len(values) if values else math.nan


def felt(settings: dict, cell):
    """The torque at the output in N·m that makes the load cell show `cell` mV/V. settings: of a run in setup A or C."""
    return ((cell - settings["cell_zero_mV_per_V"]) * settings["newton_per_mV_per_V"] * settings["lever_m"]
            + settings["arm_weight_torque_Nm"])


BENCH = msg.PROFILES["bench"][0]
WATCHED = (msg.Input.STOP_REQUESTED, msg.Input.CONTACTOR_CLOSED, msg.Input.CONTACTOR_PERMITTED,
           msg.Input.LOADCELL_PRESENT)


PATIENCE = 60_000_000   # µs that a question may wait. From then on one row a second is enough
GATHER = 0.02           # s that the writing thread sleeps when it has caught up. Awake for each single row, it would
                        # take the computer away from the program 500 times a second


class Log:
    """Writes from a thread of its own, so that a slow disk never delays a command to a motor."""

    def __init__(self, folder: Path, about: dict) -> None:
        folder.mkdir(parents=True)
        self.folder, self.about = folder, about
        self.torque: Callable[[float], float] = lambda cell: math.nan   # N·m from mV/V, where an arm is on the cell
        self.asking: Callable[[], bool] = lambda: False     # does the program wait for somebody's answer?
        self.every = 1                          # statuses in one row. More than 1: numbers are their mean
        self.commands = 0                       # sequence of the last command
        self.slots: list[tuple[str, int, int]] = []
        self.problem = ""                       # why the disk takes nothing more
        self.ending = False                     # nobody may be interrupted any more, the motors come to rest
        self._told = False
        self._gathered: dict[int, list[list]] = {}
        self._inputs = 0
        self._asked = self._rare = -1           # µs, since when a question waits, and the last row of that time
        self._files = {name: (folder / f"{name}.csv").open("w", newline="", encoding="utf-8")
                       for name in ("samples", "events")}
        self._rows: queue.SimpleQueue = queue.SimpleQueue()
        self._writer = threading.Thread(target=self._write, daemon=True)
        self._writer.start()
        self._rows.put(("samples", SAMPLES))
        self._rows.put(("events", EVENTS))
        self.save()

    def save(self) -> None:
        text = yaml.safe_dump(self.about, sort_keys=False, allow_unicode=True, width=118)
        (self.folder / "run.yaml").write_text(text, encoding="utf-8")

    def _write(self) -> None:
        writers = {name: csv.writer(file, lineterminator="\n") for name, file in self._files.items()}
        try:
            while (item := self._rows.get()) is not None:
                writers[item[0]].writerow(item[1])
                if self._rows.empty():
                    for file in self._files.values():
                        file.flush()
                    time.sleep(GATHER)
        except OSError as problem:
            self.problem = str(problem)

    def _check(self) -> None:
        """No motor has to move if nobody records it."""
        if self.problem and not self._told:
            self._told = True
            raise Trouble(f"The recording cannot be written: {self.problem}")

    def status(self, s: msg.Status, time_us: int) -> None:
        if not self.ending:
            self._check()
        if s.inputs != self._inputs:
            for item in WATCHED:
                if (s.inputs ^ self._inputs) & item:
                    self.event(time_us, "board", "INPUT", msg.State(s.state).name,
                               f"{item.name} {'on' if s.inputs & item else 'off'}")
            self._inputs = s.inputs
        if self._asked < 0 or not self.asking():
            self._asked = self._rare = time_us
        elif time_us - self._asked > PATIENCE:      # Somebody went home. Until tomorrow that would fill the disk
            if time_us - self._rare < 1_000_000:
                return
            self._rare = time_us
        cell = cell_mean(s)
        for i, (name, node, bus) in enumerate(self.slots):
            slot = s.slots[i]
            if not slot.flags & msg.SlotFlag.ONLINE:
                continue
            impedance = slot.mode in (msg.Mode.IMPEDANCE, msg.Mode.POSITION)
            warm = s.case_temperature
            # On the rig: motor, its plate, room. On the leg: the plates of the three motors, room
            case, plate, room = warm[:3] if s.profile == BENCH else (math.nan, warm[i] if i < 3 else math.nan, warm[3])
            row = [time_us, s.command_sequence, bus, node, name, s.loop_count * 1_000_000 // msg.LOOP_HZ,
                   slot.sent_us, slot.received_us, "", slot.target_position if impedance else math.nan, slot.position,
                   slot.velocity, slot.current, self.torque(cell) if i == 0 else math.nan, s.bus_voltage,
                   s.bus_current, case, float(slot.temperature), msg.State(s.state).name, slot.missed,
                   slot.target_torque, slot.torque, cell, plate, room]
            gathered = self._gathered.setdefault(i, [])
            gathered.append(row)
            if len(gathered) < self.every:
                continue
            if len(gathered) > 1:
                for at, column in enumerate(SAMPLES):
                    if column in MEANS:
                        row[at] = math.fsum(r[at] for r in gathered) / len(gathered)
            gathered.clear()
            self._rows.put(("samples", [v if not isinstance(v, float) else form % v if v == v else ""
                                        for form, v in zip(FORMATS, row)]))     # nan: nobody measured it

    def event(self, time_us: int, source: str, event: str, state: str = "", details: str = "") -> None:
        self._rows.put(("events", [time_us, source, event, state, self.commands, details]))

    def notice(self, notice: msg.Notice, time_us: int) -> None:
        try:
            event = msg.Event(notice.event)
        except ValueError:                      # a newer board may know more
            return self.event(time_us, "board", str(notice.event), "", f"{notice.value:g}")
        value, state = f"{notice.value:g}", ""
        number = int(notice.value) if notice.value == notice.value else 0
        if event == msg.Event.STATE_CHANGED:
            state, value = msg.State(number).name, ""
        elif event in (msg.Event.FAULT_SET, msg.Event.FAULT_CLEARED):
            value = msg.Fault(1 << number).name
        elif event == msg.Event.WARNING_SET:
            value = msg.Warning(1 << number).name
        who = self.slots[notice.slot][0] if notice.slot < len(self.slots) else ""
        self.event(time_us, "board", event.name, state, f"{who} {value}".strip())

    def close(self) -> None:
        self._rows.put(None)
        self._writer.join(60.0)         # the motors are at rest, so there is time
        try:
            if self._writer.is_alive():
                raise OSError("the disk is too slow")
            for file in self._files.values():
                file.close()
            self.save()
        except OSError as problem:
            self.problem = self.problem or str(problem)
        self._check()


@dataclass
class Run:
    """A run read back from its folder."""

    folder: Path
    about: dict
    samples: dict[str, np.ndarray]
    events: list[dict]
    result: dict = field(default_factory=dict)

    def __getitem__(self, column: str) -> np.ndarray:
        return self.samples[column]

    @property
    def seconds(self) -> np.ndarray:
        t = self.samples["t_us"]
        return (t - t[0]) * 1e-6 if len(t) else t

    def of(self, joint: str) -> Run:
        """Only the rows of this drive."""
        mine = self.samples["joint"] == joint
        return Run(self.folder, self.about, {k: v[mine] for k, v in self.samples.items()}, self.events, self.result)

    def marks(self, name: str) -> list[tuple[int, str]]:
        """Times and details of the events that the program itself wrote down under this name."""
        return [(int(e["t_us"]), e["details"]) for e in self.events if e["event"] == name]


def table(path: Path) -> list[dict]:
    """A CSV file, packed with gzip or not."""
    packed = path.with_name(path.name + ".gz")
    with (gzip.open(packed, "rt", newline="", encoding="utf-8") if packed.exists() and not path.exists()
          else path.open(newline="", encoding="utf-8")) as file:
        return list(csv.DictReader(file))


def summary(folder: Path) -> Run:
    """Only what a run was and what came out. A long recording takes seconds to read, and a program that is busy with
    it gives the board no sign of life. A run without a result never came to its end, and that is no good one."""
    about, result = load(folder / "run.yaml"), folder / "result.yaml"
    ended = about.get("ended", "the computer or the program crashed")
    return Run(folder, about, {}, [], load(result) if result.exists() else
               {"good": False, "why": [f"the test was not finished: {ended}"]})


def older(folder: Path, command: str, made_on: Iterable[str], serial: str = "") -> list[Run]:
    """The runs of this command, the oldest first, whatever came out. Only those that were made on these computers:
    somebody else's numbers say nothing about this rig. serial: only with this motor."""
    found = []
    for place in sorted(folder.glob(f"*_{command}*")):
        if (place / "run.yaml").exists():
            run = summary(place)
            if (run.about.get("command") == command and run.about.get("made_on") in made_on
                    and (not serial or (run.about.get("drive") or {}).get("serial") == serial)):
                found.append(run)
    return found


def read(folder: Path) -> Run:
    rows = table(folder / "samples.csv")
    columns = {c: np.array([r[c] for r in rows]) if c in WORDS
               else np.array([float(r[c]) if r[c] else math.nan for r in rows]) for c in SAMPLES}
    result = folder / "result.yaml"
    return Run(folder, load(folder / "run.yaml"), columns, table(folder / "events.csv"),
               load(result) if result.exists() else {})
