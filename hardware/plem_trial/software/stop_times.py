#!/usr/bin/env python3
"""What does a drive receive when something stops it, and how soon? Tries each kind of stop on the simulated line.

    python3 stop_times.py ../drives/rmd_x4.yaml csv                     every kind, some minutes
    python3 stop_times.py ../drives/rmd_x4.yaml cst --only "the program" -n 5

PLEM is started and ended for each try. The times are PLEM's: from the event to the frame with each controlword.
"torque off" is the simulated drive's, which lets go at once. What a real drive does, only a test can show.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import yaml
from plem.drive import Bus, DriveError
from std_msgs.msg import Float64MultiArray

from plem_node import PlemNode, control_node

HERE = Path(__file__).resolve().parent
COMMAND = {"csv": 0.5, "cst": 1.0}      # rad/s, N·m
ON_FREE_OUTPUT = {"x4": 1.0, "x6": 3.0}     # N·m, more than the motor's friction
WATCHED = 2.5                           # s after the event. Then the try ends, with a stop of its own
# By angle, another program asks for the move, so that it can be killed. 0.05 is 0.1 rad/s.
MOVE = """import json, sys; from plem.drive import Bus
Bus(sys.argv[1], timeout=30).move_to(json.loads(sys.argv[2]), velocity_scale=0.05)"""


class Run:
    """PLEM on the simulated line. begin() makes the motor move or push, end() returns what the drives received."""

    def __init__(self, file: Path, mode: str, locked: bool) -> None:
        self.folder, self.mode, self.running, self.streaming = Path(tempfile.mkdtemp(prefix="stop.")), mode, True, True
        self.output = (self.folder / "plem.txt").open("w")
        # SIM_MISSED: this must show PLEM's reaction, not that of a drive that gives up after 4 missed cycles.
        self.process = subprocess.Popen([HERE / "run_simulated.sh", file, mode], stdout=self.output, stderr=self.output,
                                        env={"SIM_MISSED": "200", **os.environ, "SIM_DIR": str(self.folder),
                                             "SIM_LOCKED": str(int(locked))}, start_new_session=True)
        self.name = "sim_" + yaml.safe_load(file.read_text(encoding="utf-8"))["bus"]["name"]    # see run_simulated.sh
        try:
            self.bus = Bus(self.name, timeout=30)
        except DriveError as error:
            self._stop_plem()
            raise SystemExit(f"{error}\nPLEM said:\n{(self.folder / 'plem.txt').read_text()[-2000:]}") from None
        self.command = dict.fromkeys(self.bus.axes, 0.0)
        self.goals: dict[str, float] = {}       # rad, in csp only
        self.mover: subprocess.Popen | None = None
        self.plem = PlemNode(self.bus)
        # Around plem.drive.Bus, which refuses a command over the limit.
        self.publisher = self.plem.node.create_publisher(Float64MultiArray, "stream_controller/commands", 1)

    def begin(self, value: float) -> bool:
        """False if PLEM stopped the motor before the test began. That happens on a computer with long pauses."""
        try:
            if self.mode == "csp":
                self.bus.release()
                self.goals = {name: angle + 0.4 for name, angle in self.bus.positions.items()}
                self.mover = subprocess.Popen([sys.executable, "-c", MOVE, self.name, json.dumps(self.goals)],
                                              stderr=subprocess.DEVNULL)
                until = time.monotonic() + 20
                while max(self.bus.velocities.values()) < 0.05 and time.monotonic() < until:
                    time.sleep(0.01)
            else:
                self.plem.wait_for_stream()
                threading.Thread(target=self._stream, daemon=True).start()
                time.sleep(0.2)
                self.bus.reset()
                self.bus.release()
                self.command.update(dict.fromkeys(self.bus.axes, value))
        except DriveError:
            return False
        time.sleep(1.0)
        return self.bus.status.operation_enabled

    def _stream(self) -> None:
        while self.running:
            if self.streaming:
                self.bus.stream(self.command)
            time.sleep(0.005)

    def _stop_plem(self) -> None:
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)

    def end(self) -> list[dict[str, str]]:
        self.running = False
        self._stop_plem()
        if self.mover:
            self.mover.kill()
            self.mover.wait()
        self.plem.close()
        self.bus.close()
        self.output.close()
        with (self.folder / "bus.csv").open(newline="") as file:
            return list(csv.DictReader(file))


def in_background(action) -> None:
    def quietly() -> None:
        try:
            action()
        except DriveError:      # a move or a stop that PLEM ends in another way is what this program is about
            pass
    threading.Thread(target=quietly, daemon=True).start()


def pause(run: Run) -> None:
    run.streaming = False
    time.sleep(0.06)
    run.streaming = True


def over_the_limit(run: Run) -> None:
    run.streaming = False
    for _ in range(100):
        run.publisher.publish(Float64MultiArray(data=[3.0] * len(run.bus.axes)))
        time.sleep(0.002)


def cut(run: Run, name: str, seconds: float | None = None) -> None:
    (run.folder / name).touch()
    if seconds:
        time.sleep(seconds)
        (run.folder / name).unlink()


def freeze(run: Run) -> None:
    node = control_node(run.name)
    os.kill(node, signal.SIGSTOP)
    time.sleep(0.3)
    os.kill(node, signal.SIGCONT)


# what happens, how it is done, and in which modes
KINDS = (
    ("the program asks for a stop", lambda run: in_background(run.bus.stop), "csv csp cst"),
    ("Ctrl-C in PLEM's terminal", lambda run: run.process.send_signal(signal.SIGINT), "csv csp cst"),
    ("commands stay away", lambda run: setattr(run, "streaming", False), "csv cst"),
    ("no commands for 60 ms", pause, "csv cst"),
    ("our program is killed in a move", lambda run: run.mover.kill(), "csp"),
    ("a command over the limit", over_the_limit, "csv"),
    ("a torque on a free output", lambda run: run.command.update({n: ON_FREE_OUTPUT[n] for n in run.command}), "cst"),
    ("no frames for 20 ms", lambda run: cut(run, "cut_0", 0.02), "csv csp cst"),
    ("the cable to drive 1 is cut", lambda run: cut(run, "cut_1"), "csv csp cst"),
    ("drive 0 reports a fault", lambda run: cut(run, "fault_0"), "csv csp cst"),
    ("PLEM is killed", lambda run: os.kill(control_node(run.name), signal.SIGKILL), "csv csp cst"),
    ("the computer stands still for 0.3 s", freeze, "csv csp cst"),
)


def times(rows: list[dict[str, str]], event_ns: int, drive: str) -> dict[str, float]:
    """ms from the event until each thing is first seen, for one drive. What is not seen is left out."""
    after = [r for r in rows if r["drive"] == drive and 0 < int(r["pulse_ns"]) - event_ns < WATCHED * 1e9]
    seen = {}
    for name, column, test in (
        ("0x0007", "frame_ns", lambda r: r["controlword"] == "0x0007"),
        ("0x0006", "frame_ns", lambda r: r["controlword"] == "0x0006"),
        ("torque off", "pulse_ns", lambda r: r["statusword"] != "0x0237"),
        ("the drive stopped by itself", "pulse_ns", lambda r: "by itself" in r["event"]),
    ):
        first = next((int(r[column]) for r in after if test(r)), None)
        if first is not None:
            seen[name] = (first - event_ns) / 1e6
    return seen


def in_words(values: dict[str, list[float]], tries: int) -> str:
    parts = [f"{what} {statistics.median(v):.1f} ({min(v):.1f} to {max(v):.1f})"
             + (f" in {len(v)} of them" if len(v) < tries else "") for what, v in values.items()]
    return ", ".join(parts) or "no other word"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("file", type=Path)
    parser.add_argument("mode", choices=("csv", "csp", "cst"))
    parser.add_argument("--only", default="", help="only the kinds that begin so")
    parser.add_argument("-n", type=int, default=3, help="how often each kind is tried (3)")
    args = parser.parse_args()
    drives = [slave["axes"][0]["name"] for slave in yaml.safe_load(args.file.read_text(encoding="utf-8"))["slaves"]]
    tempfile.tempdir = tempfile.mkdtemp(prefix="stop_times.")       # one folder with a folder for each try
    print(f"{args.file.name} in {args.mode}. ms after the event: middle (shortest to longest) of {args.n} tries\n"
          f"What the drives received in each try is kept in {tempfile.tempdir}")
    for kind, happen, modes in KINDS:
        if not kind.startswith(args.only) or args.mode not in modes or "drive 1" in kind and len(drives) < 2:
            continue
        free = "free output" in kind
        found: list[dict[str, list[float]]] = [{} for _ in drives]
        reasons: dict[str, None] = {}
        tries = early = 0
        still_on = True
        while tries < args.n and early < 10:
            run = Run(args.file, args.mode, locked=args.mode == "cst" and not free)
            rows, event = [], 0
            try:
                ready = run.begin(0.0 if free else COMMAND.get(args.mode, 0.0))
                if ready:
                    event = time.monotonic_ns()
                    happen(run)
                    time.sleep(WATCHED)
                    reasons.update(dict.fromkeys(run.plem.reasons(event)))
                    still_on = still_on and run.process.poll() is None and run.bus.status.operation_enabled
            finally:
                rows = run.end()
            tries, early = tries + ready, early + (not ready)
            for number, values in enumerate(found if ready else []):
                for name, value in times(rows, event, str(number)).items():
                    values.setdefault(name, []).append(value)
        print(f"  {kind}" + (f" ({early} more tries ended before the event)" if early else ""))
        for name, values in zip(drives, found):
            print(f"    {name}: {in_words(values, tries)}" + (", still on" if still_on else ""))
        print(f"    PLEM reports: {', '.join(reasons) or 'nothing'}", flush=True)


if __name__ == "__main__":
    main()
