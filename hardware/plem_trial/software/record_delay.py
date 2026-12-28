#!/usr/bin/env python3
"""Records torque steps while PLEM drives the motor, and works out how long the torque takes.

    python3 record_delay.py rig_x4 x4 -o recording/

LOCK THE OUTPUT ON THE LEVER ARM FIRST, and take the two CAN wires of the motor lead off. The rig's Teensy is plugged
into this computer with its USB cable. The program leads through the rest: START, OUTPUT, then PLEM in a second terminal
with a drive file in cst mode. The motor pushes against the load cell with --low and --high N·m in turn, always the same
way round, so that play in the joints does not count. measure-delay.md explains the result.
"""

from __future__ import annotations

import argparse
import random
import signal
import sys
import threading
import time
from pathlib import Path

from plem.drive import Bus, DriveError
from plem_msgs.msg import RtRawBatch
from rclpy.qos import QoSProfile, ReliabilityPolicy

import delay
from plem_node import PlemNode, connect, wait_for_enter
from rig_board import RigBoard, Wrong, watch

PERIOD = 0.002      # s between two commands. PLEM stops the motor about 100 ms after the last one


def prepare(bus: str, teensy: str | None) -> tuple[RigBoard, Bus]:
    """Leads to 48 V on the motor and a running PLEM. After that, board.power_off() has to come, whatever happens."""
    port = teensy or watch.find_port()
    if not port:
        raise Wrong("There is no Teensy. Is its USB cable plugged into this computer?")
    board = RigBoard(port)
    wait_for_enter("Is the output locked on the lever arm, and is nobody near it? Enter goes on, Ctrl-C ends. ")
    try:
        board.power_on()
        print("Now start PLEM in a second terminal, with a drive file in cst mode. Keep a hand at the red button: the "
              "motor begins to push as soon as PLEM runs.")
        return board, connect(bus, 180)
    except BaseException:
        board.power_off()
        raise


def end_like_ctrl_c() -> None:
    """A closed terminal must not leave the permit behind."""
    for name in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(name, lambda *_: sys.exit(1))


class Frames(PlemNode):
    """Reads what PLEM sent and what the drive reported, for every cycle of the bus."""

    def __init__(self, bus: Bus) -> None:
        super().__init__(bus)
        self.rows: list[tuple[int, float, float]] = []
        self.missing, self.late, self.column, self._last = 0, 0, 0, None
        self.arrived_ns, self.lost = 0, 0       # when the last frame left that came back, and how many since did not
        self.node.create_subscription(RtRawBatch, "rt_raw", self._take,
                                      QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _take(self, batch: RtRawBatch) -> None:
        for i, sequence in enumerate(batch.sequence):
            at = i * batch.axis_count + self.column
            self.rows.append((batch.monotonic_ns[i], batch.applied_command[at], batch.actual_torque[at]))
            if batch.wkc_mismatch[i]:
                self.lost += 1
            elif len(self.rows) > 1:            # what a cycle reads is the frame of the one before
                self.arrived_ns, self.lost = self.rows[-2][0], 0
            self.missing += sequence - self._last - 1 if self._last is not None else 0
            self.late += batch.loop_jitter_us[i] > 500
            self._last = sequence


class Commands(threading.Thread):
    """Sends the torque again and again, and a new one at each step."""

    def __init__(self, bus: Bus, axis: str, low: float, high: float, hold: float) -> None:
        super().__init__(daemon=True)
        self._bus, self.axis, self._levels, self._hold = bus, axis, (low, high), hold
        self.steps: list[tuple[int, float, float]] = []
        self.stepping, self.running, self.problem = False, True, ""

    def run(self) -> None:
        value, next_step = 0.0, None
        try:
            while self.running:
                now = time.monotonic()
                if self.stepping and (next_step is None or now >= next_step):
                    before, value = value, self._levels[1] if value == self._levels[0] else self._levels[0]
                    self.steps.append((time.monotonic_ns(), before, value))
                    next_step = now + self._hold * random.uniform(1.0, 1.1)
                self._bus.stream({name: value if name == self.axis else 0.0 for name in self._bus.axes})
                time.sleep(PERIOD)
        except Exception as error:      # the main thread stops the motor
            self.problem = str(error)


def begin(bus: Bus, frames: Frames, board: RigBoard, commands: Commands) -> None:
    """Switches the motor on, with 0 N·m. The recordings begin here."""
    if commands.axis not in bus.axes:
        raise Wrong(f"This bus has no drive {commands.axis}. It has {', '.join(bus.axes)}.")
    if frames.senders() > 1:
        raise Wrong("Another program can command this motor. End it first.")
    frames.column = bus.axes.index(commands.axis)
    frames.wait_for_stream()
    commands.start()
    time.sleep(0.3)                 # PLEM lets a torque drive go only while commands arrive
    bus.reset()
    bus.release()
    board.forget()
    frames.rows.clear()


def check(bus: Bus, frames: Frames, board: RigBoard, commands: Commands, begun: int) -> None:
    """Complains if the motor does not push any more."""
    problem = commands.problem or board.problem
    if not problem and not bus.status.operation_enabled:
        time.sleep(0.2)
        problem = f"PLEM did it, because of {', '.join(frames.reasons(begun))}"
    if problem:
        raise Wrong(f"The motor was stopped: {problem}.")


def record(bus: Bus, frames: Frames, board: RigBoard, args: argparse.Namespace) -> delay.Recording:
    commands = Commands(bus, args.axis, args.low, args.high, args.hold)
    begun = time.monotonic_ns()
    try:
        begin(bus, frames, board, commands)
        commands.stepping = True
        while len(commands.steps) < args.steps + 2:     # the first begins at 0 N·m, the last only marks the end
            time.sleep(0.02)
            check(bus, frames, board, commands, begun)
    finally:
        bus.stop()
        commands.running = False
        time.sleep(0.2)
    print(f"{len(frames.rows)} bus cycles. {frames.missing} were not recorded, {frames.late} were over 0.5 ms late.")
    return delay.Recording(commands.steps[1:], frames.rows, board.cell, board.clock)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bus", help="bus.name in the drive file, for example rig_x4")
    parser.add_argument("axis", help="name of the drive in that file, for example x4")
    parser.add_argument("--teensy", metavar="PORT", help="its port, if there is more than one")
    parser.add_argument("--low", type=float, default=0.4, help="N·m at the output (0.4)")
    parser.add_argument("--high", type=float, default=1.4, help="N·m at the output (1.4)")
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--hold", type=float, default=0.15, help="s from one step to the next (0.15)")
    parser.add_argument("-o", "--output", type=Path, required=True, help="a folder for the recording")
    args = parser.parse_args()
    if args.hold < 2 * delay.SETTLED or args.steps < 10:
        parser.error(f"--hold has to be {2 * delay.SETTLED} s or more, and --steps 10 or more")
    end_like_ctrl_c()
    try:
        board, bus = prepare(args.bus, args.teensy)
        try:
            with bus, Frames(bus) as frames:        # leaving this stops the motor, however it ends
                recording = record(bus, frames, board, args)
        finally:
            board.power_off()
    except (Wrong, DriveError, OSError) as error:   # TimeoutError is an OSError
        print(error)
        return 1
    except KeyboardInterrupt:
        return 1
    recording.write(args.output)
    try:
        print(delay.summary(*delay.delays(recording)))
    except ValueError as error:                     # the clocks could not be compared
        print(error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
