#!/usr/bin/env python3
"""How long does the motor go on pushing when PLEM can no longer stop it? The load cell of the rig tells.

    python3 record_stop.py rig_x4 x4 kill -o recording/       PLEM's process ends without a word
    python3 record_stop.py rig_x4 x4 freeze -o recording/     PLEM stands still for a second, as if the computer hung
    python3 record_stop.py rig_x4 x4 cable -o recording/      you pull the network cable at the motor

KEEP A HAND AT THE RED BUTTON. Everything is set up as for record_delay.py, and PLEM runs on this computer. The motor
pushes with 1 N·m against the load cell, and then it happens. If the force is still there one second later, the program
takes the permit back and the contactor opens. If not, it watches for some seconds: the force must not come back.
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from pathlib import Path

from plem.drive import Bus, DriveError

from delay import Recording
from last_push import PATIENCE, last_push
from plem_node import control_node
from record_delay import Commands, Frames, begin, check, end_like_ctrl_c, prepare
from rig_board import RigBoard, Wrong

WATCH = {"kill": 1.0, "freeze": 3.0, "cable": 10.0}     # s. With the cable the drive needs time to come back


def happen(how: str, bus: str, frames: Frames) -> int:
    """Makes it happen and lets a second pass. Returns the time in ns after which the drive got no new order."""
    if how == "cable":
        print("PULL THE NETWORK CABLE AT THE MOTOR NOW.", flush=True)
        until = time.monotonic() + 60
        while frames.lost < 5:
            if time.monotonic() > until:
                raise Wrong("No frame was lost for a minute.")
            time.sleep(0.005)
        event = frames.arrived_ns
        time.sleep(PATIENCE / 1000)
        return event
    node, event = control_node(bus), time.monotonic_ns()
    os.kill(node, signal.SIGKILL if how == "kill" else signal.SIGSTOP)
    try:
        time.sleep(PATIENCE / 1000)
    finally:
        if how == "freeze":
            os.kill(node, signal.SIGCONT)
    return event


def record(bus: Bus, frames: Frames, board: RigBoard, args: argparse.Namespace) -> Recording:
    commands = Commands(bus, args.axis, args.torque, args.torque, hold=3600)
    begun = time.monotonic_ns()
    begin(bus, frames, board, commands)
    time.sleep(0.1)
    zero = time.monotonic_ns()
    time.sleep(1.0)
    commands.stepping = True
    time.sleep(1.0)
    check(bus, frames, board, commands, begun)
    event = happen(args.how, args.bus, frames)

    recording = Recording([(zero, 0.0, 0.0), commands.steps[0], (event, args.torque, 0.0)], frames.rows, board.cell,
                          board.clock)
    try:
        gone = last_push(recording).gone is not None
    except ValueError:              # main() says it again when the power is off
        gone = False
    if gone:
        if args.how == "cable":
            print("Plug the cable in again.", flush=True)
        time.sleep(WATCH[args.how])
    return recording


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bus", help="bus.name in the drive file, for example rig_x4")
    parser.add_argument("axis", help="name of the drive in that file, for example x4")
    parser.add_argument("how", choices=WATCH)
    parser.add_argument("--teensy", metavar="PORT", help="its port, if there is more than one")
    parser.add_argument("--torque", type=float, default=1.0, help="N·m at the output (1.0)")
    parser.add_argument("-o", "--output", type=Path, required=True, help="a folder for the recording")
    args = parser.parse_args()
    end_like_ctrl_c()
    try:
        board, bus = prepare(args.bus, args.teensy)
        frames = Frames(bus)
        try:
            recording = record(bus, frames, board, args)
        finally:
            board.power_off()
            frames.close()
            bus.close()             # not bus.stop(): that would wait for a PLEM that may be dead
        recording.write(args.output)
        result = last_push(recording)
    except (Wrong, DriveError, OSError, ValueError) as error:
        print(error)
        return 1
    except KeyboardInterrupt:
        return 1
    print(result.in_words())
    print("This is within our limit." if result.good() else
          "STOP THE TRIAL HERE and read stops.md: this must not happen.")
    return not result.good()


if __name__ == "__main__":
    sys.exit(main())
