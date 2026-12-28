#!/usr/bin/env python3
"""Turns the motors that a running PLEM holds, until Ctrl-C.

    python3 turn.py rig_x4 x4=0.02                       slowly, for the very first turn. rad/s at the output
    python3 turn.py rig_x4 x4=0.5 --seconds 600          5 turns a minute, for ten minutes
    python3 turn.py rig_x4_x6 x4=0.5 x6=-0.5             two motors, against each other
    python3 turn.py rig_x4 x4=1                          1 N·m, if PLEM runs in cst mode

KEEP A HAND AT THE RED BUTTON. By torque the output has to be locked on the lever arm: a free one runs away until PLEM
stops it. The program asks before it switches the motors on, but only in a terminal. Then it prints once a second what
PLEM reads. Drives that are not named get 0.

When PLEM stops a motor, the program says why, goes on sending and never switches the motor on again. So a motor that
starts by itself shows itself. When the program hangs or dies, PLEM stops the motors after about 0.1 s.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from concurrent.futures import ThreadPoolExecutor

from plem.drive import Bus, DriveError

from plem_node import PlemNode, connect, wait_for_enter

PERIOD = 0.005      # s between two commands. PLEM stops the motors about 100 ms after the last one
RAMP = 0.5          # s from 0 to the wanted value
GONE = 5.0          # s without a word from PLEM until this program gives up. A frozen PLEM may come back before
SAY = {
    "off": "PLEM HAS SWITCHED OFF: {why}. Nothing may turn now. Ctrl-C ends this program.",
    "no answer": "NO ANSWER FROM {drives}: {why}. The numbers below are old. Look at the motor, not at the screen.",
    "on": "{drives} SWITCHED ON AGAIN, AND NOBODY ASKED FOR IT. Press the red button. The trial ends.",
}


def target(word: str) -> tuple[str, float]:
    name, _, value = word.partition("=")
    if not name or not math.isfinite(float(value)):         # argparse turns a ValueError into its own message
        raise ValueError
    return name, float(value)


def wait_until_ready(bus: Bus, plem: PlemNode, seconds: float) -> None:
    """Two programs that command one motor would pull it to and fro. And a fault needs a reset, which restarts the motor
    and so deletes the torque limit that a person has set in it."""
    until = time.monotonic() + seconds
    while others := plem.senders() - 1:
        if time.monotonic() >= until:
            raise DriveError(f"{others} other program(s) can command these motors. End them first.")
        time.sleep(0.2)
    if bus.status.operation_enabled:
        raise DriveError("Another program has switched the motors on. End it first.")
    if fault := plem.fault():
        raise DriveError(f'{fault}. Switch OUTPUT off, end PLEM and begin again with "Each start" in the plan.')


def announce(plem: PlemNode, wanted: dict[str, float]) -> None:
    for name, value in wanted.items():
        by_torque = plem.unit(name) == "N·m"
        print(f"{name}: {value:g} {plem.unit(name)}" + (". ITS OUTPUT HAS TO BE LOCKED" if by_torque else ""))
    if "WKC_MISMATCH" in plem.reasons():
        print("A motor has been silent since PLEM started. If its power was off, its torque limit is gone. Read 0x6072 "
              "before you go on.")


def switch_on(bus: Bus) -> None:
    zero = dict.fromkeys(bus.axes, 0.0)

    def requests() -> None:
        time.sleep(0.3)                 # by torque, PLEM switches on only while commands arrive
        bus.reset()
        bus.release()

    with ThreadPoolExecutor(1) as other_thread:
        done = other_thread.submit(requests)
        while not done.done():
            bus.stream(zero)
            time.sleep(PERIOD)
    done.result()                       # raises what went wrong


def turn(bus: Bus, plem: PlemNode, wanted: dict[str, float], seconds: float) -> None:
    """Commands and messages come from one loop: if a message hangs, the commands stop too, and so does the motor."""
    begun_ns, begun, at_first = time.monotonic_ns(), time.monotonic(), bus.positions
    state, last_on, next_line = "on", 0.0, 0.0
    while (now := time.monotonic() - begun) < seconds:
        bus.stream({name: wanted.get(name, 0.0) * min(1.0, now / RAMP) for name in bus.axes})
        silent, status = plem.silent_for(), bus.status
        if silent > GONE:
            raise DriveError(f"PLEM has been silent for {GONE:.0f} s. The motors get no orders any more.")
        drives = ", ".join(plem.still_on())
        new = "on" if status.operation_enabled and not status.protective_stop else "no answer" if drives else "off"
        if new == "on":
            last_on = now
        # PLEM may brake for a moment before it switches off. A motor that is on after that has not heard of it.
        if silent < 0.5 and new != state and (new != "no answer" or now - last_on > 0.5):
            time.sleep(0.02)            # the reason arrives on another way
            why = ", ".join(plem.reasons(begun_ns)) or "it gives no reason"
            print(SAY["on" if state == "off" else new].format(drives=drives, why=why), flush=True)
            state = new
        if now >= next_line:
            next_line += 1.0
            if plem.senders() > 1:
                raise DriveError("Another program has begun to send commands. Only one may.")
            # PLEM takes no angle from a frame that one motor has not answered (servo/device.cpp:247-252)
            old = f"   {drives}: old" + (", and every angle" if len(bus.axes) > 1 else "")
            doubt = "   PLEM is silent" if silent > 0.5 else old if state == "no answer" else ""
            print(f"{now:5.0f} s  " + "".join(
                f"  {name}: {(bus.positions[name] - at_first[name]) / math.tau:7.3f} turns"
                f"  {bus.velocities[name]:6.3f} rad/s  {plem.torques().get(name, math.nan):6.2f} N·m"
                for name in bus.axes) + doubt, flush=True)
        time.sleep(PERIOD)


def switch_off(bus: Bus, plem: PlemNode) -> None:
    if plem.silent_for() < 1 and not bus.status.protective_stop:        # after a stop of its own PLEM answers no other
        try:
            bus.stop()                  # by speed PLEM slows the motors down first, by torque it lets go at once
            print("PLEM has switched the motors off.")
        except DriveError as error:
            print(error)
    if drives := plem.still_on():
        print(f"PRESS THE RED BUTTON. Nobody knows whether {', '.join(drives)} is off.")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bus", help="bus.name in the drive file, for example rig_x4")
    parser.add_argument("targets", nargs="+", type=target, metavar="DRIVE=VALUE",
                        help="rad/s in csv mode, N·m in cst mode, for example x4=0.5")
    parser.add_argument("--seconds", type=float, default=math.inf, help="stop after this time")
    args = parser.parse_args()
    wanted = dict(args.targets)
    try:
        bus = connect(args.bus, 30)
    except DriveError as error:
        print(error)
        return 1
    plem = PlemNode(bus)
    try:
        if unknown := wanted.keys() - set(bus.axes):
            raise DriveError(f"This bus has no drive {', '.join(sorted(unknown))}. It has {', '.join(bus.axes)}.")
        plem.wait_for_stream()
        wait_until_ready(bus, plem, 30)         # a program that was killed counts for up to 20 s more
        # Nothing moves yet: PLEM applies commands only after a release. But it refuses values over the file's limits.
        bus.stream({**dict.fromkeys(bus.axes, 0.0), **wanted})
        announce(plem, wanted)
        wait_for_enter("Is a hand at the red button? Enter switches the motors on, Ctrl-C ends. ")
        wait_until_ready(bus, plem, 0)
        try:
            switch_on(bus)
            turn(bus, plem, wanted, args.seconds)
        finally:
            switch_off(bus, plem)
    except (DriveError, TimeoutError, ValueError) as error:
        print(error)
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        plem.close()
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
