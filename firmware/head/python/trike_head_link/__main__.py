# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Looks at a head and sets it up. Run it in firmware/head/python:

    python3 -m trike_head_link                       what the head does at this moment, joint by joint
    python3 -m trike_head_link watch                 what happens, line by line, until Ctrl+C
    python3 -m trike_head_link mood curious          calm, curious, worried, grumpy, surprised, happy, sleepy or asleep
    python3 -m trike_head_link live                  or rest, limp (servos off at once), clear (forget a fault)
    python3 -m trike_head_link find jaw              feel for a hard stop again, or for all. Hands off: the head moves
    python3 -m trike_head_link number jaw            give new servos their numbers, beginning with this joint
    python3 -m trike_head_link swap left_lid right_lid    two servos were mixed up: they get each other's number
    python3 -m trike_head_link set light=0.3 ear=0   change settings and keep them. Without words: show them
    python3 -m trike_head_link loader                become a USB drive that takes a new firmware file

    --port COM5       which head, if there are several. tcp://localhost:7060 is the simulated one

The first line always says with which head it talks. Asking changes nothing: a fault stays until somebody clears it.
On the stand no program brings the servos back after a fault or after limp: somebody has to press STOP and START.
"""

from __future__ import annotations

import argparse
import sys
import time

from . import messages as msg
from .link import Head, HeadError

HOLD = 15.0  # seconds that a mood stays


def names(value: int, kind: type) -> str:
    return ", ".join(flag.name for flag in kind if value & flag) or "none"


def joint(name: str) -> int:
    if name not in msg.JOINT_INDEX:
        raise HeadError(f"There is no joint {name}. There are {', '.join(msg.JOINT_INDEX)}")
    return msg.JOINT_INDEX[name]


def picture(head: Head) -> str:
    """The whole state as a table."""
    s, me = head.status, head.identity
    out = [f"{msg.State(s.state).name} on the {msg.Place(s.place).name}, mood {msg.Mood(s.mood).name}",
           f"faults: {head.faults()}",
           f"warnings: {names(s.warnings, msg.Warning)}",
           *(["The head's program hung and started anew. That must not happen: please tell the project"]
             if me.reset_cause == msg.ResetCause.WATCHDOG else []),
           f"behind STOP {s.servo_12v:.1f} V, small servos {s.servo_5v:.1f} V", "",
           f"{'joint':<12}{'angle':>8}{'goal':>8}{'force':>8}{'volts':>8}{'heat':>7}  servo"]
    for i, part in enumerate(msg.JOINTS):
        servo = head.servos.get(i)
        known = s.joint[i] & msg.JointFlag.STOP_KNOWN
        out.append(f"{part.name:<12}" + (f"{s.position[i]:7.1f}°{s.target[i]:7.1f}°" if known else f"{'?':>8}{'?':>8}")
                   + f"{100 * s.load[i]:7.0f}%{servo.volts if servo else 0:7.1f}V{s.temperature[i]:5d}°C  "
                   + (f"{servo.id}" if servo and servo.model else "no answer yet"))
    pads = "  ".join(f"{pad} {value:.2f}" for pad, value in zip(msg.PADS, s.touch))
    return "\n".join([*out, "", f"touch: {pads}", f"noise: {s.noise:.0f} dB above the usual level of the room",
                      f"eyes: {s.pictures:.0f} new pictures a second. Control loop: {s.loop_us / 1000:.1f} of 10 ms",
                      f"fingerprint of head and program: {me.config:08X}"])


def event(note: msg.EventNote) -> str:
    kind = msg.Event(note.event)
    value = {msg.Event.STATE_CHANGED: msg.State, msg.Event.BOOT: msg.ResetCause}.get(kind)
    if kind in (msg.Event.FAULT_SET, msg.Event.WARNING_SET):
        text = (msg.Fault if kind == msg.Event.FAULT_SET else msg.Warning)(1 << note.value).name
    elif kind in (msg.Event.TOUCHED, msg.Event.RELEASED):
        text = msg.PADS[note.value]
    else:
        text = value(note.value).name if value else str(note.value)
    where = f" {msg.JOINTS[note.joint].name}" if note.joint < len(msg.JOINTS) else ""
    return f"{kind.name}{where} {text}"


def earlier(head: Head) -> None:
    """The head keeps its last events until somebody listens. Whoever comes first gets to see them all."""
    for _ in range(8):
        head.poll(0.02)
    while head.events:
        print(f"  earlier  {event(head.events.popleft())}")


def listen(head: Head, seconds: float, until=lambda heard: False) -> None:
    """Prints every event for so long, or until something was heard. The times are those of the head's own clock."""
    began, silent, heard = head.time, time.monotonic(), []
    while head.time - began < seconds and not until(heard):
        if head.poll(0.05):
            silent = time.monotonic()
        elif time.monotonic() - silent > 2.0:
            raise HeadError("The head has fallen silent")
        while head.events:
            heard.append(head.events.popleft())
            print(f"{head.time - began:7.1f} s  {event(heard[-1])}", flush=True)


def settings(head: Head, words: list[str]) -> None:
    head.request(msg.Action.GET_SETTINGS)
    chosen = {name: getattr(head.settings, name) for name, *_ in msg.Settings._fields_ if "padding" not in name}
    for word in words:
        name, _, value = word.partition("=")
        try:
            if name in ("left_eye", "right_eye"):
                chosen["eye_turn"][name == "right_eye"] = ("0", "1", "2", "3").index(value)
            else:
                chosen[name] = type(chosen[name])(value)
        except (KeyError, TypeError, ValueError) as error:
            raise HeadError(f"{word}: write one of {', '.join(k for k in chosen if k != 'eye_turn')} = a number, or "
                            "left_eye, right_eye = 0, 1, 2 or 3 quarter turns") from error
    if words:
        head.send(msg.Settings(**chosen))
        head.request(msg.Action.GET_SETTINGS)
        for name, value in chosen.items():
            now = getattr(head.settings, name)
            if name != "eye_turn" and not abs(now - value) <= 1e-3:  # also if it is not a number at all
                raise HeadError(f"{name} = {value:g} is out of range. It stays {now:g}")
        try:
            head.request(msg.Action.SAVE)
        except HeadError:
            print("In use. The head keeps them when its servos are switched off, by STOP or by the word limp")
    for name in chosen:
        if name != "eye_turn":
            print(f"{name} = {getattr(head.settings, name):g}")
    print(f"left_eye = {head.settings.eye_turn[0]}\nright_eye = {head.settings.eye_turn[1]}")


def run(command: str, words: list[str], head: Head) -> None:
    action = {"live": msg.Action.LIVE, "rest": msg.Action.REST, "limp": msg.Action.LIMP, "clear": msg.Action.CLEAR,
              "loader": msg.Action.LOADER}
    if command in ("live", "find", "mood"):
        print("Keep your hands out of neck, mouth and eyes: the head moves", flush=True)
    if command == "state":
        listen(head, 3.0, lambda _: head.status and len(head.servos) == len(msg.JOINTS))
        print(picture(head))
    elif command == "watch":
        listen(head, float("inf"))
    elif command == "mood":
        mood = {m.name.lower(): m for m in msg.Mood}.get(words[0] if words else "")
        if mood is None:
            raise HeadError(f"Say which: {', '.join(m.name.lower() for m in msg.Mood)}")
        head.mood(mood, hold=HOLD)
    elif command == "set":
        settings(head, words)
    elif command == "find":
        wanted = {joint(word) for word in words or msg.JOINT_INDEX}
        head.request(msg.Action.FIND_STOPS, sum(1 << number for number in wanted))
        listen(head, 60.0, lambda heard: wanted <= {n.joint for n in heard if n.event == msg.Event.STOP_FOUND})
    elif command in ("number", "swap"):
        swap = command == "swap"
        if swap and len(words) != 2:
            raise HeadError("Say which two, for example: swap left_brow right_brow")
        wanted = [joint(word) for word in words]
        if head.status and head.status.state == msg.State.FAULT:
            print(f"cleared: {head.faults()}")
            head.request(msg.Action.CLEAR)
        if swap:
            head.request(msg.Action.SWAP_SERVOS, 1 << wanted[0] | 1 << wanted[1])
            print("Leave all servos plugged in. Press STOP, turn it until it jumps out, press START.\n"
                  "When the eyes show DONE, press STOP. Ctrl+C ends it")
        else:
            head.request(msg.Action.NUMBER_SERVOS, *wanted[:1])
            print("Press STOP, plug one new servo in, press START. The eyes and these lines say what comes next.\n"
                  "Ctrl+C ends it")

        def over(heard: list[msg.EventNote]) -> bool:
            states = [note.value for note in heard if note.event == msg.Event.STATE_CHANGED]
            return msg.State.NUMBERING in states and states[-1] == msg.State.OFF

        try:
            listen(head, float("inf"), over)
        except KeyboardInterrupt:
            head.request(msg.Action.LIMP)
    else:
        head.request(action[command])
        listen(head, 0.5)
        if command in ("limp", "clear") and head.status and head.status.place == msg.Place.STAND:
            print("On the stand no program wakes it now. Press STOP, turn it until it jumps out, then press START")


def main(arguments: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python3 -m trike_head_link", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", nargs="?", default="state", metavar="command", choices=[
        "state", "watch", "mood", "live", "rest", "limp", "clear", "find", "number", "swap", "set", "loader"])
    parser.add_argument("words", nargs="*")
    parser.add_argument("--port")
    chosen = parser.parse_args(arguments)
    try:
        # A head with another firmware can still be asked to take a new one
        with Head.open(chosen.port, same_files=chosen.command != "loader") as head:
            print(head)
            earlier(head)
            run(chosen.command, chosen.words, head)
    except HeadError as error:
        print(error, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
