# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The Python side talks with the firmware, over the port of the simulated head and in real time.

    python3 tests/test_computer.py build/host/trike-head-sim
"""

from __future__ import annotations

import contextlib
import io
import os
import signal
import socket
import subprocess
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "python"))

from trike_head_link import Action, Head, HeadError, Mood, MoveFlag, Place, State, encode  # noqa: E402
from trike_head_link import messages as msg  # noqa: E402
from trike_head_link.__main__ import main  # noqa: E402
from trike_head_link.link import PacketReader, _Serial  # noqa: E402

PROGRAM = ""


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class SimulatedHead:
    def __init__(self, *options: str) -> None:
        self.port = free_port()
        self.process = subprocess.Popen([PROGRAM, "--port", str(self.port), *options], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, text=True)
        self.process.stdout.readline()

    def type(self, line: str) -> None:
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()

    def open(self) -> Head:
        return Head.open(f"tcp://localhost:{self.port}")

    def __enter__(self) -> SimulatedHead:
        return self

    def __exit__(self, *_: object) -> None:
        self.process.terminate()
        self.process.communicate()


def until(head: Head, condition, seconds: float) -> bool:
    """Waits so long by the head's own clock. On a busy computer that takes longer, but it decides nothing."""
    end, give_up = head.time + seconds, time.monotonic() + 60 + 20 * seconds
    while head.time < end and time.monotonic() < give_up:
        head.poll(0.02)
        if condition():
            return True
    return False


def follow(head: Head, joints: dict[str, float], seconds: float, **more: object) -> None:
    """Moves the head for so long by its own clock. If this computer was too busy to speak in time, once more."""
    for _ in range(10):
        end, before, longest = head.time + seconds, head.time, 0.0
        while head.time < end:
            head.move(joints, **more)
            head.poll(0.02)
            longest, before = max(longest, head.time - before), head.time
        if longest < 0.4:
            return
        head.request(Action.WAKE)
    raise RuntimeError("This computer is too busy to talk with a head")


class Computer(unittest.TestCase):
    def test_from_start_to_rest(self) -> None:
        with SimulatedHead("--robot") as simulated, simulated.open() as head:
            self.assertEqual(head.identity.config, msg.FINGERPRINT)
            self.assertTrue(until(head, lambda: head.status, 1))
            self.assertEqual(head.status.place, Place.ROBOT)
            with self.assertRaisesRegex(HeadError, "NO_POWER"):
                head.request(Action.WAKE)
            simulated.type("start")
            self.assertTrue(until(head, lambda: head.status.servo_power == 1, 2))
            head.request(Action.WAKE)
            self.assertTrue(until(head, lambda: head.status.state == State.FOLLOWING, 30))
            yaw = msg.JOINT_INDEX["neck_yaw"]
            follow(head, {"neck_yaw": 20, "jaw": 8}, 2.0, gaze=(10, 0), pupil=0.9)
            self.assertAlmostEqual(head.status.position[yaw], 20, delta=1)
            self.assertAlmostEqual(head.status.gaze_side, 10, places=3)
            self.assertAlmostEqual(head.status.pupil, 0.9, delta=0.02)
            self.assertTrue(until(head, lambda: head.status.state == State.SETTLING, 2))  # nobody moves it any more
            self.assertTrue(until(head, lambda: any(e.event == msg.Event.COMPUTER_LOST for e in head.events), 1))
            simulated.type("stop")
            self.assertTrue(until(head, lambda: head.status.state == State.OFF, 1))

    def test_a_mood_and_a_touch(self) -> None:
        with SimulatedHead("--start") as simulated, simulated.open() as head:
            self.assertTrue(until(head, lambda: head.status and head.status.state == State.LIVING, 30))
            for wrong in ({"strength": -1.0}, {"strength": 1.5}, {"hold": -1.0}, {"hold": float("nan")}):
                with self.assertRaises(ValueError):
                    head.mood(Mood.HAPPY, **wrong)
            head.mood(Mood.GRUMPY)
            brow = msg.JOINT_INDEX["left_brow"]
            self.assertTrue(until(head, lambda: head.status.position[brow] < -15, 3))
            self.assertEqual(head.status.mood, Mood.GRUMPY)
            simulated.type("touch snout")
            self.assertTrue(until(head, lambda: any(e.event == msg.Event.TOUCHED for e in head.events), 1))
            simulated.type("break jaw")
            self.assertTrue(until(head, lambda: head.status.state == State.FAULT, 1))
            self.assertEqual(msg.Fault(head.status.faults), msg.Fault.SERVO_LOST)
            self.assertEqual(msg.JOINTS[head.status.fault_joint].name, "jaw")
            with self.assertRaisesRegex(HeadError, "SERVO_LOST"):
                head.request(Action.LIVE)

    def test_limp_and_wake_in_one_breath(self) -> None:
        with SimulatedHead("--robot", "--start") as simulated, simulated.open() as head:
            self.assertTrue(until(head, lambda: head.status and head.status.servo_power, 5))
            head.request(Action.WAKE)
            self.assertTrue(until(head, lambda: head.status.state != State.OFF, 5))
            before = head.time
            head.send(msg.Request(action=Action.LIMP))
            head.request(Action.WAKE)  # the head says "not yet" until its servos were really off
            self.assertGreater(head.time - before, 0.25)
            self.assertTrue(any(e.event == msg.Event.STATE_CHANGED and e.value == State.OFF for e in head.events))
            self.assertTrue(until(head, lambda: head.status.state == State.FOLLOWING, 30))

    def test_on_the_stand_only_a_person_brings_the_servos_back(self) -> None:
        with SimulatedHead("--start") as simulated, simulated.open() as head:
            self.assertTrue(until(head, lambda: head.status and head.status.state == State.LIVING, 30))
            simulated.type("break jaw")
            self.assertTrue(until(head, lambda: head.status.state == State.FAULT, 1))
            simulated.type("mend jaw")
            head.request(Action.CLEAR)
            for action in (Action.LIVE, Action.WAKE):
                with self.assertRaisesRegex(HeadError, "PRESS_START. Look at the head, press STOP"):
                    head.request(action)
            self.assertFalse(until(head, lambda: head.status.state != State.OFF, 2))
            simulated.type("stop")
            self.assertTrue(until(head, lambda: not head.status.servo_power, 1))
            with self.assertRaisesRegex(HeadError, "NO_POWER"):
                head.request(Action.LIVE)
            simulated.type("start")
            self.assertTrue(until(head, lambda: head.status.state == State.LIVING, 30))

    def test_waking_says_why_it_does_not_work(self) -> None:
        with SimulatedHead() as simulated, simulated.open() as head:
            with self.assertRaisesRegex(HeadError, "NO_POWER. The servos have no power: STOP is pressed"):
                head.wake()
            until(head, lambda: False, 1)  # START in the very first moment does not count
            simulated.type("break left_lid")
            simulated.type("start")
            with self.assertRaisesRegex(HeadError, r"because of SERVO_MISSING \(left_lid\)"):
                self.assertTrue(until(head, lambda: head.status.servo_power, 3))
                head.wake()
            with self.assertRaisesRegex(HeadError, r"because of SERVO_MISSING \(left_lid\)"):
                head.wake()  # neither does it later
            simulated.type("mend left_lid")
            for line in ("stop", "start"):
                simulated.type(line)
                until(head, lambda: False, 1)
            head.wake()
            self.assertEqual(head.status.state, State.FOLLOWING)
            head.wake()  # nothing to do
            follow(head, {"neck_yaw": 10}, 1.0)
            self.assertTrue(until(head, lambda: head.status.state == State.SETTLING, 2))
            head.wake()
            self.assertEqual(head.status.state, State.FOLLOWING)
            simulated.process.send_signal(signal.SIGSTOP)  # its program hangs
            with self.assertRaisesRegex(HeadError, "has fallen silent"):
                head.wake()
            simulated.process.send_signal(signal.SIGCONT)
        with SimulatedHead("--robot", "--start") as simulated, simulated.open() as head:
            self.assertTrue(until(head, lambda: head.status and head.status.servo_power, 5))
            head.wake()
            simulated.type("break jaw")
            self.assertTrue(until(head, lambda: head.status.state == State.FAULT, 2))
            simulated.type("mend jaw")
            head.request(Action.CLEAR)
            head.wake()  # what it knows of the head is still from before CLEAR
            self.assertEqual(head.status.state, State.FOLLOWING)

    def test_a_port_belongs_to_one_program(self) -> None:
        try:
            import serial  # noqa: F401
            _, port = os.openpty()
        except (ImportError, AttributeError, OSError):
            self.skipTest("needs pyserial, and Linux or a Mac")
        first = _Serial(os.ttyname(port))
        with self.assertRaisesRegex(HeadError, "Another program has"):
            _Serial(os.ttyname(port))
        first.close()
        _Serial(os.ttyname(port)).close()

    def test_a_new_program_takes_over(self) -> None:
        with SimulatedHead() as simulated:
            first = simulated.open()
            with simulated.open() as second:
                self.assertTrue(until(second, lambda: second.status, 1))
                with self.assertRaises(HeadError):
                    for _ in range(100):
                        first.poll(0.01)
                        first.send(msg.Hello(config=msg.FINGERPRINT))
            first.close()

    def test_the_words_that_one_can_type(self) -> None:
        def say(*words: str) -> tuple[int, str]:
            with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(out):
                return main([*words, "--port", f"tcp://localhost:{simulated.port}"]), out.getvalue()

        with SimulatedHead() as simulated:
            code, text = say()
            self.assertEqual(code, 0)
            for word in ("  earlier  BOOT POWER\n", "OFF on the STAND", "faults: none", "neck_pitch", "no answer yet",
                         f"{msg.FINGERPRINT:08X}"):
                self.assertIn(word, text)
            code, text = say("live")
            self.assertEqual(code, 1)
            self.assertTrue(text.startswith(f"SIMULATED head at tcp://localhost:{simulated.port}\n"), text)
            self.assertIn("LIVE: NO_POWER. The servos have no power", text)
            code, text = say("set", "light=0.25", "left_eye=3")
            self.assertEqual(code, 0)
            self.assertIn("light = 0.25", text)
            self.assertIn("left_eye = 3", text)
            self.assertIn("light = 0.25", say("set")[1])
            for wrong in ("light=3", "light=-0.1", "light=nan", "sleep_after=-5", "light=much", "colour=1",
                          "left_eye=4", "left_eye=-1"):
                self.assertEqual(say("set", wrong)[0], 1, wrong)
            self.assertIn("There is no joint nose", say("find", "nose")[1])
            simulated.type("start")
            with simulated.open() as head:
                self.assertTrue(until(head, lambda: head.status and head.status.state == State.LIVING, 30))
            self.assertIn("STOP_FOUND jaw", say("find", "jaw")[1])
            self.assertEqual(say("mood", "grumpy")[0], 0)
            code, text = say("set", "screen=0.5")
            self.assertIn("The head keeps them when", text)
            text = say("limp")[1]
            self.assertIn("STATE_CHANGED OFF", text)
            self.assertIn("On the stand no program wakes it now", text)
            code, text = say("live")
            self.assertEqual(code, 1)
            self.assertIn("LIVE: PRESS_START. Look at the head, press STOP", text)
            self.assertEqual(say("loader")[0], 0)

    def test_mixed_up_servos_and_a_spare_part(self) -> None:
        class Person(io.StringIO):
            """Reads what the program prints, and presses the buttons as it says."""

            def __init__(self, *hands: tuple[str, str]) -> None:
                super().__init__()
                self.hands = list(hands)

            def write(self, text: str) -> int:
                size = super().write(text)
                while self.hands and self.hands[0][0] in self.getvalue():
                    simulated.type(self.hands.pop(0)[1])
                return size

        def say(person: Person, *words: str) -> str:
            with contextlib.redirect_stdout(person), contextlib.redirect_stderr(person):
                self.assertEqual(main([*words, "--port", f"tcp://localhost:{simulated.port}"]), 0, person.getvalue())
            self.assertEqual(person.hands, [])
            return person.getvalue()

        with SimulatedHead("--start") as simulated:
            with simulated.open() as head:
                self.assertTrue(until(head, lambda: head.status and head.status.state == State.CHECKING, 5))
                simulated.type("break jaw")
                self.assertTrue(until(head, lambda: head.status.state == State.FAULT, 10))
            # The head stands in a fault, and START is still pressed: first STOP, then START
            text = say(Person(("Press STOP", "stop"), ("SERVO_POWER 0", "start"), ("right_brow 18", "stop")),
                       "swap", "left_brow", "right_brow")
            self.assertIn("cleared: SERVO_MISSING", text)
            self.assertIn("SERVO_NUMBERED left_brow 17", text)
            simulated.type("mend jaw")
            text = say(Person(("Press STOP", "start"), ("SERVO_NUMBERED jaw 14", "stop"),
                              ("SERVO_WANTED left_lid", "start"), ("SERVO_NUMBERED left_lid 15", "stop"),
                              ("SERVO_WANTED right_lid", "start"), ("SERVO_NUMBERED right_lid 16", "stop"),
                              ("SERVO_WANTED left_brow", "start"), ("SERVO_NUMBERED left_brow 17", "stop"),
                              ("SERVO_WANTED right_brow", "start"), ("SERVO_NUMBERED right_brow 18", "stop")),
                       "number", "jaw")
            self.assertIn("STATE_CHANGED OFF", text)
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as out:
                for words, why in (("swap",), "Say which two"), (("swap", "jaw", "left_lid"), "BAD_ARGUMENT"):
                    self.assertEqual(main([*words, "--port", f"tcp://localhost:{simulated.port}"]), 1)
                    self.assertIn(why, out.getvalue())

    def test_the_example_of_the_guide(self) -> None:
        guide = (Path(__file__).resolve().parents[1] / "README.md").read_text(encoding="utf-8")
        example = guide.split("```python\n")[1].split("```")[0]
        with SimulatedHead("--start") as simulated:
            with simulated.open() as head:
                self.assertTrue(until(head, lambda: head.status and head.status.servo_power, 5))
            for _ in range(5):  # a busy computer may be too late for the watchdog
                exec(example.replace("Head.open()", f"Head.open('tcp://localhost:{simulated.port}')"), found := {})
                status = found["head"].status
                if status.state == State.FOLLOWING:
                    break
            self.assertEqual(status.state, State.FOLLOWING)
            self.assertAlmostEqual(status.position[msg.JOINT_INDEX["neck_yaw"]], 20, delta=1.5)
            self.assertGreater(status.position[msg.JOINT_INDEX["neck_pitch"]], 7)

    def test_asking_changes_nothing(self) -> None:
        def ask(*words: str) -> str:
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(main([*words, "--port", f"tcp://localhost:{simulated.port}"]), 0)
            return out.getvalue()

        with SimulatedHead("--start") as simulated:
            with simulated.open() as head:
                self.assertTrue(until(head, lambda: head.status and head.status.state == State.LIVING, 30))
                simulated.type("break jaw")
                self.assertTrue(until(head, lambda: head.status.state == State.FAULT, 2))
            for _ in range(3):  # the fault is still there for whoever comes next, and the settings are as they were
                self.assertIn("faults: SERVO_LOST (jaw)", ask())
                self.assertIn("light = 0.7", ask("set"))
                with simulated.open() as head:
                    self.assertTrue(until(head, lambda: head.status, 1))
                    self.assertEqual(head.status.state, State.FAULT)

    def test_a_clock_that_starts_anew_or_wraps(self) -> None:
        class Port:
            def __init__(self, *times: int) -> None:
                self.packets = [encode(msg.Hello(config=1), time_us=t) for t in times]

            def read(self, seconds: float) -> bytes:
                return self.packets.pop(0) if self.packets else b""

        head = Head(Port(5_000_000, 5_020_000, 7_020_000, 10_000, 30_000, 2**32 - 10_000, 10_000))
        times = []
        for _ in range(7):
            head.poll()
            times.append(round(head.time, 3))
        self.assertEqual(times, [0, 0.02, 2.02, 2.02, 2.04, 2.04, 2.06])

    def test_packets(self) -> None:
        reader = PacketReader()
        move = msg.Move(pupil=0.25, flags=int(MoveFlag.BLINK))
        data = b"\x05rubbish\0" + encode(move, 3) + encode(msg.Hello(config=5))
        packets = [p for i in range(0, len(data), 3) for p in reader.feed(data[i:i + 3])]
        self.assertEqual([type(p.message) for p in packets], [msg.Move, msg.Hello])
        self.assertEqual(bytes(packets[0].message), bytes(move))
        broken = bytearray(encode(move))
        broken[-3] = broken[-3] % 255 + 1
        self.assertEqual(reader.feed(bytes(broken)), [])
        self.assertEqual(reader.dropped, 2)


if __name__ == "__main__":
    if len(sys.argv) < 2 or not Path(sys.argv[1]).exists():
        print("Give the path of trike-head-sim")
        sys.exit(77)
    PROGRAM = sys.argv.pop(1)
    unittest.main()
