"""The virtual board as a stranger meets it: a program, a port, bytes. In real time, with the Python side of the link.

    python3 tests/test_virtual_board.py build/host/sim/virtual_board

Needs nothing but Python 3.10. ctest runs it as the test `port`.
"""

from __future__ import annotations

import contextlib
import json
import math
import os
import random
import select
import signal
import subprocess
import sys
import tempfile
import termios
import time
import unittest
from pathlib import Path
from unittest import mock

from python_host import Host, SerialPort, msg

BOARD = ""  # the program, from the command line
CHECK = Path(__file__).resolve().parents[1] / "check_board.py"

# Asks for the permit and then only looks, like electrical/rig/watch.py. Tells when permit or contactor change.
WATCHER = """
import sys
sys.path.insert(0, sys.argv[1])
from python_host import Host, SerialPort, msg

class Cable(SerialPort, Host):
    pass

def seen():
    inputs = msg.Input(c.status.inputs)
    return msg.Input.CONTACTOR_PERMITTED in inputs, msg.Input.CONTACTOR_CLOSED in inputs

c = Cable(sys.argv[2])
c.select("bench", silence=20)
before = (False, False)
while c.run(60.0, lambda: c.status and seen() != before):
    before = seen()
    print("permit" if before[0] else "-", "closed" if before[1] else "open", flush=True)
"""


class Cable(SerialPort, Host):
    pass


class PortTest(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.port = self.folder / "board"
        self.log = self.folder / "said"

    @contextlib.contextmanager
    def board(self, *options: str):
        with self.log.open("w") as log:
            program = subprocess.Popen([BOARD, "--port", str(self.port), *options], stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=subprocess.STDOUT)
        try:
            self.assertTrue(self.appears(), "the port does not appear")
            computer = Cable(self.port)
            yield computer
            computer.close()
        finally:
            program.terminate()
            program.wait(timeout=5.0)
            self.said = self.log.read_text()
        self.assertEqual(program.returncode, 0, self.said)
        self.assertFalse(self.port.exists(), "the port must go with the program")

    def appears(self) -> bool:
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            if self.port.exists() and Path(f"{self.port}.control").exists():
                return True
            time.sleep(0.01)
        return False

    def tell(self, line: str) -> None:
        Path(f"{self.port}.control").write_text(line + "\n")

    @staticmethod
    def permitted(c: Cable) -> bool:
        return c.status is not None and msg.Input.CONTACTOR_PERMITTED in msg.Input(c.status.inputs)

    def assert_active(self, c: Cable) -> None:
        self.assertEqual(c.select("leg"), msg.Result.OK)
        self.assertTrue(c.run(4.0, c.ready), "the drives do not come up")
        c.hold()
        self.assertEqual(c.request(msg.Action.ARM), msg.Result.OK)
        self.assertTrue(c.run(2.0, lambda: c.state == msg.State.ACTIVE))

    def test_a_whole_session_with_a_stop(self) -> None:
        with self.board("--profile", "leg", "--calibrated", "--seed", "3") as c:
            c.send(msg.Hello())
            self.assertTrue(c.run(1.0, lambda: bool(c.all(msg.Identity))))
            who = c.all(msg.Identity)[-1]
            self.assertEqual(who.config_hash, msg.CONFIG_HASH)
            self.assertEqual(who.virtual_board, 1)
            self.assertEqual(c.answer(msg.SelectProfile(config_hash=1, profile=2)).result, msg.Result.WRONG_CONFIG)
            self.assert_active(c)

            # It follows, at the rate it should, and no packet gets lost.
            c.hold(kp=300.0, kd=4.0, targets={2: math.radians(-10.0)})
            c.packets.clear()
            begun = time.monotonic()
            c.run(1.5)
            took = time.monotonic() - begun
            self.assertAlmostEqual(math.degrees(c.status.slots[2].position), -10.0, delta=1.5)
            states = [p for p in c.packets if isinstance(p.message, msg.Status)]
            # On a busy computer the board is slower, and up to 0.3 s of packets may wait in the port at the beginning.
            self.assertLess(len(states), 1.05 * msg.LOOP_HZ * (took + 0.3))
            self.assertGreater(len(states), 0.6 * msg.LOOP_HZ * took)
            counts = [p.message.loop_count for p in states]
            self.assertEqual(counts, list(range(counts[0], counts[0] + len(counts))))
            self.assertEqual(c.decoder.dropped, 0)

            # The red button.
            self.tell("stop")
            self.assertTrue(c.run(0.5, lambda: c.state == msg.State.SITTING))
            self.assertTrue(c.run(1.5, lambda: c.state == msg.State.FAULT))
            self.assertEqual(c.status.faults, msg.Fault.STOP_REQUEST)
            self.assertTrue(c.run(1.0, lambda: msg.Input.CONTACTOR_CLOSED not in msg.Input(c.status.inputs)))
            self.tell("release")
            c.run(1.0)
            self.assertEqual(c.state, msg.State.FAULT)      # nothing starts by itself
            self.assertEqual(c.request(msg.Action.ARM), msg.Result.WRONG_STATE)
            self.assertEqual(c.request(msg.Action.CLEAR), msg.Result.OK)
            self.assertTrue(c.run(3.0, c.ready))
            self.assertEqual(c.state, msg.State.OFF)
            c.hold()
            self.assertEqual(c.request(msg.Action.ARM), msg.Result.OK)
            self.assertTrue(c.run(2.0, lambda: c.state == msg.State.ACTIVE))
            self.assertEqual(c.request(msg.Action.SIT), msg.Result.OK)
            self.assertTrue(c.run(2.0, lambda: c.state == msg.State.OFF))
        self.assertIn("FAULT_SET  STOP_REQUEST", self.said)

    def test_the_cable_is_pulled(self) -> None:
        with self.board("--profile", "leg", "--calibrated") as c:
            self.assert_active(c)
            self.tell("usb out")
            time.sleep(0.4)
            with self.assertRaises(OSError):
                for _ in range(3):
                    c.write(b"\0" * 64)
                    if not os.read(c.fd, 65536):            # macOS reports the end of the file instead
                        raise OSError("closed")
            self.tell("usb in")
            end = time.monotonic() + 2.0
            while not self.port.exists() and time.monotonic() < end:
                time.sleep(0.01)
            c.close()
            c.__init__(self.port)
            self.assertTrue(c.run(2.0, lambda: c.status is not None and c.state == msg.State.FAULT))
            self.assertEqual(c.status.faults, msg.Fault.HOST_TIMEOUT)

        # The board of the motor rig gets its power over this cable. It goes dark, and starts anew.
        with self.board("--profile", "bench") as c:
            self.assertEqual(c.select("bench"), msg.Result.OK)
            self.assertTrue(c.run(4.0, c.ready), "no power")
            self.tell("usb out")
            time.sleep(0.4)
            self.tell("usb in")
            self.assertTrue(self.appears())
            c.close()
            c.__init__(self.port)
            self.assertTrue(c.run(2.0, lambda: c.status is not None))
            self.assertEqual(c.state, msg.State.SETUP)
            self.assertNotIn(msg.Input.CONTACTOR_CLOSED, msg.Input(c.status.inputs))
        self.assertIn("it is dark", self.said)

    def test_a_program_that_freezes_or_is_killed(self) -> None:
        """While no motor works. The 48 V must not stay on until somebody comes by."""
        with self.board("--profile", "bench", "--start-by-hand") as c:
            c.close()                                       # only one at a time can listen
            watcher = subprocess.Popen([sys.executable, "-c", WATCHER, Path(__file__).parent, self.port], bufsize=0,
                                       stdout=subprocess.PIPE)
            for clean_up in (watcher.stdout.close, watcher.wait, watcher.kill):     # the last one comes first
                self.addCleanup(clean_up)

            def says_something(seconds: float) -> bool:
                return bool(select.select([watcher.stdout], [], [], seconds)[0])

            def power_up() -> None:
                for wanted in ("permit open", "permit closed"):
                    line = ""
                    while line != wanted:
                        self.assertTrue(says_something(5.0), f"{line!r}, but never {wanted!r}")
                        line = watcher.stdout.readline().decode().strip()
                        self.assertTrue(line, "the program has ended")
                    self.tell("start")                      # the second time it does nothing

            def goes_off(times: int) -> None:
                """On a busy computer the board's clock is slower than ours, so ask the board, not the clock."""
                end = time.monotonic() + 10.0
                while self.log.read_text().count("CONTACTOR  0") < times:
                    self.assertLess(time.monotonic(), end, "the power stays on:\n" + self.log.read_text())
                    time.sleep(0.02)

            power_up()
            self.assertFalse(says_something(2.5), "it runs, so nothing may change")
            watcher.send_signal(signal.SIGSTOP)
            goes_off(1)
            watcher.send_signal(signal.SIGCONT)
            power_up()                                      # the permit came back by itself, the power did not
            watcher.kill()
            goes_off(2)
            c.__init__(self.port)
            self.assertTrue(c.run(2.0, lambda: self.permitted(c)))
            c.run(0.5)
            self.assertNotIn(msg.Input.CONTACTOR_CLOSED, msg.Input(c.status.inputs))
        lost = [float(line.split()[-1]) for line in self.said.splitlines() if "HOST_LOST" in line]
        self.assertEqual(len(lost), 4, self.said)           # each time when it happens, and when somebody listens again
        for silence in lost[::2]:
            self.assertAlmostEqual(silence, 2000.0, delta=50.0)
        self.assertEqual(self.said.count("CONTACTOR  0"), 2, self.said)

    def test_a_drive_that_is_not_there(self) -> None:
        with self.board("--profile", "leg", "--calibrated", "--missing", "8") as c:
            self.assertEqual(c.select("leg"), msg.Result.OK)
            c.run(1.5)
            ack = c.answer(msg.Request(action=msg.Action.ARM))
            self.assertEqual(ack.result, msg.Result.NOT_READY)
            self.assertEqual(ack.detail, msg.Fault.DRIVE_LOST)

    def test_calibration_is_there_after_a_restart(self) -> None:
        memory, truth = self.folder / "memory", self.folder / "truth.json"
        options = ("--profile", "leg", "--seed", "7", "--storage", str(memory), "--truth", str(truth))
        flags = msg.SlotFlag.ZEROED | msg.SlotFlag.DIRECTION_CONFIRMED | msg.SlotFlag.TORQUE_CONFIRMED
        with self.board(*options) as c:
            self.assertEqual(c.select("leg"), msg.Result.OK)
            c.run(1.5)
            self.assertEqual(c.request(msg.Action.ARM), msg.Result.NOT_CALIBRATED)
            for i, drive in enumerate(json.loads(truth.read_text())["drives"]):
                wanted = msg.Calibration(
                    slot=i, node=drive["node"], direction=int(drive["direction"]), flags=flags, date=20260101,
                    drive_zero=drive["drive_zero"], torque_per_amp=drive["torque_per_amp"],
                    motion_position_range=drive["motion_position_range"], config_hash=msg.CONFIG_HASH,
                    motion_velocity_range=drive["motion_velocity_range"], motion_kp_max=drive["motion_kp_max"],
                    motion_torque_range=drive["motion_torque_range"], motion_kd_max=drive["motion_kd_max"])
                self.assertEqual(c.answer(wanted).result, msg.Result.OK)
            self.assertEqual(c.request(msg.Action.SAVE_CALIBRATION), msg.Result.OK)
            c.run(0.1)
        with self.board(*options, "--calibrated") as c:     # the memory that is there counts, not the option
            self.assert_active(c)       # its zeros and directions are known again
            c.send(msg.ReadCalibration(slot=1))
            self.assertTrue(c.run(1.0, lambda: bool(c.all(msg.Calibration))))
            self.assertEqual(c.all(msg.Calibration)[0].date, 20260101)

    def test_check_board(self) -> None:
        def check() -> tuple[int, str]:
            done = subprocess.run([sys.executable, CHECK, self.port], capture_output=True, text=True, timeout=10.0)
            return done.returncode, done.stdout + done.stderr

        self.assertEqual(check()[0], 1)                     # nobody there
        with self.board("--profile", "bench") as c:
            c.run(1.0)
            code, text = check()
            self.assertEqual(code, 0, text)
            self.assertIn(f"0x{msg.CONFIG_HASH:08X}, the same as here", text)
            self.assertIn("SETUP", text)
            self.assertIn("Drives           not asked", text)
        with self.board("--missing", "8") as c:
            self.assertEqual(c.select("leg"), msg.Result.OK)
            self.assertTrue(c.run(4.0, lambda: msg.SlotFlag.ONLINE in msg.SlotFlag(c.status.slots[2].flags)))
            code, text = check()
            self.assertEqual(code, 0, text)
            self.assertIn("Drives           7 rl_roll, 9 rl_flexion. No answer: 8 rl_pitch\n", text)
            for moment in (0.2, 0.6, 1.0):      # somebody pulls the cable out while it asks
                asking = subprocess.Popen([sys.executable, CHECK, self.port], stdout=subprocess.PIPE,
                                          stderr=subprocess.STDOUT, text=True)
                time.sleep(moment)
                self.tell("usb out")
                text = asking.communicate(timeout=10.0)[0]
                self.assertEqual(asking.returncode, 1, text)
                self.assertNotIn("Traceback", text)
                self.tell("usb in")
                self.assertTrue(self.appears())

    def test_the_first_question_gets_an_answer(self) -> None:
        """However long nobody has listened. A new program should not have to ask twice."""
        with self.board("--profile", "bench") as c:
            for i in range(8):
                c.close()
                time.sleep(0.2 + 0.03 * i)
                c.__init__(self.port)
                c.send(msg.Hello())
                self.assertTrue(c.run(0.5, lambda: bool(c.all(msg.Identity))), i)

    def test_what_was_there_to_read_is_gone(self) -> None:
        """The virtual board throws away what nobody reads, perhaps in the moment when a slow program begins to read.
        That is no pulled cable."""
        with self.board("--profile", "bench") as c:
            for _ in range(20):
                termios.tcflush(c.fd, termios.TCIFLUSH)
                with mock.patch("select.select", return_value=([c.fd], [], [])):
                    c.read()
            self.assertEqual(c.select("bench"), msg.Result.OK)

    def test_noise_and_a_computer_that_does_not_listen(self) -> None:
        with self.board("--profile", "bench") as c:
            generator = random.Random(1)
            for _ in range(30):
                c.write(generator.randbytes(200))
                c.run(0.005)
            c.write(b"\0")
            c.packets.clear()
            self.assertEqual(c.select("bench"), msg.Result.OK)
            time.sleep(1.0)             # nobody reads. The board goes on, and later tells what is new, not what was
            before = c.status.loop_count
            c.packets.clear()
            c.run(0.3)
            self.assertGreater(c.status.loop_count, before + 1.3 * 0.6 * msg.LOOP_HZ)
            c.packets.clear()
            c.run(0.5)
            self.assertGreater(len(c.all(msg.Status)), 0.5 * 0.6 * msg.LOOP_HZ)

    def test_what_a_person_may_get_wrong(self) -> None:
        def result(*options: str) -> tuple[int, str]:
            done = subprocess.run([BOARD, *options], stdin=subprocess.DEVNULL, capture_output=True, text=True,
                                  timeout=5.0)
            return done.returncode, done.stdout + done.stderr

        self.assertEqual(result("--help")[0], 0)
        for wrong in (["--profil", "leg"], ["--profile", "cat"], ["--seed"], ["--seed", "x"], ["--seed", "-1"],
                      ["--clock", "5e9"], ["--stop-delay", "-3"], ["--plate", "nan"],
                      ["--missing", "99"], ["--missing", "rl_pitch"], ["--profile", "bench", "--missing", "8"],
                      # Options that mean nothing for this profile. Without --profile it is the leg.
                      ["--calibrated", "--profile", "bench"], ["--profile", "bench", "--stop-delay", "1"],
                      ["--setup", "arm"], ["--dut", "x6"], ["--profile", "robot", "--plate", "-0.31"]):
            code, text = result(*wrong, "--port", str(self.port))
            self.assertEqual(code, 2, text)
            self.assertIn("virtual_board: ", text)
        with self.board("--profile", "bench") as c:
            code, text = result("--port", str(self.port))   # a second one at the same place
            self.assertEqual(code, 2, text)
            self.assertIn("another virtual board", text)
            self.assertTrue(c.run(1.0, lambda: c.status is not None))
        precious = self.folder / "file"
        precious.write_text("keep me")
        code, text = result("--port", str(precious))
        self.assertEqual(code, 2, text)
        self.assertEqual(precious.read_text(), "keep me")


if __name__ == "__main__":
    BOARD = str(Path(sys.argv.pop(1)).resolve())
    unittest.main()
