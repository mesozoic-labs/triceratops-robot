# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The programs as a person starts them, on a real port and in real time: the virtual board is another program here.

What counts is the end: whatever happens to the program on the computer, the contactor has to open.
"""

import contextlib
import os
import signal
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest
from world import program

from trike_bench import ports
from trike_bench.board import Trouble
from trike_bench.book import Book

PACKAGE = Path(__file__).resolve().parents[1]


class Talker:
    """A program that runs beside us, with everything that it says."""

    def __init__(self, words, **options):
        self.said, self.began = [], time.monotonic()
        self.program = subprocess.Popen([str(w) for w in words], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True,
                                        **options)
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        # not line by line: a question ends without a line break
        while piece := os.read(self.program.stdout.fileno(), 4096):
            self.said.append((time.monotonic(), piece.decode()))

    @property
    def text(self):
        return "".join(piece for _, piece in self.said)

    def until(self, words, seconds=20.0, after=0):
        """Waits for these words in what comes behind the first `after` letters. Returns where they end."""
        end = time.monotonic() + seconds
        while True:
            goes_on = self.reader.is_alive() and time.monotonic() < end
            if (at := self.text.find(words, after)) >= 0:
                return at + len(words)
            assert goes_on, f"{words!r} did not come in {seconds} s, but this:\n{self.text}"
            time.sleep(0.01)

    def type(self, line):
        self.program.stdin.write(line + "\n")
        self.program.stdin.flush()

    def end(self, number=signal.SIGTERM):
        if self.program.poll() is None:
            os.killpg(self.program.pid, number)
        self.program.wait(20)
        self.reader.join(5)
        self.program.stdin.close()
        self.program.stdout.close()


@pytest.fixture
def board(tmp_path):
    """The virtual board as a program. START has to be pressed by hand: say("start")."""
    running = []

    def start(profile, *options, home=tmp_path):
        port = home / "board"
        talker = Talker(["stdbuf", "-oL", program(), "--profile", profile, "--port", port, "--start-by-hand", *options])
        talker.port = port
        talker.say = lambda line: Path(f"{port}.control").write_text(line + "\n", encoding="utf-8")
        running.append(talker)
        talker.until("commands")
        return talker

    yield start
    for talker in running:
        talker.end()


@pytest.fixture
def tool(tmp_path):
    running = []

    def start(*words, home=tmp_path):
        talker = Talker([sys.executable, "-m", "trike_bench", *words], cwd=PACKAGE,
                        env=os.environ | {"TRIKE_HOME": str(home), "PYTHONUNBUFFERED": "1"})
        running.append(talker)
        return talker

    yield start
    for talker in running:
        talker.end(signal.SIGKILL)


def close(board):
    """Somebody presses START, and again if nothing happens: the board gives its permit a moment after it has begun.
    Returns where the board's text ends."""
    at = len(board.text)
    for _ in range(9):
        board.say("start")
        with contextlib.suppress(AssertionError):
            return board.until("CONTACTOR  1", 0.6, after=at)
    raise AssertionError(f"START does nothing:\n{board.text}")


@pytest.mark.parametrize("number", [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_watch_opens_the_contactor_at_its_end(board, tool, number):
    leg = board("leg")
    watch = tool("watch", "--profile", "leg", "--port", leg.port)
    watch.until("The board gives its permit for the leg")
    assert watch.text.startswith(f"VIRTUAL board at {leg.port}\n")
    at = close(leg)
    watch.until("contactor CLOSED")
    for words in ("OFF", "stop line closed", "bus 48", "rl_roll (7) 2", "rl_pitch (8) 2", "rl_flexion (9) 2",
                  "thermistors: 1 2"):
        watch.until(words)
    asked = time.monotonic()
    os.killpg(watch.program.pid, number)
    leg.until("CONTACTOR  0", after=at)
    assert time.monotonic() - asked < 1.9               # at once, and not because it fell silent
    watch.program.wait(10)
    watch.until("The board has taken its permit back")


def test_watch_shows_the_stop_button(board, tool):
    leg = board("leg")
    watch = tool("watch", "--profile", "leg", "--port", leg.port)
    watch.until("The board gives its permit")
    close(leg)
    watch.until("contactor CLOSED")
    at = len(watch.text)
    leg.say("stop")
    watch.until("stop line OPEN", after=at)
    watch.until("contactor open", after=at)
    watch.until("rl_flexion (9) silent  thermistors: 1 2", after=at)        # how hot are they? Ours need no 48 V
    leg.say("release")
    at = len(watch.text)
    close(leg)
    watch.until("contactor CLOSED", after=at)


def test_watch_without_a_profile_only_listens(board, tool):
    leg = board("leg")
    watch = tool("watch", "--port", leg.port)
    watch.until("SETUP")
    assert watch.text.startswith("VIRTUAL board at")
    leg.say("start")
    time.sleep(2.5)
    assert "contactor CLOSED" not in watch.text and "CONTACTOR  1" not in leg.text


@pytest.mark.parametrize("number", [signal.SIGKILL, signal.SIGSTOP])
def test_a_program_that_is_gone_loses_the_permit(board, tool, number):
    """While no motor works, only the board's own clock can notice that nobody is there any more."""
    leg = board("leg")
    watch = tool("watch", "--profile", "leg", "--port", leg.port)
    watch.until("The board gives its permit")
    at = close(leg)
    watch.until("contactor CLOSED")
    os.killpg(watch.program.pid, number)
    gone = time.monotonic()
    leg.until("CONTACTOR  0", after=at)
    assert 1.0 < time.monotonic() - gone < 4.0
    at = len(leg.text)
    if number == signal.SIGSTOP:                        # it wakes up again: then it says so and ends
        os.killpg(watch.program.pid, signal.SIGCONT)
        watch.until("This program was held up for")
        assert watch.program.wait(10) != 0
        assert "CONTACTOR  1" not in leg.text[at:]
    watch = tool("watch", "--profile", "leg", "--port", leg.port)       # a new program may take over
    watch.until("The board gives its permit")
    time.sleep(1.5)
    assert "CONTACTOR  1" not in leg.text[at:]          # but only a person closes the contactor again
    close(leg)
    watch.until("contactor CLOSED")


def test_the_cable_is_pulled(board, tool):
    leg = board("leg")
    watch = tool("watch", "--profile", "leg", "--port", leg.port)
    watch.until("The board gives its permit")
    at = close(leg)
    leg.say("usb out")
    watch.until("cable")
    assert watch.program.wait(10) == 1
    assert "DID NOT SAY" in watch.text
    end = time.monotonic() + 5.0                        # the board cannot tell it, so ask the simulation
    while "contactor open" not in leg.text[at:]:
        assert time.monotonic() < end, leg.text
        leg.say("status")
        time.sleep(0.3)


def test_two_programs_at_once(board, tool):
    leg = board("leg")
    tool("watch", "--profile", "leg", "--port", leg.port).until("The board gives its permit")
    second = tool("watch", "--profile", "leg", "--port", leg.port)
    assert second.program.wait(20) == 1
    second.until("Another program uses")


def test_nobody_guesses_which_board_is_meant(monkeypatch, tmp_path):
    """Whoever practices while the rig is plugged in must not move the real motor."""
    class Teensy:
        device, vid = "/dev/ttyACM7", ports.TEENSY

    practice = tmp_path / "board"
    practice.touch()
    monkeypatch.setattr(ports.list_ports, "comports", lambda: [Teensy])
    monkeypatch.setattr(ports, "VIRTUAL", practice)
    with pytest.raises(Trouble, match="more than one board(.|\n)*--port /dev/ttyACM7    Teensy at"):
        ports.open_port()
    practice.unlink()
    with pytest.raises(Trouble, match="There is no /dev/ttyACM7"):      # the only one that is left is taken
        ports.open_port()


def test_no_board_and_no_permission(tool, tmp_path):
    for name, words in ((tmp_path / "nothing", "Is the board's USB cable in"), (tmp_path, "cannot be opened")):
        program = tool("watch", "--port", str(name))
        program.until(words)
        assert program.program.wait(10) == 1 and "Traceback" not in program.text


def test_somebody_thinks(board, tool):
    """The motor is limp and a question stands on the screen. Meanwhile the contactor has to stay closed, although the
    board opens it two seconds after the last sign of life. test_a_question_that_nobody_answers thinks for minutes."""
    rig = board("bench", "--missing", "2")
    first = tool("setup-drive", "--robot", "test", "--port", rig.port)
    first.until("START")
    at = close(rig)
    first.until("serial number on its label")
    time.sleep(6.0)
    assert "CONTACTOR  0" not in rig.text[at:]
    first.type("A-1")
    first.until("Does its label say")
    first.type("y")
    first.until("Written into")
    assert first.program.wait(20) == 0
    rig.until("CONTACTOR  0", after=at)


def turning_motor(board, tool, home):
    """The rig, and the program that turns its motor. It has to speak every 0.1 s. On a computer with too much else to
    do it cannot always, and the board then stops the motor, as it should. That is no mistake: once more."""
    for left in (2, 1, 0):
        rig = board("bench", "--missing", "2", home=home)
        turning = tool("first-motion", "--robot", "test", "--port", rig.port, home=home)
        turning.until("Is this so")
        turning.type("y")
        turning.until("START")
        close(rig)
        turning.until("Type yes to start")
        turning.type("yes")
        try:
            turning.until("5, 10 and 19 rpm", seconds=60)
            return rig, turning
        except AssertionError:
            if not left or "the computer is too busy" not in turning.text:
                raise
        rig.end()


def comes_to_rest(board, tool, number, home):
    book = Book.open(home / "calibration/test.yaml")
    book.content |= {"synthetic": True, "on_rig": "A-1", "drives": {"A-1": {"model": "X4", "name": "X4", "can_id": 1}}}
    book.save()
    rig, turning = turning_motor(board, tool, home)
    at = len(rig.text)
    rig.until("ACTIVE", after=at)
    time.sleep(1.0)
    os.killpg(turning.program.pid, number)
    rig.until("SITTING", after=at, seconds=5)
    rig.until("CONTACTOR  0", after=at, seconds=6)
    angles = []
    for _ in range(2):
        time.sleep(0.5)
        before = len(rig.text)
        rig.say("status")
        rig.until(" deg", after=before)
        angles.append(rig.text[rig.until(" dut ", after=before):].split()[0])
    assert abs(float(angles[0]) - float(angles[1])) < 1.0


def test_a_turning_motor_comes_to_rest(board, tool, tmp_path):
    """Five ways to end a program, on five rigs at the same time, because each motor needs a while until it turns."""
    ways = [signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGKILL, signal.SIGSTOP]
    with ThreadPoolExecutor(len(ways)) as rigs:
        ends = {way.name: rigs.submit(comes_to_rest, board, tool, way, tmp_path / way.name) for way in ways}
    assert {name: end.exception() for name, end in ends.items()} == dict.fromkeys(ends)
