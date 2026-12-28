# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Questions at a real terminal: an answer counts only when somebody can have read the question."""

import os
import subprocess
import sys
import time

import pytest

pty = pytest.importorskip("pty")        # Windows has no such terminal

PROGRAM = """
from trike_bench.person import Person
import time
person = Person()
time.sleep(1.0)                                         # the program still works, and nothing is asked yet
print("GAUGE", person.number("What did the gauge show?", 0.0, 9.0))
person.enter("Take gauge and fingers away. The leg goes limp now.")
print("LIMP")
"""


class Terminal:
    """A program at a pseudo-terminal, and a person who types and reads there."""

    def __init__(self, words):
        self.keyboard, side = pty.openpty()
        self.program = subprocess.Popen(words, stdin=side, stdout=side, stderr=side, start_new_session=True)
        os.close(side)
        self.text = ""

    def type(self, keys):
        os.write(self.keyboard, keys.encode())

    def until(self, words, seconds=20.0):
        """Reads on until these words have come."""
        end = time.monotonic() + seconds
        while words not in self.text:
            assert time.monotonic() < end, f"{words!r} did not come in {seconds} s, but this:\n{self.text}"
            self.read(0.05)

    def read(self, seconds):
        import select
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            if select.select([self.keyboard], [], [], left)[0]:
                try:
                    self.text += os.read(self.keyboard, 4096).decode()
                except OSError:         # the program has ended
                    return

    def end(self):
        if self.program.poll() is None:
            self.program.kill()
        self.program.wait(10)
        os.close(self.keyboard)


@pytest.fixture
def terminal():
    t = Terminal([sys.executable, "-c", PROGRAM])
    yield t
    t.end()


def still_asks(terminal, seconds=2.0):
    terminal.read(seconds)
    return "LIMP" not in terminal.text and terminal.program.poll() is None


def test_enter_hit_twice_is_no_answer_to_the_next_question(terminal):
    terminal.until("gauge show?")
    time.sleep(1.2)
    terminal.type("0.42\n\n")
    terminal.until("goes limp now")
    assert still_asks(terminal)
    terminal.type("\n")
    terminal.until("LIMP", 5.0)
    assert "GAUGE 0.42" in terminal.text


@pytest.mark.parametrize("pause", [0.05, 0.3, 0.6])
def test_a_second_enter_a_moment_later_is_none_either(terminal, pause):
    terminal.until("gauge show?")
    time.sleep(1.2)
    terminal.type("0.42\n")
    time.sleep(pause)
    terminal.type("\n")
    terminal.until("goes limp now")
    assert still_asks(terminal)
    terminal.type("\n")
    terminal.until("LIMP", 5.0)


def test_a_key_that_is_held_down_answers_nothing(terminal):
    terminal.until("gauge show?")
    time.sleep(1.2)
    terminal.type("0.42\n")
    for _ in range(60):                 # 2 s at the usual rate of a keyboard
        time.sleep(0.033)
        terminal.type("\n")
    terminal.until("goes limp now")
    assert still_asks(terminal)
    assert terminal.text.count("goes limp now") < 4     # and it does not fill the screen


def test_what_was_typed_before_the_first_question_is_gone(terminal):
    time.sleep(0.5)
    terminal.type("7\n\n")
    terminal.until("gauge show?")
    assert still_asks(terminal)
    assert "GAUGE" not in terminal.text
    terminal.type("0.42\n")
    terminal.until("GAUGE 0.42")


def test_a_program_may_answer_at_once():
    """No terminal, nobody who hits a key twice: the answers may lie there from the beginning."""
    done = subprocess.run([sys.executable, "-c", PROGRAM], input="0.42\n\n", capture_output=True, text=True, timeout=30)
    assert "GAUGE 0.42" in done.stdout and "LIMP" in done.stdout, done.stdout + done.stderr
