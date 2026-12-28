# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Whoever sits at the bench: is told what will happen, is asked, and may take as long as it needs for an answer."""

from __future__ import annotations

import argparse
import contextlib
import select
import signal
import sys
import textwrap
import threading
import time
from collections.abc import Callable, Iterator

from .board import Board, Trouble

try:
    import termios
except ImportError:         # Windows
    termios = None
    import msvcrt

READS = 1.0         # s. Whoever answers sooner has not read the question
SILENT = 0.2        # s without a key. A key that is held down repeats faster


class No(Trouble):
    """The person does not want to go on."""


def between(low: float, high: float, kind: type = float) -> Callable[[str], float]:
    """The type of a number on the command line. A slip of the finger, such as a zero too many, ends there."""
    def number(text: str) -> float:
        value = kind(text)
        if not low <= value <= high:        # "nan" ends here, too
            raise argparse.ArgumentTypeError(f"{text} is not between {low:g} and {high:g}")
        return value
    number.__name__ = kind.__name__         # argparse names it when the text is no number at all
    return number


def wrapped(text: str) -> str:
    # Never inside a word: a path or a command has to stay in one piece
    return "\n".join(textwrap.fill(line, 100, subsequent_indent=" " * (len(line) - len(line.lstrip())),
                                   break_long_words=False, break_on_hyphens=False)
                     for line in textwrap.dedent(text).rstrip().splitlines())


def forget_typed() -> None:
    """Throws away what somebody has typed so far: Enter hit twice, or a line for a question that was not there yet."""
    while True:
        if termios:
            termios.tcflush(sys.stdin, termios.TCIFLUSH)
            if not select.select([sys.stdin], [], [], SILENT)[0]:
                return
        else:
            time.sleep(SILENT)
            if not msvcrt.kbhit():
                return
            while msvcrt.kbhit():
                msvcrt.getwch()


class Person:
    asking = False      # a question stands on the screen

    def __init__(self, board: Board | None = None) -> None:
        self.board = board

    def tell(self, text: str) -> None:
        print(wrapped(text), flush=True)

    def _typed(self, prompt: str) -> str:
        """Meanwhile a second thread listens to the board and gives signs of life, or the board would open the
        contactor after two seconds.

        At a keyboard nobody answers a question before it stands on the screen: a second Enter must not let the leg
        go limp while a hand is still at it."""
        done, problems = threading.Event(), []

        def attend() -> None:
            while not done.is_set():
                try:
                    self.board.run(0.1)
                except Trouble as problem:
                    problems.append(problem)
                    print(f"\n{problem} Press Enter.", flush=True)
                    return

        beside = threading.Thread(target=attend, daemon=True) if self.board and self.board.identity else None
        if beside:
            beside.start()
        self.asking = True
        by_hand = sys.stdin.isatty()
        try:
            while True:
                if by_hand:
                    forget_typed()
                asked = time.monotonic()
                answer = input(prompt)
                if not by_hand or problems or time.monotonic() - asked > READS:
                    return answer
                print("That came too soon to be an answer. Once more:", flush=True)
        except EOFError:
            raise No("Nobody answers.") from None
        finally:
            self.asking = False
            done.set()
            if beside:
                beside.join()
            if problems:
                raise problems[0]

    def ask(self, question: str) -> str:
        return self._typed(f"\n{wrapped(question)} ").strip()

    def enter(self, text: str) -> None:
        self.ask(f"{text} Then press Enter.")

    def yes(self, question: str) -> bool:
        while True:
            answer = self.ask(f"{question} (y or n)").lower()
            if answer in ("y", "yes", "n", "no"):
                return answer[0] == "y"

    def choose(self, question: str, choices: list[str], usual: str = "") -> str:
        """usual: what Enter alone means."""
        while True:
            answer = self.ask(f"{question} ({', '.join(choices)}{'; Enter means ' + usual if usual else ''})") or usual
            if answer in choices:
                return answer

    def number(self, question: str, low: float, high: float) -> float:
        while True:
            answer = self.ask(question).replace(",", ".")
            with contextlib.suppress(ValueError):
                if low <= float(answer) <= high:
                    return float(answer)
            self.tell(f"A number from {low:g} to {high:g}, please.")

    def confirm(self, moves: str) -> None:
        """Before anything moves. Only the whole word counts, so that nobody confirms by habit."""
        self.tell("\n" + "-" * 100)
        self.tell(moves)
        self.tell("-" * 100)
        away = ("Nobody is inside the yellow tape" if self.board and self.board.profile in ("leg", "robot") else
                "Nobody's hand is past the clear sheet")
        if self.ask(f"{away}, and the red button is in reach. Type yes to start:").lower() != "yes":
            raise No("Nothing has moved.")


@contextlib.contextmanager
def signals() -> Iterator[None]:
    """Ctrl+C, a closed window and a polite kill end a program in the same way: once, through every `finally`.

    A second one must not interrupt the end itself, so it counts only after the fourth time.
    """
    heard = 0

    def handler(number: int, frame) -> None:
        nonlocal heard
        heard += 1
        if heard == 1:
            raise KeyboardInterrupt
        if heard > 4:
            signal.signal(number, signal.SIG_DFL)
            signal.raise_signal(number)
        print("Stopping already.", flush=True)

    before = {}
    for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGBREAK"):
        if hasattr(signal, name):
            number = getattr(signal, name)
            before[number] = signal.signal(number, handler)
    try:
        yield
    finally:
        for number, old in before.items():
            signal.signal(number, old)
