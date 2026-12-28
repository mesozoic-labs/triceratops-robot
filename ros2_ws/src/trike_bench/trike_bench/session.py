# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""One sitting at the bench: the board, the person, the calibration file and the log, and a safe end for all of them."""

from __future__ import annotations

import contextlib
import datetime
import functools
import math
import operator
import os
import platform
import tempfile
from collections.abc import Callable, Iterator
from pathlib import Path

import yaml

from . import link_messages as msg
from .board import FULL, HAND_IN, HAND_OUT, Board, Gone, Stopped, Trouble, why
from .book import Book, Grave, asks, plain, today
from .drives import name_of, version_of
from .log import Log, Run, felt, older
from .person import Person
from .ports import open_port, who
from .robot import CONTROL, DESIGN_REVISION, DRIVES, RIG, RIG_LIMITS
from .share import FORM

Mode, State, Flag = msg.Mode, msg.State, msg.SlotFlag
NO_ANSWER = """
****************************************************************************************************
THE BOARD DID NOT SAY THAT IT HAS TAKEN ITS PERMIT BACK.
Press the red button. Switch OUTPUT of the 48 V supply off. Keep out until the voltmeter is dark.
****************************************************************************************************"""
DARK = 0.5 * FULL[0]    # V. Behind an open contactor the bus of the rig is at 12 V after 0.6 s (simulated)
GOES_DARK = 2.0         # s that it may need
# Faults that the board finds by itself and that nobody may forget: the test that asks about it, if it is not the one that
# was running, and what goes with it. The words are those of board.REASONS
GRAVE = {msg.Fault.BUS_OVERVOLTAGE: {"test": "first-braking"},
         msg.Fault.DRIVE_NOT_LIMP: {"test": "first-motion", "of_motor": True},
         msg.Fault.CONTACTOR_STUCK: {"nothing_moves": True}}


def home() -> Path:
    """Where calibration/ and bench_data/ are: the folder that TRIKE_HOME names, or else the repository, or else the
    folder where the person is."""
    if os.environ.get("TRIKE_HOME"):
        return Path(os.environ["TRIKE_HOME"])
    for start in (Path.cwd(), Path(__file__).resolve()):
        for folder in (start, *start.parents):
            if (folder / "robot/robot.yaml").exists() and (folder / "ros2_ws").exists():
                return folder
    return Path.cwd()


def choose_book(name: str) -> Path:
    """calibration/<name>.yaml. Without a name the only one that is there."""
    folder = home() / "calibration"
    name = name or os.environ.get("TRIKE_ROBOT", "")
    if name:
        return Path(name) if name.endswith((".yaml", ".yml")) else folder / f"{name}.yaml"
    found = [p for p in sorted(folder.glob("*.yaml")) if p.stem != "template" and not p.stem.startswith("example")]
    if len(found) == 1:
        return found[0]
    raise Trouble("Whose calibration? Add --robot NAME. The tools keep it in calibration/NAME.yaml."
                  + (f" There are: {', '.join(p.stem for p in found)}." if found else ""))


def smooth(t: float, start: float, end: float, seconds: float) -> float:
    """From start to end without a jerk, then stays there."""
    x = min(max(t / seconds, 0.0), 1.0) if seconds > 0.0 else 1.0
    return start + (end - start) * x * x * (3.0 - 2.0 * x)


class Session:
    """Use it with `with`. However the block ends, the drives are limp and the permit is gone afterwards."""

    def __init__(self, command: str, profile: str, book: Book, person: Person | None = None, port=None,
                 out: Path | None = None, note: str = "", button: bool = False) -> None:
        self.command, self.profile, self.book, self.button = command, profile, book, button
        self.changed: dict[str, str] = {}       # what somebody has changed since a trouble, by the run that found it
        self.person = person or Person()
        self._port = port
        self.log_folder = out or home() / "bench_data" / book.path.stem     # with all runs of this robot or rig
        self.note = note
        self.serial = ""            # of the motor on the rig
        self.board: Board | None = None
        self.log: Log | None = None
        self._pressed = False
        self._dark: bool | None = None  # since the last press of the red button. None: nobody has pressed

    # --- begin and end ------------------------------------------------------------------------------------------------

    def __enter__(self) -> Session:
        if self._port is None or isinstance(self._port, str):
            self._port = open_port(self._port)
        self.person.tell(who(self._port.name))
        self.board = Board(self._port)
        self.board.listeners.append(self._see)
        try:
            self.board.begin()
            rig = self.profile == "bench"
            if rig:         # a program that was killed has left its profile, and the board gives us its permit with that
                self.board.choose("")
            if self.board.cleared:
                self.person.tell(f"The board had stopped before: {self.board.cleared}. That is cleared now. The power "
                                 + ("stays away until this program asks for it." if rig else
                                    "comes back only when you press START."))
            self._same_world()
            self.person.board = self.board
            if rig:
                self._day()
                if self.command not in ("find", "setup-drive"):     # they look for one
                    # No motor tells its serial number. If somebody has changed it, only a person can see that
                    self.person.tell(f"This program believes: {self.book.in_words(self.book.on_rig())} is on the rig.")
            self._open_troubles()
            if not rig:                         # on the rig the permit comes with power(), after every question
                self.board.choose(self.profile)
        except BaseException:
            self._end()
            raise
        return self

    def __exit__(self, kind, error, trace) -> None:
        if self.log:
            self.log.ending = True
            name = "" if kind is None else kind.__name__
            self.log.event(self.board.time, "program", "END", "", name if not error else f"{name}: {error}")
        faults = [error.faults] if isinstance(error, Stopped) else []
        try:
            self._end(faults)
        finally:
            if self.log:
                self.log.about["ended"] = ("complete" if kind is None else "you stopped it" if kind is KeyboardInterrupt
                                           else str(error) if isinstance(error, Trouble) else f"{kind.__name__}: {error}")
                self.log.close()
                self.person.tell(f"\nThe log: {self.log.folder}")
            self._write_down(error, faults)

    def _write_down(self, error, faults: list) -> None:
        """What nobody may forget goes into the calibration file: what this program found out, and what the board did."""
        found = [error] if isinstance(error, Grave) else []
        seen = msg.Fault(functools.reduce(operator.or_, faults, 0))
        if faults and (more := seen & ~msg.Fault(faults[0])):
            self.person.tell(f"The board has noticed more than that: {why(more)}.")
        if self.profile == "bench":
            found += [Grave("", why(fault), **how) for fault, how in GRAVE.items() if seen & fault]
        for trouble in found:
            test = trouble.test or self.command + " --button" * self.button
            self.book.trouble(test, trouble.said, self.log.folder.name if self.log else self._name(),
                              self.serial if trouble.of_motor else "", trouble.nothing_moves)
            self.person.tell(f"That is written into {self.book.path}, and it stays there. The next run of `{test}` "
                             "asks what you have changed.")

    def _open_troubles(self) -> None:
        """What once went wrong stays open until somebody says what was changed since then, and a good run follows."""
        serial = str(self.book.content.get("on_rig") or "") if self.profile == "bench" else ""
        waits = [t for s in dict.fromkeys(("", serial)) for t in self.book.troubles(s, still_open=True)]
        mine = [t for t in waits if asks(t, self.command, self.button)]
        for t in waits:
            if t.get("nothing_moves") and t not in mine and self.profile:
                raise Trouble(f"In {t['run']} this went wrong: {t['said']}. No motor gets any power before that is "
                              "repaired. Then do the test of the day, and after it: python -m trike_bench "
                              f"{t['test']}")
        if not mine:
            return
        words = self.person.ask("This went wrong before:\n" + "\n".join(f"  {t['run']}: {t['said']}." for t in mine)
                                + "\nWhat have you changed since then? Write it down in a few words. Enter alone means: "
                                "nothing.")
        if len(words) > 3 and words.lower().strip(" .") != "nothing":       # and more than a habit such as "yes"
            self.changed = {t["run"]: words for t in mine}
            self.book.answered |= set(self.changed)
        elif any(t.get("nothing_moves") for t in mine):
            raise Trouble("Then nothing may move. Find the reason first: chapter "
                          f"{5 if self.profile == 'bench' else 12}, \"If the power does not go\".")
        else:
            self.person.tell("Then this run is only recorded. However good it is, the trouble stays open. If you do not "
                             f"find the reason, send us the folders of both runs: {FORM}")

    def _end(self, faults: list | None = None) -> None:
        """faults: a list if the board has stopped by itself. A stop often has two reasons, and the second one comes a
        moment later: without its supply a clamp may do nothing, and the voltage rises. So listen a little longer."""
        listen = lambda status, _: faults.append(status.faults)     # noqa: E731
        if faults:
            self.board.listeners.append(listen)
        gone = self.board.release()
        if faults:
            with contextlib.suppress(Trouble, OSError):
                self.board.run(0.5)
        self._port.close()
        if gone:
            if self.profile and not self.board.virtual:
                self.person.tell("\nThe board has taken its permit back. " + (
                    "Switch OUTPUT off." if self.profile == "bench" else
                    "Before anybody goes to the leg: red button, OUTPUT off, BUS LIVE dark."))
        elif not self.board.virtual:
            self.person.tell(NO_ANSWER)

    def _same_world(self) -> None:
        """Numbers from the virtual board must never get into the file of a real motor, nor the other way round."""
        content, virtual = self.book.content, self.board.virtual
        if not content["drives"]:
            content["synthetic"] = virtual
        elif bool(content.get("synthetic")) != virtual:
            raise Trouble(f"{self.book.path} belongs to {'a real rig' if virtual else 'the virtual board'}, and this "
                          f"is {'the virtual board' if virtual else 'a real one'}. Use another --robot NAME.")

    def _day(self) -> None:
        """The test of the day finds a contactor that does not open. The answer counts until this computer restarts or
        the day ends."""
        user = os.getuid() if hasattr(os, "getuid") else 0
        note = Path(tempfile.gettempdir()) / f"trike_bench_test_of_the_day_{user}"
        if self.board.virtual or (note.exists() and note.read_text(encoding="utf-8") == today()):
            return
        if not self.person.yes("Has the test of the day passed today, with the rig as it is now?"):
            raise Trouble("Do it first, it takes three minutes: python3 electrical/rig/watch.py test")
        note.write_text(today(), encoding="utf-8")

    # --- the log ------------------------------------------------------------------------------------------------------

    def _name(self) -> str:
        """The name of a run that begins now."""
        return f"{datetime.datetime.now():%Y-%m-%d_%H%M%S}_{self.command}"

    def record(self, setup: str = "", every: int = 1, **settings) -> Log:
        """Opens the log. Everything that the board says from here on goes into it."""
        now = datetime.datetime.now()
        folder = self.log_folder / self._name()
        while folder.exists():
            folder = folder.with_name(folder.name + "x")
        drive = self.book.content["drives"].get(self.serial, {})
        about = {
            "schema": "triceratops.bench-run/v1", "command": self.command, "setup": setup,
            "synthetic": self.board.virtual,        # True: made by the virtual board. No motor was there
            "date": now.isoformat(timespec="seconds"), "who": self.book.content.get("who", ""), "note": self.note,
            "robot": self.book.content["robot"], "made_on": self.book.marks()[0], "profile": self.profile,
            "drive": {"serial": self.serial, "model": drive.get("model", ""), "name": drive.get("name", ""),
                      "version": drive.get("version")} if self.serial else None,
            "known": self._known(), "changed": self.changed,
            "firmware": self.board.identity.firmware.decode(errors="replace"),
            "config_hash": f"0x{msg.CONFIG_HASH:08X}", "design_revision": DESIGN_REVISION,
            "computer": f"{platform.system()} {platform.release()}, Python {platform.python_version()}",
            "settings": settings,
            "empty_columns": {"feedback_sample_us": "the drives do not tell when they took a reading. It is no older "
                              "than tx_us of the row before and no younger than rx_us",
                              "bus_signed_A": "the motor rig has no current sensor"},
        }
        self.log = Log(folder, about)
        self.log.every = every
        if "lever_m" in settings:                   # an arm or the brake pulls at the load cell
            self.log.torque = lambda cell: felt(settings, cell)
        self.log.slots = self.board.slots
        self.log.asking = lambda: self.person.asking
        self.board.listeners.append(self.log.status)
        self.board.notices.append(self.log.notice)
        self.board.said.append(self._said)
        return self.log

    def _known(self) -> dict[str, dict]:
        """What the file said about each motor when this run began. Its amperes and its torque rest on it."""
        joints = {"dut": self.serial} if self.profile == "bench" else {
            name: entry.get("drive") for name, entry in self.book.content["joints"].items()}
        found = {}
        for name, _, _ in self.board.slots:
            serial = str(joints.get(name) or "")
            ampere = self.book.content["drives"].get(serial, {}).get("torque_per_amp")
            if ampere:
                found[name] = {"drive": serial, "torque_per_amp": ampere["value"]} | {
                    k: ampere.get(k) for k in ("error", "friction", "friction_error")}
        return found

    def _said(self, command: msg.Command, when: float) -> None:
        self.log.commands += 1

    def older(self, command: str, serial: str = "") -> list[Run]:
        """What this command has found out before on this rig, the oldest first."""
        return older(self.log_folder, command, self.book.marks(), serial)

    def mark(self, event: str, details: str = "") -> None:
        """A line of our own in events.csv. The analysis finds the parts of a run by them."""
        if self.log:
            self.log.event(self.board.time, "program", event, self.board.state.name, details)

    # --- power --------------------------------------------------------------------------------------------------------

    def power(self, needed: list[int] | None = None) -> None:
        """Asks for START and for the 48 V, and waits for the drives. On the rig the board gives its permit only here.
        Before that START does nothing, whatever a question makes somebody do behind the clear sheet."""
        board = self.board
        if board.profile != self.profile:
            board.choose(self.profile)
        slots = range(len(board.slots)) if needed is None else needed
        if not board.powered():
            if self.profile == "bench":
                if board.sees(msg.Input.STOP_REQUESTED):        # on the leg it does so until somebody presses START
                    self.person.tell("The board sees a stop. OUTPUT off. Turn the red button back. If it is: chapter 5, "
                                     "test V14.")
                self.person.tell("The board gives its permit. OUTPUT of the 48 V supply off. Press START and let it "
                                 "go. Then switch OUTPUT on.")
            else:
                self.person.tell("The board gives its permit. Switch the output of the 48 V supply on. Press START and "
                                 "let it go.")
            if not board.run(180.0, board.powered):
                raise Trouble(f"No power after three minutes. The board measures {board.status.bus_voltage:.0f} V, it "
                              f"needs {FULL[0]:.0f}.")
        if not board.run(6.0, lambda: board.ready(needed)):
            silent = [f"{board.slots[i][0]} (CAN ID {board.slots[i][1]})" for i in slots
                      if Flag.ONLINE not in board.flags(i)]
            raise Trouble(f"No answer from {', '.join(silent) or 'the drives'}. Plug, CAN wires, or another CAN ID: "
                          f"python -m trike_bench find" + (f" --profile {self.profile}" if self.profile != "bench"
                                                           else ""))
        board.run(3.0, lambda: all(Flag.MODEL_MATCHES in board.flags(i) for i in slots))    # they tell their names
        self._dark = None

    @contextlib.contextmanager
    def hands(self, back: bool = True) -> Iterator[None]:
        """Whatever somebody does behind the clear sheet of the rig in the middle of a program happens in here: behind
        the red button, with the voltmeter dark. The program sees both. The board gives no permit meanwhile, so START
        alone does not bring the power back. back: whether it is needed again at once. A leg has leg.hands()."""
        self.person.tell(HAND_IN)
        if not self.board.run(300.0, lambda: self.board.sees(msg.Input.STOP_REQUESTED)):
            raise Trouble("Nobody pressed the red button.")
        self.goes_dark()
        if self.board.state == State.FAULT:
            self.board.request(msg.Action.CLEAR)
        self.board.choose("")
        yield
        self.person.tell(HAND_OUT)
        if back:
            self.board.choose(self.profile)
            self.recover()

    def recover(self, needed: list[int] | None = None) -> None:
        """After a stop button: power back on, and on the rig the motor's calibration, which the board has forgotten."""
        board, rig = self.board, self.profile == "bench"
        if rig:
            self.goes_dark()
        self.person.tell("Now: OUTPUT off. Turn the red button back. Press START. OUTPUT on." if rig else
                         "Now turn the button back. Is OUTPUT on? Then press START.")
        board.run(1.5, lambda: board.state in (msg.State.FAULT, msg.State.OFF))
        if board.state == msg.State.FAULT:
            board.request(msg.Action.CLEAR)
        # The leg's stop line stays open until somebody presses START
        if not board.run(300.0, lambda: not board.sees(msg.Input.STOP_REQUESTED)):
            raise Trouble("The button stays pressed." if rig else "Nobody turned the button back and pressed START.")
        if board.state == msg.State.FAULT:
            board.request(msg.Action.CLEAR)
        board.run(0.5)
        self.power([0] if rig else needed)
        if rig:
            self.drive_on_rig()

    def _see(self, status, _) -> None:
        """Whoever is quick has turned the button back and has power again before a program looks."""
        pressed = bool(status.inputs & msg.Input.STOP_REQUESTED)
        if status.bus_voltage < DARK:
            self._dark = True
        elif pressed and not self._pressed:
            self._dark = False
        self._pressed = pressed

    def goes_dark(self) -> None:
        """After a red button the power has to go. If it stays, the contactor is welded or a wire leads around it. Then no
        button can stop the motor, and nobody may touch it."""
        board = self.board
        if not board.run(300.0, lambda: board.state == msg.State.FAULT or self._dark is not None):
            raise Trouble("Nobody pressed the red button.")
        if not board.run(GOES_DARK, lambda: self._dark):
            raise Grave("THE POWER DOES NOT GO AWAY. Switch OUTPUT off, then the strip. Keep your hands away from the "
                        "motor.", f"after the red button the power did not go away. {GOES_DARK:g} seconds later there "
                        f"were still {board.status.bus_voltage:.0f} V", nothing_moves=True)

    def off_and_on(self) -> None:
        """The motor starts anew."""
        later = " Switch OUTPUT off and on later, then look with python -m trike_bench find."
        self.person.tell("Now switch OUTPUT of the 48 V supply off, wait until the voltage is gone, and switch it on "
                         "again.")
        if not self.board.run(300.0, lambda: self.board.status.bus_voltage < 10.0):
            raise Trouble("The voltage did not go away in five minutes." + later)
        self.person.tell("The voltage is gone. Switch OUTPUT on.")
        if not self.board.run(300.0, self.board.powered):
            raise Trouble("The 48 V did not come back in five minutes." + later)
        self._dark = None

    def drive_on_rig(self) -> dict:
        """Sends the board what is known about the motor on the rig. It forgets that whenever the motor has no power."""
        self.serial = self.serial or self.book.on_rig()
        drive = self.book.drive(self.serial)
        board = self.board
        if not board.run(3.0, lambda: Flag.MODEL_MATCHES in board.flags(0)) and not drive.get("label_read"):
            raise Trouble("The motor does not tell a name that the board knows. Do python -m trike_bench setup-drive")
        _, node, bus = board.slots[0]
        for what, noted, now in (("name", drive.get("name"), name_of(board, bus, node)),
                                 ("program", drive.get("version"), version_of(board, bus, node))):
            old, new = str(noted or ""), str(now or "")     # an old program tells only the first seven letters
            if not old.startswith(new) and not new.startswith(old):
                raise Trouble(f"This is not the motor that you believe to have on the rig. {self.serial} had the {what} "
                              f"{old}, this one has {new}. Look at its label, then: python -m trike_bench setup-drive")
        before = board.calibration(0)
        raw = before.direction * board.angle(0) + (before.drive_zero if before.flags & Flag.ZEROED else 0.0)
        self.sent = message = self.book.message(0, board.slots[0][1], self.serial, zero=raw)
        board.calibrate(message)
        board.run(0.1)
        self.mark("CALIBRATION", f"motor {self.serial}, flags {Flag(message.flags)!r}, zero {raw:.4f} rad")
        return drive

    def own(self, angle: float) -> float:
        """What the drive on the rig itself counts, in rad. The board's angle begins with 0 in every run."""
        return self.sent.drive_zero + self.sent.direction * angle

    @property
    def motor(self) -> dict:
        """What the calibration file knows about the motor on the rig."""
        return self.book.drive(self.serial)

    @property
    def full(self) -> bool:
        """The board allows the drive's full torque and speed."""
        return Flag.FULL_LIMITS in self.board.flags(0)

    # --- motion -------------------------------------------------------------------------------------------------------

    @contextlib.contextmanager
    def armed(self) -> Iterator[None]:
        self.board.check()
        if self.profile == "bench" and Flag.ZEROED not in self.board.flags(0):
            raise Trouble("The motor had no power for a moment, and so the board has forgotten what it knew about it. "
                          "Start again.")
        self.board.arm()
        self.mark("ARMED")
        try:
            yield
        finally:
            with contextlib.suppress(Gone):
                self.board.sit()
            self.mark("LIMP")

    def move(self, seconds: float, target: Callable[[float], msg.SlotCommand], until: Callable[[], bool] | None = None,
             every: float = 0.01, slot: int = 0) -> bool:
        """target(t) gives the command for one drive, t seconds after the beginning. The others hold where they are.

        Raises Stopped if the board stops. Returns whether `until` came true before the time was over.
        """
        board = self.board
        base = board.stream or board.hold()
        begin = board.port.now()

        def stream() -> msg.Command:
            command = base()
            command.slots[slot] = target(board.port.now() - begin)
            return command

        def enough() -> bool:
            board.check(State.ACTIVE)
            return until is not None and until()

        board.stream, board.every = stream, every
        found = board.run(seconds, enough)
        last = target(board.port.now() - begin)

        def stay() -> msg.Command:
            command = base()
            command.slots[slot] = last
            return command

        board.stream, board.every = stay, 0.01
        return found


def torque(value: float) -> msg.SlotCommand:
    return msg.SlotCommand(mode=Mode.TORQUE, torque=value)


def speed(value: float, most: float = 0.0) -> msg.SlotCommand:
    """most: N·m that the drive may use for it. 0: the limit that the board allows."""
    return msg.SlotCommand(mode=Mode.SPEED, velocity=value, torque=most)


RPM = math.tau / 60.0


def first_torque(drive: dict) -> float:
    """N·m that the board allows a motor on the rig until it is calibrated: by its size, 3 for an X4 and 6 for an X6.
    A motor that does not tell its name counts as the smallest one for the board, whatever its label says."""
    allowed = RIG_LIMITS["first_torque"]
    return min(allowed.values()) if drive.get("label_read") else allowed[drive["model"]]


def limits(drive: dict, full: bool) -> tuple[float, float]:
    """The most that a test on the rig may ask of this motor: N·m, and rad/s. drive: what the calibration file knows."""
    if not full:
        return first_torque(drive), CONTROL["bringup_limits"]["speed_rpm"] * RPM
    models = list(RIG["most_torque"]) if drive.get("label_read") else [drive["model"]]
    return (min(RIG["most_torque"][m] for m in models), min(DRIVES[m]["speed_limit_rpm"] for m in models) * RPM)


def write_result(folder: Path, result: dict) -> None:
    text = yaml.safe_dump(plain(result, 6), sort_keys=False, allow_unicode=True, width=118)
    (folder / "result.yaml").write_text(text, encoding="utf-8")
