# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tests of the motor rig's electrics, in less than a minute. Run from the root of the repository:

    python -m pytest electrical/rig

The checks themselves are in check.py. A check that never complains is worth nothing, so many tests here build a wrong
rig on purpose and expect that somebody notices. Others hold the texts against the data they talk about.
"""

import ast
import contextlib
import copy
import io
import json
import math
import os
import pty
import re
import signal
import subprocess
import sys
import threading
import types
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from electrical import calc  # noqa: E402
from electrical.rig import (check, circuits, failures, generate, meter, orders, overview, sizing, solve,  # noqa: E402
                            tables, watch)
from electrical.rig.machine import LEADS_AWAY, LIT, Failure, Machine  # noqa: E402
from electrical.rig.net import Rig, load_rig  # noqa: E402
from check_board import Computer, framing, msg, which  # noqa: E402   watch.py has put firmware/ on the path

GONE = None
CHAPTER, README = (ROOT / p for p in generate.DOCUMENTS)
TESTS = [r["id"] for kind in ("cold", "live") for b in meter.tests()[kind] for r in b["rows"]]
CONTROL = calc.ROBOT["control"]
MOST = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())


def rewired(*changes, **devices) -> Rig:
    """The rig with some wires changed: (number, "from" or "to" or another key, value), or (number, GONE). Devices get
    new values with NAME={key: value}."""
    data = copy.deepcopy(load_rig().data)
    gone = {c[0] for c in changes if c[1] is GONE}
    for group, wires in data["wires"].items():
        data["wires"][group] = [x for x in wires if x["id"] not in gone]
        for x in data["wires"][group]:
            x.update({c[1]: c[2] for c in changes if c[0] == x["id"]})
    for name, values in devices.items():
        data["devices"][name].update(values)
    return Rig(data)


def swapped(one: int, two: int, side: str) -> Rig:
    """Two wires that somebody mixed up at one end."""
    ends = {i: getattr(load_rig().wires[i], "start" if side == "from" else "end") for i in (one, two)}
    return rewired((one, side, ends[two]), (two, side, ends[one]))


# --- the checks ------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("text", [*check.FAST, *check.SLOW])
def test_the_rig_passes(text):
    assert {**check.FAST, **check.SLOW}[text](load_rig()) == []


@pytest.mark.parametrize("function, wiring, words", [
    ("check_terminals", rewired((714, "to", "P11.CANX")), "P11.CANX does not exist"),
    ("check_terminals", rewired((741, "from", "XR.1")), "XR.1 has 2 wires"),
    ("check_terminals", rewired((803, GONE)), "U5.AIN0 has no wire"),
    ("check_terminals", rewired((743, "awg", 14)), "KR.V+: 2.1 mm² of copper, there is room for 1.3"),
    ("check_leg", rewired((115, "to", "XD1.3")), "wire 115 goes from U2.OUT+ to XD1.3"),
    ("check_pins", swapped(751, 754, "from"), "stop_request_n is on pin 2"),
    ("check_pins", swapped(772, 773, "from"), "can0_tx is on pin 22"),
    ("check_pins", swapped(798, 802, "from"), "loadcell_cs is on pin 10"),
    ("check_pins", rewired(R14={"ohms": 4700}), "R6 and R14 divide by"),
    ("check_states", rewired((755, "to", "KR.V+")), "24 V at terminal 5 of the Teensy"),
    ("check_states", rewired((431, "to", "R6.2")), "48 V at terminal 14 of the Teensy"),
    ("check_states", rewired(R14={"ohms": 100000}), "OUTPUT on: 0.0 V at the motor, not 48"),
    ("check_states", rewired((727, "to", "S2.4")), "release it: 48.0 V at the motor, not 0"),
    ("check_fuses", rewired((701, "awg", 20)), "wire 701, 20 AWG, may carry"),
    ("check_fuses", rewired((711, "mm", 60000)), "V get lost"),
    ("check_ground", rewired((103, "from", "PS1.-")), "the frame meets 0 V over [105]"),
    ("check_ground", rewired((761, GONE), (762, GONE)), "if wire 763 breaks, the Teensy loses its 0 V"),
    ("check_can", rewired((780, GONE), (781, GONE)), "120 ohm between CAN high and CAN low, not 60"),
    ("check_can", swapped(713, 714, "to"), "U3.H does not reach M1.CANH"),
    ("check_colors", rewired((106, "color", "black")), "wire 106 is black, its net says red"),
    ("check_colors", rewired((765, "color", "red")), "wire 765 is red, its net says green"),
    ("check_places", rewired(KR={"box": load_rig().devices["F4"]["box"]}), "F4 and KR stand too close"),
    ("check_places", rewired(K1={"box": [26, 140, 45, 78]}), "K1 and KR stand too close"),
    ("check_places", rewired(K1={"box": [430, 26, 45, 78]}), "K1 sticks out of the mounting plate"),
    ("check_places", rewired(D1={"box": [130, 40, 32, 32]}), "D1 stands behind hole S of the door"),
    ("check_bill", rewired((106, "mm", 20000)), "14 AWG red"),
    ("check_bill", rewired(XR={"bill": "WAGO-221-412"}), "WAGO-221-412"),
    ("check_orders", rewired((727, "to", "S2.4")), "closes without a hand on START: USB in, 24 V on, permit"),
    ("check_orders", rewired((721, "to", "XS.2"), (725, "to", "XD3.4")), "the board reports CONTACTOR_STUCK"),
    ("check_orders", rewired((724, "to", "K1.14")), "the contactor closes without a hand on START"),
])
def test_a_wrong_rig_is_found(function, wiring, words):
    found = getattr(check, function)(wiring)
    assert any(words in line for line in found), found


@pytest.mark.parametrize("module, name, value, words", [
    (sizing, "OVP", 54.5, "not in order"),
    (sizing, "LIMIT", 7.0, "the locked-arm tests take"),
    (sizing, "LIMIT", 12.0, "F1 is smaller"),
    (sizing, "FIRST_BRAKING", (16.0, 5.0, 1.25), "at the first braking a dead clamp may never show"),
    (sizing, "FIRST_BRAKING", (2.0, 5.0, 1.5), "at the first braking a dead clamp shows only at"),
    (sizing, "FIRST_BRAKING", (2.0, 10.0, 1.25), "at the first stop a dead clamp shows only at"),
    (solve, "OUTPUT", 500.0, "the permit brings only"),
    (sizing, "CABLE", 25.0, "echoes on the CAN line"),
])
def test_a_wrong_size_is_found(monkeypatch, module, name, value, words):
    monkeypatch.setattr(module, name, value)
    found = check.check_limits(load_rig())
    assert any(words in line for line in found), found


# --- the wires as a machine ------------------------------------------------------------------------------------------

def test_the_solver_agrees_with_simple_formulas():
    m = Machine(w=load_rig()).select()
    assert m.net.volt("KR.IN3", "KR.GND") == pytest.approx(sizing.permit_level(), rel=0.02)
    m.start()
    assert m.net.amps["K1"] == pytest.approx(24 / solve.COIL, rel=0.02)
    m.switch(True)
    divider = calc.ROBOT["controller"]["bus_voltage_divider"]
    assert m.net.volt("TA.14", "TA.GND1") == pytest.approx(48 / divider, rel=0.01)
    assert m.voltmeter == pytest.approx(48, abs=0.3) and m.bus == pytest.approx(48, abs=0.5)
    loose = Machine(Failure(cut=(406,)), load_rig()).breaks(Failure(cut=(406,), held=("K1",))).switch(True)
    assert loose.net.volt("KR.IN3", "KR.GND") == pytest.approx(sizing.broken_ground_level(48), rel=0.1)


def test_a_swapped_supply_ends_in_the_diode():
    m = Machine(w=swapped(101, 102, "from")).select().start().switch(True)
    assert "PS1" in m.net.limited and m.net.volt("PS1.+", "PS1.-") < 2.0
    assert abs(m.voltmeter) < 2.0 and not m.too_much()
    broken = Failure(ohms=(("D1", 1e12),))                          # then nothing would stand in the way: T8 shows it
    assert [r.row["id"] for r in meter.cold(load_rig(), broken) if not r.good] == ["T8"]


def test_the_study_of_failures_is_not_blind():
    """A rig whose stop hangs on the Teensy alone: the button's own contact is bridged, the coil's minus side fixed."""
    wrong = rewired((721, "to", "XS.2"), (725, "to", "XD3.4"))
    hangs = Failure("The Teensy hangs, its permit stays on", stuck=True)
    assert failures.study(hangs, load_rig()).stopped
    assert failures.problems(failures.study(hangs, wrong)) == [
        "The Teensy hangs, its permit stays on: the emergency stop does not take the power"]


def test_a_welded_contactor_shows_in_every_order():
    """And nothing else than that: the rig with this failure is as bad as README.md says, not worse."""
    states, found = orders.walk(load_rig(), WELDED)
    assert states > 50 and set(found) == {"power without the board's permit", "power while the red button is pressed",
                                          "the board reports CONTACTOR_STUCK"}


def test_what_can_kill_the_teensy():
    """orders.py --failures finds no other one, whatever somebody does."""
    harm = {r.failure.text: r.harm for r in failures.results() if r.harm}
    strands = {f"KR: {a} touches {b}" for a in ("3A-C", "3A-NO", "1B-C") for b in ("1A-NO", "2A-NC")}
    assert set(harm) == {"R6 has a short", "KR: V+ touches IN3", "744", "766", "767", "R14 is broken"} | strands
    assert all(max(amps for _, amps in harm[one].values()) < LEADS_AWAY for one in ("766", "767", "R14 is broken"))
    after = failures.at_work(Failure(cut=(744,)), load_rig())       # README.md: only until the relays have dropped
    assert after.net.volt("TA.5", "TA.GND1") < 3.6 and not {"KR.1", "KR.2", "KR.3"} & after.moved


def test_the_exceptions_are_named():
    """What the red button cannot do stands in both documents."""
    assert {r.failure.text for r in failures.results() if not r.stopped} == set(failures.EXCEPTIONS)
    assert "K1 is welded or jammed" in README.read_text() and "its contacts do not follow" in README.read_text()
    assert "there is only one contactor" in CHAPTER.read_text()


def test_what_no_test_shows_is_named():
    quiet = [r.failure for r in failures.results() if not r.found]
    text = README.read_text()
    assert len(quiet) == 10 and "The ten that no test shows" in text
    assert {f.text for f in quiet if f.group == "wire"} == {"114", "116", "475"}
    assert len([f for f in quiet if f.group == "core"]) == 5
    assert all(f.shown in text for f in quiet if f.shown)


# --- the guided test of the day: watch.py on a model of the rig ------------------------------------------------------

class Model:
    """The model of the rig in the place of the board, and of the person who sits in front of it."""

    def __init__(self, failure: Failure = Failure(), plug: bool = True):
        self.m, self.clicks = Machine(failure, load_rig(), plug=plug), 0

    # the board, as watch.Board shows it
    @property
    def now(self) -> watch.Seen:
        m = self.m
        if not m.usb:
            return watch.Seen("no answer", True, True, warm=(math.nan,) * 4, cell=math.nan)
        warm, cell = m.sensors
        return watch.Seen(m.mode, m.stop, m.closed, bool(m.permit), m.bus,
                          tuple(25 + 80 * (0.5 - x) if 0.02 < x < 0.98 else math.nan for x in warm),
                          float(cell) if isinstance(cell, int) else math.nan, m.answers, m.faults)

    def wait(self, seconds, until=lambda s: False) -> bool:
        if not self.m.talks:
            raise watch.Wrong(watch.GONE)
        return until(self.now)

    def choose(self, profile: str) -> None:
        if not self.m.talks:
            raise watch.Wrong(watch.GONE)
        moving = lambda: {x for x in self.m.moved if x == "K1" or x.startswith("KR")}                     # noqa: E731
        before = moving()
        (self.m.select if profile else self.m.deselect)()
        self.clicks = len(before ^ moving())

    # the person, as watch.Person asks for it
    def ready(self, text: str, end: str = "") -> None:
        self.do(text)

    def do(self, text: str) -> None:
        print(text)
        for words, act in (("Press START", self.m.start), ("OUTPUT of the 48 V supply on", lambda: self.m.switch(True)),
                           ("Press the red button", lambda: self.m.press("S0")),
                           ("Turn the red button back", lambda: self.m.release("S0"))):
            if words in text:
                act()

    def sees(self, text: str) -> bool:
        m = self.m
        if "ONE click" in text:
            return self.clicks == 1
        if "motor plugged in" in text:
            return m.plug
        if "Is one connected?" in text:
            return True
        if "about the same" in text:
            return abs(m.voltmeter - m.bus) < 3
        assert "voltmeter dark" in text
        return m.voltmeter < LIT and not m.chatters


def guided(failure: Failure = Failure(), plug: bool = True) -> tuple[str, str]:
    """The step that the program stops at, and what it says there."""
    model, out = Model(failure, plug), io.StringIO()
    with contextlib.redirect_stdout(out):
        step = watch.test(model, model)
    return step, out.getvalue().partition("NOT RIGHT.")[2].partition("The board says:")[0]


@lru_cache
def all_guided() -> dict[Failure, tuple[str, str]]:
    return {r.failure: guided(r.failure) for r in failures.results()}


def test_the_program_follows_the_steps_of_the_study():
    assert [name for name, _ in watch.STEPS] == [name for name, _, _ in failures.DAY]


@pytest.mark.parametrize("plug", (True, False))
def test_the_guided_test_lets_a_healthy_rig_pass(plug):
    assert guided(plug=plug) == ("", "")


@pytest.mark.parametrize("connected", (True, False))
def test_the_guided_test_works_without_a_load_cell(connected):
    """The amplifier then shows anything. That is right only as long as nobody has connected a load cell."""
    class Loose(Model):
        now = property(lambda self: replace(super().now, cell=7.8))

        def sees(self, text: str) -> bool:
            return connected if "Is one connected?" in text else super().sees(text)

    model, out = Loose(), io.StringIO()
    with contextlib.redirect_stdout(out):
        assert watch.test(model, model) == ("switch on" if connected else "")
    assert ("T57 to T62" in out.getvalue()) == connected
    assert "leave out T57, T58 and V22" in CHAPTER.read_text()


# The program looks at less than everything a person could see, or asks in another order. Failure: step where it stops
ELSEWHERE = {
    "204": "permit",                            # the 24 V side has lost its 0 V: no relay clicks
    "755": "permit",                            # no relay clicks
    "Relay 3 (permit) stays off": "permit",
    "R11 has a short": "permit",
    "KR: IN3 touches GND": "permit",
    "The Teensy hangs, its permit is off": "permit",
    "KR: 3A-NO touches 2A-NC": "permit taken back",
}


def test_the_guided_test_finds_what_the_study_finds():
    steps, wrong = {name for name, _ in watch.STEPS}, []
    for r in failures.results():
        step, wanted = all_guided()[r.failure][0], r.found if r.found in steps else ""
        if step != ELSEWHERE.get(r.failure.text, wanted):
            wrong.append(f"{r.failure.text}: the program stops at {step!r}, the study at {wanted!r}")
    assert wrong == []


def named(text: str) -> set[str]:
    """T34, T36 to T38 -> T34, T36, T37, T38."""
    out = set()
    for a, b in re.findall(r"\b([TV]\d+)(?: to ([TV]?\d+))?", text):
        out |= {f"{a[0]}{n}" for n in range(int(a[1:]), int((b or a).lstrip("TV")) + 1)}
    return out


def test_the_program_points_at_a_test_that_is_wrong():
    """Where the program stops, it names tests of the chapter. At least one of them must be out of its limits then."""
    # Here only the relay module, the voltmeter or the program is left, and the text says so
    blind = {"KR 1B-C to 1B-NO stays open", "KR 2A-C to 2A-NC stays open", "KR 3A-C to 3A-NO stays open",
             "KR 3B-C to 3B-NO stays open", "Relay 3 (permit) stays off", "The Teensy hangs, its permit is off",
             "The voltmeter H3 stays dark"}
    wrong = []
    for failure, (step, text) in all_guided().items():
        if step and text.strip() != watch.GONE and failure.text not in blind:
            if not any(r.row["id"] in named(text) and not r.good
                       for measure in (meter.cold, meter.live) for r in measure(load_rig(), failure)):
                wrong.append(f"{failure.text}: at {step!r} the program names only {sorted(named(text))}")
    assert wrong == []


class Cable(Computer):
    """The computer's end of the USB cable. At the other end sits a board that sees what the model of the rig shows, and
    that takes its permit back when it hears nothing. Its clock runs as fast as the test can."""

    model: Model
    fingerprint: int
    plan: list                      # (seconds, what happens then)
    sent: bytes                     # all that the program said
    slow = 1.0                      # how many seconds pass on the wall in one second of the board

    def __init__(self, port: str) -> None:
        self.time, self.due, self.other, self.heard = 0.0, b"", framing.Decoder(), 0.0
        self.patience = CONTROL["host_gone"]
        super().__init__()

    def now(self) -> float:
        return self.slow * self.time

    def send_back(self, message) -> None:
        self.due += framing.encode(message, 0, int(self.time * 1e6))

    def write(self, data: bytes) -> None:
        Cable.sent += data
        for p in self.other.feed(data) if self.model.m.usb else ():
            self.heard = self.time
            orders.away(self.model.m, "computer", False)
            if isinstance(p.message, msg.Hello):
                self.send_back(msg.Identity(config_hash=self.fingerprint))
                continue
            result = msg.Result.OK
            if isinstance(p.message, msg.SelectProfile) and self.model.m.mode == "FAULT":
                result = msg.Result.WRONG_STATE
            elif isinstance(p.message, msg.SelectProfile):
                self.patience = min(0.1 * p.message.silence or math.inf, CONTROL["host_gone"])
                self.model.choose("bench" if p.message.profile else "")
            elif isinstance(p.message, msg.Request) and p.message.action == msg.Action.CLEAR:
                result = msg.Result.NOT_READY if self.model.m.clear().mode == "FAULT" else msg.Result.OK
            self.send_back(msg.Ack(sequence=p.header.sequence, result=result))

    def read(self) -> bytes:
        self.time += 0.1
        while self.plan and self.time > self.plan[0][0]:
            self.plan.pop(0)[1](self.model.m)
        if self.time - self.heard > self.patience:
            orders.away(self.model.m, "computer", True)
        s = self.model.now
        if self.model.m.usb:
            status = msg.Status(state=msg.State[s.state], profile=s.state != "SETUP", bus_voltage=s.bus,
                                inputs=msg.Input.STOP_REQUESTED * s.stop | msg.Input.CONTACTOR_CLOSED * s.closed
                                | msg.Input.CONTACTOR_PERMITTED * s.permit)
            status.load_cell = (s.cell, *(math.nan,) * 3)
            status.case_temperature = s.warm
            status.slots[0].flags = msg.SlotFlag.ONLINE * s.motor
            status.faults = sum(msg.Fault[name] for name in s.faults.split(", ") if name)
            self.send_back(status)
        data, self.due = self.due, b""
        return data


ENDS = [getattr(signal, name) for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGQUIT") if hasattr(signal, name)]


@pytest.fixture
def program(monkeypatch, capsys):
    """watch.py from its start to its end, with the model of the rig at the port."""
    before = {s: signal.getsignal(s) for s in ENDS}

    def run(*words: str, failure: Failure = Failure(), fingerprint: int = msg.CONFIG_HASH, plan=()):
        Cable.model, Cable.fingerprint, Cable.plan, Cable.sent = Model(failure), fingerprint, list(plan), b""
        for name, value in (("SerialPort", Cable), ("WindowsPort", Cable), ("Person", lambda board: Cable.model)):
            monkeypatch.setattr(watch, name, value)
        monkeypatch.setattr(sys, "argv", ["watch.py", *words, "port"])
        return watch.main(), capsys.readouterr().out
    yield run
    for s, handler in before.items():
        signal.signal(s, handler)


def test_the_program_from_start_to_end(program):
    code, said = program("test")
    assert code == 0 and "All nine steps were right" in said and "taken its permit back" in said
    assert Cable.model.m.mode == "SETUP"


LOOSE = next(f for f in failures.list_of_failures(load_rig()) if f.text.startswith("The button of S0 turns"))
WELDED = next(f for f in failures.list_of_failures(load_rig()) if f.text.startswith("K1 stays closed"))


@pytest.mark.parametrize("words, given", [
    ('the step "emergency stop" is not right', {"failure": LOOSE}),
    ("THE POWER DOES NOT GO AWAY", {"failure": LOOSE}),
    ('the step "switch on" is not right', {"failure": WELDED}),
    ("The board does not talk any more", {"plan": [(1.0, lambda m: m.breaks(Failure(off=("USB",))))]}),
    ("No answer", {"failure": Failure(off=("USB",))}),
    ("flashed from another version", {"fingerprint": 1}),
])
def test_the_program_says_what_is_wrong(program, words, given):
    code, said = program("test", **given)
    assert code == 1 and words in said and "All nine" not in said


def ends(m: Machine) -> None:
    raise KeyboardInterrupt


def test_the_program_warns_while_it_watches(program):
    """Somebody has OUTPUT on before START. Later K1 welds, and the red button does not take the power any more."""
    healthy = [(2.0, lambda m: m.start()), (5.0, lambda m: m.switch(True)), (8.0, lambda m: m.press("S0")),
               (20.0, ends)]
    code, said = program("permit", plan=healthy)
    assert code == 0 and re.search(r"contactor CLOSED +permit yes +48\.0 V", said)
    assert "burns the contacts" not in said and "DOES NOT GO" not in said and Cable.model.m.mode == "SETUP"
    welds = [(2.0, lambda m: m.switch(True).start()), (5.0, lambda m: m.breaks(WELDED)), *healthy[2:]]
    code, said = program("permit", plan=welds)
    assert code == 0 and "burns the contacts" in said and "THE POWER DOES NOT GO AWAY" in said
    assert "because of CONTACTOR_STUCK" in said and "K1 may be welded: T9" in said


def test_the_program_without_24_volts(program):
    """Row 3 of F4: the strip goes off and on again. The board cannot see the contactor meanwhile. Nothing starts."""
    code, said = program("permit", plan=[
        (2.0, lambda m: m.start()), (3.0, lambda m: m.switch(True)), (5.0, lambda m: m.breaks(Failure(off=("PS2",)))),
        (9.0, lambda m: m.breaks(Failure())), (12.0, ends)])
    assert code == 0 and watch.BLIND in said and "FAULT" not in said and "DOES NOT GO" not in said
    assert re.search(r"OFF +stop no +contactor open +permit yes +0\.0 V[^\n]*\n\s*The board has taken", said)


def test_the_program_says_how_to_go_on_after_a_fault(program):
    """K1 welds while there is power, and somebody presses the red button. Then the program is started again: with the
    power still there, after OUTPUT is off, and after somebody has put in another contactor."""
    now = [(0.0, lambda m: m.select().start().switch(True)), (0.0, lambda m: m.breaks(WELDED)),
           (0.0, lambda m: m.press("S0"))]
    code, said = program("permit", plan=now)
    assert code == 1 and "stays in the state FAULT. There was still power" in said
    away = 0.0, lambda m: m.switch(False)
    code, said = program("permit", plan=[*now, away, (3.0, ends)])
    assert code == 1 and "goes on only after it has seen K1 open. Switch OUTPUT off. Start again when" in said
    code, said = program("permit", plan=[*now, away, (0.0, lambda m: m.breaks(Failure())), (3.0, ends)])
    assert code == 0 and re.search(r"OFF +stop YES +contactor open +permit yes +0\.0 V", said)
    assert 0 < said.index("K1 may be welded: T9") < said.index("clears that now") < said.index("OFF")
    later = [(t + when, act) for t, (when, act) in zip((2.0, 4.0, 5.0), now)]
    code, said = program("permit", plan=[*later, (9.0, away[1]), (12.0, ends)])
    assert code == 0 and "FAULT   stop YES  contactor CLOSED  permit no   48.0 V" in said
    assert said.count("K1 may be welded: T9") == 1 and said.count("start it again") == 1


def test_without_a_word_it_only_listens(program):
    """The board has stopped, and somebody wants to know why. Looking must not clear that, or bring the permit back."""
    stopped = [(0.0, lambda m: m.select().start().switch(True)), (0.0, lambda m: m.breaks(WELDED)),
               (0.0, lambda m: m.press("S0")), (0.0, lambda m: m.breaks(Failure()))]
    code, said = program(plan=[*stopped, (15.0, ends)])
    assert code == 0 and Cable.sent == b"" and Cable.model.m.mode == "FAULT"
    assert "FAULT   stop YES  contactor open    permit no" in said and said.count("K1 may be welded: T9") == 1
    # A program was killed. The permit that it left behind ends although somebody looks on.
    code, said = program(plan=[(0.0, lambda m: m.select().start()), (CONTROL["host_gone"] + 5.0, ends)])
    assert code == 0 and Cable.sent == b"" and not Cable.model.m.closed
    assert re.search(r"CLOSED  permit yes[^$]*open    permit no", said)


def test_the_first_line_names_the_board(program, monkeypatch):
    main, side = pty.openpty()
    assert which(os.ttyname(side)).startswith("VIRTUAL board at /dev/")
    os.close(main), os.close(side)
    assert which("/dev/ttyACM0") == "Teensy at /dev/ttyACM0"
    assert program("test")[1].startswith("Teensy at port\n")
    monkeypatch.setattr(watch, "which", lambda port: "VIRTUAL board")
    code, said = program("test")
    assert code == 0 and "It says nothing about your rig" in said and "the rig is ready" not in said


def test_it_waits_by_the_clock_of_the_board(program, monkeypatch):
    """A virtual board on a busy computer is slower than the clock on the wall. Nobody listens while a person thinks."""
    program("--help")
    monkeypatch.setattr(Cable, "slow", 5.0)
    b = watch.Board("port")
    b.begin()
    for thinks in (0.0, 20.0):
        b.port.time += thinks
        begun = b.port.time
        b.wait(3.0)
        assert 2.8 < b.port.time - begun < 3.4


@pytest.mark.parametrize("end", ENDS)
def test_no_permit_stays_behind(program, end):
    """Ctrl+C, ended from outside, or its window closed: the contactor opens. A shell starts programs in the background
    deaf to Ctrl+C, and a program that cannot be ended would keep its permit. Whoever presses it again and again must not
    end the end itself."""
    signal.signal(end, signal.SIG_IGN)
    again = [(4.0, lambda m: signal.raise_signal(end))] * 3
    code, said = program("permit", plan=[(2.0, lambda m: m.start()), *again])
    assert code == 0 and "contactor CLOSED" in said and "taken its permit back" in said
    assert Cable.model.m.mode == "SETUP" and not Cable.model.m.closed


def test_start_does_nothing_after_a_program_was_killed(program, monkeypatch):
    """It has left its profile in the board. With that the permit would come back at the first word of the next one, and
    START alone would bring the power while somebody still reads its first question."""
    answers, power = Model.sees, []

    def hasty(self, text: str) -> bool:
        if "motor plugged in" in text:
            power.append(self.m.start().closed)
        return answers(self, text)

    monkeypatch.setattr(Model, "sees", hasty)
    code, said = program("test", plan=[(0.0, lambda m: m.select())])
    assert power == [False] and code == 0 and "All nine steps were right" in said


def test_the_board_hears_from_the_program_as_long_as_it_runs(program, monkeypatch):
    """Without a sign of life the board takes its permit back. The contactor then waits for START."""
    plan = [(2.0, lambda m: m.start()), (30.0, lambda m: m.switch(True)), (60.0, ends)]
    code, said = program("permit", plan=plan)
    assert code == 0 and re.search(r"contactor CLOSED +permit yes +48\.0 V[^\n]*\n\s*The board has taken", said)
    monkeypatch.setattr(Computer, "sign_of_life", lambda self: None)
    code, said = program("permit", plan=plan)
    assert code == 0
    assert re.search(r"OFF +stop no +contactor open +permit no +0\.0 V[^\n]*\n\s*The board has taken", said)


def test_a_person_may_take_a_while(monkeypatch):
    """The program waits for Enter, and the board goes on hearing from it. After that only wait() talks."""
    heard = threading.Semaphore(0)
    ear = types.SimpleNamespace(sign_of_life=heard.release)
    others = threading.active_count()

    def slow(text: str) -> str:                             # as slow as three signs of life, on any computer
        assert all(heard.acquire(timeout=300) for _ in range(3))
        return "Y "

    monkeypatch.setattr("builtins.input", slow)
    assert watch.Person(ear).sees("Is it dark?")
    assert threading.active_count() == others


def test_the_watch_program_needs_no_packages():
    """A builder starts it before anything is installed: Python alone, without any package."""
    out = subprocess.run([sys.executable, "-I", "-S", str(ROOT / "electrical/rig/watch.py"), "--help"],
                         capture_output=True, text=True, timeout=300)
    assert out.returncode == 2 and "test of the day" in out.stdout, out.stderr


# --- the documents ---------------------------------------------------------------------------------------------------

def by_hand(path: Path) -> str:
    """A document without its generated tables, on one line per paragraph."""
    return re.sub(r"\n(?=\S)(?![-|#>\d])", " ", generate.MARK.sub("", path.read_text()))


def test_the_documents_are_up_to_date():
    for path, text in generate.documents():
        assert (ROOT / path).read_text() == text, f"{path}: run python -m electrical.rig.generate"


@pytest.mark.parametrize("name", sorted(set(generate.drawings()) - {"all-wires"}))      # that one takes eight seconds
def test_the_pictures_are_up_to_date(name):
    path = ROOT / generate.PICTURES / f"{name}.svg"
    assert path.read_text() == generate.picture(name), "run python -m electrical.rig.generate"


def test_every_picture_and_table_is_used():
    text = CHAPTER.read_text() + README.read_text()
    files = {p.name for p in (ROOT / generate.PICTURES).iterdir()}
    assert files == {f"{n}.svg" for n in generate.drawings()}
    assert [n for n in files if f"rig-wiring/{n})" not in text] == []
    assert set(tables.tables()) == {m[2] for m in generate.MARK.finditer(text)}


def test_every_wire_is_in_a_circuit_diagram():
    assert circuits.missing(load_rig()) == []


def anchors(path: Path) -> set[str]:
    """The names under which the headings of a page can be reached."""
    text = re.sub(r"^```.*?^```", "", path.read_text(), flags=re.S | re.M)
    heads = re.findall(r"^#+ (.*)$", text, re.M)
    return {re.sub(r"[^\w\- ]", "", re.sub(r"\[([^]]*)\]\([^)]*\)", r"\1", h).lower()).replace(" ", "-") for h in heads}


@pytest.mark.parametrize("path", (CHAPTER, README), ids=lambda p: p.name)
def test_every_link_leads_somewhere(path):
    wrong = []
    for link in re.findall(r"\]\(([^)\s]+)\)", path.read_text()):
        if link.startswith("https://"):
            continue
        file, _, anchor = link.partition("#")
        target = (path.parent / file).resolve() if file else path
        if not target.exists() or anchor and anchor not in anchors(target):
            wrong.append(link)
    assert wrong == []


def test_what_a_test_takes_off_is_missed_later():
    """Some rows take a wire off or a fuse out. Whoever forgets to put it back must hear of it in a later row. If not,
    0 V could stay without its joint to earth, and everything after it would pass."""
    rows, w = [r for b in meter.tests()["cold"] for r in b["rows"]], load_rig()
    missing = {(r["id"], x): Failure(cut=(x,)) for r in rows for x in r.get("without", ())}
    missing |= {(r["id"], x): Failure(blown=(x,)) for r in rows for x in r.get("pulled", ())}
    assert {104, "F1"} <= {what for _, what in missing}
    for (row, what), failure in missing.items():
        found = [x.row["id"] for x in meter.cold(w, failure) + meter.live(w, failure) if not x.good]
        assert any(TESTS.index(one) > TESTS.index(row) for one in found), f"{what} may stay off after {row}"


def test_the_red_button_is_turned_back():
    """After a row for which somebody has pressed it, the next one says so. Without the sentence a right box fails."""
    text = CHAPTER.read_text()
    rows = {r["id"]: r for kind in ("cold", "live") for b in meter.tests()[kind] for r in b["rows"]}
    for order in (TESTS, [r["id"] for r in meter.tests()["monthly"]]):
        for before, now in zip(order, order[1:]):
            if "S0" in rows[before].get("pressed", ()) and "S0" not in rows[now].get("pressed", ()):
                assert re.search(rf"^\| {now} \| \*\*Turn the red button back\.", text, re.M), f"{before}, then {now}"


def test_every_test_number_exists():
    for path in (CHAPTER, README, ROOT / "electrical/rig/watch.py", ROOT / "electrical/rig/mistakes.yaml"):
        assert named(path.read_text()) <= set(TESTS), path.name
    last = max(int(t[1:]) for t in TESTS if t[0] == "T"), max(int(t[1:]) for t in TESTS if t[0] == "V")
    assert "T1 to T{} and V1 to V{}".format(*last) in CHAPTER.read_text()
    assert "T1 to T{} and V1 to V{}".format(*last) in watch.__doc__


def test_every_wire_number_exists():
    for path in (CHAPTER, README):
        for some in re.findall(r"\b[Ww]ires? (\d{3}(?:(?:, | and | to )\d{3})*)", by_hand(path)):
            assert {int(n) for n in re.findall(r"\d+", some)} <= set(load_rig().wires), some


def test_the_program_and_the_chapter_talk_about_the_same():
    text = CHAPTER.read_text()
    heading = re.search(r'see "([^"]+)" in', watch.STUCK)[1]
    assert f"## {heading}\n" in text
    assert "All nine steps were right" in text and len(watch.STEPS) == 9
    line = watch.Seen(warm=(21.0, 21.0, 21.0, math.nan), cell=0.012).line()
    assert line in text, line


# The 12 V for the servos of head and tail, and what their converter takes from the supply at full load
SERVOS = yaml.safe_load((ROOT / "robot/expression.yaml").read_text())["power"]["rails"]["SERVO_12V"]
SERVO_AMPS = SERVOS["volts"] * SERVOS["converter_amps"] / 0.9 / sizing.SUPPLY

# Numbers in the texts that come from somewhere else. (document, words around them, what they must be)
NUMBERS = [
    (README, r"opens K1 at ([\d.]+) V", calc.BUS["trip"]),
    (README, r"before the Teensy does at ([\d.]+) V", calc.BUS["trip"]),
    (README, r"Below ([\d.]+) V the board stops it", calc.BUS["min"]),
    (README, r"lets go after ([\d.]+) s", CONTROL["drive_timeout"]),
    (README, r"\| ([\d.]+) s until the motor lets go", CONTROL["drive_timeout"]),
    (README, r"sit down for up to ([\d.]+) s", CONTROL["sit_time"]),
    (README, r"R6 and R14 divide it by ([\d.]+)\.", round(calc.ROBOT["controller"]["bus_voltage_divider"], 1)),
    (README, r"protection\*\* is set to ([\d.]+) V", sizing.OVP),
    (README, r"the rig limits it to ([\d.]+) A", sizing.LIMIT),
    (README, r"The supply can give ([\d.]+) A", check.SUPPLY_MOST),
    (README, r"after ([\d.]+) s while no motor works", watch.FORGIVEN),
    (README, r"The ([\d.]+) s are what `watch.py` asks for", watch.FORGIVEN),
    (README, r"A program that asks for nothing gets ([\d.]+) s", CONTROL["host_gone"]),
    (README, r"never above ([\d.]+) V", MOST),
    (README, r"lift the bus from 48 V to ([\d.]+) V", MOST),
    (README, r"dead, ([\d.]+) J lift the bus", round(sizing.energy_to_limit(), 1)),
    (README, r"lifts the bus by ([\d.]+) V within a millisecond", round(sizing.rise_without_clamp(100), 1)),
    (README, r"more, above ([\d.]+) rpm at full torque", round(sizing.speed_at_limit("X6", sizing.joint_limit("X6")))),
    (README, r"turn at \*\*([\d.]+) rpm\*\*", sizing.FIRST_BRAKING[1]),
    (README, r"with \*\*([\d.]+) N·m\*\*", sizing.FIRST_BRAKING[0]),
    (README, r"Always with ([\d.]+) N·m", sizing.FIRST_BRAKING[0]),
    (README, r"rises by more than ([\d.]+) V", sizing.ABOVE_REST),
    (README, r"motor turn at ([\d.]+) rpm, press", sizing.FIRST_BRAKING[1]),
    (README, r"is then still below ([\d.]+) V", MOST),
    (README, r"take about ([\d.]+) A for less than 0.1 ms", round(sizing.inrush(load_rig())[0], -1)),
    (README, r"enough for the ([\d.]+) W that an X6 gives back", round(calc.regeneration("X6")[0], -1)),
    (README, r"is over after ([\d.]+) µs", round(max(ns for _, _, ns in sizing.can_ringing()) / 1000, 2)),
    (README, r"modules need about ([\d.]+) A", round(sum(sizing.BOARD_AMPS.values()), 2)),
    (README, r"converter on such an isolator is made for ([\d.]+) A", sizing.USB_LIMIT),
    (README, r"takes ([\d.]+) A from the supply", round(SERVO_AMPS, 1)),
    (README, r"The plan has ([\d.]+) A for the neck", SERVOS["ports"]["neck"]["fuse"]),
    (README, r"for the neck and ([\d.]+) A for the tail", SERVOS["ports"]["tail"]["fuse"]),
    (CHAPTER, r"bus rises above ([\d.]+) V", calc.BUS["trip"]),
    (CHAPTER, r"hears nothing for ([\d.]+) seconds", CONTROL["drive_timeout"]),
    (CHAPTER, r"after ([\d.]+) seconds if no motor works", watch.FORGIVEN),
    (CHAPTER, r"takes its permit back ([\d.]+) seconds later", watch.FORGIVEN),
    (CHAPTER, r"current limit of \*\*([\d.]+) A\*\*", sizing.FIRST_LIMIT),
    (CHAPTER, r"of the supply to \*\*([\d.]+) A\*\*", sizing.LIMIT),
    (CHAPTER, r"over-voltage protection of \*\*([\d.]+) V\*\*", sizing.OVP),
    (CHAPTER, r"switches itself off at ([\d.]+) V", sizing.OVP),
    (CHAPTER, r"limit ([\d.]+) A, protection 52 V", sizing.LIMIT),
    (CHAPTER, r"set 48.0 V|Set ([\d.]+) V, a current limit", sizing.SUPPLY),
    (CHAPTER, r"must be marked ([\d.]+) V", 80),
    (CHAPTER, r"Put a fuse of ([\d.]+) A into F1", load_rig().devices["F1"]["amps"]),
    (CHAPTER, r"one of ([\d.]+) A into F4", load_rig().devices["F4"]["amps"]),
    (CHAPTER, r"has the CAN number ([\d.]+)", calc.ROBOT["profiles"]["bench"]["slots"][0]["node"]),
]


@pytest.mark.parametrize("path, words, value", NUMBERS, ids=lambda x: "" if isinstance(x, Path) else str(x))
def test_the_numbers_in_the_texts_are_right(path, words, value):
    found = [float(x) for x in re.findall(words, by_hand(path)) if x]
    assert found and all(x == pytest.approx(value) for x in found), (found, value)


def test_there_is_room_for_a_servo_of_head_or_tail():
    w = load_rig()
    assert min(tables.free_outlets(w, bar) for bar in ("XD0", "XD1")) >= 2
    assert all(min(tables.free_field(w, *at)) >= 100 for at in tables.ROOM.values())
    assert tables.spare_amps() > SERVO_AMPS


def test_the_board_trips_where_the_chapter_says():
    for low, high in re.findall(r"opened? between (\d+) and (\d+) V", CHAPTER.read_text()):
        assert int(low) < calc.BUS["trip"] < int(high) <= MOST


def test_the_first_braking_shows_a_dead_clamp_in_time():
    assert sizing.FIRST_BRAKING[2] == 1.25 and README.read_text().count("Each time a quarter faster") == 2
    assert sizing.ABOVE_REST > calc.CLAMP_ON[1]             # a clamp that works never rises that far
    for drive, rpm, inertia in (("X4", 20, 0.19), ("X6", 12, 0.085)):       # the formula against small steps in time
        turning, joules = rpm * math.tau / 60, 0.0
        while turning > 0.01:
            torque = sizing.STOP_DAMPING * turning
            joules += (torque * turning - calc.copper_loss(drive, torque)) * 1e-4
            turning -= (torque + sizing.DRAG[drive]) / inertia * 1e-4
        volts = math.sqrt(sizing.SUPPLY ** 2 + 2 * joules / 1e-4)
        assert sizing.stopped(drive, inertia, rpm, 20, 1e-4) == pytest.approx(volts, abs=0.05)


def test_the_firmware_does_what_the_texts_say():
    """Two rules of the firmware that robot.yaml does not hold: how hard it brakes after a stop, and how long it waits
    for the contactor."""
    source, header = (ROOT / "firmware/core" / name for name in ("src/controller.cpp", "include/trike/controller.hpp"))
    most = float(re.search(r"kBoardKdMax = ([\d.]+)F", header.read_text())[1])
    assert sizing.STOP_DAMPING == min(CONTROL["gains"]["damp"]["kd"], most)
    opens = float(re.search(r"kContactorOpens = ([\d.]+)F", source.read_text())[1])
    said = re.findall(r"([\d.]+) s after (?:a|the) stop", README.read_text())
    assert len(said) == 2 and all(float(x) == opens for x in said)
    assert opens == 2.0 and "two seconds after the stop" in CHAPTER.read_text()
    permit = float(re.search(r"kPermitOpens = ([\d.]+)F", source.read_text())[1])
    assert float(re.search(r"or ([\d.]+) s after the permit is gone", README.read_text())[1]) == permit
    # machine.py: no permit before K1 was seen open since the last one, and none for a silent computer
    assert "willing = has_opened_ && !alone_ && state_ != State::kSetup && state_ != State::kFault;" in \
        source.read_text()
    assert "if (next == State::kFault || next == State::kSetup) withdraw_permit();" in source.read_text()
    assert f"has not answered for {CONTROL['drive_stale']:g} s" in README.read_text()
    said = re.findall(r"For ([\d.]+) s nothing\. Then the board takes its permit back", README.read_text())
    assert len(said) == 1 and float(said[0]) == watch.FORGIVEN


def test_the_mechanical_half_has_the_same_sizes():
    """The picture of the table and the braking use numbers of cad/rig. They are read from the text there, because the
    program itself needs the CAD packages."""
    model, mechanics = ((ROOT / "cad/rig" / name).read_text() for name in ("model.py", "calc.py"))
    value = lambda text, name: ast.literal_eval(re.search(rf"^{name} = ([^#\n]+)", text, re.M)[1])       # noqa: E731
    assert overview.BOARD == (value(model, "BOARD"),) * 2 and overview.BUTTON == value(model, "STOP")
    assert {d: max(both) for d, both in sizing.ROTOR.items()} == value(mechanics, "ROTOR")
    assert sizing.DRAG == value(mechanics, "BACK_DRIVE")
    sheets = json.loads((ROOT / "cad/rig/constants.json").read_text())["sheet"].values()
    heaviest = max(s["added_inertia"]["disc_with_ring_and_screws"] + s["added_inertia"][f"adapter_{d}"]
                   for s in sheets for d in ("X4", "X6"))
    assert 0.95 * sizing.DISC < heaviest <= sizing.DISC
