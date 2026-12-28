# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tests of the electrics, in less than a minute. Run from the root of the repository:

    python -m pytest electrical/test_electrical.py

The checks themselves are in check.py, stop_model.py and simulate.py. A check that finds nothing is worth nothing, so
most tests here build a wrong wiring on purpose and expect that somebody complains.
"""

import copy
import re
import shutil
import sys
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from electrical import bill, calc, check, generate, plan, simulate, stop_model, tables  # noqa: E402
from electrical.boards import load_boards  # noqa: E402
from electrical.netlist import Wiring, load_rig, load_wiring, stays  # noqa: E402
from electrical.pictures import board_circuit, box, circuit  # noqa: E402

GONE = None
DOCUMENTS = [ROOT / p for p in generate.DOCUMENTS]
# Chapters of the guide that are not written yet. A link to one of them is not an error.
LATER = {"10-order-the-leg.md", "11-build-the-leg.md", "14-what-comes-next.md"}


def rewired(*changes) -> Wiring:
    """The wiring with some wires changed: (number, "from" or "to" or another key, value), or (number, GONE)."""
    data = copy.deepcopy(load_wiring().data)
    gone = {c[0] for c in changes if c[1] is GONE}
    for group, wires in data["wires"].items():
        data["wires"][group] = [w for w in wires if w["id"] not in gone]
        for w in data["wires"][group]:
            w.update({c[1]: c[2] for c in changes if c[0] == w["id"]})
    return Wiring(data)


def changed(change: Callable[[dict], object]) -> Wiring:
    """The wiring after something else in the file was changed."""
    data = copy.deepcopy(load_wiring().data)
    change(data)
    return Wiring(data)


def hole(which: str, **new) -> Callable[[dict], object]:
    return lambda data: next(h for h in data["holes"] if h["letter"] == which).update(new)


def swapped(one: int, two: int, end: str) -> Wiring:
    """Two wires that somebody mixed up at one end."""
    ends = {i: getattr(load_wiring().wires[i], "start" if end == "from" else "end") for i in (one, two)}
    return rewired((one, end, ends[two]), (two, end, ends[one]))


# --- the wiring ------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("text", check.CHECKS)
def test_the_wiring_passes(text):
    assert check.CHECKS[text](load_wiring()) == []


@pytest.mark.parametrize("function, wiring, words", [
    ("check_terminals", rewired((131, "from", "XD1.13")), "XD1.13 does not exist"),
    ("check_terminals", rewired((138, "from", "XD1.2")), "XD1.2 has 2 wires"),
    ("check_terminals", rewired((421, GONE)), "U1.VCC has no wire"),
    ("check_pins", swapped(410, 411, "from"), "IO.HB is joined with"),
    ("check_voltages", rewired((410, "to", "XD1.5")), "60.0 V can reach IO.HB"),
    ("check_voltages", rewired((421, "from", "XV.5")), "U1.VCC is not fed with 3.3 V"),
    ("check_voltages", rewired((449, "from", "XV.5")), "U5.AVDD is not fed with 3.3 V"),
    ("check_second_skin", rewired((435, "from", "F1.2")), "carry 48 V before START"),
    ("check_second_skin", rewired((129, "from", "K1.1")), "carry 48 V before START"),
    ("check_fuses", rewired((133, "awg", 20)), "wire 133"),
    ("check_fuses", rewired((611, "awg", 18)), "wire 611"),
    ("check_drop", rewired((611, "mm", 20000)), "M7 loses"),
    ("check_ground", rewired((426, GONE)), "if wire 408 breaks, SUP.0V loses its 0 V"),
    ("check_ground", rewired((427, GONE)), "if wire 407 breaks, IO.0V loses its 0 V"),
    ("check_ground", rewired((420, "to", "FRAME.stud")), "the frame meets 0 V"),
    ("check_can", rewired((625, GONE), (626, GONE)), "does not end in 120 ohm"),
    ("check_can", swapped(621, 622, "to"), "CAN H ends up on P18.CANL"),
    ("check_can", rewired((623, "from", "P17.CANH"), (624, "from", "P17.CANL")), "branches"),
    ("check_colors", rewired((131, "color", "blue")), "wire 131 is blue"),
    ("check_colors", rewired((306, "color", "grey")), "wire 306 is grey, but should be brown"),
    ("check_colors", rewired((402, "color", "yellow")), "wire 402 is yellow, but should be orange"),
    ("check_bill", rewired((611, "mm", 20000)), "WIRE-14AWG-RED"),
    ("check_bill", rewired((205, "awg", 22)), "no roll for 22 AWG yellow"),
])
def test_a_wrong_wire_is_found(function, wiring, words):
    found = getattr(check, function)(wiring)
    assert any(words in line for line in found), found


@pytest.mark.parametrize("function, change, words", [
    ("check_places", lambda d: d["devices"]["K2"].update(box=d["devices"]["K1"]["box"]), "K1 and K2 overlap"),
    ("check_places", lambda d: d["devices"]["KS"].update(box=[8, 100, 26, 100]), "KS does not sit on a rail"),
    ("check_places", lambda d: d["devices"]["TH1"].update(place="plate"), "TH1 is on the power plate"),
    ("check_room", hole("S", at=[100, 60]), "K2 and hole S touch"),                 # the voltmeter over a contactor
    ("check_room", hole("M", at=[213, 100]), "hole L and hole M touch"),
    ("check_room", hole("F", **{"for": "X2"}), "X1 sits in a wall, but there is no hole for it"),
    ("check_room", hole("L", **{"for": "C99"}), "wire 304 leaves the box, but there is no hole for it"),
    ("check_room", hole("L", letter="K"), "are not in order"),
    ("check_room", lambda d: d["room"]["parts"].update(KS=170), "KS reaches the closed door"),
    ("check_boards", lambda d: d["devices"]["IO"]["bottom"].remove("0V_SPARE"), "differ in ['0V_SPARE']"),
    ("check_numbers", lambda d: d["devices"]["R6"].update(ohms=47000), "bus_voltage_divider"),
    ("check_can", lambda d: d["devices"]["R10"].update(ohms=60), "does not end in 120 ohm"),
])
def test_a_wrong_place_or_part_is_found(function, change, words):
    found = getattr(check, function)(changed(change))
    assert any(words in line for line in found), found


@pytest.mark.parametrize("name, value, words", [
    ("SUPPLY_LIMIT", 12.0, "a front leg with an X6 in its knee takes 13.3 A, the supply stands 12 A"),
    ("PLUG_AMPS", 10.0, "the knee of a front leg with an X6 in its knee takes 14.9 A, its plug stands 10.0 A"),
    ("BRAKE_RESISTOR", 3.0, "gives back 967 W, the clamp burns 850 W"),
])
def test_a_part_too_weak_for_a_leg_with_an_x6_is_found(monkeypatch, name, value, words):
    monkeypatch.setattr(calc, name, value)
    found = check.check_legs(load_wiring())
    assert any(words in line for line in found), found


@pytest.mark.parametrize("part, new, words", [
    ("LC1D09BD", {"quantity": 1}, "needs 2 × LC1D09BD, the bill has 1"),
    ("PT-2.5", {"quantity": 13}, "needs 14 × PT-2.5, the bill has 13"),
    ("WIRE-14AWG-BLACK", {"metres": 5.0}, "the rig and the leg needs"),
    ("WIRE-14AWG-BLACK", {"metres": 2.0}, "the leg alone needs"),
    ("LC1D09BD", {"rig": 0}, "the rig has it, but the bill takes none from there"),
])
def test_a_bill_with_too_little_is_found(monkeypatch, part, new, words):
    lines = tuple(replace(line, **new) if line.id == part else line for line in bill.load_bill())
    monkeypatch.setattr(check, "load_bill", lambda: lines)
    found = check.check_bill(load_wiring())
    assert any(words in line for line in found), found


GOOD = {"id": "NEW-PART", "quantity": 2, "text": "something", "low": 1, "price": 2, "high": 3, "basis": "estimated"}


@pytest.mark.parametrize("change, words", [
    ({"id": "LC1D09BD"}, "leave text, low, price, high, basis out here"),           # the rig's bill has this ID
    ({"rig": 1}, "cannot come from the rig"),
    ({"high": 1.5}, "are not in order"),
    ({"basis": "read"}, "needs its source"),
    ({"price": 25, "high": 30}, "must say yes, no or perhaps"),
    ({"later": "Surely"}, "must say yes, no or perhaps"),
    ({"colour": "red"}, "unknown ['colour']"),
])
def test_a_wrong_line_of_the_bill_is_refused(change, words):
    assert bill._line(GOOD, bill.rig_lines()).buy == 2
    with pytest.raises(bill.BillError, match=re.escape(words)):
        bill._line({**GOOD, **change}, bill.rig_lines())


def test_nothing_is_counted_twice_between_rig_and_leg():
    """What the leg takes from the rig is in the rig's box, and what it buys comes on top."""
    there = bill.rig_lines()
    for line in bill.load_bill():
        assert line.rig <= (there[line.id]["quantity"] if line.shared else 0)
    taken = {line.id for line in bill.load_bill() if line.rig}
    assert taken == {i for i, part in there.items() if part["again"] == "leg"}      # both bills say the same about it
    whole = bill.sums()
    assert [round(a + b, 2) for a, b in zip(whole["buy"], whole["rig"])] == list(whole["all"])


def test_a_wire_stays_only_if_it_is_the_same_in_the_rig():
    kept, rig = stays(load_wiring()), load_rig()
    assert {i: kept[i] for i in (101, 106, 138, 203, 457)} == {101: 101, 106: 106, 138: 702, 203: 720, 457: 803}
    for here, there in kept.items():
        x, y = load_wiring().wires[here], rig.wires[there]
        assert {x.start, x.end} == {y.start, y.end} and x.awg == y.awg
    assert 106 not in stays(rewired((106, "to", "K1.3")))
    assert 106 not in stays(rewired((106, "awg", 16)))
    assert 101 not in stays(rewired((101, "mm", 1600)))                             # the rig's lead is too short


@pytest.mark.parametrize("what, wiring", {
    "K5 does not hold itself": swapped(219, 228, "to"),
    "channels of a stop button crossed": swapped(303, 310, "to"),
    "K1 without the contact of the stop relay": swapped(214, 215, "from"),
    "K1 not watched by the feedback loop": swapped(316, 317, "from"),
    "feedback loop on the wrong pole": rewired((319, "from", "K5.31")),
    "stop request and feedback swapped": swapped(321, 324, "to"),
    "a way around K2": swapped(107, 115, "to"),
    "a way around the clamp": swapped(110, 115, "from"),
    "output without its fuse": swapped(131, 133, "from"),
    "short across the bus": rewired((128, "to", "C1.+")),
    "voltmeter before the contactors": rewired((138, "from", "K1.2")),
    "CAN high and low swapped in a plug": swapped(621, 622, "to"),
    "no earth on the supply": rewired((103, GONE)),
}.items(), ids=lambda x: x if isinstance(x, str) else "")
def test_the_multimeter_finds_a_mistake(what, wiring):
    """The rows of tests.yaml that a builder goes through before power."""
    assert any(" C" in line or " H" in line for line in check.check_tests(wiring)), what


@pytest.mark.parametrize("wiring", [
    swapped(213, 217, "from"),                                          # two wires from the same block
    swapped(434, 436, "to"),                                            # both comparators watch both voltages
], ids=["two wires of one block", "sense wires of input and bus"])
def test_the_multimeter_allows_what_does_no_harm(wiring):
    assert check.check_tests(wiring) == []
    for setting in stop_model.DELAY:
        for demand in stop_model.DEMANDS:
            assert stop_model.problems(stop_model.trial(setting, stop_model.NOTHING, demand, wiring), setting) == []


# --- the two boards --------------------------------------------------------------------------------------------------

def test_the_circuit_diagrams_show_the_boards():
    boards = load_boards()
    assert board_circuit.controller_circuit(boards["TR-E-101"], "").problems() == []
    assert board_circuit.supervisor_circuit(boards["TR-E-102"], "").problems() == []


def test_the_wiring_diagrams_show_every_wire_of_stop_circuit_and_48_volts():
    w = load_wiring()
    drawn = circuit.stop_circuit(w, "").drawn | circuit.main_circuit(w, "").drawn
    only_24_volts = {201, 202, 203, 207, 208, 209}
    assert {x.id for x in w.wires.values() if x.group in ("power", "control", "stop", "sense")} - drawn == only_24_volts


def test_the_drawings_keep_all_wires_away_from_the_two_that_are_live_before_start():
    """The coil of K1 and the voltmeter cannot avoid wire 101. Chapter 12 and power.md say what keeps them apart."""
    def near(one, other):                               # both consist of level and of upright pieces
        gap = lambda a, b, c, d: max(min(a, b), min(c, d)) - min(max(a, b), max(c, d))                     # noqa: E731
        return any(max(gap(a[0], b[0], c[0], d[0]), gap(a[1], b[1], c[1], d[1])) < 3
                   for a, b in zip(one, one[1:]) for c, d in zip(other, other[1:]))
    w, met = load_wiring(), set()
    for step in (s for s in w.data["steps"] if s["view"] == "plate" and 106 not in s["wires"]):
        drawn = box.BoxPicture(w, "leg", [w.wires[i] for i in step["wires"]], step["title"], untwist=True)
        met |= {i for i, way in drawn.ways.items() if any(near(way, live) for live in box.LIVE.values())}
    assert met == {138, 139, 215}


# --- the stop circuit ------------------------------------------------------------------------------------------------

SETTINGS = pytest.mark.parametrize("setting", list(stop_model.DELAY))                # 0 s on the stand, 1.5 s later


def failure(text: str, w: Wiring | None = None) -> stop_model.Failure:
    if text == "nothing broken":
        return stop_model.NOTHING
    return next(f for f in stop_model.failures(w or load_wiring()) if f.text.startswith(text))


def test_no_single_failure_disarms_a_stop_button():
    """The robot, whose circuit has the delay. generate.py --full does the stand and the other demands."""
    results = stop_model.study("robot", ("first stop button",))
    assert len(results) == 270                              # 269 failures and the healthy circuit
    wrong = {r.failure.text: p for r in results if (p := stop_model.problems(r, "robot"))}
    assert wrong == {}
    assert all(stop_model.group_of(r.failure) for r in results if r.failure != stop_model.NOTHING)


@pytest.mark.parametrize("wiring, broken, demand, setting", [
    (rewired((215, "from", "XD2.9")), "K2 1-2 never opens", "first stop button", "stand"),  # K1 always on
    (rewired((308, "to", "XS.5")), "S0 11-12 never opens", "first stop button", "stand"),   # button with one channel
    (rewired((311, "from", "XS.6")), "S1 11-12 never opens", "second stop button", "stand"),
    (rewired((112, "from", "K1.6")), "K1 stays on", "first stop button", "stand"),          # one contactor only
    (rewired((219, "to", "K2.A1"), (227, GONE), (228, GONE), (229, GONE)), "nothing broken",
     "Teensy withdraws its permit", "robot"),                                               # K5 does not hold itself
], ids=["coil on 24 V", "one channel", "second button with one channel", "one contactor", "no holding contact"])
def test_the_model_finds_a_weak_stop_circuit(wiring, broken, demand, setting):
    good = stop_model.trial(setting, failure(broken), demand)
    assert stop_model.problems(good, setting) == []
    bad = stop_model.trial(setting, failure(broken, wiring), demand, wiring)
    assert stop_model.problems(bad, setting)


@SETTINGS
def test_how_long_a_healthy_circuit_takes(setting):
    """The numbers in chapter 12, stop_circuit.md and the README of the stand."""
    for demand in stop_model.DEMANDS:
        r = stop_model.trial(setting, stop_model.NOTHING, demand)
        assert stop_model.problems(r, setting) == [] and r.seconds <= stop_model.limit(setting, demand)
        if demand.endswith("stop button"):
            low, high = {"stand": (0.02, 0.1), "robot": (1.1, 1.8)}[setting]
            assert low < r.seconds < high


@SETTINGS
@pytest.mark.parametrize("broken", ["K1 1-2 never opens", "K2 5-6 never opens", "K5 stays on"])
def test_a_stuck_contactor_blocks_the_next_start(broken, setting):
    assert not stop_model.trial(setting, failure(broken), "first stop button").starts_again
    short_cut = rewired((316, "to", "KS.S34"))                          # START without the feedback contacts
    assert stop_model.trial(setting, failure(broken), "first stop button", short_cut).starts_again


def switched_on(setting: str, broken: str | None = None) -> stop_model.Chain:
    """The adapter is in, the profile chosen, and the Teensy has had time to give its permit."""
    c = stop_model.Chain(load_wiring(), setting, stop_model.NOTHING)
    c.active = failure(broken) if broken else None
    c.run(0.5)
    return c


def running(setting: str, armed: bool) -> stop_model.Chain:
    c = switched_on(setting)
    c.start()
    if armed:
        c.arm()
    c.run(0.3)
    assert c.powered and (c.state == "ACTIVE") == armed
    return c


@SETTINGS
@pytest.mark.parametrize("broken, armed, seconds, state", [
    ("contactor feedback reads 'open'", True, 0.3, "FAULT"),        # at once, and the leg falls
    ("stop request reads 'stop'", True, 1.4, "FAULT"),              # the leg sits down first
    ("stop request reads 'stop'", False, 2.4, "FAULT"),             # CONTACTOR_STUCK
])
def test_a_wrong_signal_to_the_teensy_ends_the_power(broken, armed, seconds, state, setting):
    c = running(setting, armed)
    c.active = failure(broken)
    c.run(seconds)
    assert not c.powered and c.state == state


@SETTINGS
def test_a_feedback_that_always_reads_closed_is_found(setting):
    """At the next stop. And a Teensy that has just started gives no permit before it has seen the contactors open."""
    broken = "contactor feedback reads 'closed'"
    c = running(setting, True)
    c.active = failure(broken)
    c.run(3.0)
    assert c.powered and c.state == "ACTIVE"
    c.ask("first stop button", True)
    c.run(3.0)
    assert not c.powered and c.told_stuck
    c.clear()
    assert c.state == "FAULT"
    assert switched_on(setting).permit and not switched_on(setting, broken).permit


@SETTINGS
def test_only_start_brings_the_power_back(setting):
    """The firmware gives its permit again 0.3 s after a fault at the earliest. Even the slowest relays have let go by
    then, and the stop relay waits for START."""
    c = running(setting, True)
    c.ask("Teensy withdraws its permit", True)
    c.clear()
    c.run(5.0)
    assert not c.powered and c.permit
    c.start()
    assert c.powered


@SETTINGS
def test_nothing_starts_while_start_is_held_down(setting):
    """Part E3 of chapter 12, step 4: a button that sticks must not start anything."""
    c = switched_on(setting)
    c.pressed.add("S2")
    c.run(2.0)
    assert not c.powered and not any(c.relays[k] for k in ("K1", "K2", "K5"))
    c.pressed.discard("S2")
    c.run(1.0)
    assert c.powered and c.relays["K2"]


@pytest.mark.parametrize("setting, limit", [("stand", 0.1), ("robot", 1.8)])
def test_a_short_between_the_two_channels_is_a_stop(setting, limit):
    """Part E4 of chapter 12, row 11."""
    c = running(setting, armed=False)
    c.active = stop_model.Failure("a wire from XS.3 to XS.6", "short", joined=(("XS.3", "XS.6"),))
    c.run(limit)
    assert not c.powered
    c.active = None
    c.run(3.0)
    assert not c.powered
    c.start()
    assert c.powered


@SETTINGS
@pytest.mark.parametrize("armed", [False, True])
@pytest.mark.parametrize("seconds", [0.05, 0.1, 0.2, 0.4, 0.8, 1.2, 1.7])
def test_power_stays_off_after_a_short_dropout(seconds, armed, setting):
    """K3 drops out for a moment. In the robot the stop relay's delay may still run when it is back."""
    c = running(setting, armed)
    c.ask("resistor plate too hot", True)                               # opens the line of K3 at once
    c.run(seconds)
    c.ask("resistor plate too hot", False)
    c.run(0.1)
    assert not c.powered
    for _ in range(60):
        c.run(0.05)
        assert not c.powered
    c.clear()
    c.run(0.1)
    c.start()
    assert c.powered


@SETTINGS
def test_24_volts_that_come_back_start_nothing(setting):
    c = running(setting, False)
    c.active = stop_model.Failure("adapter pulled", "supply", stuck={"24 V": False})
    c.run(1.0)
    assert not c.powered
    c.active = None
    c.run(3.0)
    assert not c.powered


@pytest.mark.parametrize("armed", [False, True])
def test_48_volts_that_come_back(armed):
    """With working drives the Teensy goes into FAULT. Without a command to any drive the bus may fill again."""
    c = running("stand", armed)
    c.active = stop_model.Failure("supply off", "supply", stuck={"48 V": False})
    c.run(4.0)
    c.active = None
    c.run(3.0)
    assert (c.bus > 40) == (not armed)


@SETTINGS
def test_start_does_nothing_while_a_button_is_pressed(setting):
    for button in ("first stop button", "second stop button"):
        c = switched_on(setting)
        c.ask(button, True)
        c.start()
        assert not c.powered


# --- sizes -----------------------------------------------------------------------------------------------------------

def test_limits_stand_in_order():
    low, _, high = calc.trip()
    top_of_clamp = calc.BUS["full"] + calc.CLAMP_ON[1]
    limit = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    assert calc.BUS["full"] < top_of_clamp < low < high < calc.BUS["trip"] < limit
    assert top_of_clamp < calc.SUPPLY_OVP < low


def test_the_wire_model_agrees_with_a_common_table():
    """Single wires in air. The amperes are those of the much copied "chassis wiring" column (from memory)."""
    for awg, amps in {14: 32, 16: 22, 18: 16, 20: 11}.items():
        assert calc.ampacity(awg, bundled=False) == pytest.approx(amps, rel=0.15)


@pytest.mark.skipif(not shutil.which("ngspice"), reason="ngspice is not installed")
def test_a_heartbeat_that_stands_still_does_not_hold_the_relay():
    cases = [c for c in simulate.cases() if c.deck == "watchdog" and ("stuck high" in c.text or "held at" in c.text)]
    assert len(cases) == 3
    for case in cases:
        assert simulate.failures(case, simulate.run(case.deck, case.values, case.parts)) == []


# --- documents -------------------------------------------------------------------------------------------------------

def test_tables_and_pictures_are_up_to_date():
    stale = [path for path, text in generate.outputs() if (ROOT / path).read_text() != text]
    assert stale == [], "run python -m electrical.generate"
    known = {f"{name}.svg" for name in generate.names()}
    assert {p.name for p in (ROOT / generate.PICTURES).iterdir()} == known


def test_every_table_stands_in_a_document():
    used = [m[2] for path in DOCUMENTS for m in generate.MARK.finditer(path.read_text())]
    assert set(used) == set(tables.tables()) | set(tables.SLOW)
    assert len(used) == len(set(used)), "a table that stands in two places"


def test_the_guide_has_narrow_tables():
    for path in DOCUMENTS:
        for number, line in enumerate(path.read_text().splitlines(), 1):
            if path.parent.name == "guide" and line.startswith("| ---"):
                assert line.count("---") <= 5, f"line {number} of {path.name}"


def test_the_slow_tables_are_filled():
    text = (ROOT / "electrical/stop_circuit.md").read_text()
    assert all(f"| {g.text} |" in text for g in stop_model.GROUPS)
    text = (ROOT / "electrical/power.md").read_text()
    assert all(f"| {c.deck} | {c.text} |" in text for c in simulate.cases())


@pytest.mark.parametrize("path", DOCUMENTS, ids=lambda p: p.name)
def test_documents_are_tidy(path):
    text = path.read_text()
    for number, line in enumerate(text.splitlines(), 1):
        assert len(line) <= 120 or line.startswith(("|", "![", "<")), f"line {number} has {len(line)} characters"
    assert not re.search("[\u2014\u2013]", text), "a dash"
    for name in re.findall(r"<!-- table: ([\w-]+) -->\n<!-- end", text):
        pytest.fail(f"the table {name} is empty")
    for target in re.findall(r"\]\(([^)\s]+)\)", text):
        if target.startswith("http"):
            continue
        file, _, mark = target.partition("#")
        goal = (path.parent / file).resolve() if file else path
        if not goal.exists():
            assert goal.name in LATER and goal.parent == ROOT / "docs/guide", f"{target} does not exist"
        elif mark:
            heads = [re.sub(r"[^\w\s-]", "", h.lower()).strip().replace(" ", "-")
                     for h in re.findall(r"^#+ (.*)$", goal.read_text(), re.M)]
            assert mark in heads, f"{target}: no such heading"


CONTROL, LIMIT = calc.ROBOT["control"], min(d["max_voltage"] for d in calc.ROBOT["drives"].values())


@pytest.mark.parametrize("path, words", [
    ("electrical/can.md", f"over CAN at {CONTROL['can_bitrate'] / 1e6:g} Mbit/s"),
    ("electrical/power.md", f"## Never above {LIMIT:g} V"),
    ("electrical/power.md", f"the {calc.BUS['clamp']} V of `robot.yaml`"),
    ("electrical/robot.md", f"## Never above {LIMIT:g} V"),
    ("electrical/robot.md", f"A full battery stands at {calc.BUS['full']} V and the drives allow {LIMIT:g} V"),
])
def test_numbers_of_the_robot_definition_in_the_text(path, words):
    assert words in " ".join((ROOT / path).read_text().split())


def test_the_rows_of_the_tests_are_numbered():
    cold, live = plan.tests()["cold"], plan.tests()["live"]
    last = {}
    for letter, rows in {"C": cold["box"], "V": [r for s in live for r in s["rows"]], "H": cold["leg"]}.items():
        numbers = [int(r["id"][1:]) for r in rows]
        assert all(r["id"][0] == letter for r in rows)
        assert numbers == sorted(set(numbers)), "in order, no number twice"
        last[letter] = numbers[-1]
    text = (ROOT / "docs/guide/12-wire-the-leg.md").read_text()
    assert f"Rows C1 to C{last['C']}, V1 to V{last['V']} and H1 to H{last['H']}" in text
