"""Tests of the electrics, in less than a minute. Run from the root of the repository:

    python -m pytest electrical/test_electrical.py

The checks themselves are in check.py, stop_model.py and simulate.py. A check that finds nothing is worth nothing, so
most tests here build a wrong wiring on purpose and expect that somebody complains.
"""

import copy
import re
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from electrical import calc, check, generate, plan, simulate, stop_model  # noqa: E402
from electrical.boards import load_boards  # noqa: E402
from electrical.netlist import Wiring, load_wiring  # noqa: E402
from electrical.pictures import board_circuit, circuit  # noqa: E402

GONE = None
DOCUMENTS = [ROOT / p for p in generate.DOCUMENTS]
# The chapters of the guide. Other people write them, so a link to one that does not exist yet is not an error.
CHAPTERS = {"README.md", "01-before-you-start.md", "02-order-the-rig.md", "03-order-made-parts.md",
            "04-build-the-rig.md", "04-build-the-bench.md", "05-wire-the-rig.md", "06-set-up-the-computer.md",
            "07-flash-the-teensy.md", "08-set-up-the-drives.md", "09-test-the-motors.md", "10-order-the-leg.md",
            "11-build-the-leg.md", "13-zero-and-test-the-leg.md", "14-what-comes-next.md"}


def rewired(*changes) -> Wiring:
    """The wiring with some wires changed: (number, "from" or "to" or another key, value), or (number, GONE)."""
    data = copy.deepcopy(load_wiring().data)
    gone = {c[0] for c in changes if c[1] is GONE}
    for group, wires in data["wires"].items():
        data["wires"][group] = [w for w in wires if w["id"] not in gone]
        for w in data["wires"][group]:
            w.update({c[1]: c[2] for c in changes if c[0] == w["id"]})
    return Wiring(data)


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
    ("check_terminals", rewired((132, "from", "XD1.2")), "XD1.2 has 2 wires"),
    ("check_terminals", rewired((421, GONE)), "U1.VCC has no wire"),
    ("check_pins", swapped(410, 411, "from"), "IO.HB is joined with"),
    ("check_voltages", rewired((410, "to", "XD1.5")), "60.0 V can reach IO.HB"),
    ("check_voltages", rewired((421, "from", "XV.5")), "U1 is not fed with 3.3 V"),
    ("check_fuses", rewired((133, "awg", 20)), "wire 133"),
    ("check_fuses", rewired((611, "awg", 18)), "wire 611"),
    ("check_drop", rewired((611, "mm", 20000)), "leg: M7 loses"),
    ("check_ground", rewired((426, GONE)), "if wire 408 breaks, SUP.0V loses its 0 V"),
    ("check_ground", rewired((427, GONE)), "if wire 407 breaks, IO.0V loses its 0 V"),
    ("check_ground", rewired((420, "to", "FRAME.stud")), "the frame meets 0 V"),
    ("check_can", rewired((625, GONE), (626, GONE)), "does not end in 120 ohm"),
    ("check_can", swapped(621, 622, "to"), "CAN H ends up on P18.CANL"),
    ("check_can", rewired((623, "from", "P17.CANH"), (624, "from", "P17.CANL")), "branches"),
    ("check_colors", rewired((131, "color", "blue")), "wire 131 is blue"),
    ("check_bill", rewired((611, "mm", 20000)), "WIRE-14AWG-RED"),
])
def test_a_wrong_wire_is_found(function, wiring, words):
    found = getattr(check, function)(wiring)
    assert any(words in line for line in found), found


def test_devices_must_fit():
    data = copy.deepcopy(load_wiring().data)
    data["devices"]["K2"]["box"] = data["devices"]["K1"]["box"]
    assert "K1 and K2 overlap" in check.check_places(Wiring(data))


@pytest.mark.parametrize("what, wiring", {
    "K5 does not hold itself": swapped(219, 228, "to"),
    "channels of the emergency stop crossed": swapped(303, 310, "to"),
    "K1 without the contact of the stop relay": swapped(214, 215, "from"),
    "K1 not watched by the feedback loop": swapped(316, 317, "from"),
    "feedback loop on the wrong pole": rewired((319, "from", "K5.31")),
    "stop request and feedback swapped": swapped(321, 324, "to"),
    "a way around K2": swapped(107, 115, "to"),
    "a way around the clamp": swapped(110, 115, "from"),
    "output without its fuse": swapped(131, 133, "from"),
    "short across the bus": rewired((128, "to", "C1.+")),
    "resistor of the lamp in the Teensy's wire": swapped(432, 438, "from"),
    "CAN high and low swapped in a plug": swapped(621, 622, "to"),
    "no earth on the supply": rewired((103, GONE)),
}.items(), ids=lambda x: x if isinstance(x, str) else "")
def test_the_multimeter_finds_a_mistake(what, wiring):
    """The rows of tests.yaml that a builder goes through before power."""
    assert any(" C" in line or " H" in line for line in check.check_tests(wiring)), what


def test_the_multimeter_allows_what_does_no_harm():
    assert check.check_tests(swapped(213, 217, "from")) == []           # two wires from the same block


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


# --- the stop circuit ------------------------------------------------------------------------------------------------

def failure(text: str, setup: str = "leg", w: Wiring | None = None) -> stop_model.Failure:
    if text == "nothing broken":
        return stop_model.NOTHING
    return next(f for f in stop_model.failures(w or load_wiring(), setup) if f.text.startswith(text))


def test_no_single_failure_disarms_the_emergency_stop():
    """The leg, whose circuit has the delay. generate.py --full does the bench and the other demands."""
    results = stop_model.study("leg", ("emergency stop",))
    assert len(results) > 270
    wrong = {r.failure.text: stop_model.problems(r, "leg") for r in results if stop_model.problems(r, "leg")}
    assert wrong == {}
    assert all(stop_model.group_of(r.failure) for r in results if r.failure != stop_model.NOTHING)


@pytest.mark.parametrize("wiring, broken, demand", [
    (rewired((215, "from", "XD2.9")), "K2 1-2 never opens", "emergency stop"),              # K1 always on
    (rewired((308, "to", "XS.5")), "S0 11-12 never opens", "emergency stop"),               # button with one channel
    (rewired((112, "from", "K1.6")), "K1 stays on", "emergency stop"),                      # one contactor only
    (rewired((219, "to", "K2.A1"), (227, GONE), (228, GONE), (229, GONE)), "nothing broken",
     "Teensy withdraws its permit"),                                                        # K5 does not hold itself
], ids=["coil on 24 V", "one channel", "one contactor", "no holding contact"])
def test_the_model_finds_a_weak_stop_circuit(wiring, broken, demand):
    good = stop_model.trial("leg", failure(broken), demand)
    assert stop_model.problems(good, "leg") == []
    bad = stop_model.trial("leg", failure(broken, w=wiring), demand, wiring)
    assert stop_model.problems(bad, "leg")


@pytest.mark.parametrize("broken", ["K1 1-2 never opens", "K2 5-6 never opens", "K5 stays on"])
def test_a_stuck_contactor_blocks_the_next_start(broken):
    assert not stop_model.trial("leg", failure(broken), "emergency stop").starts_again
    short_cut = rewired((316, "to", "KS.S34"))                          # START without the feedback contacts
    assert stop_model.trial("leg", failure(broken), "emergency stop", short_cut).starts_again


def switched_on(setup: str, broken: str | None = None) -> stop_model.Chain:
    """The adapter is in, the profile chosen, and the Teensy has had time to give its permit."""
    c = stop_model.Chain(load_wiring(), setup, stop_model.NOTHING)
    c.active = failure(broken, setup) if broken else None
    c.run(0.5)
    return c


def running(setup: str, armed: bool) -> stop_model.Chain:
    c = switched_on(setup)
    c.start()
    if armed:
        c.arm()
    c.run(0.3)
    assert c.powered and (c.state == "ACTIVE") == armed
    return c


@pytest.mark.parametrize("broken, armed, seconds, state", [
    ("contactor feedback reads 'open'", True, 0.3, "FAULT"),        # at once, and the leg falls
    ("stop request reads 'stop'", True, 1.4, "FAULT"),              # the leg sits down first
    ("stop request reads 'stop'", False, 2.4, "FAULT"),             # CONTACTOR_STUCK
])
def test_a_wrong_signal_to_the_teensy_ends_the_power(broken, armed, seconds, state):
    c = running("leg", armed)
    c.active = failure(broken)
    c.run(seconds)
    assert not c.powered and c.state == state


def test_a_feedback_that_always_reads_closed_is_found():
    """At the next stop. And a Teensy that has just started gives no permit before it has seen the contactors open."""
    broken = "contactor feedback reads 'closed'"
    c = running("leg", True)
    c.active = failure(broken)
    c.run(3.0)
    assert c.powered and c.state == "ACTIVE"
    c.ask("emergency stop", True)
    c.run(3.0)
    assert not c.powered and c.told_stuck
    c.clear()
    assert c.state == "FAULT"
    assert switched_on("leg").permit and not switched_on("leg", broken).permit


def test_only_start_brings_the_power_back():
    """The firmware gives its permit again 0.3 s after a fault at the earliest. Even the slowest relays have let go by
    then, and the stop relay waits for START."""
    c = running("leg", True)
    c.ask("Teensy withdraws its permit", True)
    c.clear()
    c.run(5.0)
    assert not c.powered and c.permit
    c.start()
    assert c.powered


@pytest.mark.parametrize("setup", ["bench", "leg"])
def test_nothing_starts_while_start_is_held_down(setup):
    """Part E3 of chapter 12, step 4: a button that sticks must not start anything."""
    c = switched_on(setup)
    c.pressed.add("S2")
    c.run(2.0)
    assert not c.powered and not any(c.relays[k] for k in ("K1", "K2", "K5"))
    c.pressed.discard("S2")
    c.run(1.0)
    assert c.powered and c.relays["K2"]


@pytest.mark.parametrize("setup, limit", [("bench", 0.1), ("leg", 1.8)])
def test_a_short_between_the_two_channels_is_a_stop(setup, limit):
    """Part E4 of chapter 12, row 11."""
    c = running(setup, armed=False)
    c.active = stop_model.Failure("a wire from XS.3 to XS.6", "short", joined=(("XS.3", "XS.6"),))
    c.run(limit)
    assert not c.powered
    c.active = None
    c.run(3.0)
    assert not c.powered
    c.start()
    assert c.powered


@pytest.mark.parametrize("armed", [False, True])
@pytest.mark.parametrize("seconds", [0.05, 0.1, 0.2, 0.4, 0.8, 1.2, 1.7])
def test_power_stays_off_after_a_short_dropout(seconds, armed):
    """K3 drops out for a moment. On the leg the stop relay's delay may still run when it is back."""
    c = running("leg", armed)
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


def test_24_volts_that_come_back_start_nothing():
    c = running("leg", False)
    c.active = stop_model.Failure("adapter pulled", "supply", stuck={"24 V": False})
    c.run(1.0)
    assert not c.powered
    c.active = None
    c.run(3.0)
    assert not c.powered


@pytest.mark.parametrize("armed", [False, True])
def test_48_volts_that_come_back(armed):
    """With working drives the Teensy goes into FAULT. Without a command to any drive the bus may fill again."""
    c = running("leg", armed)
    c.active = stop_model.Failure("supply off", "supply", stuck={"48 V": False})
    c.run(4.0)
    c.active = None
    c.run(3.0)
    assert (c.bus > 40) == (not armed)


def test_start_does_nothing_while_a_button_is_pressed():
    for button in ("emergency stop", "second switch opened"):
        c = stop_model.Chain(load_wiring(), "leg", stop_model.NOTHING)
        c.run(0.3)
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
            assert goal.name in CHAPTERS and goal.parent == ROOT / "docs/guide", f"{target} does not exist"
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
