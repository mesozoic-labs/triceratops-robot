# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tests of the printed circuit board TR-E-101-102. Run from the root of the repository:

    python -m pytest electrical/pcb/test_pcb.py

The checks themselves are in check.py. A check that finds nothing is worth nothing, so most tests here break something
on purpose and expect that somebody complains. Tests that need KiCad or ngspice are skipped where these are missing.
"""

import copy
import csv
import io
import re
import shutil
import sys
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
np = pytest.importorskip("numpy")
for needed in ("scipy", "PIL"):
    pytest.importorskip(needed)
from electrical import boards  # noqa: E402
from electrical.boards import Board, load_boards, types  # noqa: E402
from electrical.netlist import Wiring  # noqa: E402
from electrical.pcb import (board, catalog, check, heat, order, project, results, router, shorts,  # noqa: E402
                            simulate, tables)
from electrical.pictures import board_circuit  # noqa: E402

CONTROLLER, SUPERVISOR = "TR-E-101", "TR-E-102"


def has_kicad() -> bool:
    try:
        return bool(project.tool("kicad-cli") and project.tool("python"))
    except project.ToolError:
        return False


kicad = pytest.mark.skipif(not has_kicad(), reason="KiCad 9 is not installed")
ngspice = pytest.mark.skipif(not shutil.which("ngspice"), reason="ngspice is not installed")
compiler = pytest.mark.skipif(not any(map(shutil.which, ("g++", "clang++"))), reason="no C++ compiler is installed")


@pytest.mark.parametrize("one", [pytest.param(c, id=c.name, marks=[kicad] if c.kicad else []) for c in check.CHECKS])
def test_the_board_passes(one):
    assert one.job()[1] == []


# --- the circuit -----------------------------------------------------------------------------------------------------

def changed(number: str, change) -> Board:
    data = copy.deepcopy(yaml.safe_load(boards.SOURCE.read_text())[number])
    change(data)
    return Board(number, data)


def part(data: dict, i: str):
    return next(block["parts"][i] for block in data["blocks"] if i in block["parts"])


@pytest.mark.parametrize("number, change, words", [
    (CONTROLLER, lambda d: part(d, "R101").pop(), "R101: pins ['2'] are missing"),
    (SUPERVISOR, lambda d: part(d, "U203").update(REF="VREFF"), "net VREFF has only one end"),
    (SUPERVISOR, lambda d: d["plugs"]["J202"]["poles"].pop("HB"), "J202: 3 terminals on a plug with 4 poles"),
    (CONTROLLER, lambda d: d["about"].pop("STOP"), "`plugs` and `about` differ in ['STOP']"),
    (CONTROLLER, lambda d: d["test_points"].update(TP101="5V_OI"), "TP101: there is no net 5V_OI"),
])
def test_a_wrong_circuit_is_found(number, change, words):
    assert any(words in line for line in changed(number, change).problems())


def test_a_wrong_drawing_is_found():
    """A diode the other way round: the drawing shows the right one, so both ends must be reported."""
    def turn(data: dict) -> None:
        d = part(data, "D201")
        d["A"], d["K"] = d["K"], d["A"]
    found = board_circuit.supervisor_circuit(changed(SUPERVISOR, turn), "").problems()
    assert len(found) == 2 and all(line.startswith("D201.") for line in found), found


def test_a_wrong_pin_of_the_teensy_is_found(monkeypatch):
    robot = copy.deepcopy(check.load())
    pins = robot["controller"]["pins"]
    pins["supervisor_heartbeat"], pins["contactor_permit"] = pins["contactor_permit"], pins["supervisor_heartbeat"]
    pins["fan_pwm"], pins["something_new"] = 40, 41
    monkeypatch.setattr(check, "load", lambda: robot)
    found = "\n".join(check.robot()[1])
    for words in ("supervisor_heartbeat: lead.HB ends at pin 4", "contactor_permit: lead.PERMIT ends at pin 5",
                  "pin 40 is on the header of the free pins", "robot.yaml has a pin something_new"):
        assert words in found


# --- parts and pins ---------------------------------------------------------------------------------------------------

def test_mixed_up_pins_are_found(monkeypatch):
    """The usual mistake with a transistor: base and emitter."""
    pads = types()["MMBT3904"]["pads"]
    monkeypatch.setitem(types()["MMBT3904"], "pads", {**pads, "B": pads["E"], "E": pads["B"]})
    assert any(line.startswith("MMBT3904: parts.yaml says") for line in check.pins()[1])
    assert any("Q204.1 is on" in line for line in check.pads()[1])


@pytest.mark.parametrize("change, words", [
    ({"status": "Discontinued"}, "is Discontinued"), ({"stock": 3}, "only 3 pieces"),
    ({"number": "OTHER"}, "is OTHER, not"), ({"says": "100mW 75V 2kΩ ±1% 0603"}, "says 2kΩ, not 1k")])
def test_a_part_that_nobody_can_buy_is_found(monkeypatch, change, words):
    known = copy.deepcopy(catalog.load_catalog())
    known["parts"][types()["R-1k"]["lcsc"]] |= change
    monkeypatch.setattr(catalog, "load_catalog", lambda: known)
    assert any(line.startswith("R-1k: ") and words in line for line in check.numbers()[1])


def test_an_overloaded_part_is_found(monkeypatch):
    found = copy.deepcopy(results.load_results())
    what, _, limit = found["work"][CONTROLLER]["R101"]
    found["work"][CONTROLLER]["R101"] = [what, 0.9 * limit, limit]
    case = next(iter(found["wrong"]))
    found["wrong"][case]["ok"] = False
    monkeypatch.setattr(results, "load_results", lambda: found)
    wrong = check.ratings()[1]
    assert len(wrong) == 2 and wrong[0].startswith(f"{CONTROLLER} R101") and wrong[1].startswith(case)
    del found["wrong"][case]
    assert "not complete" in check.ratings()[1][0]


def test_two_plugs_that_fit_each_other_are_found(monkeypatch):
    plugs = load_boards()[CONTROLLER].plugs
    monkeypatch.setitem(plugs["J102"], "type", plugs["J103"]["type"])
    assert "J103 and J102 take the same plug" in check.plugs()[1]


def test_a_supply_on_a_plug_without_screws_is_found(monkeypatch):
    data = copy.deepcopy(check.load_wiring().data)
    wire = next(w for group in data["wires"].values() for w in group if "IO.IBUS" in (w["from"], w["to"]))
    wire["from"], wire["to"] = "IO.IBUS", "U4.+Vout"
    monkeypatch.setattr(check, "load_wiring", lambda: Wiring(data))
    assert any(line.startswith("J102: the wire at IBUS brings 5 V") for line in check.plugs()[1])


# --- the copper -------------------------------------------------------------------------------------------------------

def test_a_track_that_comes_too_close_is_found(monkeypatch):
    layer, width, points = next(rest for what, net, *rest in board.routes()
                                if (what, net) == ("track", "/controller/P6"))
    beside = [(x + 0.25, y + 0.25) for x, y in points]
    monkeypatch.setattr(shorts, "routes", lambda: [*board.routes(), ("track", "/controller/P4", layer, width, beside)])
    shorts.neighbors.cache_clear()
    try:
        assert any("P4 and P6 are" in line for line in check.distances()[1])
        assert any("faults have not been tried" in line for line in check.faults()[1])
    finally:
        shorts.neighbors.cache_clear()


def test_a_supply_area_inside_the_board_counts_as_a_neighbor(monkeypatch):
    """A via of K3+ beside the area of V24. If the two touched, K3 would stay on whatever the program does.

    The rules keep them 1 mm apart, and then nobody has to try them. So the test takes a weaker rule.
    """
    monkeypatch.setattr(shorts, "ROOM", 0.5)
    x, y = max(next(a["points"] for a in project.layout()["areas"] if a["net"] == "V24"))
    try:
        for more, found in ([], False), ([("via", "/supervisor/K3+", (x + 0.8, y))], True):
            monkeypatch.setattr(shorts, "routes", lambda: [*board.routes(), *more])
            shorts.neighbors.cache_clear()
            assert found == any({p.a, p.b} == {"K3+", "V24"} for p in shorts.neighbors("supervisor"))
    finally:
        shorts.neighbors.cache_clear()


def test_the_poles_of_a_plug_count_as_neighbors():
    names = {f.name for f in shorts.supervisor_faults()}
    assert {"PERMIT touches SUP", "BUS touches PERMIT", "BUS touches HB", "0V touches K3+"} <= names


@compiler
@pytest.mark.parametrize("top, way", [(4, True), (0, False)], ids=["a gap at the edge", "a wall across the board"])
def test_the_router_reports_a_net_without_a_way(top, way):
    """Two pads of net A on a board of 10 mm, and between them a wall of net B on both layers."""
    given = "\n".join(["board 10 10 0.1", "class 0.2", "class 0.2", "gap 0 0 0.2", "gap 1 0 0.2", "gap 1 1 0.2",
                       "net A 0 0 0", "net B 0 0 0", "shape 0 1 1 1 0 4 1.5 4.5 2.5 5.5",
                       "shape 0 1 1 1 0 4 7.5 4.5 8.5 5.5", f"shape 1 3 0 0 0 4 4.9 {top} 5.1 10"]) + "\n"
    if way:
        assert router.solve(given).startswith("A F.Cu 0.2 ")
    else:
        with pytest.raises(project.ToolError, match="no way"):
            router.solve(given)


def test_too_much_current_is_found():
    name, net, start, end, amps, limit = next(w for w in project.layout()["currents"] if w[0] == "red lamp")
    assert heat.solve(board.halves(net), start, end, 6 * amps)[1] > limit


def test_the_heat_agrees_with_the_usual_table():
    """IPC-2221: a track of 1 mm in 35 µm of copper gets 10 K warmer with 2.4 A."""
    step, wide = 0.1, 10                                                # mm, cells
    cover = np.zeros((4, 400, 500))
    cover[0, 195:195 + wide] = 1
    watts = np.zeros(cover.shape[1:])
    watts[195:195 + wide] = 2.4 ** 2 * heat.OHM_MM / (heat.THICK[0] * wide * step) * step / wide
    assert heat.temperature(watts, cover, step).max() == pytest.approx(10, rel=0.15)


TRACK = """
	(segment
		(start 71 50) (end 87 50) (width 0.5) (layer "B.Cu") (net 1) (uuid "00000000-0000-5000-8000-000000000000")
	)
	(segment"""


def without_heartbeat(text: str) -> str:
    """One piece of the heartbeat's track is missing."""
    net = re.search(r'\(net (\d+) "/controller/P4"\)', text)[1]
    head, *tracks = text.split("\n\t(segment")
    del tracks[next(n for n, one in enumerate(tracks) if f"(net {net})" in one)]
    return "\n\t(segment".join([head, *tracks])


@kicad
@pytest.mark.parametrize("change, words", [
    (lambda text: text.replace("\n\t(segment", TRACK, 1), "tracks_crossing|shorting_items|clearance"),
    (without_heartbeat, "unconnected_items"),
    (lambda text: re.sub(r'("Reference" )"R101"', r'\1"R999"', text, count=1), "missing_footprint|extra_footprint"),
], ids=["a track across the plug of the supply", "a piece of track missing", "a part that is not in the circuit"])
def test_kicad_finds_a_wrong_board(tmp_path, monkeypatch, change, words):
    for path in [*project.HERE.glob("*.kicad_*"), *project.HERE.glob("*-lib-table")]:
        shutil.copy(path, tmp_path)
    copied = tmp_path / project.BOARD.name
    copied.write_text(change(copied.read_text()))
    monkeypatch.setattr(check, "BOARD", copied)
    found = check.drc()[1]
    assert any(re.search(words, line) for line in found), found


# --- the simulations --------------------------------------------------------------------------------------------------

@ngspice
def test_the_guard_keeps_24_volts_from_the_teensy():
    """24 V on the terminal 5V. With a bridge across the guard the same case must fail."""
    case = simulate.Case(CONTROLLER, "5V", 24.0, works=False)
    broken = simulate.Case(CONTROLLER, "5V", 24.0, works=False, more="Rbridge n_5v n_5v_io 0.01")
    assert max(load.share for load in simulate.loads(case)) <= 1
    assert max(load.share for load in simulate.loads(broken)) > 2


@ngspice
def test_the_load_cell_amplifier_keeps_up_with_its_clock():
    """The resistors that stand 24 V slow the lines down. A bit has half a clock to come back."""
    source = (ROOT / "firmware/teensy/load_cell.cpp").read_text()
    clock = int(re.search(r"SPISettings \w+\(([\d']+)", source)[1].replace("'", ""))
    half_a_meter = (20 + 0.5 * 75) * 1e-12                              # F: chip and terminals, 75 pF for a meter
    assert simulate.echo(half_a_meter) < 0.5 / clock - 25e-9            # the Teensy wants to see it a bit earlier
    assert not simulate.echo(5 * half_a_meter) < 0.5 / clock


@ngspice
@pytest.mark.parametrize("number, resistor, tries", [(CONTROLLER, "R131", simulate.guard),
                                                     (SUPERVISOR, "R232", simulate.crowbar)])
def test_a_reference_that_takes_current_too_early_is_tried(monkeypatch, number, resistor, tries):
    """Its maker allows 0.7 mA below the threshold. With 1 kOhm that alone would open the transistor beside it."""
    weak = changed(number, lambda data: part(data, resistor).__setitem__(0, "R-1k"))
    assert not next(tries()).wrong
    monkeypatch.setattr(simulate, "load_boards", lambda: {**load_boards(), number: weak})
    assert any(moment.wrong for moment, _ in zip(tries(), range(3)))


@ngspice
def test_the_workbench_shows_what_the_table_says():
    name, case = next(iter(results.BENCH.items()))
    found, known = results.try_bench(case), results.load_results()["bench"][name]
    assert found["lamps"] == known["lamps"]
    for point, limits in known["volts"].items():
        assert found["volts"][point] == pytest.approx(limits, rel=0.02, abs=0.02), point


def test_an_open_input_is_tried_high_and_low():
    ways = [len(shorts.in_the_air(load_boards()[SUPERVISOR], shorts.Fault(broken=pin)))
            for pin in ("U201.EN12", "U202.8", "R207.1")]
    assert ways == [2, 2, 1]


def test_a_fault_that_joins_both_inputs_of_a_comparator_is_known():
    """Only its offset decides then, so the study has to try both signs."""
    board = load_boards()[SUPERVISOR]
    pairs = [("BUS", "VREF"), ("REF40", "SUP"), ("SUP", "VREF"), ("BUS", "SUP80")]
    assert all(shorts.undecided(board, shorts.Fault(p)) for p in pairs)
    assert not shorts.undecided(board, shorts.Fault(("BUS", "SUP")))


@ngspice
@pytest.mark.parametrize("fault, verdict", [
    (shorts.Fault(), "no guard is lost"), (shorts.Fault(("0V", "K2-")), "lost: precharge"),
    (shorts.Fault(("0V", "K3+")), shorts.OFF), (shorts.Fault(broken="U203.K"), "lost: over-voltage")],
    ids=["none", "K2- on 0 V", "K3+ on 0 V", "the reference comes loose while K2 is on"])
def test_the_study_of_shorts_sees_a_lost_guard(fault, verdict):
    assert shorts.supervisor_verdict(fault) == verdict


def test_a_study_of_a_board_that_does_not_work_is_refused(monkeypatch):
    """With the power off anyway, every fault would look harmless."""
    half = replace(shorts.STUDIES["supervisor"], verdict=lambda fault: shorts.OFF)
    monkeypatch.setitem(shorts.STUDIES, "supervisor", half)
    monkeypatch.setattr(shorts, "save", lambda *what: pytest.fail("it must not write anything"))
    with pytest.raises(SystemExit, match="does not work"):
        shorts.study("supervisor")


# --- the files for the maker, and the documents ----------------------------------------------------------------------

def test_every_part_is_ordered_and_placed_once():
    parts = list(csv.DictReader(io.StringIO(order.parts_list())))
    ordered = [i for row in parts for i in row["Designator"].split(",")]
    placed = [row["Designator"] for row in csv.DictReader(io.StringIO(order.placement()))]
    wanted = sorted(i for b in load_boards().values() for i in b.fitted())
    assert sorted(ordered) == sorted(placed) == wanted
    assert all(int(row["Quantity"]) == len(row["Designator"].split(",")) for row in parts)


def test_every_part_with_a_direction_can_be_ticked():
    ticked = [i for *_, some in order.ways() for i in some]
    assert sorted(ticked) == sorted(i for i in board.fitted() if order.marked(i))


def test_an_old_table_is_found(tmp_path, monkeypatch):
    old = tmp_path / "README.md"
    old.write_text(re.sub(r"\| 0V and 0V2 .*", "", tables.README.read_text()).replace("yes |", "no |", 1))
    monkeypatch.setattr(tables, "README", old)
    assert any("README.md is old" in line for line in check.documents()[1])


def test_the_price_in_the_text_is_the_one_in_the_table():
    two, five = (f"${tables.totals()[n][1]:.0f}" for n in (2, 5))
    assert f"about {two}, or {five}, see" in tables.BOARDS.read_text()


@kicad
def test_an_old_parts_list_is_found(tmp_path, monkeypatch):
    old = tmp_path / order.PARTS.name
    old.write_text(order.PARTS.read_text().replace("R101", "R100"))
    monkeypatch.setattr(order, "PARTS", old)
    assert any(line.startswith(old.name) for line in check.orders()[1])


def test_the_test_program_uses_pins_that_exist():
    program = (project.HERE / "board_test/board_test.ino").read_text()
    known = set(re.findall(r"constexpr int (\w+)", tables.pins_header()))
    assert set(re.findall(r"\bpin::(\w+)", program)) <= known


@pytest.mark.parametrize("path", [tables.README, tables.BOARDS], ids=lambda p: p.name)
def test_links_lead_somewhere(path):
    def anchors(text: str) -> set[str]:
        heads = re.findall(r"^#+ (.*)$", re.sub(r"```.*?```", "", text, flags=re.S), re.M)
        return {re.sub(r"[^\w\- ]", "", re.sub(r"\[(.*?)\]\(.*?\)", r"\1", h)).strip().lower().replace(" ", "-")
                for h in heads}
    wrong = []
    for link in re.findall(r"\]\((?!https?:)([^)\s]+)\)", path.read_text()):
        name, _, anchor = link.partition("#")
        file = (path.parent / name).resolve() if name else path
        if not file.exists() or (anchor and anchor not in anchors(file.read_text())):
            wrong.append(link)
    assert not wrong
