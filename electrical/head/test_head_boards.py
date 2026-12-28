# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tests of the head's two circuit boards: the checks pass, and they find mistakes that somebody could make.

    python3 -m pytest electrical/head      what needs KiCad 9 is skipped where it is missing
"""

import copy
import csv
import dataclasses
import io
import re
import shutil

import pytest

from electrical.head import bill, check, kicad_text, order, pages
from electrical.head.circuit import load
from electrical.head.kicad import NoKicad


@pytest.mark.parametrize("name", check.CHECKS)
def test_the_boards_pass(name):
    try:
        problems = check.CHECKS[name]()
    except NoKicad as missing:
        pytest.skip(str(missing))
    assert problems == []


def test_files_of_kicad_survive_reading_and_writing():
    text = kicad_text.Text('two lines\nand "quotes", a \\ and an n')
    assert kicad_text.parse(kicad_text.dump(["a", text])) == ["a", text]


def test_a_printed_word_over_the_edge_is_found(tmp_path):
    board = load()["TR-H-713"]
    for file in check.HERE.glob("*"):
        if file.is_file() and file.suffix != ".py":
            shutil.copy(file, tmp_path)
    shutil.copytree(check.HERE / "head.pretty", tmp_path / "head.pretty")
    file = tmp_path / f"{board.id}.kicad_pcb"
    file.write_text(file.read_text().replace("Labs\\nhttps", "Labs, https"))
    try:
        assert check.rules([board], tmp_path) == ["TR-H-713: silk_edge_clearance (warning), 1 of them"]
    except NoKicad as missing:
        pytest.skip(str(missing))


def changed(board: str, part: str, contact: str, net: str) -> dict:
    """The boards with one contact joined to another net."""
    boards = dict(load())
    old = boards[board].parts[part]
    new = dataclasses.replace(old, nets={**old.nets, contact: net})
    boards[board] = dataclasses.replace(boards[board], parts={**boards[board].parts, part: new})
    return boards


@pytest.mark.parametrize(("board", "part", "contact", "net", "name", "words"), [
    ("TR-H-703", "J3", "2", "SWITCHED_12V", "plugs", "J2 and J3 are alike"),
    ("TR-H-703", "J2", "2", "ON_5V", "STOP and START", "J2 does not go dark"),
    ("TR-H-703", "R9", "1", "SWITCHED_12V", "boards", "R9.1"),
    ("TR-H-713", "J2", "1", "SERVO_12V", "STOP and START", "J2 is joined to SERVO_12V past STOP"),
    ("TR-H-713", "J2", "1", "FUSED_12V", "STOP and START", "do not work as described"),
    ("TR-H-713", "K1", "11", "FUSED_12V", "STOP and START", "relay, power always closed: STOP does not cut"),
    ("TR-H-713", "R2", "2", "EYES_12V", "boards", "R2.2"),
])
def test_a_wrong_net_is_found(monkeypatch, board, part, contact, net, name, words):
    boards = changed(board, part, contact, net)
    monkeypatch.setattr(check, "load", lambda: boards)
    problems = check.boards(boards.values()) if name == "boards" else check.CHECKS[name]()
    assert any(words in problem for problem in problems), problems


def test_a_wrong_pin_in_the_firmware_is_found():
    text = (check.ROOT / "firmware/head/pico/pins.hpp").read_text()
    assert check.controller(text) == []
    wrong = check.controller(text.replace("kServoOn = 13", "kServoOn = 12"))
    assert len(wrong) == 2  # two at one pin, none at the other


def test_swapped_contacts_are_found():
    data = copy.deepcopy(check.DATA)
    data["shapes"]["PFET"]["contacts"] = {1: "G", 2: "S", 3: "D"}
    chip = data["shapes"]["HALF_DUPLEX"]["contacts"]
    chip[3], chip[6] = chip[6], chip[3]
    try:
        problems = check.symbols(data)
    except NoKicad as missing:
        pytest.skip(str(missing))
    assert sum("PFET" in p for p in problems) == 2
    assert any("HALF_DUPLEX" in p for p in problems)


def test_too_much_current_is_found(monkeypatch):
    head = copy.deepcopy(check.HEAD)
    head["lights"]["most_milliamps"] = 1200
    head["safety"]["most_amps_5v"] = 6.0
    monkeypatch.setattr(check, "HEAD", head)
    problems = check.ratings()
    assert any("F1: lights" in p for p in problems)
    assert any("U1: current out" in p for p in problems)


def test_a_converter_with_too_little_capacitance_rings():
    good = check.margin(15e-6, [(440e-6, 0.012)], 1.0)[1]
    bad = check.margin(15e-6, [(100e-6, 0.004)], 1.0)[1]
    assert good > 45 > 30 > bad


def test_no_single_broken_contact_defeats_stop():
    results = check.failures()
    assert len(results) == 12
    assert all(cuts for _, cuts, _, _ in results)
    # Power that comes back by itself needs a stuck START or a stuck relay. The first steps of the daily test show both
    back = {what: shown for what, _, stays, shown in results if not stays}
    assert set(back) == {"START always closed", "relay, power always closed", "relay, hold always closed",
                         "both contacts of the relay always closed"}
    assert set(back.values()) == {"step 1"}


def test_the_daily_test_finds_every_dangerous_wire():
    count = check.wrong_wires()
    assert sum(count.values()) == 720
    assert "dangerous and not found" not in count


def test_parts_list_and_placement_name_every_part():
    for board in load().values():
        bought = {ref for ref, part in board.parts.items() if "lcsc" in part.buy}
        rows = [line.split(",") for line in order.placement(board).splitlines()[1:]]
        assert {row[0] for row in rows} == bought
        assert all(-1 <= float(row[k]) <= board.size[k - 1] + 1 for row in rows for k in (1, 2))
        kinds = csv.DictReader(io.StringIO(order.parts_list(board)))
        listed = [ref for kind in kinds for ref in kind["Designator"].split(",")]
        assert sorted(listed) == sorted(bought)


@pytest.mark.parametrize(("cable", "wire", "contacts", "words"), [
    ("TR-H-707", 1, (3, 3), "two wires in one contact"),
    ("TR-H-701", 4, (6, 5), None),  # the port has two contacts for ON_5V, either will do
    ("TR-H-701", 0, (3, 1), "contact 3 at end 1 carries SERVO_12V, but there it is 0V_SERVO"),
    ("TR-H-701", 7, (10, 7), "contact 7 at end 2 carries SPARE_1, but there it is 0V"),
    ("TR-H-711", 8, (9, 9), "carries SPARE_1, but there it is ON_12V"),
])
def test_a_wrong_wire_in_a_cable_is_found(monkeypatch, cable, wire, contacts, words):
    cables = copy.deepcopy(bill.CABLES)
    cables[cable]["wires"][wire][:2] = contacts
    monkeypatch.setattr(bill, "CABLES", cables)
    problems = bill.problems()
    assert any(words in p for p in problems) if words else problems == []


def test_the_head_stays_light():
    """Its electrics together, without servos, displays and lenses. The rest of the reserve belongs to the skeleton."""
    assert bill.weights()["head"] < 125


def test_the_tables_in_the_documents_are_up_to_date():
    assert pages.stale() == [], "run  python3 -m electrical.head.pages"


def test_every_link_in_the_documents_leads_somewhere():
    def headings(file):
        lines = re.sub(r"```.*?```", "", file.read_text(encoding="utf-8"), flags=re.S).splitlines()
        titles = [line.lstrip("#").strip().lower() for line in lines if line.startswith("#")]
        return {re.sub(r"[^\w\- ]", "", title).replace(" ", "-") for title in titles}

    firmware = check.HERE.parents[1] / "firmware/head"
    for page in (check.HERE / "README.md", check.HERE / "INTERFACE.md", firmware / "README.md", firmware / "LINK.md"):
        text = page.read_text(encoding="utf-8")
        for link in re.findall(r"\]\(([^)\s]+)\)|^\[[^\]]+\]: (\S+)", text, flags=re.M):
            path, _, heading = "".join(link).partition("#")
            if ":" not in path:
                target = page.parent / path if path else page
                assert target.exists(), f"{page.name}: {path}"
                assert not heading or heading in headings(target), f"{page.name}: #{heading}"


def ohms_to_ground(board: str, point: str) -> float:
    """What a multimeter shows between a test point and 0 V if only the resistors conduct."""
    parts = load()[board].parts
    net = parts[point].net("1")
    volts = check.at_rest(load()[board], {"0V": 0.0, net: 1.0})
    amps = sum((1.0 - volts[other]) / check.ohms(part) for part in parts.values() if part.symbol == "Device:R"
               for other in part.nets.values() if net in part.nets.values() and other != net)
    return 1 / amps if amps > 1e-9 else float("inf")


@pytest.mark.parametrize("board, point, said", [
    ("TR-H-713", "TP4", 20), ("TR-H-703", "TP1", 57), ("TR-H-703", "TP3", 10), ("TR-H-703", "TP5", 20),
    ("TR-H-713", "TP1", None), ("TR-H-713", "TP2", None), ("TR-H-713", "TP3", None), ("TR-H-703", "TP2", None),
    ("TR-H-703", "TP4", None)])
def test_the_readme_says_what_the_multimeter_shows(board, point, said):
    rows = (check.HERE / "README.md").read_text().split("### 2. Measure")[1].split("### 3.")[0]
    row = rows.split("| Head |")[board == "TR-H-703"].split(f"{point}, ")[1].splitlines()[0]
    found = ohms_to_ground(board, point) / 1000
    assert f"{said} kΩ" in row if said else "more than 10 kΩ" in row
    assert found == pytest.approx(said, rel=0.05) if said else found > 10


def test_without_a_controller_its_sockets_have_only_two_voltages():
    head = load()["TR-H-703"]
    volts = check.at_rest(head, {"0V": 0, "SERVO_12V": 12.0, "ON_5V": 5.1, "VSYS": 4.8, "SPARE_1": 0})
    live = {(ref, contact): volts.get(net, 0) for ref in ("X1", "X2") for contact, net in head.parts[ref].nets.items()
            if net and volts.get(net, 0) > 0.3}
    # README: in the socket beside EYE RIGHT the second and the ninth contact, counted from the word USB
    assert set(live) == {("X2", "19"), ("X2", "12")}
    assert 1.9 < live["X2", "12"] < 2.3
    assert head.parts["X2"].at[1] > head.parts["X1"].at[1] and head.parts["J8"].at[1] > head.parts["X2"].at[1]


def test_the_readme_counts_the_wrong_wires_as_the_program_does():
    text = " ".join((check.HERE / "README.md").read_text().split())
    count = check.wrong_wires()
    right = count.pop("works")
    assert f"Of the {right + sum(count.values())} ways" in text
    assert f"screws {right} work" in text and f"other {sum(count.values())}." in text
