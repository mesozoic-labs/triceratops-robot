# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tests of the order lists, in a few seconds. Run from the root of the repository:

    python -m pytest parts

The first part feeds small made-up bills to the program: it has to understand every kind of bill in this repository,
and each check has to find the mistake that it is there for. The second part looks at the real list of the motor rig.
"""

from __future__ import annotations

import csv
import io
import json
import re
from collections import Counter
from dataclasses import replace
from xml.etree import ElementTree

import pytest

from parts import build_lists as lists
from parts import pictures

RIG = lists.STAGES["rig"]
WEB = "https://www.example.com/part"


# --- made-up bills ---------------------------------------------------------------------------------------------------

@pytest.fixture
def home(tmp_path, monkeypatch):
    """An empty repository, and a function that puts a file into it. JSON is YAML as well."""
    def put(path: str, data: object) -> str:
        file = tmp_path / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(data if isinstance(data, str) else json.dumps(data), encoding="utf-8")
        return path

    monkeypatch.setattr(lists, "ROOT", tmp_path)
    return put


def offer(*parts: str, **more: object) -> dict:
    return {"parts": parts, "buy": "1 pack", "low": 1, "price": 2, "high": 4, "basis": "read", "date": "2026-12-24",
            "source": WEB, "note": ""} | more


def test_reads_mechanical_bills(home):
    """As for the rig, for the stand (some parts come from the rig) and for the head (places as a table)."""
    stage = lists.Stage(
        bill=home("bill.json", {"made": {}, "bought": {
            "SCREW": {"quantity": 6, "text": "Screw", "where": "plate 6", "again": "leg"},
            "NUT": {"quantity": 9, "text": "Nut", "where": {"foot": 4, "head": 5}, "from_rig": 7, "to_buy": 2},
            "OLD": {"quantity": 3, "text": "Comes from the rig", "from_rig": 3, "to_buy": 0},
            "NEW": {"quantity": 3, "text": "Nobody has asked for its price"}}}),
        prices=home("prices.yaml", {"screws": [offer("SCREW", pieces=100), offer("NUT", "WASHER")],
                                    "elsewhere": [{"parts": ["BOARD"], "source": "another bill"}]}))
    screw, nut, new = lists.mechanical_lines(stage)
    assert (screw.pieces, screw.needed, screw.order, screw.again) == (100, [6], "1 pack", "leg")
    assert (screw.low, screw.price, screw.high) == (1, 2, 4)
    assert (nut.ids, nut.needed, nut.where) == (["NUT", "WASHER"], [2, 0], "foot 4, head 5; ")
    assert (new.ids, new.needed, new.price) == (["NEW"], [3], None)


def test_reads_electronic_bills(home):
    """As for the rig, and as for the leg: a line without text takes it from the rig's bill, with its price."""
    part = {"id": "FUSE", "quantity": 3, "text": "Fuse", "where": "F1", "maker": "any", "part_number": "",
            "need": "10 A", "low": 1, "price": 2, "high": 4, "basis": "read", "date": "2026-12-24", "source": WEB,
            "note": "see README.md"}
    wire = part | {"id": "WIRE-SET", "quantity": 2, "metres": 7, "maker": "Maker", "part_number": "12"}
    rig = lists.Stage(electrics=home("electrical/rig/bill.yaml", {"electrics": [part, wire], "tools": [part]}))
    fuse, roll = lists.electric_lines(rig, {"WIRE-SET": 4.5})
    assert (fuse.price, fuse.pieces, fuse.needed, fuse.maker) == (6, 3, [3], "")
    assert fuse.note == "see electrical/rig/README.md"
    assert (roll.price, roll.pieces, roll.needed, roll.order) == (4, 14, [4.5], "2 × 7 m of each color")

    leg = lists.Stage(lists=("leg",), shared=rig.electrics, electrics=home("electrical/bill.yaml", {"leg": [
        {"id": "FUSE", "quantity": 5, "rig": 3, "where": "F1 to F5"},
        {"id": "WIRE-SET", "quantity": 1, "rig": 1, "where": "all comes from the rig"}]}))
    fuse, = lists.electric_lines(leg, {})
    assert (fuse.texts, fuse.pieces, fuse.price, fuse.where) == (["Fuse"], 2, 4, "F1 to F5")


def test_reads_made_parts(home):
    """Prices stand on the page of the CAD programs, as for the rig, or in the bill, as for the head."""
    part = {"name": "Plate", "material": "steel", "process": "cut", "quantity": 2, "finish": "as cut", "stock": "2 mm"}
    sawn = part | {"process": "hand"}
    stage = lists.Stage(
        bill=home("bill.json", {"made": {"TR-X-1": 2, "TR-X-2": {"quantity": 1, "usd": [3, 4, 5]}, "TR-X-3": 1}}),
        manifest=home("manifest.json", {"parts": {"TR-X-1": part, "TR-X-2": part, "TR-X-3": sawn}}),
        sums=home("README.md", "| TR-X-1 | Plate | 2 | 1,010.50 | 2,000.00 | 3,000.00 |\n"))
    first, second = lists.made_lines(stage)
    assert (first.pieces, first.low, first.price, first.high, first.shop) == (2, 1010.5, 2000, 3000, "laser")
    assert (second.needed, second.low, second.price, second.high) == ([1], 3, 4, 5)


STEP = lists.Step(5, "01", "docs/guide/05-wire-the-rig.md#step-01", "")
GOOD = lists.Line(["KBPC3510"], ["Bridge rectifier"], [1], "1", "electrics", pieces=1, low=1, price=2, high=3,
                  basis="read", date="2026-12-24", source=WEB, steps=[STEP])


@pytest.mark.parametrize("change, words", [
    ({"needed": [2]}, "1 ordered, 2 needed"),
    ({"high": 1.5}, "not in order"),
    ({"basis": "somebody said so"}, "where its price comes from"),
    ({"source": "a friend"}, "needs its link and date"),
    ({"date": ""}, "needs its link and date"),
    ({"texts": [""]}, "the bill does not know it"),
    ({"steps": []}, "no chapter uses it"),
    ({"ids": ["NOBODY-KNOWS-ME"]}, "what kind of shop"),
    ({"ids": ["KBPC3510", "KBPC3510"]}, "stands in 2 lines"),
])
def test_a_bad_line_is_found(change, words):
    assert not list(lists.check_lines([GOOD]))
    assert words in " ".join(lists.check_lines([replace(GOOD, **change)]))


# --- the motor rig ---------------------------------------------------------------------------------------------------

def test_the_lists_are_right_and_up_to_date():
    assert not lists.problems("rig") + list(lists.check_catalog())
    stale = [path for path, text in lists.files().items() if lists.read(path) != text]
    assert not stale, "run python -m parts.build_lists"


@pytest.mark.parametrize("group, name", [("made", "mechanics"), ("mechanics", "mechanics"), ("brake", "brake"),
                                         ("drives", "drives"), ("electrics", "electrics")])
def test_a_changed_price_is_found(group, name):
    order = list(lists.lines("rig"))
    i = next(i for i, x in enumerate(order) if x.group == group)
    order[i] = replace(order[i], price=order[i].price + 1)
    assert {x.split(":")[0] for x in lists.check_sums(RIG, order)} == {name, "sum"}


def test_too_much_money_is_found():
    order = [replace(x, price=2 * (x.price or 0)) for x in lists.lines("rig")]
    assert "above the limit of $3,000" in " ".join(lists.check_sums(RIG, order))


@pytest.mark.parametrize("text, words", [
    ("Take the `ISO4762-M9x99-8.8`.", "ISO4762-M9x99-8.8 is not in the list"),
    ("Take the XYZ-123.", "the type XYZ-123 is not in the list"),
])
def test_an_unknown_part_in_a_chapter_is_found(text, words, monkeypatch):
    real = lists.read
    monkeypatch.setattr(lists, "read", lambda path: real(path) + text * path.endswith("05-wire-the-rig.md"))
    assert [x.split(": ")[1] for x in lists.check_chapters(RIG, lists.lines("rig"))] == [words]


def test_what_can_wait_names_lines_of_the_list():
    assert "is not in the list" in " ".join(lists.check_ways("rig", []))


def test_chapter_4_takes_no_more_than_the_list_orders():
    """Its tables, added up. Step 0 only paints a plate. What steps 1 to 8 mount stays on the rig. Of the setups in
    steps 9 to 11 only one stands there at a time."""
    tables = re.findall(r"<!-- made by cad/rig/build\.py: parts for step (\d+) -->(.*?)<!-- end",
                        lists.read(RIG.chapters[4]), re.S)
    assert [int(step) for step, _ in tables] == list(range(12))
    stays, setup = Counter(), Counter()
    for step, table in tables[1:]:
        taken = Counter()
        for pieces, part in re.findall(r"^\| (\d+) \| `([^`]+)` \|", table, re.M):
            taken[part] += int(pieces)
        stays, setup = (stays + taken, setup) if int(step) < 9 else (stays, setup | taken)
    ordered = {x.ids[0]: x.pieces for x in lists.lines("rig") if len(x.ids) == 1 and x.pieces is not None}
    taken = stays + setup
    assert len(taken.keys() & ordered.keys()) > 20
    assert not {part: n for part, n in taken.items() if n > ordered.get(part, n)}


def test_few_shops_have_everything():
    order = [x for x in lists.lines("rig") if x.shops]
    plan = lists.parcels(order)
    assert sum(len(some) for _, some in plan) == len(order)
    assert len(plan) < len({x.shops[0] for x in order})


def test_the_table_for_a_spreadsheet_is_complete():
    head, *body = csv.reader(io.StringIO(lists.read("parts/rig.csv")))
    assert len(body) == len(lists.lines("rig")) and {len(row) for row in body} == {len(head)}
    likely = sum(float(row[head.index("likely $")] or 0) for row in body)
    assert likely == pytest.approx(lists.add(lists.lines("rig"))[1], abs=0.5)


def test_generated_text_keeps_links_in_one_piece():
    long = "word " * 22 + "[a link with some words](../docs/guide/02-order-the-rig.md) " + "word " * 30
    lines = lists.wrapped(long).split("\n")
    assert max(map(len, lines)) <= 120 and any("[a link with some words](../docs" in line for line in lines)


# --- pictures of the plates ------------------------------------------------------------------------------------------

def test_plates_are_as_large_as_the_manifest_says():
    parts = pictures.cut_parts(RIG.manifest)
    assert len(parts) == 8
    for number, part, shape in parts:
        assert shape.size == pytest.approx(part["size_mm"][:2], abs=0.05), number


def test_the_face_plate_has_its_holes():
    shape = next(shape for number, _, shape in pictures.cut_parts(RIG.manifest) if number == "TR-R-113")
    assert Counter(round(d, 1) for *_, d in shape.circles) == {3.4: 9, 4.5: 12, 5.0: 6, 8.4: 1}


def test_pictures_can_be_read():
    for path, text in pictures.files(RIG.manifest).items():
        assert ElementTree.fromstring(text).tag.endswith("svg"), path
        assert (lists.ROOT / path).read_text(encoding="utf-8") == text


# --- against the CAD programs ----------------------------------------------------------------------------------------

def test_sums_are_those_of_the_cad_programs():
    """Only where the CAD packages are installed. Elsewhere the page that these programs write has to do."""
    pytest.importorskip("cadquery")
    from cad.rig import prices
    theirs = prices.whole_rig()
    assert lists.add(lists.lines("rig")) == pytest.approx(theirs["sum"], abs=0.02)
    assert lists.printed(RIG).all_in(theirs["sum"][1]) == pytest.approx(theirs[prices.EVERYTHING][1])
