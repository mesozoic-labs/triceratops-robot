# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tests of the plan in nine stages, in a few seconds. Run from the root of the repository:

    python -m pytest parts/test_steps.py
"""

from __future__ import annotations

import copy
import json
import math
import re
import subprocess
import sys
from collections.abc import Iterator

import pytest

from parts import build_lists as lists
from parts import steps

RATES = (3000, 4000, 6000, 100_000)             # each pays for the rig in the first month


@pytest.fixture
def plan_file(monkeypatch) -> Iterator[dict]:
    """The content of steps.yaml. A test may change it."""
    raw = copy.deepcopy(steps.data())
    monkeypatch.setattr(steps, "data", lambda: raw)
    steps.all_steps.cache_clear()
    yield raw
    steps.all_steps.cache_clear()


def line(raw: dict, step: int, words: str) -> dict:
    return next(x for payment in raw["steps"][step]["payments"] for x in payment["lines"] if words in x["text"])


# --- the plan as it is -----------------------------------------------------------------------------------------------

def test_the_page_is_up_to_date(capsys):
    assert steps.main(["--check"]) == 0, capsys.readouterr().out


def test_step_1_costs_what_the_rigs_page_says():
    """To the dollar, as a person reads it: not $2,771 here and $2,772 there."""
    rows = lists.printed(lists.STAGES["rig"]).rows
    assert [steps.whole(x) for x in steps.all_steps()[1].amount] == [
        steps.whole(x) for name, row in rows.items() if name.startswith("with ") for x in row]
    for name, exact in steps.rig_groups().items():
        assert [steps.whole(x) for x in exact] == [steps.whole(x) for x in rows[name.removeprefix("rig: ")]], name


def test_the_tables_add_up():
    """Read the page as a person does: every table has to give the sum at its end."""
    text = steps.page_text()
    for step in steps.all_steps()[1:]:
        table = text.split(f"### {step.number}. {step.name}\n\n")[1].split("\n\n")[0]
        cells = [[c.strip() for c in row.strip("|").split(" | ")][:4] for row in table.splitlines()[2:]]
        amounts = [[lists.number(c.strip("*$")) for c in row[1:]] for row in cells if not row[0].startswith("*")]
        total = [lists.number(c.strip("*$")) for c in cells[-1][1:]]
        assert cells[-1][0] == f"**Stage {step.number}**"
        for i in range(3):                                                  # each line is rounded to a dollar
            assert abs(sum(x[i] for x in amounts) - total[i]) <= len(amounts) / 2 + 1, (step.number, i)


def test_the_tables_fit_on_a_phone():
    """Five columns at most: the page is also shown on the website."""
    assert max(row.count(" | ") for row in steps.page_text().splitlines() if row.startswith("|")) <= 4


def test_other_programs_get_the_same_costs(capsys):
    assert steps.main(["--json"]) == 0
    said, page = json.loads(capsys.readouterr().out), steps.page_text()
    assert [x["number"] for x in said] == [step.number for step in steps.all_steps()]
    assert abs(said[-1]["so_far"] - sum(x["likely"] for x in said)) <= len(said)
    assert all(f"| **{steps.about(x['likely'])}**<br>" in page for x in said[1:])


def test_writing_twice_changes_nothing(monkeypatch):
    once = steps.page_text()
    monkeypatch.setattr(steps, "read", lambda path: once if path == steps.PAGE else lists.read(path))
    assert steps.page_text() == once


def test_needs_only_pyyaml():
    """The check on GitHub must never need more."""
    code = ("import sys; sys.modules.update(dict.fromkeys(['numpy', 'scipy', 'PIL', 'cadquery', 'matplotlib'])); "
            "from parts import steps; sys.exit(steps.main(['--check']))")
    done = subprocess.run([sys.executable, "-c", code], cwd=steps.ROOT, capture_output=True, text=True, check=False)
    assert done.returncode == 0, done.stdout + done.stderr


# --- the dates -------------------------------------------------------------------------------------------------------

A_DAY = 12 / 365 + 1e-6


@pytest.mark.parametrize("slower", (1, 1.25))
@pytest.mark.parametrize("hours", (6, 12, 40))
@pytest.mark.parametrize("rate", (500, 2000, 3000, 100_000))
def test_nobody_orders_too_early_or_without_money(rate, hours, slower):
    when, some = steps.plan(rate, hours, slower), list(steps.tasks())
    before = math.ceil(some[0].dollars / rate) - 1                          # months of saving before the first order
    spent = 0.0
    for x in some:
        spent += x.dollars
        assert spent <= rate * (math.floor(when[x.name].order + before + A_DAY) + 1) + 1e-6, x.name
        for name, share in x.after.items():
            assert when[x.name].order >= (when[name].done if share == 1 else when[name].begin) - 1e-6, (x.name, name)


@pytest.mark.parametrize("hours", (6, 12, 40))
def test_one_person_works_with_what_is_there(hours):
    """Nothing begins before its parcels have come, and nobody works more hours than the week has for the robot."""
    when, some = steps.plan(3000, hours), list(steps.tasks())
    for x in some:
        assert when[x.name].begin >= when[x.name].order + x.parcels - 1e-6, x.name
        by_then = sum(y.hours for y in some if when[y.name].done <= when[x.name].done)
        assert by_then <= hours * 52 / 12 * (when[x.name].done - when[some[0].name].begin + A_DAY), x.name


def test_more_money_and_more_hours_are_never_later():
    for plans in ([steps.plan(rate, 12) for rate in RATES], [steps.plan(3000, hours) for hours in (6, 8, 12, 20, 40)]):
        assert all(b[name].done <= a[name].done + A_DAY for a, b in zip(plans, plans[1:]) for name in a)


def test_a_strict_plan_waits_for_every_test():
    strict, last = steps.plan(100_000, 12, strict=True), 0.0
    for step in steps.all_steps():
        assert all(strict[x.name].order >= last - 1e-6 for x in step.payments)
        last = max([last, *(strict[x.name].done for x in steps.tasks() if x.step == step.number)])


def test_the_hours_of_the_rig_are_those_of_chapter_1():
    low, high = map(int, re.search(r"\*\*(\d+) to (\d+) h\*\*", lists.read(steps.TOOLS)).groups())
    assert low <= steps.all_steps()[1].payments[0].hours <= high


def test_shows_the_dates_for_other_money_and_hours(capsys):
    assert steps.main(["--pace", "1500", "--hours", "20"]) == 0
    assert "With $1,500<br>a month" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        steps.main(["--hours", "0"])


# --- every check finds its mistake -----------------------------------------------------------------------------------

def price_out_of_order(raw):
    line(raw, 5, "Frame of aluminium")["low"] = 5000


def price_without_source(raw):
    del line(raw, 5, "Motion sensor")["source"]


def price_without_date(raw):
    del line(raw, 5, "Motion sensor")["date"]


def moved_without_reason(raw):          # stage 9, because its price has not moved since the owner chose
    line(raw, 9, "Road case").update(likely=1400)


def reason_without_move(raw):
    raw["steps"][9]["moved"] = "no reason"


def other_name_than_the_guide(raw):
    raw["steps"][6]["name"] = "Battery"


def other_state_than_the_guide(raw):
    raw["steps"][5]["state"] = "ready"


def legs_that_cost_nothing_more(raw):
    raw["at_once"] = 9000


def one_motor_forgotten(raw):
    line(raw, 4, "Five motors").update(take={"RMD-X4-P36-36-E-L": 4}, low=1300, likely=1345, high=2000)


def rig_with_another_sum(raw):
    raw["steps"][1]["payments"][0]["shipping"] = 150


def part_that_no_list_has(raw):
    line(raw, 5, "Safety relay")["take"] = {"PNOZ-S50": 1}


def waits_for_something_later(raw):
    raw["steps"][5]["payments"][0]["after"] = {"Head": 0}


def number_gone_from_its_page(raw):
    raw["quotes"]["electrical/robot.md"] = ["151 to 280 W"]


@pytest.mark.parametrize("mistake, complaint", [
    (price_out_of_order, "low, likely and high are not in order"),
    (price_without_source, "where does the price come from"),
    (price_without_date, "needs its date"),
    (moved_without_reason, "Say why under `moved`"),
    (reason_without_move, "Take `moved` out"),
    (other_name_than_the_guide, "does not call it \"Battery\""),
    (other_state_than_the_guide, "have to be the same as in docs/guide/README.md"),
    (legs_that_cost_nothing_more, "Is `at_once` still right?"),
    (one_motor_forgotten, "the robot needs"),
    (rig_with_another_sum, "motor rig: "),
    (part_that_no_list_has, "takes PNOZ-S50, but no list"),
    (waits_for_something_later, "waits for \"Head\", which does not come before it"),
    (number_gone_from_its_page, "no longer says \"151 to 280 W\""),
])
def test_finds(plan_file, mistake, complaint, capsys):
    assert not list(steps.problems())
    mistake(plan_file)
    steps.all_steps.cache_clear()
    assert steps.main(["--check"]) == 1
    said = capsys.readouterr().out.splitlines()
    assert [x for x in said if complaint in x] == said[:-1], said           # this complaint and no other
    assert "nothing written" in said[-1]


def test_finds_an_old_page(monkeypatch, capsys):
    old = re.sub(r"\$27,\d00", "$1", lists.read(steps.PAGE))
    monkeypatch.setattr(steps, "read", lambda path: old if path == steps.PAGE else lists.read(path))
    assert steps.main(["--check"]) == 1
    assert "OUT OF DATE docs/steps.md" in capsys.readouterr().out
