# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The files that people read, copy and publish: the calibration template, the report, the export."""

import gzip
import re
import shlex
import shutil
import subprocess
import time
from pathlib import Path

import pytest
import yaml
from bench import Bench, Script, World

from trike_bench import cli, hold
from trike_bench import link_messages as msg
from trike_bench.board import REASONS, Trouble
from trike_bench.book import OF_THE_RIG, RESULTS, SCHEMA, Book
from trike_bench.foot import FEET, SHARE
from trike_bench.kinematics import SOLE_DROP, Leg
from trike_bench.log import Run, read
from trike_bench.person import Person
from trike_bench.report import report
from trike_bench.robot import RIG, STAND
from trike_bench.session import Session

ROOT = Path(__file__).resolve().parents[4]
TEMPLATE = ROOT / "calibration/template.yaml"


def test_the_template_is_a_calibration_file():
    book = Book.open(TEMPLATE)
    (serial, drive), = book.content["drives"].items()
    (name, joint), = book.content["joints"].items()
    assert joint["drive"] == serial and drive["for"] == name
    c = book.message(0, drive["can_id"], serial, zero=joint["zero"])
    everything = msg.SlotFlag.ZEROED | msg.SlotFlag.DIRECTION_CONFIRMED | msg.SlotFlag.TORQUE_CONFIRMED
    assert msg.SlotFlag(c.flags) & everything == everything and c.motion_kp_max == drive["motion"]["kp_max"]
    assert all(name not in gap for gap in book.missing("leg")) and len(book.missing("leg")) == 2
    assert "INVENTED" in TEMPLATE.read_text(encoding="utf-8")


@pytest.mark.parametrize("damage", ["drives:\n  A:\n    model: X4\n   name: x\n", "drives: [1, 2]\n",
                                    "drives: {A: null}\n", "who: J\xfcrgen\n"])
def test_a_damaged_calibration_file_is_named(tmp_path, damage):
    """People write their notes into it by hand."""
    path = tmp_path / "rig.yaml"
    path.write_bytes((f"schema: {SCHEMA}\n" + damage).encode("latin-1"))
    with pytest.raises(Trouble, match="rig.yaml"):
        Book.open(path)


HAND = {"      value: 1.79 ": ("      value: 1,79 ", "torque_per_amp, value: `1,79` is no number. Write a point"),
        "      value: 1.79": ("      value:", "torque_per_amp, value: there is no number behind it"),
        "value: 1.79": ("value: 17.9", "torque_per_amp, value: 17.9 cannot be right. It lies between 0.9 and 2.34"),
        "      kp_max: 500.0 ": ("      # ", "motion, kp_max: this line is missing"),
        "{value: 1, date": ("{value: 0, date", "direction: it is 1 or -1"),
        "    model: X4 ": ("    model: X5 ", "model: `X5` is neither X4 nor X6"),
        "  zero: 0.012": ("  zero: 12", "load_cell, zero: 12 cannot be right"),
        "    zero: 0.7312": ("    zero: 0,7312", "joint rl_pitch, zero: `0,7312` is no number")}


@pytest.mark.parametrize("right", HAND)
def test_a_typing_error_is_named_with_its_line(tmp_path, right):
    """It gave `TypeError: must be real number, not str`, and "18 for 1.8" came back from the board as BAD_ARGUMENT."""
    wrong, said = HAND[right]
    text = TEMPLATE.read_text(encoding="utf-8")
    assert right in text
    path = tmp_path / "rig.yaml"
    path.write_text(text.replace(right, wrong, 1), encoding="utf-8")
    with pytest.raises(Trouble) as problem:
        Book.open(path)
    assert said in str(problem.value) and str(path) in str(problem.value) and "template.yaml" in str(problem.value)


@pytest.mark.parametrize(("part", "name", "found", "changed"), [
    ("torque_per_amp", "value", {"value": 1.209}, 1.902), ("direction", "value", {"value": 1}, -1),
    ("rotor_inertia", "value", {"rotor": 0.0106}, 0.106), ("hold", "low", {"worst_low": 7.1, "low": 7.4}, 7.4)])
def test_a_number_that_somebody_has_changed(tmp_path, part, name, found, changed):
    """1.902 for 1.209 lies in the range, and so does a direction turned around: that one would drive a leg into its
    stop. The run that the number names knows better."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    run = tmp_path / "runs/2027-01-02_090000_run"
    run.mkdir(parents=True)
    (run / "result.yaml").write_text(yaml.safe_dump(found), encoding="utf-8")
    right, book = next(iter(found.values())), bench.book
    entry = book.content["drives"]["V1"].setdefault(part, {"value": right, "for_good": 8.0})
    entry |= {name: changed, "run": run.name}
    book.save()
    with pytest.raises(Trouble, match=rf"motor V1, {part}, {name}: {changed:g}\. .*has found {right:g}") as problem:
        bench.run("gear", bench="arm")
    assert str(problem.value).endswith(f"python -m trike_bench analyze {run} --keep")       # right for both causes
    assert bench.world.now() == 0.0                                 # the board was not even asked
    entry[name] = right
    book.save()
    bench.book.same_as_recorded([tmp_path / "runs"])


def test_an_old_run_worked_out_again(tmp_path):
    """It keeps its own day, and it does not push a newer result out of the file."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    book, old, new = bench.book, "2026-01-05_100000_torque-constant", "2026-03-01_100000_torque-constant"
    book.note("V1", "torque_per_amp", {"value": 1.76}, tmp_path / old)
    assert book.drive("V1")["torque_per_amp"] == {"value": 1.76, "date": "2026-01-05", "run": old}
    book.note("V1", "torque_per_amp", {"value": 1.8}, tmp_path / new)
    with pytest.raises(Trouble, match=f"has a newer result for this, from {new}. The one of {old} does not"):
        book.note("V1", "torque_per_amp", {"value": 1.76}, tmp_path / old)
    book.note("V1", "torque_per_amp", {"value": 1.79}, tmp_path / new)          # the same one, by a better program
    assert book.drive("V1")["torque_per_amp"]["value"] == 1.79


# --- what may write into the file, and what goes wrong and stays there -------------------------------------------------

def a_run(bench, name: str, **about) -> Path:
    """The folder of a run, with nothing in it but its run.yaml."""
    folder = bench.folder / "runs" / name
    folder.mkdir(parents=True, exist_ok=True)
    about = {"command": name.split("_")[-1], "made_on": bench.book.marks()[0], "ended": "complete",
             "drive": {"serial": "V1", "version": 2026010101}} | about
    (folder / "run.yaml").write_text(yaml.safe_dump(about), encoding="utf-8")
    return folder


def test_an_old_run_does_not_bring_back_what_a_newer_one_has_taken(tmp_path):
    """`analyze --keep` with Monday's good run of a motor that did not let go on Tuesday gave it its full torque back."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    book, monday = bench.book, a_run(bench, "2026-01-05_100000_first-motion")
    tuesday = "2026-01-06_100000_first-motion"
    book.take_back("V1", ["first_motion"], tuesday)
    with pytest.raises(Trouble, match=f"{tuesday} has taken back what was known about this. The older {monday.name}"):
        book.note("V1", "first_motion", {"ms": 50}, monday)
    book.trouble("first-motion", "it went on turning when the board fell silent", tuesday, "V1")
    with pytest.raises(Trouble, match=f"A trouble is still open, from {tuesday}"):          # nor anything else of Monday
        book.note("V1", "direction", {"value": -1}, a_run(bench, "2026-01-05_110000_direction"))
    wednesday = a_run(bench, "2026-01-07_100000_first-motion")          # good, and nobody has said what was changed
    with pytest.raises(Trouble, match=f"A trouble is still open, from {tuesday}"):
        book.note("V1", "first_motion", {"ms": 50}, wednesday)
    assert "first_motion" not in Book.open(bench.path).drive("V1")
    answered = a_run(bench, wednesday.name, changed={tuesday: "a new plug"})
    assert not book.settle({"command": "first-motion", "drive": {"serial": "V1"}, "changed": {tuesday: "a new plug"}},
                           answered.name)
    book.note("V1", "first_motion", {"ms": 50}, answered)
    book.save()
    known = Book.open(bench.path).drive("V1")
    assert known["first_motion"]["run"] == answered.name and "taken_back" not in known
    assert known["troubles"] == [{"test": "first-motion", "said": "it went on turning when the board fell silent",
                                  "date": "2026-01-06", "run": tuesday, "changed": "a new plug", "closed": answered.name}]


def test_another_program_inside_the_motor_makes_its_old_runs_worthless(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("torque_per_amp")
    book = bench.book
    book.drive("V1")["version"] = 2026050101
    with pytest.raises(Trouble, match="the program inside the motor was of 2026010101, now it is of 2026050101"):
        book.note("V1", "direction", {"value": 1}, a_run(bench, "2026-01-05_100000_direction"))


@pytest.mark.parametrize(("what", "values", "near", "far", "words"), [
    ("torque_per_amp", {"value": 1.8, "error": 0.03}, 1.85, 1.9, "N·m for each ampere"),
    ("rotor_inertia", {"value": 0.0106, "error": 0.0005}, 0.0115, 0.0118, "kg·m²"),
    ("load_cell", {"newton_per_mV_per_V": 245.2, "zero": 0.0}, 249.0, 235.8, "N for each mV/V")])
def test_two_results_that_contradict_each_other(tmp_path, what, values, near, far, words):
    """Neither of them is believed more than the other, until somebody has said what was changed in between."""
    bench = Bench(tmp_path, 1)
    bench.know("direction")
    book, serial, name = bench.book, "" if what == "load_cell" else "V1", next(iter(values))
    place = book.drive("V1") if serial else book.content
    command = (RESULTS | OF_THE_RIG)[what]
    place.pop(what, None)
    first, second, third = (a_run(bench, f"2026-01-0{day}_100000_{command}") for day in (5, 6, 7))
    book.note(serial, what, values, first)
    book.note(serial, what, values | {name: near}, second)          # their errors reach each other
    book.note(serial, what, values, second)
    with pytest.raises(Trouble, match=f"THIS CONTRADICTS WHAT IS KNOWN: {values[name]:.4g} on 2026-01-06 and {far:.4g} now"
                                      f" {re.escape(words)}.*keeps the old number"):
        book.note(serial, what, values | {name: far}, third)
    assert place[what][name] == values[name]
    (trouble,) = Book.open(bench.path).troubles(serial, still_open=True)
    assert trouble["test"] == command and "contradict each other" in trouble["said"]
    fourth = a_run(bench, f"2026-01-08_100000_{command}", changed={third.name: "another scale"})
    book.settle({"command": command, "drive": {"serial": "V1"}, "changed": {third.name: "another scale"}}, fourth.name)
    book.note(serial, what, values | {name: far}, fourth)
    assert place[what][name] == far


def test_an_older_zero_of_the_load_cell_does_not_replace_a_newer_one(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know()
    book = bench.book
    old, new = (Run(a_run(bench, f"2026-01-0{day}_100000_load-cell"), {}, {}, [], {}) for day in (5, 8))
    cli.keep_cell(book, new, {"moved_N": 0.0, "zero": 0.01})
    with pytest.raises(Trouble, match="has a newer zero, from 2026-01-08_100000_load-cell"):
        cli.keep_cell(book, old, {"moved_N": 0.0, "zero": 0.02})
    cli.keep_cell(book, old, {"newton_per_mV_per_V": 245.0, "zero": 0.02})      # its weights count, its zero does not
    cell = book.content["load_cell"]
    assert (cell["newton_per_mV_per_V"], cell["zero"], cell["calibrated_zero"]) == (245.0, 0.01, 0.02)
    assert (cell["run"], cell["zero_run"]) == (old.folder.name, new.folder.name)


@pytest.mark.parametrize("damage", ["troubles: [1]", "troubles: {test: x}", "troubles: [{test: x}]", "taken_back: [x]"])
def test_a_damaged_list_of_troubles_is_named(tmp_path, damage):
    path = tmp_path / "rig.yaml"
    path.write_text(f"schema: {SCHEMA}\ndrives: {{}}\n{damage}\n", encoding="utf-8")
    with pytest.raises(Trouble, match="`troubles` or `taken_back` does not look as in calibration/template.yaml"):
        Book.open(path)


def test_who_asks_for_an_earlier_result_names_the_last_one(tmp_path):
    """Somebody has done `scaling`, and `hold` says "do scaling first"."""
    bench = Bench(tmp_path, 1)
    bench.know("direction")
    place = tmp_path / "runs/2026-12-20_221500_scaling"
    place.mkdir(parents=True)
    about = {"command": "scaling", "made_on": bench.book.marks()[0], "drive": {"serial": "V1"}, "ended": "complete"}
    (place / "run.yaml").write_text(yaml.safe_dump(about), encoding="utf-8")
    (place / "result.yaml").write_text(yaml.safe_dump({"good": False, "why": ["kd_max fits no reading"]}), "utf-8")
    with pytest.raises(Trouble) as problem:
        bench.run("hold", bench="arm")
    said = str(problem.value)
    assert "`scaling` was taken on 2026-12-20 at 22:15 and not accepted, because kd_max fits no reading." in said
    assert "`torque-constant` has not been done yet" in said and "`direction`" not in said


def test_a_computer_that_does_not_know_the_day(tmp_path):
    """Its new runs would lie before the old ones, and the old ones would count."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    book = bench.book
    book.content["drives"]["V1"]["direction"]["date"] = "2999-01-01"
    book.save()
    with pytest.raises(Trouble, match="Set the clock"):
        bench.run("direction", answers={"did it turn": "a"})


# --- whose numbers are these? -----------------------------------------------------------------------------------------

def test_somebody_elses_file_is_asked_for_by_name_and_date(tmp_path):
    """It came with a download or from a friend. Its load cell, its first braking and its directions are not ours."""
    bench = Bench(tmp_path, 1)
    bench.know("torque_per_amp", "motion")
    book = bench.book
    book.content |= {"made_on": "c11111111", "who": "Anna", "load_cell": {
        "newton_per_mV_per_V": 250.0, "zero": 0.03, "date": "2026-11-02"}}
    book.save()
    with pytest.raises(Trouble, match="could break yours.*export TRIKE_ROBOT=NAME"):
        bench.run("direction", answers={"was not made on this computer": "n"})
    assert all(words in bench.person.text for words in (str(bench.path), "2026-11-02", "Anna", "V1"))
    assert not (tmp_path / "runs").exists() and bench.world.now() == 0.0        # the board was not even asked
    bench.run("direction", answers={"was not made on this computer": "y", "did it turn": "a"})
    bench.run("direction", answers={"did it turn": "a"})
    assert "was not made on this computer" not in bench.person.text             # once is enough


def test_the_first_braking_of_another_rig_does_not_count(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    mine = bench.book.marks()[0]

    def braking(made_on: str, button: bool) -> None:
        place = tmp_path / f"runs/2026-11-02_10{button:d}000_first-braking"
        place.mkdir(parents=True, exist_ok=True)
        about = {"command": "first-braking", "setup": "B", "date": "2026-11-02T10:00:00", "ended": "complete", "drive": {
            "serial": "V1"}, "settings": {"button": button}, "made_on": made_on}
        (place / "run.yaml").write_text(yaml.safe_dump(about), encoding="utf-8")
        (place / "result.yaml").write_text("{good: true, setup: B, clamp: works}\n", encoding="utf-8")

    for owners, says in ((("c11111111", "c11111111"), "first-braking. This"), ((mine, "c11111111"), "--button. This")):
        for button, made_on in enumerate(owners):
            braking(made_on, bool(button))
        with pytest.raises(Trouble, match=f"First the first braking with the disc and this motor.*{says}"):
            bench.run("inertia", bench="disc", answers={"How does the rig stand": "B"})
    braking(mine, True)
    with pytest.raises(Trouble, match="Nothing has moved"):                     # our own two are enough to go on
        bench.run("inertia", bench="disc", answers={"How does the rig stand": "B", "Type yes": "no", "steel disc": "3.8",
                                                    "mm is it wide": "320", "hole in its middle": "8",
                                                    "mm is it thick": "6"})


def test_a_leg_takes_its_motors_from_the_file_that_the_person_names(tmp_path):
    def rig(name, value, date, **more):
        book = Book.open(tmp_path / f"{name}.yaml")
        book.content["drives"]["V8"] = {"model": "X4", "seen": date, "torque_per_amp": {"value": value, "date": date}}
        book.content |= more
        book.save()

    rig("my-rig", 1.8, "2026-12-01")
    rig("somebody", 1.27, "2026-12-20", made_on="c11111111", who="Anna")
    leg = Book.open(tmp_path / "leg.yaml")
    assert "my-rig.yaml" in leg.take("V8")[0] and leg.content["drives"]["V8"]["torque_per_amp"]["value"] == 1.8
    for answer, whose, value in (("", "", 1.8), ("somebody", "y", 1.27)):
        leg = Book.open(tmp_path / "leg.yaml")
        person = Script({"results of your motor rig": answer, "Did you make it": whose})
        leg.ask_source(person)
        leg.take("V8")
        assert leg.content["motors_from"] == (answer or "my-rig")
        assert leg.content["drives"]["V8"]["torque_per_amp"]["value"] == value
        assert ("Its last entry is of 2026-12-20, by: Anna" in person.text) == bool(whose)
    assert "somebody: motors V8; last entry of 2026-12-20. It was not made on this computer" in person.text


def test_what_the_rig_takes_back_does_not_count_in_the_leg(tmp_path):
    """The leg kept the full limits of a motor that had not let go on the rig."""
    rig = Book.open(tmp_path / "rig.yaml")
    template = next(iter(Book.open(TEMPLATE).content["drives"].values()))
    rig.content["drives"]["V8"] = {"model": "X4", "seen": "2026-12-01"} | {
        what: template[what] | {"date": "2026-12-01"} for what in ("first_motion", "direction", "torque_per_amp", "motion")}
    rig.save()
    leg = Book.open(tmp_path / "leg.yaml")
    leg.take("V8")
    leg.save()
    assert "first_motion" in leg.drive("V8") and not leg.troubles("V8")
    run = "2026-12-03_100000_first-motion"
    rig.take_back("V8", ["first_motion"], run)
    rig.trouble("first-motion", "it went on turning when the board fell silent", run, "V8")
    said = " ".join(leg.take("V8"))
    assert "has taken back what `first-motion` once found out about motor V8" in said
    assert f"Motor V8 has an open trouble, from {run}" in said
    assert "first_motion" not in leg.drive("V8") and leg.drive("V8")["taken_back"] == {"first_motion": run}
    assert not msg.SlotFlag(leg.message(0, 8, "V8", zero=0.0).flags) & msg.SlotFlag.TORQUE_CONFIRMED
    for name, node, _ in msg.PROFILES["leg"][1]:
        leg.content["joints"][name] = {"drive": "V8", "can_id": node, "zero": 0.0}
    assert any("has an open trouble" in gap and "python -m trike_bench first-motion" in gap for gap in leg.missing("leg"))


def test_a_typing_error_in_another_file(tmp_path):
    """It stops only the program that needs that file. The others go on, and a person hears of it."""
    rig = Book.open(tmp_path / "my-rig.yaml")
    rig.content["drives"]["V8"] = {"model": "X4", "torque_per_amp": {"value": 1.8, "date": "2026-12-01"}}
    rig.save()
    (tmp_path / "old-rig.yaml").write_text("drives:\n  V7: {model: X4\n", encoding="utf-8")
    leg, person = Book.open(tmp_path / "leg.yaml"), Script({"results of your motor rig": ""})
    leg.ask_source(person)
    assert "old-rig.yaml" in person.text and "nothing of that file counts here" in person.text
    assert leg.content["motors_from"] == "my-rig" and leg.take("V8")
    leg.content["motors_from"] = "old-rig"
    with pytest.raises(Trouble, match="old-rig.yaml"):
        leg.others()


@pytest.fixture
def home(tmp_path, monkeypatch):
    """A folder with one rig that has measured something, in the opinion of its own files on a real motor."""
    bench = Bench(tmp_path, 1)
    bench.know()
    bench.run("direction", answers={"did it turn": "a"})
    monkeypatch.setenv("TRIKE_HOME", str(tmp_path))
    book = bench.book
    book.content |= {"synthetic": False, "who": "Kim"}
    book.path = tmp_path / "calibration/rig.yaml"
    book.save()
    (tmp_path / "bench_data").mkdir()
    (tmp_path / "runs").rename(tmp_path / "bench_data/rig")
    for path in (tmp_path / "bench_data/rig").glob("*/run.yaml"):
        path.write_text(path.read_text("utf-8").replace("synthetic: true", "synthetic: false"), encoding="utf-8")
    return tmp_path


def test_share(home, capsys):
    before = {p: p.read_bytes() for p in home.rglob("*") if p.is_file()}
    assert cli.main(["share", "--robot", "rig"]) == 1 and "Everybody's rig may be called 'rig'" in capsys.readouterr().out
    assert cli.main(["share", "--robot", "rig", "--as", "rig-blue"]) == 0
    said = capsys.readouterr().out
    assert "1 new recordings" in said and "the name 'Kim'" in said and "pull request" in said and "ZIP" in said
    assert all(p.read_bytes() == content for p, content in before.items())      # nothing is taken away
    place = home / "measurements/rig-blue"
    assert (place / "report.md").exists() and Book.open(place / "rig-blue.yaml").content["robot"] == "rig-blue"
    (run,) = (p for p in place.iterdir() if p.is_dir())
    assert not (run / "samples.csv").exists() and "robot: rig-blue" in (run / "run.yaml").read_text("utf-8")
    (mine,) = (home / "bench_data/rig").glob("*direction")
    assert read(run)["t_us"].tolist() == read(mine)["t_us"].tolist()
    assert cli.main(["analyze", str(run)]) == 0                                 # whoever gets it can work with it
    assert "`rig-blue.yaml`" in (place / "report.md").read_text("utf-8")        # not the file that only we have
    # Later more of the same rig, and a note about the first run. What lies there stays
    shutil.copytree(mine, mine.with_name(mine.name + "x"))
    about = (mine / "run.yaml").read_text("utf-8")
    (mine / "run.yaml").write_text(re.sub("(?m)^note: .*$", "note: the table stood on felt", about), encoding="utf-8")
    capsys.readouterr()
    assert cli.main(["share", "--robot", "rig", "--as", "rig-blue"]) == 0 and "1 new recordings" in capsys.readouterr().out
    text = (run / "run.yaml").read_text("utf-8")
    assert "note: the table stood on felt" in text and "robot: rig-blue" in text


@pytest.mark.parametrize("piece", ["samples.csv", "events.csv"])
def test_a_recording_that_is_not_complete(home, capsys, piece):
    (run,) = (home / "bench_data/rig").glob("*direction")
    (run / piece).unlink()
    assert cli.main(["analyze", str(run), "--keep"]) == 1
    said = capsys.readouterr().out
    assert f"{piece} is missing in {run}" in said and "nothing was kept" in said and "Errno" not in said


def test_share_refuses(home, capsys):
    taken = home / "measurements/rig-red"
    taken.mkdir(parents=True)
    (taken / "rig-red.yaml").write_text("made_on: c11111111\n", encoding="utf-8")
    assert cli.main(["share", "--robot", "rig", "--as", "rig-red"]) == 1
    assert "somebody else" in capsys.readouterr().out
    book = Book.open(home / "calibration/rig.yaml")
    book.content["synthetic"] = True
    book.save()
    assert cli.main(["share", "--robot", "rig", "--as", "rig-blue"]) == 1 and "virtual" in capsys.readouterr().out
    assert [p.name for p in (home / "measurements").iterdir()] == ["rig-red"]


def test_the_recording_of_somebody_else_does_not_get_into_our_file(home, capsys):
    (run,) = (home / "bench_data/rig").glob("*direction")
    path = run / "run.yaml"
    path.write_text(re.sub("made_on: .*", "made_on: c11111111", path.read_text("utf-8")), encoding="utf-8")
    assert cli.main(["analyze", str(run), "--keep"]) == 1 and "was not made on this computer" in capsys.readouterr().out
    assert cli.main(["analyze", str(run)]) == 0


def test_git_leaves_our_own_measurements_alone():
    """So that nobody gets somebody else's calibration with a download."""
    if shutil.which("git") is None or not (ROOT / ".git").exists():
        pytest.skip("this is no git checkout")
    paths = ["calibration/rig.yaml", "calibration/.this-computer", "bench_data/rig/2027-01-04_140000_hold/run.yaml"]
    asked = subprocess.run(["git", "check-ignore", *paths, "calibration/template.yaml", "calibration/README.md",
                            "bench_data/README.md", "bench_data/example-virtual/a/run.yaml", "measurements/a/a.yaml"],
                           cwd=ROOT, capture_output=True, text=True, check=False)
    assert asked.stdout.split() == paths


def test_the_report_of_a_new_file(tmp_path):
    text = report(Book.open(TEMPLATE), tmp_path / "new", cli.COMMANDS)
    assert "virtual board" in text and "Not done yet" in text


def test_the_board_allows_what_the_tools_ask_for_on_the_rig():
    """The board reads its limits from robot.yaml, the tools read theirs from the rig's CAD program."""
    bench = yaml.safe_load((ROOT / "robot/robot.yaml").read_text(encoding="utf-8"))["profiles"]["bench"]
    if "limits" not in bench:
        pytest.skip("this robot.yaml has no limits of its own for the rig")
    for model in ("X4", "X6"):
        assert bench["limits"]["torque"][model] == RIG["most_torque"][model]
        assert bench["limits"]["jump"][model] == RIG["most_jump"][model]


def test_chapter_13_has_the_numbers_of_the_stand():
    """A lighter leg changes the stand, and then this chapter."""
    text = " ".join((ROOT / "docs/guide/13-zero-and-test-the-leg.md").read_text(encoding="utf-8").split())
    forces = re.search(r"STANDING_N, TROT_N = ([\d.]+), ([\d.]+)", (ROOT / "cad/stand/calc.py").read_text("utf-8"))
    assert [float(f) for f in forces.groups()] == list(FEET.values())
    rest, stop = (STAND["sit"][name] for name in ("hip_over_plate", "stop_over_plate"))
    stands = SOLE_DROP - Leg("rl").in_plane(0.0, 0.0)[1][1]
    for words in (f"{FEET['standing']:.0f} N are the share of a hind foot", f"{FEET['trotting']:.0f} N while it trots",
                  f"(calculated: {100 * SHARE:.0f} %)", f"about {1000 * (rest - stop):.0f} mm above the wooden stop",
                  f"goes up by about {100 * (stands - rest):.0f} cm"):
        assert words in text


def test_every_reason_of_the_board_has_words_for_a_person():
    """The names come from robot/link.yaml. A new one needs a sentence."""
    assert {fault.name for fault in msg.Fault} <= set(REASONS)


def test_the_report_of_a_leg(tmp_path):
    """Its motors were measured on the rig, so their runs lie in the rig's folder. Each stop button counts by itself."""
    book = Book.open(TEMPLATE)
    (serial,), made_on = book.content["drives"], book.content["made_on"]

    def stops(folder, name, button, setup, on_rig, settings={}, **more):
        place = tmp_path / folder / name
        place.mkdir(parents=True)
        about = {"command": "stops", "profile": "bench" if on_rig else "leg", "setup": setup, "synthetic": True,
                 "date": "2027-01-05T10:00:00", "drive": {"serial": serial} if on_rig else None, "made_on": made_on,
                 "settings": {"button": button} | settings} | more
        trial = {"number": 1, "power_off_s": 0.05, "ok": True} | ({} if on_rig else {"rest_s": 0.0, "spare_s": 0.05})
        result = {"good": True, "button": button, "trials": [trial], "failed": 0, "passed": True}
        for file, content in (("run.yaml", about), ("result.yaml", result)):
            (place / file).write_text(yaml.safe_dump(content), encoding="utf-8")

    stops("rig", "2027-01-04_140000_stops", "red button", "free", True)
    stops("rig", "2027-01-04_150000_stops", "real button", "free", True, synthetic=False)
    stops("example-virtual", "2027-01-04_160000_stops", "button of the example", "free", True)
    stops("leg", "2027-01-05_100000_stops", "button at the computer", "A", False)
    stops("leg", "2027-01-05_110000_stops", "button behind the leg", "A", False)
    stops("leg", "2027-01-05_115000_stops", "button behind the leg", "A", False, settings={"sit_down": True})
    stops("leg", "2027-01-05_120000_stops", "button behind the leg", "C", False)
    stops("other", "2027-01-05_130000_stops", "button of another leg", "A", False)
    stops("rig", "2027-01-06_100000_stops", "button of a friend", "free", True, made_on="c11111111")
    text = report(book, tmp_path / "leg", cli.COMMANDS)
    motor, leg = text.split("## The leg")
    assert "`rig/2027-01-04_140000_stops`" in motor
    assert not any(words in text for words in ("real button", "of the example", "another leg", "friend"))
    assert [w[:17] for w in leg.split("`") if w.endswith("_stops")] == [
        "2027-01-05_100000", "2027-01-05_110000", "2027-01-05_115000", "2027-01-05_120000"]
    assert "foot-plate" in leg.split("Not done yet:")[1] and "stops" not in leg.split("Not done yet:")[1].split("\n")[0]


HELD = {"good": True, "why": [], "position": "built", "minutes": 90.0, "torque": 7.0, "friction": 0.2, "motor_C": 78.0,
        "plate_C": 40.0, "room_C": 22.0, "rise_K": 56.0}


def test_two_runs_of_one_position(tmp_path):
    """Whoever repeats `hold` until it says what he hopes for keeps the lower result, and hears of both."""
    about = {"command": "hold", "made_on": "here", "drive": {"serial": "A", "model": "X4"},
             "settings": {"position": "built", "rotor_inertia": None}}
    said = []
    for hour, for_good in ((14, 7.7), (19, 8.05)):
        place = tmp_path / f"2027-01-04_{hour}0000_hold"
        place.mkdir()
        result = hold.three_positions(HELD | {"for_good": for_good, "low": for_good - 0.2, "high": for_good + 0.2},
                                      Run(place, about, {}, [], {}))
        for file, content in (("run.yaml", about), ("result.yaml", result)):
            (place / file).write_text(yaml.safe_dump(content), encoding="utf-8")
        said.append("\n".join(hold.say(result)))
    assert result["positions"]["built"]["for_good"] == result["worst_for_good"] == 7.7
    assert "more than once" not in said[0]
    assert "`built` was measured more than once. The lowest result counts: 7.70 N·m." in said[1] and "8.05" in said[1]


def test_the_report_uses_the_newest_inertia(tmp_path):
    """`hold` comes before the disc, so it has to show both columns. Afterwards one of them is of no use."""
    book = Book.open(TEMPLATE)
    (serial,) = book.content["drives"]
    place = tmp_path / "rig/2027-01-04_140000_hold"
    place.mkdir(parents=True)
    low = RIG["needed"]["light_rotor"]["hind_knee"]["cool"] + 0.1
    high = low + 0.2
    one = {"for_good": low + 0.1, "low": low, "high": high}
    result = HELD | one | {"positions": dict.fromkeys(hold.POSITIONS, one), "missing": [], "worst_for_good": low + 0.1,
                           "worst_low": low, "worst_high": high, "verdict": hold.verdict("X4", low, high, None)}
    about = {"command": "hold", "profile": "bench", "setup": "A", "synthetic": True, "date": "2027-01-04T14:00:00",
             "made_on": book.content["made_on"], "drive": {"serial": serial, "model": "X4"}, "settings": {"position": "in"}}
    for file, content in (("run.yaml", about), ("result.yaml", result)):
        (place / file).write_text(yaml.safe_dump(content), encoding="utf-8")
    del book.content["drives"][serial]["rotor_inertia"]
    text = report(book, tmp_path / "rig", cli.COMMANDS)
    planned = [line for line in result["verdict"] if f"a robot of {RIG['needed']['robot_mass']:g} kg" in line]
    assert len(planned) == 2 and "light rotor" in text and "heavy rotor" in text
    book.content["drives"][serial]["rotor_inertia"] = {"value": 0.0106, "error": 0.0005}
    text = report(book, tmp_path / "rig", cli.COMMANDS)
    assert "heavy rotor" not in text and "as planned" in text


@pytest.mark.parametrize("name", ["calibration/README.md", "bench_data/README.md", "ros2_ws/README.md"])
def test_commands_in_the_texts_exist(name):
    """Every `python -m trike_bench ...` in our own texts must be one that the program accepts."""
    check(ROOT / name)


@pytest.mark.parametrize("name", ["06-set-up-the-computer", "08-set-up-the-drives", "09-test-the-motors",
                                  "13-zero-and-test-the-leg"])
def test_commands_in_the_guide_exist(name):
    check(ROOT / f"docs/guide/{name}.md")


def check(path):
    lines = path.read_text(encoding="utf-8").replace("`", "\n").splitlines()
    for line in lines:
        if not line.strip().startswith("python -m trike_bench "):
            continue
        words = shlex.split(line, comments=True)[3:]
        words = [{"NAME": "x", "RUN": "x", "PLAN": "x", "FOLDER": "x"}.get(w, w) for w in words]
        if words and words[0].startswith("<") or "--help" in words:
            continue
        try:
            cli.parser().parse_args(words)
        except SystemExit:
            pytest.fail(f"{path.name}: {line.strip()}")


@pytest.mark.parametrize("words", ["press --force 910", "hold --torque nan", "delay --steps 0", "inertia --torque 30",
                                   "stumble --speeds 0.5 5", "warm --force 5", "stops --times -1"])
def test_a_slip_of_the_finger_ends_before_anything_starts(words, capsys):
    with pytest.raises(SystemExit):
        cli.parser().parse_args(words.split())
    assert "is not between" in capsys.readouterr().err


def test_every_file_in_the_folder_can_be_read():
    for path in (ROOT / "calibration").glob("*.yaml"):
        assert yaml.safe_load(path.read_text(encoding="utf-8"))["robot"] == path.stem
        Book.open(path)


@pytest.mark.filterwarnings("ignore::RuntimeWarning")         # numpy's, about means of nothing
@pytest.mark.parametrize("ended", [None, "KeyboardInterrupt"])
def test_half_a_recording_is_no_result(tmp_path, ended):
    """The computer crashed during the test, or somebody pressed Ctrl-C. Then somebody works out what there is."""
    (example,) = (p for p in (ROOT / "bench_data/example-virtual").iterdir() if p.is_dir())
    run = shutil.copytree(example, tmp_path / "run")
    about = yaml.safe_load((run / "run.yaml").read_text(encoding="utf-8")) | {"ended": ended}
    if not ended:
        del about["ended"]
    (run / "run.yaml").write_text(yaml.safe_dump(about), encoding="utf-8")
    result = cli.finish("hold", run, Person(), None)
    assert not result["good"] and "not finished" in result["why"][-1] and result["torque"] > 5.0
    lines = gzip.decompress((run / "samples.csv.gz").read_bytes()).decode("utf-8").splitlines(keepends=True)
    (run / "samples.csv.gz").write_bytes(gzip.compress("".join(lines[:20]).encode("utf-8")))
    with pytest.raises(Trouble, match="cannot be worked out"):
        cli.finish("hold", run, Person(), None)


def test_the_example_run_gives_its_result_again():
    (folder,) = (p for p in (ROOT / "bench_data/example-virtual").iterdir() if p.is_dir())
    run = read(folder)
    assert run.about["synthetic"] and run.result["synthetic"]
    again = cli.COMMANDS[run.about["command"]].analyze(run)
    for name in ("torque", "motor_C", "for_good", "watts"):
        assert again[name] == pytest.approx(run.result[name], rel=1e-4)


def test_a_question_that_nobody_answers(tmp_path, monkeypatch):
    """Whoever thinks for three minutes finds the contactor as it was. And the disk does not fill meanwhile: the board
    tells 500 times a second how it is, and all of that was written while somebody was away, 0.3 GB an hour."""
    bench, world = Bench(tmp_path), World("bench")
    bench.know("direction")
    waited = {}

    def away(prompt):
        waited["from"] = world.now()
        while world.now() < waited["from"] + 180.0:
            time.sleep(0.01)
        return "Here again"

    monkeypatch.setattr("builtins.input", away)
    with Session("find", "bench", bench.book, Person(), world, tmp_path / "runs") as s:
        s.power([0])
        log = s.record("A")
        s.person.ask("Are you there?")
        back = s.board.time
        s.board.run(2.0)
        assert s.board.status.inputs & msg.Input.CONTACTOR_CLOSED
    assert not [e for e in read(log.folder).events if "CONTACTOR_CLOSED off" in e["details"] and int(e["t_us"]) <= back]
    clock = read(log.folder)["t_us"]
    quiet = (clock > back - 110_000_000) & (clock < back - 1_000_000)
    assert 100 <= quiet.sum() <= 120                    # one row a second
    assert (clock > back).sum() > 900                   # and all of them again as soon as somebody answers
