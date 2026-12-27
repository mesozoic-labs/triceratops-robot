"""The files that people read, copy and publish: the calibration template, the report, the export."""

import re
import shlex
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml
from bench import Bench, Script

from trike_bench import cli
from trike_bench import link_messages as msg
from trike_bench.board import REASONS, Trouble
from trike_bench.book import SCHEMA, Book
from trike_bench.foot import FEET, SHARE
from trike_bench.kinematics import SOLE_DROP, Leg
from trike_bench.log import read
from trike_bench.person import Person
from trike_bench.report import report
from trike_bench.robot import RIG, STAND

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
    place = tmp_path / "runs/2026-11-02_100000_first-braking"
    place.mkdir(parents=True)
    about = {"command": "first-braking", "setup": "B", "date": "2026-11-02T10:00:00", "ended": "complete", "drive": {
        "serial": "V1"}, "settings": {"button": False}, "made_on": "c11111111"}
    (place / "result.yaml").write_text("{good: true, setup: B, clamp: works}\n", encoding="utf-8")
    for text, answer in (("First the first braking with the disc and this motor", "c11111111"), ("lets go", None)):
        (place / "run.yaml").write_text(yaml.safe_dump(about | {"made_on": answer or bench.book.marks()[0]}), "utf-8")
        if answer:
            with pytest.raises(Trouble, match=text):
                bench.run("inertia", bench="disc", answers={"How does the rig stand": "B"})
    with pytest.raises(Trouble, match="Nothing has moved"):                     # our own one is enough to go on
        bench.run("inertia", bench="disc", answers={"How does the rig stand": "B", "Type yes": "no", "steel disc": "3.8",
                                                    "mm is it wide": "320", "hole in its middle": "8"})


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
        leg, person = Book.open(tmp_path / "leg.yaml"), Script({"results of your motor rig": answer, "Did you make it": whose})
        leg.ask_source(person)
        leg.take("V8")
        assert leg.content["motors_from"] == (answer or "my-rig")
        assert leg.content["drives"]["V8"]["torque_per_amp"]["value"] == value
        assert ("Its last entry is of 2026-12-20, by: Anna" in person.text) == bool(whose)
    assert "somebody: motors V8; last entry of 2026-12-20. It was not made on this computer" in person.text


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
    # Later more of the same rig. What lies there stays
    shutil.copytree(mine, mine.with_name(mine.name + "x"))
    capsys.readouterr()
    assert cli.main(["share", "--robot", "rig", "--as", "rig-blue"]) == 0 and "1 new recordings" in capsys.readouterr().out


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
    (serial,) = book.content["drives"]

    def stops(folder, name, button, setup, on_rig, **more):
        place = tmp_path / folder / name
        place.mkdir(parents=True)
        about = {"command": "stops", "profile": "bench" if on_rig else "leg", "setup": setup, "synthetic": True,
                 "date": "2027-01-05T10:00:00", "drive": {"serial": serial} if on_rig else None,
                 "settings": {"button": button}} | more
        trial = {"number": 1, "power_off_s": 0.05, "ok": True} | ({} if on_rig else {"rest_s": 0.0, "spare_s": 0.05})
        result = {"good": True, "button": button, "trials": [trial], "failed": 0, "passed": True}
        for file, content in (("run.yaml", about), ("result.yaml", result)):
            (place / file).write_text(yaml.safe_dump(content), encoding="utf-8")

    stops("rig", "2027-01-04_140000_stops", "red button", "free", True)
    stops("rig", "2027-01-04_150000_stops", "real button", "free", True, synthetic=False)
    stops("example-virtual", "2027-01-04_160000_stops", "button of the example", "free", True)
    stops("leg", "2027-01-05_100000_stops", "button at the computer", "A", False)
    stops("leg", "2027-01-05_110000_stops", "button behind the leg", "A", False)
    stops("leg", "2027-01-05_120000_stops", "button behind the leg", "C", False)
    stops("other", "2027-01-05_130000_stops", "button of another leg", "A", False)
    text = report(book, tmp_path / "leg", cli.COMMANDS)
    motor, leg = text.split("## The leg")
    assert "`rig/2027-01-04_140000_stops`" in motor
    assert not any(words in text for words in ("real button", "of the example", "another leg"))
    assert [w[:17] for w in leg.split("`") if w.endswith("_stops")] == ["2027-01-05_100000", "2027-01-05_110000",
                                                                       "2027-01-05_120000"]
    assert "foot-plate" in leg.split("Not done yet:")[1] and "stops" not in leg.split("Not done yet:")[1].split("\n")[0]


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
                                   "stumble --speeds 0.5 5", "warm --window 0", "stops --times -1"])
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
    lines = (run / "samples.csv").read_text(encoding="utf-8").splitlines(keepends=True)
    (run / "samples.csv").write_text("".join(lines[:20]), encoding="utf-8")
    with pytest.raises(Trouble, match="cannot be worked out"):
        cli.finish("hold", run, Person(), None)


def test_the_example_run_gives_its_result_again():
    (folder,) = (p for p in (ROOT / "bench_data/example-virtual").iterdir() if p.is_dir())
    run = read(folder)
    assert run.about["synthetic"] and run.result["synthetic"]
    again = cli.COMMANDS[run.about["command"]].analyze(run)
    for name in ("torque", "motor_C", "for_good", "watts"):
        assert again[name] == pytest.approx(run.result[name], rel=1e-4)
