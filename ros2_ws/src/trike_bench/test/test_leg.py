"""The first hind leg on its stand, on the virtual board: which way each joint turns, its zero, the load through the
foot, the stop button, and the bar at the end."""

import math
import re
import shutil
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml
from bench import Bench, Script, Trouble

from trike_bench import foot, heat, rig, stops, stumble
from trike_bench.board import Board
from trike_bench.book import Book
from trike_bench.kinematics import FOOT, SOLE_DROP, Leg
from trike_bench.leg import by_the_stops, raw_angles, tell_board
from trike_bench.link_messages import State
from trike_bench.log import read
from trike_bench.robot import JOINTS, STAND

STRAIGHT = Leg("rl").in_plane(0.0, 0.0)[1][1]        # m, height of the ankle from the hip with all joints at zero
TAPE = {"above the foot plate": "320"}
SERIALS = {f"serial number of the motor in {name}": f"V{JOINTS[name]['node']}"
           for name in ("rl_roll", "rl_pitch", "rl_flexion")}


def error(found, truth):
    """Degrees between two drive angles. Whole turns do not count."""
    return abs(math.degrees(math.remainder(found - truth, math.tau)))


class Hands:
    """Somebody who moves the joints of the limp leg as the program asks."""

    def __init__(self, bench, truth, wrong=()):
        self.bench, self.truth, self.wrong = bench, truth, wrong

    def angle(self, name):
        """Where this joint really is, in degrees."""
        board = self.bench.person.board
        slot = [n for n, _, _ in board.slots].index(name)

        class Here:
            pass
        Here.board = board
        raw, motor = raw_angles(Here, [slot], 0.2)[0][slot], self.truth[name]
        return math.degrees(math.remainder(JOINTS[name]["sign"] * motor["direction"] * (raw - motor["drive_zero"]),
                                           math.tau))

    def move(self, question):
        name = next(n for n in self.truth if n in question)
        way = -1.0 if name.endswith("pitch") else 1.0       # knee forward, foot outward, leg bent more
        self.bench.world.command(f"hand {name} {self.angle(name) + way * (-12 if name in self.wrong else 12)}")
        self.bench.person.board.run(2.0)
        return ""

    def off(self, _):
        for name in self.truth:
            self.bench.world.command(f"hand {name} off")
        self.bench.person.board.run(2.0)
        return ""

    def pins_out(self, _):
        world, board = self.bench.world, self.bench.person.board
        world.command("stop")
        board.run(1.0)
        world.command("pin all out")
        board.run(1.0)
        world.command("release")
        return ""

    def from_stop_to_stop(self, _):
        """Joint after joint, as soon as the program listens."""
        at = 1.0
        for name in self.truth:
            first, last = JOINTS[name]["stop_deg"]
            for where in (last + 12, first - 12, "off"):
                self.bench.world.later(at, f"hand {name} {where}")
                at += 3.0
        return ""

    def answers(self):
        return SERIALS | {"let the leg hang still": self.off, "Hold it there": self.move, "PINS OUT": self.pins_out,
                          "Now the proof": self.from_stop_to_stop}


@pytest.fixture(params=[1, 2, 3])
def new_leg(request, tmp_path):
    bench = Bench(tmp_path, request.param, profile="leg")
    bench.truth = bench.know("torque_per_amp", "motion")
    return bench


@pytest.fixture
def leg(tmp_path):
    """A calibrated leg."""
    bench = Bench(tmp_path, 1, profile="leg")
    bench.truth = bench.know("direction", "torque_per_amp", "motion", "zero")
    bench.run("load")
    return bench


def test_from_new_motors_to_a_calibrated_leg(new_leg):
    result = new_leg.run("direction", answers=Hands(new_leg, new_leg.truth).answers())
    assert result["good"], result["why"]
    assert {n: j["value"] for n, j in result["joints"].items()} == {n: t["direction"] for n, t in new_leg.truth.items()}
    result = new_leg.run("zero", answers=Hands(new_leg, new_leg.truth).answers(),
                         prepare=lambda world: world.command("pin all in"))
    assert result["good"], result
    for name, j in result["joints"].items():        # a hand presses about a degree into the rubber
        assert [j["low_deg"], j["high_deg"]] == pytest.approx(JOINTS[name]["stop_deg"], abs=1.2), name
    joints = new_leg.book.content["joints"]
    for name, truth in new_leg.truth.items():
        assert error(joints[name]["zero"], truth["drive_zero"]) < 0.1, name
        assert joints[name]["can_id"] == JOINTS[name]["node"]
    new_leg.run("load")                     # what the board needs after its program was flashed again
    assert new_leg.book.missing("leg") == []


def test_the_rig_knows_the_motors(new_leg):
    """A leg begins without a file. What the rig has found out about its motors stands in the rig's file beside it."""
    beside = new_leg.path.with_name("rig.yaml")
    new_leg.path.rename(beside)
    rig_book = Book.open(beside)
    for name, t in new_leg.truth.items():
        rig_book.drive(f"V{t['node']}").update({"for": name, "seen": "2026-01-01"})
    rig_book.save()
    assert new_leg.run("direction", answers=Hands(new_leg, new_leg.truth).answers())["good"]
    motor = Book.open(beside).drive("V8")
    assert {**motor, "direction": None} == {**new_leg.book.drive("V8"), "direction": None}

    # The motor was on the rig once more
    rig_book.drive("V8")["torque_per_amp"] = {"value": 1.5, "date": "2026-02-01", "run": "2026-02-01_100000_x"}
    rig_book.save()
    assert new_leg.run("zero", answers=Hands(new_leg, new_leg.truth).answers(),
                       prepare=lambda world: world.command("pin all in"))["good"]
    assert new_leg.book.drive("V8")["torque_per_amp"]["value"] == 1.5
    assert new_leg.book.drive("V8")["direction"]["value"] == new_leg.truth["rl_pitch"]["direction"]
    assert new_leg.book.missing("leg") == []


def test_a_joint_moved_the_wrong_way_is_noticed(new_leg):
    """On the rig each motor was asked already. The leg must say the same."""
    book = new_leg.book
    for t in new_leg.truth.values():
        book.drive(f"V{t['node']}")["direction"] = {"value": t["direction"]}
    book.save()
    result = new_leg.run("direction", answers=Hands(new_leg, new_leg.truth, wrong=("rl_pitch",)).answers())
    assert not result["good"] and "rl_pitch" in " ".join(result["why"])


@pytest.mark.parametrize("pins", [(), ("rl_roll", "rl_pitch")])
def test_zero_without_a_pin(new_leg, pins):
    """Three times yes, although a pin lies on the table, and nobody shakes the leg. A gear that rubs can hold its joint
    near zero without a pin: then the zero is right, or so little off that only the shaking shows it."""
    book = new_leg.book
    for t in new_leg.truth.values():
        book.drive(f"V{t['node']}")["direction"] = {"value": t["direction"], "date": "2026-01-01"}
    book.save()
    hands, off = Hands(new_leg, new_leg.truth), {}

    def shake(_):
        off.update({name: hands.angle(name) for name in new_leg.truth})
        return ""

    failed = ""
    try:
        new_leg.run("zero", answers=hands.answers() | {"Take hold of the foot": shake},
                    prepare=lambda world: [world.command(f"pin {name} in") for name in pins])
    except Trouble as problem:
        failed = str(problem)
    wrong = {name: abs(degrees) for name, degrees in off.items() if abs(degrees) > 1.2}
    assert min(wrong.values(), default=9.0) > 3.0, wrong        # nothing between right and wrong in this test
    found = dict(re.findall(r"(rl_\w+) goes .*: its zero is wrong by (\d+)°", failed))
    assert {name: float(degrees) for name, degrees in found.items()} == pytest.approx(wrong, abs=1.5)
    assert bool(new_leg.book.content["joints"]) == (not wrong)
    assert ("The board has saved" in new_leg.person.text) == (not wrong)


def test_a_leg_that_nobody_shakes(leg):
    """The program asks, and shakes no hand itself. Whoever says that he did shake may go on: the play in the gears can
    hide it, and the rubber stops tell the rest."""
    said = iter(["n", "n", "y"])
    hands = Hands(leg, leg.truth).answers() | {"Did you shake the leg": lambda _: next(said)}
    assert leg.run("zero", answers=hands, prepare=lambda world: world.command("pin all in"))["good"]
    assert leg.person.text.count("Take hold of the foot") == 3 and next(said, None) is None


def test_a_pin_that_stays_in(leg, monkeypatch):
    monkeypatch.setattr("trike_bench.leg.PATIENCE", 2)
    before = leg.book.content["joints"]
    hands = Hands(leg, leg.truth)
    with pytest.raises(Trouble, match="Nothing was saved"):
        leg.run("zero", answers=hands.answers() | {"PINS OUT": ""}, prepare=lambda world: world.command("pin all in"))
    assert "rl_pitch (it went through 0° of 76°, is its pin still in?)" in leg.person.text
    assert leg.book.content["joints"] == before


@pytest.mark.parametrize("joint, low, high, word", [
    ("rl_pitch", -39.0, 38.8, ""), ("rl_flexion", -45.5, 38.0, ""), ("rl_flexion", -48.0, 34.5, ""),
    ("rl_pitch", -28.4, 48.5, "wrong by 10°"),      # one turn of the rotor
    ("rl_flexion", -36.8, 47.5, "counts the other way"), ("rl_roll", -13.8, 28.6, "goes 5° too far")])
def test_what_the_rubber_stops_say(joint, low, high, word):
    said = by_the_stops(joint, low, high)
    assert word in said and bool(word) == bool(said)


def test_press(leg):
    result = leg.run("press", plate=STRAIGHT - SOLE_DROP, calibrated=True, answers=TAPE)
    assert result["good"] and result["passed"], result["wrong"]
    assert [p["plate_by_motors"] for p in result["places"]] == pytest.approx([1.0] * 3, abs=0.06)
    # The virtual foot has no tilting sole. Off the middle the program reckons with it, and finds 3 mm more
    assert [p["plate_mm"] for p in result["places"]] == pytest.approx([323.4, 320.0, 323.4], abs=0.5)
    said = " ".join(foot.say_press(result))
    assert "less than 5°" in said and "torque per ampere" in said       # what it cannot see


def test_press_with_the_hip_higher(leg):
    """The stand's page puts the hip 60 mm higher for more force. There the knees are straighter."""
    result = leg.run("press", plate=-0.380, calibrated=True, answers={"above the foot plate": "380"})
    assert result["good"] and [p["plate_by_motors"] for p in result["places"]] == pytest.approx([1.0] * 3, abs=0.1)


def test_a_foot_that_slips(leg):
    """The virtual plate is as smooth as ice. Up to 91 N the joints keep the foot there, with 150 N they do not."""
    with pytest.raises(Trouble, match="FOOT SLIPS"):
        leg.run("press", "--force", "150", plate=-0.380, calibrated=True, answers={"above the foot plate": "380"})
    assert max(abs(leg.person.board.status.slots[i].velocity) for i in range(3)) < 1.0


@pytest.fixture
def misled(leg, monkeypatch):
    """Changes the file of a leg as if a test had given a wrong result, and the board has got the file from `load`."""
    check = foot.leg.check

    def loaded(s):
        joints, names = s.book.content["joints"], [name for name, _, _ in s.board.slots]
        tell_board(s, [0, 1, 2], {i: str(joints[n]["drive"]) for i, n in enumerate(names)},
                   {i: joints[n]["zero"] for i, n in enumerate(names)})
        s.board.run(0.1)
        check(s)

    def change(what, degrees=0.0, says=1.0):
        book = leg.book
        if what == "foot_plate":        # a virtual board has no file for its plate
            monkeypatch.setattr(foot, "plate", lambda s: {"newton_per_mV_per_V": foot.SHEET / says})
        else:
            place = book.content["joints"][what]
            place["zero"] += math.radians(degrees)
            book.drive(place["drive"])["motion"]["torque_range"] *= says
            book.save()
        # The virtual plate is as smooth as ice, and a wrong leg pushes sideways. So press gently
        return leg.run("press", "--force", "40", plate=STRAIGHT - SOLE_DROP, answers=TAPE)

    monkeypatch.setattr(foot.leg, "check", loaded)
    return change


@pytest.mark.parametrize("joint, degrees, word", [
    ("rl_flexion", 10, "BELOW THE HIP"),        # one turn of the rotor. The forces alone fitted
    ("rl_flexion", 5, "BELOW THE HIP"), ("rl_flexion", -5, "BELOW THE HIP"),
    ("rl_pitch", 5, "hip pitch is wrong"), ("rl_pitch", -5, "hip pitch is wrong"),
    ("rl_roll", 10, "BELOW THE HIP"), ("rl_roll", -5, "BELOW THE HIP")])
def test_press_finds_a_wrong_zero(misled, joint, degrees, word):
    result = misled(joint, degrees)
    assert result["good"] and not result["passed"] and word in " ".join(result["wrong"]), result["wrong"]


@pytest.mark.parametrize("what, says, word", [
    ("rl_flexion", 1.25, "MOTOR OF rl_flexion"), ("rl_flexion", 0.8, "MOTOR OF rl_flexion"),
    ("rl_roll", 1.4, "MOTOR OF rl_roll"), ("foot_plate", 1.25, "in the same way")])
def test_press_finds_who_tells_a_wrong_force(misled, what, says, word):
    """The roll motor has a lever of 6 cm only, so its gear hides about 4 N of the force by rubbing."""
    result = misled(what, says=says)
    assert result["good"] and not result["passed"] and word in " ".join(result["wrong"]), result["wrong"]


@pytest.mark.parametrize("hip, force, most", [("320", "200", "124 N"), ("380", "250", "192 N")])
def test_press_asks_for_no_more_than_the_motors_have(leg, hip, force, most):
    """A motor that the board holds back at its limit looks like a bad one."""
    with pytest.raises(Trouble, match=f"with {most} at most"):
        leg.run("press", "--force", force, plate=-0.001 * float(hip), calibrated=True,
                answers={"above the foot plate": hip})


def test_a_plate_that_is_not_there(leg):
    with pytest.raises(Trouble, match="feels nothing"):
        leg.run("press", calibrated=True, answers=TAPE)


# --- the heat ---------------------------------------------------------------------------------------------------------

WARMTH = {"copper": 0.00393, "kt_warm": -0.0006}        # warm copper resists more, warm magnets pull less


def for_good(outside=1.0, loss=1.0, **_):
    """N·m that the virtual X4 at the knee really holds for good, 71 K warmer than its room of 25 °C. 1.5 K/W lie
    between its winding and its case, 4.1 K/W between case and room, and it has 0.4 ohm from wire to wire."""
    amperes = math.sqrt(71.0 / (1.5 + 4.1 * outside) / (1.5 * 0.4 * loss * (1.0 + 71.0 * WARMTH["copper"])))
    return 1.8 * amperes * (1.0 + 71.0 * WARMTH["kt_warm"])


def warm(leg, *words, real=None, **more):
    """An hour of it takes a minute."""
    return leg.run("warm", "--heat-speed", "60", *words, plate=STRAIGHT - SOLE_DROP, calibrated=True, heat_speed=60.0,
                   answers=TAPE, real=WARMTH | (real or {}), **more)


@pytest.mark.parametrize("knee", [{"loss": 0.75}, {"outside": 1.3, "loss": 0.9, "case_heat": 1.5},
                                  {"outside": 1.6, "loss": 1.3, "case_heat": 2.0}])
def test_warm_finds_what_the_knee_holds_for_good(leg, knee):
    """8.1, 6.7 and 5.1 N·m. The first version ended when a motor was 82 °C hot, and said 8.3 to 8.6 to each of them."""
    result = warm(leg, real=knee)
    assert result["good"], result["why"]
    assert result["low"] < for_good(**knee) < result["high"] < 1.12 * result["for_good"]
    assert max(joint["motor_C"] for joint in result["joints"].values()) < 80.0
    assert result["force"] == 83.0 and result["minutes"] < 90.0         # as chapter 13 says


@pytest.mark.parametrize(("held", "said"), [(6.6, "RIGHT: at least 90 %"), (7.4, "TOO CLOSE TO CALL: 90 %"),
                                            (8.6, "TOO LITTLE: less than 90 %")])
def test_warm_compares_with_what_the_motor_held_on_the_rig(leg, held, said):
    """held: N·m on the rig, in the weakest of three positions. The knee holds about 6.7 N·m in this leg."""
    book = leg.book
    serial = str(book.content["joints"]["rl_flexion"]["drive"])
    places = {"built": 1.02 * held, "out": held, "in": 1.01 * held}
    book.content["drives"][serial]["hold"] = {"for_good": held, "low": 0.97 * held, "high": 1.03 * held,
                                              "positions": places, "date": "2026-01-01"}
    book.save()
    result = warm(leg, "--minutes", "40", real={"outside": 1.3, "loss": 0.9})
    text = " ".join(foot.say_warm(result))
    assert result["good"] and said in text
    assert f"read it with {result['for_good']:.2f} / 0.94 = {result['for_good'] / 0.94:.2f} N·m" in text


def test_warm_is_right_whether_the_drive_counts_its_warm_magnets_or_not(leg):
    """At 78 °C the magnets give 3 % less. The virtual drive counts that when it tells its torque, another may not."""
    motor = foot.about(leg.book.drive(str(leg.book.content["joints"]["rl_flexion"]["drive"])))
    motor["hold"] = {"for_good": 7.0, "low": 6.8, "high": 7.2}
    ampere, doubt, more = foot.per_ampere(motor, 78.0)
    cold = motor["torque_per_amp"]["value"]
    for truth, told in ((6.5, 6.5), (6.5, 6.5 * cold / ampere)):        # N·m: it counts them, it does not
        value = told / cold * ampere
        for off in (0.97, 1.03):                                        # and the run itself is off as well
            r = foot.judged(heat.ForGood(value * off, 0.96 * value * off, 1.04 * value * off, 60.0, 30.0, True, ""),
                            doubt, more, motor)
            assert r["low"] < truth < r["high"] and r["share_low"] < truth / 7.0 < r["share_high"]


def test_warm_takes_no_value_from_a_leg_that_got_too_hot(leg):
    """This knee holds 4.5 N·m for good, and somebody has not let it cool down. The force goes down in seconds of life,
    but the heat runs sixty times as fast here, so the thermostat comes too late. What the curve says then is worth
    nothing."""
    result = warm(leg, real={"outside": 2.7, "loss": 1.1}, prepare=lambda world: world.command("heat 9 65"))
    assert not result["good"] and "for_good" not in result
    assert re.search(r"82 °C hot.*once more with --force 66", result["why"][0])
    assert foot.say_warm(result)[-1] == "No result."


@pytest.mark.parametrize(("number", "leads"), [(3, "XM: 3 and XD4: 7"), (4, "XM: 4 and XD4: 8")])
def test_warm_does_not_begin_without_its_thermistors(leg, number, leads):
    with pytest.raises(Trouble, match=f"Thermistor {number}, .*{leads}.*Nothing has moved"):
        warm(leg, real={"thermistor_off": number})
    assert not (leg.folder / "runs").exists()


def test_warm_stops_when_a_thermistor_breaks(leg):
    """A loose contact of some seconds does no harm to an hour of work."""
    def breaks(world):
        world.later(25.0, "set thermistor_off 3")       # seconds, and each of them is a minute of heat
        world.later(25.4, "set thermistor_off 0")
        world.later(28.0, "set thermistor_off 3")

    with pytest.raises(Trouble, match="Thermistor 3, .*XM: 3 and XD4: 7.*its motors are hot.*for an hour"):
        warm(leg, prepare=breaks)
    run = the_run(leg)
    knee = run["joint"] == "rl_flexion"
    gone = np.isnan(run["plate_C"][knee])
    assert gone[-1] and not gone[np.argmax(gone):].all()        # it went on after the loose contact
    assert run["current_A"][knee][-1] == 0.0


def test_warm_does_not_trust_a_motor_whose_thermometer_stands_still(leg):
    """Then nothing else would stop a motor that burns: the board goes by the same thermometer."""
    with pytest.raises(Trouble, match="rl_flexion: THE MOTOR'S OWN THERMOMETER SEEMS WRONG.*limp now"):
        warm(leg, real={"sensor_moves": 0.0})
    run = the_run(leg)
    assert run["t_us"][-1] - run.marks("WARM")[0][0] < 5e6      # after 5 minutes of heat


def test_warm_counts_with_the_knee_of_the_table():
    page = (Path(__file__).resolve().parents[4] / "cad/leg/README.md").read_text("utf-8")
    knees = re.findall(r"\| Hind knee \| X[46] \|.*\| (\d+) % \| (\d+) % \|", page)
    assert len(knees) == 2 and {int(usual) for usual, _ in knees} == {round(100 * foot.KEEPS)}
    assert min(int(worst) for _, worst in knees) == round(100 * foot.ENOUGH)


# --- the stop buttons -------------------------------------------------------------------------------------------------

def somebody(instead=None, before=(), **deeds):
    """Presses the red button whenever the program asks for it. instead: {n: command}, what happens in place of the n-th
    press. A command that begins with a number is done so many seconds later."""
    asked = []

    def prepare(world):
        command = world.command

        def act(line):
            if line == "press":
                asked.append(line)
                line = (instead or {}).get(len(asked), "stop")
            seconds, _, later = line.partition(" ")
            return world.later(float(seconds), later) if seconds[0].isdigit() else command(line)

        world.command = act
        for line in before:
            act(line)

    return {"prepare": prepare, "calibrated": True, "deeds": {"PRESS THE RED BUTTON": "press",
                                                              "turn the button back": "release"} | deeds}


def the_run(leg):
    return read(next((leg.folder / "runs").iterdir()))


def test_stops(leg):
    """The stop relay of the leg's stand does not wait: the power goes at once."""
    result = leg.run("stops", "--times", "3", **somebody())
    assert result["passed"], result
    assert [trial["number"] for trial in result["trials"]] == [0, 1, 2, 3]      # first with limp motors
    assert all(trial["power_off_s"] < 0.1 for trial in result["trials"])


@pytest.mark.parametrize(("words", "delay", "said"), [
    ((), 1.5, "TOO LATE.*switch t belongs on 0 s"), (("--sit-down",), 0, "has to wait 1.5 s"),
    (("--standing",), 1.5, "add --sit-down")])
def test_a_stop_relay_that_is_set_for_another_test(leg, words, delay, said):
    """That comes out before a motor moves."""
    with pytest.raises(Trouble, match=said):
        leg.run("stops", *words, "--times", "3", **somebody(before=[f"relay {delay}"]))
    assert not (leg.folder / "runs").exists() or not the_run(leg).marks("ARMED")


def test_stops_as_on_the_robot(leg):
    result = leg.run("stops", "--sit-down", "--times", "3", **somebody(before=["relay 1.5"]))
    assert result["passed"], result
    limp, *trials = result["trials"]
    assert 1.4 < limp["power_off_s"] < 1.6                                      # the relay by itself
    assert all(0.9 < trial["power_off_s"] < 1.3 and trial["spare_s"] > stops.SPARE for trial in trials)
    assert "BACK TO 0 s" in leg.person.text

    # The same recording, but after the button the joints go on slowly until the power is gone
    run = the_run(leg)
    t_us, angle, speed = run["t_us"], run["actual_pos_rad"].copy(), run["actual_speed_rad_s"].copy()
    for at in (t for t, d in run.marks("INPUT") if d == "STOP_REQUESTED on"):
        after = (t_us >= at) & (t_us <= at + 2e6)
        angle[after], speed[after] = 0.45e-6 * (t_us[after] - at), 0.45
    result = stops.analyze(replace(run, samples=run.samples | {"actual_pos_rad": angle, "actual_speed_rad_s": speed}))
    assert result["failed"] == 3 and not result["passed"], result


@pytest.mark.parametrize("pin", ["all", "9"])
def test_a_joint_that_does_not_move_cannot_show_that_it_stops(leg, pin):
    with pytest.raises(Trouble, match="rl_flexion did not move. Is a pin still in"):
        leg.run("stops", "--times", "3", **somebody(before=[f"pin {pin} in"]))


@pytest.mark.parametrize(("trouble", "back"), [("mute 8", "unmute 8"), ("supply off", "supply on")])
def test_a_stop_that_nobody_pressed_does_not_count(leg, trouble, back):
    """Before the third press the board stops the leg by itself."""
    def no(question):
        leg.world.command(back)
        return "n"

    result = leg.run("stops", "--times", "3", answers={"Did you press": no}, **somebody({4: trouble}))
    assert result["passed"] and result["by_itself"] == 1, result
    assert [trial["number"] for trial in result["trials"]] == [0, 1, 2, 3]
    assert "It was not the button" in leg.person.text


@pytest.mark.parametrize(("trouble", "back", "said"), [
    ("mute 8", "unmute 8", "did not start: .* It was not the button"), ("stop", "release", "That was too early")])
def test_a_leg_that_does_not_even_start(leg, monkeypatch, trouble, back, said):
    """Something happens while the board starts the drives. The person reads what."""
    hold, starts = Board.hold, []

    def second(board):
        if board.state == State.ARMING:
            starts.append(board)
            if len(starts) == 2:
                leg.world.command(trouble)
                leg.world.later(3.0, back)
        return hold(board)

    monkeypatch.setattr(Board, "hold", second)
    result = leg.run("stops", "--times", "2", **somebody())
    assert result["passed"] and re.search(said, " ".join(leg.person.text.split())), result


def test_a_button_that_the_board_does_not_see(leg):
    """The power goes, but the wire of the stop line is broken. A robot would fall instead of sitting down."""
    def yes(question):
        leg.world.command("contactor free")
        return "y"

    result = leg.run("stops", "--times", "2", answers={"Did you press": yes}, **somebody({2: "contactor open"}))
    assert result["failed"] == 1 and "DID NOT SEE THE BUTTON" in leg.person.text


def test_a_contactor_that_stays_closed(leg):
    with pytest.raises(Trouble, match="DOES NOT OPEN. SWITCH OUTPUT OFF"):
        leg.run("stops", "--times", "2", **somebody(**{"2 of 2": "contactor weld"}))


@pytest.mark.parametrize("carries", [True, False])
def test_stops_while_it_stands(leg, carries):
    """The virtual hip is screwed tight, so the leg stands on nothing. What counts here is the order of things, and that
    the leg gets up from where it lies without power: with its knee on the rubber stop, outside the limits. Two hands
    take the place of the carriage, whose weight pushes the leg down. Without them it still swings, slowly, when the
    power goes: that is no rest."""
    pitch, flexion = Leg("rl").bend(0.0, SOLE_DROP - STAND["sit"]["hip_over_plate"])
    assert math.degrees(flexion) > JOINTS["rl_flexion"]["soft_deg"][1]
    down = [f"hand rl_pitch {math.degrees(pitch)}", f"hand rl_flexion {math.degrees(flexion)}"]
    when = ("PRESS THE", "THE RED BUTTON") if carries else ("turn the button", "the button back and press START")
    hands = dict(zip(when, down)) | {"it stands up": "1.5 hand rl_pitch off",
                                     "stands up now": "1.5 hand rl_flexion off"}
    result = leg.run("stops", "--standing", "--sit-down", "--times", "2",
                     **somebody(before=["relay 1.5", *down], **hands))
    assert result["passed"] == carries and result["failed"] == (0 if carries else 2), result
    run = the_run(leg)
    pitch, flexion = (run.of(name)["actual_pos_rad"] for name in ("rl_pitch", "rl_flexion"))
    ankle = [Leg("rl").in_plane(p, f)[1] for p, f in list(zip(pitch, flexion))[::50] if math.isfinite(p + f)]
    assert ankle[0][1] == pytest.approx(SOLE_DROP - STAND["sit"]["hip_over_plate"], abs=0.004)
    assert min(abs(z - STRAIGHT) for _, z in ankle) < 0.004     # it stood as high as with all joints at zero


class Finger:
    """Somebody with a dial gauge, who pushes at the leg behind the bar with one finger.

    The gauge is as on a real leg: its pin lies level and stands still in space, and it touches a round edge. So it also
    shows when the leg sinks or rises. The virtual motors have no play: it is added to what the gauge shows, half to
    each side, and may grow with every hit. behind: the motors measure behind their gears. newton: how hard the n-th
    push is. If it is not given, somebody who listens: 10 N, and less or more when the program says so. slants: degrees
    by which a push at the foot leans toward the bar on its way up, and away from it on its way down. lets_go: whether
    the n-th push is over before the person presses Enter."""

    SHAPE, FRONT, ARM = Leg("rl"), 0.036, 40.0          # the bar's near side in m; N·m/rad of an arm (plant.cpp)
    # Middle of the round edge at the zero pose, seen from the bolt, and its radius with the ball of the pin, m
    EDGE = {"thigh": (0.0, 0.0, 0.0215), "shank": (-0.019, 0.012, 0.0075)}
    AIM = 0.0003        # m by which the person misses the place where the edge reaches farthest back, now up, now down
    WEIGHT = {"pitch": 0.65, "flexion": -0.35}  # N·m of gravity where the leg stands behind the bar (plant.cpp)
    TOE = 0.5 * FOOT["sole_straight"] + FOOT["sole_radius"]

    def __init__(self, leg, grows=0.0, newton=None, sound=lambda hit: "same", behind=False,
                 slants=lambda reading: 0.0, lets_go=lambda reading: False):
        self.leg, self.grows, self.sound, self.behind = leg, grows, sound, behind
        self.slants, self.lets_go = slants, lets_go
        self.newton = newton or (lambda _: 10.0 + self.told("too soft") - self.told("too hard"))
        self.play = {"pitch": 0.20, "flexion": 0.15}
        self.hits, self.readings, self.sets, self.slips, self.place, self.dial, self.shows = 0, 0, 0, 0, "", {}, 0.0
        up = FOOT["sole_radius"] - stumble.OVERLAP
        toe = 0.5 * FOOT["sole_straight"] + math.sqrt(FOOT["sole_radius"] ** 2 - up ** 2)
        self.bar = self.SHAPE.hip[0] + self.FRONT - toe

    def told(self, word):
        return self.leg.person.text.count(f"That was {word}")

    def bolt(self, pitch, flexion):
        return self.SHAPE.in_plane(pitch, flexion)[self.place == "shank"]

    def middle(self, pitch, flexion):
        """x and z of the middle of the round edge."""
        behind, over, _ = self.EDGE[self.place]
        turned = pitch + (flexion if self.place == "shank" else 0.0)        # both swing backward with a plus
        x, z = self.bolt(pitch, flexion)
        return (x + math.cos(turned) * behind + math.sin(turned) * over,
                z + math.cos(turned) * over - math.sin(turned) * behind)

    def edge(self, pitch, flexion):
        """x at which the pin of the gauge touches the leg."""
        x, z = self.middle(pitch, flexion)
        return x - math.sqrt(self.EDGE[self.place][2] ** 2 - (self.height - z) ** 2)

    def push(self, question, pitch, flexion):
        """N·m of the finger on hip pitch and knee: its force times the way of its point for each radian."""
        if self.place == "thigh":
            assert "THIGH" in question
            way = 1.0 if "toward the bar" in question else -1.0, 0.0
        else:
            up, lean = 1.0 if "straight up" in question else -1.0, math.radians(self.slants(self.readings))
            way = up * math.sin(lean), up * math.cos(lean)

        def point(pitch, flexion):
            x, z = self.bolt(pitch, flexion)
            if self.place == "thigh":
                return x, z
            turned = pitch + flexion                    # the spring holds the foot level in the zero pose of the leg
            return x + self.TOE * math.cos(turned), z - self.TOE * math.sin(turned)

        here, step = point(pitch, flexion), 1e-5
        torque = lambda there: self.newton(self.readings) * sum(w * (b - a) for w, a, b in zip(way, here, there)) / step
        return {"pitch": torque(point(pitch + step, flexion)), "flexion": torque(point(pitch, flexion + step))}

    def let_go(self, _=""):
        for joint in ("rl_pitch", "rl_flexion"):
            self.leg.world.command(f"hand {joint} off")
        return ""

    def set_gauge(self, question):
        self.let_go()
        board = self.leg.person.board
        board.run(2.0)
        self.place = "thigh" if "THIGH" in question else "shank"
        self.height = self.middle(board.angle(1), board.angle(2))[1] + self.AIM * (-1) ** (self.sets // 2)
        self.sets += 1
        return ""

    def push_and_look(self, question):
        board, self.readings = self.leg.person.board, self.readings + 1
        for _ in range(30):             # the leg gives way and comes back, and the finger follows it
            pitch, flexion = board.angle(1), board.angle(2)
            finger = self.push(question, pitch, flexion)
            for k, angle in (("pitch", pitch), ("flexion", flexion)):
                torque = finger[k] + self.WEIGHT[k]     # the virtual hand carries the weight, a real finger does not
                self.leg.world.command(f"hand rl_{k} {math.degrees(angle + torque / self.ARM):.4f}")
            board.run(0.1)
        # The teeth touch on one side or the other, as the finger and the weight together press them
        half = {k: 0.0 if self.behind else math.copysign(0.5 * math.radians(self.play[k] + self.grows * self.hits),
                                                         finger[k] + self.WEIGHT[k]) for k in finger}
        there = self.edge(board.angle(1) + half["pitch"], board.angle(2) + half["flexion"])
        # The gauge stands behind the leg: it shows less when the leg goes toward the bar
        self.shows = 1000 * (self.dial.setdefault(self.place, there) - there)
        if self.sets == self.slips and ("toward the bar" in question or "straight up" in question):
            self.shows -= 0.6
        if self.lets_go(self.readings):
            self.let_go()
            board.run(1.5)
        return ""

    def tell(self, _):
        self.let_go()
        self.leg.person.board.run(0.5)
        return f"{self.shows:.2f}"

    def listen(self, _):
        self.hits += 1
        return self.sound(self.hits)

    def run(self, *arguments, answers=None, deeds=None):
        mine = {"Set the gauge": self.set_gauge, "while you still push": self.push_and_look,
                "What did the gauge show": self.tell,
                "Take gauge and fingers away": self.let_go, "How did it sound": self.listen,
                "above the upper edge of the bar": "271", "near side in front of that axis": "36"}
        return self.leg.run("stumble", *arguments, answers=mine | (answers or {}), deeds=deeds, calibrated=True,
                            prepare=lambda world: setattr(world, "bar", self.bar))


def test_stumble(leg):
    """A bar in front of the foot, and a gauge that shows the play of both joints."""
    result = Finger(leg).run("--speeds", "0.25", "1.0", "--hits", "2")
    assert result["good"], result
    assert result["first_play"]["pitch"] == pytest.approx(0.20, abs=0.02)
    assert result["first_play"]["flexion"] == pytest.approx(0.15, abs=0.04)
    assert result["ended_by"] is None and result["survived"] == 1.0
    assert [round(h["speed"], 1) for h in result["hits"]] == pytest.approx([0.3, 0.3, 1.0, 1.0], abs=0.11)
    assert "too hard" not in leg.person.text and "too soft" not in leg.person.text
    # Every status is recorded in a hit, and few of them in the long time between two hits
    run = the_run(leg)
    (begin, _), (hit, _), times = run.marks("RUN")[-1], run.marks("HIT")[-1], run.of("rl_flexion")["t_us"]
    assert np.diff(times[(times > begin) & (times < hit)]).max() < 5000
    assert np.median(np.diff(times[times < run.marks("RUN")[0][0] - 1_000_000])) > 40_000


def test_stumble_moves_nothing_near_a_hand(leg, monkeypatch):
    """Whatever the person types, the leg moves only after a whole yes, and it lets go only after a warning."""
    asked, typed = [], Script._typed

    def noted(person, prompt):
        answer = typed(person, prompt)
        asked.append((person.board.time, " ".join(prompt.split()), answer))
        return answer

    monkeypatch.setattr(Script, "_typed", noted)
    Finger(leg).run("--speeds", "0.25", "--hits", "1")
    run = the_run(leg)
    joints = [run.of(name) for name in ("rl_pitch", "rl_flexion", "rl_roll")]
    for (when, question, answer), (then, _, _) in zip(asked, asked[1:]):
        if answer == "yes" or "Take gauge and fingers away" in question:
            continue
        for j in joints:        # A limp leg may still swing. What counts is what a motor moves
            pushed = j["actual_pos_rad"][(j["t_us"] > when) & (j["t_us"] < then) & (np.abs(j["current_A"]) > 0.05)]
            assert len(pushed) == 0 or math.degrees(np.ptp(pushed)) < 3.0, question


def test_play_that_grows_ends_the_test(leg):
    """And it stays the answer, until somebody has done something about it."""
    finger = Finger(leg, grows=0.06)
    result = finger.run("--speeds", "0.25", "0.5", "--hits", "2")
    assert result["good"] and result["ended_by"] == {"speed": 0.25, "why": "play"} and result["survived"] == 0.0
    assert "THE END OF THE TEST" in leg.person.text and finger.hits == 2
    with pytest.raises(Trouble, match="has given its answer"):
        finger.run(answers={"What has been done since": "nothing"})
    again = finger.run(answers={"What has been done since": "other"})           # the play is still there
    assert again["ended_by"] == {"speed": 0.25, "why": "play"} and finger.hits == 2
    assert again["first_play"]["pitch"] == pytest.approx(0.20, abs=0.02)
    finger.grows = 0.0
    new = finger.run("--speeds", "0.25", "--hits", "1", answers={"What has been done since": "gear"})
    assert new["good"] and not new["ended_by"]


def test_stumble_goes_on_from_the_first_play(leg):
    """The faster speeds come in a run of their own. The play before the very first hit counts, not that of today."""
    finger = Finger(leg, grows=0.04)
    finger.AIM = 0.0
    assert finger.run("--speeds", "0.25", "--hits", "2")["survived"] == 0.25
    shutil.rmtree(leg.folder / "runs")                                          # the calibration file remembers it
    result = finger.run("--speeds", "0.5", "--hits", "2")
    assert result["ended_by"] == {"speed": 0.5, "why": "play"} and finger.hits == 3
    assert result["play_today"]["pitch"] - result["first_play"]["pitch"] == pytest.approx(0.08, abs=0.02)


def test_a_new_motor_begins_anew(leg):
    """Its first play counts from today, and the other motor keeps its own."""
    finger = Finger(leg)
    finger.AIM = 0.0
    finger.run("--speeds", "0.25", "--hits", "1")
    book = leg.book
    drives = book.content["drives"]
    assert drives["V8"]["stumble"]["first_play"] == pytest.approx(0.20, abs=0.02)
    drives["V9"]["stumble"] |= {"not_taken": 0.25, "why": "sound"}
    drives["NEW"] = {k: v for k, v in drives["V9"].items() if k != "stumble"}
    book.content["joints"]["rl_flexion"]["drive"] = "NEW"
    book.save()
    finger.play = {"pitch": 0.32, "flexion": 0.40}
    result = finger.run("--speeds", "0.25", "--hits", "1")
    assert result["ended_by"]["why"] == "play" and result["play_today"]["flexion"] == pytest.approx(0.40, abs=0.05)
    drives = leg.book.content["drives"]
    assert drives["NEW"]["stumble"]["first_play"] == pytest.approx(0.40, abs=0.05)
    assert drives["V8"]["stumble"]["first_play"] == pytest.approx(0.20, abs=0.02)


def test_a_gauge_that_slips_is_noticed(leg):
    finger = Finger(leg)
    finger.slips = 3
    assert finger.run("--speeds", "0.25", "--hits", "1")["first_play"]["pitch"] == pytest.approx(0.20, abs=0.02)
    assert "should agree better" in leg.person.text


def test_somebody_who_lets_go_before_pressing_enter(leg):
    """Then nobody knows where the motors stood when the gauge was read."""
    finger = Finger(leg, lets_go=lambda reading: reading <= 2)
    result = finger.run("--speeds", "0.25", "--hits", "1")
    assert finger.told("too soft, or you let go") == 1
    assert result["first_play"]["pitch"] == pytest.approx(0.20, abs=0.02)
    assert result["first_play"]["flexion"] == pytest.approx(0.15, abs=0.04)


def test_a_finger_that_pushes_too_hard_or_too_softly(leg):
    """The motors feel it, and that reading does not count."""
    result = Finger(leg, newton=lambda reading: {1: 15.0, 2: 15.0, 3: 0.5, 4: 0.5}.get(reading, 10.0)).run(
        "--speeds", "0.25", "--hits", "1")
    assert "That was too hard" in leg.person.text and "That was too soft" in leg.person.text
    assert result["first_play"]["pitch"] == pytest.approx(0.20, abs=0.02)
    assert result["first_play"]["flexion"] == pytest.approx(0.15, abs=0.04)


def test_a_finger_that_pushes_slantwise(leg):
    """At the foot the hip pitch would feel that, and add its own play to that of the knee: 0.6° instead of 0.15°."""
    finger = Finger(leg, slants=lambda reading: 45.0 if reading in (3, 4) else 0.0)
    result = finger.run("--speeds", "0.25", "--hits", "1")
    assert finger.told("slanting") == 1
    assert result["first_play"]["flexion"] == pytest.approx(0.15, abs=0.04)


def test_gears_that_rub_a_lot(tmp_path):
    """No finger could push rightly at the lower leg then: too softly for the knee, too hard for the hip pitch."""
    leg = Bench(tmp_path, 3, profile="leg")
    truth = leg.know("direction", "torque_per_amp", "motion", "zero")
    assert min(truth[name]["friction"] for name in ("rl_pitch", "rl_flexion")) > 0.5
    leg.run("load")
    finger = Finger(leg)
    result = finger.run("--speeds", "0.25", "--hits", "1")
    assert finger.told("too hard") + finger.told("too soft") <= 2 and result["survived"] == 0.25
    assert result["first_play"]["pitch"] == pytest.approx(0.20, abs=0.02)
    assert result["first_play"]["flexion"] == pytest.approx(0.15, abs=0.04)


def test_a_finger_that_never_pushes_right_ends_the_test(leg):
    """The leg does not stand and record for ever."""
    finger = Finger(leg, newton=lambda reading: 15.0)
    with pytest.raises(Trouble, match="It ends here"):
        finger.run("--speeds", "0.25", "--hits", "1", answers={"What now?": "end"})
    assert "8 pairs of pushes in a row did not count" in leg.person.text and finger.told("too hard") == 8
    assert "fastest_hit" not in leg.book.drive("V9").get("stumble", {})


def test_a_leg_whose_play_nobody_can_feel(leg):
    """Between too soft and too hard there may be no room when the gears rub a lot. Then ears and hands decide."""
    result = Finger(leg, newton=lambda reading: 15.0).run("--speeds", "0.25", "--hits", "2",
                                                          answers={"What now?": "without"})
    assert result["good"] and result["survived"] == 0.25
    assert result["blind"] == "finger" and result["first_play"] is None
    assert "no push with the finger counted" in leg.person.text


def test_nobody_comes_back_while_the_leg_stands(leg, monkeypatch):
    monkeypatch.setattr(stumble, "WAITING", 30.0)
    began = []

    def gone(_):
        began.append(leg.world.now())
        leg.person.board.run(200.0)
        return "0"

    with pytest.raises(Trouble, match="Nobody has answered"):
        Finger(leg).run("--speeds", "0.25", answers={"while you still push": gone})
    assert leg.world.now() - began[0] < 40.0


@pytest.mark.parametrize(("deed", "answer", "cause"), [
    ("error 9 2", "n", "DRIVE_ERROR"), ("mute 9", "n", "DRIVE_LOST"), ("stop", "y", "STOP_REQUEST"),
    ("stop", "n", None)])
def test_a_motor_that_breaks_in_a_hit_is_an_answer(leg, deed, answer, cause):
    """The board stops at once then. Whoever hears it break may be faster with the red button."""
    finger = Finger(leg)

    def second(question):
        if "Hit 2" in leg.person.heard[-3]:
            leg.world.later(1.2, deed)
        return "yes"

    say = {"Type yes": second, "that it has not done before": answer}
    if cause is None:
        with pytest.raises(Trouble, match="somebody pressed the red button"):
            finger.run("--speeds", "0.25", "0.5", "--hits", "1", answers=say)
        return
    result = finger.run("--speeds", "0.25", "0.5", "--hits", "1", answers=say)
    assert result["good"] and result["survived"] == 0.25
    assert result["ended_by"]["speed"] == 0.5 and cause in result["ended_by"]["why"]
    text = leg.person.text
    assert "THE LEG DID NOT TAKE 0.5 m/s" in text and "--speeds 1.25" not in text


def test_a_new_noise_ends_the_test(leg):
    result = Finger(leg, sound=lambda hit: "new").run("--speeds", "0.25", "--hits", "1")
    assert result["ended_by"] == {"speed": 0.25, "why": "sound"}


@pytest.mark.parametrize("known", [True, False])
def test_play_that_nobody_can_measure(leg, known):
    """Motors that measure their angle behind their gears move with the play. The gauge shows no more than they do."""
    if known:
        place = leg.folder / "runs/2026-01-02_100000_gear"
        place.mkdir(parents=True)
        (place / "run.yaml").write_text(yaml.safe_dump({"command": "gear", "made_on": leg.book.marks()[0],
                                                        "drive": {"serial": "V8"}}))
        (place / "result.yaml").write_text("{good: true, reads: output}")
    finger = Finger(leg, behind=True)
    result = finger.run("--speeds", "0.25", "--hits", "1")
    assert result["good"] and result["first_play"] is None and "behind their gears" in leg.person.text
    assert finger.sets == (0 if known else 4)


def test_foot_plate(leg, monkeypatch):
    """The virtual plate knows no weights. So the reading is made up: the load cell feels 68 % of the weight."""
    lies = [0.0]
    monkeypatch.setattr(rig, "reading", lambda s, seconds: (0.02 + 0.68 * lies[0] * 9.80665 / foot.SHEET, 0.0))

    def lay(kilograms):
        def deed(_):
            lies[0] = kilograms
            return str(kilograms)
        return deed

    result = leg.run("foot-plate", answers={"Weigh something flat": lay(3.77), "Take it away": lay(0.0)})
    assert result["good"] and result["share"] == pytest.approx(0.68, abs=0.005)
    assert leg.book.content["foot_plate"]["newton_per_mV_per_V"] == pytest.approx(foot.SHEET / 0.68, rel=5e-3)
    nothing = leg.run("foot-plate", answers={"Weigh something flat": "3.77"})
    assert not nothing["good"] and "does not feel" in nothing["why"][0]


def test_no_bar_no_hit(leg):
    with pytest.raises(Trouble, match="no bar"):
        leg.run("stumble", answers={"above the upper edge of the bar": "271", "near side in front of that axis": "36"},
                calibrated=True)


def test_an_uncalibrated_leg_does_not_run_against_a_bar(tmp_path):
    bench = Bench(tmp_path, 1, profile="leg")
    bench.know("direction", "zero")
    with pytest.raises(Trouble):
        bench.run("stumble", answers={"above the upper edge of the bar": "271", "near side in front": "36"})
