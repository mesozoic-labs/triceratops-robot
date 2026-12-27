"""The first hind leg on its stand, on the virtual board: which way each joint turns, its zero, the load through the
foot, the stop button, and the bar at the end."""

import math
from dataclasses import replace

import pytest
from bench import Bench, Trouble

from trike_bench import foot, rig, stops, stumble
from trike_bench.book import Book
from trike_bench.kinematics import FOOT, SOLE_DROP, Leg
from trike_bench.leg import raw_angles
from trike_bench.log import read
from trike_bench.robot import JOINTS, STAND

STRAIGHT = Leg("rl").in_plane(0.0, 0.0)[1][1]        # m, height of the ankle from the hip with all joints at zero
SERIALS = {f"serial number of the motor in {name}": f"V{JOINTS[name]['node']}"
           for name in ("rl_roll", "rl_pitch", "rl_flexion")}


def error(found, truth):
    """Degrees between two drive angles. Whole turns do not count."""
    return abs(math.degrees(math.remainder(found - truth, math.tau)))


class Hands:
    """Somebody who moves the joints of the limp leg as the program asks."""

    def __init__(self, bench, truth, wrong=()):
        self.bench, self.truth, self.wrong = bench, truth, wrong

    def move(self, question):
        name = next(n for n in self.truth if n in question)
        board = self.bench.person.board
        slot = [n for n, _, _ in board.slots].index(name)

        class Here:
            pass
        Here.board = board
        raw, motor = raw_angles(Here, [slot], 0.2)[0][slot], self.truth[name]
        here = math.degrees(math.remainder(JOINTS[name]["sign"] * motor["direction"] * (raw - motor["drive_zero"]),
                                           math.tau))
        way = -1.0 if name.endswith("pitch") else 1.0       # knee forward, foot outward, leg bent more
        self.bench.world.command(f"hand {name} {here + way * (-12 if name in self.wrong else 12)}")
        board.run(2.0)
        return ""

    def off(self, _):
        for name in self.truth:
            self.bench.world.command(f"hand {name} off")
        self.bench.person.board.run(2.0)
        return ""

    def answers(self):
        return SERIALS | {"let the leg hang still": self.off, "Hold it there": self.move}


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
    result = new_leg.run("zero", answers=SERIALS, prepare=lambda world: world.command("pin all in"))
    assert result["good"], result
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
    assert new_leg.run("zero", answers=SERIALS, prepare=lambda world: world.command("pin all in"))["good"]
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


def test_press(leg):
    result = leg.run("press", plate=STRAIGHT - SOLE_DROP, calibrated=True)
    assert result["good"] and result["passed"], result
    for name, joint in result["joints"].items():
        assert joint["plate_by_motor"] == pytest.approx(1.0, abs=0.12), name


def test_a_plate_that_is_not_there(leg):
    with pytest.raises(Trouble):
        leg.run("press", calibrated=True)


def test_warm(leg):
    result = leg.run("warm", "--window", str(10 / 60), "--minutes", "30", plate=STRAIGHT - SOLE_DROP, calibrated=True,
                     heat_speed=60.0)
    assert result["good"], result
    knee = result["joints"]["rl_flexion"]           # it carries the most
    assert knee["for_good"] > knee["torque"] > 5.0
    assert all(j["for_good"] is None or j["for_good"] > j["torque"] for j in result["joints"].values())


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


@pytest.mark.parametrize(("grows", "slips"), [(0.0, False), (0.06, False), (0.0, True)])
def test_stumble(leg, grows, slips):
    """A bar in front of the foot, and a gauge that shows the play of both joints. It may grow with every hit. Once the
    gauge slips before the first hit, and the program has to notice it."""
    shape, front = Leg("rl"), 0.036
    up = FOOT["sole_radius"] - stumble.OVERLAP
    toe = 0.5 * FOOT["sole_straight"] + math.sqrt(FOOT["sole_radius"] ** 2 - up ** 2)
    play, state = {"pitch": 0.20, "flexion": 0.15}, {"hits": 0, "place": "", "dial": {}, "set": 0}

    def set_gauge(question):
        state["place"] = "knee" if "THIGH" in question else "shank"
        state["set"] += 1
        return ""

    def read_gauge(question):
        board = leg.person.board
        _, pitch, flexion = (board.angle(i) for i in range(3))
        way = 0.5 if "Push there toward" in question else -0.5
        give = {k: math.radians(v + grows * state["hits"]) * way for k, v in play.items()}
        slope = shape.in_plane(pitch, flexion + 1e-5)[1][0] - shape.in_plane(pitch, flexion)[1][0]
        knee, _ = shape.in_plane(pitch - give["pitch"], flexion)
        bent, ankle = shape.in_plane(pitch - give["pitch"], flexion + math.copysign(give["flexion"], slope * way))
        share = state.setdefault("share", 0.020 / (bent[1] - ankle[1]))
        value = 1000 * (knee[0] if state["place"] == "knee" else ankle[0] + share * (bent[0] - ankle[0]))
        # The gauge stands behind the leg: it shows less when the leg goes toward the bar
        slipped = 0.6 if slips and state["set"] == 3 and way > 0 else 0.0
        return f"{state['dial'].setdefault(state['place'], value) - value - slipped:.2f}"

    def listen(_):
        state["hits"] += 1
        return "same"

    answers = {"Set the gauge": set_gauge, "What does the gauge show": read_gauge, "How did it sound": listen,
               "above the upper edge of the bar": "271", "near side in front of that axis": "36"}
    result = leg.run("stumble", "--speeds", "0.25", "1.0", "--hits", "2", answers=answers, calibrated=True,
                     prepare=lambda world: setattr(world, "bar", shape.hip[0] + front - toe))
    assert result["good"], result
    assert result["play_before"]["pitch"] == pytest.approx(0.20, abs=0.02)
    assert result["play_before"]["flexion"] == pytest.approx(0.15, abs=0.02)
    assert ("they should agree better" in leg.person.text) == slips
    if grows:
        assert result["ended_by"]["hits"] == 2 and result["survived"] == 0.0
        assert "THE END OF THE TEST" in leg.person.text
    else:
        assert result["ended_by"] is None and result["survived"] == 1.0
        assert [round(h["speed"], 1) for h in result["hits"]] == pytest.approx([0.3, 0.3, 1.0, 1.0], abs=0.11)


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
