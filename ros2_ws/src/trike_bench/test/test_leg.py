"""The first hind leg on its stand, on the virtual board: which way each joint turns, its zero, the load through the
foot, the stop button, and the bar at the end."""

import math

import pytest
from bench import Bench, Trouble

from trike_bench import foot, rig, stumble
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


def test_stops(leg):
    def prepare(world):
        for i in range(3):
            world.later(6.0 + 9.0 * i, "stop")
            world.later(9.0 + 9.0 * i, "release")

    result = leg.run("stops", "--times", "3", prepare=prepare, calibrated=True)
    assert result["passed"], result
    for trial in result["trials"]:
        assert 0.9 < trial["power_off_s"] < 1.3


def test_stops_while_it_stands(leg):
    """The virtual hip is screwed tight, so the leg stands on nothing. What counts here is the order of things, and that
    the leg gets up from where it lies without power: with its knee on the rubber stop, outside the limits."""
    pitch, flexion = Leg("rl").bend(0.0, SOLE_DROP - STAND["sit"]["hip_over_plate"])
    assert math.degrees(flexion) > JOINTS["rl_flexion"]["soft_deg"][1]

    def press(world):
        for name, angle in (("rl_pitch", pitch), ("rl_flexion", flexion)):
            world.command(f"hand {name} {math.degrees(angle)}")
            world.later(4.5, f"hand {name} off")        # its motors work by now
        for i in range(2):
            world.later(9.0 + 14.0 * i, "stop")
            world.later(12.0 + 14.0 * i, "release")

    result = leg.run("stops", "--standing", "--times", "2", prepare=press, calibrated=True)
    assert result["passed"], result
    run = read(next((leg.folder / "runs").iterdir()))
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
