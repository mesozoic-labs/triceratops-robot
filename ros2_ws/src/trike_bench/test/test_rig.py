"""An evening with one motor on the motor rig: every command, on the virtual board, whose truth is known. Each result
has to be as good as it says itself."""

import dataclasses
import math
import re
import resource

import numpy as np
import pytest
from bench import Bench, Trouble

from trike_bench import first, rig
from trike_bench import link_messages as msg
from trike_bench.board import Board
from trike_bench.log import read
from trike_bench.robot import CONTROL, DRIVES, RIG

DISC = {"steel disc weigh": "3.7615", "mm is it wide": "320", "hole in its middle": "8.4"}
MOTORS = {"x4": 1, "x6": 2}         # and the seed: two motors that differ in direction, scales and rotor


@pytest.fixture(params=MOTORS)
def fresh(request, tmp_path):
    """A motor of which nothing is known yet, but that it is there."""
    bench = Bench(tmp_path, MOTORS[request.param], dut=request.param)
    bench.truth = bench.know(seen=False)
    return bench


@pytest.fixture(params=MOTORS)
def known(request, tmp_path):
    """The same after setup A."""
    bench = Bench(tmp_path, MOTORS[request.param], dut=request.param)
    bench.truth = bench.know("direction", "torque_per_amp", "motion")
    return bench


def limp(bench):
    """After every command, however it ended: no motor holds torque, and the board has taken its permit back."""
    status = bench.world.status
    assert "ACTIVE" not in status and "ARMING" not in status, status
    bench.world.run(2.5)
    assert "contactor open" in bench.world.status.lower() or "CONTACTOR_CLOSED" not in bench.world.status, status


def drive(bench):
    return next(iter(bench.book.content["drives"].values()))


def angle(bench):
    """Degrees that the motor on the rig shows."""
    return float(bench.world.status.split(" dut ")[1].split()[0])


# --- before the first motion ------------------------------------------------------------------------------------------

def test_find(fresh):
    fresh.run("find")
    assert "CAN number  1" in " ".join(fresh.person.heard) and "1 motor found" in fresh.person.text


def test_new_motor_gets_a_name_and_a_number(tmp_path):
    bench = Bench(tmp_path, 3)
    power = {"switch OUTPUT of the 48 V supply off": "supply off", "Switch OUTPUT on": "supply on"}
    bench.run("setup-drive", answers={"serial number on its label": "A-17"}, deeds=power)
    entry = bench.book.content["drives"]["A-17"]
    assert (entry["model"], entry["can_id"], bench.book.content["on_rig"]) == ("X4", 1, "A-17")
    assert "30 01" in entry["as_delivered"]
    bench.run("setup-drive", "--for", "rl_pitch", answers={"serial number on its label": "A-17"}, deeds=power)
    entry = bench.book.content["drives"]["A-17"]
    assert (entry["can_id"], entry["for"]) == (8, "rl_pitch")
    assert "id 8" in bench.world.command("status") or "8" in bench.world.command("status")


def test_two_motors_are_one_too_many(tmp_path):
    bench = Bench(tmp_path, 1, missing=0)
    with pytest.raises(Trouble, match="more than one"):
        bench.run("setup-drive")


@pytest.mark.skipif(not hasattr(msg.Event, "SAME_ID"), reason="this version of the board does not tell it")
@pytest.mark.parametrize("command", ["find", "setup-drive", "first-motion"])
def test_two_new_motors_on_one_cable(tmp_path, command):
    """Both answer to number 1. One sits on the rig, the other one lies on the table."""
    bench = Bench(tmp_path, 1, missing=0)
    bench.know(seen=False)

    def twin(world):
        board = Board(world)
        board.begin()
        board.choose("bench")
        board.run(6.0, lambda: board.ready([0, 1]))
        board.order(0, 2, bytes((0x20, 5, 0, 0, 1, 0, 0, 0)), seconds=2.0)
        for command, seconds in (("supply off", 1.0), ("supply on", 1.0)):
            world.command(command)
            board.run(seconds)
        board.release()

    with pytest.raises(Trouble, match="Two motors answer to the CAN number 1"):
        bench.run(command, prepare=twin)
    limp(bench)


# --- free -------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_direction(tmp_path, seed):
    bench = Bench(tmp_path, seed)
    truth, last = bench.know(), [0.0]

    def looks(_):
        now = angle(bench)
        way, last[0] = "a" if now > last[0] else "c", now
        return way

    result = bench.run("direction", answers={"did it turn": looks})
    assert result["good"] and result["value"] == truth["direction"]
    assert drive(bench)["direction"]["value"] == truth["direction"]
    limp(bench)


def test_somebody_who_mixes_up_the_directions_is_found_out(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know()
    result = bench.run("direction", answers={"did it turn": "a"})
    assert not result["good"] and "direction" not in drive(bench)


@pytest.mark.parametrize(("dut", "seed"), [("x4", 1), ("x4", 2), ("x4", 3), ("x6", 1), ("x6", 2), ("x6", 3)])
def test_first_motion(tmp_path, dut, seed):
    bench = Bench(tmp_path, seed, dut=dut)
    bench.know(seen=False)
    with pytest.raises(Trouble, match="trike_bench first-motion"):
        bench.run("direction")                              # nothing else comes before it
    result = bench.run("first-motion", answers={"Did it scrape": "n"})
    assert result["good"], result["why"]
    assert abs(result["angle_by_speed"] - 1.0) < 0.02 and result["switched_off"] == 3
    assert set(result["rest_after_s"]) == {"torque", "motion"} and max(result["rest_after_s"].values()) < 1.0
    assert "first_motion" in drive(bench)
    limp(bench)


def test_first_motion_of_a_motor_with_a_fault(fresh):
    """Whatever is wrong, nothing is written down, and so nothing else goes on with this motor. An older good run does
    not help it."""
    fresh.know()
    assert not fresh.run("first-motion", answers={"Did it scrape": "y"})["good"]
    bad = fresh.run("first-motion", answers={"Did it scrape": "n"}, prepare=lambda w: w.command("timeout 1 fails"))
    assert not bad["good"] and bad["switched_off"] == 0 and "STOP HERE" in fresh.person.text
    assert "first_motion" not in drive(fresh)
    with pytest.raises(Trouble, match="trike_bench first-motion"):
        fresh.run("quiet")
    limp(fresh)


def test_a_first_run_in_which_something_does_not_fit(tmp_path):
    """No virtual motor breaks its word in these ways, so a good recording is spoiled by hand."""
    bench = Bench(tmp_path, 1)
    bench.know(seen=False)
    bench.run("first-motion", answers={"Did it scrape": "n"})
    good = read(next((tmp_path / "runs").iterdir()))
    assert first.analyze(good)["good"]
    begin = {name: good.marks(name)[-1][0] for name in ("PUSH", "COAST", "TURN")}
    t, angle, speed, missed = (good[name] for name in ("t_us", "actual_pos_rad", "actual_speed_rad_s", "drop_count"))
    still, gone = angle.copy(), angle.copy()
    still[t <= good.marks("COAST")[0][0]] = 0.0                         # no angle beside the orders for its torque
    after = t > begin["COAST"]
    gone[after] += 1e-6 * (t[after] - begin["COAST"])                   # goes on with 1 rad/s after its motion mode
    for spoiled, words in (({"actual_pos_rad": still}, "did not tell its angle"),
                           ({"actual_pos_rad": gone}, r"told to let go \(motion\), it went on"),
                           ({"actual_speed_rad_s": 1.1 * speed}, "0.91 times as far"),
                           ({"drop_count": missed + np.floor(20e-6 * t)}, "answers are missing")):
        result = first.analyze(dataclasses.replace(good, samples=good.samples | spoiled))
        assert not result["good"] and re.search(words, "; ".join(result["why"])), result["why"]


def test_a_motor_that_has_counted_many_turns(fresh):
    """Its motion mode knows only two turns. Beyond them the board works without that mode, and nobody would notice."""
    def far_away(world):
        world.command("hand dut 3000")
        world.run(20.0)                 # until the hand has it there and it stands still
        world.command("hand dut off")
        world.run(0.5)

    result = fresh.run("first-motion", answers={"Did it scrape": "n"}, prepare=far_away)
    assert result["good"], result["why"]
    assert "It turns back first" in fresh.person.text


def test_program_that_was_held_up(fresh):
    """The computer sleeps for three seconds before the motor starts. The board has forgotten the motor by then."""
    def slow(_):
        fresh.world.run(3.0)
        return "yes"

    with pytest.raises(Trouble, match="held up for 3 seconds"):
        fresh.run("first-motion", answers={"Type yes": slow})
    assert fresh.run("first-motion", answers={"Did it scrape": "n"})["good"]


def test_power_was_gone_while_a_person_was_asked(fresh):
    """Somebody presses the red button and then START again. The board has forgotten the motor by then."""
    def pressed(_):
        for command, seconds in (("stop", 2.0), ("release", 1.0), ("start", 3.0)):
            fresh.world.command(command)
            fresh.person.board.run(seconds)
        return "yes"

    with pytest.raises(Trouble, match="had no power for a moment"):
        fresh.run("first-motion", answers={"Type yes": pressed})


def test_long_timeout_for_the_makers_program(fresh):
    fresh.run("setup-drive", "--long-timeout", answers={"serial number on its label": "A-17"})
    assert "1000 ms after the last command" in fresh.person.text
    result = fresh.run("first-motion", answers={"Did it scrape": "n"})
    assert result["switched_off"] == 3                      # the board has shortened it again


def turned_by_hand(bench, degrees):
    """What a person does behind the sheet while the power is off."""
    def deed(_):
        world, board = bench.world, bench.person.board
        world.command("stop")
        board.run(2.0)
        world.command(f"hand dut {angle(bench) + degrees}")
        board.run(1.5)
        world.command("hand dut off")
        board.run(0.5)
        return ""
    return deed


POWER_CUTS = {"supply off, wait": "supply off", "Switch OUTPUT on": "supply on", "Turn the red button back": "release"}


def test_remember(fresh):
    fresh.know()
    result = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 100)}, deeds=POWER_CUTS)
    assert result["good"] and result["after_power_cut_deg"] < 0.1
    assert result["turned_by_hand_deg"] == pytest.approx(100, abs=3)
    limp(fresh)
    bad = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 100), "pencil line meet": "n"},
                    deeds=POWER_CUTS)
    assert not bad["good"] and "IT FORGETS WHERE IT STANDS" in fresh.person.text
    lazy = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 5)}, deeds=POWER_CUTS)
    assert "too little" in " ".join(lazy["why"])


def test_quiet(known):
    result = known.run("quiet", answers={"What did you hear": "1"})
    assert result["good"], result
    assert result["even"] and result["quiet"]
    assert not known.run("quiet", answers={"What did you hear": "3"})["quiet"]


# --- setup A ----------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("seed", [1, 2, 5])
def test_torque_constant_and_scaling(tmp_path, seed):
    kind = {1: "x4", 2: "x6", 5: "x4"}[seed]
    bench = Bench(tmp_path, seed, dut=kind)
    truth = bench.know("direction")
    result = bench.run("torque-constant", bench="arm")
    assert result["good"], result["why"]
    assert abs(result["value"] - truth["torque_per_amp"]) < max(result["error"], 0.01 * truth["torque_per_amp"])
    bench.run("scaling", bench="arm", answers={"How does the rig stand": "A"})
    bench.run("scaling", answers={"How does the rig stand": "free"})
    motion = drive(bench)["motion"]
    for name in ("position_range", "velocity_range", "kp_max", "kd_max", "torque_range"):
        assert motion[name] == pytest.approx(truth[f"motion_{name}"], rel=0.04), name
    assert sorted(motion["decided"]) == ["kd_max", "kp_max", "position_range", "torque_range", "velocity_range"]
    # and now the board opens the full limits
    again = bench.run("torque-constant", bench="arm")
    assert 3 * CONTROL["bringup_limits"]["torque"] < again["most"] <= RIG["most_torque"][kind.upper()]
    limp(bench)


def test_wrong_direction_shows_at_the_arm(tmp_path):
    bench = Bench(tmp_path, 1)
    truth = bench.know()
    book = bench.book
    drive_ = next(iter(book.content["drives"].values()))
    drive_["direction"] = {"value": -truth["direction"]}
    book.save()
    with pytest.raises(Trouble, match="up|direction|backward"):
        bench.run("torque-constant", bench="arm")
    assert "torque_per_amp" not in drive(bench)
    limp(bench)


def test_delay(known):
    result = known.run("delay", "--steps", "60", bench="arm")
    assert result["good"], result["why"]
    # What the board can see ends with the reply's last bit, 0.13 ms after the torque was measured in the drive.
    assert result["cable_to_torque_ms"]["middle"] == pytest.approx(1e3 * known.truth["command_delay"] + 0.13, abs=0.35)


def test_hold(known):
    for place in ("built", "out", "in"):
        result = known.run("hold", "--window", str(10 / 60), bench="arm", heat_speed=60.0,
                           answers={"upper rod end sit": place, "What does the supply show now": "1.0"})
        assert result["good"], result
    assert set(result["positions"]) == {"built", "out", "in"}
    assert drive(known)["hold"]["for_good"] == result["worst_for_good"]
    assert 4.0 < result["worst_for_good"] < 20.0
    limp(known)


# --- the load cell ----------------------------------------------------------------------------------------------------

def test_load_cell(tmp_path, monkeypatch):
    """The virtual rig has no hook. So the weights are added to what its load cell says."""
    bench, hanging, feels = Bench(tmp_path), [0.0], rig.reading

    def reading(s, seconds):
        mean, spread = feels(s, seconds)
        return mean + hanging[0] * 9.80665 / 250.0, spread

    def hang(kilograms):
        def deed(_):
            hanging[0] = kilograms
            return str(kilograms)
        return deed

    monkeypatch.setattr(rig, "reading", reading)
    with pytest.raises(Trouble, match="not been calibrated yet"):
        bench.run("load-cell", "--zero")
    result = bench.run("load-cell", answers={"Weigh about 5 kg": hang(5.02), "Weigh about 10 kg": hang(9.87),
                                             "Weigh about 20 kg": hang(20.31), "Take the weight off": hang(0.0)})
    assert result["good"], result["why"]
    assert result["newton_per_mV_per_V"] == pytest.approx(250.0, rel=2e-3)
    assert "CONTACTOR_CLOSED" not in bench.world.status
    again = bench.run("load-cell", "--zero")
    assert again["good"] and abs(again["moved_N"]) < 0.5
    hanging[0] = 1.0                    # as if somebody had pulled too hard at it
    worse = bench.run("load-cell", "--zero")
    assert not worse["good"] and "overloaded" in worse["why"][0]
    assert bench.book.content["load_cell"]["zero"] == pytest.approx(again["zero"])


# --- the disc and the brake -------------------------------------------------------------------------------------------

def test_first_braking_and_inertia(known):
    for bench, setup in (("free", "free"), ("disc", "B")):
        braking = known.run("first-braking", bench=bench, answers={"How does the rig stand": setup})
        assert braking["good"], braking
        print(setup, [(round(r["rpm"]), round(r["rise"], 2)) for r in braking["steps"]])
        inertia = known.run("inertia", bench=bench, answers={"How does the rig stand": setup} | DISC)
        assert inertia["good"], inertia["why"]
    truth = known.truth["inertia"]
    assert abs(inertia["rotor"] - truth) < max(inertia["rotor_error"], 0.04 * truth)
    assert drive(known)["rotor_inertia"]["value"] == inertia["rotor"]
    limp(known)
    result = known.run("speed", bench="disc")
    assert result["good"], result["why"]
    kind = drive(known)["model"]
    assert result["highest_rpm"] == pytest.approx(DRIVES[kind]["speed_limit_rpm"], rel=0.05)
    limp(known)


def test_first_braking_by_button(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("first-braking", "--button", "--to", "10", bench="disc",
                       answers={"How does the rig stand": "B"},
                       deeds={"PRESS THE RED BUTTON": "stop", "Turn the red button back": "release"})
    assert result["good"], result


def test_brake(known):
    result = known.run("brake", bench="brake", brake=5.0, answers={"Turn the nut": ""})
    assert result["good"], result["why"]
    assert len(result["speeds"]) == 8
    for row in result["speeds"]:
        assert abs(row["torque"]) == pytest.approx(5.0, rel=0.08) and row["torque"] * row["wanted_rpm"] > 0
        assert row["torque_per_amp"] < known.truth["torque_per_amp"]        # while it turns, friction takes its part


# --- the end, whatever it is ------------------------------------------------------------------------------------------

@pytest.mark.parametrize("trouble", ["stop", "usb out", "unplug 1", "adapter off", "supply off", "ctrl-c", "crash",
                                     "disk full"])
def test_every_end_is_a_safe_one(tmp_path, trouble):
    """Something happens in the middle of a turn. The program must end with a sentence for a person, the motor limp."""
    bench = Bench(tmp_path, 1)
    bench.know()
    soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)

    def prepare(world):
        if trouble not in ("ctrl-c", "crash", "disk full"):
            return world.later(6.0, trouble)
        real = world.read

        def read():
            if world.now() > 6.0:
                world.read = real
                if trouble != "disk full":
                    raise KeyboardInterrupt if trouble == "ctrl-c" else ZeroDivisionError
                resource.setrlimit(resource.RLIMIT_FSIZE, (1000, hard))     # no file grows any more
            return real()
        world.read = read

    expected = {"ctrl-c": KeyboardInterrupt, "crash": ZeroDivisionError}.get(trouble, Trouble)
    try:
        with pytest.raises(expected, match="recording" if trouble == "disk full" else None) as caught:
            bench.run("first-motion", answers={"Did it scrape": "n"}, prepare=prepare)
    finally:
        resource.setrlimit(resource.RLIMIT_FSIZE, (soft, hard))
    assert bench.world.now() < 12.0             # at once, not after the last turn
    assert "direction" not in drive(bench)
    if expected is Trouble:
        assert len(str(caught.value)) > 15
    bench.world.run(3.0)
    before = angle(bench)
    bench.world.run(1.0)
    assert abs(angle(bench) - before) < 1.0, bench.world.status
    assert msg.State.ACTIVE.name not in bench.world.status


def test_a_file_of_the_virtual_board_is_refused_on_a_real_one(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know()
    book = bench.book
    book.content["synthetic"] = False
    book.save()
    with pytest.raises(Trouble, match="virtual"):
        bench.run("find")


def test_nobody_says_yes(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know()
    with pytest.raises((Trouble, KeyboardInterrupt)):
        bench.run("first-motion", answers={"Type yes": "no"})
    assert not list((tmp_path / "runs").glob("*/result.yaml"))
    assert math.isclose(angle(bench), 0.0, abs_tol=1.5)
