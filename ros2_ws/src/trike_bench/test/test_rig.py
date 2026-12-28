# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""An evening with one motor on the motor rig: every command, on the virtual board, whose truth is known. Each result
has to be as good as it says itself."""

import dataclasses
import math
import re
import resource
from pathlib import Path

import numpy as np
import pytest
from bench import Bench, Script, Trouble

from trike_bench import cli, delay, disc, drives, first, heat, hold, report, rig
from trike_bench import link_messages as msg
from trike_bench.board import HAND_IN, REASONS, Board, why
from trike_bench.log import Run, read
from trike_bench.robot import CONTROL, DRIVES, RIG

DISC = {"steel disc weigh": "3.7615", "mm is it wide": "320", "hole in its middle": "8.4", "mm is it thick": "5.98"}
MOTORS = {"x4": 1, "x6": 2}         # and the seed: two motors that differ in direction, scales and rotor
MOVING = {"first-motion": "A", "direction": "A", "remember": "A", "torque-constant": "A", "scaling": "A", "gear": "A",
          "delay": "A", "hold": "A", "quiet": "A", "first-braking": "B", "inertia": "free", "speed": "B", "brake": "C",
          "stops": "A"}             # every command that gives a motor torque, and the setup that these tests answer
PLACE = {"A": "arm", "B": "disc", "C": "brake", "free": "free"}
POWER_CUTS = {"supply off, wait": "supply off", "Switch OUTPUT on": "supply on", "Turn the red button back": "release"}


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


def ampere(bench, result):
    """What an ampere really made while the motor was as warm as the result says: warm magnets give less."""
    return bench.real["kt"] * (1.0 + bench.real["kt_warm"] * (result["motor_C"] - 25.0))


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
    assert "The motor has the number 8 now." in bench.person.text
    assert bench.person.text.endswith(f'{HAND_IN} Then write "CAN 8" on the motor.')


def test_a_new_motor_with_the_name_of_an_old_one(tmp_path):
    """Its entry would open the full limits, with another motor's direction, for a motor that has never let go."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    names = iter(["V1", "V2"])
    bench.run("setup-drive", answers={"serial number on its label": lambda _: next(names), "Is it the same one": "n"})
    assert "knows a motor V1 already, with first-motion (2026-01-01)" in bench.person.text
    assert bench.book.content["on_rig"] == "V2" and not bench.book.known("V2")
    assert not msg.SlotFlag(bench.book.message(0, 1, "V2", zero=0.0).flags) & msg.SlotFlag.TORQUE_CONFIRMED
    with pytest.raises(Trouble, match=r"motor V2 \(X4, CAN number 1\) lets go"):
        bench.run("torque-constant", bench="arm")
    bench.run("setup-drive", answers={"serial number on its label": "V1"})
    assert bench.book.content["on_rig"] == "V1" and "torque-constant" in bench.book.known("V1")


def test_another_program_inside_the_motor(tmp_path):
    """After that nothing is true any more that was measured before."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    book = bench.book
    book.content["drives"]["V1"]["version"] = 2020010101
    book.save()
    with pytest.raises(Trouble, match="not the motor that you believe"):
        bench.run("direction")
    bench.run("setup-drive", answers={"serial number on its label": "V1"})
    assert not bench.book.known("V1") and "nothing that was measured before counts" in bench.person.text


@pytest.mark.parametrize("command", MOVING)
def test_every_command_says_which_motor_it_believes_to_have(tmp_path, command):
    """No motor tells its serial number. Only the person can see that another one sits on the rig."""
    bench = Bench(tmp_path, 1, dut="x4")
    bench.know("direction", "torque_per_amp", "motion")
    setup, place = MOVING[command], PLACE[MOVING[command]]
    try:                                                    # quiet and remember move only after a question of their own
        bench.run(command, bench=place, answers={"How does the rig stand": setup, "Type yes": "no",
                                                 "(y or n)": "n"} | DISC)
    except (Trouble, KeyboardInterrupt):
        pass
    before = bench.person.text.split("Type yes")[0]
    assert re.search(r"motor V1 \(X4, CAN number 1\)", before), before
    # And if the wrong kind of motor sits there, its own name gives it away
    with pytest.raises(Trouble, match="had the name X4-P36-36-E-L, this one has X6-P20-"):
        bench.run(command, bench=place, dut="x6", answers={"How does the rig stand": setup} | DISC)
    limp(bench)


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


@pytest.mark.parametrize(("dut", "sku"), [("x4", "RMD-X4-P36-36-E-L"), ("x6", "RMD-X6-P20-60-E")])
def test_the_label_is_asked_for_by_its_whole_type(tmp_path, dut, sku):
    """The name that an X6 tells is the same for a weaker one, whose results would not count."""
    bench = Bench(tmp_path, dut=dut)
    who = {"serial number on its label": "A1"}
    with pytest.raises(Trouble, match=f"are for the {sku}"):
        bench.run("setup-drive", answers=who | {f"Does its label say {sku}": "n"})
    assert "A1" not in bench.book.content["drives"]
    bench.run("setup-drive", answers=who)
    assert bench.book.drive("A1")["model"] == dut.upper() and bench.book.on_rig() == "A1"
    limp(bench)


def test_a_name_that_the_board_does_not_know(tmp_path, monkeypatch):
    """The motor may be fine, but it gets the limits of the smallest one, whatever its label says."""
    monkeypatch.setattr(drives, "name_of", lambda *_: "NEW-7")
    bench = Bench(tmp_path, dut="x6")
    bench.run("setup-drive", answers={"serial number on its label": "A1", "What does its label say": "X6"})
    assert bench.book.drive("A1")["label_read"] and bench.book.drive("A1")["model"] == "X6"
    said = bench.person.text
    assert "does not know the name 'NEW-7'. That is no fault of the motor" in said
    assert "3 N·m until it is calibrated, 21 N·m later" in said and "firmware/core/src/rmd.cpp" in said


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
    result = bench.run("first-motion")
    assert result["good"], result["why"]
    assert abs(result["angle_by_speed"] - 1.0) < 0.02 and result["switched_off"] == 3
    assert set(result["rest_after_s"]) == {"torque", "motion"} and max(result["rest_after_s"].values()) < 1.0
    assert "first_motion" in drive(bench)
    limp(bench)


def test_first_motion_of_a_motor_with_a_fault(fresh):
    """Whatever is wrong, nothing is written down, and so nothing else goes on with this motor. An older good run does
    not help it."""
    fresh.know()
    assert not fresh.run("first-motion", answers={"Did it turn evenly": "n"})["good"]
    bad = fresh.run("first-motion", prepare=lambda w: w.command("timeout 1 fails"))
    assert not bad["good"] and bad["switched_off"] == 0 and "STOP HERE" in fresh.person.text
    assert "first_motion" not in drive(fresh)
    with pytest.raises(Trouble, match="trike_bench first-motion"):
        fresh.run("quiet")
    limp(fresh)


def test_what_a_motor_has_done_wrong_is_not_forgotten(tmp_path):
    """Twice it did not switch itself off. The third time it did, by itself, and it got its full torque."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    for _ in range(2):
        bench.run("first-motion", prepare=lambda w: w.command("timeout 1 fails"))
    assert bench.run("first-motion")["good"]                    # a good minute, and nobody has changed anything
    assert "it went on turning when the board fell silent. What have you changed since then?" in bench.person.text
    assert "THE TROUBLE STAYS OPEN" in bench.person.text
    book = bench.book
    assert "first_motion" not in drive(bench) and len(book.troubles("V1", still_open=True)) == 2
    assert not msg.SlotFlag(book.message(0, 1, "V1", zero=0.0).flags) & msg.SlotFlag.TORQUE_CONFIRMED
    with pytest.raises(Trouble, match="this went wrong with motor V1.*Nothing else before that is cleared up"):
        bench.run("quiet")
    assert report.report(book, tmp_path / "runs", cli.COMMANDS).count("STILL OPEN") == 2
    bench.run("first-motion", answers={"What have you changed": "a new plug on the CAN cable"})
    assert "first_motion" in drive(bench) and not bench.book.troubles("V1", still_open=True)
    text = report.report(bench.book, tmp_path / "runs", cli.COMMANDS)
    assert text.count("a new plug on the CAN cable") == 2 and "STILL OPEN" not in text


@pytest.mark.parametrize("friction", [0.10, 0.13])
def test_a_heavy_rotor_that_turns_easily_is_no_fault(tmp_path, friction):
    """It coasts longer than the board is silent. That looked like a motor that does not switch itself off."""
    bench = Bench(tmp_path, 1, real={"inertia": 0.106, "friction": friction})
    bench.know(seen=False)
    result = bench.run("first-motion")
    assert result["good"] and result["switched_off"] == 3, result["why"]
    bad = bench.run("first-motion", prepare=lambda w: w.command("timeout 1 fails"))
    assert not bad["good"] and bad["switched_off"] == 0


def test_a_first_run_in_which_something_does_not_fit(tmp_path):
    """No virtual motor breaks its word in these ways, so a good recording is spoiled by hand."""
    bench = Bench(tmp_path, 1)
    bench.know(seen=False)
    bench.run("first-motion")
    good = read(next((tmp_path / "runs").iterdir()))
    assert first.analyze(good)["good"]
    begin = {name: good.marks(name)[-1][0] for name in ("PUSH", "COAST", "TURN")}
    t, angle, speed, missed = (good[name] for name in ("t_us", "actual_pos_rad", "actual_speed_rad_s", "drop_count"))
    still, gone, just = angle.copy(), angle.copy(), angle.copy()
    end = good.marks("COAST_END")[-1][0]
    just[(t > begin["COAST"]) & (t < end - 0.24e6)] -= 0.1              # comes to rest 0.24 s before the end
    assert first.analyze(dataclasses.replace(good, samples=good.samples | {"actual_pos_rad": just}))["good"]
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

    result = fresh.run("first-motion", prepare=far_away)
    assert result["good"], result["why"]
    assert "It turns back first" in fresh.person.text


def test_program_that_was_held_up(fresh):
    """The computer sleeps for three seconds before the motor starts. The board has forgotten the motor by then."""
    def slow(_):
        fresh.world.run(3.0)
        return "yes"

    with pytest.raises(Trouble, match="held up for 3 seconds"):
        fresh.run("first-motion", answers={"Type yes": slow})
    assert fresh.run("first-motion")["good"]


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
    result = fresh.run("first-motion")
    assert result["switched_off"] == 3                      # the board has shortened it again


def turned_by_hand(bench, degrees):
    """What a person does behind the sheet while the power is off."""
    def deed(_):
        world, board = bench.world, bench.person.board
        world.command(f"hand dut {angle(bench) + degrees}")
        board.run(1.5)
        world.command("hand dut off")
        board.run(0.5)
        return ""
    return deed


def test_remember(fresh):
    fresh.know()
    result = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 100)}, deeds=POWER_CUTS)
    assert result["good"] and result["after_power_cut_deg"] < 0.1
    assert result["turned_by_hand_deg"] == pytest.approx(100, abs=3)
    limp(fresh)
    bad = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 100), "pencil line meet": "n"},
                    deeds=POWER_CUTS)
    assert not bad["good"] and "IT DOES NOT KNOW HOW FAR IT WAS TURNED" in fresh.person.text
    lazy = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 5), "from 12 to 3": "n"},
                     deeds=POWER_CUTS)
    assert not lazy["lost_count"] and "not turned far enough" in " ".join(lazy["why"])


def test_remember_and_somebody_quick(tmp_path):
    """One types Enter when the power is back already. The other one types it before he has done anything."""
    bench = Bench(tmp_path, 1)
    bench.know()

    def everything(question):
        turned_by_hand(bench, 100)(question)
        bench.world.command("release")
        bench.person.board.run(4.0)
        return ""
    result = bench.run("remember", answers={"by about a quarter": everything}, deeds=POWER_CUTS)
    assert result["good"] and result["turned_by_hand_deg"] == pytest.approx(100, abs=3)
    with pytest.raises(Trouble, match="Nobody pressed the red button"):
        bench.run("remember", deeds=POWER_CUTS | {HAND_IN: "help"})
    assert "Lift the sheet out" not in bench.person.text
    assert not bench.book.troubles()


def test_a_motor_that_loses_count_without_power(fresh):
    """It knows only the place of its rotor then, and that comes round every 10 degrees (X4) or 18 (X6)."""
    fresh.know()
    fresh.real["rotor_only"] = 1.0
    result = fresh.run("remember", answers={"by about a quarter": turned_by_hand(fresh, 90), "pencil line meet": "n"},
                       deeds=POWER_CUTS)
    assert result["turned_by_hand_deg"] < 20.0 and result["lost_count"] and not result["good"]
    assert "It lost count of its turns" in result["why"][0] and "Take it again" not in fresh.person.text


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
    assert abs(result["value"] - ampere(bench, result)) < result["error"] < 0.05 * result["value"]
    assert result["friction"] == pytest.approx(0.5 * (1.0 + bench.real["friction_minus"]) * bench.real["friction"], abs=0.1)
    bench.run("scaling", bench="arm", answers={"How does the rig stand": "A"})
    bench.run("scaling", answers={"How does the rig stand": "free"})
    motion = drive(bench)["motion"]
    for name in ("position_range", "velocity_range", "kp_max", "kd_max", "torque_range"):
        assert motion[name] == pytest.approx(truth[f"motion_{name}"], rel=0.02), name
    assert sorted(motion["decided"]) == ["kd_max", "kp_max", "position_range", "torque_range", "velocity_range"]
    # and now the board opens the full limits
    again = bench.run("torque-constant", bench="arm")
    assert 3 * CONTROL["bringup_limits"]["torque"] < again["most"] <= 1.03 * RIG["most_torque"][kind.upper()]
    assert abs(again["value"] - ampere(bench, again)) < again["error"] < 0.025 * again["value"]     # 1.5 % is the scale's
    limp(bench)


@pytest.mark.parametrize(("dut", "real"), [
    ("x4", {"friction": 0.19, "friction_static": 1.48, "friction_minus": 1.02, "friction_load": 0.028}),
    ("x4", {"friction": 0.41, "friction_static": 1.18, "friction_minus": 1.03, "friction_load": 0.022, "inertia": 0.067}),
    ("x6", {"friction": 1.8, "friction_static": 1.4, "friction_minus": 1.2, "friction_load": 0.02})])
def test_friction_of_a_gear_that_sticks(tmp_path, dut, real):
    """What it holds and how far it slips both grow with the load. The program mixed them up and told 0.00 instead of
    0.19 N·m. With the full torque a gear may stick at the top only. Then what it holds at zero was a guess: 0.71 instead
    of 0.42."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut, real=real)
    bench.know("direction", "torque_per_amp", "motion")
    result, truth = bench.run("torque-constant", bench="arm"), 0.5 * real["friction"] * (1.0 + real["friction_minus"])
    assert result["good"], result["why"]
    assert abs(result["friction"] - truth) < result["friction_error"] < 0.03 + 0.3 * truth
    assert result["holds"] == pytest.approx(truth * real["friction_static"], rel=0.1)
    assert drive(bench)["torque_per_amp"]["friction_error"] == pytest.approx(result["friction_error"])


@pytest.mark.parametrize(("dut", "less"), [("x4", 0.10), ("x6", 0.03)])
def test_a_motor_that_gets_weaker_under_load(tmp_path, dut, less):
    """`less`: the share that an ampere makes less at 21 N·m. It was told as a tenth of that, and the value for small
    torques, which count in most of a walk, lay outside its error."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut, real={"saturation": less})
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("torque-constant", bench="arm")
    assert result["good"], result["why"]
    small, top = ampere(bench, result), ampere(bench, result) * (1.0 - less * (result["most"] / 21.0) ** 2)
    assert abs(result["value"] - small) < result["error"] and abs(result["value"] - top) < result["error"]
    assert result["small"] == pytest.approx(small, rel=0.01)
    assert result["bends_percent"] == pytest.approx(100.0 * (top / small - 1.0), abs=1.5)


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
    """An ordinary gear winds itself up through its friction and its play. That must not look like delay."""
    result = known.run("delay", "--steps", "60", bench="arm")
    assert result["good"], result["why"]
    # What the board can see ends with the reply's last bit, 0.13 ms after the torque was measured in the drive.
    late = result["cable_to_torque_ms"]["middle"] - 1e3 * known.truth["command_delay"] - 0.13
    assert 0.0 < late < delay.LATER_MS
    assert result["within_limit"] is True


@pytest.mark.parametrize(("ms", "jitter"), [(1.5, 4.0), (5.0, 5.0)])
def test_a_motor_that_answers_now_sooner_and_now_later(tmp_path, ms, jitter):
    """The mean of such steps looks like a slower arm. That made 99 of 100 steps look up to 1.2 ms faster than they are,
    and turned the decision about the 10 ms around."""
    bench = Bench(tmp_path, 1, real={"delay": ms / 1000, "jitter": jitter / 1000})
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("delay", "--steps", "100", bench="arm")
    draw = np.random.default_rng(1).uniform(0.0, jitter, (40000, 12)) - 2.0 * np.arange(12)     # a frame every 2 ms, and
    real = ms + np.maximum(draw.max(axis=1), draw[:, 0]) + 0.16                                 # none overtakes another
    late = result["cable_to_torque_ms"]["p99"] - np.percentile(real, 99)
    assert -0.25 < late < delay.LATER_MS                    # the slowest of 100 steps, and not of 40,000
    assert result["low_ms"] < result["program_to_torque_ms"]["p99"] < result["high_ms"]


@pytest.mark.parametrize(("p99", "said"), [(9.7, "met."), (9.9, "too close to call."), (11.1, "too close to call."),
                                           (11.3, "NOT MET.")])
def test_the_verdict_on_the_delay(p99, said):
    times = dict.fromkeys(("middle", "p95", "p99", "longest"), p99)
    result = {"steps": 200, "swing_Hz": 60.0, "arm_ms": 1.0, "clock_error_ms": 0.2} | delay.verdict(p99, 0.2)
    result |= dict.fromkeys(("program_to_cable_ms", "cable_to_torque_ms", "program_to_torque_ms"), times)
    assert f"(decision D9): {said}" in " ".join(delay.say(result))


def by_hand(real, good, tau=15.0, dut="x4"):
    """The heat of a motor that holds `good` N·m for good, on a plate that needs tau minutes."""
    heat, inside, outside, ohm = {"x4": (200.0, 1.5, 4.1, 0.4), "x6": (450.0, 1.0, 2.4, 0.41)}[dut]
    amps = good / (1.8 if dut == "x4" else 2.1)
    watts = 1.5 * amps ** 2 * ohm * (1.0 + real["copper"] * (real["air"] + RIG["needed"]["motor_rise"] - 25.0))
    return {"loss": RIG["needed"]["motor_rise"] / (inside + outside) / watts, "case_heat": tau * 60.0 / outside / heat}


FAST = ("--heat-speed", "100")
TURNS = {"built": 0.0, "out": 0.00125, "in": -0.00125}      # m, of the upper rod end


def hold_in(bench, place, real, **more):
    return bench.run("hold", *FAST, bench="arm", heat_speed=100.0, answers={"upper rod end sit": place},
                     real=real | {"rod_out": TURNS[place]}, **more)


@pytest.mark.parametrize("dut, good", [("x4", 7.6), ("x6", 10.2)])
def test_hold(tmp_path, dut, good):
    """Friction from 0.6 N·m on, and a plate that is still getting warmer at the end: the truth lies inside the error."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut)
    bench.know("direction", "torque_per_amp", "motion")
    real = by_hand(bench.real, good, dut=dut)
    for place in TURNS:
        result = hold_in(bench, place, real)
        assert result["good"], result["why"]
        assert result["low"] < good < result["high"], (result["low"], result["high"])
        assert result["high"] - result["low"] < 0.25 * good
        assert result["friction"] == pytest.approx(bench.real["friction"], rel=0.35, abs=0.1)
    assert set(result["positions"]) == set(TURNS) and not result["missing"]
    assert drive(bench)["hold"]["for_good"] == pytest.approx(min(p["for_good"] for p in result["positions"].values()))
    kept = drive(bench)["hold"]
    assert kept["low"] < kept["measured_low"] - 0.7 * hold.UNSEEN[dut.upper()] * kept["for_good"]     # `warm` needs both
    assert "robot of 18.5 kg" in " ".join(result["verdict"])
    assert "45 °C" in bench.person.text         # before anybody touches the rod end
    limp(bench)


@pytest.mark.parametrize(("dut", "good"), [("x4", 8.0), ("x6", 10.2)])
def test_the_motors_own_thermometer_stands_still(tmp_path, dut, good):
    """The board and `hold` both go by it. For 90 minutes it said 25 °C, while the winding of the X6 got to 244."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut, real={"sensor_moves": 0.0})
    bench.know("direction", "torque_per_amp", "motion")
    with pytest.raises(Trouble, match="OWN THERMOMETER SEEMS WRONG.*speak against it.*limp now"):
        hold_in(bench, "built", by_hand(bench.real, good, dut=dut))
    assert bench.world.present["winding"] < 70.0
    limp(bench)


@pytest.mark.parametrize("number", [1, 2, 3])
def test_a_thermistor_without_a_number(tmp_path, number):
    """Without the room `hold` had no answer after 90 minutes, and without the others nobody watches the motor."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    with pytest.raises(Trouble, match=f"Thermistor {number}, .*XM: {number} and XD4: {number + 4}.*Nothing has moved"):
        hold_in(bench, "built", by_hand(bench.real, 8.0) | {"thermistor_off": number})
    # And in the middle of the hour
    with pytest.raises(Trouble, match=f"Thermistor {number}, .*The motor is limp, and it is hot"):
        hold_in(bench, "built", by_hand(bench.real, 8.0),
                prepare=lambda world: world.later(12.0, f"set thermistor_off {number}"))
    limp(bench)


def swapped(monkeypatch, one: int, other: int) -> None:
    """The leads of two thermistors sit in each other's terminals."""
    plain = Board._take

    def take(self, packet):
        if (warm := getattr(packet.message, "case_temperature", None)) is not None:
            warm[one - 1], warm[other - 1] = warm[other - 1], warm[one - 1]
        return plain(self, packet)

    monkeypatch.setattr(Board, "_take", take)


def test_two_thermistors_that_have_changed_places(tmp_path, monkeypatch):
    """They look alike. With 2 and 3 swapped `hold` was 12 to 19 % too good, and that decides about the larger motor."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    real = by_hand(bench.real, 9.9, tau=8.0)
    with monkeypatch.context() as wrong:
        swapped(wrong, 2, 3)
        with pytest.raises(Trouble, match="Number 2 gets warm, and you hold number 3, the one in the air.*step 13"):
            hold_in(bench, "built", real)
        assert "presses on the locked arm" not in bench.person.text
    with pytest.raises(Trouble, match="No thermistor got 2 K warmer"):          # or somebody holds only the lead
        bench.run("hold", *FAST, bench="arm", heat_speed=100.0, real=real, deeds={"end of thermistor 3": "finger off"})
    hold_in(bench, "built", real)
    assert "number 3 gets warm. Let go of it." in bench.person.text
    # Later somebody has the wires off once more. Nobody is asked to hold anything this time
    for one, other in ((2, 3), (1, 2), (1, 3)):
        with monkeypatch.context() as wrong:
            swapped(wrong, one, other)
            with pytest.raises(Trouble, match="one has come off, or two have changed places.*limp now|"
                                              "Thermistor 3, in the air, shows .* cannot be right.*is limp"):
                hold_in(bench, "out", real)
        assert "take the end of thermistor" not in bench.person.text
        limp(bench)


def test_a_thermistor_that_the_motor_warms(tmp_path, monkeypatch):
    """It hangs above the motor and climbs. A little goes into the error, more than 4 K and the run does not count."""
    assert not hold.misplaced((52.0, 38.0, 25.0), 24.0) and not hold.misplaced((38.0, 37.0, 27.9), 24.0)
    assert "from 24 to 29 °C" in hold.misplaced((52.0, 38.0, 29.0), 24.0)
    for warm in ((52.0, 25.0, 38.0), (38.0, 52.0, 25.0), (25.0, 38.0, 52.0), (25.0, 38.0, 25.0), (52.0, 25.0, 25.0)):
        assert "one has come off, or two have changed places" in hold.misplaced(warm, 24.0)
    answer = hold.heat.ForGood(8.0, 7.9, 8.1, 53.0, 20.0, True, "")
    (low, high), (lower, same) = (hold.ends("X4", answer, 0.01, share) for share in (0.0, 0.08))
    assert same == high == pytest.approx(8.13, abs=0.01) and low == pytest.approx(7.63, abs=0.01)
    assert lower == pytest.approx(7.41, abs=0.01)
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    plain = Board._take

    def take(self, packet):
        if (warm := getattr(packet.message, "case_temperature", None)) is not None:
            warm[2] += 0.35 * (warm[1] - warm[2])
        return plain(self, packet)

    monkeypatch.setattr(Board, "_take", take)
    with pytest.raises(Trouble, match="Thermistor 3, in the air, has climbed.*does not count"):
        hold_in(bench, "built", by_hand(bench.real, 8.0, tau=8.0))
    limp(bench)


def test_practice_does_not_count(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("hold", *FAST, "--minutes", "12", bench="arm", heat_speed=100.0, real=by_hand(bench.real, 8.0),
                       answers={"upper rod end sit": "built"})
    assert not result["good"] and "practice" in result["why"][0] and "hold" not in drive(bench)
    assert "12 minutes and does not count: it is only practice" in bench.person.text


def test_a_fan_in_the_room(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    with pytest.raises(Trouble, match="air has to stand still.*Nothing has moved"):
        bench.run("hold", *FAST, bench="arm", heat_speed=100.0, answers={"Is the air still": "n"})


@pytest.mark.parametrize("typed", ["12", "0.2"])
def test_amperes_that_cannot_be_right(tmp_path, typed):
    """Asked for once more, and then nobody uses them. 12 A would have made a plate that loses ten times the heat."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("hold", *FAST, bench="arm", heat_speed=100.0, real=by_hand(bench.real, 9.9, tau=8.0), answers={
        "upper rod end sit": "built", "did you write down last": typed, "Look at your note": typed})
    assert result["good"] and "watts" not in result and "nobody uses these amperes" in bench.person.text


def test_a_motor_that_tells_a_current_while_it_is_limp(tmp_path):
    """Nobody knows whether a real one is as wrong while it works. So it goes into the error, and nothing is corrected."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    real = by_hand(bench.real, 9.9, tau=8.0)
    one = hold_in(bench, "built", real)
    other = hold_in(bench, "out", real | {"current_offset": 0.3})
    assert not one["limp_A"] and other["limp_A"] == pytest.approx(0.3, abs=0.02)
    assert other["high"] / other["for_good"] - 1.0 > one["high"] / one["for_good"] - 1.0 + 0.02
    assert "told +0.30 A while it was limp" in bench.person.text


def test_calibrated_runs_make_the_others_count_no_more():
    """Chapter 9 says: calibrate the load cell and take the three runs once more. The old ones, 6 % lower, still counted."""
    def run(place: str, good: float, calibrated: bool) -> Run:
        about = {"drive": {"serial": "V1", "model": "X4"}, "settings": {
            "load_cell_calibrated": calibrated, "known": {"value": 1.8}, "rotor_inertia": 0.0106}}
        return Run(Path(place), about, {}, [], {"good": True, "position": place, "for_good": good, "low": 0.96 * good,
                                                "high": 1.04 * good})

    rough, sure = ([run(p, good, known) for p in TURNS] for good, known in ((7.5, False), (8.0, True)))
    counts = lambda runs, only=False: [r["for_good"] for r in hold.found(runs, 1.8, only).values()]     # noqa: E731
    assert counts(rough) == [7.5] * 3 and counts(rough, True) == []         # what `hold` calls done with a calibrated cell
    assert counts(rough + sure[:2]) == [7.5] * 3 and counts(rough + sure) == [8.0] * 3
    for more, says in ((sure[:1], "for `out` and `in`. Take them once more"), (sure[:2], "for `in`. Take it once more")):
        runs = hold.found([*rough[len(more):], *more], 1.8)
        lines = " ".join(hold.say(run("built", 8.0, True).result | {
            "minutes": 30, "torque": 8.0, "motor_C": 78, "plate_C": 40, "room_C": 24, "rise_K": 54, "friction": 0.2,
            "positions": runs, "unsure": [p for p, r in runs.items() if not r["sure"]]}))
        assert "Nobody had calibrated the load cell yet " + says in lines


def test_a_loose_contact_does_not_cost_an_hour(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")

    def loose(world):       # For 20 seconds of the hour, one after the other
        for number in (1, 2, 3):
            world.later(12.0 + number, f"set thermistor_off {number}")
            world.later(12.2 + number, "set thermistor_off 0")

    result = hold_in(bench, "built", by_hand(bench.real, 8.0), prepare=loose)
    assert result["good"] and abs(result["for_good"] - 8.0) < result["error"], result


def test_the_motors_own_thermometer_shows_less_than_its_plate(tmp_path):
    """Before anything moves: cold, all of them have to show about the same."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    with pytest.raises(Trouble, match="OWN THERMOMETER SEEMS WRONG.*Nothing has moved"):
        hold_in(bench, "built", by_hand(bench.real, 8.0) | {"sensor": -8.0})
    assert bench.world.present["winding"] < 26.0


@pytest.mark.parametrize(("dut", "good", "tau"), [("x4", 9.6, 25.0), ("x6", 12.5, 40.0)])
def test_the_ways_of_the_heat(tmp_path, monkeypatch, dut, good, tau):
    """A run that is clear after half an hour leaves a plate that still gets warmer. The way from the plate into the air
    looked half as good again as it is, two and a half times the stated error."""
    bench, plain, last = Bench(tmp_path, MOTORS[dut], dut=dut), hold.sweep, []

    def sweep(*arguments, **more):      # the motor has held for the last time, and now it presses up and down
        last.append(bench.world.present["supply_A"])
        return plain(*arguments, **more)

    monkeypatch.setattr(hold, "sweep", sweep)
    bench.know("direction", "torque_per_amp", "motion")
    reads = {"What does the supply show now": lambda _: f"{bench.world.present['supply_A']:.2f}",
             "did you write down last": lambda _: f"{last[0]:.2f}", "upper rod end sit": "built"}
    result = bench.run("hold", *FAST, bench="arm", heat_speed=100.0, answers=reads,
                       real=by_hand(bench.real, good, tau, dut))
    assert result["good"] and result["ended"] == "decided", result
    inside, outside = {"x4": (1.5, 4.1), "x6": (1.0, 2.4)}[dut]         # K/W. The virtual plate is half as warm as
    for name, truth in (("winding_to_plate_{}K_per_W", inside + outside / 2.0),         # the housing
                        ("mount_to_air_{}W_per_K", 2.0 / outside)):
        error = result[name.split("{")[0] + "error"]
        assert abs(result[name.format("")] - truth) < error < 0.45 * truth, (name, result[name.format("")], truth, error)


def test_the_same_position_does_not_count_twice(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    real = by_hand(bench.real, 9.9, tau=8.0)
    assert hold_in(bench, "built", real)["missing"] == ["out", "in"]
    with pytest.raises(Trouble, match="nobody has turned the rod end"):
        bench.run("hold", *FAST, bench="arm", heat_speed=100.0, answers={"upper rod end sit": ""}, real=real)
    assert "Next comes `out`: one full turn farther out" in bench.person.text       # and Enter takes it
    assert "HOLD " not in (sorted((tmp_path / "runs").glob("*hold"))[-1] / "events.csv").read_text()
    limp(bench)


def test_the_supply_at_its_limit(tmp_path):
    """Chapter 9 asks for it on purpose, with 1 A. The motor lets go, and what is known about it stays."""
    bench = Bench(tmp_path, 7)
    bench.know("direction", "torque_per_amp", "motion")
    known = drive(bench)["torque_per_amp"]
    with pytest.raises(Trouble, match="there are no 48 V"):
        bench.run("torque-constant", bench="arm", deeds={"The motor presses the arm": "supply 1"})
    felt = np.abs(read(next((bench.folder / "runs").iterdir()))["torque_drive_Nm"])
    assert 15.0 < np.nanmax(felt) < 20.0 and drive(bench)["torque_per_amp"] == known
    limp(bench)


def test_an_old_run_with_a_wrong_load_cell_does_not_count(tmp_path):
    """The disc or a better scale shows that the factor of the load cell was wrong. After that `torque-constant` says
    something else, and what `hold` found before is not true any more. It was the lowest, and so it would have counted."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    real = by_hand(bench.real, 8.0, tau=8.0)
    book = bench.book
    book.content["load_cell"]["newton_per_mV_per_V"] *= 0.8
    known = book.content["drives"]["V1"]
    for entry, name in (("torque_per_amp", "value"), ("motion", "torque_range"), ("motion", "kp_max"), ("motion", "kd_max")):
        known[entry][name] *= 0.8
    book.save()
    assert hold_in(bench, "built", real)["worst_for_good"] == pytest.approx(6.4, rel=0.05)
    bench.know("direction", "torque_per_amp", "motion")
    result = hold_in(bench, "out", real)
    assert result["missing"] == ["built", "in"] and result["worst_for_good"] == pytest.approx(8.0, rel=0.05)


@pytest.mark.parametrize("kind", ["X4", "X6"])
@pytest.mark.parametrize("inertia", [None, 0.0106, 0.1063])
def test_the_verdict_takes_the_lower_end(kind, inertia):
    """Never a better row than the truth, or else it says that it is too close to call. And it names the robot."""
    tables = hold.tables(kind, inertia, RIG["needed"])
    assert len(tables) == (2 if inertia is None and kind == "X4" else 1)    # without `inertia` it could be either
    for number, (_, rows) in enumerate(tables):
        for (limit, better), (_, worse) in zip(rows, rows[1:]):
            better, worse = f"{better}.", f"{worse}."
            clear, close, below = (hold.verdict(kind, limit * a, limit * b, inertia)[number]
                                   for a, b in ((1.001, 1.002), (0.99, 1.01), (0.98, 0.999)))
            assert better in clear and "18.5 kg" in clear and "TOO CLOSE" not in clear
            assert better in close and worse in close and "TOO CLOSE TO CALL" in close
            assert better not in below and worse in below and "TOO CLOSE" not in below
    if len(tables) == 1:
        for _, ((first, _), *_) in hold.of_both(kind, inertia):     # it goes on until it is clear for the heavier robot, too
            assert hold.undecided(kind, first - 0.05, first + 0.05, inertia, math.inf)
            assert not hold.undecided(kind, first - 0.05, first + 0.05, inertia, first - 0.1)   # another position was worse
        most = max(rows[0][0] for _, rows in hold.of_both(kind, inertia))
        assert not hold.undecided(kind, most + 0.1, most + 0.9, inertia, math.inf)


def test_the_verdict_for_a_heavier_robot():
    """18.5 kg are an aim, and the drawn parts weigh more. So a second table counts too, though it is not complete."""
    planned, heavier = hold.verdict("X4", 8.1, 8.4, 0.0106)
    assert "18.5 kg" in planned and "as planned" in planned
    assert "20 kg" in heavier and "rest in between" in heavier and "TOO CLOSE" not in heavier
    planned, heavier = hold.verdict("X4", 8.1, 8.4, 0.1063)
    assert "nobody has worked out" in heavier and "higher than 8.7 and 7.9 N·m" in heavier
    planned, heavier = hold.verdict("X6", 8.5, 9.0, None)
    assert "hind knee only with rests" in planned and "enough at the front knees." in heavier and "hind" not in heavier


# --- what a person can get wrong, and nobody sees ---------------------------------------------------------------------

@pytest.mark.parametrize(("command", "really", "said", "words"), [
    ("quiet", "arm", "free", "does not turn with"), ("direction", "arm", "free", "does not turn with"),
    ("scaling", "arm", "free", "does not turn with"), ("first-braking", "arm", "B", "does not turn with"),
    ("speed", "arm", "B", "does not turn with"), ("quiet", "disc", "free", "as heavy as if the steel disc were on it"),
    ("inertia", "disc", "free", "as heavy as if the steel disc were on it"),
    ("first-braking", "free", "B", "feels as light as in `first-motion`"),
    ("inertia", "free", "B", "feels as light as in `first-motion`"),
    ("speed", "free", "B", "feels as light as in `first-motion`")])
def test_the_rig_does_not_stand_as_the_person_says(tmp_path, command, really, said, words):
    """Without the disc a dead clamp passed for a good one. And `quiet` pressed on the locked arm with 21 N·m until the
    motor was too hot."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    bench.braked()
    with pytest.raises(Trouble, match=f"You said: .*{words}.*The test has not begun"):
        bench.run(command, bench=really, answers={"How does the rig stand": said} | DISC)
    run = read(sorted((tmp_path / "runs").iterdir())[-1])
    assert np.nanmax(np.abs(run["torque_drive_Nm"])) < 3.2 and not (run.folder / "result.yaml").exists()
    limp(bench)


# --- what a person can get wrong at the arm, and nobody sees -----------------------------------------------------------

ARM = {"How does the rig stand": "A", "How does the upper rod end sit": "built"}


@pytest.mark.parametrize("command", ["gear", "scaling", "delay", "hold"])
def test_the_load_line_hangs_in_the_other_hole(tmp_path, command):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    with pytest.raises(Trouble, match="hangs in the 160 mm hole, not in the 110 mm hole"):
        bench.run(command, bench="arm", arm_length=0.16, answers=ARM)       # Enter means 110, the usual one of an X4
    assert "in which hole does the load line hang" in bench.person.text
    limp(bench)
    with pytest.raises(Trouble, match="hangs in the 110 mm hole, not in the 160 mm hole"):
        bench.run(command, "--hole", "160", bench="arm", arm_length=0.11, answers=ARM)


@pytest.mark.parametrize("seed, sticks", [(1, (1.8, 1.5, 1.25)), (3, (1.2, 1.5, 1.2)), (20261348, (1.75, 1.4, 1.01))])
def test_a_gear_that_sticks_does_not_confuse_the_holes(tmp_path, seed, sticks):
    """Three healthy X6, whose first value is 6 % too high. Two quick pushes let the arm stand anywhere within its
    friction. That hid the wrong hole here, and it sent another motor away from the right one."""
    real = dict(zip(("friction", "friction_static", "friction_minus"), sticks))
    bench = Bench(tmp_path, seed, dut="x6", real=real)
    bench.know("direction", "torque_per_amp")
    book = bench.book
    known = book.drive(*book.content["drives"])["torque_per_amp"]
    known |= {"value": 1.063 * known["value"], "error": 0.07 * known["value"]}
    book.save()
    with pytest.raises(Trouble, match="hangs in the 110 mm hole, not in the 160 mm hole"):
        bench.run("scaling", bench="arm", arm_length=0.11, answers=ARM)
    limp(bench)
    result = bench.run("scaling", bench="arm", answers=ARM)
    assert result["good"], result["why"]


def test_an_x6_whose_gear_holds_all_of_the_torque_back(tmp_path, monkeypatch):
    """The board does not know its name and gives it 3 N·m. Then nobody can judge the hole, and nobody blames it."""
    monkeypatch.setattr(rig, "first_torque", lambda motor: 3.0)
    bench = Bench(tmp_path, 1, dut="x6", real={"friction": 2.0, "friction_static": 1.2, "friction_minus": 1.1})
    bench.know("direction", "torque_per_amp")
    bench.run("torque-constant", bench="arm", answers=ARM)
    assert "LOOK AT THIS FIRST" not in bench.person.text


def test_the_first_value_in_the_wrong_hole(tmp_path):
    """Nothing is known yet that could show it. So the program asks for a look, and the disc finds it out later."""
    bench = Bench(tmp_path, 1, real={"kt": 1.8})
    bench.know("direction")
    result = bench.run("torque-constant", bench="arm", arm_length=0.16)
    assert "the load line in the 110 mm hole" in bench.person.text and "Look now: which hole is it?" in bench.person.text
    assert result["value"] == pytest.approx(1.8 * 0.6875, rel=0.03)
    with pytest.raises(Trouble, match="it hung in the 160 mm hole when `torque-constant` was taken"):
        bench.run("torque-constant", bench="arm")
    assert drive(bench)["torque_per_amp"]["value"] == result["value"]       # nobody has said yet which one is wrong
    right = bench.run("torque-constant", bench="arm", answers={"What have you changed": "the hole of the load line"})
    assert drive(bench)["torque_per_amp"]["value"] == right["value"] == pytest.approx(1.8, rel=0.03)


def test_a_wrong_hole_does_not_write_over_a_right_number(tmp_path):
    """One wrong Enter stored a third less, and three good runs of `hold` lost their weight without a word."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    before = drive(bench)["torque_per_amp"]
    with pytest.raises(Trouble, match="hangs in the 160 mm hole, not in the 110 mm hole"):
        bench.run("torque-constant", bench="arm", arm_length=0.16)
    assert drive(bench)["torque_per_amp"] == before
    said = report.report(bench.book, tmp_path / "runs", cli.COMMANDS)
    assert "STILL OPEN" in said and "the load cell felt 0.69 times what the motor's amperes promise" in said
    limp(bench)


def test_gear_before_scaling(tmp_path):
    """It pressed for 37 seconds, and only then said that it needs the full torque."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp")
    with pytest.raises(Trouble, match="`scaling` has not been done yet"):
        bench.run("gear", bench="arm")
    assert "presses the arm up and down" not in bench.person.text


def test_an_x6_in_the_short_hole_presses_no_harder_than_an_x4(tmp_path):
    """37.8 N·m there are 343 N, and the load cell should never carry more than 236."""
    bench = Bench(tmp_path, 1, dut="x6")
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("gear", "--hole", "110", bench="arm", arm_length=0.11)
    run = read(sorted((tmp_path / "runs").iterdir())[-1])
    assert result["good"] and 19.0 < np.nanmax(np.abs(run["torque_drive_Nm"])) < 1.03 * RIG["most_torque"]["X4"]
    assert "other half comes last in setup A" in bench.person.text


def test_a_motor_that_counts_peak_amperes_in_the_long_hole(tmp_path):
    """There the wrong hole would show 1.45, not 0.71. So nobody has to doubt the hole."""
    bench = Bench(tmp_path, 1, dut="x6", real={"kt": 2.1 * math.sqrt(0.5)})
    bench.know("direction")
    result = bench.run("torque-constant", bench="arm")
    assert result["good"] and result["of_the_maker"] == pytest.approx(0.707, rel=0.03)
    assert "counts peak amperes, not rms. That is no fault." in bench.person.text
    assert "which hole is it" not in bench.person.text


def test_a_motor_that_counts_peak_amperes_in_the_short_hole(tmp_path):
    """It looks like a good X6. But then all commands of its motion mode seem half as strong again."""
    bench = Bench(tmp_path, 1, dut="x6", real={"kt": 2.1 * math.sqrt(0.5)})
    bench.know("direction")
    result = bench.run("torque-constant", bench="arm", arm_length=0.11)
    assert result["good"] and result["of_the_maker"] == pytest.approx(1.03, rel=0.03)
    result = bench.run("scaling", bench="arm", arm_length=0.11, answers=ARM)
    assert not result["good"] and "motion" not in drive(bench)
    assert "whether the load line hangs in the hole that you named (160 mm)" in " ".join(result["why"])


def test_the_load_cell_is_wired_the_wrong_way_round(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    with pytest.raises(Trouble, match="two signal wires are swapped"):
        bench.run("hold", bench="arm", answers=ARM, real={"cell_scale": -1.0})
    with pytest.raises(Trouble, match="cable of the load cell connected"):
        bench.run("hold", bench="arm", answers=ARM, real={"cell_scale": 0.0})
    limp(bench)


def test_nobody_blames_the_wires_before_the_direction_is_known(tmp_path):
    """Somebody goes on although `direction` was not accepted. A motor that counts the other way presses the arm down
    instead of up, and nothing is wrong with the load cell."""
    seed = next(n for n in range(1, 9) if Bench(tmp_path / f"{n}", n).know()["direction"] < 0)
    bench = Bench(tmp_path, seed)
    bench.know("torque_per_amp")
    with pytest.raises(Trouble, match="nobody knows yet which way this motor turns"):
        bench.run("scaling", bench="arm", answers=ARM)


@pytest.mark.parametrize("dut", MOTORS)
def test_the_zero_of_the_load_cell_has_moved(tmp_path, dut):
    """By up to 5 N it changes no result, because only the difference between up and down counts. By more, something has
    pulled too hard at the cell."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut)
    bench.know("direction", "torque_per_amp", "motion")
    for newton in (4.0, -4.0):
        result = bench.run("torque-constant", bench="arm", real={"cell_zero": newton / 245.25})
        assert result["good"] and abs(result["value"] - ampere(bench, result)) < result["error"]
        assert "take the zero again" not in bench.person.text
    moved = {"x4": 5.4, "x6": 7.0}[dut]         # the first push sees it less clearly, the more the gear sticks
    result = bench.run("torque-constant", bench="arm", real={"cell_zero": moved / 245.25})
    assert "This result does not depend on it" in bench.person.text and result["zero_N"] == pytest.approx(moved, abs=0.6)
    with pytest.raises(Trouble, match="load-cell --zero"):
        bench.run("torque-constant", bench="arm", real={"cell_zero": 16.0 / 245.25})
    limp(bench)


def test_a_load_cell_that_nobody_has_calibrated(tmp_path):
    bench = Bench(tmp_path, 1, real={"cell_scale": 1.045})
    bench.know("direction")
    book = bench.book
    del book.content["load_cell"]
    book.save()
    result = bench.run("torque-constant", bench="arm")
    assert abs(result["value"] - ampere(bench, result)) < result["error"]
    for result, name in ((result, "torque-constant"), (bench.run("scaling", bench="arm", answers=ARM), "scaling")):
        assert result["load_cell_calibrated"] is False
        assert "Nobody has calibrated the load cell" in " ".join(cli.COMMANDS[name].words(result))
    known = drive(bench)["torque_per_amp"]
    assert known["error"] > 0.04 * known["value"]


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
    with pytest.raises(Trouble, match=r"cable of the load cell connected, all four wires \(terminals XM 5 to 8\)"):
        bench.run("load-cell", answers={"Weigh about 5 kg": "5.02"})            # a plug that nobody has pushed in
    result = bench.run("load-cell", answers={"Weigh about 5 kg": hang(5.02), "Weigh about 10 kg": hang(9.87),
                                             "Weigh about 20 kg": hang(20.31), "Take the weight off": hang(0.0)})
    assert result["good"], result["why"]
    assert result["newton_per_mV_per_V"] == pytest.approx(250.0, rel=2e-3)
    assert "CONTACTOR_CLOSED" not in bench.world.status
    again = bench.run("load-cell", "--zero")
    assert again["good"] and abs(again["moved_N"]) < 0.5
    hanging[0] = 0.45                   # as if somebody pulled too hard at it, a little every evening
    again = bench.run("load-cell", "--zero")
    assert again["good"] and again["moved_N"] == pytest.approx(4.4, abs=0.5)
    hanging[0] = 0.9                    # the same again, but both together are too much
    worse = bench.run("load-cell", "--zero")
    assert not worse["good"] and "8.8 N since the day of the calibration" in worse["why"][0]
    assert bench.book.content["load_cell"]["zero"] == pytest.approx(again["zero"])


# --- the disc and the brake -------------------------------------------------------------------------------------------

def test_first_braking_and_inertia(known):
    for bench, setup in (("free", "free"), ("disc", "B")):
        braking = known.run("first-braking", bench=bench, answers={"How does the rig stand": setup})
        assert braking["good"], braking
        print(setup, [(round(r["rpm"]), round(r["rise"], 2)) for r in braking["steps"]])
        if setup == "B":
            with pytest.raises(Trouble, match="First the first braking with the disc.*first-braking --button"):
                known.run("inertia", bench=bench, answers=B | DISC)
            known.braked(True)
        inertia = known.run("inertia", bench=bench, answers={"How does the rig stand": setup} | DISC)
        assert inertia["good"], inertia["why"]
    truth = known.truth["inertia"]
    assert abs(inertia["rotor"] - truth) < inertia["rotor_error"] < 0.05 * truth
    assert drive(known)["rotor_inertia"]["value"] == inertia["rotor"]
    limp(known)
    result = known.run("speed", bench="disc")
    assert result["good"], result["why"]
    kind = drive(known)["model"]
    assert result["highest_rpm"] == pytest.approx(DRIVES[kind]["speed_limit_rpm"], rel=0.05)
    limp(known)


def with_a_disc(tmp_path, **real):
    """An X4 after its bare part of `inertia`, and a clamp that is known to work."""
    bench = Bench(tmp_path, 1, real={"inertia": 0.1063} | real)
    bench.know("direction", "torque_per_amp", "motion")
    assert bench.run("inertia", answers={"How does the rig stand": "free"})["good"]
    bench.braked()
    return bench


def test_inertia_with_a_gear_that_sticks(tmp_path):
    """At rest the gear of this X6 holds more than the 3 N·m with which the test used to begin: 2.0 × 1.25 one way, half
    as much again until it moves. And after each turn the disc shakes in its play. That made the torque 4 % too small."""
    bench = Bench(tmp_path, 2, dut="x6", real={"friction": 2.0, "friction_static": 1.5, "friction_minus": 1.25,
                                               "inertia": 0.022, "gear": 15600.0, "play": 0.0029, "delay": 0.0043,
                                               "jitter": 0.0})
    bench.know("direction", "torque_per_amp", "motion")
    assert bench.run("inertia", answers={"How does the rig stand": "free"})["good"]
    bench.braked()
    result = bench.run("inertia", bench="disc", answers=B | DISC)
    assert result["good"], result["why"]
    assert abs(result["torques_differ_percent"]) < 2.0
    assert abs(result["rotor"] - 0.022) < result["rotor_error"] < 0.0012
    limp(bench)


def test_a_wrong_disc_is_found_out(tmp_path):
    """The torque that follows from the disc has to fit the one by the amperes. If not, neither the rotor nor the disc
    is kept."""
    bench = with_a_disc(tmp_path)
    another = {"steel disc weigh": "3.377", "mm is it thick": "5.37"}       # than the one on the rig
    result = bench.run("inertia", bench="disc", answers=B | DISC | another)
    assert not result["good"] and "does it weigh 3.377 kg and is it 320 mm wide" in result["why"][0]
    assert "rotor_inertia" not in drive(bench) and "disc" not in bench.book.content
    right = bench.run("inertia", bench="disc", answers=B | DISC)
    assert right["good"], right["why"]
    assert abs(right["rotor"] - 0.1063) < right["rotor_error"]
    assert "Is it still the disc" not in bench.person.text
    assert bench.book.content["disc"]["mass"] == pytest.approx(3.7615)


@pytest.mark.parametrize("shows, fits", [("3.377", False), ("3.87", False), ("3.65", False), ("3.83", True), ("3.70", True)])
def test_the_disc_checks_the_scale(tmp_path, shows, fits):
    """The same scale weighs the disc and the weights for the load cell. With 4 % too much every torque was 4 % too large,
    and both checks agreed. 3.377: two digits swapped. The next ones are 3 % off, the last ones less than 2 %."""
    bench = with_a_disc(tmp_path)
    answers = B | DISC | {"steel disc weigh": shows, "Is there a slip": "n"}
    if fits:
        assert bench.run("inertia", bench="disc", answers=answers)["good"]
        assert "That fits: up to 2 % may lie between them" in bench.person.text
    else:
        with pytest.raises(Trouble, match="scale is wrong.*another scale.*load-cell again.*Nothing was kept"):
            bench.run("inertia", bench="disc", answers=answers)
        assert "disc" not in bench.book.content and f"Your scale says {shows} kg" in bench.person.text


def test_the_disc_finds_a_torque_constant_from_the_wrong_hole(tmp_path):
    bench = with_a_disc(tmp_path)
    book = bench.book
    known = book.content["drives"]["V1"]["torque_per_amp"]
    known["value"] *= 0.6875            # the line hung in the 160 mm hole, and everybody believed in 110
    book.save()
    bench.run("inertia", answers={"How does the rig stand": "free"})
    result = bench.run("inertia", bench="disc", answers=B | DISC)
    assert not result["good"] and "a load line that hung in the other hole during `torque-constant`" in result["why"][0]
    assert "rotor_inertia" not in drive(bench)


B = {"How does the rig stand": "B"}
BUTTON = {"PRESS THE RED BUTTON": "stop", "Turn the red button back": "release"}


def test_first_braking_by_button(tmp_path):
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    short = bench.run("first-braking", "--button", "--to", "20", bench="disc", answers=B, deeds=BUTTON)
    assert short["good"] and short["clamp"] == "not needed yet", short      # a dead clamp would look the same
    result = bench.run("first-braking", "--button", bench="disc", answers=B, deeds=BUTTON)
    assert result["good"] and result["clamp"] == "works alone", result
    assert "the clamp also works alone" in bench.person.text and "With the disc" not in bench.person.text
    text = report.report(bench.book, tmp_path / "runs", cli.COMMANDS)
    assert "Without the supply the bus rose by" in text


def test_the_red_button_is_still_pressed_in(tmp_path):
    """After the last speed of the row before, or after a stop. START does nothing then. The program waited three minutes
    for the power, and did not say that the button has to be turned back."""
    bench = Bench(tmp_path, 1)
    bench.know()
    bench.run("first-motion", prepare=lambda world: world.command("stop"), deeds=BUTTON)
    said = bench.person.text
    assert said.index("The board sees a stop. OUTPUT off. Turn the red button back") < said.index("Press START")
    bench.run("first-motion")
    assert "The board sees a stop" not in bench.person.text


FAILS = {"PRESS THE RED": "set clamp 0", "RED BUTTON": "stop", "Turn the red button back": "release"}


def test_after_the_red_button_output_goes_off_before_start(tmp_path, monkeypatch):
    """A contact that is stuck would bring the 48 V back at once (SAFETY.md). But the board's reasons ended with "the
    contactor is open. Press START", and the next program began with START as well."""
    bench = Bench(tmp_path, 1)
    bench.know()
    with pytest.raises(Trouble, match="somebody pressed the red button"):
        bench.run("first-motion", prepare=lambda world: world.later(6.0, "stop"))
    assert "The board has noticed more than that" in bench.person.text
    assert "START" not in bench.person.text.split("Type yes to start")[1]
    assert not [reason for reason in REASONS.values() if "START" in reason]

    begin, faults = Board.begin, msg.Fault.STOP_REQUEST | msg.Fault.CONTACTOR_OPEN

    def after_a_crash(board):
        identity = begin(board)
        board.cleared = why(faults)
        return identity

    monkeypatch.setattr(Board, "begin", after_a_crash)
    bench.run("first-motion", prepare=lambda world: world.command("stop"))
    said = bench.person.text                                                # Script looks at every sentence of it
    assert said.index("The board had stopped before: somebody pressed the red button") < said.index(
        "OUTPUT off. Turn the red button back") < said.index("Press START")


class Killed(BaseException):
    """No program catches this one."""


class UntilKilled:
    """The port of a program that somebody kills: from that moment on not a word of it reaches the board."""

    def __init__(self, world, seconds: float) -> None:
        self.world, self.name, self.now, self.wait = world, world.name, world.now, world.wait
        self.end = world.now() + seconds

    def read(self) -> bytes:
        if self.now() >= self.end:
            raise Killed
        return self.world.read()

    def write(self, data: bytes) -> None:
        if self.now() < self.end:
            self.world.write(data)

    def close(self) -> None:
        pass


@pytest.mark.parametrize("working", [True, False])
@pytest.mark.parametrize(("command", "place"), [("first-motion", "free"), ("inertia", "disc")])
def test_start_does_nothing_after_a_program_was_killed(tmp_path, command, place, working):
    """The board keeps the profile of a program that died, and gives its permit to the next one that talks to it. So
    START alone brought the 48 V back while the next one still asked what sits on the motor."""
    bench, before = Bench(tmp_path / "next", 1), Bench(tmp_path / "before", 1)
    bench.know("direction", "torque_per_amp", "motion")
    bench.braked()
    before.know()

    def killed(world):
        if working:                     # the motor turns
            person = Script()
            person.world = world
            with pytest.raises(Killed):
                cli.perform("first-motion", cli.parser().parse_args(["first-motion"]), before.book, person,
                            UntilKilled(world, 8.0), before.folder / "runs")
            assert "ACTIVE" in world.status
        else:                           # it is limp
            board = Board(world)
            board.begin()
            board.choose("bench")
            assert board.run(6.0, lambda: board.ready([0]))
        assert "contactor closed" in world.status
        world.run(3.0)

    bench.run(command, bench=place, prepare=killed, answers=B | DISC)   # Script looks at the permit with every question
    said = bench.person.text
    assert ("The board had stopped before" in said) == ("That is cleared now. The power stays away until this program "
                                                        "asks for it." in said) == working


def test_start_does_nothing_while_a_finger_is_behind_the_sheet(tmp_path, monkeypatch):
    """`hold` sent a finger to thermistor 3 while the board gave its permit. The virtual person presses START whenever
    it works, and the 48 V came on."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    seen, plain = [], heat.find_by_finger

    def watched(s, *more):
        look = lambda status, _: seen.append((msg.Input(status.inputs), status.bus_voltage))        # noqa: E731
        s.board.listeners.append(look)
        plain(s, *more)
        s.board.listeners.remove(look)

    monkeypatch.setattr(heat, "find_by_finger", watched)
    hold_in(bench, "built", by_hand(bench.real, 8.0))
    inputs = {name for name, _ in seen}
    assert len(seen) > 100 and all(msg.Input.STOP_REQUESTED in x for x in inputs), inputs
    assert not any(x & (msg.Input.CONTACTOR_CLOSED | msg.Input.CONTACTOR_PERMITTED) for x in inputs), inputs
    assert max(volts for _, volts in seen) < 20.0


def test_a_clamp_that_works_only_with_the_supply(tmp_path):
    """The first row cannot see it. `speed` ran with it, and the red button at 106 rpm put 57 V on the bus."""
    bench = Bench(tmp_path, 2, dut="x6")
    bench.know("direction", "torque_per_amp", "motion")
    bench.braked(False)
    result = bench.run("first-braking", "--button", bench="disc", answers=B, deeds=FAILS)
    assert not result["good"] and result["clamp"] == "dead" and result["to_rpm"] < 60.0 and highest(bench) < 54.0
    for command in ("inertia", "speed"):
        with pytest.raises(Trouble, match="No fast test before the clamp is repaired"):
            bench.run(command, bench="disc", answers=B | DISC)
    bench.braked(True)                  # an older good row says nothing about today
    with pytest.raises(Trouble, match="No fast test before the clamp is repaired"):
        bench.run("speed", bench="disc")


@pytest.mark.parametrize("dut", MOTORS)
def test_first_braking_on_the_box_of_the_leg(tmp_path, dut):
    """Its large capacitors take what a slow motor gives back. So a dead clamp shows late, and a row that ends early
    proves nothing. It said `works` up to 80 rpm."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut, real={"capacitor": 0.00553})
    bench.know("direction", "torque_per_amp", "motion")

    def row(clamp: float, *options: str, deeds=BUTTON) -> str:
        bench.real["clamp"] = clamp
        return bench.run("first-braking", "--box", "leg", *options, bench="disc", answers=B, deeds=deeds)["clamp"]

    assert row(0.0, "--to", {"x4": "47", "x6": "73"}[dut]) == "not needed yet"
    assert row(1.0) == "works" and row(1.0, "--button") == "works alone"
    with pytest.raises(Trouble, match="First the first braking with the disc"):       # the rig has a clamp of its own
        bench.run("speed", bench="disc")
    assert row(1.0, "--button", deeds=FAILS) == "dead" and row(0.0) == "dead"


def test_a_stop_may_have_two_reasons(tmp_path, monkeypatch):
    """Somebody presses the red button at full pace, and the clamp works only with the supply. The program told of the
    button alone."""
    bench = Bench(tmp_path, 2, dut="x6")
    bench.know("direction", "torque_per_amp", "motion")
    bench.braked()
    plain = disc.brake

    def at_full_pace(s, value, name, **more):
        if more.get("rpm", 0.0) > 100.0 and name == "BRAKE":
            for line in ("set clamp 0", "stop"):
                bench.world.command(line)
        plain(s, value, name, **more)

    monkeypatch.setattr(disc, "brake", at_full_pace)
    with pytest.raises(Trouble, match="stop"):
        bench.run("speed", bench="disc")
    assert highest(bench) > 54.0
    assert "The board has noticed more than that: the bus voltage was too high" in bench.person.text
    (trouble,) = bench.book.troubles(still_open=True)
    assert trouble["test"] == "first-braking" and trouble["run"].endswith("speed")
    with pytest.raises(Trouble, match="No fast test before the clamp is repaired"):
        bench.run("speed", bench="disc")


@pytest.mark.parametrize("wrong", ["contactor weld", "bypass on"])
def test_the_red_button_does_not_take_the_power_away(tmp_path, wrong):
    """The contactor is welded, or a strand of wire leads around it. The program went on and asked for START."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    press = {"PRESS THE RED": wrong, "RED BUTTON": "stop", "Turn the red button back": "release"}
    with pytest.raises(Trouble, match="THE POWER DOES NOT GO AWAY. Switch OUTPUT off, then the strip"):
        bench.run("first-braking", "--button", bench="disc", answers=B, deeds=press)
    assert "Now: OUTPUT off. Turn the red button back" not in bench.person.text
    assert "ACTIVE" not in bench.world.status
    with pytest.raises(Trouble, match="No motor gets any power before that is repaired"):
        bench.run("quiet")
    assert "Press START" not in bench.person.text
    for words in ("", "Nothing."):
        with pytest.raises(Trouble, match="Then nothing may move. Find the reason first: chapter 5, .If the power does"):
            bench.run("first-braking", "--button", bench="disc", answers={"What have you changed": words}, deeds=BUTTON)
        assert "Press START" not in bench.person.text
    repaired = {"What have you changed": "a new contactor"}
    assert bench.run("first-braking", "--button", "--to", "10", bench="disc", answers=B | repaired, deeds=BUTTON)["good"]
    assert bench.run("quiet", answers={"What did you hear": "1"})["good"]


def highest(bench):
    """V on the bus in the newest run."""
    return float(read(sorted((bench.folder / "runs").iterdir())[-1])["bus_V"].max())


@pytest.mark.parametrize("dut", MOTORS)
def test_a_dead_clamp(tmp_path, dut):
    """It can destroy a motor. Whoever has found it out once must not get on by an older good day."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut)
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("first-braking", bench="disc", answers=B)
    assert result["clamp"] == "works" and result["without_clamp_V"] > 9.0 and result["highest_rise_V"] < 3.0
    with pytest.raises(Trouble, match="may turn with (83|107.8) rpm at most. Nothing in this robot needs more"):
        bench.run("speed", "--to", "120", bench="disc")

    bench.braked(True)
    good, bench.real["clamp"] = bench.path.read_text("utf-8"), 0.0      # a wire comes off, and nobody has noticed it yet
    for command in ("speed", "inertia"):
        bench.path.write_text(good, encoding="utf-8")
        with pytest.raises(Trouble, match="THE CLAMP DOES NOT BURN THE ENERGY"):
            bench.run(command, bench="disc", answers=B | DISC)
        assert highest(bench) < 54.0                        # where the board itself would stop it
        limp(bench)
    result = bench.run("first-braking", bench="disc", answers=B)
    assert result["clamp"] == "dead" and not result["good"] and highest(bench) < 54.0
    # The wire makes contact again, and nobody knows why. However good the row is now, the fast tests wait
    bench.real["clamp"] = 1.0
    assert bench.run("first-braking", bench="disc", answers=B)["good"]
    assert "This went wrong before:" in bench.person.text and "THE TROUBLE STAYS OPEN" in bench.person.text
    before = len(list((tmp_path / "runs").iterdir()))
    for command in ("inertia", "speed"):
        with pytest.raises(Trouble, match="first-braking this went wrong: at .* rpm the bus rose by"):
            bench.run(command, bench="disc", answers=B | DISC)
    assert len(list((tmp_path / "runs").iterdir())) == before       # nothing has moved
    assert "STILL OPEN" in report.report(bench.book, tmp_path / "runs", cli.COMMANDS)
    bench.run("first-braking", bench="disc", answers=B | {"What have you changed": "the wire at BR1 was loose"})
    with pytest.raises(Trouble, match="up to its last speed: python -m trike_bench first-braking --button"):
        bench.run("speed", bench="disc")                    # the older row with the button does not count any more
    text = report.report(bench.book, tmp_path / "runs", cli.COMMANDS)
    assert "STILL OPEN" not in text and "the wire at BR1 was loose" in text


@pytest.mark.parametrize("real", [{"inertia": 0.0144, "friction": 0.13, "capacitor": 0.0016},
                                  {"inertia": 0.011, "friction": 0.4, "capacitor": 0.0012}])
def test_without_the_disc_nobody_learns_that_the_clamp_works(tmp_path, real):
    """A light rotor gives back so little that a dead clamp looks almost like a good one."""
    for clamp in (0.0, 1.0):
        bench = Bench(tmp_path / str(clamp), 1, real=real | {"clamp": clamp})
        bench.know("direction", "torque_per_amp", "motion")
        result = bench.run("first-braking", answers={"How does the rig stand": "free"})
        assert result["clamp"] in (("dead", "not needed yet") if clamp == 0.0 else ("not needed yet",))


def test_an_x6_with_much_friction_gets_past_the_first_braking(tmp_path):
    """2 N·m of friction ate the whole torque with which the motor was sped up, and so the clamp was never needed."""
    bench = Bench(tmp_path, 2, dut="x6", real={"friction": 2.0})
    bench.know("direction", "torque_per_amp", "motion")
    assert bench.run("first-braking", bench="disc", answers=B)["clamp"] == "works"


def test_hard_braking_is_told_as_it_was(tmp_path):
    """Torque may not jump on the rig, so a disc stands still before the hardest braking has grown."""
    bench = Bench(tmp_path, 2, dut="x6")
    bench.know("direction", "torque_per_amp", "motion")
    bench.braked()
    result = bench.run("speed", "--to", "60", bench="disc")
    assert result["good"], result["why"]
    run = read(sorted((tmp_path / "runs").glob("*speed*"))[-1])
    turning = np.abs(run["actual_speed_rad_s"]) > 1.6
    most = np.max(np.where(turning, -np.sign(run["actual_speed_rad_s"]) * run["torque_drive_Nm"], 0.0))
    told = max(b["reached"] for b in result["braking"])
    assert told == pytest.approx(most, abs=1.0) and told < 0.8 * result["braking"][-1]["torque"]


def test_brake(known):
    result = known.run("brake", bench="brake", brake=5.0, answers={"Turn the nut": ""})
    assert result["good"], result["why"]
    assert len(result["speeds"]) == 8 and [r["rpm"] for r in result["both_ways"]] == [5.0, 10.0, 20.0, 30.0]
    for row in result["speeds"]:
        assert abs(row["torque"]) == pytest.approx(5.0, rel=0.08) and row["torque"] * row["wanted_rpm"] > 0


@pytest.mark.parametrize(("dut", "friction", "cork"), [("x4", 0.5, 2.0), ("x6", 1.6, 6.0), ("x6", 2.0, 4.0)])
def test_friction_in_the_gear_is_no_loss_of_the_motor(tmp_path, dut, friction, cork):
    """At a small torque the gear takes a quarter of it. The program compared without it, and a good motor looked bad."""
    bench = Bench(tmp_path, MOTORS[dut], dut=dut, real={"friction": friction, "cell_zero": 3.0 / 245.25})
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("brake", "--seconds", "3", "--rpm", "5", "--rpm", "30", bench="brake", brake=cork)
    assert result["good"], result["why"]
    assert all(0.9 < row["of_promised"] < 1.05 for row in result["both_ways"])
    row = result["both_ways"][0]
    assert row["torque"] / row["current_A"] / bench.real["kt"] < 0.95       # that is what it said before


def test_a_strong_cork(tmp_path):
    """A stiff gear against it needs two seconds to turn round. The program looked after one and felt no cork."""
    bench = Bench(tmp_path, 1, dut="x6", real={"friction": 1.9})
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("brake", "--rpm", "5", bench="brake", brake=8.0)
    assert result["good"], result["why"]


def test_friction_that_grows_with_the_speed(tmp_path):
    """A healthy gear rubs more when it turns faster and when it carries more. That looked like a disc that rubs."""
    bench = Bench(tmp_path, 1, real={"damping": 0.1, "friction_load": 0.03})
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("brake", "--seconds", "3", bench="brake", brake=3.0)
    assert result["good"], result["why"]
    assert result["both_ways"][-1]["of_promised"] < 0.9         # that was refused at every speed
    assert result["grows"] == pytest.approx(0.1 * math.radians(25.0 * 6.0), abs=0.05)
    assert "From 5 to 30 rpm the gear takes 0.2" in bench.person.text


def test_a_disc_that_rubs(tmp_path):
    """A fifth of the torque never comes to the load cell."""
    bench = Bench(tmp_path, 1, real={"cell_scale": 0.8})
    bench.know("direction", "torque_per_amp", "motion")
    result = bench.run("brake", "--seconds", "3", "--rpm", "5", bench="brake", brake=5.0)
    assert not result["good"] and "rubs" in result["why"][0]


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
            bench.run("first-motion", prepare=prepare)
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


@pytest.mark.parametrize("command", MOVING)
def test_nobody_types_yes(tmp_path, command, monkeypatch):
    """Every command asks before a motor gets its torque, and only the whole word counts."""
    bench = Bench(tmp_path, 1)
    bench.know("direction", "torque_per_amp", "motion")
    bench.braked()
    monkeypatch.setattr(Board, "arm", lambda board: pytest.fail("Nobody has typed yes, and the motor gets its torque"))
    with pytest.raises(Trouble, match="Nothing has moved"):
        bench.run(command, bench=PLACE[MOVING[command]], deeds=POWER_CUTS, answers=DISC | {
            "How does the rig stand": MOVING[command], "Type yes": "y", "What does the supply show": "0.2",
            "by about a quarter": turned_by_hand(bench, 100)})
    assert "Type yes" in bench.person.text
    assert all("2026-01-01" in str(r) for r in (tmp_path / "runs").glob("*/result.yaml"))       # those of bench.braked()
