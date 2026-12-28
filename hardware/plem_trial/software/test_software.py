# SPDX-License-Identifier: Apache-2.0
"""The tests of this folder. They need Python, PyYAML and pytest, no root rights and no hardware:

    python3 -m pytest -rs hardware/plem_trial/software/test_software.py

Where PLEM is built and sourced (README.md), those at the end run too: PLEM reads the drive files, moves simulated
drives, and the recorders find what is built into them. That takes about six minutes.
"""

import contextlib
import csv
import math
import os
import random
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
DRIVES = HERE.parent / "drives"
sys.path.insert(0, str(HERE))
import delay  # noqa: E402
import drive_file  # noqa: E402
import last_push  # noqa: E402
import rig_board  # noqa: E402
import sim_teensy  # noqa: E402
from rig_board import msg  # noqa: E402

FILES = ("rmd_x4.yaml", "rmd_x6.yaml", "rmd_x4_x6.yaml")
COUNTS_PER_RAD = 131072 / (2 * math.pi)
TRIES = 6           # at most, where a busy computer may not give PLEM or a recorder every millisecond
LONG = 60.0         # s, at most. What has to come may be late on a busy computer


def comes_true(condition) -> bool:
    end = time.monotonic() + LONG
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def load(name: str, mode: str | None = None) -> dict:
    text = (DRIVES / name).read_text(encoding="utf-8")
    return yaml.safe_load(drive_file.with_mode(text, mode) if mode else text)


# ----- the clocks and the delay ---------------------------------------------------------------------------------------

def made_up_recording(dead_ms: float = 0.7, rise_ms: float = 0.5, steps: int = 60, fast: float = 90e-6):
    """A motor whose torque begins dead_ms after each command on the cable, and a board whose clock runs fast and jumps
    to 0 in the middle. A command waits for the next cycle of 1 ms, 0.2 ms after it was given or later."""
    dice = random.Random(4)
    second, start = 10**9, 5 * 10**12

    def board_us(ns: float) -> int:
        return int((ns - start) * (1 + fast) / 1000 - 6e6) % (1 << 32)

    commands, level = [], 1.4
    for i in range(steps + 1):
        now = start + second + i * 155 * 10**6 + dice.randrange(10**6)
        commands.append((now, 1.8 - level, level))
        level = 1.8 - level
    sent = [(start + (now + 200_000 - start) // 10**6 * 10**6 + 10**6, old, new) for now, old, new in commands]

    def torque(ns: float) -> float:
        value = 0.4
        for at, before, after in sent:
            begin = at + dead_ms * 1e6
            if ns < begin:
                break
            value = after + (before - after) * math.exp(-(ns - begin) / 1e6 / rise_ms)
        return value

    end = commands[-1][0] + second // 5
    frames = []
    for ns in range(start, end, 10**6):
        word = next((after for at, _, after in reversed(sent) if at <= ns), 0.4)
        frames.append((ns, word, torque(ns - 10**6)))                       # the drive's report is one cycle old
    cell = [(board_us(ns), -0.02 * torque(ns) + dice.gauss(0, 0.0002)) for ns in range(start, end, 505_900)]
    clock = []
    for ns in range(start, end, 20 * 10**6):
        read = ns + dice.randrange(100_000, 2_100_000)                      # the board looks once in 2 ms
        clock.append((ns, board_us(read), read + dice.randrange(100_000, 400_000)))
    return delay.Recording(commands, frames, cell, clock), board_us, start, end


def test_board_time_becomes_computer_time():
    recording, board_us, start, end = made_up_recording()
    clock = delay.BoardClock(recording.clock)
    for ns in range(start, end, 10**8):
        error = clock.error_at(board_us(ns))
        assert abs(clock(board_us(ns)) - ns) <= error + 1000                # 1000: the board counts whole µs
        assert error < 200_000


def test_a_wrong_time_is_noticed():
    recording, board_us, start, _ = made_up_recording()
    with pytest.raises(ValueError, match="contradict"):
        delay.BoardClock([*recording.clock, (start, board_us(start) + 5000, start + 10**6)])


@pytest.mark.parametrize("dead, rise", [(0.7, 0.5), (2.5, 1.5)])
def test_the_delay_that_was_built_in_comes_out(dead, rise, tmp_path):
    recording, *_ = made_up_recording(dead, rise)
    recording.write(tmp_path)
    found, lost = delay.delays(delay.Recording.read(tmp_path))
    assert (len(found), lost) == (60, 0)
    middle = {name: sorted(getattr(d, name) for d in found)[len(found) // 2] for name, *_ in delay.ROWS}
    ten, fifty = dead - rise * math.log(0.9), dead + rise * math.log(2)
    assert middle["frame_to_cell_10"] == pytest.approx(ten, abs=0.2)
    assert middle["frame_to_cell_50"] == pytest.approx(fifty, abs=0.2)
    assert middle["frame_to_report"] == pytest.approx(fifty + 1, abs=0.2)
    assert middle["program_to_frame"] == pytest.approx(0.7, abs=0.2)        # 0.2 to 1.2 ms, evenly spread
    assert all(0.2 <= d.program_to_frame <= 1.2 for d in found)
    assert "60 steps, 0 could not be read" in delay.summary(found, lost)


def test_a_step_with_missing_samples_does_not_count():
    recording, *_ = made_up_recording()
    clock = delay.BoardClock(recording.clock)
    for command, *_ in recording.steps[:20]:
        recording.cell = [s for s in recording.cell if not -5e6 < clock(s[0]) - command < 10e6]
    found, lost = delay.delays(recording)
    assert (len(found), lost) == (40, 20) and all(d.frame_to_cell_50 > 0 for d in found)


def test_a_load_cell_that_sees_nothing_gives_no_number():
    recording, *_ = made_up_recording(steps=12)
    recording.cell = [(us, 0.001) for us, _ in recording.cell]
    found, lost = delay.delays(recording)
    assert (found, lost) == ([], 12)
    assert "0 steps could be read" in delay.summary(found, lost)


# ----- the force after a stop -----------------------------------------------------------------------------------------

def made_up_stop(force):
    """The load cell during 1 s at rest, 1 s of pushing, and 4 s in which force(ms) is left. 1 is all of it."""
    dice, start = random.Random(7), 5 * 10**12
    push, event = start + 10**9, start + 2 * 10**9
    cell = []
    for ns in range(start, event + 4 * 10**9, 505_900):
        share = 0.0 if ns < push else 1.0 if ns < event else force((ns - event) / 1e6)
        cell.append((ns // 1000 % (1 << 32), 0.3 - 0.02 * share + dice.gauss(0, 0.0002)))
    clock = [(ns, (ns + 10**6) // 1000 % (1 << 32), ns + 2 * 10**6)
             for ns in range(start, event + 4 * 10**9, 20 * 10**6)]
    return delay.Recording([(start, 0.0, 0.0), (push, 0.0, 1.0), (event, 1.0, 0.0)], [], cell, clock)


def swinging(ends: float, hertz: float):
    """The motor lets go after so many ms, and the arm swings until the friction has stopped it."""
    return lambda ms: (1.0 if ms < ends else
                       math.cos((ms - ends) / 1000 * math.tau * hertz) * max(0.0, 1 - (ms - ends) / 50))


@pytest.mark.parametrize("force, gone, back, good", [
    (lambda ms: float(ms < 40), 40, None, True),
    (lambda ms: math.exp(-ms / 10), 23, None, True),
    (lambda ms: float(ms < 150), 150, None, False),
    (lambda ms: 1.0, None, None, False),
    (lambda ms: float(ms < 40 or ms > 2000), 40, 2000, False),
    (swinging(30, 50), 34.4, None, True),
    (swinging(102, 39), 108, None, True),           # what a good motor does at worst: its watchdog and the slowest arm
    (lambda ms: float(ms < 125), 125, None, False),
    (lambda ms: 0.0 if 10 < ms < 10.6 else float(ms < 150), 150, None, False)])      # one wrong sample
def test_the_last_push_is_judged(force, gone, back, good, tmp_path):
    made_up_stop(force).write(tmp_path)
    result = last_push.last_push(delay.Recording.read(tmp_path))
    assert result.gone == (None if gone is None else pytest.approx(gone, abs=1.5))
    assert result.back == (None if back is None else pytest.approx(back, abs=60))
    assert result.good() == good, result.in_words()


@pytest.mark.parametrize("ends, missing, gone, said", [
    (124, (60, 125), 125, "Do it again"),           # a straight line across the gap would say 118 ms, so good
    (30, (20, 60), 60, "within our limit"),
    (150, (20, 90), 150, "STOP THE TRIAL"),         # the samples are back before the force ends
    (150, (130, 160), 160, "STOP THE TRIAL")])
def test_missing_samples_never_make_the_push_look_shorter(ends, missing, gone, said):
    recording = made_up_stop(lambda ms: float(ms < ends))
    clock, event = delay.BoardClock(recording.clock), recording.steps[-1][0]
    recording.cell = [s for s in recording.cell if not missing[0] < (clock(s[0]) - event) / 1e6 < missing[1]]
    result = last_push.last_push(recording)
    assert gone <= result.gone <= gone + 1.5 and said in result.verdict()
    assert ("No sample came" in result.in_words()) == (gone == missing[1])


def test_a_load_cell_without_a_force_proves_nothing():
    recording = made_up_stop(lambda ms: 0.0)
    recording.cell = [(us, 0.3) for us, _ in recording.cell]
    with pytest.raises(ValueError, match="does not see the torque"):
        last_push.last_push(recording)


# ----- the rig's board ------------------------------------------------------------------------------------------------

@pytest.fixture
def simulated_board(tmp_path):
    """The port of a simulated Teensy that reads the torque from tmp_path."""
    process = subprocess.Popen([sys.executable, HERE / "sim_teensy.py", tmp_path], stdout=subprocess.PIPE, text=True)
    yield process.stdout.readline().strip()
    process.kill()
    process.communicate()


PERMIT, CLOSED, STOP = msg.Input.CONTACTOR_PERMITTED, msg.Input.CONTACTOR_CLOSED, msg.Input.STOP_REQUESTED


@pytest.mark.parametrize("said, inputs, volts, warm, state, faults", [
    ("", PERMIT | CLOSED, 48.0, 25.0, "OFF", 0),
    ("red button", PERMIT | CLOSED | STOP, 48.0, 25.0, "OFF", 0),
    ("BUS_OVERVOLTAGE", CLOSED | STOP, 54.5, 25.0, "FAULT", msg.Fault.BUS_OVERVOLTAGE),
    ("contactor has opened", PERMIT, 48.0, 25.0, "OFF", 0),
    ("only 3 V", PERMIT | CLOSED, 3.0, 25.0, "OFF", 0),
    ("60 °C", PERMIT | CLOSED, 48.0, 60.0, "OFF", 0)])
def test_each_trouble_gets_its_name(said, inputs, volts, warm, state, faults):
    status = msg.Status(inputs=inputs, bus_voltage=volts, state=msg.State[state], faults=faults)
    status.case_temperature[:] = [25.0, warm, 25.0, math.nan]
    trouble = rig_board.trouble(status)
    assert said in trouble and bool(said) == bool(trouble)


def test_the_board_gives_power_and_tells_force_and_time(simulated_board, tmp_path, capsys):
    (tmp_path / "torque").write_bytes(sim_teensy.CURVE.pack(0, 0, 1.0, 1.0, 0.5))
    begun = time.monotonic_ns()
    board = rig_board.RigBoard(simulated_board)
    board.power_on(10)
    assert comes_true(lambda: len(board.cell) > 2000 and len(board.clock) > 20 or board.problem)
    assert board.problem == ""
    cell, clock = list(board.cell), delay.BoardClock(list(board.clock))
    values = [value for _, value in cell]
    assert sum(values) / len(values) == pytest.approx(sim_teensy.PER_NM, rel=0.02)
    times = [clock(us) for us, _ in cell]
    gaps = sorted(b - a for a, b in zip(times, times[1:]))
    assert gaps[len(gaps) // 2] == pytest.approx(sim_teensy.SAMPLE_US * 1000, abs=3000)     # no sample twice
    assert begun - clock.error_at(cell[0][0]) < times[0]
    assert times[-1] < time.monotonic_ns() + clock.error_at(cell[-1][0])
    (tmp_path / "red_button").touch()
    assert comes_true(lambda: board.problem) and board.problem == "somebody pressed the red button"
    board.power_off()
    said = capsys.readouterr().out
    assert said.startswith(f"VIRTUAL board at {simulated_board}\n") and "taken its permit back" in said
    assert board._board.wait(5, lambda s: not s.permit)


def test_nobody_else_gets_the_port(simulated_board):
    """Two programs would take each other's answers away."""
    board = rig_board.RigBoard(simulated_board)
    with pytest.raises(rig_board.Wrong, match="Another program uses it"):
        rig_board.RigBoard(simulated_board)
    board.power_off()


KILLED = """import sys
import rig_board
rig_board.RigBoard(sys.argv[1]).power_on(10)
print("power", flush=True)
sys.stdin.read()"""


def test_a_killed_program_leaves_no_power_to_the_next(simulated_board):
    """The next one still has a question to ask, and the simulated person presses START as soon as there is a permit."""
    killed = subprocess.Popen([sys.executable, "-c", KILLED, simulated_board], cwd=HERE, text=True,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    assert any(line == "power\n" for line in killed.stdout)
    killed.kill()
    killed.communicate()
    board = rig_board.RigBoard(simulated_board)
    board._board.wait(0.3)
    assert not board._board.now.permit and not board._board.now.closed
    board.power_off()


# ----- the drive files ------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", FILES)
def test_each_mode_changes_only_mode_and_limits(name):
    plain = load(name)
    assert plain == load(name, "csv")
    for mode in drive_file.MODES:
        changed = load(name, mode)
        for slave, slave_plain in zip(changed["slaves"], plain["slaves"]):
            axis, axis_plain = slave["axes"][0], slave_plain["axes"][0]
            assert axis.pop("mode") == mode
            limits = axis.pop("limits")
            assert ("torque_nm" in limits) == (mode == "cst") and ("acceleration_rad_s2" in limits) != (mode == "cst")
            assert axis == {k: v for k, v in axis_plain.items() if k not in ("mode", "limits")}
            assert {**slave, "axes": None} == {**slave_plain, "axes": None}
        assert {**changed, "slaves": None} == {**plain, "slaves": None}


def test_the_file_for_two_drives_is_up_to_date():
    made = subprocess.run([sys.executable, HERE / "drive_file.py", "rmd_x4.yaml", "rmd_x6.yaml", "--bus", "rig_x4_x6"],
                          cwd=DRIVES, capture_output=True, text=True, check=True).stdout
    assert made == (DRIVES / "rmd_x4_x6.yaml").read_text(encoding="utf-8"), "Make it again, see drive_file.py"
    both = yaml.safe_load(made)
    assert both["bus"]["name"] == "rig_x4_x6"
    assert [(s["ring_position"], s["axes"][0]["name"]) for s in both["slaves"]] == [(0, "x4"), (1, "x6")]


def test_the_numbers_that_were_worked_out():
    for name, amps, torque_per_amp, limit_nm in (("rmd_x4.yaml", 6.1, 1.8, 3.0), ("rmd_x6.yaml", 9.5, 2.1, 5.0)):
        slave = load(name)["slaves"][0]
        written = {(s["index"], s["subindex"]): s["value"] for s in slave["startup_sdo"] + slave["stored_sdo"]}
        rated = slave["axes"][0]["factors"]["torque"]["motor_rated_torque_nm"]
        assert rated == pytest.approx(amps * torque_per_amp)
        assert written[0x6085, 0] == round(20 * COUNTS_PER_RAD)
        assert written[0x6084, 0] == written[0x6085, 0]
        assert written[0x6065, 0] == round(0.35 * COUNTS_PER_RAD)
        assert written[0x6072, 0] == pytest.approx(limit_nm / rated * 1000, abs=1)
        assert load(name, "cst")["slaves"][0]["axes"][0]["limits"]["torque_nm"]["max"] < limit_nm


def test_no_file_lets_plem_reset_a_fault_by_itself():
    """The reset restarts the drive and deletes its torque limit, and nobody would have asked for it."""
    for file in DRIVES.glob("*.yaml"):
        assert yaml.safe_load(file.read_text(encoding="utf-8"))["fault_reset"] == {"policy": "none", "pulse_ms": 0}


def test_the_real_product_code_stays_in_the_files():
    for file in DRIVES.glob("*.yaml"):
        text = file.read_text(encoding="utf-8")
        assert all(slave["product_code"] == 0 for slave in yaml.safe_load(text)["slaves"])
        copy = drive_file.with_stand_in(text, 1)
        assert all(slave["product_code"] == 1 for slave in yaml.safe_load(copy)["slaves"])
        assert "Never use this file on a drive" in copy


# ----- with PLEM ------------------------------------------------------------------------------------------------------

needs_plem = pytest.mark.skipif(not shutil.which("plem-drive"), reason="PLEM is not sourced, see README.md")


@needs_plem
@pytest.mark.parametrize("mode", drive_file.MODES)
@pytest.mark.parametrize("name", FILES)
def test_plem_accepts_the_file(name, mode, tmp_path):
    text = drive_file.with_mode((DRIVES / name).read_text(encoding="utf-8"), mode)
    (tmp_path / "drive.yaml").write_text(drive_file.with_stand_in(text, 1), encoding="utf-8")
    check = subprocess.run(["plem-drive", "check", tmp_path / "drive.yaml"], capture_output=True, text=True)
    assert check.returncode == 0, check.stdout + check.stderr


@needs_plem
@pytest.mark.parametrize("mode", drive_file.MODES)
@pytest.mark.parametrize("name", FILES)
def test_the_simulated_motors_do_what_they_are_told(name, mode):
    """0.5 rad/s, 0.4 rad further, or 1 N·m against the lock. A busy computer gets more tries: PLEM stops the motors
    when it does not get enough of the processor."""
    import stop_times       # needs PLEM

    for _ in range(TRIES):
        run = stop_times.Run(DRIVES / name, mode, locked=mode == "cst")
        bus = run.bus
        reached = {"csv": lambda: bus.velocities, "csp": lambda: bus.positions,
                   "cst": lambda: dict(zip(bus._joints.name, bus._joints.effort))}[mode]
        try:
            works = run.begin(stop_times.COMMAND.get(mode, 0.0))
            wanted = pytest.approx(run.goals or run.command, abs=0.02)
            if works:
                comes_true(lambda: reached() == wanted or not bus.status.operation_enabled)
            works = works and bus.status.operation_enabled
            seen, reasons = reached(), run.plem.reasons()
        finally:
            rows = run.end()
        if works:
            break
    assert works, reasons
    assert seen == wanted
    for drive in {row["drive"] for row in rows}:
        words = [row["controlword"] for row in rows if row["drive"] == drive]
        assert "0x000f" in words and words[-1] == "0x0006"      # it worked, and PLEM left it switched off


@contextlib.contextmanager
def simulated_plem(folder: Path, name: str, mode: str, missed: int = 200):
    """PLEM on the simulated line, with drives that bear so many missed cycles. The real ones may bear 4, a busy
    computer misses more."""
    with (folder / "plem.txt").open("w") as output:
        plem = subprocess.Popen([HERE / "run_simulated.sh", DRIVES / name, mode], stdout=output, stderr=output,
                                env={**os.environ, "SIM_DIR": str(folder), "SIM_MISSED": str(missed)})
    try:
        yield
    finally:
        plem.send_signal(signal.SIGINT)
        plem.wait(30)


def said_by(program: str, *arguments: str, when: dict) -> tuple[int, str]:
    """Runs a program without a terminal, so that it asks no question. Does what `when` says as soon as a text comes.
    Returns the exit code and all that the program said."""
    process = subprocess.Popen([sys.executable, "-u", HERE / program, *arguments], text=True,
                               stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    said = ""
    for line in process.stdout:
        said += line
        for text, happen in when.items():
            if text in line:
                happen()
    return process.wait(30), said


def words_on_the_line(folder: Path) -> list[dict]:
    with (folder / "bus.csv").open(newline="") as file:
        return list(csv.DictReader(file))


@needs_plem
@pytest.mark.parametrize("name, mode, wanted, reached", [
    ("rmd_x4_x6.yaml", "csv", ("x4=0.5", "x6=-0.5"), ("  0.500 rad/s", " -0.500 rad/s")),
    ("rmd_x4.yaml", "cst", ("x4=-1",), (" -1.00 N·m",))])
def test_turn_does_what_it_is_told(name, mode, wanted, reached, tmp_path):
    """And PLEM leaves the motors switched off afterwards. A busy computer gets more tries."""
    bus = "sim_" + load(name)["bus"]["name"]
    for number in range(TRIES):
        folder = tmp_path / str(number)
        folder.mkdir()
        with simulated_plem(folder, name, mode):
            ended, said = said_by("turn.py", bus, *wanted, "--seconds", "4", when={})
        if "HAS SWITCHED OFF" not in said:
            break
    assert ended == 0 and "PLEM has switched the motors off." in said, said
    last = [line for line in said.splitlines() if " turns " in line][-1]
    assert all(value in last for value in reached), said
    assert "0x0006" in [row["controlword"] for row in words_on_the_line(folder)][-1:]


@needs_plem
def test_turn_waits_for_an_enter_after_its_question(tmp_path):
    """Whoever pressed Enter twice at the start has not said yes."""
    keyboard, terminal = os.openpty()
    os.write(keyboard, b"\n\n")
    with simulated_plem(tmp_path, "rmd_x4.yaml", "csv"):
        process = subprocess.Popen([sys.executable, "-u", HERE / "turn.py", "sim_rig_x4", "x4=0.5", "--seconds", "2"],
                                   stdin=terminal, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        said = b""
        while b"red button?" not in said and process.poll() is None:
            said += os.read(process.stdout.fileno(), 4096)
        time.sleep(2)
        assert "0x0237" not in [row["statusword"] for row in words_on_the_line(tmp_path)], said.decode()
        os.write(keyboard, b"\n")
        said += process.communicate(timeout=60)[0]
    assert "0x0237" in [row["statusword"] for row in words_on_the_line(tmp_path)], said.decode()


@needs_plem
def test_turn_leaves_a_stopped_motor_alone(tmp_path):
    """The cable is out for a while. turn.py says so, goes on sending, and nothing may turn again. A motor with a fault
    is not even started: the reset would delete its torque limit. A busy computer gets more tries."""
    for number in range(TRIES):
        folder = tmp_path / str(number)
        folder.mkdir()
        cut, fault = folder / "cut_0", folder / "fault_0"
        with simulated_plem(folder, "rmd_x4.yaml", "csv"):
            _, too_fast = said_by("turn.py", "sim_rig_x4", "x4=2.5", when={})
            _, said = said_by("turn.py", "sim_rig_x4", "x4=0.5", "--seconds", "8",
                              when={"    2 s ": cut.touch, "    5 s ": lambda: cut.unlink(missing_ok=True)})
            before = len(words_on_the_line(folder))
            fault.touch()
            assert comes_true(lambda: any(int(row["statusword"], 16) & 8 for row in words_on_the_line(folder)[before:]))
            fault.unlink()
            ended, with_fault = said_by("turn.py", "sim_rig_x4", "x4=0.5", when={})
        if "NO ANSWER FROM x4" in said:
            break
    assert "outside limits.velocity_rad_s" in too_fast
    assert "NO ANSWER FROM x4" in said and "PLEM HAS SWITCHED OFF" in said and "ON AGAIN" not in said, said
    assert ended == 1 and "x4 in fault" in with_fault, with_fault
    rows = words_on_the_line(folder)
    gave_up = [row["event"] for row in rows].index("no frames: stops by itself")
    assert "0x0237" not in [row["statusword"] for row in rows[gave_up:]]        # it never worked again


@needs_plem
def test_turn_says_which_of_two_motors_is_silent(tmp_path):
    """The cable between them is out for a while. PLEM stops the X4, the X6 stops by itself, neither starts again."""
    for number in range(TRIES):
        folder = tmp_path / str(number)
        folder.mkdir()
        cut = folder / "cut_1"
        with simulated_plem(folder, "rmd_x4_x6.yaml", "csv"):
            _, said = said_by("turn.py", "sim_rig_x4_x6", "x4=0.5", "x6=-0.5", "--seconds", "8",
                              when={"    2 s ": cut.touch, "    5 s ": lambda: cut.unlink(missing_ok=True)})
        if "NO ANSWER FROM x6" in said:
            break
    assert "NO ANSWER FROM x6" in said and "x6: old, and every angle" in said and "ON AGAIN" not in said, said
    for drive in ("0", "1"):
        words = [row["statusword"] for row in words_on_the_line(folder) if row["drive"] == drive]
        worked = "".join("w" if word == "0x0237" else "-" for word in words)
        assert re.fullmatch("-*w+-+", worked), said                             # it worked once, and never again


def recorder(folder: Path, missed: int, program: str, *arguments: str) -> tuple[int, str]:
    """Runs a recorder with a simulated Teensy, PLEM and one X4. Returns the exit code and what the program said."""
    folder.mkdir()
    board = subprocess.Popen([sys.executable, HERE / "sim_teensy.py", folder], stdout=subprocess.PIPE, text=True)
    try:
        with simulated_plem(folder, "rmd_x4.yaml", "cst", missed):
            return said_by(program, "sim_rig_x4", "x4", *arguments, "--teensy", board.stdout.readline().strip(),
                           "-o", str(folder / "recording"),
                           when={"PULL THE NETWORK PLUG": (folder / "cut_0").touch,
                                 "Plug it in again": (folder / "cut_0").unlink})
    finally:
        board.kill()
        board.communicate()


@needs_plem
def test_the_recorder_finds_the_simulated_delay(tmp_path):
    """The simulated motor needs 1.05 ms from the frame to half the torque: 0.4 until its pulse, 0.3 dead, 0.35 to
    rise. A busy computer gets more tries. There the simulated Teensy misses samples too, so 20 of 60 steps will do."""
    for number in range(TRIES):
        folder, found, lost = tmp_path / str(number), [], 60
        ended, said = recorder(folder, 200, "record_delay.py", "--steps", "60")
        if ended == 0:
            found, lost = delay.delays(delay.Recording.read(folder / "recording"))
        if len(found) >= 20:
            break
    assert len(found) >= 20 and len(found) + lost == 60, said
    assert "taken its permit back" in said
    middle = sorted(d.frame_to_cell_50 for d in found)[len(found) // 2]
    assert middle == pytest.approx(1.05, abs=0.3), said
    assert "0x0006" in [row["controlword"] for row in words_on_the_line(folder)][-1:]     # PLEM left the drive off


@needs_plem
@pytest.mark.parametrize("missed", [100, 300])
def test_the_force_after_a_stop_is_timed(missed, tmp_path):
    """The simulated motor lets go after that many ms without a frame. 100 is the time of a real one's watchdog, so that
    has to pass. The program must never find less than the truth. On a busy computer the motor itself can be late, so it
    gets more tries to find no more than 6 ms on top."""
    for number in range(TRIES):
        ended, said = recorder(tmp_path / str(number), missed, "record_stop.py", "cable")
        assert "taken its permit back" in said, said
        gone = re.search(r"nearly all after ([0-9.]+) ms", said)
        if not gone:                    # PLEM had stopped before, because it did not get its millisecond
            continue
        assert float(gone[1]) >= missed and "It did not come back" in said, said
        gap = re.search(r"No sample came for ([0-9]+) ms", said)
        if float(gone[1]) <= missed + 6 + int(gap[1] if gap else 0) and ended == (0 if missed == 100 else 1):
            return
    pytest.fail(said)


@needs_plem
def test_a_force_that_stays_is_noticed(tmp_path):
    """When PLEM is killed, the simulated motor dies with it and its torque stays as it was: the worst that a real one
    could do. A busy computer gets more tries."""
    for number in range(TRIES):
        ended, said = recorder(tmp_path / str(number), 200, "record_stop.py", "kill")
        assert "taken its permit back" in said, said
        if "STILL THERE" in said:
            break
    assert ended == 1 and "STILL THERE" in said, said
