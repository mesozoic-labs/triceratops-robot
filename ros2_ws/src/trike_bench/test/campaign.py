# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Many healthy motors, each different, through all of chapter 9 from `setup-drive` to `speed`, with the truth beside
every number that a program keeps. How many get their full limits? How often is a number farther off than it says? Too
slow for every push: two to four minutes for each motor.

    python campaign.py FILE FIRST LAST      motors FIRST to LAST, the odd ones are X6. One line for each into FILE
    python campaign.py FILE                 counts what stands in FILE
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import time
from pathlib import Path
from unittest import mock

import numpy as np
from bench import Bench, ordinary
from test_rig import BUTTON, DISC, POWER_CUTS, TURNS, angle, by_hand, turned_by_hand

from trike_bench import delay, hold
from trike_bench.board import Trouble
from trike_bench.book import NEEDED
from trike_bench.robot import RIG

A, B, FREE = ({"How does the rig stand": place} for place in ("A", "B", "free"))
MASS, FAST = 3.7615, 100.0          # kg, the virtual steel disc. A motor that gets warm so many times faster
WAYS = {"x4": (1.5, 4.1), "x6": (1.0, 2.4)}     # K/W, from winding to housing and from there into the air
STUDY = 20261228                    # another number, other motors


def draw(n: int) -> tuple[str, dict, float, np.random.Generator]:
    """A healthy motor on a rig as good as chapter 9 asks for: its size, what is real, the N·m that it holds for good."""
    dut, rng = "x6" if n % 2 else "x4", np.random.default_rng((STUDY, n))
    u, real = rng.uniform, ordinary(dut, STUDY + n)
    if rng.random() < 0.25:
        real["kt"] *= math.sqrt(0.5)                        # one that counts peak amperes
    lightest, heaviest = (0.0106, 0.106) if dut == "x4" else (0.020, 0.032)
    real |= {"inertia": math.exp(u(math.log(lightest), math.log(heaviest))), "delay": u(0.0005, 0.006),
             "jitter": u(0.0, 0.004) if rng.random() < 0.5 else 0.0}
    good = u(6.5, 10.0) if dut == "x4" else u(8.5, 13.0)
    return dut, real | by_hand(real, good, tau=u(8.0, 45.0), dut=dut), good, rng


def slowest(real: dict, rng: np.random.Generator) -> float:
    """ms that 99 of 100 steps need from the cable to the torque: a command every 2 ms, and the last one decides."""
    each = rng.uniform(0.0, 1000.0 * real["jitter"], (40000, 12)) - 2.0 * np.arange(12)
    return float(np.percentile(1000.0 * real["delay"] + np.maximum(each.max(axis=1), each[:, 0]) + 0.16, 99))


def row(kind: str, low: float, high: float, inertia: float | None) -> list[int]:
    """Which lines of the table of decisions follow from a motor that holds between low and high. 0 is the best."""
    found = [next(i for i, (least, _) in enumerate(rows) if value >= least)
             for _, rows in hold.tables(kind, inertia, RIG["needed"]) for value in (low, high)]
    return [max(found), min(found)]


def evening(n: int) -> dict:
    """One motor, everything in the order of chapter 9. What is refused is taken once more, as the programs ask for."""
    dut, real, good, rng = draw(n)
    begin, kind, folder = time.process_time(), dut.upper(), tempfile.TemporaryDirectory()
    bench = Bench(Path(folder.name), STUDY + n, dut=dut, real=real)
    book = bench.book
    book.content |= {"synthetic": True, "load_cell": {"newton_per_mV_per_V": 245.25, "zero": 0.0, "date": "2026-01-01"}}
    book.save()
    out = {"motor": n, "kind": kind, "refused": [], "numbers": {}, "friction": real["friction"]}

    def go(command, *arguments, name="", **how) -> dict:
        """One command, at most twice."""
        for _ in range(2):
            try:
                result = bench.run(command, *arguments, **how)
                why = "; ".join(result.get("why") or []) if not result.get("good", True) else ""
            except Trouble as problem:
                result, why = {}, " ".join(str(problem).split())
            if not why:
                return result
            out["refused"].append([name or command, why])
        return {}

    def number(name, truth, said, error) -> None:
        out["numbers"][name] = [truth, said, error]

    last = [0.0]

    def looks(_) -> str:
        now = angle(bench)
        way, last[0] = "a" if now > last[0] else "c", now
        return way

    go("setup-drive", answers={"serial number on its label": f"M{n}"})
    go("first-motion")
    found = go("direction", answers={"did it turn": looks})
    truth = next(t for t in bench.world.truth["drives"] if t["slot"] == "dut")
    out["direction"] = found.get("value") == truth["direction"]
    go("remember", answers={"by about a quarter": turned_by_hand(bench, 100)}, deeds=POWER_CUTS)
    for turn in (1, 2):
        found = go("torque-constant", name=f"torque-constant {turn}", bench="arm")
        if found:
            number(f"torque per ampere {turn}", real["kt"] * (1.0 + real["kt_warm"] * (found["motor_C"] - 25.0)),
                   found["value"], found["error"])
            number(f"friction {turn}", 0.5 * real["friction"] * (1.0 + real["friction_minus"]), found["friction"],
                   found["friction_error"])
        if turn == 1:
            found = go("scaling", bench="arm", answers=A)
            for x in ("torque_range", "kp_max", "kd_max"):
                if x in found:
                    number(x, truth[f"motion_{x}"] * real["own_idea"], found[x], found["error"] * found[x])
    drive = bench.book.drive(f"M{n}")
    out["full"] = all(what in drive for what in NEEDED)
    go("gear", bench="arm")
    found = go("delay", bench="arm")
    if found:       # the computer's own part is no matter of the motor
        half = 0.5 * delay.LATER_MS
        number("delay, 99 %", slowest(real, rng), found["cable_to_torque_ms"]["p99"] - half,
               found["clock_error_ms"] + half)
    held, plain = {}, hold.sweep

    def presses(*arguments, **more):    # The holding is over, now it presses up and down, and warmth takes its time again
        last[0] = bench.world.present["supply_A"]
        bench.world.set(winding_heat=FAST, case_heat=FAST * real["case_heat"])
        return plain(*arguments, **more)

    looks_at = {"What does the supply show now": lambda _: f"{bench.world.present['supply_A']:.2f}",
                "did you write down last": lambda _: f"{last[0]:.2f}"}
    def resists(room: float) -> float:          # copper, as much warmer than the room as it may get
        return 1.0 + real["copper"] * (room + hold.RISE - 25.0)

    for place, turned in TURNS.items():         # each on another day: another room, and its own noise
        warm, waits = 25 if place == "built" else 44, rng.uniform(0.0, 2.0)     # °C. From 45 on hands may turn the rod end
        room = {"air": real["air"] + rng.uniform(-2.0, 2.0), "air_rate": rng.uniform(-0.5, 2.0)}

        def before(world, warm=warm, waits=waits) -> None:
            world.run(waits)
            world.command(f"heat 1 {warm}")

        with mock.patch.object(hold, "sweep", presses):
            held = go("hold", "--heat-speed", f"{FAST:g}", name=f"hold {place}", bench="arm", heat_speed=FAST,
                      answers=looks_at | {"upper rod end sit": place}, real=room | {"rod_out": turned}, prepare=before)
        if held:        # by_hand() knows nothing of magnets that get weaker when they are warm
            true = good * (math.sqrt(resists(real["air"]) / resists(held["room_C"]))
                           * (1.0 + real["kt_warm"] * (held["room_C"] + hold.RISE - 25.0)))
            middle = 0.5 * (held["low"] + held["high"])
            number(f"hold {place}", true, middle, held["high"] - middle)
            out[f"minutes {place}"] = [held["minutes"], held["ended"]]
            inside, outside = WAYS[dut]         # the virtual plate is half as warm as the housing
            if "watts" in held:     # by_hand() makes some whose copper turns so little into heat that nobody believes it
                number(f"winding to plate {place}", inside + outside / 2.0, held["winding_to_plate_K_per_W"],
                       held["winding_to_plate_error"])
                number(f"mount to air {place}", 2.0 / outside, held["mount_to_air_W_per_K"], held["mount_to_air_error"])
    lever = {"x4": 0.16, "x6": 0.11}[dut]
    found = go("gear", "--hole", f"{1000 * lever:g}", name="gear, other hole", bench="arm", arm_length=lever)
    if found.get("gear_deg_per_Nm"):
        number("gear", math.degrees(1.0 / real["gear"]), found["gear_deg_per_Nm"], found["gear_error"])
        out["play"] = [math.degrees(real["play"]), found["play_deg"]]
    go("scaling", name="scaling free", answers=FREE)
    go("first-braking", answers=FREE)
    go("inertia", name="inertia free", answers=FREE)
    go("first-braking", name="first-braking, disc", bench="disc", answers=B)
    go("first-braking", "--button", name="first-braking, button", bench="disc", answers=B, deeds=BUTTON)
    weighed = DISC | {"steel disc weigh": f"{MASS * (1.0 + rng.uniform(-0.003, 0.003)):.3f}"}
    found = go("inertia", bench="disc", answers=B | weighed)
    if "rotor_error" in found:
        number("rotor", real["inertia"], found["rotor"], found["rotor_error"])
    go("speed", bench="disc", answers=B)
    cork = {"X4": rng.uniform(3.0, 7.0), "X6": rng.uniform(5.0, 8.0)}[kind]
    go("brake", bench="brake", brake=cork, answers={"Turn the nut": ""})
    if held:
        rotor = hold.heaviest(bench.book.drive(f"M{n}"))
        out["row"] = {"truth": row(kind, true, true, real["inertia"])[0], "too_close":
                      (said := row(kind, held["worst_low"], held["worst_high"], rotor))[0] != said[1], "planned": said[0]}
    folder.cleanup()
    return out | {"seconds": round(time.process_time() - begin)}


def count(lines: list[dict]) -> str:
    said = []
    for kind in ("X4", "X6"):
        motors = [m for m in lines if m["kind"] == kind]
        if not motors:
            continue
        full = [m for m in motors if m["full"]]
        said.append(f"{kind}: {len(motors)} motors. Full limits: {len(full)}. Right direction: "
                    f"{sum(m['direction'] for m in motors)}")
        for name in dict.fromkeys(name for m in motors for name in m["numbers"]):
            rows = [(m["motor"], *m["numbers"][name]) for m in motors if name in m["numbers"]]
            off = np.array([(value - truth) / error for _, truth, value, error in rows])
            far = np.array([100.0 * (value / truth - 1.0) for _, truth, value, _ in rows])
            claimed = np.array([100.0 * error / truth for _, truth, _, error in rows])
            outside = [f"motor {row[0]}: {o:+.2f}" for row, o in zip(rows, off) if abs(o) > 1.0]
            said.append(f"  {name}: {len(rows)} measured, {far.min():+.1f} to {far.max():+.1f} % off, claimed "
                        f"{claimed.min():.1f} to {claimed.max():.1f} %, farthest {np.abs(off).max():.2f} of the claimed "
                        f"error, outside: {len(outside)}" + (f" ({', '.join(outside)})" if outside else ""))
        plays = np.array([m["play"] for m in motors if "play" in m])
        if len(plays):
            said.append(f"  play: {np.min(plays[:, 1] - plays[:, 0]):+.3f} to {np.max(plays[:, 1] - plays[:, 0]):+.3f} "
                        "degrees off")
        rows = [m for m in motors if "row" in m]
        better = [m["motor"] for m in rows if m["row"]["planned"] < m["row"]["truth"]]
        said.append(f"  the table of decisions: {len(rows)} motors, right "
                    f"{sum(m['row']['planned'] == m['row']['truth'] for m in rows)}, too close to call "
                    f"{sum(m['row']['too_close'] for m in rows)}, better than the truth: {len(better)} {better or ''}")
        for m in motors:
            said += [f"  motor {m['motor']}, friction {m['friction']:.2f}, {name}: {why}" for name, why in m["refused"]]
    return "\n".join(said)


if __name__ == "__main__":
    file, *ends = sys.argv[1:]
    if ends:
        for motor in range(int(ends[0]), int(ends[1]) + 1):
            line = json.dumps(evening(motor))
            with open(file, "a", encoding="utf-8") as out:
                out.write(line + "\n")
    print(count([json.loads(line) for line in Path(file).read_text(encoding="utf-8").splitlines()]))
