# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Run the circuit simulations with ngspice and compare the results with what the design needs.

    python -m electrical.simulate            run everything (about half a minute)
    python -m electrical.simulate watchdog   only the decks whose name contains the word

The netlists stay in electrical/spice/. supervisor.sub is written from boards.yaml, so the simulated board is the board
that gets soldered. Values that calc.py decides are put into the decks here. Install: apt-get install ngspice.
"""

from __future__ import annotations

import math
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

from electrical import calc
from electrical.boards import load_boards, spice

SPICE = Path(__file__).with_name("spice")
BOARD = "TR-E-102"
LAST_BEAT, PRESSED = 0.6, 0.2       # s, when the heartbeat ends in watchdog.cir and START is pressed in start.cir


@dataclass
class Case:
    """One run of a deck: the values that differ from the deck's own, and the limits for what it measures."""

    deck: str
    text: str
    limits: dict[str, tuple[float | None, float | None]]
    values: dict[str, float] = field(default_factory=dict)
    parts: dict[str, float] = field(default_factory=dict)       # scale parts of the board, to try their tolerance


def run(deck: str, values: dict[str, float] | None = None, parts: dict[str,
                                                                       float] | None = None) -> dict[str, float | None]:
    """Results of the deck's `meas` lines. None if the event never came."""
    text = (SPICE / f"{deck}.cir").read_text()
    models = (SPICE / "models.inc").read_text()
    for name, new in (values or {}).items():
        pattern = re.compile(rf"(?<=[ ]){name}=\S+")
        hits = 0
        for source in ("text", "models"):
            changed, n = pattern.subn(f"{name}={new:g}", text if source == "text" else models)
            hits += n
            if source == "text":
                text = changed
            else:
                models = changed
        if not hits:
            raise ValueError(f"{deck}.cir has no parameter {name}")
    with tempfile.TemporaryDirectory() as folder:
        Path(folder, "deck.cir").write_text(text)
        Path(folder, "models.inc").write_text(models)
        Path(folder, "supervisor.sub").write_text(spice(load_boards()[BOARD], parts))
        done = subprocess.run(["ngspice", "-b", "deck.cir"], cwd=folder, capture_output=True, text=True, timeout=120)
    out: dict[str, float | None] = {}
    for name in re.findall(r"^\s*meas\s+\w+\s+(\w+)", text, re.M):
        found = re.findall(rf"^{name}\s*=\s*(\S+)", done.stdout, re.M | re.I)
        out[name] = float(found[-1]) if found else None
    if all(v is None for v in out.values()):
        raise RuntimeError(f"{deck}: ngspice gave no result\n{done.stdout[-2000:]}\n{done.stderr[-2000:]}")
    return out


def supervisor_file() -> str:
    return spice(load_boards()[BOARD])


def cases() -> list[Case]:
    hz = calc.ROBOT["control"]["loop_hz"] / 2           # the firmware changes the pin once per cycle
    slow = hz / 2                                       # the fallback to half the loop rate
    limit = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    full, clamp = calc.BUS["full"], calc.BUS["clamp"]
    leg, front = calc.leg_regeneration(), calc.leg_regeneration("fl")
    # K3, a 12 V relay with 140 ohm (maker): pulls in at 9.6 V or less, stands 13.2 V, must have let go at 1.2 V
    on = {"v_coil": (9.6, 13.2), "i_low": (0.0274, None), "t_on": (0.0, 0.2), "i_driver": (None, 1.2)}
    gone = {"t_off": (0.6, 0.6 + calc.WATCHDOG_HOLD)}
    never = {"i_high": (None, 0.0086)}
    weak = {"C201": 0.8, "C202": 0.8, "R207": 1.05}
    supply = {"VS": calc.SUPPLY_VOLTAGE, "ILIM": calc.SUPPLY_LIMIT, "CBUS": calc.bus_capacitance(),
              "RPRE": calc.PRECHARGE, "RBLEED": calc.BLEEDER}
    started = {"t_k2": (0.3, 0.8), "v_gap": (None, 10), "i_inrush": (None, 250), "e_r1": (None, 20),
               "v_bus": (calc.SUPPLY_VOLTAGE - 0.5, None)}
    brake = {"VON": calc.CLAMP_ON[1], "VOFF": calc.CLAMP_OFF[0], "RBRAKE": calc.BRAKE_RESISTOR,
             "C1": calc.BUS_CAPACITOR,
             "CCL": calc.CLAMP_CAPACITOR, "P": leg}
    stop = {"VS": calc.SUPPLY_VOLTAGE, "C1": calc.BUS_CAPACITOR, "RBLEED": calc.BLEEDER, "RBRAKE": calc.BRAKE_RESISTOR,
            "IDLE": 0.0}
    # the test in part E of chapter 12: 2 seconds after the click BUS LIVE tells a working clamp from a broken one
    dark = {"t_10": (None, 2.0), "v_2": (None, 10.0), "t_6": (None, 5.0)}
    lit = {"v_2": (20.0, None), "t_6": (4.0, None)}
    return [
        Case("watchdog", f"heartbeat {hz:g} Hz, then stuck low", on | gone, {"FHB": hz}),
        Case("watchdog", f"heartbeat {hz:g} Hz, then stuck high", on | gone, {"FHB": hz, "LEVEL": 3.3}),
        Case("watchdog", f"heartbeat {slow:g} Hz, then stuck high", on | gone, {"FHB": slow, "LEVEL": 3.3}),
        Case("watchdog", "all tolerances against it: weak capacitors, low supply, high drops, warm coil", on,
             {"FHB": slow, "V24": 22.8, "DROPH": 1.8, "DROPL": 1.8, "RK3": 160}, weak),
        Case("watchdog", "all tolerances the other way: is the coil overloaded, does it let go in time?", on | gone,
             {"FHB": hz, "V24": 25.2, "DROPH": 1.1, "DROPL": 1.0, "RK3": 130, "LEVEL": 3.3},
             {"C201": 1.2, "C202": 1.2, "R207": 0.95}),
        Case("watchdog", "no heartbeat at all, pin held at 5 V", never | {"i_first": (None, 0.045)},
             {"TSTOP": 0.0, "LEVEL": 5.0}),
        Case("watchdog", "permit withdrawn while the heartbeat runs", {"t_off": (0.5, 0.7)}, {"PERMITOFF": 0.5}),
        Case("watchdog", "bus at 54.0 V", never, {"VBUS": calc.BUS["trip"]}),
        Case("watchdog", "supply at 54.0 V", never, {"VSUPPLY": calc.BUS["trip"]}),
        Case("start", "normal start", started, supply),
        Case("start", "supply limited to 1 A, as in the first tests", started, supply | {"ILIM": 1.0}),
        Case("start", "lowest supply voltage", {"t_k2": (0.3, 0.8), "v_gap": (None, 10)},
             supply | {"VS": calc.BUS["warn_low"]}),
        Case("start", "supply far too low: K2 stays open", {"k2_drive": (None, 0.1)}, supply | {"VS": 35}),
        Case("start", "short circuit on the bus: K2 stays open", {"k2_drive": (None, 0.1), "p_r1": (None, 120)},
             supply | {"RSHORT": 0.05}),
        Case("brake", f"three X4 push back {leg:.0f} W for 0.3 s, supply at 48 V",
             {"v_drive": (None, clamp), "v_supply": (None, 48.1)}, brake),
        Case("brake", f"three X4 push back {leg:.0f} W for 0.3 s, supply at {full:g} V", {"v_drive": (None, clamp)},
             brake | {"VS": full}),
        Case("brake", f"two X4 and an X6 push back {front:.0f} W for 0.3 s, supply at 48 V",
             {"v_drive": (None, clamp), "v_supply": (None, 48.1)}, brake | {"P": front}),
        Case("overvoltage", "supply turned up at 10 V per second", {"v_bus": (None, limit)},
             {"CBUS": calc.bus_capacitance()}),
        Case("stop", "clamp works, no drives connected", dark, stop),
        Case("stop", "clamp works, its capacitors all at the input", dark, stop | {"CIN": 0.8e-3, "COUT": 1e-6}),
        Case("stop", "clamp works, its capacitors all at the output", dark, stop | {"CIN": 1e-6, "COUT": 0.8e-3}),
        Case("stop", "clamp works, capacitors all at the output, a voltmeter that takes nothing", dark,
             stop | {"CIN": 1e-6, "COUT": 0.8e-3, "METER": 0}),
        Case("stop", "clamp broken, no drives connected", lit, stop | {"WORKS": 0}),
        Case("stop", "clamp broken, a voltmeter that takes 20 mA", lit, stop | {"WORKS": 0, "METER": 0.02}),
    ]


def words(case: Case, got: dict[str, float | None]) -> str:
    """The result in a few words, for the table in power.md."""
    v = {name: x if x is not None else math.nan for name, x in got.items()}
    if case.deck == "watchdog":
        if "i_first" in case.limits:
            return f"K3 stays off: one pulse of {1000 * v['i_first']:.0f} mA when the permit comes, 69 mA are needed"
        if "i_high" in case.limits:
            return f"K3 stays off, at most {1000 * v['i_high']:.1f} mA in its coil"
        out = [f"{v['v_coil']:.1f} V at the coil of K3"] if "v_coil" in case.limits else []
        if "t_off" in case.limits:
            out.append(f"K3 lets go after {1000 * (v['t_off'] - case.values.get('PERMITOFF', LAST_BEAT)):.0f} ms")
        return ", ".join(out)
    if case.deck == "start":
        if got["t_k2"] is None:
            return f"R1 takes {v['p_r1']:.0f} W at most and {v['e_r1']:.0f} J in the first second"
        return (f"K2 closes {v['t_k2'] - PRESSED:.2f} s after START with {v['v_gap']:.1f} V across it, "
                f"{v['i_inrush']:.0f} A for a moment, "
                f"R1 takes {v['e_r1']:.0f} J")
    if case.deck == "brake":
        return f"at most {v['v_drive']:.1f} V at the drive, the brake resistor takes {v['e_brake']:.0f} J"
    if case.deck == "overvoltage":
        return f"trip at {v['v_trip']:.1f} V, the bus reaches {v['v_bus']:.1f} V"
    return f"{v['v_2']:.0f} V after 2 s, dark (below 6 V) after {v['t_6']:.1f} s"


def failures(case: Case, got: dict[str, float | None]) -> list[str]:
    out = []
    for name, (low, high) in case.limits.items():
        v = got[name]
        if v is None or (low is not None and v < low) or (high is not None and v > high):
            out.append(f"{name} = {v} is outside {low} to {high}")
    return out


def run_all(word: str = "") -> list[tuple[Case, dict[str, float | None], list[str]]]:
    chosen = [c for c in cases() if word in c.deck]
    with ThreadPoolExecutor(2) as pool:
        results = list(pool.map(lambda c: run(c.deck, c.values, c.parts), chosen))
    return [(c, r, failures(c, r)) for c, r in zip(chosen, results)]


def main() -> int:
    if not shutil.which("ngspice"):
        print("ngspice is not installed: apt-get install ngspice")
        return 1
    bad = 0
    for case, got, wrong in run_all(sys.argv[1] if len(sys.argv) > 1 else ""):
        bad += bool(wrong)
        numbers = "  ".join(f"{k}={v:.4g}" if v is not None else f"{k}=never" for k, v in got.items())
        print(f"{'FAIL' if wrong else 'ok  '} {case.deck}: {case.text}\n       {numbers}")
        for w in wrong:
            print("       " + w)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
