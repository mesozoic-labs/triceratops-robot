# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Tries the two boards in ngspice: every terminal with a wrong voltage, and the circuits that protect them.

    python -m electrical.pcb.simulate            everything, a few minutes
    python -m electrical.pcb.simulate terminals  only what the word names: work, terminals, guard or crowbar

The circuit comes from boards.yaml, so what is tried is what gets made. The models are simple and written by hand from
the data sheets. They hold typical values unless a case says otherwise. Nothing here is measured.
"""

from __future__ import annotations

import math
import re
import subprocess
import sys
import tempfile
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

from electrical.boards import DIODES, SWITCH, TRANSISTORS, Board, load_boards, types, value
from robot.definition import load

SPICE = Path(__file__).parents[1] / "spice"
MODELS = """\
.param VREF=2.495 IDLE=0.4m VTP=-1.8 KPP=2.6
* P-channel MOSFET SI2319A: threshold -1 to -3 V, 40 V
.model MSI2319A PMOS(level=1 vto={VTP} kp={KPP} rs=5m rd=5m lambda=0.02)
.model BSI2319A D(is=1e-12 rs=20m n=1.05 cjo=100p tt=20n bv=42 ibv=1m)
.model B2N7002 D(is=1e-12 rs=1 n=1.05 cjo=20p bv=65 ibv=1m)
.model DBODY D(is=1e-14 rs=1)
* TL431B with its three pins: 0.5 us slow, up to 100 mA, 1.9 V when it is fully on, IDLE below its threshold
.subckt REFERENCE r k a
Ir r a 2u
E1 x a r a 1
R1 x y 1k
C1 y a 0.5n
B1 k a I = ((V(y,a) > {VREF}) ? min(2*(V(y,a)-{VREF}),0.1) : 0) * tanh(max(V(k,a)-1.7,0)/0.15)
++ {IDLE} * min(1,max(0,(V(y,a)-1)/1.2)) * tanh(max(V(k,a)-1.2,0)/0.3)
Ck k a 20p
Dk a k DBODY
.ends
* Thyristor BT151S: 15 mA into the gate switch it on within 1 us. From 40 mA on it stays on by itself. 0.9 V and 23 mohm
.subckt THYRISTOR a k g
Vg g g1 0
Rg g1 k 50
Dg g1 k DBODY
Va a a1 0
B1 s1 0 V = ((I(Vg) > 0.015) || ((V(s) > 0.02) && (I(Va) > 0.04))) ? 1 : 0
Rs s1 s 1k
Cs s 0 1n
B2 a1 k I = V(s) * max(0, V(a1,k) - 0.9) / 0.023
Rl a1 k 1meg
.ends
* 3.3 V regulator 1117: 1.1 V drop, 1.1 A at most, a diode from its output back to its input
.subckt REGULATOR i o g
B1 i o I = min(1.1, max(0, 20*(min(V(g)+3.3, V(i)-1.1) - V(o))))
Rq i g 1k
D1 o i DBODY
.ends
* Tracker TLE4250: its output follows ADJ, 90 mA at most, nothing flows back
.subckt TRACKER i a o g
B1 i o I = (V(a,g) > 0.8) ? min(0.09, max(0, 5*(min(V(a), V(i)-0.2) - V(o)))) : 0
Rq o g 100k
.ends
* Optocoupler, class C: at least twice the current of its lamp
.subckt OPTO a k e c
D1 a x DLAMP
V1 x k 0
B1 c e I = 2 * max(0, I(V1)) * tanh(max(0, V(c,e))/0.1)
.model DLAMP D(is=1e-17 n=1.5 rs=5 bv=6)
.ends
* One gate of a 74AHCT125 at its supply v: 40 ohm to one of the rails, and the diodes to both rails
.subckt GATE in off y v
B1 y1 0 V = (V(in) > 1.5) ? V(v) : 0
B2 y1 y I = (V(off) < 1.5) ? V(y1,y)/40 : 0
Rl y1 0 1meg
D1 y v DBODY
D2 0 y DBODY
.ends
* A pin of the Teensy: its diodes to 3.3 V and 0 V
.subckt PIN p v
D1 p v DBODY
D2 0 p DBODY
.ends
* A fuse that resets itself, after a minute: it is so hot by then that it takes PD watts at most
.subckt PTC a b params: RC=1 PD=0.8
B1 a b I = V(a,b) / ({RC} + V(a,b)*V(a,b)/{PD})
.ends
"""
# Where a part has its ammeter, a resistor of SHUNT ohms: at the pin with this name
METERS = {"diode pair": "COM", "diode": "A", "zener": "A", "suppressor": "A", "two-way suppressor": "1", "led": "A",
          "mosfet": "D", "switch": "D", "bjt": "C", "thyristor": "A", "reference": "K", "regulator": "IN",
          "tracker": "I", "optocoupler": "1"}
SHUNT, CLOSED = 0.01, 0.05          # ohms of an ammeter and of a closed switch
# What the firmware drives, and the level that asks more of the parts: pin -> high
OUTPUTS = {1: True, 4: True, 5: True, 6: False, 7: True, 8: True, 10: True, 11: True, 13: True, 22: True, 29: True,
           31: True, 32: False, 35: True}
BUS = load()["bus_voltage"]
# What hangs on the terminals and sockets when everything works: net -> volts, ohms. 0 V stands for a load. The clamp
# works on the bus. Case.supply says how far 5 V and 24 V are off: 5 % too high unless a case says otherwise.
AROUND = {
    "TR-E-101": {"5V": (5, 0.02), "STOP": (24, 1), "FB": (24, 1), "3V3S": (0, 82), "IBUS": (3.3, 100),
                 "VBUS": (BUS["clamp"], 100e3), "CS": (0, 1e5), "MOSI": (0, 1e5), "SCK": (0, 1e5), "MISO": (3.3, 50),
                 "DRDY": (3.3, 50), "HB": (0, 23e3), "PERMIT": (0, 11e3), "LAMP_R": (24, 1200), "LAMP_G": (24, 1200),
                 "FAN": (5, 750), "T1": (0, 700), "T2": (0, 700), "T3": (0, 700), "T4": (0, 700),
                 "SERVO_EN": (0, 4700), "LIGHT_5V": (5, 0.02), "LIGHT_1V": (0, 10), "LIGHT_2V": (0, 10),
                 "3V3_EXT": (0, 33), "5V_EXT": (0, 52), "CAN_0V": (0, 0.1)},
    "TR-E-102": {"5V": (5, 0.02), "24V": (24, 0.1), "HB": (3.3, 1300), "PERMIT": (3.3, 1300),
                 "SUP": (BUS["clamp"], 100e3), "BUS": (BUS["clamp"], 100e3), "K3+": (0, 140), "K2-": (24, 107)}}
SUPPLIES = {"TR-E-101": ("5V", "LIGHT_5V"), "TR-E-102": ("5V", "24V")}
# A transceiver at the other end drives the CAN lines. It pushes CAN_H up and pulls CAN_L down, never the other way, and
# gives way at 0.07 A. The TJA1051, a usual one, does that at 0.04 to 0.1 A.
LINES = [line for n in range(3) for line in (
    f"Bh{n} 0 n_can{n}_h I = 0.07*tanh(max(0, 3.5 - V(n_can{n}_h))/0.2)",
    f"Bl{n} n_can{n}_l 0 I = 0.07*tanh(max(0, V(n_can{n}_l) - 1.5)/0.2)")]


def node(net: str) -> str:
    return "0" if net == "0V" else "n_" + re.sub(r"\W", "", net.replace("+", "p").replace("-", "m")).lower()


def elements(board: Board, only: set[str] | None = None, broken: str = "", cold: bool = False,
             beats: dict[int, object] | None = None) -> list[str]:
    """The netlist of a board, or of some of its parts. `broken` is a pin that has lost its solder joint, such as
    R207.1. `cold`: the time is too short for the fuses to get warm. `beats`: pin of the Teensy -> its level, 0 to 1,
    for ngspice."""
    out, models = [], {}
    for part in board.parts:
        i, kind, name = part["id"], part["kind"], part["type"]
        if only is not None and i not in only:
            continue
        t = types()[name]
        at = {pin: node(net) if net != "-" and broken != f"{i}.{pin}" else f"open_{i}_{pin}"
              for pin, net in part["pins"].items()}
        if kind in METERS:
            out.append(f"Rm_{i} {at[METERS[kind]]} m_{i} {SHUNT}")
        if kind in ("resistor", "ceramic"):
            out.append(f"{i} {at['1']} {at['2']} {value(part['value']):g}")
        elif kind in ("electrolytic", "tantalum"):
            out += [f"{i} {at['+']} s_{i} {value(part['value']):g}", f"R{i} s_{i} {at['-']} 0.3"]
        elif kind == "ptc":
            power = 0.8 if t["limits"]["hold"] < 0.2 else 1.2
            out.append(f"X{i} {at['1']} {at['2']} PTC RC={sum(t['ohms']) / 2:g} PD={power}" if not cold else
                       f"R{i} {at['1']} {at['2']} {t['ohms'][0]}")
        elif kind == "diode pair":
            models["DBAV99"] = DIODES[name][1]
            out += [f"D{i}a {at['A']} m_{i} DBAV99", f"D{i}k m_{i} {at['K']} DBAV99"]
        elif kind == "two-way suppressor":
            model, models[model] = DIODES[name]
            out += [f"{i}a m_{i} s_{i} {model}", f"{i}b {at['2']} s_{i} {model}"]
        elif name in DIODES:
            model, models[model] = DIODES[name]
            out += [f"{i} m_{i} {at['K']} {model}"]
        elif kind == "mosfet":
            small = name == "2N7002"
            if small:
                models["M2N7002"] = TRANSISTORS[name]
            ends = (at["S"], f"m_{i}") if small else (f"m_{i}", at["S"])
            out += [f"M{i} m_{i} {at['G']} {at['S']} {at['S']} M{name}", f"D{i} {' '.join(ends)} B{name}",
                    f"C{i}s {at['G']} {at['S']} {'50p' if small else '400p'}",
                    f"C{i}d {at['G']} m_{i} {'5p' if small else '70p'}"]
        elif kind == "bjt":
            models[f"Q{name}"] = TRANSISTORS[name]
            out += [f"{i} m_{i} {at['B']} {at['E']} Q{name}"]
        elif kind == "switch":
            out += [f"X{i} {at['G']} m_{i} {at['S']} NCV8402A"]
        elif kind == "thyristor":
            out += [f"X{i} m_{i} {at['K']} {at['G']} THYRISTOR"]
        elif kind == "reference":
            out += [f"X{i} {at['REF']} m_{i} {at['A']} REFERENCE"]
        elif kind == "regulator":
            out += [f"X{i} m_{i} {at['OUT']} {at['GND']} REGULATOR"]
        elif kind == "tracker":
            out += [f"X{i} m_{i} {at['ADJ']} {at['Q']} {at['GND1']} TRACKER"]
        elif kind == "optocoupler":
            out += [f"X{i} m_{i} {at['2']} {at['3']} {at['4']} OPTO"]
        elif kind == "logic":
            out += [f"X{i}g{n} {at[f'{n}A']} {at[f'{n}OE']} {at[f'{n}Y']} {at['VCC']} GATE" for n in range(1, 5)]
        elif kind == "transceiver":             # its bus pins let next to nothing through, up to 70 V
            out += [f"R{i}{pin} {at[pin]} {at['VCC']} 60k" for pin in ("CANH", "CANL")] + [f"R{i}v {at['VCC']} 0 1k"]
        elif kind == "comparator":
            out.append(f"X{i} {' '.join(at[str(n)] for n in range(1, 15))} LM339")
        elif kind == "driver":
            p = "EN12 IN1 OUT1 GND1 GND2 OUT2 IN2 VS EN34 IN3 OUT3 GND5 GND6 OUT4 IN4 VSS".split()
            out.append(f"X{i} {' '.join(at[x] for x in p)} L293D")
        elif kind == "dip switch":              # all closed: that is the harder case for the resistors behind it
            out += [f"R{i}{n} {at[str(n)]} {at[str(7 - n)]} {CLOSED}" for n in (1, 2, 3)]
        elif kind == "module":                  # takes 100 mA and makes its own 3.3 V
            v = at["3V3a"]
            out += [f"B{i} {at['VIN']} {v} I = min(0.25, max(0, 5*(min(3.3, V({at['VIN']})-0.3) - V({v}))))",
                    f"R{i} {v} 0 40"]
            out += [f"X{i}p{pin} {net} {v} PIN" for pin, net in at.items() if pin.isdigit()]
            for pin, high in OUTPUTS.items():
                out += [f"B{i}p{pin} o_{i}_{pin} 0 V = V({v})*({(beats or {}).get(pin, int(high))})",
                        f"R{i}p{pin} o_{i}_{pin} {at[str(pin)]} 25"]
        elif kind not in ("socket", "header"):
            raise ValueError(f"{i}: no model for {name}")
    return out + [f".model {m} {text}" for m, text in models.items() if text] + [SWITCH]


def run(lines: list[str], control: str, seconds: int = 600, changes: dict[str, str] | None = None) -> str:
    """Runs a circuit. Returns what ngspice prints. It may take so many seconds of the processor. `changes` replaces
    words of the models."""
    deck = "\n".join(["board", (SPICE / "models.inc").read_text(), MODELS, *lines,
                      ".options reltol=0.003 gmin=1e-11 method=gear", ".control", control, "quit", ".endc", ".end", ""])
    for old, new in (changes or {}).items():
        if old not in deck:
            raise ValueError(f"the models do not hold {old}")
        deck = deck.replace(old, new)
    with tempfile.TemporaryDirectory() as folder:
        Path(folder, "deck.cir").write_text(deck)
        done = subprocess.run(["sh", "-c", f"ulimit -t {seconds}; exec ngspice -b deck.cir"], cwd=folder,
                              capture_output=True, text=True)
        file = Path(folder, "out.txt")
        if done.returncode < 0:
            raise RuntimeError(f"ngspice took more than {seconds} s")
        if "aborted" in done.stdout + done.stderr:          # it would go on and measure zeros
            raise RuntimeError(f"ngspice gave up:\n{done.stdout[-600:]}\n{done.stderr[-600:]}")
        return file.read_text() if file.exists() else done.stdout + done.stderr


# --- after a minute --------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Case:
    """One board and what is joined with it."""

    number: str
    net: str = ""                   # this net gets a wrong voltage from outside
    volts: float = 0.0
    works: bool = True              # the rest is at work. Else: no supply
    supply: float = 1.05            # 5 V and 24 V are this many times as high as they should be
    alone: bool = False             # on the workbench: nothing but the supplies is joined
    teensy: bool = True             # the module sits in its sockets
    pins: tuple[tuple[int, int], ...] = ()      # pins of the Teensy that are not as OUTPUTS says: 0 or 1
    more: str = ""                  # lines for ngspice


@dataclass(frozen=True)
class Load:
    """What a part has to stand in one case, and what its maker allows."""

    part: str
    what: str
    amount: float
    limit: float

    @property
    def share(self) -> float:
        return abs(self.amount) / self.limit


@lru_cache(None)
def settle(case: Case) -> dict[str, float]:
    """The voltage of every net and behind every ammeter, after everything has settled.

    All voltages rise from zero within 5 ms, as when somebody switches on. A fuse that resets itself has two states, and
    this is the way it finds the real one.
    """
    board = load_boards()[case.number]
    leave = {p["id"] for p in board.parts if p["kind"] == "thyristor"}      # it is tried by crowbar()
    leave |= {p["id"] for p in board.parts if p["kind"] == "module" and not case.teensy}
    lines = elements(board, {p["id"] for p in board.parts} - leave, beats=dict(case.pins)) + case.more.splitlines()
    for net, (volts, ohms) in AROUND[case.number].items():
        if net == case.net or (not case.works and volts) or (case.alone and net not in SUPPLIES[case.number]):
            continue
        volts *= case.supply if volts in (5, 24) else 1
        lines += [f"Va_{node(net)} a_{node(net)} 0 pwl(0 0 5m {volts:g})",
                  f"Ra_{node(net)} a_{node(net)} {node(net)} {ohms:g}"]
    if case.net:
        lines += [f"Vwrong wrong 0 pwl(0 0 5m {case.volts})", f"Rwrong wrong {node(case.net)} 0.1"]
    if case.works and not case.alone and case.number == "TR-E-101":
        lines += LINES
    lines += [f"Rg_{node(net)} {node(net)} 0 1e9\nCg_{node(net)} {node(net)} 0 100p" for net in board.nets
              if net != "0V"]
    text = run(lines, "set wr_singlescale\nset wr_vecnames\ntran 1m 300m 299m uic\nwrdata out.txt all")
    rows = [row.split() for row in text.splitlines()]
    if len(rows) < 2 or len(rows[0]) != len(rows[-1]) or float(rows[-1][0]) < 0.2999:
        raise RuntimeError(f"{case}: ngspice found no answer\n{text[-1500:]}")
    return dict(zip(rows[0], map(float, rows[-1]))) | {"0": 0.0}


def loads(case: Case) -> list[Load]:
    """What every part of the board stands in this case."""
    board, v = load_boards()[case.number], settle(case)
    out = []
    for part in board.parts:
        i, kind, limit = part["id"], part["kind"], types()[part["type"]].get("limits", {})
        at = {pin: v[node(net)] if net != "-" else 0.0 for pin, net in part["pins"].items()}
        amps = (at[METERS[kind]] - v[f"m_{i}".lower()]) / SHUNT if kind in METERS and kind != "thyristor" else 0.0

        def add(what: str, amount: float, most: float, i: str = i, out: list = out) -> None:
            out.append(Load(i, what, amount, most))
        if kind == "resistor":
            across = at["1"] - at["2"]
            add("W", across ** 2 / value(part["value"]), limit["power"])
            add("V", across, limit["volts"])
        elif kind == "ceramic":
            add("V", at["1"] - at["2"], limit["volts"])
        elif kind in ("electrolytic", "tantalum"):
            across = at["+"] - at["-"]
            add("V", max(0.0, across), limit["volts"])
            add("V backward", max(0.0, -across), 0.5)
        elif kind == "ptc":
            add("V", at["1"] - at["2"], limit["volts"])
        elif kind == "dip switch":
            for n in (1, 2, 3):
                add(f"A through switch {n}", (at[str(n)] - at[str(7 - n)]) / CLOSED, limit["amps"])
        elif kind == "diode pair":
            add("A", amps, limit["amps"])
        elif kind == "two-way suppressor":
            add("V", at["1"] - at["2"], limit["standoff"])
            add("W", (at["1"] - at["2"]) * amps, limit["power"])
        elif kind in ("diode", "zener", "suppressor", "led"):
            across = at["A"] - at["K"]
            for name, amount in (("amps", max(0.0, amps)), ("reverse", max(0.0, -across)), ("power", across * amps),
                                 ("standoff", max(0.0, -across))):
                if name in limit:
                    add({"amps": "A", "power": "W"}.get(name, "V backward"), amount, limit[name])
        elif kind in ("mosfet", "bjt", "switch"):
            high, low, gate = ("D", "S", "G") if kind != "bjt" else ("C", "E", "B")
            across = at[high] - at[low]
            add("V", across, limit.get("vds") or limit["vceo"])
            add("V at the gate" if gate == "G" else "V base backward",
                at[gate] - at[low] if gate == "G" else max(0.0, (at[low] - at[gate]) * (1 if across > 0 else -1)),
                limit.get("vgs", 5))
            if kind == "switch" and across > 2:    # its load is shorted: it limits the current and watches its own heat
                add("A, held by the switch", amps, limit["holds"])
            else:
                add("A", amps, limit["amps"])
                add("W", across * amps, limit["power"])
        elif kind == "reference":
            add("V", at["K"] - at["A"], limit["volts"])
            add("A", amps, limit["amps"])
            add("W", (at["K"] - at["A"]) * amps, limit["power"])
        elif kind in ("regulator", "tracker"):
            low = at["OUT"] if kind == "regulator" else at["Q"]
            add("W", (at["IN" if kind == "regulator" else "I"] - low) * amps, limit["power"])
        elif kind == "optocoupler":
            add("A", max(0.0, amps), limit["amps"])
            add("V backward", max(0.0, at["2"] - at["1"]), limit["reverse"])
        for pin, most in limit.get("pins", {}).items():
            add(f"V at pin {pin}", at[str(pin)], most)
            if kind in ("comparator", "driver", "logic", "transceiver", "regulator") and most != 70:
                add(f"V below 0 V at pin {pin}", max(0.0, -at[str(pin)]), 0.3)
    return out


def terminal_nets(board: Board) -> dict[str, list[str]]:
    """Net -> its terminals, without 0 V."""
    out: dict[str, list[str]] = {}
    for t in board.leads:
        net = board.pins[f"lead.{t}"]
        if net != "0V":
            out.setdefault(net, []).append(t)
    return out


def wrong_voltages() -> list[Case]:
    """24 V on every terminal, supplies the wrong way round, 48 V on what shares a plug with 48 V."""
    out = []
    for number, board in load_boards().items():
        for net in terminal_nets(board):
            volts = [24.0] if net != "24V" else []
            volts += [-5.0, -24.0] if net in SUPPLIES[number] else []
            volts += [BUS["trip"]] if net.startswith("CAN") else []
            out += [Case(number, net, x, works) for x in volts for works in ((True, False) if x > 0 else (False,))]
    return out


def work() -> list[Case]:
    return [Case(number) for number in load_boards()]


def tried(cases: list[Case]) -> dict[Case, list[Load]]:
    with ThreadPoolExecutor(2) as pool:
        return dict(zip(cases, pool.map(loads, cases)))


# --- moments ---------------------------------------------------------------------------------------------------------

@dataclass
class Moment:
    """One try of a protecting circuit: what was asked, what came out, what is allowed."""

    text: str
    got: dict[str, float]
    limits: dict[str, tuple[float | None, float | None]]
    wrong: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        for name, (low, high) in self.limits.items():
            if math.isnan(self.got[name]):
                self.wrong.append(f"{name} was not found")
            elif (low is not None and self.got[name] < low) or (high is not None and self.got[name] > high):
                self.wrong.append(f"{name} = {self.got[name]:.4g} is outside {low} to {high}")


def block(board: Board, title: str) -> set[str]:
    return {p["id"] for p in board.parts if p["block"] == title}


def measure(lines: list[str], tran: str, wanted: dict[str, str], curves: dict[str, str] | None = None
            ) -> dict[str, float]:
    """What ngspice's `meas` finds. `curves` gives a name to a sum of voltages, which `meas` cannot take itself."""
    text = run(lines, "\n".join([f"tran {tran}", *(f"let {name} = {what}" for name, what in (curves or {}).items()),
                                 *(f"meas tran {name} {what}" for name, what in wanted.items())]))
    return {name: float(m[1]) if (m := re.search(rf"^{name}\s*=\s*(\S+)", text, re.M | re.I)) else float("nan")
            for name in wanted}


def echo(farads: float) -> float:
    """Load-cell amplifier: seconds from an edge of the Teensy's clock to the answer at pin 12.

    `farads` hang on each terminal: the wire and the chip at its end. The chip answers within 50 ns (maker).
    """
    board = load_boards()["TR-E-101"]
    lines = elements(board, {p["id"] for p in board.parts if {"SCK_C", "MISO_C"} & set(p["pins"].values())})
    lines += [f"Vcl {node('VCL')} 0 2.8", "Vck ck 0 pulse(0 3.3 100n 5n 5n 1u 2u)", f"Rck ck {node('P13')} 40",
              *(f"C{node(net)} {node(net)} 0 {c:g}" for net, c in (("SCK", farads), ("MISO", farads), ("P12", 10e-12),
                                                                  ("SCK_C", 5e-12), ("MISO_C", 5e-12))),
              f"Bhears hears 0 V = V({node('SCK')}) > 2.31 ? 3.3 : 0", "Tchip hears 0 says 0 Z0=50 TD=50n",
              "Rsays says 0 50", "Bout out 0 V = V(says)", f"Rout out {node('MISO')} 50"]
    found = measure(lines, "1n 1u", {"edge": "when v(ck)=1.65 rise=1", "answer": f"when v({node('P12')})=2.31 rise=1"})
    return found["answer"] - found["edge"]


def guard() -> Iterator[Moment]:
    """The two 5 V inputs: a normal start, voltages that rise too far, and 24 V all of a sudden, either way round."""
    board = load_boards()["TR-E-101"]
    parts = elements(board, block(board, "5 V input with guard"), cold=True)
    i, m, o, g = (node(n) for n in ("5V", "5V_MID", "5V_IO", "5V_G"))
    ends = {"out": f"find v({o}) at=14.9m", "most": f"max v({o})", "across": "max v_across", "gate": "max v_gate",
            "back": "max v_back"}
    curves = {"v_across": f"v({m})-v({o})", "v_gate": f"v({m})-v({g})", "v_back": f"v({m})-v({i})"}
    corners = {"high threshold, reference 2.48 V that takes 1 mA before": "VTP=-3.0 KPP=6 VREF=2.48 IDLE=1m",
               "low threshold, reference 2.48 V": "VTP=-1.0 VREF=2.48",
               "high threshold, reference 2.51 V": "VTP=-3.0 KPP=6 VREF=2.51"}
    for text, params in corners.items():
        for volts, low, high in ((4.75, 4.5, None), (5.0, 4.75, None), (5.25, 5.0, None), (5.6, 5.3, None),
                                 (6.0, None, 0.5), (12, None, 0.5), (28.8, None, 0.5)):
            deck = [*parts, f".param {params}", f"Vs s 0 pwl(0 0 1m {volts})", "Rs s a 0.05", f"Ls a {i} 1u",
                    f"Rl {o} 0 8"]
            yield Moment(f"{volts:g} V, {text}", measure(deck, "5u 15m 0 5u", ends, curves),
                         {"out": (low, high), "most": (None, 5.8), "gate": (None, 20)})
    for volts in (24, 28.8):
        for henry in ("0.2u", "1u", "3u"):
            for text, wave in (("into the dead board", f"0 0 0.1m 0 0.1001m {volts}"),
                               ("onto the running board", f"0 0 1u 5 10m 5 10.0001m {volts}")):
                deck = [*parts, f"Vs s 0 pwl({wave})", "Rs s a 0.05", f"Ls a {i} {henry}", f"Rl {o} 0 8"]
                yield Moment(f"{volts:g} V suddenly, {text}, {henry}H of wire",
                             measure(deck, "50n 15m 0 50n", ends, curves),
                             {"most": (None, 5.5), "across": (None, 40), "gate": (None, 20)})
    for henry in ("0.2u", "1u", "3u"):
        deck = [*parts, "Vs s 0 pwl(0 0 0.1m 0 0.1001m -24)", "Rs s a 0.05", f"Ls a {i} {henry}", f"Rl {o} 0 8"]
        yield Moment(f"24 V suddenly, the wrong way round, {henry}H of wire",
                     measure(deck, "50n 15m 0 50n", ends, curves), {"out": (-0.05, 0.05), "back": (None, 40)})
    board = load_boards()["TR-E-102"]
    parts, i, o = elements(board, block(board, "5 V input"), cold=True), node("5V"), node("V5")
    for volts in (28.8, -24):
        for henry in ("0.2u", "1u", "3u"):
            deck = [*parts, f"Vs s 0 pwl(0 0 0.1m 0 0.1001m {volts})", "Rs s a 0.05", f"Ls a {i} {henry}",
                    f"Rl {o} 0 200"]
            yield Moment(f"supervisor: {volts:g} V suddenly on its 5 V terminal, {henry}H of wire",
                         measure(deck, "50n 3m 0 100n", {"most": f"max v({o})", "back": "max v_back"},
                                 {"v_back": f"v({o})-v({i})"}), {"most": (None, 36), "back": (None, 40)})


def crowbar() -> Iterator[Moment]:
    """The 24 V input of the supervisor: when Q201 fires and when not, and how high the 24 V get when 48 V touch it."""
    board = load_boards()["TR-E-102"]
    parts = elements(board, block(board, "24 V input"), cold=True)
    r, g = node("24V"), node("SCR_G")
    rail = [f"Rload {r} 0 60", f"Crail {r} rr 1u", "Rrail rr 0 0.05"]       # coils and the capacitors of the box
    for vref, idle in ((2.48, "1m"), (2.51, "1m"), (2.48, "0.2m"), (2.495, "0.2m"), (2.51, "0.2m")):
        deck = [*parts, *rail, f".param VREF={vref} IDLE={idle}", "Vs s 0 pwl(0 0 1m 24 20m 24 60m 34)",
                f"Rs s {r} 0.1"]
        yield Moment(f"the adapter rises slowly, reference {vref:g} V, it takes {idle}A before",
                     measure(deck, "20u 60m 0 20u", {"fires": f"max v({r})", "before": f"find v({g}) at=25m"}),
                     {"fires": (26.4, 28.8), "before": (None, 0.2)})
    for volts in (25.2, -24):
        for henry in ("0.3u", "1u", "3u"):
            deck = [*parts, f"Vs s 0 pwl(0 0 0.1m 0 0.1001m {volts})", "Rs s a 0.05", f"Ls a {r} {henry}",
                    f"Rl {node('V24')} 0 200"]
            yield Moment(f"{volts:g} V plugged in, {henry}H of wire",
                         measure(deck, "50n 3m 0 100n", {"gate": f"max v({g})", "end": f"find v({r}) at=2.9m",
                                                         "back": "max v_back"},
                                 {"v_back": f"v({node('V24')})-v({r})"}),
                         {"gate": (None, 0.2), "end": (volts - 0.2, volts + 0.2), "back": (None, 40)})
    for henry in ("0.3u", "1u", "3u"):
        deck = [*parts, *rail, "V24 a 0 pwl(0 0 0.3m 24)", "B24 a r1 I = 4*tanh(max(0, V(a,r1))*2)",
                "C24 r1 r2 470u", "R24 r2 0 0.05", f"D24 r1 {r} DADAPTER",
                ".model DADAPTER D(is=1e-12 rs=5m bv=100)", "Vs s 0 pwl(0 0 0.3m 48)",
                "Bs s s1 I = min(15, max(0, V(s,s1)*50))", "Cs s1 0 470u", "Rs1 s1 q 0.05", f"L1 q q2 {henry}",
                f"S1 q2 {r} cc 0 TOUCH", "Vc cc 0 pwl(0 0 1m 0 1.0001m 1)",
                ".model TOUCH SW(vt=0.5 vh=0.1 ron=5m roff=1e7)"]
        got = measure(deck, "20n 2m 0 100n", {"peak": f"max v({r}) from=1m to=1.2m",
                                              "up": f"when v({r})=28.8 rise=1 td=1m",
                                              "down": f"when v({r})=28.8 fall=last",
                                              "end": f"find v({r}) at=1.95m"})
        got["microseconds"] = 1e6 * (got["down"] - got["up"])
        yield Moment(f"48 V touch the 24 V, {henry}H of wire", got,
                     {"microseconds": (None, 20), "end": (None, 3), "peak": (None, 48)})


def main() -> int:
    word, bad = sys.argv[1] if len(sys.argv) > 1 else "", 0
    for name, cases in (("work", work), ("terminals", wrong_voltages)):
        if word not in name:
            continue
        for case, some in tried(cases()).items():
            worst = max(some, key=lambda x: x.share)
            over = [x for x in some if x.share > 1]
            bad += bool(over)
            text = "at work" if case.works else "no supply"
            text = f"{case.volts:g} V on {case.net}, {text}" if case.net else "at work"
            print(f"{'FAIL' if over else 'ok  '} {case.number} {text}: "
                  + "; ".join(f"{x.part} {x.amount:.3g} {x.what} of {x.limit:g}" for x in over or [worst]))
    for name, moments in (("guard", guard), ("crowbar", crowbar)):
        for m in moments() if word in name else ():
            bad += bool(m.wrong)
            print(f"{'FAIL' if m.wrong else 'ok  '} {name}: {m.text}: "
                  + (", ".join(m.wrong) or ", ".join(f"{k} {v:.4g}" for k, v in m.got.items())))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
