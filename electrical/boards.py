# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The circuit of the two boards, read from boards.yaml, and its netlist for the simulations.

    python -m electrical.boards         check the circuit and say how big it is
    python -m electrical.boards FAN     where a terminal or a net leads

boards.yaml says which pin of which part is joined with which net. The types of the parts stand in pcb/parts.yaml.
Everything else is made from these two files: schematic and printed circuit board (electrical/pcb/), the simulated
supervisor board (electrical/spice/supervisor.sub), tables and pictures.
"""

from __future__ import annotations

import re
import sys
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import yaml

SOURCE = Path(__file__).with_name("boards.yaml")
TYPES = Path(__file__).with_name("pcb") / "parts.yaml"
FITTED = "TR-E-101-102"             # both boards are one printed circuit board, which arrives with its parts
OPEN = "-"                          # a pin that stays open


class BoardError(ValueError):
    pass


@lru_cache
def types() -> dict[str, dict]:
    """The types of parts, each with what it takes from its family."""
    data = yaml.safe_load(TYPES.read_text())
    out = {}
    for name, own in data["types"].items():
        out[name] = {**data["families"].get(own.get("like"), {}), **own, "type": name}
        out[name]["pads"] = {str(pin): str(pad) for pin, pad in out[name].get("pads", {}).items()}
    return out


class Board:
    """One of the two circuits.

    parts   id, type, kind, value and pins (name of the pin: net) of every part, in the order of the file
    nets    net: the pins it joins, for example R101.1. "lead.STOP" is the screw terminal STOP
    leads   terminal: its plug and pole, for example J101.3
    """

    def __init__(self, number: str, data: dict):
        self.number = number
        self.parts: list[dict] = []
        for block in data["blocks"]:
            for i, raw in block["parts"].items():
                self.parts.append(self._part(i, raw, block["title"]))
        self.plugs = {j: {"type": p["type"], "poles": {str(t): str(n) for t, n in p["poles"].items()}}
                      for j, p in data["plugs"].items()}
        self.sockets = {i: {j: [str(pin) for pin in row] for j, row in rows.items()}
                        for i, rows in data.get("sockets", {}).items()}
        self.test_points = {i: str(net) for i, net in data["test_points"].items()}
        self.leads = {t: f"{j}.{n}" for j, p in self.plugs.items() for n, t in enumerate(p["poles"], 1)}
        self.pins = {f"{p['id']}.{pin}": net for p in self.parts for pin, net in p["pins"].items() if net != OPEN}
        self.pins |= {f"lead.{t}": net for p in self.plugs.values() for t, net in p["poles"].items()}
        self.nets: dict[str, list[str]] = {}
        for pin, net in self.pins.items():
            self.nets.setdefault(net, []).append(pin)
        self.data = {**data, "nets": self.nets, "about": {str(t): text for t, text in data["about"].items()}}

    @staticmethod
    def _part(i: str, raw: list | dict, block: str) -> dict:
        kind = raw[0] if isinstance(raw, list) else raw["type"]
        if kind not in types():
            raise BoardError(f"{i}: there is no type {kind} in {TYPES.name}")
        if isinstance(raw, list):
            pins = dict(enumerate(raw[1:], 1))
        else:
            pins = {k: v for k, v in raw.items() if k not in ("type", "shows")}
        t = types()[kind]
        return {"id": i, "type": kind, "kind": t["kind"], "value": str(t["value"]), "bill": FITTED, "block": block,
                "shows": raw.get("shows") if isinstance(raw, dict) else None,
                "pins": {str(pin): str(net) for pin, net in pins.items()}}

    @property
    def part(self) -> dict[str, dict]:
        return {p["id"]: p for p in self.parts}

    @property
    def rails(self) -> set[str]:
        """Nets that supply something. A signal does not pass through them."""
        return set(self.data["rails"])

    def fitted(self) -> dict[str, dict]:
        """Everything the maker solders on: part or plug -> its type."""
        out = {p["id"]: types()[p["type"]] for p in self.parts if not types()[p["type"]].get("by_hand")}
        out |= {j: types()["SOCKET-24"] for rows in self.sockets.values() for j in rows}
        return out | {j: types()[p["type"]] for j, p in self.plugs.items()}

    def pads(self) -> dict[str, str]:
        """The circuit as the printed circuit board has to have it: part.pad -> net."""
        out = {f"{p['id']}.{types()[p['type']]['pads'][pin]}": net for p in self.parts if p["id"] not in self.sockets
               for pin, net in p["pins"].items() if net != OPEN}
        for i, rows in self.sockets.items():
            net = self.part[i]["pins"]
            out |= {f"{j}.{n}": net[pin] for j, row in rows.items() for n, pin in enumerate(row, 1)}
        out |= {f"{j}.{n}": net for j, p in self.plugs.items() for n, net in enumerate(p["poles"].values(), 1)}
        return out | {f"{i}.1": net for i, net in self.test_points.items()}

    def reach(self, net: str) -> set[str]:
        """The nets that a signal on this net gets to: through resistors, fuses and the chips made to pass it on."""
        links = defaultdict(set)
        for p in self.parts:
            t = types()[p["type"]]
            ways = [("1", "2")] if t["kind"] in ("resistor", "ptc") else t.get("through", [])
            for a, b in ways:
                ends = p["pins"].get(str(a), OPEN), p["pins"].get(str(b), OPEN)
                if not {*ends} & (self.rails | {OPEN}):
                    links[ends[0]].add(ends[1])
                    links[ends[1]].add(ends[0])
        seen, todo = set(), [net]
        while todo:
            here = todo.pop()
            if here not in seen:
                seen.add(here)
                todo += links[here]
        return seen

    def module_pins(self, terminal: str) -> set[str]:
        """The pins of the Teensy that a screw terminal ends at."""
        found = self.reach(self.pins[f"lead.{terminal}"])
        return {pin.split(".")[1] for i in self.sockets for net in found for pin in self.nets.get(net, ())
                if pin.startswith(f"{i}.")}

    def problems(self) -> list[str]:
        out = []
        for i in {p["id"] for p in self.parts if [q["id"] for q in self.parts].count(p["id"]) > 1}:
            out.append(f"{i} stands in the file twice")
        for p in self.parts:
            t = types()[p["type"]]
            wanted = set(t["pads"]) if p["id"] not in self.sockets else {pin for row in self.sockets[p["id"]].values()
                                                                         for pin in row}
            if set(p["pins"]) != wanted:
                out.append(f"{p['id']}: pins {sorted(set(p['pins']) ^ wanted)} are missing or unknown")
        for j, p in self.plugs.items():
            if len(p["poles"]) != types()[p["type"]]["poles"]:
                out.append(f"{j}: {len(p['poles'])} terminals on a plug with {types()[p['type']]['poles']} poles")
        for name, pins in self.nets.items():
            if len(pins) < 2:
                out.append(f"net {name} has only one end: {pins[0]}")
        for i, net in self.test_points.items():
            if net not in self.nets:
                out.append(f"{i}: there is no net {net}")
        for net in self.rails - set(self.nets):
            out.append(f"`rails` names {net}, which does not exist")
        if set(self.leads) != set(self.data["about"]):
            out.append(f"`plugs` and `about` differ in {sorted(set(self.leads) ^ set(self.data['about']))}")
        return out


@lru_cache
def load_boards() -> dict[str, Board]:
    return {number: Board(number, data) for number, data in yaml.safe_load(SOURCE.read_text()).items()}


# --- netlist for ngspice ---------------------------------------------------------------------------------------------

UNITS = {"M": 1e6, "k": 1e3, "m": 1e-3, "u": 1e-6, "n": 1e-9, "p": 1e-12}


def value(text: str) -> float:
    match = re.fullmatch(r"([\d.]+)([Mkmunp]?)", str(text))
    if not match:
        raise BoardError(f"{text}: not a value")
    return float(match[1]) * UNITS.get(match[2], 1.0)


# Simple models, written by hand from the data sheets, as in electrical/spice/models.inc. They hold typical values.
DIODES = {
    "1N4148W": ("D4148W", "D(IS=4.4n N=1.9 RS=0.6 BV=100 CJO=1p TT=4n)"),
    "BAV99": ("DBAV99", "D(IS=4.4n N=1.9 RS=0.6 BV=100 CJO=1p TT=4n)"),
    "SS14": ("D1N5819", ""), "M7": ("D1N4007", ""),                                 # in models.inc
    "SS34": ("DSS34", "D(IS=5u N=1.05 RS=0.04 BV=45 CJO=500p)"),
    "BZT52C5V6": ("DZ56", "D(IS=1e-14 RS=5 BV=5.55 IBV=1m CJO=200p)"),
    "SMBJ24CA": ("DTVS24", "D(IS=1e-12 RS=0.7 BV=28 IBV=1m CJO=1n)"),              # one of its two halves
    "SMBJ26A": ("DTVS26", "D(IS=1e-12 RS=0.8 BV=30.4 IBV=1m CJO=1n)"),
    "LED-GREEN": ("DGREEN", "D(IS=2.9e-19 N=3 RS=10)"), "LED-YELLOW": ("DYELLOW", "D(IS=7.9e-20 N=2 RS=10)"),
    "LED-RED": ("DRED", "D(IS=5.5e-19 N=2 RS=10)"),
}
TRANSISTORS = {
    "MMBT3904": "NPN(IS=6.7f BF=200 VAF=74 IKF=67m CJE=4.5p CJC=3.6p TF=0.3n TR=240n RB=10 RC=1)",
    "MMBT3906": "PNP(IS=1.4f BF=150 VAF=19 IKF=80m CJE=8p CJC=10p TF=0.18n TR=33n RB=10 RC=2.5)",
    "2N7002": "NMOS(LEVEL=1 VTO=2 KP=0.3 RS=1 RD=1)",
    "SI2319A": "PMOS(LEVEL=1 VTO=-1.8 KP=5 RS=15m RD=15m)",
}
SWITCH = """\
* Low-side switch that protects itself: 0.2 ohm, at most 4.3 A, gives way at 46 V
.subckt NCV8402A g d s
Rg g s 100k
Cg g s 300p
B1 d s I = 0.5*(1 + tanh((V(g,s) - 1.8)/0.1)) * 4.3*tanh(V(d,s)/0.86)
D1 s d DCLAMP46
.ends
.model DCLAMP46 D(IS=1e-12 RS=0.1 BV=46 IBV=10m)
"""
# The switch that shorts the 24 V, and what triggers it, are left out here: they do nothing below 27 V.
# electrical/pcb/simulate.py tries them.
SLEEPING = {"Q201", "Q206", "U204"}


def spice(board: Board, tolerance: dict[str, float] | None = None) -> str:
    """The supervisor board as a subcircuit, with its models. Its pins are the terminals in the order of boards.yaml,
    without 0 V. It needs the models of electrical/spice/models.inc. `tolerance` scales resistors and capacitors."""
    tolerance = tolerance or {}
    clean = {net: "0" if net == "0V" else "n_" + re.sub(r"\W", "", net.replace("+", "p").replace("-", "m"))
             for net in board.nets}
    order = ["24V", "5V", "HB", "PERMIT", "K3+", "K2-", "VSUP", "VBUS"]
    lines = [f"* {board.number}, written by electrical/boards.py from boards.yaml",
             f".subckt {board.number.replace('-', '_')} " + " ".join(clean[board.pins[f'lead.{t}']] for t in order)]
    models = {}
    for part in board.parts:
        i, kind, name, pins = part["id"], part["kind"], part["type"], part["pins"]
        at = {pin: clean.get(net, f"nc_{i}_{pin}") for pin, net in pins.items()}
        size = value(part["value"]) * tolerance.get(i, 1.0) if kind in ("resistor", "ceramic", "electrolytic") else 0
        if i in SLEEPING:
            continue
        if kind in ("resistor", "ceramic"):
            lines.append(f"{i} {at['1']} {at['2']} {size:g}")
        elif kind == "ptc":
            lines.append(f"R{i} {at['1']} {at['2']} {sum(types()[name]['ohms']) / 2:g}")
        elif kind == "electrolytic":            # with its series resistance
            lines += [f"{i} {at['+']} {i}_s {size:g}", f"R{i} {i}_s {at['-']} 0.3"]
        elif name in DIODES:
            model, text = DIODES[name]
            models[model] = text
            lines.append(f"{i} {at['A']} {at['K']} {model}")
        elif kind == "mosfet":
            models[f"M{name}"] = TRANSISTORS[name]
            lines += [f"M{i} {at['D']} {at['G']} {at['S']} {at['S']} M{name}",
                      f"D{i} {at['D']} {at['S']} D1N4007" if name != "2N7002" else f"D{i} {at['S']} {at['D']} D1N4007"]
        elif kind == "bjt":
            models[f"Q{name}"] = TRANSISTORS[name]
            lines.append(f"{i} {at['C']} {at['B']} {at['E']} Q{name}")
        elif kind == "switch":
            lines.append(f"X{i} {at['G']} {at['D']} {at['S']} NCV8402A")
        elif kind == "reference" and pins["REF"] == pins["K"]:
            lines.append(f"X{i} {at['K']} {at['A']} TL431")
        elif name == "L293DD":
            p = "EN12 IN1 OUT1 GND1 GND2 OUT2 IN2 VS EN34 IN3 OUT3 GND5 GND6 OUT4 IN4 VSS".split()
            lines.append(f"X{i} {' '.join(at[x] for x in p)} L293D")
        elif name == "LM339":
            lines.append(f"X{i} {' '.join(at[str(n)] for n in range(1, 15))} LM339")
        else:
            raise BoardError(f"{i}: no model for {name}")
    lines += [".ends", *(f".model {m} {text}" for m, text in models.items() if text), SWITCH]
    return "\n".join(lines)


def main() -> int:
    boards = load_boards()
    if len(sys.argv) > 1:
        for board in boards.values():
            for name in sys.argv[1:]:
                net = board.pins.get(f"lead.{name}", name)
                if net in board.nets:
                    print(f"{board.number} {name}: net {net} joins {', '.join(board.nets[net])}")
        return 0
    bad = 0
    for number, board in boards.items():
        problems = board.problems()
        bad += len(problems)
        print(f"{number} {board.data['name']}: {len(board.fitted())} fitted parts, {len(board.leads)} terminals on "
              f"{len(board.plugs)} plugs, {len(board.nets)} nets, {len(problems)} problems")
        for p in problems:
            print("  " + p)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
