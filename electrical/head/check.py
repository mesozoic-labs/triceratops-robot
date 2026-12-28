# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks the two circuit boards of the head: drawings, load of every part, STOP, plugs that fit in the wrong place.

    python3 -m electrical.head.check

What needs KiCad 9 is left out, and said, where it is missing. pages.py makes the tables of README.md from this.
Every check returns a list of problems. An empty list means that it passed. All loads are calculated, none is measured.
"""

from __future__ import annotations

import cmath
import json
import math
import re
import sys
import tempfile
from collections import Counter
from collections.abc import Iterable
from dataclasses import dataclass
from itertools import combinations, permutations
from pathlib import Path

import yaml

from electrical.head import bill, kicad_text, order
from electrical.head.circuit import HERE, Board, Part, load
from electrical.head.kicad import NoKicad, run

ROOT = HERE.parents[1]
HEAD = yaml.safe_load((ROOT / "firmware/head/head.yaml").read_text())
EXPRESSION = yaml.safe_load((ROOT / "robot/expression.yaml").read_text())
DATA = yaml.safe_load((HERE / "circuit.yaml").read_text())


# --- One circuit in three places --------------------------------------------------------------------------------------

def symbols(data: dict = DATA) -> list[str]:
    """The function of each contact, as in the data sheet, against the symbols that come with KiCad."""
    out = []
    for name, shape in data["shapes"].items():
        units = kicad_text.pins(shape["symbol"])
        drawn = {c: (p[3], p[4], unit) for unit, contacts in units.items() for c, p in contacts.items()}
        for contact, function in shape.get("contacts", {}).items():
            if str(contact) not in drawn:
                out.append(f"{name}: {shape['symbol']} has no contact {contact}")
                continue
            label, kind, _ = drawn[str(contact)]
            word = re.split(r"[ ,]", str(function))[-1 if "case" in str(function) else 0]
            word = {"minus": "-"}.get(word, word)
            if label == "~":  # without a name in the symbol: then its direction has to fit
                fits = (kind in ("output", "tri_state")) == (word.endswith("Y") or word == "OUT")
            else:
                fits = word in re.sub(r"[~{}]", "", label).split("/")
            if not fits:
                out.append(f"{name}: contact {contact} is {function}, but {label} ({kind}) in {shape['symbol']}")
        for one, two in combinations(shape.get("contacts", {}), 2):  # the parts of a double chip must not be mixed up
            first, second = str(shape["contacts"][one])[0], str(shape["contacts"][two])[0]
            if first.isdigit() and second.isdigit() and (first == second) != (drawn[str(one)][2] == drawn[str(two)][2]):
                out.append(f"{name}: contacts {one} and {two} are in other halves of {shape['symbol']}")
    return out


def compare(where: str, found: dict[str, set], board: Board) -> list[str]:
    wanted = {net: {f"{ref}.{contact}" for ref, contact in ends} for net, ends in board.nets.items()}
    return [f"{where}: {net} joins {sorted(found.get(net, set()) ^ wanted.get(net, set()))} differently"
            for net in sorted(wanted.keys() | found.keys()) if found.get(net, set()) != wanted.get(net, set())]


def boards(all_boards: Iterable[Board] = load().values()) -> list[str]:
    """The board files against circuit.yaml: nets, parts, places, outline."""
    out = []
    for board in all_boards:
        tree = kicad_text.parse((HERE / f"{board.id}.kicad_pcb").read_text())
        joined: dict[str, set] = {}
        shapes = order.footprints(board)
        for ref, shape in shapes.items():
            for pad in kicad_text.every(shape, "pad"):
                net = kicad_text.every(pad, "net")
                if net and not net[0][2].startswith("unconnected"):
                    joined.setdefault(net[0][2].removeprefix("/"), set()).add(f"{ref}.{pad[1]}")
        out += compare(f"{board.id}.kicad_pcb", joined, board)
        corner = kicad_text.first(tree, "gr_rect")
        x0, y0, x1, y1 = (float(v) for key in ("start", "end") for v in kicad_text.first(corner, key)[1:3])
        if (round(x1 - x0, 3), round(y1 - y0, 3)) != tuple(board.size):
            out.append(f"{board.id}.kicad_pcb: {x1 - x0} x {y1 - y0} mm instead of {board.size}")
        if float(kicad_text.first(kicad_text.first(tree, "general"), "thickness")[1]) != board.thickness:
            out.append(f"{board.id}.kicad_pcb: not {board.thickness} mm thick")
        for part in board.parts.values():
            shape = shapes.get(part.ref)
            if shape is None:
                out.append(f"{board.id}.kicad_pcb: no {part.ref}")
                continue
            place = [float(v) for v in kicad_text.first(shape, "at")[1:]]
            found = (round(place[0] - x0, 3), round(place[1] - y0, 3), (place[2] if len(place) > 2 else 0) % 360)
            if found != (round(part.at[0], 3), round(part.at[1], 3), part.at[2] % 360) or shape[1] != part.footprint:
                out.append(f"{board.id}.kicad_pcb: {part.ref} is {shape[1]} at {found}")
    return out


def diagrams(all_boards: Iterable[Board] = load().values()) -> list[str]:
    """The circuit diagrams against circuit.yaml, as KiCad reads them."""
    out = []
    for board in all_boards:
        with tempfile.TemporaryDirectory() as folder:
            run("sch", "export", "netlist", "-o", f"{folder}/x.net", HERE / f"{board.id}.kicad_sch")
            tree = kicad_text.parse(Path(folder, "x.net").read_text())
        joined = {}
        for net in kicad_text.every(kicad_text.first(tree, "nets"), "net"):
            name = kicad_text.first(net, "name")[1]
            if not name.startswith("unconnected"):
                joined[name.removeprefix("/")] = {".".join(kicad_text.first(node, key)[1] for key in ("ref", "pin"))
                                                  for node in kicad_text.every(net, "node")}
        out += compare(f"{board.id}.kicad_sch", joined, board)
    return out


# Findings of KiCad's own rules that stay, and why. Only outlines of parts may do this, a printed word never
ACCEPTED = {
    "silk_edge_clearance": "plugs reach over the edge of the board, and their printed outlines end there",
    "silk_over_copper": "the printed outline of a part crosses a soldered pad. The maker leaves the print out there",
    "silk_overlap": "the outlines of two neighbors touch",
}


def accepted(finding: dict) -> bool:
    words = any(item["description"].startswith("PCB text") for item in finding["items"])
    return finding["type"] in ACCEPTED and finding["severity"] == "warning" and not words


def rules(all_boards: Iterable[Board] = load().values(), home: Path = HERE) -> list[str]:
    """KiCad's electrical rules for the diagrams, its design rules for the boards, and one against the other."""
    out = []
    for board in all_boards:
        with tempfile.TemporaryDirectory() as folder:
            run("sch", "erc", "--format", "json", "--severity-all", "-o", f"{folder}/erc",
                home / f"{board.id}.kicad_sch")
            run("pcb", "drc", "--schematic-parity", "--format", "json", "--severity-all", "-o", f"{folder}/drc",
                home / f"{board.id}.kicad_pcb")
            erc, drc = (json.loads(Path(folder, name).read_text()) for name in ("erc", "drc"))
        found = [v for sheet in erc["sheets"] for v in sheet["violations"]]
        found += [v for kind in ("violations", "unconnected_items", "schematic_parity") for v in drc[kind]]
        count = Counter((v["type"], v["severity"]) for v in found if not accepted(v))
        out += [f"{board.id}: {kind} ({severity}), {number} of them" for (kind, severity), number in count.items()]
    return out


def controller(text: str | None = None) -> list[str]:
    """The pins that the firmware uses against the sockets of the controller."""
    text = text or (ROOT / "firmware/head/pico/pins.hpp").read_text()
    pins = {name: int(number) for name, number in re.findall(r"\bk(\w+) = (\d+)", text)}
    on_controller = {"Lamp", "VoltsIn"}
    names = {"Volts12": "SENSE_12V", "Volts5": "SENSE_5V"}
    board = load()["TR-H-703"]
    nets = {part.shape["contacts"][int(contact)]: net for part in board.parts.values() if part.ref in ("X1", "X2")
            for contact, net in part.nets.items()}
    out = []
    for name, pin in pins.items():
        net = names.get(name, re.sub(r"(?<=[a-z])(?=[A-Z0-9])", "_", name).upper())
        if name not in on_controller and nets.get(f"GP{pin}") != net:
            out.append(f"pins.hpp: k{name} is pin {pin}, but the board has {nets.get(f'GP{pin}')} there")
    used = {pin for name, pin in pins.items()}
    out += [f"pins.hpp: nothing uses {pin}, where the board has {net}" for pin, net in nets.items()
            if re.fullmatch(r"GP\d+", str(pin)) and net and int(pin[2:]) not in used]
    return out


# --- What every part has to stand -------------------------------------------------------------------------------------

@dataclass
class Load:
    board: str
    ref: str
    what: str
    load: float
    limit: float
    unit: str
    needs: float = 1.25  # so many times the load must the limit be

    @property
    def factor(self) -> float:
        return self.limit / self.load if self.load else math.inf


SUPPLY, LOWEST = 12.6, 11.4  # V. 12 V with 5 % more or less
WRONG = 25.2  # V, a supply for 24 V that somebody plugs in by mistake
FIVE = 1.221 * (1 + 15.0 / 4.7)  # V, both converters: reference and divider
EFFICIENCY = 0.85  # of both converters (estimated from the maker's curves for 12 V to 5 V)
PITCH = 1.4  # A, the XC430 at standstill with full drive (maker)
CONTROLLER = 0.15  # A at 5 V: controller, two displays with their light, touch chip, ear (estimated)
LAMP_VOLTS = 2.0
CHAINS = {"J2": ["left_lid", "left_brow"], "J3": ["neck_yaw", "neck_roll", "jaw"], "J4": ["right_lid", "right_brow"]}


def currents() -> dict[str, float]:
    """Amperes in the large wires, as much as the firmware allows at the same time."""
    small = HEAD["safety"]["most_amps_5v"]
    eyes = HEAD["lights"]["most_milliamps"] / 1000 + CONTROLLER
    servos = PITCH + small * FIVE / EFFICIENCY / LOWEST
    return {"small": small, "eyes": eyes, "servos": servos, "eyes_12v": eyes * FIVE / EFFICIENCY / LOWEST}


def ohms(part: Part) -> float:
    number, kilo = re.match(r"([\d.]+)(k?)", part.what).groups()
    return float(number) * (1000 if kilo else 1)


def at_rest(board: Board, rails: dict[str, float]) -> dict[str, float]:
    """Voltage of every net that resistors and lamps join to the rails."""
    near: dict[str, list[tuple[str, float]]] = {}
    for p in board.parts.values():
        if p.symbol == "Device:R":
            a, b = p.nets.values()
            near.setdefault(a, []).append((b, 1 / ohms(p)))
            near.setdefault(b, []).append((a, 1 / ohms(p)))
    lamps = {p.net("1"): p.net("2") for p in board.parts.values() if p.symbol == "Device:LED"}
    volts, change = dict.fromkeys(near, 0.0) | rails, 1.0
    while change > 1e-7:
        change = 0.0
        for net in near:
            if net in rails:
                continue
            if net in lamps:
                now = max(0.0, volts.get(lamps[net], 0.0) - LAMP_VOLTS)
            else:
                now = sum(volts[n] * siemens for n, siemens in near[net]) / sum(siemens for _, siemens in near[net])
            change, volts[net] = max(change, abs(now - volts[net])), now
    return volts


RAILS = {
    "TR-H-703": {"0V": 0, "SERVO_12V": SUPPLY, "SWITCHED_12V": SUPPLY, "SERVO_5V": 5.25, "ON_5V": 5.25, "3V3": 3.4,
                 "VSYS": 5.25, "LIGHT_5V": 5.25, "PULL": 0, "SERVO_ON": 3.4, "PHASE": SUPPLY, "BOOT": SUPPLY + 5},
    "TR-H-713": {"0V": 0, "ON_5V": 5.25, "PHASE": SUPPLY, "BOOT": SUPPLY + 5,
                 **dict.fromkeys(("IN_12V", "SAFE_12V", "FUSED_12V", "EYES_12V", "STOPPED_12V", "SERVO_12V",
                                  "COIL_FEED", "COIL"), SUPPLY)},
}


def loads() -> list[Load]:
    """What each part has to stand while the head works. The tightest ones stand in README.md."""
    out = []
    a = currents()
    for board in load().values():
        volts = at_rest(board, RAILS[board.id])
        for p in board.parts.values():
            most, across = p.buy.get("most", {}), None
            if len(p.nets) == 2 and all(p.nets.values()):
                across = abs(volts.get(p.net("1"), 0) - volts.get(p.net("2"), 0))
            if p.symbol == "Device:R":
                out.append(Load(board.id, p.ref, "heat at rest", across**2 / ohms(p), most["W"], "W"))
            elif p.symbol in ("Device:C", "Device:C_Polarized"):
                out.append(Load(board.id, p.ref, "voltage", across, most["V"], "V"))
            elif p.symbol == "Device:LED":
                lamp = next(q for q in board.parts.values() if q.symbol == "Device:R" and p.net("1") in q.nets.values())
                out.append(Load(board.id, p.ref, "current", volts[p.net("1")] / ohms(lamp), most["A"], "A"))
            elif p.shape is DATA["shapes"]["SURGE"] or p.footprint.endswith("D_SMB"):
                out.append(Load(board.id, p.ref, "voltage before it takes current", across, most["V"], "V", 1.1))
            elif p.symbol == "Device:D_Schottky":
                out.append(Load(board.id, p.ref, "voltage backwards", max(across, RAILS[board.id].get(p.net("1"), 0)),
                                most["V"], "V"))

    def row(board: str, ref: str, what: str, value: float, unit: str, limit: float | None = None,
            needs: float = 1.25) -> None:
        most = load()[board].parts[ref].buy["most"]
        out.append(Load(board, ref, what, value, limit if limit is not None else most[unit], unit, needs))

    def coil(board: str, ref: str, amps: float) -> None:
        ripple = (SUPPLY - FIVE) * FIVE / SUPPLY / (15e-6 * 500e3)
        row(board, ref, "highest current", amps + ripple / 2, "A")

    duty = FIVE / SUPPLY
    h, s = "TR-H-703", "TR-H-713"
    row(h, "U1", "current out", a["small"], "A", needs=1.1)
    row(h, "U1", "voltage in", SUPPLY, "V")
    coil(h, "L1", a["small"])
    row(h, "D3", "average current", a["small"] * (1 - duty), "A")
    row(h, "Q1", "current", a["servos"], "A")
    row(h, "Q1", "voltage at the gate", SUPPLY / 2, "V", 20)
    row(h, "Q2", "voltage", SUPPLY, "V")
    row(h, "J1", "each contact with SERVO_12V", a["servos"] / 2, "A")
    row(h, "J1", "contact with ON_5V", a["eyes"], "A")
    share = HEAD["safety"]["hold"]
    for plug, joints in CHAINS.items():
        amps = sum(list(HEAD["joints"][j]["types"].values())[0][1] for j in joints)
        row(h, plug, f"for longer than {HEAD['safety']['blocked_after']} s", amps * share, "A")
    row(h, "J6", "highest current", PITCH, "A")
    for ref in ("J7", "J8"):
        row(h, ref, "contact with 3V3", 0.06, "A")
    row(h, "J9", "current", HEAD["lights"]["most_milliamps"] / 1000, "A")
    # At 50 °C such a fuse holds about 0.78 of what it holds at 20 °C (typical of its kind, estimated)
    row(h, "F1", "lights, warm skull", HEAD["lights"]["most_milliamps"] / 1000, "A", 0.78 * 1.1, 1.0)
    row(h, "D8", "current", CONTROLLER, "A")
    for ref, volts in (("U2", 3.4), ("U3", 3.4), ("U4", 5.25), ("U5", 3.4), ("U6", 3.4)):
        row(h, ref, "supply", volts, "V", needs=1.04)
    row(h, "MK1", "voltage", 3.4, "V")
    row(h, "SW1", "voltage", 3.4, "V")
    row(s, "J1", "all together", a["servos"] + a["eyes_12v"], "A")
    row(s, "Q1", "all together", a["servos"] + a["eyes_12v"], "A")
    row(s, "Q1", "voltage at the gate", 12.6, "V", 20)
    row(s, "F1", "fuse of 5 A", a["servos"], "A", 5.0)
    row(s, "F2", "fuse of 2 A", a["eyes_12v"], "A", 2.0)
    row(s, "K1", "contact", a["servos"], "A")
    row(s, "J2", "current", a["servos"], "A")
    row(s, "J5", "each contact with SERVO_12V", a["servos"] / 2, "A")
    row(s, "J5", "each contact with ON_5V", a["eyes"] / 2, "A")
    row(s, "U1", "current out", a["eyes"], "A")
    row(s, "U1", "voltage in", SUPPLY, "V")
    coil(s, "L1", a["eyes"])
    row(s, "D6", "average current", a["eyes"] * (1 - duty), "A")
    for rail, amps in (("SERVO_12V", a["servos"]), ("ON_5V", a["eyes"])):
        most = EXPRESSION["power"]["rails"][rail]["ports"]["neck"]["amps"]
        out.append(Load(s, "J5", f"{rail}, limit of the robot's neck port", amps, most, "A"))
    return out


def faults() -> list[Load]:
    """What the parts have to stand when something is wrong outside of the boards."""
    out = []
    for board in load().values():
        name = "a 24 V supply"
        rails = {net: (WRONG if v >= SUPPLY and net != "BOOT" else v) for net, v in RAILS[board.id].items()}
        if board.id == "TR-H-703":  # the firmware does not switch on: see rail_12v in head.yaml
            rails |= dict.fromkeys(("SWITCHED_12V", "SERVO_5V", "PHASE", "BOOT", "SERVO_ON"), 0.0) | {"PULL": WRONG}
        volts = at_rest(board, rails)
        for p in board.parts.values():
            most = p.buy.get("most", {})
            if len(p.nets) != 2 or not all(p.nets.values()) or p.symbol == "Connector:Screw_Terminal_01x02":
                continue
            across = abs(volts.get(p.net("1"), 0) - volts.get(p.net("2"), 0))
            if p.symbol == "Device:R" and across > 5.3:
                out.append(Load(board.id, p.ref, f"heat, {name}", across**2 / ohms(p), most["W"], "W", 1.0))
            elif p.symbol.startswith("Device:C") and across > 5.3:
                out.append(Load(board.id, p.ref, f"voltage, {name}", across, most["V"], "V", 1.0))
            elif "opens" in most and across > 5.3:
                out.append(Load(board.id, p.ref, f"voltage, {name}", across, most["opens"], "V", 1.0))
    head = load()["TR-H-703"].parts
    for resistor, zener, words in (("R14", "D6", "12 V on DATA of a small servo"), ("R18", "D7", "12 V on DATA, pitch"),
                                   ("R23", "D11", "12 V on SPARE_1")):
        amps = (SUPPLY - 5.6) / ohms(head[resistor])
        # R14 has to be small for seven servos on one wire. It may burn like a fuse, and protects the controller
        needs = 0.5 if resistor == "R14" else 1.0
        out.append(Load("TR-H-703", resistor, f"heat, {words}", amps**2 * ohms(head[resistor]),
                        head[resistor].buy["most"]["W"], "W", needs))
        out.append(Load("TR-H-703", zener, f"heat, {words}", amps * 5.6, head[zener].buy["most"]["W"], "W", 1.0))
    return out


def ratings() -> list[str]:
    return [f"{r.board} {r.ref}: {r.what} {r.load:.3g} {r.unit}, allowed {r.limit:.3g}: factor {r.factor:.2f}, "
            f"wanted {r.needs}" for r in loads() + faults() if r.factor < r.needs]


# --- The converters' control loops ------------------------------------------------------------------------------------

def margin(henry: float, capacitors: list[tuple[float, float]], amps: float) -> tuple[float, float]:
    """Crossover in Hz and phase margin in degrees of a TPS5430 or TPS5450 with capacitors of (farad, ohm) behind its
    coil. Both chips have the same fixed compensation inside (data sheet, chapter on it, read in a search summary)."""
    def gain(f: float) -> complex:
        s = 2j * math.pi * f

        def corner(hertz: float) -> complex:
            return 1 + s / (2 * math.pi * hertz)
        control = corner(2170) * corner(2590) / (s / (2 * math.pi * 2165) * corner(24e3) * corner(54e3) * corner(440e3))
        behind = 1 / (amps / FIVE + sum(1 / (ohm + 1 / (s * farad)) for farad, ohm in capacitors))
        return 25 * 1.221 / FIVE * control * behind / (behind + s * henry + 0.02)
    f = 100.0
    while abs(gain(f)) > 1:
        f *= 1.005
    phase = math.degrees(cmath.phase(gain(f)))
    return f, 180 + (phase if phase < 0 else phase - 360)


# Two capacitors of 220 uF on the board, 20 % more or less, and what hangs on the plugs: seven servos with perhaps 70 uF
# each behind thin cables, or the displays and lights (estimated)
def loop_cases() -> list[tuple[str, float, float, float]]:
    """For each case: crossover and phase margin with every value as printed, and the smallest margin."""
    out = []
    cases = [("head board, no servo joined", [], 0.1), ("head board, servos quiet", [(5e-4, 0.05)], 0.3),
             ("head board, servos pull", [(5e-4, 0.05)], 4.5), ("stand board, eyes and lights", [(1e-4, 0.1)], 1.0)]
    for name, extra, amps in cases:
        usual = margin(15e-6, [(440e-6, 0.012), (22e-6, 0.004), *extra], amps)
        worst = min(margin(15e-6 * k, [(440e-6 * c, r), (22e-6, 0.004), *extra], amps)[1] for k in (0.8, 1.2)
                    for c in (0.8, 1.2) for r in (0.008, 0.02))
        out.append((name, *usual, worst))
    return out


def converters() -> list[str]:
    out = [f"{name}: phase margin {usual:.0f} degrees, {worst:.0f} in the worst case" for name, _, usual, worst
           in loop_cases() if usual < 45 or worst < 35]
    for board, top, bottom in (("TR-H-703", "R7", "R8"), ("TR-H-713", "R4", "R5")):
        parts = load()[board].parts
        volts = 1.221 * (1 + ohms(parts[top]) / ohms(parts[bottom]))
        if not 5.0 < volts < 5.25:
            out.append(f"{board}: the converter makes {volts:.2f} V")
    return out


# --- STOP and START ---------------------------------------------------------------------------------------------------

class Switches:
    """STOP, START and the relay of the stand board, with the nets of circuit.yaml. The test turns and breaks them."""

    def __init__(self, stuck: dict[str, bool] | None = None,
                 order_of_wires: tuple[int, ...] = (0, 1, 2, 3, 4, 5)) -> None:
        parts = load()["TR-H-713"].parts
        screws = [parts[j].net(c) for j in ("J2", "J3", "J4") for c in ("1", "2")]
        ends = [screws[k] for k in order_of_wires]
        self.pairs = {"STOP 1": ends[0:2], "STOP 2": ends[2:4], "START": ends[4:6],
                      "relay, power": [parts["K1"].net(c) for c in ("11", "14")],
                      "relay, hold": [parts["K1"].net(c) for c in ("21", "24")]}
        self.coil = [parts["K1"].net(c) for c in ("A1", "A2")]
        self.stuck, self.pulled = stuck or {}, False

    def live(self, stop: bool, start: bool) -> set[str]:
        """Every net with 12 V, after the relay has settled."""
        nets: set[str] = set()
        for _ in range(4):
            closed = {"STOP 1": not stop, "STOP 2": not stop, "START": start,
                      "relay, power": self.pulled, "relay, hold": self.pulled} | self.stuck
            nets = {"FUSED_12V"}
            for _ in self.pairs:
                for name, (a, b) in self.pairs.items():
                    if closed[name] and (a in nets or b in nets):
                        nets |= {a, b}
            self.pulled = self.coil[0] in nets and self.coil[1] == "0V" and not self.stuck.get("coil dead", False)
        return nets

    def servos(self, stop: bool = False, start: bool = False) -> bool:
        return "SERVO_12V" in self.live(stop, start)


def daily_test(s: Switches) -> list[bool]:
    """The test of README.md. The lamp SERVO POWER after each step."""
    steps = [dict(), dict(start=True), dict(), dict(stop=True), dict(stop=True, start=True), dict(stop=True), dict()]
    return [s.servos(**step) for step in steps]


GOOD = [False, True, True, False, False, False, False]


def failures() -> list[tuple[str, bool, bool, str]]:
    """Each contact stuck, one at a time: (what, STOP cuts the power, it stays off after STOP, how somebody notices)."""
    out = []
    for name in ("STOP 1", "STOP 2", "START", "relay, power", "relay, hold", "both contacts of the relay"):
        for closed in (True, False):
            names = ("relay, power", "relay, hold") if name.startswith("both") else (name,)
            broken = dict.fromkeys(names, closed)
            running = Switches(broken)
            running.servos(start=True)
            cuts = not running.servos(stop=True)
            stays = not running.servos()
            seen = daily_test(Switches(broken))
            differs = next((k for k, (a, b) in enumerate(zip(seen, GOOD)) if a != b), None)
            words = "not at all: the other contact does its work" if differs is None else f"step {differs + 1}"
            out.append((f"{name} {'always closed' if closed else 'never closes'}", cuts, stays, words))
    return out


def wrong_wires() -> dict[str, int]:
    """All 720 ways to put the six wires of STOP and START into the six screw terminals."""
    count = Counter()
    for places in permutations(range(6)):
        if daily_test(Switches(order_of_wires=places)) != GOOD:
            count["found by the daily test"] += 1
            continue
        s = Switches(order_of_wires=places)
        s.servos(start=True)
        count["works" if not s.servos(stop=True) and not s.servos() else "dangerous and not found"] += 1
    return dict(count)


def stop() -> list[str]:
    out = [] if daily_test(Switches()) == GOOD else ["STOP and START do not work as described"]
    out += [f"{what}: STOP does not cut the power" for what, cuts, _, _ in failures() if not cuts]
    if wrong_wires().get("dangerous and not found"):
        out.append("a wrong wire at STOP or START that the daily test does not find")
    # Whatever else is on the stand board: only the relay leads to SERVO_12V, and only STOP to the relay
    board = load()["TR-H-713"]
    allowed = {("SERVO_12V", "D5"), ("SERVO_12V", "J5"), ("SERVO_12V", "K1"), ("SERVO_12V", "TP3"),
               ("STOPPED_12V", "J2"), ("STOPPED_12V", "J3"), ("STOPPED_12V", "K1")}
    out += [f"{ref} is joined to {net} past STOP" for net in ("SERVO_12V", "STOPPED_12V")
            for ref, _ in board.nets[net] if (net, ref) not in allowed]
    # On the head board no 5 V from the eyes' rail reaches a servo plug
    head = load()["TR-H-703"]
    for plug in ("J2", "J3", "J4", "J5", "J6"):
        if head.parts[plug].net("2") not in ("SERVO_5V", "SWITCHED_12V"):
            out.append(f"{plug} does not go dark with STOP")
    return out


# --- Plugs that fit in the wrong place --------------------------------------------------------------------------------

def plugs() -> list[str]:
    """Two plugs of the same kind may be mixed up: then each contact has to bring the same voltage in both."""
    out = []
    power = {"0V", "SERVO_12V", "SWITCHED_12V", "SERVO_5V", "ON_5V", "3V3", "LIGHT_5V"}
    for board in load().values():
        for one, two in combinations([p for p in board.parts.values() if p.ref in board.names and p.ref[0] == "J"], 2):
            if one.footprint != two.footprint or one.symbol.startswith("Connector:Screw"):
                continue  # screw terminals: see wrong_wires()
            for contact in one.nets:
                nets = {one.net(contact), two.net(contact)}
                if nets & power and len(nets) > 1:
                    out.append(f"{board.id}: {one.ref} and {two.ref} are alike, but contact {contact} is "
                               f"{sorted(map(str, nets))}")
    # Every servo has the same socket. Its own cable must not reach 12 V anywhere
    for p in load()["TR-H-703"].parts.values():
        if p.what == "S3B-EH" and "SERVO_5V" not in p.nets.values():
            out.append(f"{p.ref}: a small servo gets {p.net('2')}")
    return out


def order_files() -> list[str]:
    """The files for the board maker are those of these boards."""
    out = []
    for board in load().values():
        for name, content in order.files(board).items():
            path = order.ORDER / name
            if not path.exists() or path.read_bytes() != content:
                out.append(f"{name} is not of today: run python3 -m electrical.head.order")
    cables = order.ORDER / "cables.csv"
    if not cables.exists() or cables.read_text() != bill.sheet():
        out.append("cables.csv is not of today: run python3 -m electrical.head.bill --cables")
    return out


CHECKS = {
    "contacts of the parts": symbols, "boards": boards, "diagrams": diagrams, "KiCad's rules": rules,
    "pins of the controller": controller, "loads": ratings, "converters": converters, "STOP and START": stop,
    "plugs": plugs, "bill and cables": bill.problems, "order files": order_files,
}


def main() -> int:
    bad = 0
    for name, check in CHECKS.items():
        try:
            problems = check()
        except NoKicad as missing:
            print(f"--   {name}: left out, {missing}")
            continue
        bad += len(problems)
        print(f"{'ok ' if not problems else 'BAD'}  {name}", *(f"     {p}" for p in problems), sep="\n")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
