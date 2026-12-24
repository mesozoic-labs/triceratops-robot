"""Checks the wiring of the leg and the full bench.

    python -m electrical.check          everything (about 2 minutes, the circuit simulations need ngspice)
    python -m electrical.check --fast   without the simulations and the failure model (about a second)

Every check returns a list of problems. An empty list means that it passed.
"""

from __future__ import annotations

import re
import shutil
import sys
from collections import Counter, defaultdict
from pathlib import Path

import yaml

from electrical import calc
from electrical.boards import load_boards, value
from electrical.netlist import Wire, Wiring, WiringError, copper, load_wiring, neighbors, reach, split

BILL = Path(__file__).with_name("bill.yaml")
SETUPS = ("bench", "leg")

HOTTEST = 105.0                     # °C, a wire at the most its fuse lets through for minutes. Silicone stands 180
DROP = 0.05                         # share of the supply voltage that may get lost on the way to a drive
SUPPLY_TOP = 60.0                   # V, the bench supply turned all the way up
RESISTOR_LEG = 40                   # mm. A wire this short is the resistor's own leg in a sleeve: it needs no fuse
# A, what these sources give at most, or what comes back to their minus. Estimated from the 150 % of the 24 V adapter,
# the 140 % of the 5 V converter and the 500 mA of the Teensy's regulator. The stop relay's outputs are behind fuse 4.
SHORT_CIRCUIT = {"PS2.+": 3.75, "PS2.-": 3.75, "U4.+Vout": 4.2, "U4.-Vout": 4.2, "IO.3V3_CAN": 0.5, "KS.S11": 3.75,
                 "KS.S21": 3.75,
                 "PS1.-": calc.SUPPLY_LIMIT}

# Resistance of what the current passes besides wire, in ohm (estimated: datasheets give values of this size)
PASSING = {"fuse": 0.006, "contactor": 0.0025, "current_sensor": 0.0012, "clamp": 0.0017, "bar": 0.0005,
           "connector": 0.0006,
           "strip": 0.001}

# Lead of the controller board -> its name in robot.yaml, and the terminals it must meet
LEADS = {
    "CAN_TX": ("can0_tx", {"U3.TX"}), "CAN_RX": ("can0_rx", {"U3.RX"}),
    "STOP": ("stop_request_n", {"KS.14"}), "FB": ("contactor_feedback_n", {"K2.14"}),
    "HB": ("supervisor_heartbeat", {"SUP.HB"}), "PERMIT": ("contactor_permit", {"SUP.PERMIT"}),
    "FAN": ("fan_pwm", {"FAN1.PWM"}), "LAMP_R": ("status_red", {"H1.X2"}), "LAMP_G": ("status_green", {"H2.X2"}),
    "VBUS": ("bus_voltage", {"R6.2"}), "IBUS": ("bus_current", {"U1.OUT"}),
    "T1": ("thermistor_1", {"XM.1", "RT1.1"}), "T2": ("thermistor_2", {"XM.2", "RT2.1"}),
    "T3": ("thermistor_3", {"XM.3", "RT3.1"}), "T4": ("thermistor_4", {"XM.4", "RT4.1"}),
    "CS": ("loadcell_cs", {"U5.CS"}), "MOSI": ("loadcell_mosi", {"U5.MOSI"}), "MISO": ("loadcell_miso", {"U5.MISO"}),
    "SCK": ("loadcell_sck", {"U5.SCLK"}), "DRDY": ("loadcell_drdy_n", {"U5.DRDY"}),
}

# How many wires a terminal takes (maker, or what can be soldered)
WIRES = defaultdict(lambda: 1, contactor=2, relay4=2, stop_relay=2, strip=2, resistor=2, bridge=2, lamp=2, one_no=1,
                    connector=3,
                    can_transceiver=2, current_sensor=2)

# Terminals that stay empty, with the reason
EMPTY = {
    "U3.G": "ground of the CAN module's terminal block: joined with U3.GND on the module",
    "X3.2": "V+ of the CAN connector: the drives do not need it",
    "X3.3": "GND of the CAN connector: the drives have it on their power plug",
    "P3.1": "the shield ends at the box", "P3.2": "not used", "P3.3": "not used", "P24.1": "the shield ends at the box",
    "P24.2": "not used", "P24.3": "not used",
}


# --- the data itself -------------------------------------------------------------------------------------------------

def check_terminals(w: Wiring) -> list[str]:
    out = []
    count = Counter()
    for x in w.wires.values():
        for end in (x.start, x.end):
            device, terminal = split(end)
            if device not in w.devices or terminal not in w.terminals(device):
                out.append(f"wire {x.id}: {end} does not exist")
            count[end, x.group] += 1
        if x.color not in w.data["colors"]:
            out.append(f"wire {x.id}: color {x.color} is not explained")
        if x.awg not in calc.GAUGES and x.awg != 28:
            out.append(f"wire {x.id}: {x.awg} AWG is not in calc.py")
        if x.cable and x.cable not in w.cables:
            out.append(f"wire {x.id}: cable {x.cable} does not exist")
    if out:
        return out
    for setup in SETUPS:
        groups = w.data["setups"][setup]
        mated = {end for pair in w.mates(setup) for end in pair}
        for device in w.devices_of(setup):
            kind = w.devices[device]["kind"]
            for t in w.terminals(device):
                end = f"{device}.{t}"
                n = sum(count[end, g] for g in groups)
                if n > WIRES[kind]:
                    out.append(f"{setup}: {end} has {n} wires, it takes {WIRES[kind]}")
                if n == 0 and end not in mated and end not in EMPTY and kind not in ("bar", "drive"):
                    out.append(f"{setup}: {end} has no wire")
    for a, b in [pair for setup in SETUPS for pair in w.data["mates"][setup].items()]:
        if w.terminals(a) != w.terminals(b):
            out.append(f"{a} and {b} do not have the same contacts")
    steps = Counter(i for s in w.data["steps"] for i in s["wires"])
    out += [f"wire {i} is in {steps[i]} steps, it must be in one" for i in sorted(set(steps) | set(w.wires))
            if steps[i] != 1 or i not in w.wires]
    return out


def check_boards(w: Wiring) -> list[str]:
    """The two boards are right in themselves, and have the terminals that wiring.yaml uses."""
    out = []
    for number, board in load_boards().items():
        out += [f"{number}: {p}" for p in board.problems()]
        device = board.data["terminals"]
        leads, terminals = set(board.leads), set(w.terminals(device)) - {"USB"}
        if leads != terminals:
            out.append(f"{device}: wiring.yaml and boards.yaml differ in {sorted(leads ^ terminals)}")
        if leads != set(board.data["about"]):
            out.append(f"{number}: `leads` and `about` differ in {sorted(leads ^ set(board.data['about']))}")
    return out


def check_numbers(w: Wiring) -> list[str]:
    """Values that stand in more than one file agree."""
    boards = load_boards()
    part = {p["id"]: p for b in boards.values() for p in b.parts}
    ohms = {d: v["ohms"] for d, v in w.devices.items() if "ohms" in v}
    pairs = {
        "precharge resistor R1": (ohms["R1"], calc.PRECHARGE), "brake resistor R2": (ohms["R2"], calc.BRAKE_RESISTOR),
        "bleeder R3": (ohms["R3"], calc.BLEEDER), "bleeder R4": (ohms["R4"], calc.BLEEDER),
        "sense resistor R7": (ohms["R7"], calc.SENSE_TOP), "sense resistor R8": (ohms["R8"], calc.SENSE_TOP),
        "divider R213": (value(part["R213"]["value"]), calc.SENSE_UPPER),
        "divider R214": (value(part["R214"]["value"]), calc.SENSE_LOWER),
        "divider R215": (value(part["R215"]["value"]), calc.SENSE_UPPER),
        "divider R216": (value(part["R216"]["value"]), calc.SENSE_LOWER),
        "bus_voltage_divider in robot.yaml": (round(1 + ohms["R6"] / value(part["R105"]["value"]), 4),
                                              calc.ROBOT["controller"]["bus_voltage_divider"]),
    }
    out = [f"{what}: {a} and {b}" for what, (a, b) in pairs.items() if a != b]
    low, _, high = calc.trip()
    bus = calc.BUS
    top_of_clamp = bus["full"] + calc.CLAMP_ON[1]
    limit = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    if not top_of_clamp < bus["clamp"] < low:
        out.append(f"the clamp works up to {top_of_clamp:.1f} V, robot.yaml says {bus['clamp']}, "
                   f"the trip begins at {low:.2f} V")
    if not high < bus["trip"] <= limit:
        out.append(f"the board trips at up to {high:.2f} V, the Teensy at {bus['trip']} V, the drives stand {limit} V")
    return out


# --- the Teensy ------------------------------------------------------------------------------------------------------

def teensy_pins(lead: str) -> set[str]:
    """The Teensy pins that a lead of the controller board ends at, through resistors, optocouplers and drivers."""
    board = load_boards()["TR-E-101"]
    nets = board.data["nets"]
    net_of = {pin: name for name, pins in nets.items() for pin in pins}
    links = []
    for p in board.parts:
        i = p["id"]
        if p["kind"].startswith("resistor"):
            links.append((net_of[f"{i}.1"], net_of[f"{i}.2"]))
        elif p["value"] == "PC817":
            links.append((net_of[f"{i}.1"], net_of[f"{i}.4"]))
        elif p["value"] == "ULN2803A":
            links += [(net_of[f"{i}.{n}"], net_of[f"{i}.{19 - n}"]) for n in range(1, 9)
                      if f"{i}.{n}" in net_of and f"{i}.{19 - n}" in net_of]
    supplies = {"3V3", "0V", "5V"}
    links = [(a, b) for a, b in links if not {a, b} & supplies]
    return {pin.removeprefix("U101.") for net in reach(links, net_of[f"lead.{lead}"])
            for pin in nets[net] if pin.startswith("U101.")}


def check_pins(w: Wiring) -> list[str]:
    """Every signal reaches the Teensy pin that robot.yaml gives it, and the right terminal at the other end."""
    out = []
    pins = calc.ROBOT["controller"]["pins"]
    for lead, (name, partners) in LEADS.items():
        found = teensy_pins(lead)
        if found != {str(pins[name])}:
            out.append(f"IO.{lead} ends at Teensy pin {sorted(found)}, robot.yaml has {name} on pin {pins[name]}")
        joined = reach(copper(w, "bench"), f"IO.{lead}") - {f"IO.{lead}"}
        if joined != partners:
            out.append(f"IO.{lead} is joined with {sorted(joined)}, not with {sorted(partners)}")
    unused = {n for n in pins if n.startswith(("can1", "can2", "imu"))}         # the robot's
    for name in set(pins) - {n for n, _ in LEADS.values()} - unused:
        out.append(f"robot.yaml has a pin {name} that no wire of the bench uses")
    return out


def check_voltages(w: Wiring) -> list[str]:
    """No wire brings more than 3.3 V to a pin of the Teensy."""
    out = []
    board = load_boards()["TR-E-101"]
    direct = {name for name, pins in board.data["nets"].items() if any(p.startswith("U101.") for p in pins)}
    sources = {"PS1.+": SUPPLY_TOP, "PS2.+": 25.2, "U4.+Vout": 5.5, "FAN1.PWM": 5.5, "IO.3V3_CAN": 3.3}
    own_supply = {"U1": "VCC", "U3": "VCC", "U5": "VDD"}            # modules whose outputs go to the Teensy
    for setup in SETUPS:
        closed = copper(w, setup, inside=("link", "fuse", "no", "nc", "quick", "slow", "diode"))
        through = {s: reach(closed, s) for s in sources if split(s)[0] in w.devices_of(setup)}
        for lead in LEADS:
            volts = max([v for s, v in sources.items() if f"IO.{lead}" in through.get(s, ())], default=0.0)
            own = {net for net, pins in board.data["nets"].items() if f"lead.{lead}" in pins}
            if own & direct and lead != "VBUS" and volts > 3.3:
                out.append(f"{setup}: {volts} V can reach IO.{lead}, which goes straight to the Teensy")
        for device, supply in own_supply.items():
            if device in w.devices_of(setup) and f"{device}.{supply}" not in through["IO.3V3_CAN"]:
                out.append(f"{setup}: {device} is not fed with 3.3 V, so its outputs may be too high for the Teensy")
    ratio = calc.ROBOT["controller"]["bus_voltage_divider"]
    if SUPPLY_TOP / ratio > 3.3:
        out.append(f"{SUPPLY_TOP} V at the bus give {SUPPLY_TOP / ratio:.2f} V at the Teensy")
    if "PS1.+" in reach(copper(w, "bench", inside=("link", "fuse", "no", "diode")), "IO.VBUS"):
        out.append("IO.VBUS is joined with the bus without a resistor")
    return out


# --- current ---------------------------------------------------------------------------------------------------------

def fault_currents(w: Wiring, setup: str) -> dict[int, float]:
    """The largest steady current in each wire when something behind it is a dead short, in A.

    The widest path from a source: fuses, resistors and the source itself limit it. Every load counts as shorted, and
    the frame as touched by a 48 V wire. The path ends at the star point.
    """
    loads = {"drive": ("VCC", "GND"), "contactor": ("A1", "A2"), "relay4": ("A1", "A2"), "stop_relay": ("A1", "A2"),
             "dcdc": ("+Vin", "-Vin"), "capacitor": ("+", "-"), "fan": ("+", "-"), "board_io": ("5V", "0V"),
             "board_sup": ("24V", "0V"),
             "can_transceiver": ("VCC", "GND"), "adc": ("VDD", "GND"), "bridge": ("+", "-"), "clamp": ("OUT+", "OUT-"),
             "lamp": ("X1", "X2"), "led": ("A", "K")}
    edges: dict[str, list[tuple[str, float]]] = defaultdict(list)

    def join(a: str, b: str, amps: float) -> None:
        edges[a].append((b, amps))
        edges[b].append((a, amps))
    for a, b in [(x.start, x.end) for x in w.of(setup)] + w.mates(setup):
        join(a, b, 1e9)
    for device in w.devices_of(setup):
        d = w.devices[device]
        for a, b, what in w.inside(device):
            if what == "fuse":
                join(a, b, calc.blow_current(d["amps"]))
            elif what == "resistor":
                join(a, b, SUPPLY_TOP / d["ohms"])
            elif what not in ("coil", "reverse"):
                join(a, b, 1e9)
        if d["kind"] in loads:
            join(*(f"{device}.{t}" for t in loads[d["kind"]]), 1e9)
    if setup == "bench":
        join("P11.VCC", "FRAME.stud", 1e9)
    else:
        join("P17.VCC", "FRAME.stud", 1e9)
    sources = {"PS1.+": calc.SUPPLY_LIMIT, **SHORT_CIRCUIT}
    beyond_fuse = {"PS1.+": 1e9}                            # behind F1 the fuse alone must do: supplies differ
    widest: dict[str, float] = {}
    todo = [(1e9 if s in beyond_fuse else amps, s) for s, amps in sources.items() if split(s)[0] in w.devices_of(setup)]
    while todo:
        todo.sort()
        amps, end = todo.pop()
        if widest.get(end, 0) >= amps:
            continue
        widest[end] = amps
        if split(end)[0] == "XD0":
            continue
        todo += [(min(amps, limit), other) for other, limit in edges[end] if widest.get(other, 0) < min(amps, limit)]
    out = {}
    for x in w.of(setup):
        # into the star point flows what comes from the other end
        ends = [e for e in (x.start, x.end) if split(e)[0] != "XD0"]
        amps = min(widest.get(e, 0) for e in ends)
        out[x.id] = calc.SUPPLY_LIMIT if amps >= 1e9 else amps      # before F1 the supply's own limit protects
    return out


def check_fuses(w: Wiring) -> list[str]:
    """No wire gets too hot: not in normal use, and not with a short behind it at the most the fuse lets pass."""
    out = []
    for setup in SETUPS:
        worst = fault_currents(w, setup)
        for x in w.of(setup):
            if x.awg not in calc.GAUGES or (x.mm and x.mm <= RESISTOR_LEG):
                continue
            rise = calc.temperature_rise(x.awg, x.amps / calc.BUNDLED)
            if rise > calc.MAX_RISE:
                out.append(f"{setup}: wire {x.id} gets {rise:.0f} K warmer than the air at {x.amps} A")
            hot = calc.AMBIENT + calc.temperature_rise(x.awg, worst[x.id] / calc.BUNDLED)
            if hot > HOTTEST:
                out.append(f"{setup}: wire {x.id}, {x.awg} AWG, may carry {worst[x.id]:.1f} A and reach {hot:.0f} °C")
    return out


def path(edges: list[tuple[str, str]], start: str, end: str) -> list[str]:
    """The shortest way from terminal to terminal."""
    joined, came, todo = neighbors(edges), {start: None}, [start]
    for here in todo:
        if here == end:
            break
        for other in sorted(joined[here]):
            if other not in came:
                came[other] = here
                todo.append(other)
    if end not in came:
        raise WiringError(f"no way from {start} to {end}")
    way = [end]
    while came[way[-1]]:
        way.append(came[way[-1]])
    return way[::-1]


def resistance(w: Wiring, setup: str, start: str, end: str) -> float:
    """Ohm from terminal to terminal with every contact closed."""
    wires = {frozenset((x.start, x.end)): x for x in w.of(setup)}
    way = path(copper(w, setup, inside=("link", "fuse", "no", "diode")), start, end)
    total = 0.0
    for a, b in zip(way, way[1:]):
        x = wires.get(frozenset((a, b)))
        kind = w.devices[split(a)[0]]["kind"]
        if x:
            total += calc.GAUGES[x.awg].resistance * w.length(x) / 1000
        else:
            total += PASSING[kind if split(a)[0] == split(b)[0] else "connector"]
    return total


def drops(w: Wiring) -> list[tuple[str, str, float, float]]:
    """Setup, drive, ohm there and back, volts lost in the hardest use."""
    loads = calc.loads()
    hard = {"bench": loads["x6_stall"].amps(calc.SUPPLY_VOLTAGE), "leg": loads["leg"].amps(calc.SUPPLY_VOLTAGE)}
    out = []
    for setup in SETUPS:
        for device in w.devices_of(setup):
            if w.devices[device]["kind"] == "drive":
                ohm = resistance(w, setup, "PS1.+", f"{device}.VCC") + resistance(w, setup, "PS1.-", f"{device}.GND")
                out.append((setup, device, ohm, ohm * hard[setup]))
    return out


def check_drop(w: Wiring) -> list[str]:
    return [f"{setup}: {device} loses {volts:.1f} V" for setup, device, _, volts in drops(w)
            if volts > DROP * calc.SUPPLY_VOLTAGE]


# --- grounds, CAN, colors, places ------------------------------------------------------------------------------------

def check_ground(w: Wiring) -> list[str]:
    """One broken wire cuts no board off its 0 V. The frame is joined with 0 V at one place only."""
    out = []
    for setup in SETUPS:
        must = {"XD3.F", "XD4.F", "SUP.0V", "IO.0V"}
        for x in w.of(setup):
            left = reach(copper(w, setup, without=[x.id]), "XD0.F")
            for end in must - left:
                out.append(f"{setup}: if wire {x.id} breaks, {end} loses its 0 V")
        links = [x.id for x in w.of(setup) if "FRAME.stud" in reach(copper(w, setup), "XD0.F")
                 and "FRAME.stud" not in reach(copper(w, setup, without=[x.id]), "XD0.F")]
        if len(links) != 2:                                 # frame to earth stud, earth stud to star point
            out.append(f"{setup}: the frame meets 0 V over {links}, there must be one way, a chain of two wires")
    return out


def can_chain(w: Wiring, setup: str, line: str) -> list[str]:
    """The devices along one CAN wire, from the box to the last resistor. Raises an error if it branches or if it
    reaches a terminal of the other wire."""
    start = {"H": "U3.H", "L": "U3.L"}[line]
    joined = neighbors([(x.start, x.end) for x in w.of(setup)] + w.mates(setup))
    way, before = [start], None
    while True:
        onward = sorted(e for e in joined[way[-1]] if e != before and w.devices[split(e)[0]]["kind"] != "drive")
        if not onward:
            return [split(e)[0] for e in way]
        if split(onward[0])[1] in {"H", "L", "CANH", "CANL"} - {line, f"CAN{line}"}:
            raise WiringError(f"{setup}: CAN {line} ends up on {onward[0]}")
        if len(onward) > 1:
            raise WiringError(f"{setup}: CAN {line} branches at {way[-1]}: {onward}")
        before = way[-1]
        way.append(onward[0])


def check_can(w: Wiring) -> list[str]:
    out = []
    for setup in SETUPS:
        try:
            high, low = can_chain(w, setup, "H"), can_chain(w, setup, "L")
        except WiringError as e:
            out.append(str(e))
            continue
        if high != low:
            out.append(f"{setup}: CAN high goes {high}, CAN low goes {low}")
        end = w.devices[high[-1]]
        if end["kind"] != "resistor" or end["ohms"] != 120:
            out.append(f"{setup}: the CAN line does not end in 120 ohm but at {high[-1]}")
        drives = {d for d in w.devices_of(setup) if w.devices[d]["kind"] == "drive"}
        reached = {b for a, b in w.data["mates"][setup].items() if a in high and w.devices[b]["kind"] == "drive"}
        if drives != reached:
            out.append(f"{setup}: the CAN line misses {sorted(drives - reached)}")
        for slot in calc.ROBOT["profiles"][setup]["slots"]:
            if not any(w.devices[d].get("slot") == f"{setup}.{slot['name']}" for d in drives):
                out.append(f"{setup}: no drive for the slot {slot['name']} of robot.yaml")
    return out


def check_colors(w: Wiring) -> list[str]:
    """The color of a wire says what it carries. Bought cables keep the colors of their cores."""
    out = []
    plus = {"red": "PS1.+", "brown": "PS2.+", "orange": "U4.+Vout", "pink": "IO.3V3_CAN", "green-yellow": "PE.a"}
    minus = {"black": {"XD0", "R4", "P11", "P12", "P23", "P17", "P18", "P19", "JN"}, "blue": {"XD3"},
             "grey": {"XD4", "IO", "U3", "U5"}}
    for setup in SETUPS:
        ways = {"red": ("link", "fuse", "no", "diode")}
        groups = {c: reach(copper(w, setup, inside=ways.get(c, ("link", "fuse"))), end)
                  for c, end in plus.items()}
        groups["red"] |= {"R1.1", "R1.2", "R3.1", "R2.2", "U2.BR2"}
        zero = reach(copper(w, setup), "XD0.F") | {"H3.K"}
        for x in w.of(setup):
            pair = x.color in ("white", "blue") and x.awg == 24 and x.start not in zero
            if pair or x.cable in ("C02", "C03", "C04", "C05", "C08", "C09", "C11", "C24"):
                continue                                    # cores of bought cables, and the pair of the CAN line
            if x.color in plus and x.start not in groups[x.color]:
                out.append(f"{setup}: wire {x.id} is {x.color}, but does not carry {w.data['colors'][x.color]}")
            if x.color in minus and (x.start not in zero or not {split(x.start)[0], split(x.end)[0]} & minus[x.color]):
                out.append(f"{setup}: wire {x.id} is {x.color}, but is not {w.data['colors'][x.color]}")
            for c in ("red", "brown", "orange"):
                if x.color not in (c, "violet", "green") and x.start in groups[c]:
                    out.append(f"{setup}: wire {x.id} is {x.color}, but carries {w.data['colors'][c]}")
    return out


def check_places(w: Wiring) -> list[str]:
    """Everything fits on the plate without touching."""
    out = []
    width, height = w.data["plate"]
    px, py, pw, ph = w.data["power_plate"]
    boxes = {d: w.box(d) for d, v in w.devices.items() if v["place"] in ("plate", "power_plate")}
    if None in boxes.values():
        return [f"{d} has no place" for d, b in boxes.items() if b is None]
    for d, (x, y, a, b) in boxes.items():
        if x < 0 or y < 0 or x + a > width or y + b > height:
            out.append(f"{d} sticks out of the mounting plate")
        inside = x >= px and y >= py and x + a <= px + pw and y + b <= py + ph
        if inside != (w.devices[d]["place"] == "power_plate"):
            out.append(f"{d} is {'on' if inside else 'not on'} the power plate")
    names = list(boxes)
    for i, one in enumerate(names):
        for two in names[i + 1:]:
            (x0, y0, a0, b0), (x1, y1, a1, b1) = boxes[one], boxes[two]
            if min(x0 + a0, x1 + a1) > max(x0, x1) and min(y0 + b0, y1 + b1) > max(y0, y1):
                out.append(f"{one} and {two} overlap")
    return out


# --- the bill --------------------------------------------------------------------------------------------------------

def wire_needed(w: Wiring, setup: str) -> dict[tuple[int, str], float]:
    """Meters of loose wire by gauge and color. Bought cables are not counted."""
    out: dict[tuple[int, str], float] = defaultdict(float)
    bought = {c for c, v in w.cables.items() if not v["bill"].startswith("WIRE")}
    for x in w.of(setup):
        cut_from_cable = x.cable in bought
        if not cut_from_cable and not (x.mm and x.mm <= RESISTOR_LEG):
            out[x.awg, x.color] += w.length(x) / 1000
    return dict(out)


def check_bill(w: Wiring) -> list[str]:
    out = []
    bill = yaml.safe_load(BILL.read_text())
    amount = {setup: Counter() for setup in SETUPS}
    for setup in SETUPS:
        for line in [*bill["box"], *bill["boards"], *bill[setup]]:
            amount[setup][line["id"]] += line["quantity"]
    for setup in SETUPS:
        need = Counter()
        for d in w.devices_of(setup):
            v = w.devices[d]
            part = v["bill"][setup] if isinstance(v["bill"], dict) else v["bill"]
            if part:
                need[part] += len(w.terminals(d)) if v["kind"] == "strip" else 1
        need["FUSE-HOLDER-ST4"] = sum(w.devices[d]["kind"] == "fuse" for d in w.devices_of(setup))
        need["FINDER-94.04"] = sum(w.devices[d]["kind"] == "relay4" for d in w.devices_of(setup))
        need.update(p["bill"] for b in load_boards().values() for p in b.parts)
        need["XT60-F"] = max(need["XT60-F"], 2)
        need = Counter({k: 1 if k in ("ODRIVE-REGEN-CLAMP", "M12-LEAD-2M") else n for k, n in need.items()})
        for part, n in need.items():
            if amount[setup][part] < n:
                out.append(f"{setup}: needs {n} × {part}, the bill has {amount[setup][part]}")
        for (awg, color), meters in wire_needed(w, setup).items():
            line = f"WIRE-{awg}AWG-{color.upper()}"
            if amount[setup][line] < meters:
                out.append(f"{setup}: needs {meters:.1f} m of {line}, the bill has {amount[setup][line]}")
    for name, lines in bill.items():
        for line in lines:
            missing = {"id", "quantity", "text", "where", "need", "maker", "part_number", "price", "source",
                       "date"} - set(line)
            if missing:
                out.append(f"bill, {name}, {line.get('id')}: {sorted(missing)} missing")
            if not re.fullmatch(r"[A-Z0-9][A-Za-z0-9.%×µ-]*", str(line["id"])):
                out.append(f"bill, {name}: {line['id']} is not a good ID")
    return out


def check_tests(w: Wiring) -> list[str]:
    """What tests.yaml tells the builder to expect is what the wiring gives."""
    from electrical import plan
    out = []
    for setup in SETUPS:
        for r in [*plan.readings(w, setup), *plan.voltages(w, setup)]:
            if not r.good:
                out.append(f"{setup}: test {r.row['id']}, {r.start} to {r.end}: {r.value:.4g} {r.unit}, "
                           f"the table says {r.row[r.unit]}")
    return out


CHECKS = {
    "terminals and wires exist, nothing is left over": check_terminals,
    "the two boards: layout makes the circuit, terminals agree": check_boards,
    "values agree between the files, clamp below trip below 55 V": check_numbers,
    "every signal reaches its Teensy pin in robot.yaml": check_pins,
    "nothing over 3.3 V reaches the Teensy": check_voltages,
    "wires stay cool, fuses protect them": check_fuses,
    "voltage drop to every drive": check_drop,
    "0 V: no single break cuts a board off, frame joined once": check_ground,
    "CAN: one chain, 120 ohm at both ends, all drives": check_can,
    "colors say what a wire carries": check_colors,
    "everything fits on the plate": check_places,
    "the bill has every part and enough wire": check_bill,
    "test tables show what the wiring gives": check_tests,
}


def main() -> int:
    w, bad = load_wiring(), 0
    for text, function in CHECKS.items():
        found = function(w)
        bad += len(found)
        print(f"{'FAIL' if found else 'ok  '} {text}")
        for line in found:
            print("       " + line)
    for setup, device, ohm, volts in drops(w):
        print(f"       {setup}, {device}: {1000 * ohm:.0f} mohm there and back, {volts:.1f} V lost in the hardest use")
    if "--fast" not in sys.argv:
        from electrical import simulate, stop_model
        for setup in stop_model.DELAY:
            results = stop_model.study(setup, ("emergency stop", "second switch opened"))
            wrong = [f"{r.failure.text}: {p}" for r in results for p in stop_model.problems(r, setup)]
            bad += len(wrong)
            print(f"{'FAIL' if wrong else 'ok  '} {setup}: {len(results)} trials, "
                  "no single failure keeps a stop from cutting the power")
            for line in wrong:
                print("       " + line)
        if shutil.which("ngspice"):
            results = simulate.run_all()
            wrong = [f"{c.deck}: {c.text}: {x}" for c, _, some in results for x in some]
            bad += len(wrong)
            print(f"{'FAIL' if wrong else 'ok  '} {len(results)} circuit simulations")
            for line in wrong:
                print("       " + line)
        else:
            print("skip circuit simulations: ngspice is not installed")
    print(f"\n{bad} problems" if bad else "\nno problems")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
