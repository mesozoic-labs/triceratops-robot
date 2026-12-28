# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks the wiring of the leg.

    python -m electrical.check          everything (about 2 minutes, the circuit simulations need ngspice)
    python -m electrical.check --fast   without the simulations and the failure model (about a second)

Every check returns a list of problems. An empty list means that it passed.
"""

from __future__ import annotations

import re
import shutil
import sys
from collections import Counter, defaultdict
from itertools import combinations

from electrical import calc
from electrical.bill import load_bill, robot, tools
from electrical.boards import load_boards, value
from electrical.netlist import Wire, Wiring, WiringError, copper, load_rig, load_wiring, neighbors, reach, split, stays

SETUP = "leg"
HOTTEST = 105.0                     # °C, a wire at the most its fuse lets through for minutes. Silicone stands 180
DROP = 0.05                         # share of the supply voltage that may get lost on the way to a drive
SUPPLY_TOP = 60.0                   # V, the supply turned all the way up
LEGS = {"rl": "a hind leg with three X4", "fl": "a front leg with an X6 in its knee"}
RESISTOR_LEG = 40                   # mm. A wire this short is the resistor's own leg in a sleeve: it needs no fuse
# Wires that carry 48 V before START, where nothing in the box ends a touch with 24 V, and their second insulation.
SECOND_SKIN = {101: "tube from its gland to F1", 106: "tube over the whole length"}
# A, what these sources give at most, or what comes back to their minus. Estimated from the 150 % of the 24 V adapter,
# the 140 % of the 5 V converter and the 50 mA of the board's 3.3 V for sensors. The outputs of the stop relay are
# behind fuse F4.
SHORT_CIRCUIT = {"PS2.+": 3.75, "PS2.-": 3.75, "U4.+Vout": 4.2, "U4.-Vout": 4.2, "IO.3V3_CUR": 0.05, "KS.S11": 3.75,
                 "KS.S21": 3.75, "PS1.-": calc.SUPPLY_LIMIT}

# Resistance of what the current passes besides wire, in ohm (estimated: datasheets give values of this size)
PASSING = {"fuse": 0.006, "contactor": 0.0025, "current_sensor": 0.0012, "clamp": 0.0017, "bar": 0.0005,
           "connector": 0.0006,
           "strip": 0.001}

# Lead of the controller board -> its name in robot.yaml, and the terminals it must meet
LEADS = {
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
WIRES = defaultdict(lambda: 1, contactor=2, relay4=2, strip=2, resistor=2, bridge=2, lamp=2, connector=3)

# Terminals that stay empty, with the reason
EMPTY = {
    **{f"IO.{t}": "for the robot" for t in (
        "CAN1_H", "CAN1_L", "CAN1_0V", "CAN2_H", "CAN2_L", "CAN2_0V", "SERVO_EN", "0V_EN", "LIGHT_5V", "0V_LIGHT",
        "NECK_1", "NECK_2", "NECK_3", "TAIL_1", "TAIL_2", "TAIL_3", "BACK_1", "BACK_2", "BACK_3", "0V_SPARE")},
    **{f"IO.{t}": "0 V between two signals" for t in ("0V_VBUS", "0V_HB")},
    "IO.0V_T": "the thermistors have their 0 V at XD4", "IO.CAN0_0V": "the shield of the CAN cable ends at XD4",
    "X3.2": "V+ of the CAN connector: the drives do not need it",
    "X3.3": "GND of the CAN connector: the drives have it on their power plug",
    "P24.1": "the shield ends at the box", "P24.2": "not used", "P24.3": "not used",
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
            count[end] += 1
        if x.color not in w.data["colors"]:
            out.append(f"wire {x.id}: color {x.color} is not explained")
        if x.awg not in calc.GAUGES and x.awg != 28:
            out.append(f"wire {x.id}: {x.awg} AWG is not in calc.py")
        if x.cable and x.cable not in w.cables:
            out.append(f"wire {x.id}: cable {x.cable} does not exist")
    if out:
        return out
    mated = {end for pair in w.mates(SETUP) for end in pair}
    out += [f"{device} is in no wire and in no socket" for device in w.devices if device not in w.devices_of(SETUP)]
    for device in w.devices_of(SETUP):
        kind = w.devices[device]["kind"]
        for t in w.terminals(device):
            end = f"{device}.{t}"
            if count[end] > WIRES[kind]:
                out.append(f"{end} has {count[end]} wires, it takes {WIRES[kind]}")
            if count[end] == 0 and end not in mated and end not in EMPTY and kind not in ("bar", "drive"):
                out.append(f"{end} has no wire")
    for a, b in w.data["mates"][SETUP].items():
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
    return load_boards()["TR-E-101"].module_pins(lead)


def check_pins(w: Wiring) -> list[str]:
    """Every signal reaches the Teensy pin that robot.yaml gives it, and the right terminal at the other end."""
    out = []
    pins = calc.ROBOT["controller"]["pins"]
    for lead, (name, partners) in LEADS.items():
        found = teensy_pins(lead)
        if found != {str(pins[name])}:
            out.append(f"IO.{lead} ends at Teensy pin {sorted(found)}, robot.yaml has {name} on pin {pins[name]}")
        joined = reach(copper(w, SETUP), f"IO.{lead}") - {f"IO.{lead}"}
        if joined != partners:
            out.append(f"IO.{lead} is joined with {sorted(joined)}, not with {sorted(partners)}")
    for line in range(3):
        for end in ("H", "L"):
            if teensy_pins(f"CAN{line}_{end}") != {str(pins[f"can{line}_{x}"]) for x in ("tx", "rx")}:
                out.append(f"IO.CAN{line}_{end} ends at Teensy pins {sorted(teensy_pins(f'CAN{line}_{end}'))}")
    unused = {n for n in pins if n.startswith(("can", "imu"))}      # no terminal of its own, or the robot's
    for name in set(pins) - {n for n, _ in LEADS.values()} - unused:
        out.append(f"robot.yaml has a pin {name} that no wire of the leg uses")
    return out


def check_voltages(w: Wiring) -> list[str]:
    """No wire brings a terminal of the controller more than it stands: 24 V for a minute (electrical/pcb/README.md)."""
    out = []
    sources = {"PS1.+": SUPPLY_TOP, "PS2.+": 25.2, "U4.+Vout": 5.5, "FAN1.PWM": 5.5, "IO.3V3_CUR": 3.3}
    closed = copper(w, SETUP, inside=("link", "fuse", "no", "nc", "quick", "slow", "diode"))
    through = {s: reach(closed, s) for s in sources}
    for lead in LEADS:
        volts = max([v for s, v in sources.items() if f"IO.{lead}" in through[s]], default=0.0)
        if volts > 25.2:
            out.append(f"{volts} V can reach IO.{lead}, which stands 24 V")
    for supply in ("U1.VCC", "U5.DVDD", "U5.AVDD"):         # modules whose outputs go to the Teensy
        if supply not in through["IO.3V3_CUR"]:
            out.append(f"{supply} is not fed with 3.3 V, so its outputs may be too high for the Teensy")
    ratio = calc.ROBOT["controller"]["bus_voltage_divider"]
    if SUPPLY_TOP / ratio > 3.3:
        out.append(f"{SUPPLY_TOP} V at the bus give {SUPPLY_TOP / ratio:.2f} V at the Teensy")
    if "PS1.+" in reach(copper(w, SETUP, inside=("link", "fuse", "no", "diode")), "IO.VBUS"):
        out.append("IO.VBUS is joined with the bus without a resistor")
    return out


def check_second_skin(w: Wiring) -> list[str]:
    """Only these wires carry 48 V while K1 is open, and no terminal of theirs belongs to a device with 24 V."""
    live = reach(copper(w, SETUP, inside=("link", "fuse", "diode", "resistor")), "PS1.+")
    found = {x.id for x in w.of(SETUP) if x.start in live or x.end in live}
    return [f"wires {sorted(found)} carry 48 V before START, {sorted(SECOND_SKIN)} have a second skin"] \
        if found != set(SECOND_SKIN) else []


# --- current ---------------------------------------------------------------------------------------------------------

def fault_currents(w: Wiring) -> dict[int, float]:
    """The largest steady current in each wire when something behind it is a dead short, in A.

    The widest path from a source: fuses, resistors and the source itself limit it. Every load counts as shorted, and
    the frame as touched by a 48 V wire. The path ends at the star point.
    """
    loads = {"drive": ("VCC", "GND"), "contactor": ("A1", "A2"), "relay4": ("A1", "A2"), "stop_relay": ("A1", "A2"),
             "dcdc": ("+Vin", "-Vin"), "capacitor": ("+", "-"), "fan": ("+", "-"), "board_io": ("5V", "0V"),
             "board_sup": ("24V", "0V"), "amplifier": ("DVDD", "DGND", "AVDD", "AGND"), "bridge": ("+", "-"),
             "clamp": ("OUT+", "OUT-"), "lamp": ("X1", "X2"), "voltmeter": ("+", "-")}
    edges: dict[str, list[tuple[str, float]]] = defaultdict(list)

    def join(a: str, b: str, amps: float) -> None:
        edges[a].append((b, amps))
        edges[b].append((a, amps))
    for a, b in [(x.start, x.end) for x in w.of(SETUP)] + w.mates(SETUP):
        join(a, b, 1e9)
    for device in w.devices_of(SETUP):
        d = w.devices[device]
        for a, b, what in w.inside(device):
            if what == "fuse":
                join(a, b, calc.blow_current(d["amps"]))
            elif what == "resistor":
                join(a, b, SUPPLY_TOP / d["ohms"])
            elif what not in ("coil", "reverse"):
                join(a, b, 1e9)
        if d["kind"] in loads:
            ends = [f"{device}.{t}" for t in loads[d["kind"]]]
            for a, b in zip(ends[::2], ends[1::2]):
                join(a, b, 1e9)
    join("P17.VCC", "FRAME.stud", 1e9)
    sources = {"PS1.+": calc.SUPPLY_LIMIT, **SHORT_CIRCUIT}
    beyond_fuse = {"PS1.+": 1e9}                            # behind F1 the fuse alone must do: supplies differ
    widest: dict[str, float] = {}
    todo = [(1e9 if s in beyond_fuse else amps, s) for s, amps in sources.items()]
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
    for x in w.of(SETUP):
        # into the star point flows what comes from the other end
        ends = [e for e in (x.start, x.end) if split(e)[0] != "XD0"]
        amps = min(widest.get(e, 0) for e in ends)
        out[x.id] = calc.SUPPLY_LIMIT if amps >= 1e9 else amps      # before F1 the supply's own limit protects
    return out


def check_fuses(w: Wiring) -> list[str]:
    """No wire gets too hot: not in normal use, and not with a short behind it at the most the fuse lets pass."""
    out, worst = [], fault_currents(w)
    for x in w.of(SETUP):
        if x.awg not in calc.GAUGES or (x.mm and x.mm <= RESISTOR_LEG):
            continue
        rise = calc.temperature_rise(x.awg, x.amps / calc.BUNDLED)
        if rise > calc.MAX_RISE:
            out.append(f"wire {x.id} gets {rise:.0f} K warmer than the air at {x.amps} A")
        hot = calc.AMBIENT + calc.temperature_rise(x.awg, worst[x.id] / calc.BUNDLED)
        if hot > HOTTEST:
            out.append(f"wire {x.id}, {x.awg} AWG, may carry {worst[x.id]:.1f} A and reach {hot:.0f} °C")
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


def resistance(w: Wiring, start: str, end: str) -> float:
    """Ohm from terminal to terminal with every contact closed."""
    wires = {frozenset((x.start, x.end)): x for x in w.of(SETUP)}
    way = path(copper(w, SETUP, inside=("link", "fuse", "no", "diode")), start, end)
    total = 0.0
    for a, b in zip(way, way[1:]):
        x = wires.get(frozenset((a, b)))
        kind = w.devices[split(a)[0]]["kind"]
        if x:
            total += calc.GAUGES[x.awg].resistance * w.length(x) / 1000
        else:
            total += PASSING[kind if split(a)[0] == split(b)[0] else "connector"]
    return total


def drops(w: Wiring, leg: str = "rl") -> list[tuple[str, float, float]]:
    """Drive, ohm there and back, volts lost while all three drives of this leg work at their limits."""
    amps, out = calc.leg_power(leg) / calc.SUPPLY_VOLTAGE, []
    for device in w.devices_of(SETUP):
        if w.devices[device]["kind"] == "drive":
            ohm = resistance(w, "PS1.+", f"{device}.VCC") + resistance(w, "PS1.-", f"{device}.GND")
            out.append((device, ohm, ohm * amps))
    return out


def check_drop(w: Wiring) -> list[str]:
    return [f"{device} loses {volts:.1f} V in {text}" for leg, text in LEGS.items()
            for device, _, volts in drops(w, leg) if volts > DROP * calc.SUPPLY_VOLTAGE]


def check_legs(w: Wiring) -> list[str]:
    """The box carries both kinds of leg."""
    fuses = {f"fuse {f}": w.devices[f]["amps"] for f in ("F1", "F2")}
    common = {"the supply": calc.SUPPLY_LIMIT, **fuses, "the contactors": calc.CONTACTOR_AMPS}
    knee = next(d for d in w.devices_of(SETUP) if w.devices[d].get("slot", "").endswith("flexion"))
    way = {end for a, b in (("JP.1", f"{knee}.VCC"), ("JN.1", f"{knee}.GND")) for end in path(copper(w, SETUP), a, b)}
    own = {"its plug": calc.PLUG_AMPS,
           **{f"wire {x.id}": calc.ampacity(x.awg) for x in w.of(SETUP) if x.start in way and x.end in way}}
    out = []
    for leg, text in LEGS.items():
        amps, one = calc.leg_power(leg) / calc.SUPPLY_VOLTAGE, calc.knee_power(leg) / calc.SUPPLY_VOLTAGE
        out += [f"{text} takes {amps:.1f} A, {part} stands {most:g} A" for part, most in common.items() if amps > most]
        out += [f"the knee of {text} takes {one:.1f} A, {part} stands {most:.1f} A" for part, most in own.items()
                if one > most]
        if calc.leg_regeneration(leg) > calc.clamp_power():
            out.append(f"{text} gives back {calc.leg_regeneration(leg):.0f} W, the clamp burns "
                       f"{calc.clamp_power():.0f} W")
    return out


# --- grounds, CAN, colors, places ------------------------------------------------------------------------------------

def check_ground(w: Wiring) -> list[str]:
    """One broken wire cuts no board off its 0 V. The frame is joined with 0 V at one place only."""
    out, must = [], {"XD3.F", "XD4.F", "SUP.0V", "IO.0V"}
    for x in w.of(SETUP):
        left = reach(copper(w, SETUP, without=[x.id]), "XD0.F")
        out += [f"if wire {x.id} breaks, {end} loses its 0 V" for end in must - left]
    links = [x.id for x in w.of(SETUP) if "FRAME.stud" in reach(copper(w, SETUP), "XD0.F")
             and "FRAME.stud" not in reach(copper(w, SETUP, without=[x.id]), "XD0.F")]
    if len(links) != 2:                                     # frame to earth stud, earth stud to star point
        out.append(f"the frame meets 0 V over {links}, there must be one way, a chain of two wires")
    return out


def can_chain(w: Wiring, line: str) -> list[str]:
    """The devices along one CAN wire, from the box to the last resistor. Raises an error if it branches or if it
    reaches a terminal of the other wire."""
    start = f"IO.CAN0_{line}"
    joined = neighbors([(x.start, x.end) for x in w.of(SETUP)] + w.mates(SETUP))
    way, before = [start], None
    while True:
        onward = sorted(e for e in joined[way[-1]] if e != before and w.devices[split(e)[0]]["kind"] != "drive")
        if not onward:
            return [split(e)[0] for e in way]
        if split(onward[0])[1] in {"H", "L", "CANH", "CANL"} - {line, f"CAN{line}"}:
            raise WiringError(f"CAN {line} ends up on {onward[0]}")
        if len(onward) > 1:
            raise WiringError(f"CAN {line} branches at {way[-1]}: {onward}")
        before = way[-1]
        way.append(onward[0])


def check_can(w: Wiring) -> list[str]:
    try:
        high, low = can_chain(w, "H"), can_chain(w, "L")
    except WiringError as e:
        return [str(e)]
    out = [f"CAN high goes {high}, CAN low goes {low}"] if high != low else []
    end = w.devices[high[-1]]
    if end["kind"] != "resistor" or end["ohms"] != 120:
        out.append(f"the CAN line does not end in 120 ohm but at {high[-1]}")
    drives = {d for d in w.devices_of(SETUP) if w.devices[d]["kind"] == "drive"}
    reached = {b for a, b in w.data["mates"][SETUP].items() if a in high and w.devices[b]["kind"] == "drive"}
    if drives != reached:
        out.append(f"the CAN line misses {sorted(drives - reached)}")
    for slot in calc.ROBOT["profiles"][SETUP]["slots"]:
        if not any(w.devices[d].get("slot") == f"{SETUP}.{slot['name']}" for d in drives):
            out.append(f"no drive for the slot {slot['name']} of robot.yaml")
    return out


def loose(w: Wiring) -> list[Wire]:
    """The wires that you cut from a roll: no cores of bought cables, no legs of resistors."""
    bought = {c for c, v in w.cables.items() if v["bill"] != "WIRE-SILICONE"}
    return [x for x in w.of(SETUP) if x.cable not in bought and not (x.mm and x.mm <= RESISTOR_LEG)]


def expected_colors(w: Wiring) -> dict[int, str]:
    """The color that each loose wire must have by the table `colors` in wiring.yaml."""
    fixed, still = copper(w, SETUP), copper(w, SETUP, inside=("link", "nc"))
    zero = reach(fixed, "XD0.F")
    nets = {
        "red": reach(copper(w, SETUP, inside=("link", "fuse", "no", "diode", "resistor", "brake")), "PS1.+") - zero,
        "orange": reach(fixed, "U4.+Vout"),
        "white": reach(fixed, "IO.3V3_CUR"),
        "brown": reach(still, "KS.S11") | reach(still, "K3.14"),
        "grey": reach(still, "KS.S21") | reach(still, "K3.24"),
        "yellow": reach(copper(w, SETUP, inside=("link", "fuse", "no", "nc", "quick", "slow")), "PS2.+")
        | reach(still, "S2.4") | reach(still, "SUP.K3+") | {"H1.X2", "H2.X2"},
        "blue": {"K2.A2"},
    }
    nets["red"] -= {"IO.VBUS", "SUP.VBUS", "SUP.VSUP", "R6.2", "R7.2", "R8.2"}      # thin, behind 100 kohm
    out = {}
    for x in loose(w):
        ends, sides = {x.start, x.end}, {split(x.start)[0], split(x.end)[0]}
        if "PE" in sides:
            out[x.id] = "green-yellow"
        elif any(split(e)[1] in ("CANH", "CANL") for e in ends):
            out[x.id] = "white" if split(x.end)[1] in ("CANH",) else "blue"
        elif ends <= zero:                                  # the minus of the 24 V side is blue up to its block
            out[x.id] = "blue" if "XD3" in sides and not sides & {"XD0", "SUP"} else "black"
        else:
            out[x.id] = next((color for color, net in nets.items() if ends & net), "green")
    return out


def check_colors(w: Wiring) -> list[str]:
    """The color of a wire says what it carries. Bought cables keep the colors of their cores."""
    return [f"wire {i} is {w.wires[i].color}, but should be {color}" for i, color in expected_colors(w).items()
            if w.wires[i].color != color]


def check_places(w: Wiring) -> list[str]:
    """Everything fits on the plate without touching, and what clips onto a rail sits on one."""
    out = []
    width, height = w.data["plate"]
    px, py, pw, ph = w.data["power_plate"]
    boxes = {d: w.box(d) for d, v in w.devices.items() if v["place"] in ("plate", "power_plate")}
    if None in boxes.values():
        return [f"{d} has no place" for d, b in boxes.items() if b is None]
    for d, (x, y, a, b) in boxes.items():
        v = w.devices[d]
        if x < 0 or y < 0 or x + a > width or y + b > height:
            out.append(f"{d} sticks out of the mounting plate")
        inside = x >= px and y >= py and x + a <= px + pw and y + b <= py + ph
        if inside != (v["place"] == "power_plate"):
            out.append(f"{d} is {'on' if inside else 'not on'} the power plate")
        clips = v["kind"] in ("contactor", "relay4", "stop_relay", "fuse", "strip", "dcdc") \
            or str(v["bill"]).startswith("PTFIX")
        if clips and not any(rx <= x and x + a <= rx + long and abs(y + b / 2 - ry) <= 2
                             for rx, ry, long in w.data["rails"]):
            out.append(f"{d} does not sit on a rail")
    for (one, (x0, y0, a0, b0)), (two, (x1, y1, a1, b1)) in combinations(boxes.items(), 2):
        if min(x0 + a0, x1 + a1) > max(x0, x1) and min(y0 + b0, y1 + b1) > max(y0, y1):
            out.append(f"{one} and {two} overlap")
    return out


def bodies(w: Wiring) -> dict[str, list[tuple[float, float]]]:
    """Every part in the closed box as a block: from left to right, from top to bottom, from the plate to the door. In
    mm, counted from the upper left corner of the mounting plate."""
    room, (width, height) = w.data["room"], w.data["plate"]
    wide, high, _ = w.data["box"]
    left, top = (width - wide) / 2, (height - high) / 2     # the plate sits in the middle of the back wall
    out = {d: [(b[0], b[0] + b[2]), (b[1], b[1] + b[3]), (0, room["parts"].get(d, room["other"]))]
           for d, v in w.devices.items() if v["place"] in ("plate", "power_plate") and (b := w.box(d))}
    for h in w.data["holes"]:
        if h["wall"] == "bottom":                           # only the heads of the wood screws of the feet
            continue
        (a, b), r = h["at"], h.get("square", h["size"]) / 2 + 5
        deep = room["holes"][h["letter"]]
        across, along = (a - r, a + r), (b - r, b + r)
        out[f"hole {h['letter']}"] = {"left": [(left, left + deep), across, along],
                                      "right": [(width - left - deep, width - left), across, along],
                                      "top": [across, (top, top + deep), along],
                                      "door": [across, along, (room["door"] - deep, room["door"])]}[h["wall"]]
    return out


def check_room(w: Wiring) -> list[str]:
    """The door closes: nothing in a wall or in the door touches a part on the plate."""
    out, blocks = [], bodies(w)
    letters = [h["letter"] for h in w.data["holes"]]
    if len(letters) != len(set(letters)) or letters != sorted(letters):
        out.append(f"the letters of the holes {letters} are not in order")
    for (one, a), (two, b) in combinations(blocks.items(), 2):
        if ("hole" in one or "hole" in two) and all(min(p[1], q[1]) > max(p[0], q[0]) for p, q in zip(a, b)):
            out.append(f"{one} and {two} touch in the closed box")
    out += [f"{name} reaches the closed door" for name, block in blocks.items()
            if block[2][1] > w.data["room"]["door"]]
    leaving = {str(h["for"]) for h in w.data["holes"]}
    for x in w.of(SETUP):
        ends = [split(e)[0] for e in (x.start, x.end)]
        places = [w.devices[d]["place"] for d in ends]
        if "outside" in places and set(places) & {"plate", "power_plate"} and (x.cable or str(x.id)) not in leaving:
            out.append(f"wire {x.id} leaves the box, but there is no hole for it")
        out += [f"{d} sits in a wall, but there is no hole for it" for d, place in zip(ends, places)
                if place in ("wall", "top") and d not in leaving]
    return sorted(set(out))


# --- the bill --------------------------------------------------------------------------------------------------------

ROLLS = {(14, "red"): "WIRE-14AWG-RED", (14, "black"): "WIRE-14AWG-BLACK",
         (14, "green-yellow"): "WIRE-14AWG-GREEN-YELLOW", (16, "red"): "WIRE-16AWG-SET",
         (16, "black"): "WIRE-16AWG-SET", (18, "yellow"): "WIRE-18AWG-YELLOW", 20: "WIRE-20AWG-SET",
         24: "WIRE-24AWG-SET"}
SPLICES = 4                         # lever connectors that are in no list of wires: two each for the leads of R2 and H3


def wire_needed(wires: list[Wire], w: Wiring) -> dict[tuple[int, str], float]:
    """Metres by gauge and color."""
    out: dict[tuple[int, str], float] = defaultdict(float)
    for x in wires:
        out[x.awg, x.color] += w.length(x) / 1000
    return dict(out)


def parts_needed(w: Wiring) -> Counter:
    """Bought parts by ID, as the wiring needs them."""
    need: Counter = Counter()
    for d in w.devices_of(SETUP):
        v = w.devices[d]
        if v["bill"]:
            need[v["bill"]] += len(w.terminals(d)) if v["kind"] == "strip" else 1
        need["FUSE-HOLDER-ST4"] += v["kind"] == "fuse"
        need["FINDER-94.04"] += v["kind"] == "relay4"
        need["XT30-CAP"] += v["kind"] == "drive"
    for c, v in w.cables.items():
        for one in v["bill"] if isinstance(v["bill"], list) else [v["bill"]]:
            need[one] += bool(one) and one not in ("WIRE-SILICONE", "M12-SOCKET-5F", "M12-LEAD-2M")
    need["ODRIVE-REGEN-CLAMP"] = 1                          # the clamp comes with its resistor
    need["TEENSY-4.1"] = 1
    need["WAGO-221-415"] += SPLICES
    return +need


def check_bill(w: Wiring) -> list[str]:
    out, bill = [], {line.id: line for line in load_bill()}
    for part, n in parts_needed(w).items():
        if part not in bill or bill[part].quantity < n:
            out.append(f"needs {n} × {part}, the bill has {bill[part].quantity if part in bill else 0}")
    # wire: enough for a builder who has only the leg, and for one whose rolls have already fed the rig
    rig, kept = load_rig(), stays(w)
    whole = wire_needed(loose(w), w)
    fresh = wire_needed([x for x in loose(w) if x.id not in kept], w)
    before = wire_needed([x for x in rig.wires.values() if x.cable in ("", "C01") and not 0 < x.mm <= RESISTOR_LEG],
                         rig)
    for (awg, color), metres in whole.items():
        part = ROLLS.get((awg, color)) or ROLLS.get(awg)
        if part not in bill:
            out.append(f"no roll for {awg} AWG {color}")
            continue
        line = bill[part]
        after = fresh.get((awg, color), 0) + (before.get((awg, color), 0) if line.rig else 0)
        for need, who in ((metres, "the leg alone"), (after, "the rig and the leg")):
            if need > line.quantity * line.metres:
                out.append(f"{who} needs {need:.1f} m of {part} in {color}, the bill has "
                           f"{line.quantity * line.metres:.1f} m")
    out += [f"{line.id}: the rig has it, but the bill takes none from there" for line in bill.values()
            if line.shared and not line.rig]
    for name, lines in {"tools": tools(), "robot": robot()}.items():
        for line in lines:
            missing = {"id", "quantity", "text", "need", "maker", "part_number", "price", "source", "date"} - set(line)
            if missing:
                out.append(f"bill, {name}, {line.get('id')}: {sorted(missing)} missing")
    out += [f"bill: {i} is not a good ID" for i in [*bill, *(line["id"] for line in [*tools(), *robot()])]
            if not re.fullmatch(r"[A-Z0-9][A-Za-z0-9.%×µ-]*", str(i))]
    return out


def check_tests(w: Wiring) -> list[str]:
    """What tests.yaml tells the builder to expect is what the wiring gives."""
    from electrical import plan
    return [f"test {r.row['id']}, {r.start} to {r.end}: {r.value:.4g} {r.unit}, the table says {r.row[r.unit]}"
            for r in [*plan.readings(w, SETUP), *plan.voltages(w, SETUP)] if not r.good]


CHECKS = {
    "terminals and wires exist, nothing is left over": check_terminals,
    "the two boards: layout makes the circuit, terminals agree": check_boards,
    "values agree between the files, clamp below trip below 55 V": check_numbers,
    "every signal reaches its Teensy pin in robot.yaml": check_pins,
    "no terminal of the controller gets more than it stands": check_voltages,
    "before START only the wires with a second skin carry 48 V": check_second_skin,
    "wires stay cool, fuses protect them": check_fuses,
    "voltage drop to every drive": check_drop,
    "supply, fuses, contactors, plugs and clamp carry a leg with an X6 too": check_legs,
    "0 V: no single break cuts a board off, frame joined once": check_ground,
    "CAN: one chain, 120 ohm at both ends, all drives": check_can,
    "colors say what a wire carries": check_colors,
    "everything fits on the plate": check_places,
    "the door closes, every cable has its hole": check_room,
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
    for device, ohm, volts in drops(w):
        print(f"       {device}: {1000 * ohm:.0f} mohm there and back, {volts:.1f} V lost in the hardest use")
    if "--fast" not in sys.argv:
        from electrical import simulate, stop_model
        for setting in stop_model.DELAY:
            results = stop_model.study(setting, ("first stop button", "second stop button"))
            wrong = [f"{r.failure.text}: {p}" for r in results for p in stop_model.problems(r, setting)]
            bad += len(wrong)
            print(f"{'FAIL' if wrong else 'ok  '} {setting}, delay {stop_model.DELAY[setting]:g} s: {len(results)} "
                  "trials, no single failure keeps a stop button from cutting the power")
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
