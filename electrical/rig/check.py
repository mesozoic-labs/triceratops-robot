# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks the wiring, the parts list and the tests of the motor rig.

    python -m electrical.rig.check          everything (about 30 seconds)
    python -m electrical.rig.check --fast   without the failures and the swapped wires (about 3 seconds)

Every check returns a list of problems. An empty list means that it passed.
"""

from __future__ import annotations

import copy
import re
import sys
from collections import Counter, defaultdict
from collections.abc import Iterator
from itertools import combinations

import yaml

from electrical import calc
from electrical.netlist import Wire, copper, load_wiring, reach, split
from electrical.rig import failures, meter, orders, sizing, solve
from electrical.rig.machine import LEADS_AWAY, Failure, Machine
from electrical.rig.net import HERE, SETUP, Rig, load_rig

HOTTEST = 105.0                     # °C, a wire at the most its fuse lets through for minutes. PVC stands 105
DROP = 0.05                         # share of the supply voltage that may get lost on the way to the motor and back
SUPPLY_TOP = 60.0                   # V, the supply turned all the way up
SUPPLY_MOST = 15.0                  # A, its current limit turned all the way up
LEG = 40                            # mm. A wire this short is a resistor's own leg: it needs no fuse and no reel
GAP = 1.5                           # mm that two devices keep on the plate

# How many wires a terminal takes, and the copper that finds room in it (mm²): makers' figures, or what fits in the hole
WIRES = defaultdict(lambda: (1, 2.6), contactor=(2, 5.0), strip=(2, 5.0), relay_module=(2, 1.3),
                    teensy_adapter=(2, 1.3))

# Pins of the Teensy that the rig uses in another way than the leg, with the reason
PINS = {"can0_tx": "U3.TX", "can0_rx": "U3.RX", "stop_request_n": "KR.1A-NO", "contactor_feedback_n": "KR.2A-NC",
        "contactor_permit": "KR.IN3", "bus_voltage": "WV.1", "bus_current": "XD4.F", "thermistor_1": "RT1.1",
        "thermistor_2": "RT2.1", "thermistor_3": "RT3.1", "thermistor_4": "TA.3V3a", "loadcell_cs": "U5.CS",
        "loadcell_mosi": "U5.MOSI", "loadcell_miso": "U5.MISO", "loadcell_sck": "U5.SCLK", "loadcell_drdy_n": "U5.DRDY"}
UNUSED = {"supervisor_heartbeat", "fan_pwm", "status_red", "status_green"}          # nothing is connected
ROBOT_ONLY = ("can1", "can2", "imu")

# Broken wires that no test shows, because nothing changes (README.md names them)
SILENT = {114, 116, 475}

# Two wires that may change places at one device
SAME = {
    "the two ends of a fuse, a resistor or a contact": (
        (101, 106), (117, 118), (778, 779), (780, 781), (201, 720), (302, 303), (722, 723), (727, 728), (730, 731),
        (309, 310), (753, 754), (756, 757), (431, 764), (766, 767), (815, 816), (817, 818), (819, 820), (461, 462),
        (463, 464), (465, 466)),
    "found when somebody touches a thermistor": (
        (461, 463), (461, 465), (463, 465), (811, 812), (811, 813), (812, 813), (815, 817), (815, 819), (817, 819)),
    "found when somebody presses the load cell": ((471, 472), (473, 474)),
    "the plugs fit only one way": ((425, 831),),
}


# --- the data itself -------------------------------------------------------------------------------------------------

def check_terminals(w: Rig) -> list[str]:
    out = []
    count: dict[str, list[Wire]] = defaultdict(list)
    for x in w.wires.values():
        for end in (x.start, x.end):
            device, terminal = split(end)
            if device not in w.devices or terminal not in w.terminals(device):
                out.append(f"wire {x.id}: {end} does not exist")
            count[end].append(x)
        if not x.cable and x.color not in w.data["colors"]:
            out.append(f"wire {x.id}: color {x.color} is not explained")
        if x.awg not in calc.GAUGES and x.awg != 28:
            out.append(f"wire {x.id}: {x.awg} AWG is not in calc.py")
        if x.cable and x.cable not in w.cables:
            out.append(f"wire {x.id}: cable {x.cable} does not exist")
    if out:
        return out
    mated = {end for pair in w.mates(SETUP) for end in pair}
    for d, v in w.devices.items():
        many, room = WIRES[v["kind"]]
        for end in (f"{d}.{t}" for t in w.terminals(d)):
            some = count[end]
            if len(some) > many:
                out.append(f"{end} has {len(some)} wires, it takes {many}")
            area = sum(calc.GAUGES[x.awg].area for x in some if x.awg in calc.GAUGES)
            if area > (3.4 if end.endswith(".F") else room):
                out.append(f"{end}: {area:.1f} mm² of copper, there is room for {room}")
            if not some and end not in mated and v["kind"] not in ("bar", "strip", "contactor", "relay_module",
                                                                   "teensy_adapter"):
                out.append(f"{end} has no wire")
    steps = Counter(i for s in w.data["steps"] for i in s["wires"])
    out += [f"wire {i} is in {steps[i]} steps, it must be in one" for i in sorted(set(steps) | set(w.wires))
            if steps[i] != 1 or i not in w.wires]
    return out


def check_leg(w: Rig) -> list[str]:
    """A number below 700 means the same wire here and in the leg's box."""
    other, out = load_wiring(), []
    for x in w.wires.values():
        if x.id >= 700:
            if x.id in other.wires:
                out.append(f"wire {x.id}: the leg's list uses this number too")
            continue
        y = other.wires.get(x.id)
        if y is None or {y.start, y.end} != {x.start, x.end}:
            there = f"from {y.start} to {y.end}" if y else "missing"
            out.append(f"wire {x.id} goes from {x.start} to {x.end}, in electrical/wiring.yaml it is {there}. "
                       "Give it the leg's number, or one from 700 up")
    return out


# --- the Teensy ------------------------------------------------------------------------------------------------------

def check_pins(w: Rig) -> list[str]:
    """Every signal reaches the Teensy pin that robot.yaml gives it."""
    out, pins = [], calc.ROBOT["controller"]["pins"]
    for name, end in PINS.items():
        if end not in w.net(f"TA.{pins[name]}"):
            out.append(f"{name} is on pin {pins[name]}, which is not joined with {end}")
    known = set(PINS) | UNUSED
    out += [f"robot.yaml has a pin {n} that this check does not know" for n in pins
            if n not in known and not n.startswith(ROBOT_ONLY)]
    used = {str(pins[n]) for n in PINS}
    for x in w.wires.values():
        for device, t in (split(x.start), split(x.end)):
            if device == "TA" and t.isdigit() and t not in used:
                out.append(f"wire {x.id} ends at pin {t}, which has no job on the rig in robot.yaml")
    ratio = 1 + w.devices["R6"]["ohms"] / w.devices["R14"]["ohms"]
    wanted = calc.ROBOT["controller"]["bus_voltage_divider"]
    if abs(ratio / wanted - 1) > 0.0005:
        out.append(f"R6 and R14 divide by {ratio:.4f}, robot.yaml says {wanted}")
    return out


def states(w: Rig) -> Iterator[tuple[str, Machine]]:
    """Every state of a healthy rig, one after the other."""
    m = Machine(w=w)
    yield "24 V and USB on", m
    for name, action, _ in failures.DAY[1:]:
        yield name, action(m)
    yield "armed", m.start().arm()
    yield "supply turned up to 60 V while the motor works", m.breaks(Failure(supply=SUPPLY_TOP))
    yield "USB pulled", Machine(Failure(off=("USB",)), w)
    yield "24 V missing", Machine(Failure(off=("PS2",)), w).switch(True)


def check_states(w: Rig) -> list[str]:
    """The healthy rig does what it should, and nothing over 3.3 V reaches the Teensy."""
    out = []
    want = {"24 V and USB on": 0, "START without permit": 0, "permit": 0, "START": 0, "permit taken back": 0,
            "permit and START again": 0, "OUTPUT on": 48, "emergency stop": 0, "release it": 0, "armed": 48,
            "supply turned up to 60 V while the motor works": 0, "USB pulled": 0, "24 V missing": 0}
    for name, m in states(w):
        out += [f"{name}: {what}" for what in m.too_much()]
        if abs(m.motor - want[name]) > 1.0:
            out.append(f"{name}: {m.motor:.1f} V at the motor, not {want[name]}")
    armed = Machine(w=w).select().start().switch(True).arm()
    if not (armed.mode == "ACTIVE" and armed.answers and armed.sensors == ((0.5, 0.5, 0.5, 1.0), 0)):
        out.append(f"with everything on the board sees {armed.mode}, motor answers: {armed.answers}, {armed.sensors}")
    return out


# --- current ---------------------------------------------------------------------------------------------------------

def fault_currents(w: Rig) -> dict[int, float]:
    """The largest steady current in each wire with a dead short behind it, in A: the widest path from any source.
    Fuses, resistors and the source limit it. Every load counts as shorted."""
    edges: dict[str, list[tuple[str, float]]] = defaultdict(list)

    def join(a: str, b: str, amps: float) -> None:
        edges[a].append((b, amps))
        edges[b].append((a, amps))
    for x in w.of(SETUP):
        join(x.start, x.end, 1e9)
    for a, b in w.mates(SETUP):
        join(a, b, 1e9)
    for d, v in w.devices.items():
        for a, b, what in w.inside(d):
            if what == "fuse":
                join(a, b, calc.blow_current(v["amps"]))
            elif what == "resistor":
                join(a, b, SUPPLY_TOP / v["ohms"])
            elif what != "reverse":
                join(a, b, 1e9)
    for a, b in (("M1.VCC", "M1.GND"), ("KR.V+", "KR.GND"), ("H3.+", "H3.-"), ("U3.5V", "U3.GND"),
                 ("U5.DVDD", "U5.DGND"), ("U5.AVDD", "U5.AGND"), ("P11.VCC", "FRAME.stud")):
        join(a, b, 1e9)
    widest: dict[str, float] = {}
    todo = [(1e9, "PS1.+"), (solve.ADAPTER_LIMIT, "PS2.+"), (0.5, "TA.3V3a"), (0.5, "TA.VIN"),
            (SUPPLY_MOST, "PS1.-"), (solve.ADAPTER_LIMIT, "PS2.-")]
    while todo:
        todo.sort()
        amps, end = todo.pop()
        if widest.get(end, 0) >= amps:
            continue
        widest[end] = amps
        if split(end)[0] != "XD0":                      # the star point: here every way ends
            todo += [(min(amps, most), other) for other, most in edges[end] if widest.get(other, 0) < min(amps, most)]
    out = {}
    for x in w.of(SETUP):
        amps = min(widest.get(e, 0) for e in (x.start, x.end) if split(e)[0] != "XD0")
        out[x.id] = min(amps, SUPPLY_MOST)              # before F1 the supply's own limit protects
    return out


def check_fuses(w: Rig) -> list[str]:
    """No wire gets too hot: not in use, and not with a short behind it at the most its fuse lets pass."""
    out, worst = [], fault_currents(w)
    for x in w.of(SETUP):
        if x.awg not in calc.GAUGES or x.mm and x.mm <= LEG:
            continue
        rise = calc.temperature_rise(x.awg, x.amps / calc.BUNDLED)
        if rise > calc.MAX_RISE:
            out.append(f"wire {x.id} gets {rise:.0f} K warmer than the air at {x.amps} A")
        hot = calc.AMBIENT + calc.temperature_rise(x.awg, worst[x.id] / calc.BUNDLED)
        if hot > HOTTEST:
            out.append(f"wire {x.id}, {x.awg} AWG, may carry {worst[x.id]:.1f} A and reach {hot:.0f} °C")
    lost = sizing.loop(w) * sizing.LIMIT
    if lost > DROP * sizing.SUPPLY:
        out.append(f"{lost:.1f} V get lost on the way to the motor and back")
    return out


def check_limits(w: Rig) -> list[str]:
    """The sizes hold: voltages in the right order, fuses that carry the load, supplies that are big enough."""
    out = []
    drives = calc.ROBOT["drives"].values()
    most = min(d["max_voltage"] for d in drives)
    top = sizing.SUPPLY + calc.CLAMP_ON[1]
    if not sizing.SUPPLY < top < sizing.OVP < calc.BUS["trip"] <= most:
        out.append(f"not in order: supply {sizing.SUPPLY}, clamp {top}, its own limit {sizing.OVP}, "
                   f"trip {calc.BUS['trip']}, motors {most} V")
    holding = [watts / sizing.SUPPLY for text, watts in sizing.loads() if "disc" not in text]
    if max(holding) > 0.7 * sizing.LIMIT:
        out.append(f"the locked-arm tests take {max(holding):.1f} A of {sizing.LIMIT} A")
    if w.devices["F1"]["amps"] < sizing.LIMIT:
        out.append("F1 is smaller than the supply's current limit")
    coil = sum(sizing.amps_24().values())
    if coil > 0.6 * w.devices["F4"]["amps"]:
        out.append(f"F4 carries {coil:.2f} A all the time")
    if sum(sizing.BOARD_AMPS.values()) > 0.9 * sizing.USB_LIMIT:
        out.append(f"the board's side takes {sum(sizing.BOARD_AMPS.values()):.2f} A from USB")
    if sizing.permit_level() < 1.15 * 2.5:
        out.append(f"the permit brings only {sizing.permit_level():.2f} V to the relay module, it needs 2.5 V")
    if sizing.broken_ground_level(sizing.SUPPLY) > 0.5:
        out.append("without wire 406 the relay module may take the bus voltage for a permit")
    late = max(ns for _, _, ns in sizing.can_ringing())
    if late > 0.5e9 / calc.ROBOT["control"]["can_bitrate"]:
        out.append(f"echoes on the CAN line last {late:.0f} ns")
    rows = {"braking": sizing.first_tries(sizing.braked), "stop": sizing.first_tries(sizing.stopped)}
    out += [f"at the first {text} a dead clamp shows only at {high:.1f} V" for text, (_, high) in rows.items()
            if high > most - 0.5]
    if rows["braking"][0] <= sizing.SUPPLY + sizing.ABOVE_REST:
        out.append("at the first braking a dead clamp may never show")
    return out


# --- grounds, CAN, colors, places ------------------------------------------------------------------------------------

def check_ground(w: Rig) -> list[str]:
    """0 V and earth meet at one place. No single broken wire cuts the Teensy off its 0 V."""
    out = []
    links = [x.id for x in w.wires.values() if "FRAME.stud" not in reach(copper(w, SETUP, without=[x.id]), "XD0.F")]
    if links != [104, 105]:
        out.append(f"the frame meets 0 V over {links}, there must be one way, wires 104 and 105")
    for x in w.wires.values():
        if x.id != 406 and "TA.GND1" not in reach(copper(w, SETUP, without=[x.id]), "XD4.F"):
            out.append(f"if wire {x.id} breaks, the Teensy loses its 0 V")
    return out


def check_can(w: Rig) -> list[str]:
    out = []
    for a, b in (("U3.H", "M1.CANH"), ("U3.L", "M1.CANL")):
        if b not in w.net(a):
            out.append(f"{a} does not reach {b}")
    if w.net("U3.H") & w.net("U3.L"):
        out.append("CAN high and CAN low are joined")
    ohm, = solve.Network(w, (), solve.passive(w)).ohms([("U3.H", "U3.L")])
    if abs(ohm - 60) > 1:
        out.append(f"{ohm:.0f} ohm between CAN high and CAN low, not 60")
    if w.devices["M1"]["slot"] != "bench.dut":
        out.append("the motor is not in the slot bench.dut of robot.yaml")
    slots = {s["name"]: s for s in calc.ROBOT["profiles"]["bench"]["slots"]}
    if not slots["dut"]["required"] or any(s["required"] for n, s in slots.items() if n != "dut"):
        out.append("the profile `bench` in robot.yaml asks for more than one motor")
    return out


def expected_color(w: Rig, x: Wire) -> str:
    """What the wire's net says about its color."""
    near = {split(x.start)[0], split(x.end)[0]}
    nets = w.net(x.start)
    live = reach(copper(w, SETUP, inside=("link", "fuse", "no", "diode")), "PS1.+") | {"R2.2", "U2.BR2"}
    if near & {"PE", "FRAME"}:
        return "green-yellow"
    if "XD0.F" in nets:
        return "blue" if "XD0" not in near and (near & {"XD3"} or "KR.GND" in (x.start, x.end)) else "black"
    if x.start in live:
        return "red"
    if x.id in (725, 726):                              # from the coil back to 24 V minus
        return "blue"
    if "U3.L" in nets:
        return "blue"
    if "TA.3V3a" in nets or "TA.3V3b" in nets or "U3.H" in nets:
        return "white"
    return "green" if any(split(e)[0] == "TA" for e in nets) else "yellow"


def check_colors(w: Rig) -> list[str]:
    """The color of a wire says what it carries. Bought cables keep the colors of their cores."""
    return [f"wire {x.id} is {x.color}, its net says {expected_color(w, x)}" for x in w.wires.values()
            if (not x.cable or x.cable == "C01") and x.color != expected_color(w, x)]


def check_places(w: Rig) -> list[str]:
    """Everything fits on the plate, nothing touches, and what clips onto a rail sits on one."""
    out = []
    width, height = w.data["plate"]
    boxes = {d: w.box(d) for d, v in w.devices.items() if v["place"] == "plate"}
    for d, (x, y, a, b) in boxes.items():
        if x < 0 or y < 0 or x + a > width or y + b > height:
            out.append(f"{d} sticks out of the mounting plate")
        v = w.devices[d]
        clips = v["kind"] in ("contactor", "relay_module", "fuse", "strip") or str(v["bill"]).startswith("PTFIX")
        if clips and not any(rx <= x and x + a <= rx + long and abs(y + b / 2 - ry) < 8
                             for rx, ry, long in w.data["rails"]):
            out.append(f"{d} does not sit on a rail")
    for (one, (x0, y0, a0, b0)), (two, (x1, y1, a1, b1)) in combinations(boxes.items(), 2):
        if min(x0 + a0, x1 + a1) + GAP > max(x0, x1) and min(y0 + b0, y1 + b1) + GAP > max(y0, y1):
            out.append(f"{one} and {two} stand too close")
    holes = {h["letter"] for h in w.data["holes"]}
    if len(holes) != len(w.data["holes"]):
        out.append("two holes have the same letter")
    for hole in w.data["holes"]:                        # what sits in the door must find room behind the closed door
        if hole["wall"] == "door":
            hx, hy, r = *hole["at"], hole["size"] / 2 + 5
            out += [f"{d} stands behind hole {hole['letter']} of the door" for d, (x, y, a, b) in boxes.items()
                    if x - r < hx < x + a + r and y - r < hy < y + b + r]
    cables = {str(h["for"]) for h in w.data["holes"]}
    for x in w.wires.values():
        places = {w.devices[split(e)[0]]["place"] for e in (x.start, x.end)}
        if "outside" in places and places & {"plate", "door"} and (x.cable or str(x.id)) not in cables:
            out.append(f"wire {x.id} leaves the box, but there is no hole for it")
    return out


# --- the bill --------------------------------------------------------------------------------------------------------

def bill() -> dict[str, list[dict]]:
    return yaml.safe_load((HERE / "bill.yaml").read_text())


def wire_needed(w: Rig) -> dict[tuple[int, str], float]:
    """Metres of loose wire by gauge and color. Bought cables and the legs of resistors are not counted."""
    out: dict[tuple[int, str], float] = defaultdict(float)
    for x in w.of(SETUP):
        if x.cable in ("", "C01") and not (x.mm and x.mm <= LEG):
            out[x.awg, x.color] += w.length(x) / 1000
    return dict(out)


def parts_needed(w: Rig) -> Counter:
    need: Counter = Counter()
    for d, v in w.devices.items():
        if v["bill"]:
            need[v["bill"]] += len(w.terminals(d)) if v["kind"] == "strip" else 1
        if v["kind"] == "fuse":
            need["FUSE-HOLDER-ST4"] += 1
    need["ODRIVE-REGEN-CLAMP"] = 1                      # the clamp comes with its resistor
    need["TEENSY-4.1"] = 1
    for c, v in w.cables.items():
        for one in meter.many(v["bill"]):
            if one:
                need[one] += 1
    return need


def check_bill(w: Rig) -> list[str]:
    out, lines = [], {}
    for line in bill()["electrics"]:
        missing = {"id", "quantity", "text", "where", "need", "maker", "part_number", "low", "price", "high", "basis",
                   "date", "source", "again", "note"} - set(line)
        if missing:
            out.append(f"bill, {line.get('id')}: {sorted(missing)} missing")
            continue
        if line["id"] in lines:
            out.append(f"bill: {line['id']} stands there twice")
        lines[line["id"]] = line
        if not re.fullmatch(r"[A-Z0-9][A-Za-z0-9.%×µ-]*", line["id"]):
            out.append(f"bill: {line['id']} is not a good ID")
        if not line["low"] <= line["price"] <= line["high"]:
            out.append(f"bill, {line['id']}: low, price and high are not in order")
        if line["basis"] not in ("read", "records", "estimated"):
            out.append(f"bill, {line['id']}: basis {line['basis']}")
        if line["basis"] != "estimated" and not line["source"].startswith("https://"):
            out.append(f"bill, {line['id']}: a price that was read needs its source")
        if line["again"] not in ("", "leg", "robot"):
            out.append(f"bill, {line['id']}: again {line['again']}")
    for part, n in parts_needed(w).items():
        have = lines.get(part, {}).get("quantity", 0)
        if have < n:
            out.append(f"the rig needs {n} × {part}, the bill has {have}")
    for (awg, color), metres in wire_needed(w).items():
        line = lines.get(f"WIRE-{awg}AWG-{color.upper()}") or lines.get(f"WIRE-{awg}AWG-SET")
        have = line["metres"] * line["quantity"] if line else 0
        if have < 1.15 * metres:
            out.append(f"the rig needs {metres:.1f} m of {awg} AWG {color}, the bill has {have} m")
    stop = max(x.mm for x in w.wires.values() if x.cable == "C03") / 1000
    if lines["CABLE-4X0.75"]["metres"] < stop:
        out.append("the stop cable is longer than what the bill has")
    return out


def total(which: str = "price", again: str | None = None) -> float:
    return sum(x["quantity"] * x[which] for x in bill()["electrics"] if again is None or x["again"] == again)


# --- tests and failures ----------------------------------------------------------------------------------------------

def check_tests(w: Rig) -> list[str]:
    """What the test tables promise is what the wiring gives."""
    ids = [r["id"] for kind in ("cold", "live") for b in meter.tests()[kind] for r in b["rows"]]
    out = [f"test {i} exists twice" for i, n in Counter(ids).items() if n > 1]
    out += [f"test {i} is out of order" for i, n in zip([i for i in ids if i[0] == "T"], range(1, 999)) if i != f"T{n}"]
    out += [f"test {i} is out of order" for i, n in zip([i for i in ids if i[0] == "V"], range(1, 999)) if i != f"V{n}"]
    for r in [*meter.cold(w), *meter.live(w)]:
        if not r.good:
            out.append(f"test {r.row['id']}, {r.start} to {r.end}: {r.value:.4g} {r.unit}, "
                       f"the table says {r.row[r.unit]}")
    return out


def mistakes() -> dict[str, list[dict]]:
    return yaml.safe_load((HERE / "mistakes.yaml").read_text())


def turned(w: Rig) -> dict[str, str]:
    """Where each pin of the Teensy lands if the board sits the wrong way round in its adapter."""
    top, bottom = ([str(t) for t in w.devices["TA"][side]] for side in ("top", "bottom"))
    return {**dict(zip(top, reversed(bottom))), **dict(zip(bottom, reversed(top)))}


def shifted(w: Rig, by: int) -> dict[str, str]:
    """Where each pin of the Teensy lands if the board sits one hole too far along its adapter."""
    rows = ([str(t) for t in w.devices["TA"][side]] for side in ("top", "bottom"))
    return {pin: row[i + by] for row in rows for i, pin in enumerate(row) if 0 <= i + by < len(row)}


def check_mistakes(w: Rig) -> list[str]:
    """Every wrong plug is found by the tests that mistakes.yaml names, every wrong order ends as it says."""
    out, rows = [], {r["id"]: r for kind in ("cold", "live") for b in meter.tests()[kind] for r in b["rows"]}
    for one in mistakes()["wires"] + mistakes()["orders"]:
        out += [f"{one['id']}: there is no test {t}" for t in one["found"] if t not in rows]
        used = set()
        for (a, side_a), (b, side_b) in one.get("swap", ()):
            ends = [getattr(w.wires[i], {"from": "start", "to": "end"}[side]) for i, side in ((a, side_a), (b, side_b))]
            wrong = swapped(w, (a, side_a), (b, side_b), *ends)
            bad = {r.row["id"] for r in (*meter.cold(wrong), *meter.live(wrong)) if not r.good}
            used |= bad
            if not bad & set(one["found"]):
                out.append(f"{one['id']}: with {a} and {b} swapped none of {one['found']} is wrong, only {sorted(bad)}")
        if one.get("swap"):
            out += [f"{one['id']}: test {t} shows none of these mistakes" for t in one["found"] if t not in used]
        if "acts" in one:
            m = Machine(w=w)
            for act in one["acts"]:
                meter.ACTS[act](m)
            if m.power != one["power"]:
                out.append(f"{one['id']}: the motor has {m.motor:.0f} V")
        if one.get("teensy") == "turned":
            out += [f"{one['id']}: {pin} lands on terminal {there}, which has a wire"
                    for pin, there in turned(w).items() if not pin.isdigit() and w.at(f"TA.{there}")]
        if one.get("teensy") == "shifted":              # V12 or V13 must be wrong: 5 V or 3.3 V of the board meets 0 V
            out += [f"{one['id']}: no supply pin meets 0 V, moved by {by}" for by in (1, -1)
                    if not any(f"TA.{there}" in w.net("XD0.F") for pin, there in shifted(w, by).items()
                               if pin in ("VIN", "3V3a", "3V3b"))]
    return out


def check_orders(w: Rig) -> list[str]:
    """Whatever somebody does, and in whatever order: no power without START, permit and a released red button."""
    return [f"{what}: {', '.join(way)}" for what, way in orders.walk(w, enough=1)[1].items()]


def check_failures(w: Rig) -> list[str]:
    """No single failure keeps the emergency stop from taking the power, except the ones that the chapter names. A
    contact that the test of the day cannot see is in the monthly list. What could kill the Teensy shows without it."""
    out = [p for r in failures.results() for p in failures.problems(r)]
    monthly, day = {one["id"] for one in meter.tests()["monthly"]}, {name for name, _, _ in failures.DAY}
    contacts = [r for r in failures.results() if r.failure.group == "contact" and r.found and r.found not in day]
    out += [f"{r.failure.text}: only {r.found} finds it, and it is not in the monthly list" for r in contacts
            if not monthly & set(r.found.split(", "))]
    silent = {i for r in failures.results() if not r.found for i in r.failure.cut}
    out += [f"wire {i} may break and nobody notices" for i in sorted(silent - SILENT)]
    out += [f"{r.failure.text}: no test shows it, and the table does not say what else does" for r in failures.results()
            if not r.found and not r.failure.shown and r.failure.group in ("contact", "part")]
    out += [f"{r.failure.text}: may kill the Teensy, and no test without power shows it" for r in failures.results()
            if any(amps > LEADS_AWAY for _, amps in r.harm.values()) and all(x.good for x in meter.cold(w, r.failure))]
    return out


def swapped(w: Rig, a: tuple[int, str], b: tuple[int, str], end_a: str, end_b: str) -> Rig:
    """The rig with two wire ends mixed up at one device."""
    data = copy.deepcopy(w.data)
    for group in data["wires"].values():
        for x in group:
            for (number, side), end in ((a, end_b), (b, end_a)):
                if x["id"] == number:
                    x[side] = end
    return Rig(data)


def check_swaps(w: Rig) -> list[str]:
    """Any two wires that change places at one device are found, without power or at the test of the day."""
    ends = [((x.id, side), end) for x in w.wires.values() for side, end in (("from", x.start), ("to", x.end))]
    fine = {frozenset(pair) for some in SAME.values() for pair in some}
    out = []
    for (a, end_a), (b, end_b) in combinations(ends, 2):
        if a[0] == b[0] or split(end_a)[0] != split(end_b)[0] or end_b in w.net(end_a) or {a[0], b[0]} in fine:
            continue
        wrong = swapped(w, a, b, end_a, end_b)
        if all(r.good for r in meter.cold(wrong)) and failures.day(Failure(), wrong) == failures.healthy_day():
            out.append(f"wires {a[0]} and {b[0]} may be mixed up at {split(end_a)[0]} and no test shows it")
    return out


FAST = {
    "every terminal exists and has room, every wire is in one step": check_terminals,
    "wires below 700 are the leg's": check_leg,
    "every signal is on its pin in robot.yaml": check_pins,
    "the healthy rig works, nothing over 3.3 V at the Teensy": check_states,
    "wires stay cool, fuses protect them": check_fuses,
    "supply, fuses, clamp and levels fit together": check_limits,
    "0 V and earth meet once": check_ground,
    "CAN: 60 ohm, one motor": check_can,
    "colors say what a wire carries": check_colors,
    "everything fits on the plate and through the walls": check_places,
    "the bill has every part and enough wire": check_bill,
    "the test tables show what the wiring gives": check_tests,
    "wrong plugs and wrong orders end as mistakes.yaml says": check_mistakes,
}
SLOW = {
    "no order of switching brings power by itself": check_orders,
    "the emergency stop works with every single failure": check_failures,
    "swapped wires are found": check_swaps,
}


def main() -> int:
    w, bad = load_rig(), 0
    for text, function in (FAST if "--fast" in sys.argv else {**FAST, **SLOW}).items():
        found = function(w)
        bad += len(found)
        print(f"{'FAIL' if found else 'ok  '} {text}")
        for line in found:
            print("       " + line)
    print(f"       {len(w.wires)} wires, {len(w.devices)} devices, "
          f"${total('low'):,.0f} to ${total('high'):,.0f}, likely ${total():,.0f}")
    print(f"\n{bad} problems" if bad else "\nno problems")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
