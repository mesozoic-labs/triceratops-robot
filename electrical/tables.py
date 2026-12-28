# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The tables of the documents, made from wiring.yaml, boards.yaml, tests.yaml, bill.yaml, calc.py and the files in
robot/ and rig/. generate.py puts them in.
"""

from __future__ import annotations

import textwrap
from collections.abc import Callable, Iterable, Sequence

import yaml

from electrical import bill, calc
from electrical.boards import load_boards
from electrical.check import SECOND_SKIN, drops
from electrical.netlist import Wire, Wiring, at_home, copper, load_rig, load_wiring, reach, split, stays
from electrical.plan import many, tests
from robot.definition import ROOT

BOARDS = ("IO", "SUP")
# How the end of a wire is prepared, by kind of device. What is not listed gets a ferrule
ENDS = {"resistor": "solder", "current_sensor": "solder", "connector": "solder", "fan": "splice",
        "thermal": "blade receptacle 6.3 mm", "bridge": "blade receptacle 6.3 mm", "capacitor": "ring lug M5",
        "source48": "to fit the supply", "source24": "own cable", "usb_isolator": "plug", "computer": "plug",
        "amplifier": "socket", "thermistor": "own lead", "load_cell": "own cable"}
LUGS = {"PE": "ring lug M6", "DOOR": "ring lug M6", "FRAME": "ring lug M6"}
LEVER = "bare, 11 mm"
# How each kind of device in the box is held
FIX = {"contactor": "clips onto the rail, upright", "relay4": "in its socket `FINDER-94.04`, which clips onto the rail",
       "stop_relay": "clips onto the rail", "dcdc": "clips onto the rail", "fuse": "its holder clips onto the rail",
       "strip": "clips onto the rail", "bar": "clips onto the rail", "clamp": "two or four screws M4 × 20",
       "capacitor": "in its ring clamp `CAP-CLAMP`, two screws M4 × 12", "current_sensor": "two standoffs M3",
       "board_io": "eight nylon standoffs M3, one board with SUP", "board_sup": "one board with IO",
       "amplifier": "standoffs M3 or foam tape", "usb_isolator": "standoffs M3 or foam tape",
       "thermal": "under one screw of R2, its cap flat on TR-E-103", "bridge": "screw M5, flat on TR-E-103",
       "resistor": "screws M3, flat on TR-E-103",
       "fan": "in the holes E, four screws M4 × 50, 15 mm away from the wall"}


def table(head: Sequence[str], rows: Iterable[Sequence[str]]) -> str:
    lines = [head, ["---"] * len(head), *rows]
    return "\n".join("| " + " | ".join(str(c).replace("|", "\\|") for c in line) + " |" for line in lines)


def numbers(ids: Iterable[int]) -> str:
    """101, 102, 103 becomes 101 to 103."""
    out: list[list[int]] = []
    for i in sorted(ids):
        if out and i == out[-1][1] + 1:
            out[-1][1] = i
        else:
            out.append([i, i])
    return ", ".join(str(a) if a == b else f"{a}, {b}" if b == a + 1 else f"{a} to {b}" for a, b in out)


def point(end: str) -> str:
    device, terminal = split(end)
    if device == "U101":
        return f"Teensy socket: {terminal if not terminal.isdigit() else 'pin ' + terminal}"
    boards = load_boards().values()
    for b in boards:
        if end in b.test_points:
            return f"test point {end} ({b.test_points[end]})"
    if device.startswith("U20"):
        return f"{device}: {'pin ' if terminal.isdigit() else ''}{terminal}"
    return f"{device}: {terminal}"


def ohm(text: str) -> str:
    return text.replace("kohm", "kΩ").replace("ohm", "Ω")


def dollars(v: float) -> str:
    return f"${v:,.2f}"


def amount(v: float, unit: str) -> str:
    if unit == "ohm" and v >= 1e6:
        return f"{v / 1e6:g} MΩ"
    if unit == "ohm" and v >= 1000:
        return f"{v / 1000:g} kΩ"
    return f"{v:g} {'Ω' if unit == 'ohm' else 'V'}"


def limits(row: dict) -> str:
    unit = "ohm" if "ohm" in row else "volt"
    low, high = row[unit]
    if high is None:
        return f"OL or above {amount(low, unit)}"
    if low <= 0:
        return f"below {amount(high, unit)}"
    a, b = amount(low, unit), amount(high, unit)
    return f"{a.split()[0]} to {b}" if a.split()[1] == b.split()[1] else f"{a} to {b}"


# --- wires -----------------------------------------------------------------------------------------------------------

def ending(w: Wiring, x: Wire, end: str) -> str:
    """How this end is prepared, or nothing for a plain ferrule."""
    device, terminal = split(end)
    v = w.devices[device]
    if terminal == "USB":
        return "plug"
    if device in LUGS:
        return LUGS[device]
    if x.cable == "C25" and v["kind"] != "amplifier":
        return "its own pin"
    if device in BOARDS:
        return ""
    if str(v["bill"]).startswith("WAGO"):
        return LEVER
    if str(v["bill"]).startswith("M12"):
        return "molded" if "LEAD" in v["bill"] else "own wire"
    if v["kind"] == "contactor" and x.awg == 20:
        return "ferrule 1 mm², the bare end folded double"
    return ENDS.get(v["kind"], "")


def company(w: Wiring, x: Wire, end: str) -> str:
    """Says so if a terminal inside the box takes a second wire."""
    others = [y.id for y in w.of("leg") if y.id != x.id and end in (y.start, y.end)]
    kind = w.devices[split(end)[0]]["kind"]
    return f"{point(end)} also takes {others[0]}" if others and kind in ("contactor", "lamp", "relay4") else ""


def leg_of(w: Wiring, x: Wire) -> str:
    """The resistor whose own leg this short wire is."""
    device = split(x.end)[0]
    return device if x.mm and x.mm <= 40 and w.devices[device]["place"] == "inline" else ""


def kind_of(w: Wiring, x: Wire) -> str:
    """What to take: a loose wire, a core of a cable, or the leg of a resistor."""
    if own := leg_of(w, x):
        return f"leg of {own}"
    if x.awg == 28:
        return "USB cable"
    if x.cable == "C25":
        return "jumper wire C25"
    loose = not x.cable or str(w.cables[x.cable]["bill"]).startswith("WIRE")
    return f"{x.awg} AWG {x.color}" if loose else f"{x.cable}, {x.color}"


def step_table(w: Wiring, step: dict) -> str:
    same, rows = stays(w), []
    for i in step["wires"]:
        x = w.wires[i]
        own = leg_of(w, x)
        notes = list(dict.fromkeys(f"{split(end)[0]}: {text}" for end in (x.start, x.end)
                                   if (text := ending(w, x, end)) and not own))
        notes += [text for end in (x.start, x.end) if (text := company(w, x, end))]
        if own and not x.start.startswith("P"):
            notes = ["tube over the bare leg"]
        if i in SECOND_SKIN:
            notes.insert(0, f"**{SECOND_SKIN[i]}**")
        if i in same:
            notes.insert(0, "**stays**" if same[i] == i else f"**stays**, was {same[i]}")
        rows.append([i, point(x.start), point(x.end), kind_of(w, x) + ("" if own else f", {w.length(x)} mm"),
                     "; ".join(notes)])
    return table(["Wire", "From", "To", "What to cut", "Ends and notes"], rows)


def doubles_table(w: Wiring) -> str:
    """Wires that no measurement misses, because something else joins their two ends as well."""
    rows = []
    for x in w.of("leg"):
        others = copper(w, "leg", without=[x.id], inside=("link", "fuse"))
        if x.end in reach(others, x.start):
            rows.append([x.id, point(x.start), point(x.end), kind_of(w, x)])
    return table(["Wire", "From", "To", "Type"], rows)


def from_old_hole(w: Wiring, h: dict) -> tuple[str, str]:
    """How far a new hole is from the nearest one that the rig's box has in the same wall: along the mounting plate,
    and in front of it. Such a distance is easier to mark than one from the edge of the plate."""
    old = [o for o in w.data["holes"] if o["wall"] == h["wall"] and not o.get("new")]
    if not old:
        return "", ""
    (a, b), near = h["at"], min(old, key=lambda o: (abs(o["at"][0] - h["at"][0]), abs(o["at"][1] - h["at"][1])))
    along, before = a - near["at"][0], b - near["at"][1]
    ways = ("to the right of", "to the left of") if h["wall"] == "top" else ("below", "above")
    name = f"hole {near['letter']}"
    return (f": {abs(along)} mm {ways[along < 0]} {name}" if along else f", as {name}",
            f": {abs(before)} mm {'more' if before > 0 else 'less'} than {name}" if before else f", as {name}")


def holes_table(w: Wiring, new: bool) -> str:
    """The holes in the walls and in the door: the new ones, or those that the rig's box has already."""
    rows = []
    for h in w.data["holes"]:
        if bool(h.get("new")) != new:
            continue
        (a, b), left, up = h["at"], "from the left edge", "below the upper edge"
        along = {"top": f"{a} mm {left}", "door": f"{a} mm {left}, {b} mm {up}",
                 "bottom": f"{a} mm from the left outer wall of the box"}.get(h["wall"], f"{a} mm {up}")
        before = {"door": "", "bottom": f"{', '.join(map(str, h.get('row', [])))} mm behind the door"}
        near = from_old_hole(w, h) if new else ("", "")
        wall = {"top": "upper wall", "bottom": "lower wall", "door": "door"}.get(h["wall"], f"{h['wall']} wall")
        size = f"{h['size']:g} mm"
        if "square" in h or "row" in h:
            size = f"{4 if 'square' in h else len(h['row'])} × {size}"
        text = f"{h['text']}, {h['square']:g} mm apart, around this point" if "square" in h else h["text"]
        rows.append([h["letter"], text, f"{wall}, {size}", along + near[0],
                     before.get(h["wall"], f"{b} mm") + near[1]])
    return table(["Hole", "For", "Where, how large", "Along the mounting plate", "In front of the plate"], rows)


def devices_table(w: Wiring) -> str:
    """What is inside the box, by the names of the pictures, and what becomes of the rig's parts."""
    rig, rows = load_rig(), []
    holes = {h["for"]: f"in hole {h['letter']}" + (", in the door" if h["wall"] == "door" else "")
             for h in w.data["holes"]}
    for d, v in w.devices.items():
        if v["place"] not in ("plate", "power_plate", "wall", "top", "door") or d == "DOOR":
            continue
        fix = "lies in the lead, 100 mm outside of hole F" if d == "X1" else \
            "foam tape" if str(v["bill"]).startswith("WAGO") else FIX.get(v["kind"]) or holes[d]
        if d == "PE":
            fix = holes[d]
        if d == "R2":
            fix = "the screws that it had on the rig, flat on TR-E-103"
        there, part = rig.devices.get(d), v["bill"] or "TR-E-101-102"
        if there is None:
            old = "new"
        elif there["bill"] != v["bill"]:
            old = f"holder stays, new fuse of {v['amps']} A"
        elif (there["place"], there.get("box", [])[:2]) != (v["place"], v.get("box", [])[:2]):
            old = "moves"
        else:
            old = "stays"
        holder = " in `FUSE-HOLDER-ST4`" if v["kind"] == "fuse" else ""
        rows.append([f"**{d}**", v["name"], f"`{part}`{holder}", fix, old])
    return table(["In the pictures", "What it is", "In the parts list", "How it is held", "On the rig"], rows)


def cables_table(w: Wiring) -> str:
    return table(["Cable", "What it is", "Made from"], [[c, d["name"], d["text"]] for c, d in w.cables.items()])


def colors_table(w: Wiring) -> str:
    return table(["Color", "Meaning"], w.data["colors"].items())


# --- from the rig's box to the leg's ---------------------------------------------------------------------------------

def rig_wires_table(w: Wiring) -> str:
    """Which wires of the rig the leg uses again, by their numbers there, and what happens to them while the plate is
    out of the box."""
    groups: dict[tuple[str, str], list[int]] = {
        ("on the plate, between parts that stay", "Leave them"): [],
        ("on the plate, to a part that gets another place", "Leave both ends on. They move with the part"): [],
        ("from the plate to a wall, to the door or out of the box", "Pull out the end on the plate, no more"): [],
        ("in the walls and outside", "Leave them"): []}
    still, moving, leaving, beside = groups.values()
    for i, there in stays(w).items():
        ends = [split(e)[0] for e in (w.wires[i].start, w.wires[i].end)]
        on_plate = [w.devices[d]["place"] in ("plate", "power_plate", "inline") for d in ends]
        (beside if not any(on_plate) else leaving if not all(on_plate) else
         still if all(at_home(w, d) for d in ends) else moving).append(there)
    return table(["Where they run", "Wires, by their numbers on the rig", "What to do"],
                 [[where, numbers(some), do] for (where, do), some in groups.items()])


def rig_count(w: Wiring) -> str:
    return textwrap.fill(f"**{len(stays(w))} of the rig's {len(load_rig().wires)} wires stay.** They are in the "
                         "table. All others go out.", 118)


def rig_numbers_table(w: Wiring) -> str:
    """Wires of the rig that stay and get another number."""
    new = {there: w.wires[i] for i, there in stays(w).items() if i != there}
    return table(["Number on the rig", "New number", "From", "To"],
                 [[old, x.id, point(x.start), point(x.end)] for old, x in new.items()])


def rig_parts_table(w: Wiring) -> str:
    """What comes out of the box, and where it goes."""
    rig, rows = load_rig(), []
    words = {"power_plate": "onto the plate TR-E-103", "plate": "to its new place on the mounting plate"}
    for d, v in rig.devices.items():
        if v["place"] not in ("plate", "power_plate"):
            continue
        new = w.devices.get(d)
        if new is None:
            rows.append([f"**{d}**", v["name"], "the Teensy goes into the sockets of the board, the adapter into the "
                         "drawer" if v["kind"] == "teensy_adapter" else "into the drawer: the leg does not need it"])
        elif new["bill"] != v["bill"]:
            rows.append([f"**{d}**", v["name"], f"its holder stays, its fuse becomes one of {new['amps']} A"])
        elif (new["place"], new.get("box")) != (v["place"], v.get("box")):
            rows.append([f"**{d}**", v["name"], f"moves {words[new['place']]}"])
    return table(["Part", "What it is", "What to do"], sorted(rows, key=lambda r: ("drawer" in r[2], "holder" in r[2])))


# --- tests -----------------------------------------------------------------------------------------------------------

def test_table(rows: Sequence[dict]) -> str:
    out = []
    for r in rows:
        ends = r["text"].split(" and ", 1) if "text" in r else [point(r["from"]), ", ".join(map(point, many(r["to"])))]
        first, *second = ends
        if r.get("from", "").startswith("U101") and len(many(r["to"])) > 1:
            second = ["Teensy socket: " + ", ".join(split(t)[1] for t in many(r["to"]))]
        if do := r.get("do"):
            first = f"**{do.removesuffix('.')}.**<br>{first}"
        out.append([r["id"], first, *second, limits(r), r["look"]])
    return table(["Test", "One probe on", "Other probe on, one after the other", "Right", "If not, look at"], out)


# --- sizing ----------------------------------------------------------------------------------------------------------

def loads_table() -> str:
    rows = [[x.text, f"{x.watts:.0f} W", f"{x.amps(48):.1f} A", f"{x.amps(42):.1f} A",
             "as long as you like" if x.seconds is None else f"{x.seconds:g} s"]
            for x in calc.loads().values()]
    return table(["Load", "Power from the bus", "At 48 V", "At 42 V", "Lasts"], rows)


def gauges_table(w: Wiring) -> str:
    fuses = {14: "F1, F2: 15 A", 16: "F2: 15 A", 18: "F4: 3 A", 20: "F4: 3 A",
             24: "F4: 3 A, or a resistor at the source"}
    rows = []
    for awg in sorted({x.awg for x in w.of("leg")} & set(fuses)):
        g = calc.GAUGES[awg]
        amps = calc.blow_current(15 if "15 A" in fuses[awg] else 3)
        warm = calc.AMBIENT + calc.temperature_rise(awg, amps / calc.BUNDLED)
        rows.append([f"{awg} AWG", f"{g.area:g} mm²", f"{1000 * g.resistance:.1f} mΩ/m", f"{calc.ampacity(awg):.0f} A",
                     fuses[awg], f"{warm:.0f} °C"])
    return table(["Wire", "Copper", "Resistance", f"Steady current for {calc.MAX_RISE:g} K rise, bundled",
                  "Protected by", "Temperature with 135 % of the fuse's rating"], rows)


def drops_table(w: Wiring) -> str:
    rows = [[f"{w.devices[d]['name']} ({d})", f"{1000 * ohm:.0f} mΩ", f"{volts:.1f} V", f"{more:.1f} V"]
            for (d, ohm, volts), (_, _, more) in zip(drops(w), drops(w, "fl"))]
    return table(["Drive", "Supply to drive and back", "Lost in the hardest use", "With an X6 in the knee"], rows)


def leg_x6_table(w: Wiring) -> str:
    """Whether the box carries a leg with an X6 in its knee as well."""
    from electrical.check import DROP
    legs = ("rl", "fl")

    def both(some: Callable[[str], str]) -> list[str]:
        return [some(leg) for leg in legs]

    def power(watts: float) -> str:
        return f"{watts:.0f} W, {watts / calc.SUPPLY_VOLTAGE:.1f} A"
    knee = [x.awg for x in w.of("leg") if x.end == "P19.VCC"][0]
    fuses = sorted({w.devices[f]["amps"] for f in ("F1", "F2")})
    limit = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    hardest = (f"supply {calc.SUPPLY_LIMIT:g} A, fuses F1 and F2 {' and '.join(map(str, fuses))} A, "
               f"contactors {calc.CONTACTOR_AMPS:g} A, wires of 14 AWG {calc.ampacity(14):.0f} A")
    rows = [
        ["All three joints push with their torque limits and turn with 2 rad/s, for 10 s",
         *both(lambda leg: power(calc.leg_power(leg))), hardest],
        ["The same with the torques that they may hold on average (RMS)",
         *both(lambda leg: power(calc.leg_power(leg, "torque_rms"))), "the same"],
        ["So fast may all three turn at their torque limits before the supply holds the current at its limit",
         *both(lambda leg: f"{calc.leg_speed(leg, calc.SUPPLY_LIMIT):.0f} rpm"), f"{calc.SUPPLY_LIMIT:g} A"],
        ["The knee alone, at its torque limit and its speed limit at the same time",
         *both(lambda leg: power(calc.knee_power(leg))),
         f"its plug {calc.PLUG_AMPS:g} A, its wires of {knee} AWG {calc.ampacity(knee):.0f} A"],
        ["Voltage lost on the way to the knee", *both(lambda leg: f"{drops(w, leg)[-1][2]:.1f} V"),
         f"{DROP * calc.SUPPLY_VOLTAGE:.1f} V, {100 * DROP:.0f} % of the supply (our choice)"],
        ["All three brake as hard as they can, each at its highest speed",
         *both(lambda leg: f"{calc.leg_regeneration(leg):.0f} W"), f"the clamp burns {calc.clamp_power():.0f} W"],
        [f"The same with a broken clamp: the bus passes {limit:g} V after",
         *both(lambda leg: f"{1000 * calc.time_to_limit(calc.leg_regeneration(leg)):.1f} ms"),
         "nothing is fast enough. That is why the clamp gets a test every day"],
    ]
    return table(["Calculated", "Three X4", "Two X4, and an X6 in the knee", "What the box stands"], rows)


def levels_table() -> str:
    """What happens at which bus voltage."""
    bus, (low, _, high) = calc.BUS, calc.trip()
    limit = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    on = calc.CLAMP_ON[1]
    rows = [
        [f"{bus['min']:g} V", "Lowest voltage at which the firmware arms the drives", "`robot.yaml`"],
        [f"{bus['warn_low']:g} to {bus['full']:g} V", "Range of the robot's 12S battery", "`robot.yaml`"],
        [f"{calc.SUPPLY_VOLTAGE:g} V", "Setting of the supply PS1", "chosen"],
        [f"{calc.SUPPLY_VOLTAGE + on:.1f} V", f"The clamp brakes with the supply at {calc.SUPPLY_VOLTAGE:g} V",
         "maker, supply + 2.5 V at most"],
        [f"{bus['full'] + on:.1f} V", f"The clamp brakes with the supply at {bus['full']:g} V",
         "maker, supply + 2.5 V at most"],
        [f"{calc.SUPPLY_OVP:g} V", "The supply's own over-voltage protection", "setting"],
        [f"{low:.1f} to {high:.1f} V", "The comparators on TR-E-102 cut the power",
         "calculated from the parts' tolerances"],
        [f"{bus['trip']:g} V", "The Teensy withdraws its permit", "`robot.yaml`"],
        [f"{limit:g} V", "Limit of the drives. Never above it", "maker"],
    ]
    return table(["Bus voltage", "What happens", "Source"], rows)


def ratings_table(w: Wiring) -> str:
    bus, amps = calc.BUS, {d: w.devices[d]["amps"] for d in ("F1", "F2", "F4")}
    energy = 0.5 * calc.bus_capacitance() * calc.SUPPLY_VOLTAGE ** 2
    rows = [
        ["Supply", f"{bus['warn_low']:g} to {bus['full']:g} V DC, set to {calc.SUPPLY_VOLTAGE:g} V, "
                   f"limited to {calc.SUPPLY_LIMIT:g} A", "chosen"],
        ["Never above", f"{min(d['max_voltage'] for d in calc.ROBOT['drives'].values()):g} V at the drives",
         "maker of the drives"],
        ["Main fuse F1", f"{amps['F1']} A, for at least 60 V DC", "chosen"],
        ["Output to the leg", f"fuse F2, {amps['F2']} A, for at least 60 V DC", "chosen"],
        ["Plug on the drive, XT30(2+2)", f"{calc.PLUG_AMPS:g} A for as long as you like",
         "maker, from a search summary"],
        ["Contactors K1, K2", f"{calc.CONTACTOR_AMPS:g} A at 48 to 75 V DC, resistive load. Each has its three "
                              "contacts in series", "maker's catalog, from a search summary"],
        ["Regen clamp", f"takes {calc.clamp_power() / 1000:.1f} kW while it brakes, 50 W on average",
         "calculated, maker's resistor"],
        ["24 V side", f"{amps['F4']} A fuse, takes about {w.wires[203].amps:g} A", "estimated"],
        ["Energy in the capacitors", f"{energy:.1f} J at {calc.SUPPLY_VOLTAGE:g} V", "calculated"],
        ["Surroundings", "dry room, 10 to 35 °C. Not for outdoors", "chosen"],
    ]
    return table(["What", "Rating", "Source"], rows)


def pins_table(w: Wiring) -> str:
    """Every Teensy pin that the box uses."""
    from electrical.check import LEADS
    pins, rows = calc.ROBOT["controller"]["pins"], []
    for lead, (name, others) in LEADS.items():
        ends = {end for x in w.of("leg") for end in (x.start, x.end)
                if f"IO.{lead}" in (x.start, x.end)} - {f"IO.{lead}"}
        rows.append((pins[name], [pins[name], f"`{name}`", lead, ", ".join(point(e) for e in sorted(ends or others))]))
    for name in ("can0_tx", "can0_rx"):
        rows.append((pins[name], [pins[name], f"`{name}`", "CAN0_H, CAN0_L", "X3: 4, X3: 5"]))
    return table(["Teensy pin", "Name in `robot.yaml`", "Lead of TR-E-101", "Goes to"], [r for _, r in sorted(rows)])


def pins_free_table() -> str:
    """The pins at the edges of a Teensy 4.1 that robot.yaml does not use, with what PJRC's pin card gives them."""
    can = {16: "I²C 2 (clock), analog", 17: "I²C 2 (data), analog", 20: "serial 5 (send), analog",
           21: "serial 5 (receive), analog",
           28: "serial 7 (receive)", 29: "serial 7 (send)", 34: "serial 8 (receive)", 35: "serial 8 (send)",
           38: "analog", 39: "analog", 40: "analog", 41: "analog"}
    words = {"touch_scl": "touch sensors, clock", "touch_sda": "touch sensors, data", "light_1": "light 1",
             "light_2": "light 2", "servo_hold": "keeps the servo converter off"}
    wishes = expression()["data"]["teensy_pins"]
    plan = {n: words.get(name, name) for name, n in wishes.items()}
    free = [n for n in range(42) if n not in calc.ROBOT["controller"]["pins"].values()]
    return table(["Free Teensy pin", "Also usable as", "Expression plans it for"],
                 [[n, can.get(n, "input or output"), plan.get(n, "")] for n in free])


def stop_times_table(w: Wiring) -> str:
    """How long the power stays on after each demand when nothing is broken."""
    from electrical.stop_model import DELAY, DEMANDS, NOTHING, Chain

    def seconds(setting: str, armed: bool, demand: str) -> str:
        c = Chain(w, setting, NOTHING)
        c.run(0.3)
        c.start()
        if armed:
            c.arm()
        c.run(0.3)
        c.ask(demand, True)
        begin = c.time
        while c.powered and c.time < begin + 5:
            c.step()
        return "never" if c.powered else f"{c.time - begin:.2f} s"
    columns = (("stand", True), ("stand", False), ("robot", True), ("robot", False))
    rows = [[demand[0].upper() + demand[1:], *(seconds(setting, armed, demand) for setting, armed in columns)]
            for demand in DEMANDS]
    if any(r[1] != r[2] for r in rows):
        raise ValueError(f"on the stand it matters whether the drives work: {rows}")
    return table(["What asks for the stop", f"On the stand, relay at {DELAY['stand']:g} s",
                  f"On the robot, relay at {DELAY['robot']:g} s, drives working", "The same, drives without a command"],
                 [[r[0], r[1], r[3], r[4]] for r in rows])


def can_table() -> str:
    rows = [[n, *(f"{100 * x:.0f} %" for x in calc.can_load(n))] for n in (1, 2, 3, 4)]
    hz = calc.ROBOT["control"]["loop_hz"]
    return table(["Drives on one bus", f"Load at {hz:g} Hz, short frames", "Longest frames"], rows)


def heat_table() -> str:
    heat = calc.box_heat()
    return table(["Heat in the box", "W"], [[k, f"{v:.1f}"] for k, v in heat.items()]
                 + [["Sum", f"{sum(heat.values()):.0f}"]])


def robot_loads_table() -> str:
    rows = [[x.text, f"{x.watts:.0f} W", f"{x.amps(48):.0f} A", f"{x.amps(42):.0f} A"]
            for x in calc.robot_loads().values()]
    return table(["Load", "Power from the bus", "At 48 V", "At 42 V"], rows)


def expression() -> dict:
    return yaml.safe_load((ROOT / "robot/expression.yaml").read_text())


def robot_rails_table() -> str:
    """What head, tail, back and voice may draw, and what a stop does to it: from robot/expression.yaml."""
    rails = expression()["power"]["rails"]
    after = {"off": "goes at a stop", "on": "stays on"}
    ports = sorted({port for rail in rails.values() for port in rail["ports"]},
                   key=lambda port: ("neck", "tail", "back", "voice").index(port))

    def cell(rail: dict, port: str) -> str:
        x = rail["ports"].get(port)
        return f"{x['amps']:g} A, fuse {x['fuse']:g} A" if x else "none"

    rows = [[port, *(cell(rail, port) for rail in rails.values())] for port in ports]
    rows.append(["All ports together", *(f"{sum(x['amps'] for x in rail['ports'].values()):g} A" for rail in
                                         rails.values())])
    rows.append(["What the converter gives", *(f"{rail['converter_amps']:g} A" + (", computer included" if "computer"
                                               in rail["example"] else "") for rail in rails.values())])
    return table(["Port", *(f"`{name}`, {after[rail['stop']]}" for name, rail in rails.items())], rows)


def robot_sense_text() -> str:
    """What it costs to see the current that a braking motor gives back."""
    price = next(x.price for x in bill.load_bill() if x.id == "ACS711EX-31A")
    return textwrap.fill(f"One more board like U1 costs ${price:.2f}, so one for each leg and one for the four roll "
                         f"drives cost about ${5 * price:.0f} together, before tax and shipping.", 118)


# --- parts -----------------------------------------------------------------------------------------------------------

def what(line: bill.Line) -> str:
    text = ohm(line.text)
    return text if line.maker in ("any", "several", "made") else f"{text}. {line.maker} {line.part_number}".rstrip()


def source(line: bill.Line) -> str:
    """Where the price comes from. A path in this repository is seen from electrical/."""
    words = {"read": f"read {line.date}", "records": "records", "estimated": "estimated"}[line.basis]
    link = line.source.removeprefix("electrical/")
    return f"[{words}]({link})" if link and (line.basis != "estimated" or link != line.source) else words


def bill_new_table() -> str:
    """What a builder buys who has the motor rig."""
    rows = [[f"`{x.id}`", f"{x.buy} of {x.quantity}" if x.rig else x.buy, what(x), *map(dollars, x.cost(x.buy)),
             source(x)] for x in bill.load_bill() if x.buy]
    rows.append(["**Sum**", "", "", *(f"**{dollars(v)}**" for v in bill.sums()["buy"]), ""])
    return table(["ID", "Pieces to buy", "What", "Low", "Likely", "High", "Price from"], rows)


def bill_rig_table() -> str:
    """What comes out of the motor rig."""
    rows = [[f"`{x.id}`", f"{x.rig} of {x.quantity}" if x.buy else x.rig, what(x), x.where, dollars(x.cost(x.rig)[1])]
            for x in bill.load_bill() if x.rig]
    rows.append(["**Sum**", "", "", "", f"**{dollars(bill.sums()['rig'][1])}**"])
    return table(["ID", "Pieces from the rig", "What", "For", "Worth, likely"], rows)


def bill_sums_table() -> str:
    words = {"buy": "**to buy for the leg, if you built the motor rig**",
             "rig": "worth of the parts that come from the rig",
             "all": "to buy for the leg, if you never built the rig"}
    return table(["What", "Low", "Likely", "High"],
                 [[words[name], *(f"${v:,.0f}" for v in some)] for name, some in bill.sums().items()])


def bill_needs_table() -> str:
    """What a part must do, for whoever has to take another one."""
    return table(["ID", "It must", "What to know"],
                 [[f"`{x.id}`", ohm(x.need), ohm(x.note)] for x in bill.load_bill() if x.buy and (x.need or x.note)])


def bill_tools_table() -> str:
    return table(["Tool", "In the list", "What for", "It must", "Likely"],
                 [[ohm(x["text"]), f"`{x['id']}`", x["for"], ohm(x["need"]), dollars(x["price"])]
                  for x in bill.tools()])


def bill_later_table() -> str:
    """What the robot can use when the legs are tested."""
    return table(["ID", "What", "Can it move into the robot?"],
                 [[f"`{x.id}`", ohm(x.text), x.later] for x in bill.load_bill() if x.later])


def cost_text() -> str:
    low, likely, high = bill.sums()["buy"]
    rig, every = bill.sums()["rig"][1], bill.sums()["all"]
    text = (f"**Cost:** the parts that you buy for the leg's electrics cost ${low:,.0f} to ${high:,.0f}, likely "
            f"${likely:,.0f}, before tax and shipping. Parts for ${rig:,.0f} more come from the motor rig. Without the "
            f"rig it is ${every[0]:,.0f} to ${every[2]:,.0f}, likely ${every[1]:,.0f}. Motors, load cell and tools are "
            "not included.")
    return textwrap.fill(text, 118)


def try_first_text() -> str:
    """The two parts that have to get along, and that chapter 12 asks to try before anything else is ordered."""
    price = {x.id: x.price for x in bill.load_bill()}
    return (f"The two cost about ${round(price['TEENSY-4.1'] + price['USB-ISOLATOR'], -1):,.0f} together.")


# --- what needs minutes or ngspice -----------------------------------------------------------------------------------

def failures_table() -> str:
    from electrical import stop_model
    return stop_model.table({setting: stop_model.study(setting) for setting in stop_model.DELAY})


def simulations_table() -> str:
    from electrical import simulate
    rows = [[case.deck, case.text, simulate.words(case, got), "no" if wrong else "yes"]
            for case, got, wrong in simulate.run_all()]
    return table(["Netlist", "Case", "Result (simulated)", "Within limits"], rows)


SLOW: dict[str, Callable[[], str]] = {"failures": failures_table, "simulations": simulations_table}


def tables() -> dict[str, Callable[[], str]]:
    w = load_wiring()
    out: dict[str, Callable[[], str]] = {
        "holes-new": lambda: holes_table(w, True), "holes-rig": lambda: holes_table(w, False),
        "colors": lambda: colors_table(w), "loads": loads_table,
        "devices": lambda: devices_table(w), "cables": lambda: cables_table(w), "doubles": lambda: doubles_table(w),
        "rig-count": lambda: rig_count(w), "rig-wires": lambda: rig_wires_table(w),
        "rig-numbers": lambda: rig_numbers_table(w),
        "rig-parts": lambda: rig_parts_table(w),
        "gauges": lambda: gauges_table(w), "drops": lambda: drops_table(w), "levels": levels_table,
        "leg-x6": lambda: leg_x6_table(w),
        "can-load": can_table, "heat": heat_table,
        "robot-loads": robot_loads_table, "robot-rails": robot_rails_table, "robot-sense": robot_sense_text,
        "ratings": lambda: ratings_table(w),
        "pins": lambda: pins_table(w), "pins-free": pins_free_table, "stop-times": lambda: stop_times_table(w),
        "cost": cost_text, "try-first": try_first_text, "bill-sums": bill_sums_table,
        "bill-new": bill_new_table, "bill-rig": bill_rig_table, "bill-needs": bill_needs_table,
        "bill-tools": bill_tools_table, "bill-later": bill_later_table,
    }
    out |= {f"step-{s['id']}": lambda s=s: step_table(w, s) for s in w.data["steps"]}
    out |= {f"cold-{part}": lambda rows=rows: test_table(rows) for part, rows in tests()["cold"].items()}
    out |= {f"live-{s['id']}": lambda s=s: test_table(s["rows"]) for s in tests()["live"]}
    return out
