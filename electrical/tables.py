"""The tables of the documents, made from wiring.yaml, boards.yaml, tests.yaml, calc.py and the files in robot/.
generate.py puts them in.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Callable, Iterable, Sequence

import yaml

from electrical import calc
from electrical.boards import Board, load_boards
from electrical.check import BILL, drops
from electrical.netlist import Wire, Wiring, copper, load_wiring, reach, split
from electrical.pictures.layout import LETTERS
from electrical.plan import many, tests
from robot.definition import ROOT

BOARDS = ("IO", "SUP")
# How the end of a wire is prepared, by kind of device. What is not listed gets a ferrule.
ENDS = {"resistor": "solder", "led": "solder", "thermal": "solder", "current_sensor": "solder", "connector": "solder",
        "adc": "solder", "can_transceiver": "solder", "bridge": "blade 6.3 mm", "fan": "splice",
        "capacitor": "ring lug M5", "source48": "to fit the supply", "source24": "own cable", "usb_isolator": "plug",
        "computer": "plug", "thermistor": "splice", "load_cell": "own cable"}
BARS = {"PE": "ring lug M6", "DOOR": "ring lug M6", "FRAME": "ring lug M6", "XV": "bare, 11 mm", "JP": "bare, 11 mm",
        "JN": "bare, 11 mm"}


def table(head: Sequence[str], rows: Iterable[Sequence[str]]) -> str:
    lines = [head, ["---"] * len(head), *rows]
    return "\n".join("| " + " | ".join(str(c).replace("|", "\\|") for c in line) + " |" for line in lines)


def point(end: str) -> str:
    device, terminal = split(end)
    if device == "U101":
        return f"Teensy socket: {terminal if not terminal.isdigit() else 'pin ' + terminal}"
    if device.startswith("U20"):
        return f"{device}: {'pin ' if terminal.isdigit() else ''}{terminal}"
    return f"{device}: {terminal}"


def ohm(text: str) -> str:
    return text.replace("kohm", "kΩ").replace("ohm", "Ω")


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
    """How this end is prepared, or nothing for a ferrule."""
    device, terminal = split(end)
    kind = w.devices[device]["kind"]
    if device in BOARDS:
        return "plug" if terminal == "USB" else ""
    if device in BARS:
        return BARS[device]
    if kind == "can_transceiver" and terminal in "LGH":
        return ""
    if str(w.devices[device]["bill"]).startswith("M12"):
        return "molded" if "LEAD" in w.devices[device]["bill"] else "own wire"
    return ENDS.get(kind, "")


def company(w: Wiring, x: Wire, end: str) -> str:
    """Says so if a screw terminal inside the box takes a second wire."""
    others = [y.id for y in w.of("leg") if y.id != x.id and end in (y.start, y.end)]
    kind = w.devices[split(end)[0]]["kind"]
    if not others or kind not in ("contactor", "stop_relay", "lamp", "relay4"):
        return ""
    return f"{point(end)} also takes {others[0]}" + (", both in one twin ferrule" if kind == "stop_relay" else "")


def leg_of(w: Wiring, x: Wire) -> str:
    """The resistor whose own leg this short wire is."""
    device = split(x.end)[0]
    return device if x.mm and x.mm <= 40 and w.devices[device]["place"] == "inline" else ""


def step_table(w: Wiring, step: dict) -> str:
    rows = []
    for i in step["wires"]:
        x = w.wires[i]
        own = leg_of(w, x)
        kind = f"leg of {own}" if own else "USB cable" if x.awg == 28 else f"{x.cable}, {x.color}" if x.cable \
            else f"{x.awg} AWG {x.color}"
        if x.cable and not own and w.cables[x.cable]["bill"].startswith("WIRE"):
            kind = f"{x.awg} AWG {x.color}"
        notes = list(dict.fromkeys(f"{split(end)[0]}: {text}" for end in (x.start, x.end)
                                   if (text := ending(w, x, end)) and not own))
        notes += [text for end in (x.start, x.end) if (text := company(w, x, end))]
        if own and not x.start.startswith("P"):
            notes = ["tube over the bare leg"]
        rows.append([i, point(x.start), point(x.end), kind, "" if own else f"{w.length(x)} mm", ", ".join(notes)])
    return table(["Wire", "From", "To", "Type", "Cut to", "Ends, if not a plain ferrule"], rows)


def doubles_table(w: Wiring) -> str:
    """Wires that no measurement misses, because something else joins their two ends as well."""
    rows = []
    for x in w.of("leg"):
        others = copper(w, "leg", without=[x.id], inside=("link", "fuse"))
        if x.end in reach(others, x.start):
            rows.append([x.id, point(x.start), point(x.end), f"{x.awg} AWG {x.color}"])
    return table(["Wire", "From", "To", "Type"], rows)


def holes_table(w: Wiring) -> str:
    rows = []
    for letter, h in zip(LETTERS, w.data["holes"]):
        a, b = h["at"]
        place = f"{a} mm from the left edge" if h["wall"] == "top" else f"{a} mm below the upper edge"
        size = f"4 × {h['size']:g} mm" if "square" in h else f"{h['size']:g} mm"
        text = f"{h['text']}, {h['square']:g} mm apart, around this point" if "square" in h else h["text"]
        rows.append([letter, {"top": "upper"}.get(h["wall"], h["wall"]), size, place, f"{b} mm", text])
    return table(["Hole", "Wall", "Size", "Along the mounting plate", "In front of it", "For"], rows)


def cables_table(w: Wiring, setup: str) -> str:
    """The cables of a setup. For the bench only those that the leg does not have: the box comes first."""
    used = {s: {x.cable for x in w.of(s)} for s in ("leg", "bench")}
    show = used["leg"] if setup == "leg" else used["bench"] - used["leg"]
    return table(["Cable", "What it is", "Made from"], [[c, d["name"], d["text"]]
                                                        for c, d in w.cables.items() if c in show])


def colors_table(w: Wiring) -> str:
    return table(["Color", "Meaning"], w.data["colors"].items())


# --- boards ----------------------------------------------------------------------------------------------------------

def parts_table(b: Board) -> str:
    """Equal parts in one row."""
    lists = yaml.safe_load(BILL.read_text())
    bill = {line["id"]: line for line in [*lists["box"], *lists["boards"]]}
    of: dict[str, list[str]] = {}
    for p in b.parts:
        of.setdefault(p["bill"], []).append(p["id"])
    return table(["Part", "What", "Must be"], [[", ".join(ids), ohm(bill[i]["text"]), ohm(bill[i]["need"])]
                                               for i, ids in of.items()])


def terminals_table(w: Wiring, b: Board) -> str:
    """Every terminal of a board: what it carries and where its wire goes."""
    device, rows = b.data["terminals"], []
    ends = {own: (x, other) for x in w.of("leg") for own, other in ((x.start, x.end), (x.end, x.start))}
    for t in w.terminals(device):
        if t == "USB":
            continue
        x, other = ends[f"{device}.{t}"]
        rows.append([f"**{t}**", b.data["about"][t], point(other), x.id, f"{x.awg} AWG {x.color}"])
    return table(["Terminal", "Carries", "Goes to", "Wire", "Type"], rows)


def nets_table(b: Board) -> str:
    return table(["Net", "Joins"],
                 [[name, ", ".join(f"terminal **{p[5:]}**" if p.startswith("lead.") else p.replace(".", " pin ")
                                   for p in pins)]
                                    for name, pins in b.data["nets"].items()])


# --- tests -----------------------------------------------------------------------------------------------------------

def test_table(rows: Sequence[dict], show_do: bool) -> str:
    out = []
    for r in rows:
        ends = r["text"].split(" and ", 1) if "text" in r else [point(r["from"]), ", ".join(map(point, many(r["to"])))]
        first, *second = ends
        if r.get("from", "").startswith("U101") and len(many(r["to"])) > 1:
            second = ["Teensy socket: " + ", ".join(split(t)[1] for t in many(r["to"]))]
        out.append([r["id"], *([r.get("do", "")] if show_do else []), first, *second, limits(r), r["look"]])
    return table(["Test", *(["Do first"] if show_do else []), "One probe on", "Other probe on, one after the other",
                  "Right", "If not, look at"], out)


# --- sizing ----------------------------------------------------------------------------------------------------------

def loads_table() -> str:
    rows = [[x.text, f"{x.watts:.0f} W", f"{x.amps(48):.1f} A", f"{x.amps(42):.1f} A",
             "as long as you like" if x.seconds is None else f"{x.seconds:g} s"]
            for x in calc.loads().values()]
    return table(["Load", "Power from the bus", "At 48 V", "At 42 V", "Lasts"], rows)


def gauges_table(w: Wiring) -> str:
    fuses = {14: "F1, F2, F3: 15 A", 18: "F4: 3 A", 20: "F4: 3 A", 16: "F2, F3: 15 A",
             24: "F4: 3 A, or a resistor at the source"}
    used = Counter(x.awg for setup in ("bench", "leg") for x in w.of(setup))
    rows = []
    for awg in sorted(a for a in used if a in fuses):
        g = calc.GAUGES[awg]
        amps = calc.blow_current(15 if "15 A" in fuses[awg] else 3)
        warm = calc.AMBIENT + calc.temperature_rise(awg, amps / calc.BUNDLED)
        rows.append([f"{awg} AWG", f"{g.area:g} mm²", f"{1000 * g.resistance:.1f} mΩ/m", f"{calc.ampacity(awg):.0f} A",
                     fuses[awg], f"{warm:.0f} °C"])
    return table(["Wire", "Copper", "Resistance", f"Steady current for {calc.MAX_RISE:g} K rise, bundled",
                  "Protected by",
                  "Temperature with 135 % of the fuse's rating"], rows)


def drops_table(w: Wiring) -> str:
    rows = [[setup, f"{w.devices[d]['name']} ({d})", f"{1000 * ohm:.0f} mΩ", f"{volts:.1f} V"]
            for setup, d, ohm, volts in drops(w)]
    return table(["Setup", "Drive", "Supply to drive and back", "Lost in the hardest use"], rows)


def levels_table() -> str:
    """What happens at which bus voltage."""
    bus, (low, _, high) = calc.BUS, calc.trip()
    limit = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    on = calc.CLAMP_ON[1]
    rows = [
        [f"{bus['min']:g} V", "Lowest voltage at which the firmware arms the drives", "`robot.yaml`"],
        [f"{bus['warn_low']:g} to {bus['full']:g} V", "Range of the 12S battery, and what the bench may be set to",
         "`robot.yaml`"],
        [f"{calc.SUPPLY_VOLTAGE:g} V", "Setting of the bench supply", "chosen"],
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
    bus, amps = calc.BUS, {d: w.devices[d]["amps"] for d in ("F1", "F2", "F3", "F4")}
    top = calc.SUPPLY_VOLTAGE + calc.CLAMP_ON[1]
    energy = 0.5 * calc.bus_capacitance() * calc.SUPPLY_VOLTAGE ** 2
    rows = [
        ["Supply", f"{bus['warn_low']:g} to {bus['full']:g} V DC, set to {calc.SUPPLY_VOLTAGE:g} V, "
                   f"limited to {calc.SUPPLY_LIMIT:g} A", "chosen"],
        ["Never above", f"{min(d['max_voltage'] for d in calc.ROBOT['drives'].values()):g} V at the drives",
         "maker of the drives"],
        ["Main fuse F1", f"{amps['F1']} A, for at least 60 V DC", "chosen"],
        ["Outputs OUT-A and OUT-B", f"{amps['F2']} A fuse each. Together no more than F1", "chosen"],
        ["Plug on the drive, XT30(2+2)", "15 A for as long as you like", "maker, from a search summary"],
        ["Contactors K1, K2", "20 A at 48 to 75 V DC, resistive load. Each has its three contacts in series",
         "maker's catalog, from a search summary"],
        ["Regen clamp", f"takes {top ** 2 / calc.BRAKE_RESISTOR / 1000:.1f} kW while it brakes, 50 W on average",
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
        ends = {end for x in w.of("bench") for end in (x.start, x.end)
                if f"IO.{lead}" in (x.start, x.end)} - {f"IO.{lead}"}
        rows.append((pins[name], [pins[name], f"`{name}`", lead, ", ".join(point(e) for e in sorted(ends or others))]))
    return table(["Teensy pin", "Name in `robot.yaml`", "Lead of TR-E-101", "Goes to"], [r for _, r in sorted(rows)])


def pins_free_table() -> str:
    """The pins at the edges of a Teensy 4.1 that robot.yaml does not use, with what PJRC's pin card gives them."""
    can = {16: "I²C 2 (clock), analog", 17: "I²C 2 (data), analog", 20: "serial 5 (send), analog",
           21: "serial 5 (receive), analog",
           28: "serial 7 (receive)", 29: "serial 7 (send)", 34: "serial 8 (receive)", 35: "serial 8 (send)",
           38: "analog", 39: "analog", 40: "analog", 41: "analog"}
    words = {"touch_scl": "touch sensors, clock", "touch_sda": "touch sensors, data", "light_1": "light 1",
             "light_2": "light 2", "servo_hold": "keeps the servo converter off"}
    wishes = yaml.safe_load((ROOT / "robot/expression.yaml").read_text())["data"]["teensy_pins"]
    plan = {n: words.get(name, name) for name, n in wishes.items()}
    free = [n for n in range(42) if n not in calc.ROBOT["controller"]["pins"].values()]
    return table(["Free Teensy pin", "Also usable as", "Expression plans it for"],
                 [[n, can.get(n, "input or output"), plan.get(n, "")] for n in free])


def stop_times_table(w: Wiring) -> str:
    """How long the power stays on after each demand when nothing is broken."""
    from electrical.stop_model import DEMANDS, NOTHING, Chain

    def seconds(setup: str, armed: bool, demand: str) -> str:
        c = Chain(w, setup, NOTHING)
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
    columns = (("leg", True), ("leg", False), ("bench", True))
    return table(["What asks for the stop", "Leg, drives working", "Leg, drives without a command", "Bench"],
                 [[demand[0].upper() + demand[1:], *(seconds(setup, armed, demand) for setup, armed in columns)]
                  for demand in DEMANDS])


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


def cost_table() -> str:
    """What the priced lines of the bill add up to."""
    names = {"box": "electronics box", "boards": "parts of the two boards", "leg": "leg, on top of the box",
             "bench": "full bench, on top of the box"}
    bill, rows = yaml.safe_load(BILL.read_text()), []
    for name, text in names.items():
        sums, unknown = Counter(), 0
        for line in bill[name]:
            if line["price"] is None:
                unknown += 1
            else:
                sums[line["currency"]] += line["price"] * line["quantity"]
        rows.append([f"`{name}`", text, " + ".join(f"{c} {round(v):,}" for c, v in sums.most_common()), len(bill[name]),
                     unknown])
    return table(["List", "For", "Lines with a price add up to", "Lines", "Without a price"], rows)


# --- what needs minutes or ngspice -----------------------------------------------------------------------------------

def failures_table() -> str:
    from electrical import stop_model
    return stop_model.table({setup: stop_model.study(setup) for setup in stop_model.DELAY})


def simulations_table() -> str:
    from electrical import simulate
    rows = [[case.deck, case.text, simulate.words(case, got), "no" if wrong else "yes"]
            for case, got, wrong in simulate.run_all()]
    return table(["Netlist", "Case", "Result (simulated)", "Within limits"], rows)


SLOW: dict[str, Callable[[], str]] = {"failures": failures_table, "simulations": simulations_table}


def tables() -> dict[str, Callable[[], str]]:
    w, boards = load_wiring(), load_boards()
    out: dict[str, Callable[[], str]] = {
        "holes": lambda: holes_table(w), "colors": lambda: colors_table(w), "loads": loads_table,
        "doubles": lambda: doubles_table(w),
        "gauges": lambda: gauges_table(w), "drops": lambda: drops_table(w), "levels": levels_table,
        "can-load": can_table, "heat": heat_table,
        "robot-loads": robot_loads_table, "cost": cost_table, "ratings": lambda: ratings_table(w),
        "pins": lambda: pins_table(w), "pins-free": pins_free_table,
        "stop-times": lambda: stop_times_table(w),
    }
    out |= {f"step-{s['id']}": lambda s=s: step_table(w, s) for s in w.data["steps"]}
    out |= {f"cables-{setup}": lambda setup=setup: cables_table(w, setup) for setup in ("leg", "bench")}
    out |= {f"cold-{part}": lambda rows=rows: test_table(rows, True) for part, rows in tests()["cold"].items()}
    out |= {f"live-{s['id']}": lambda s=s: test_table(s["rows"], False) for s in tests()["live"]}
    for number, b in boards.items():
        n = number[-3:]
        out |= {f"board-{n}-parts": lambda b=b: parts_table(b),
                f"board-{n}-terminals": lambda b=b: terminals_table(w, b),
                f"board-{n}-nets": lambda b=b: nets_table(b)}
    return out
