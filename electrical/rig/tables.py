# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The tables of docs/guide/05-wire-the-rig.md and README.md, made from the data files of this folder. generate.py puts
them in."""

from __future__ import annotations

import textwrap
from collections import Counter, defaultdict
from collections.abc import Callable, Iterable, Sequence

from electrical import calc
from electrical.netlist import Wire, load_wiring, split, stays
from electrical.rig import check, failures, meter, sizing
from electrical.rig.machine import LEADS_AWAY
from electrical.rig.net import Rig, load_rig

# How the end of a wire is prepared, by kind of device. What is not listed gets a ferrule
ENDS = {"thermal": "blade receptacle 6.3 mm", "bridge": "blade receptacle 6.3 mm", "source48": "to fit the supply",
        "source24": "own cable", "usb_isolator": "plug", "computer": "plug", "connector": "molded plug",
        "amplifier": "socket", "thermistor": "own lead", "load_cell": "own cable", "resistor": "see below"}
LUGS = {"PE": "ring lug M6", "DOOR": "ring lug M6", "FRAME": "ring lug M8", "RAIL": "ring lug M8"}
LEVER = "bare, 11 mm"
# How each kind of device is held
FIX = {"contactor": "clips onto the rail, upright", "relay_module": "clips onto the rail",
       "fuse": "its holder clips onto the rail", "strip": "clips onto the rail", "teensy_adapter": "standoffs M3",
       "can_module": "standoffs M3 or foam tape", "amplifier": "standoffs M3 or foam tape",
       "usb_isolator": "standoffs M3 or foam tape", "clamp": "screws M4", "bridge": "screw M5, flat on the plate",
       "resistor": "screws M4, flat on the plate", "thermal": "under a screw of R2", "one_no": "in hole P",
       "voltmeter": "in hole S, in the door", "two_nc": "on the board of the rig, with wood screws: chapter 4"}


def table(head: Sequence[str], rows: Iterable[Sequence]) -> str:
    lines = [head, ["---"] * len(head), *rows]
    return "\n".join("| " + " | ".join(str(c).replace("|", "\\|") for c in line) + " |" for line in lines)


def point(end: str) -> str:
    device, terminal = split(end)
    return f"{device}: {terminal}"


def points(ends: Sequence[str]) -> str:
    """Several terminals: the name of the device stands only once, 9, 10, 11 becomes 9 to 11."""
    some: dict[str, list[str]] = {}
    for end in ends:
        device, terminal = split(end)
        some.setdefault(device, []).append(terminal)
    out = []
    for d, own in some.items():
        numbers = [int(t) for t in own if t.isdigit()]
        words = [t for t in own if not t.isdigit()]
        out.append(f"{d}: " + ", ".join([*([names(numbers)] if numbers else []), *words]))
    return "; ".join(out)


def names(ids: Iterable[int]) -> str:
    """101, 102, 103 becomes 101 to 103."""
    out: list[list[int]] = []
    for i in sorted(ids):
        if out and i == out[-1][1] + 1:
            out[-1][1] = i
        else:
            out.append([i, i])
    return ", ".join(str(a) if a == b else f"{a}, {b}" if b == a + 1 else f"{a} to {b}" for a, b in out)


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
    if unit == "ohm" and low < 1000 <= high < 10000:
        return f"{low:g} to {high:g} Ω"
    a, b = amount(low, unit), amount(high, unit)
    return f"{a.split()[0]} to {b}" if a.split()[1] == b.split()[1] else f"{a} to {b}"


def dollars(v: float) -> str:
    return f"${v:,.2f}"


# --- for the chapter -------------------------------------------------------------------------------------------------

def colors(w: Rig) -> str:
    return table(["Color", "Meaning"], w.data["colors"].items())


def devices(w: Rig) -> str:
    """What is inside the box and on the table, by the names of the pictures."""
    rows = []
    for d, v in w.devices.items():
        if not v["bill"] or v["place"] == "inline" or v["kind"] in ("load_cell", "thermistor"):
            continue
        if str(v["bill"]).startswith("WAGO"):
            fix = "foam tape"
        elif v["place"] == "wall":
            fix = "in hole B"
        else:
            fix = FIX.get(v["kind"], "stands on the table" if v["place"] == "outside" else "clips onto the rail")
        more = {"fuse": " in `FUSE-HOLDER-ST4`", "teensy_adapter": " for `TEENSY-4.1`"}.get(v["kind"], "")
        rows.append([f"**{d}**", v["name"], f"`{v['bill']}`{more}", fix])
    return table(["In the pictures", "What it is", "In the parts list", "How it is held"], rows)


def holes(w: Rig) -> str:
    rows = []
    for h in w.data["holes"]:
        (a, b), left, up = h["at"], "from the left edge", "below the upper edge"
        along = {"top": f"{a} mm {left}", "door": f"{a} mm {left}, {b} mm {up}"}.get(h["wall"], f"{a} mm {up}")
        wall = {"top": "upper wall", "door": "door"}.get(h["wall"], f"{h['wall']} wall")
        rows.append([h["letter"], h["text"], f"{wall}, {h['size']:g} mm", along,
                     "" if h["wall"] == "door" else f"{b} mm"])
    return table(["Hole", "For", "Where, how large", "Along the mounting plate", "In front of the plate"], rows)


def cables(w: Rig) -> str:
    return table(["Cable", "What it is", "What it is made from"],
                 [[c, v["name"], v["text"]] for c, v in w.cables.items()])


def tools(w: Rig) -> str:
    return table(["Tool", "In the list", "It must"],
                 [[x["text"].replace("ohm", "Ω"), f"`{x['id']}`", x["need"].replace("ohm", "Ω")]
                  for x in check.bill()["tools"]])


def ending(w: Rig, x: Wire, end: str) -> str:
    """How this end is prepared, or nothing for a ferrule."""
    device, terminal = split(end)
    v = w.devices[device]
    if device in LUGS:
        return LUGS[device]
    if terminal == "USB":
        return "plug"
    if v["kind"] == "can_module":
        return "plug" if x.cable else ""
    if x.cable in ("C22", "C25") and v["kind"] != "amplifier":
        return "its own pin"
    if str(v["bill"]).startswith("WAGO"):
        return LEVER
    return ENDS.get(v["kind"], "")


def leg_of(w: Rig, x: Wire) -> str:
    """The resistor whose own leg this short wire is."""
    for end in (x.start, x.end):
        if w.devices[split(end)[0]]["place"] == "inline":
            return split(end)[0]
    return ""


def step(w: Rig, number: str) -> str:
    rows = []
    for i in next(s for s in w.data["steps"] if s["id"] == number)["wires"]:
        x = w.wires[i]
        own = leg_of(w, x)
        if own:
            rows.append([i, point(x.start), point(x.end), f"leg of {own}, {x.mm} mm", "tube over the bare part"])
            continue
        loose = x.cable in ("", "C01")
        kind = "USB cable" if x.awg == 28 else f"{x.awg} AWG {x.color}" if loose else f"{x.cable}, {x.color}"
        notes = list(dict.fromkeys(f"{split(e)[0]}: {text}" for e in (x.start, x.end) if (text := ending(w, x, e))))
        rows.append([i, point(x.start), point(x.end), f"{kind}, {w.length(x)} mm", ", ".join(notes)])
    return table(["Wire", "From", "To", "What to cut", "Ends, if not a plain ferrule"], rows)


def first(before: dict, row: dict, do: str) -> str:
    """What to do before the probes go on, in bold above the place for the first one. The red button stays in when
    somebody has pressed it, so the row after that one says that it has to come out again."""
    back = "S0" in before.get("pressed", ()) and "S0" not in row.get("pressed", ())
    text = [t.removesuffix(".") for t in ("Turn the red button back" if back else "", do) if t]
    return f"**{'. '.join(text)}.**<br>" if text else ""


def tests(block: dict) -> str:
    out, every = [], [{}, *(r for kind in ("cold", "live") for b in meter.tests()[kind] for r in b["rows"])]
    before = {r["id"]: was for was, r in zip(every, every[1:])}
    for r in block["rows"]:
        if "text" in r:
            one, *other = [part.strip() for part in r["text"].split(" and ", 1)] if "probe" not in r["text"] else \
                [part.strip() for part in r["text"].split(", and ", 1)] if ", and " in r["text"] else [r["text"], ""]
            other = other or [""]
        elif "pairs" in r:
            one, other = "these pairs", ["; ".join(f"{point(a)} and {point(b)}" for a, b in r["pairs"])]
        else:
            one, other = points(meter.many(r["from"])), [points(meter.many(r["to"]))]
        out.append([r["id"], first(before[r["id"]], r, r.get("do", "")) + one, *other, limits(r), r["look"]])
    return table(["Test", "One probe on", "Other probe on, one after the other", "Right", "If not, look at"], out)


def day(w: Rig) -> str:
    """The test of the day."""
    says = {"switch on": "Everything off except the power strip", "START without permit": "Press START",
            "permit": "The program lets the board give its permit", "START": "Press START",
            "permit taken back": "The program takes the permit back", "permit and START again": "Press START again",
            "OUTPUT on": "Switch OUTPUT on", "emergency stop": "Press the red button. OUTPUT stays on",
            "release it": "Turn it back. OUTPUT stays on, here and nowhere else: this step proves that nothing comes "
                          "back by itself"}
    return table(["Step", "What happens", "Right"],
                 [[i, says[name], right[0].upper() + right[1:]] for i, (name, _, right) in enumerate(failures.DAY, 1)])


def found(w: Rig) -> str:
    """How many of the failures each test is the first to show."""
    n = Counter(r.found if r.found in {name for name, _, _ in failures.DAY} else "before" if r.found else "no"
                for r in failures.results())
    steps = [name for name, _, _ in failures.DAY]
    rows = [[f"Test of the day, step {i}: {name}", n[name]] for i, name in enumerate(steps, 1) if n[name]]
    rows += [["Only the tests without power", n["before"]], ["No test", n["no"]], ["**All**", f"**{n.total()}**"]]
    return table(["First shown by", "Failures"], rows)


def monthly(w: Rig) -> str:
    """The tests to repeat, because the test of the day is blind to what they find."""
    rows = {r["id"]: r for b in meter.tests()["cold"] for r in b["rows"]}
    out, before = [], {}
    for one in meter.tests()["monthly"]:
        r = rows[one["id"]]
        out.append([one["id"], first(before, r, one.get("do", r.get("do", ""))) + points(meter.many(r["from"])),
                    points(meter.many(r["to"])), limits(r), one["finds"][0].upper() + one["finds"][1:]])
        before = r
    return table(["Test", "One probe on", "Other probe on, one after the other", "Right", "If not"], out)


# --- for README.md ---------------------------------------------------------------------------------------------------

BASIS = {"read": "read {}", "records": "records", "estimated": "estimated"}


def prices(w: Rig) -> str:
    rows = []
    for x in check.bill()["electrics"]:
        text = x["text"]
        if x["maker"] not in ("any", "several"):
            text += f". {x['maker']} {x['part_number']}".rstrip()
        basis = BASIS[x["basis"]].format(x["date"])
        source = f"[{basis}]({x['source']})" if x["source"] and x["basis"] != "estimated" else basis
        rows.append([f"`{x['id']}`", x["quantity"], text.replace(" ohm", " Ω").replace("kohm", "kΩ"),
                     *(dollars(x["quantity"] * x[k]) for k in ("low", "price", "high")), source,
                     "yes" if x["again"] else ""])
    rows.append(["**Sum**", "", "", *(f"**{dollars(check.total(k))}**" for k in ("low", "price", "high")), "", ""])
    return table(["ID", "Pieces", "What", "Low", "Likely", "High", "Price from", "Used again"], rows)


def cost(w: Rig) -> str:
    low, likely, high = (round(check.total(k), -1) for k in ("low", "price", "high"))
    again = round(check.total(again="leg") + check.total(again="robot"), -1)
    return (f"**Cost:** ${low:,.0f} to ${high:,.0f}, likely ${likely:,.0f}, before tax and shipping. Parts for "
            f"${again:,.0f} of it are\nused again in the leg. Motors, load cell and tools are not included.")


def sums(w: Rig) -> str:
    some = check.bill()["electrics"]
    basis = {b: sum(x["quantity"] * x["price"] for x in some if x["basis"] == b) for b in BASIS}
    again = check.total(again="leg") + check.total(again="robot")
    return table(["What", "US dollars"], [
        ["Low, likely, high", " / ".join(dollars(check.total(k)) for k in ("low", "price", "high"))],
        ["Of the likely sum: read in a shop's offer on the day in the table", dollars(basis["read"])],
        ["from the project's records, read the same way", dollars(basis["records"])],
        ["estimated", dollars(basis["estimated"])],
        ["Of the likely sum: parts that the leg uses again, and wire and connectors left over", dollars(again)],
        ["only for the rig", dollars(check.total() - again)]])


def found_by(text: str) -> str:
    steps = [name for name, _, _ in failures.DAY]
    if text in steps:
        return f"test of the day, step {steps.index(text) + 1}"
    return f"before power: {text}" if text else "no test"


def broken_wires(w: Rig) -> str:
    some: dict[tuple[str, str], list[int]] = defaultdict(list)
    for r in failures.results():
        if r.failure.group == "wire":
            some[r.works, "the test of the day" if r.found in [n for n, _, _ in failures.DAY] else
                 "only the tests before power" if r.found else "no test"].append(int(r.failure.text))
    order = ["power goes off", "motor stops, power stays on", "nothing, it goes on working"]
    lines = sorted(some.items(), key=lambda line: (order.index(line[0][0]), line[0][1]))
    return table(["While a motor works", "Broken wire", "Shown by"],
                 [[works, names(ids), by] for (works, by), ids in lines])


def broken_parts(w: Rig) -> str:
    """Contacts, relays, fuses, resistors and modules, one by one."""
    rows = []
    for r in failures.results():
        if r.failure.group in ("contact", "part"):
            rows.append([r.failure.text, r.works, "works" if r.stopped else "**does not work**",
                         "" if r.stays_off else "**after release, without START**",
                         found_by(r.found) if r.found else r.failure.shown or "no test"])
    return table(["What fails", "While a motor works", "Emergency stop", "Comes back by itself", "Found by"], rows)


def touching(w: Rig) -> str:
    """Two cores or two neighbors that touch, summed up."""
    rows = []
    for group, text in (("core", "two cores of a cable outside the box, or a core and the frame"),
                        ("neighbor", "two neighboring terminals of K1, XS, XM, TA or KR")):
        some = [r for r in failures.results() if r.failure.group == group]
        steps = [n for n, _, _ in failures.DAY]
        silent = [r.failure.text for r in some if not r.found]
        rows.append([text, len(some), sum(r.stopped for r in some), sum(r.stays_off for r in some),
                     sum(r.found in steps for r in some), sum(bool(r.found) and r.found not in steps for r in some),
                     f"{len(silent)}" + (f": {', '.join(silent)}" if silent else "")])
    return table(["What touches", "Cases", "Emergency stop works", "Stays off after it", "Found by the test of the day",
                  "Found only before power", "Found by no test"], rows)


def harm(w: Rig) -> str:
    """Failures that bring too much voltage to the Teensy, for a moment or for longer. The worst comes first."""
    some: dict[tuple, list[str]] = defaultdict(list)
    for r in failures.results():
        if r.harm:
            volt, amps = max(v for v, _ in r.harm.values()), max(a for _, a in r.harm.values())
            hit = [t for t, (_, a) in r.harm.items() if a > LEADS_AWAY or amps <= LEADS_AWAY]
            by = ", ".join(dict.fromkeys(x.row["id"] for x in meter.cold(w, r.failure) if not x.good))
            some[-round(min(amps, 1.1), 3), round(volt), points([f"TA.{t}" for t in hit]), by].append(
                f"Wire {r.failure.text} is broken" if r.failure.group == "wire" else r.failure.text)
    def much(amps: float) -> str:
        return "more than 1 A" if amps > 1 else "less than 1 mA" if amps < 0.001 else f"{1000 * amps:.0f} mA"
    return table(["What fails", "What reaches the Teensy", "Into the pin", "Found before it goes in, by"],
                 [["; ".join(what), f"up to {volt:.2g} V at {where}", much(-amps), by]
                  for (amps, volt, where, by), what in sorted(some.items())])


def mistakes(rows: Sequence[dict]) -> str:
    shows = any(m["found"] for m in rows)
    return table(["Mistake", "What it leads to if nobody notices", *(["Shown by"] if shows else []), "What to do"],
                 [[m["what"], m["worst"], *([", ".join(m["found"]) or m.get("seen", "nothing")] if shows else []),
                   m["do"]] for m in rows])


def sizes(w: Rig) -> str:
    """The loads of the hardest tests."""
    rows = [[text, f"{watts:.0f} W", f"{watts / sizing.SUPPLY:.1f} A",
             "yes" if watts < sizing.SUPPLY * sizing.LIMIT else "**no**"] for text, watts in sizing.loads()]
    return table(["Test", "Power at the motor", f"Current at {sizing.SUPPLY:g} V",
                  f"Within the {sizing.LIMIT:g} A limit"], rows)


def levels(w: Rig) -> str:
    bus, top = calc.BUS, sizing.SUPPLY + calc.CLAMP_ON[1]
    most = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    return table(["Voltage", "What happens there", "From"], [
        [f"{bus['min']:g} V", "The board stops: too little", "`robot.yaml`"],
        [f"{sizing.SUPPLY:g} V", "The supply is set to this", "chosen"],
        [f"{top:.1f} V", "The clamp burns braking energy from here on, at the latest", "maker, supply + 2.5 V"],
        [f"{sizing.OVP:g} V", "The supply switches itself off", "its setting"],
        [f"{bus['trip']:g} V", "The board takes its permit back, the contactor opens", "`robot.yaml`"],
        [f"{most:g} V", "The most that the motors stand", "maker"],
        ["60 V", "The most that the supply can give. Up to here DC counts as safe to touch in a dry room",
         "maker, IEC 60364-4-41"]])


def pins(w: Rig) -> str:
    rows, numbers = [], calc.ROBOT["controller"]["pins"]
    notes = {"stop_request_n": "relay 1 joins it with 0 V while the button is released",
             "contactor_feedback_n": "relay 2 joins it with 0 V unless the mirror contact proves that K1 is open",
             "contactor_permit": "relay 3", "bus_voltage": "R6 and R14 divide the bus voltage",
             "bus_current": "0 V: there is no sensor. The board reports \"none\"",
             "thermistor_4": "3.3 V: there is no sensor. The board reports \"none\""}
    for name in [*check.PINS, *sorted(check.UNUSED)]:
        end = check.PINS.get(name)
        rows.append([numbers[name], f"`{name}`", point(end) if end else "nothing", notes.get(name, "")])
    return table(["Pin", "Name in `robot.yaml`", "Joined with", "On the rig"], sorted(rows, key=lambda r: r[0]))


def moves(w: Rig) -> str:
    """Every part of the rig, and where it goes when the leg is wired."""
    leg = load_wiring()
    rows = []
    for d, v in w.devices.items():
        if not v["bill"] or v["place"] == "inline" or v["kind"] in ("drive", "connector"):
            continue
        line = next((x for x in check.bill()["electrics"] if x["id"] == v["bill"]), None)
        other = leg.devices.get(d)
        if line and not line["again"]:
            what = "stays with the rig" + (f". The leg has `{other['bill']}` there" if other else "")
        elif other is None:
            what = "spare" if str(v["bill"]).startswith("WAGO") else "spare, the leg has another part in its place"
        elif other["bill"] != v["bill"]:
            what = f"the leg's list has `{other['bill']}` for {d}"
        elif v["place"] == other["place"] == "plate" and list(other["box"][:2]) != list(v["box"][:2]):
            what = "moves to another place on the plate"
        elif v["place"] == "plate" and other["place"] == "power_plate":
            what = "moves onto the small plate TR-E-103"
        elif v["place"] == "plate" and other["place"] != "plate":
            what = f"moves to: {other['place']}"
        else:
            what = "stays where it is" if v["place"] in ("plate", "top", "wall") else "is used again"
        rows.append([f"**{d}**", v["name"], f"`{v['bill']}`", what])
    return table(["Part", "What it is", "In the list", "When the leg is wired"], rows)


A1 = "[chapter 12, A1](../../docs/guide/12-wire-the-leg.md#a1-take-the-rigs-box-apart)"


def wires_that_stay(w: Rig) -> str:
    kept = stays(load_wiring())
    same = [there for here, there in kept.items() if here == there]
    return textwrap.fill(f"Wires {names(same)}: {len(same)} of {len(w.wires)}. Another {len(kept) - len(same)} stay "
                         f"and get a new number: {A1}. The others go.", 118, break_long_words=False,
                         break_on_hyphens=False)


def free_outlets(w: Rig, bar: str) -> int:
    used = {end for x in w.wires.values() for end in (x.start, x.end)}
    return sum(f"{bar}.{t}" not in used for side in ("top", "bottom") for t in w.devices[bar][side])


def free_field(w: Rig, x: int, y: int) -> tuple[int, int]:
    """Width and height in mm of the free place around a point of the mounting plate, 2 mm away from every part."""
    boxes = [v["box"] for v in w.devices.values() if v["place"] == "plate"]
    width, height = w.data["plate"]
    field, growing = [x, y, x, y], {0: -1, 1: -1, 2: 1, 3: 1}       # left, top, right, bottom
    while growing:
        for side, step in list(growing.items()):
            new = field.copy()
            new[side] += step
            left, top, right, bottom = new
            if min(left, top) < 0 or right > width or bottom > height or any(
                    bx < right + 2 and bx + bw > left - 2 and by < bottom + 2 and by + bh > top - 2
                    for bx, by, bw, bh in boxes):
                del growing[side]
            else:
                field = new
    return field[2] - field[0], field[3] - field[1]


ROOM = {"left of U2": (140, 60), "right of XM": (390, 140)}         # a point in each large free field of the plate


def spare_amps() -> float:
    """What the supply has left at its current limit while an X6 holds its torque limit."""
    return sizing.LIMIT - max(watts for name, watts in sizing.loads() if "locked arm" in name) / sizing.SUPPLY


def room(w: Rig) -> str:
    bars = {"XD1": "XD1, 48 V behind K1", "XD0": "XD0, 0 V"}
    rows = [[text, f"{free_outlets(w, bar)} outlets"] for bar, text in bars.items()]
    for text, at in ROOM.items():
        rows.append([f"Mounting plate, {text}", " × ".join(str(n // 5 * 5) for n in free_field(w, *at)) + " mm"])
    rows.append(["48 V supply, while an X6 holds its torque limit", f"{spare_amps():.1f} A"])
    return table(["Where", "Free"], rows)


def tables() -> dict[str, Callable[[], str]]:
    w = load_rig()
    out: dict[str, Callable[[], str]] = {f"step-{s['id']}": lambda n=s["id"]: step(w, n) for s in w.data["steps"]}
    for kind in ("cold", "live"):
        for i, block in enumerate(meter.tests()[kind], 1):
            out[f"{kind}-{i}"] = lambda b=block: tests(b)
    for one in (colors, devices, holes, cables, tools, day, found, monthly, cost, prices, sums, broken_wires,
                broken_parts, touching, harm, sizes, levels, pins, moves, wires_that_stay, room):
        out[one.__name__.replace("_", "-")] = lambda f=one: f(w)
    for kind in ("wires", "orders"):
        out[f"wrong-{kind}"] = lambda k=kind: mistakes(check.mistakes()[k])
    return out
