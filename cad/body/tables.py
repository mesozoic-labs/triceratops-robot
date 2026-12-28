# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The tables in docs/expression.md, written from robot/expression.yaml, study.json and the gaps of room.py.

    python -m cad.body.tables            writes them between their marks, <!-- table: name --> and <!-- end -->
    python -m cad.body.tables --check    only says which are out of date
"""

from __future__ import annotations

import json
import math
import re
import sys
from collections.abc import Callable, Iterable
from functools import lru_cache
from statistics import median

from cad.body import room
from cad.body.posture import ROOT, expression

DOC = ROOT / "docs" / "expression.md"
E = expression()
PARTS = E["parts"]
PLANNED = {n: p for n, p in PARTS.items() if p["status"] != "option"}
STATUS = {**{d: f"decided ({d})" for d in ("D14", "D77", "D78")}, "proposed": "proposed", "option": "later, if wanted"}


@lru_cache
def study() -> dict:
    return json.loads((room.HERE / "study.json").read_text())


def table(head: Iterable[str], rows: Iterable[Iterable[str]]) -> str:
    lines = [list(head)]
    lines += [["---"] * len(lines[0]), *rows]
    return "\n".join("| " + " | ".join(str(c) for c in line) + " |" for line in lines)


def percent(*shares: float) -> str:
    return f"{100 * max(shares):.0f} %"


def sign(number: float) -> str:
    return f"{number:g}".replace("-", "−")


# --- the legs ---------------------------------------------------------------------------------------------------------

STOPS = {"f_flexion low": "front elbows are stretched", "f_flexion high": "front elbows are folded",
         "r_flexion low": "hind knees are stretched", "r_flexion high": "hind knees are folded",
         "f_ankle low": "front ankles are bent", "f_ankle high": "front ankles are bent",
         "r_ankle low": "hind ankles are bent", "r_ankle high": "hind ankles are bent",
         "f_roll low": "a front leg has swung in", "f_roll high": "a front leg has swung out",
         "r_roll low": "a hind leg has swung in", "r_roll high": "a hind leg has swung out"}
MOTIONS = (("Rise", "up +", "mm", False), ("Sink", "up -", "mm", False), ("Shift forward", "forward +", "mm", False),
           ("Shift back", "forward -", "mm", False), ("Shift sideways", "left +", "mm", True),
           ("Lean to a side", "lean +", "°", True), ("Bow, nose down", "bow +", "°", False),
           ("Look up, nose up", "bow -", "°", False), ("Turn, feet planted", "twist +", "°", True))


def reach_table() -> str:
    found, rows = study()["reach"], []
    for title, key, unit, both in MOTIONS:
        def far(v: dict) -> str:
            value = f"{abs(v['far']):.0f} mm" if unit == "mm" else f"{abs(v['far']):.1f}°"
            return ("± " if both else "") + value
        a, b = found[key], found[f"wide {key}"]
        rows.append((title, far(a), STOPS[a["stop"][0] + a["stop"][2:]], percent(a["torque"], a["simulated"]), far(b)))
    return table(("The body can", "How far", "What stops it", "Hottest drive there", "With feet 20 mm further out"),
                 rows)


def moods_table() -> str:
    from cad.body.pictures import TITLES
    return table(("Pose", "Says", "Room to the nearest limit", "Hottest drive", "Beak above the floor"), (
        (TITLES[n], E["poses"][n]["text"], f"{p['room']:.1f}°", percent(p["torque"], p["simulated"]),
         f"{p['beak_mm']} mm") for n, p in study()["poses"].items()))


MOVES = (("Startle: crouch and pull back", "startle"), ("Bow", "bow"),
         ("Shift the weight to three feet, so that a front foot is free", "shift_to_three_feet"),
         ("Stomp, from a height of 60 mm", "stomp"), ("Scrape 120 mm with a front foot", "scrape"),
         ("Breathe: one breath, 4 mm up and 4 mm down", "breathe"))


def moves_table() -> str:
    time, found = E["posture"]["time"], study()["gestures"]
    return table(("Gesture", "Time", "Peak torque, of the limit", "Peak speed, of the limit", "A foot slips"), (
        (title, f"{time[key]:g} s", percent(found[key]["torque"]), percent(found[key]["speed"]),
         f"{found[key]['slip_mm']:.0f} mm") for title, key in MOVES))


# --- the channels -----------------------------------------------------------------------------------------------------

NAMES = {"neck_pitch": "Nod", "neck_yaw": "Turn the head", "neck_roll": "**Tilt the head**", "jaw": "Open the jaw",
         "left_lid": "Close an eyelid", "left_brow": "**Turn a brow**", "tail_yaw": "Swing the tail",
         "tail_pitch": "Lift the tail"}
SERVO = {"neck_pitch": "nod_servo", "neck_yaw": "turn_servo", "neck_roll": "roll_servo", "jaw": "jaw_servo",
         "left_lid": "lid_servos", "left_brow": "brows", "tail_yaw": "tail_servos", "tail_pitch": "tail_servos"}
MODEL = {"jaw": "another hinge", "left_lid": "another axis", "left_brow": "no brows"}       # in the training model


def joints_table() -> str:
    rows = []
    for name, title in NAMES.items():
        j, s = E["joints"][name], study()["joints"][name]
        (low, high), (turn, seconds) = j["range_deg"], j["fastest"]
        was = j["model_deg"]
        needs = f"{s['weight']:.2f} + {s['friction']:.2f} + {s['push']:.2f}" if s["torque"] >= 0.01 else "under 0.01"
        both = f"`{name}`, `{name.replace('left', 'right')}`" if name.startswith("left") else f"`{name}`"
        rows.append((title, both, f"{sign(low)} to {sign(high)}°",
                     f"{sign(was[0])} to {sign(was[1])}°" if was else MODEL.get(name, "fixed"),
                     f"{turn:g}° in {seconds:g} s", f"{j['speed']}°/s", needs, f"{j['torque']:g} N·m",
                     f"{j['shock']:g} N·m" if "shock" in j else "not calculated",
                     linked(PARTS[SERVO[name]]["example"].removeprefix("ROBOTIS "))))
    return table(("Motion", "Joint", "Range", "In the training model", "Fastest gesture", "Peak speed",
                  "Weight + friction + acceleration, N·m", "Plan for", "Hardest instant", "Servo, for example"), rows)


def friction_table() -> str:
    """What the springs leave over, and the friction that has to hold it."""
    rows = []
    for name, title in NAMES.items():
        if name in E["balance"]:
            s = study()["joints"][name]
            rows.append((title.replace("*", ""), f"`{name}`", f"{s['weight']:.2f} N·m", f"{s['friction']:.2f} N·m"))
    return table(("Motion", "Joint", "Left for the friction, at most", "Friction to design for"), rows)


PINCHES = {"skull and frill, front hips": "Skull or frill against the front hips",
           "neck opening, neck": "Edge of the neck opening against the neck",
           "tail, hind hips": "Root of the tail against the hind hips"}


def pinch_table() -> str:
    found = study()["pinch"]
    rows = [(title, f"{found[key]['gap_mm']:.0f} mm", f"{round(found[key]['usual_N'], -1)} N",
             f"{round(found[key]['most_N'], -1)} N") for key, title in PINCHES.items()]
    children = [v for k, v in found["jaw"].items() if k.startswith("finger")]
    near, far = (sorted(v[k] for v in children) for k in ("reaches_mm", "push_N"))
    rows.append((f"Corner of the mouth, {near[0]} to {near[-1]} mm from the jaw's hinge", "shut",
                 f"{far[0]} N", f"{far[-1]} N"))
    rows.append(("Tip of the beak", "shut", *[f"{found['jaw']['150 mm from the hinge']['push_N']} N"] * 2))
    return table(("Where", "Closes down to", "Push, typical", "Push, at the shortest lever"), rows)


def linked(text: str) -> str:
    """The text with a link at the first mention of every part whose page the file knows."""
    for name, page in E["sources"].items():
        text = text.replace(name, f"[{name}]({page})", 1)
    return text


def _amps(parts: Iterable[dict], rail: str) -> str:
    parts = list(parts)
    typical, most = (sum(p[rail][i] for p in parts) for i in (0, 1))
    return f"{typical:.2g} / {most:.2g}" if most else "none"


def _what(part: dict) -> str:
    example = part["example"] + (f" instead of {part['instead_of']}" if part.get("instead_of") else "")
    return part["what"] + (f" ({example})" if example else "")


def channels_table() -> str:
    rows = []
    for name, c in E["channels"].items():
        for status, words in STATUS.items():
            parts = [p for p in PARTS.values() if p["channel"] == name and p["status"] == status]
            if not parts and c.get("status") != status:
                continue
            what = "; ".join(map(_what, parts)) or c["note"]
            rows.append((f"`{name}`", linked(what[0].upper() + what[1:]), f"{1000 * sum(p['kg'] for p in parts):.0f} g",
                         _amps(parts, "servo_12v"), _amps(parts, "on_5v"), c["data"],
                         f"${sum(p['usd'] for p in parts):.0f}", words))
    return table(("Channel", "What it takes (example)", "Mass", "12 V, typical / most, A", "5 V, typical / most, A",
                  "Data", "Rough cost", "Status"), rows)


# --- the reserves -----------------------------------------------------------------------------------------------------

def room_table() -> str:
    rows = []
    for name, r in room.ROOM.items():
        if r["with"] == "trunk":
            gap, leg = room.gap_to_legs(name)
            near = f"{gap:.1f} mm" if leg else "over 30 mm"
        else:
            near = f"moves with the {r['in']}"
        rows.append((f"`{name}`", r["for"][0].upper() + r["for"][1:], " × ".join(f"{b - a:g}" for a, b in r["box"]),
                     ", ".join(f"{sign(a)} to {sign(b)}" for a, b in r["box"]), near))
    return table(("Name", "Kept for", "Size, mm", "From and to along x, y, z, mm", "Nearest leg"), rows)


def sweep_table() -> str:
    """Rounded up to 5 mm."""
    rows = []
    for which in ("head", "tail"):
        low, high = room.sweep(which)
        far = (high[0], -low[0], max(high[1], -low[1]), high[2], -low[2])
        rows.append((which.capitalize(), *(f"{5 * math.ceil(f / 5)} mm" if f > 0 else "stays behind it" for f in far)))
    return table(("Moving part", "To the front", "To the back", "To each side", "Up", "Down"), rows)


def planned(place: str) -> float:
    """Kilograms that the planned parts add at a place, on top of what the training model carries there."""
    return sum(p["kg"] - p["in_model"] for p in PLANNED.values() if p["place"] == place)


def mass_table() -> str:
    still, limit, rows, used = study()["still"], study()["walking"]["limit_kg"], [], 0.0
    for place, m in E["mass"]["places"].items():
        if not m["most"]:
            continue
        worst = min(v for v in still[place].values() if not isinstance(v, str))
        used += planned(place)
        stands = still[place]["standing"]
        rows.append((place.capitalize(), m["what"], f"**{m['most']:.2f} kg**", f"{planned(place):.2f} kg",
                     f"{m['most'] - planned(place):.2f} kg", f"{stands} kg", f"{worst} kg",
                     *(f"{limit[place][gait]} kg" for gait in ("walk", "brisk", "trot"))))
    most = E["mass"]["most"]
    rows.append(("Together", "", f"**{most:.2f} kg**", f"{used:.2f} kg", f"{most - used:.2f} kg", *[""] * 5))
    return table(("Place", "What counts", "Reserve", "Planned parts take", "Left for you", "Limit: standing",
                  "worst pose", "crawl", "brisk walk", "trot"), rows)


def walking_table() -> str:
    rows = []
    for name in ("nothing", "the whole reserve", "only head and front", "only tail and back"):
        r = study()["walking"]["runs"][name]
        hottest = [f"{100 * median(r[gait]):.0f} %, at worst {100 * max(r[gait]):.0f} %"
                   for gait in ("walk", "brisk", "trot")]
        rows.append((name.capitalize(), f"{r['kg']:.2f} kg", f"{r['center_mm'][0]:.0f} mm", *hottest))
    return table(("Added", "Whole robot", "Center of mass ahead of the middle", "Crawl, 0.09 m/s",
                  "Brisk walk, 0.25 m/s", "Trot, 0.25 m/s"), rows)


KEYS = {"SERVO_12V": "servo_12v", "ON_5V": "on_5v"}


def drawn(rail: str, port: str) -> tuple[float, float]:
    """Typical and highest current of the planned parts at a port. Nothing planned uses ON_12V."""
    parts = [p[KEYS[rail]] for p in PLANNED.values() if p["port"] == port] if rail in KEYS else []
    return sum(p[0] for p in parts), sum(p[1] for p in parts)


def power_table() -> str:
    rows = []
    for rail, r in E["power"]["rails"].items():
        for port, q in r["ports"].items():
            typical, most = drawn(rail, port)
            rows.append((f"`{rail}`", port, f"{q['amps']:g} A", f"{q['fuse']:g} A", f"{typical:.2f} A", f"{most:.2f} A",
                         "off" if r["stop"] == "off" else "stays on"))
    return table(("Rail", "To", "At most", "Fuse", "Planned parts, typical", "All of them at once", "After a stop"),
                 rows)


PINS = {"SERVO_12V": "12 V for everything that moves. A stop takes it", "0V_SERVO": "its return, a wire of its own",
        "ON_5V": "5 V for eyes, light, sound, touch and controllers. Stays on",
        "0V": "return of everything that stays on", "ON_12V": "12 V that stays on. Connected at the back port only",
        **{f"SPARE_{n}": "spare wire, ends on a header beside the Teensy, not connected there" for n in (1, 2, 3)}}


def pins_table() -> str:
    by_name: dict[str, list[int]] = {}
    for n, name in E["ports"]["connector"]["pins"].items():
        by_name.setdefault(name, []).append(n)
    return table(("Contact", "Name", "What it is"),
                 ((", ".join(map(str, n)), f"`{name}`", PINS[name]) for name, n in by_name.items()))


def teensy_table() -> str:
    pins = E["data"]["teensy_pins"]
    return table(("Teensy pin", "Signal", "Leads to"), (
        (pins["touch_sda"], "`Wire1` data", "I2C socket for touch sensors, 3.3 V"),
        (pins["touch_scl"], "`Wire1` clock", "the same socket"),
        (pins["light_1"], "`light_1`", "light output 1: level shifter to 5 V, 330 Ω, 3-pin plug"),
        (pins["light_2"], "`light_2`", "light output 2, the same"),
        (pins["servo_hold"], "`servo_hold`", "small MOSFET that holds `SERVO_EN` at 0 V"),
        (", ".join(map(str, E["data"]["teensy_spare"])), "free", "header with 3.3 V, 5 V and 0 V, every pin labeled")))


def options_table() -> str:
    rows = []
    for p in PARTS.values():
        if p["status"] == "option":
            left = E["mass"]["places"][p["place"]]["most"] - planned(p["place"])
            what = p["what"]
            rows.append((what[0].upper() + what[1:], p["place"], f"{1000 * p['kg']:.0f} g of {1000 * left:.0f} g",
                         _amps([p], "servo_12v"), _amps([p], "on_5v"), f"about ${p['usd']:.0f}"))
    return table(("Later option", "Place", "Mass, of what is left there", "12 V, A", "5 V, A", "Rough cost"), rows)


WISHES = ("head_touch", "back_touch", "mood_light")                        # proposed, but the rest works without them


def cost_table() -> str:
    def total(want: Callable[[str, dict], bool]) -> str:
        return f"${sum(p['usd'] for n, p in PARTS.items() if want(n, p)):,.0f}"
    return table(("Parts", "Rough cost, without tax and shipping"), (
        ("Decided: servos, eyes with moving pupils, voice and frill lights",
         total(lambda n, p: p["status"].startswith("D"))),
        ("Proposed, and needed for them: bearings, stops, clutches, breakaway, controllers, cables, supply",
         total(lambda n, p: p["status"] == "proposed" and n not in WISHES)),
        ("Proposed: touch, light on the back", total(lambda n, p: n in WISHES)),
        ("**Together**", f"**{total(lambda n, p: n in PLANNED)}**"),
        ("Later options, not counted", total(lambda n, p: n not in PLANNED))))


TABLES: dict[str, Callable[[], str]] = {
    "reach": reach_table, "moods": moods_table, "moves": moves_table, "joints": joints_table,
    "friction": friction_table, "pinch": pinch_table, "channels": channels_table, "room": room_table,
    "sweep": sweep_table, "mass": mass_table,
    "walking": walking_table, "power": power_table, "pins": pins_table, "teensy": teensy_table,
    "options": options_table, "cost": cost_table}


def write(check: bool = False) -> list[str]:
    """Fills the document. Returns the names of the tables that were out of date."""
    text, stale = DOC.read_text(), []

    def fill(match: re.Match) -> str:
        new = f"<!-- table: {match[1]} -->\n{TABLES[match[1]]()}\n<!-- end -->"
        if new != match[0]:
            stale.append(match[1])
        return new
    new = re.sub(r"<!-- table: ([\w-]+) -->\n.*?<!-- end -->", fill, text, flags=re.S)
    if stale and not check:
        DOC.write_text(new)
    return stale


def main() -> None:
    check = "--check" in sys.argv
    stale = write(check)
    print(("Out of date: " if check else "Written: ") + ", ".join(stale) if stale else "All tables are up to date.")
    if check and stale:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
