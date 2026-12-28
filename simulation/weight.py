# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Writes the tables of hardware/triceratops_build/LOADS_AND_WEIGHT.md and draws its pictures.

    python -m simulation.weight                         tables and pictures
    python -m simulation.weight --check                 only says which tables are out of date
    python -m simulation.weight --collect FOLDER ...    takes over new walks and stumbles first

A FOLDER holds what causes.py and stumbles.py in to_main/measure/ have written, one file for each robot. What the page
needs from them goes into loads_and_weight/results.json. Weights and places come from robot/bodies.yaml and trunks.yaml.

The pictures need matplotlib, and --collect needs the CAD packages (cad/requirements.txt has both): the calculation of
the motor rig says how much less a motor can give in the leg than on the rig, because the leg cools it worse.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from robot.definition import load
from simulation import events
from simulation.poses import EXPRESSION, GESTURES, LEGS, MODEL, NAMED, PLACES, fill, load_model, planned, whole_reserve

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / "hardware/triceratops_build/LOADS_AND_WEIGHT.md"
FOLDER = PAGE.parent / "loads_and_weight"
RESULTS, TRUNKS = FOLDER / "results.json", ROOT / "simulation/to_main/measure/trunks.yaml"
PAGES = (PAGE, ROOT / "docs/expression.md")
MARK = re.compile(r"(<!-- made by simulation/weight\.py: ([\w-]+) -->\n)(.*?)(<!-- end: \2 -->)", re.S)

DATA = load()
RATED = {"X4": 7.5, "X6": 12.0}                     # N·m: load 1.00 of a walk
MAKER = {"X4": 8.0, "X6": 12.0}                     # N·m that the maker's paper promises for long at slow speeds
ROOM, RISE = 30.0, 71.0                             # °C of a warm room. K that a motor gets warmer on the rig at MAKER
WARN, STOP = (float(DATA["temperature_c"][name]) for name in ("warn", "limit"))
OFTEN = 0.95                                        # 19 of 20 walks have to stay below WARN
RHYTHM = 0.75                                       # the least evenness of the steps that mesozoic-labs lets pass
FEET = 520.0                                        # mm from the hind to the front hips, and so to the feet
HEIGHT = 285.0                                      # mm from the floor to the center of mass of a standing robot
PANEL, SETS = 54, (3042, 5000, 7000)                # walks in a set, and the first number of each set, see causes.py
DISTURBED = 24                                      # walks with each error or disturbance
STUMBLES = 16                                       # walks over bars: eight over each of two heights
JOINTS = {"hind knee": (8, 11), "hind hip": (7, 10), "front hip": (1, 4), "front knee": (2, 5)}      # in a record

FLAT = ("follow", "locomote")                       # the walks that count: a flat floor, and nothing goes wrong
UNDER = {"payload-2kg": "2 kg more on its back", "zero-1": "zero points of the joints wrong by up to 1°",
         "stiffness-60": "motors that hold their place only 60 % as stiffly", "top-speed": "its highest speed all the time",
         "push-1": "a hard push from any side every 5 s", "rolling-6deg": "hills and hollows, up to 6° steep",
         "bumps-10mm": "bumps of 10 mm", "bumps-20mm": "bumps of 20 mm"}      # the names of bench.py in to_main/measure/
FILLS = {"empty": "nothing", "planned": "the planned parts", "full": "everything", "tail-and-back": "only tail and back",
         "head-only": "only the head"}
LIGHTER_COSTS = 530                                 # $: two contactors and one circuit board, estimated, see trunks.yaml
BUDGET, LIGHTER, CHOSEN = "new", "new, trunk with lighter electric parts", "new, trunk with today's electric parts"
IN_A_HEAVY_BODY = " in a heavy body"                # of 2.05 instead of 0.80 kg, see trunks.yaml
HEAVY = CHOSEN + IN_A_HEAVY_BODY
HIND_X6, FRONT_X4 = ", X6 at the hind knees", ", X4 at the front elbows"
ELECTRIC = {BUDGET: "as light as the budget", LIGHTER: "chosen, two of them lighter", CHOSEN: "chosen",
            HEAVY: "chosen, in a body of 2.05 kg"}
MOTORS = {"": ("X6", "X4"), FRONT_X4: ("X4", "X4"), HIND_X6: ("X6", "X6")}      # front and hind knees
AT = ", center of mass {:g} mm ahead"               # the end of a robot's name in causes.py
BEST, BEST_X4 = 26, 24                              # mm ahead at which the robots are compared, X4 in front: see rule_table
MADE_FOR = 20.4                                     # kg: the heaviest robot that the hind leg is good for (cad/leg)
WINDOW = EXPRESSION["mass"]["center_ahead"]         # mm ahead: the rule for whoever builds or changes the robot
WINDOW_X4 = (22, 26)                                # the same with an X4 at the front knees
POSES = {"stand": "Standing still", "greeting_bow": "Bow", "play_bow": "Play bow", "look_up": "Look up", "lean_in": "Lean in",
         "paw": "Give a paw", "eat_from_hand": "Eat from a hand"}          # the others are called as in expression.yaml


# --- what was simulated -----------------------------------------------------------------------------------------------

def balanced(name: str) -> str:
    """The name of this robot with its center of mass where it belongs."""
    return name + AT.format(BEST_X4 if FRONT_X4 in name else BEST)


def drive_at(joint: str, name: str) -> str:
    """Which drive turns this joint in a robot of this name."""
    larger = {"front knee": "X4 at the front elbows" not in name, "hind knee": "X6 at the hind knees" in name}
    return "X6" if larger.get(joint) else "X4"


def _walks(rows: list[dict]) -> dict:
    """One robot, one set of walks. `each` has a row for every walk: the mm ahead that its own robot really had (each one
    is drawn a little heavier or lighter than meant), the load of the hottest drive at each of JOINTS in thousandths, and
    the rhythm in hundredths, or null if the robot hardly stepped."""
    loads = np.array([w["load"] for w in rows])
    loads = np.stack([loads[:, at].max(axis=1) for at in JOINTS.values()], axis=1)
    rhythm = [None if w["alternation"] != w["alternation"] else round(100 * w["alternation"]) for w in rows]
    under = {"under": rows[0]["panel"]} if rows[0]["panel"] not in FLAT else {}
    return {"name": rows[0]["variant"], "fill": rows[0]["mass"], "first": int(rows[0]["seed"]), **under,
            "kg": round(rows[0]["kg"], 2), "mm": round(rows[0]["ahead_mm"], 1), "pass": sum(w["passed"] for w in rows),
            "fall": sum(not w["survived"] for w in rows),
            "each": [[round(w["drawn_mm"], 1), *(round(1000 * float(x)) for x in four), even]
                     for w, four, even in zip(rows, loads, rhythm)]}


def _stumbles(rows: list[dict]) -> dict:
    """One robot, all its walks over bars: mean of the hardest hit of each walk, and the hardest of all."""
    gear, foot = (np.array([w[key] for w in rows]) for key in ("gear_nm", "foot_n"))
    joints = {"front hip roll": (0, 3), "front hip pitch": (1, 4), "front knee": (2, 5),
              "hind hip roll": (6, 9), "hind hip pitch": (7, 10), "hind knee": (8, 11)}
    hits = {name: gear[:, at].max(axis=1) for name, at in joints.items()}
    hits |= {"front foot": foot[:, :2].max(axis=1), "hind foot": foot[:, 2:].max(axis=1)}
    return {"name": rows[0]["variant"], "fill": rows[0]["mass"], "kg": round(rows[0]["kg"], 2),
            "mm": round(rows[0]["ahead_mm"], 1), "bars": sorted({w["bars_mm"] for w in rows}),
            "gear": rows[0]["gear"], "walks": len(rows), "fall": sum(w["fell_s"] is not None for w in rows),
            "hits": {name: [round(float(x)) for x in (hit.mean(), hit.max())] for name, hit in hits.items()}}


def _in_the_leg() -> dict[str, dict[str, float]]:
    """What a drive can give for long in the leg, as a share of what it gives on the rig."""
    from cad.rig import calc

    cools = json.loads((ROOT / "cad/leg/heat.json").read_text())["cools"]
    calc.LEG = {joint: calc.LEG.get(joint, {}) | {drive: tuple(pair) for drive, pair in rows.items()}
                for joint, rows in cools.items()}
    return {joint: {drive: round(calc.on_the_leg("hind knee" if joint.endswith("knee") else "hip pitch", drive)[0], 4)
                    for drive in (("X4", "X6") if joint.endswith("knee") else ("X4",))} for joint in JOINTS}


def _events(name: str, fill: str) -> dict:
    """Everything but walks and stumbles, rounded. `load`: of the hottest drive at each of JOINTS, in thousandths."""
    kg = filled(fill)
    return {"name": name, "fill": fill, "kg": round(float(events.robot(kg, name)[0].body_mass.sum()), 2), "events": {
        event: {key: [round(row[key][0], 1), row[key][1]] for key in ("drive", "stop", "foot")}
        | {"load": [round(1000 * float(row["loads"][list(at)].max())) for at in JOINTS.values()]}
        for event, row in events.measure(kg, name).items()}}


def collect(folders: Iterable[Path]) -> None:
    walked, stumbled, models = [], [], set()
    for path in sorted(p for folder in folders for p in Path(folder).glob("*.jsonl")):
        rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]
        models |= {row["model"] for row in rows}
        bars = bool(rows) and "gear_nm" in rows[0]
        if not rows or len(rows) != (STUMBLES if bars else PANEL if rows[0]["panel"] in FLAT else DISTURBED):
            continue                                # it has not finished
        if bars:
            stumbled.append(_stumbles(rows))
        else:
            walked.append(_walks(rows))
    if len(models) != 1:
        raise SystemExit(f"These results come from different models: {', '.join(sorted(models))}")
    gestures = [_events(balanced(name), "full") for name in (BUDGET, CHOSEN, CHOSEN + FRONT_X4)]
    lines = [f' "model": {json.dumps(models.pop())}', f' "in_the_leg": {json.dumps(_in_the_leg())}']
    for kind, rows in (("walks", walked), ("stumbles", stumbled), ("events", gestures)):
        rows.sort(key=lambda r: (r.get("under", ""), r["name"], r["fill"], r.get("first", 0)))
        lines.append(f' "{kind}": [\n' + ",\n".join("  " + json.dumps(row, separators=(",", ":")) for row in rows) + "\n ]")
    FOLDER.mkdir(exist_ok=True)
    RESULTS.write_text("{\n" + ",\n".join(lines) + "\n}\n", encoding="utf-8")


@lru_cache
def results() -> dict:
    return json.loads(RESULTS.read_text(encoding="utf-8"))


def warm(torque, joint: str, drive: str, holds: float = 1.0):
    """°C of a motor that gives this torque for long in the leg, in a warm room. `holds`: which share of what its maker
    promises it holds on the rig."""
    return ROOM + RISE * (torque / results()["in_the_leg"][joint][drive] / (holds * MAKER[drive])) ** 2


def hottest(load: np.ndarray, name: str, holds: float = 1.0, rod: float = 1.0, only: str = "") -> tuple[np.ndarray, np.ndarray]:
    """°C of the warmest motor in the legs of the robot with this name, and at which of JOINTS it sits, for loads in rows of
    four. `rod`: how much more torque a knee needs than counted here. `only`: just the motors of this kind."""
    degrees = [warm(load[..., i] * RATED[drive] * (rod if "knee" in joint else 1.0), joint, drive, holds)
               if drive.endswith(only) else np.zeros(load.shape[:-1])
               for i, joint in enumerate(JOINTS) for drive in [drive_at(joint, name)]]
    return np.max(degrees, axis=0), np.argmax(degrees, axis=0)


@dataclass(frozen=True)
class Robot:
    """One robot and all its walks."""
    name: str
    kg: float
    mm: float                                       # center of mass ahead of the middle between the hips
    passed: int
    fell: int
    own: np.ndarray                                 # the same as mm, for the robot of each walk
    load: np.ndarray                                # of each walk at each of JOINTS
    rhythm: np.ndarray

    def degrees(self, **options) -> np.ndarray:
        """°C of the warmest motor of a leg in every walk. The options are those of hottest()."""
        return hottest(self.load, self.name, **options)[0]

    def must_hold(self, drive: str) -> float:
        """N·m that a motor of this kind has to hold on the rig, so that 19 of 20 walks stay below the warning."""
        return MAKER[drive] * float(np.sqrt((np.quantile(self.degrees(only=drive), OFTEN) - ROOM) / (WARN - ROOM)))


def three(degrees: np.ndarray) -> tuple[str, str, str]:
    """The average walk, what 19 of 20 walks stay below, and the worst walk."""
    return tuple(f"{value:.0f} °C" for value in (degrees.mean(), np.quantile(degrees, OFTEN), degrees.max()))


@lru_cache
def walks(name: str, fill: str = "full", first: int = 0, under: str = "") -> Robot | None:
    """One robot with all its walks, or only with the set that begins with this number, or those under one of UNDER."""
    sets = [r for r in results()["walks"] if (r["name"], r["fill"], r.get("under", "")) == (name, fill, under)
            and first in (0, r["first"])]
    if not sets:
        return None
    each = np.vstack([np.array(r["each"], dtype=float) for r in sets])
    return Robot(name, sets[0]["kg"], sets[0]["mm"], sum(r["pass"] for r in sets), sum(r["fall"] for r in sets),
                 each[:, 0], each[:, 1:5] / 1000, each[:, 5] / 100)


# --- the weight and where it sits -------------------------------------------------------------------------------------

GROUPS = {                                          # rows of a trunk that belong together
    "Body: one closed box, with ports, skids and handles": ("chassis_box",),
    "Battery with its holder": ("battery_with_holder",),
    "Power and safety": ("battery_monitor", "converters", "power_board_and_clamp",
                         "relays_contactors_supervisor_receiver", "harness_and_screws_of_the_power"),
    "Computer, boards, camera, sensors": ("computer", "control_board", "sensors", "oak_d_lite"),
    "Cooling": ("cooling",), "Wires, along the legs too": ("wiring",),
    "Shell, skin and bumpers of the body": ("shell_skin_and_bumpers",),
    "Held back for surprises": ("held_back_for_surprises",)}


def group(body: str, part: dict) -> str:
    leg, name = body[:3] in {f"{leg}_" for leg in LEGS}, part["name"]
    if part.get("id") in RATED:
        return "Motors in the legs" if leg else "Motors that swing the legs sideways, at the hips"
    if leg:
        return "Skin on the legs" if name.endswith("limb_cover") else "Four legs, without motors"
    if body == "torso" and name[:3] in {f"{leg}_" for leg in LEGS}:
        return "Four hip modules, without motors"
    if body == "tail" or "tail" in name:
        return "Tail with its motors"
    return next((g for g, names in GROUPS.items() if name in names), "Head and neck")


@lru_cache
def weights() -> dict[str, dict]:
    """Kilograms of every group, how much of it is known, estimated or an aim, and how far ahead it lies (mm)."""
    model = load_model()
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    middle = np.mean([data.xpos[model.body(f"{leg}_roll_yoke").id] for leg in LEGS], axis=0)
    bodies = yaml.safe_load((ROOT / "robot/bodies.yaml").read_text(encoding="utf-8"))["bodies"]
    chosen = yaml.safe_load(TRUNKS.read_text(encoding="utf-8"))["with today's electric parts"]
    out: dict[str, dict] = {}
    for body, entry in bodies.items():
        frame = model.body(body).id
        for part in entry["parts"]:
            row = out.setdefault(group(body, part), {"known": 0.0, "estimated": 0.0, "aim": 0.0, "chosen": 0.0, "mm": 0.0})
            at = data.xpos[frame] + data.xmat[frame].reshape(3, 3) @ np.array(part["at"]) - middle
            row[part["budget"]] += part["kg"]
            row["chosen"] += chosen.get(part["name"], part["kg"]) if part["budget"] == "aim" else part["kg"]
            row["mm"] += 1000 * at[0] * part["kg"]
    for row in out.values():
        row["kg"] = row["known"] + row["estimated"] + row["aim"]
        row["mm"] /= row["kg"]
    return out


def filled(name: str) -> dict[str, float]:
    """Kilograms at each place of the mass reserve, for a name of FILLS."""
    most = whole_reserve()
    places = {"tail-and-back": ("back", "tail"), "head-only": ("head",), "full": PLACES, "empty": ()}
    return planned() if name == "planned" else {p: most[p] if p in places[name] else 0.0 for p in PLACES}


def center(model: mj.MjModel) -> float:
    """How many mm the center of mass lies ahead of the middle between front and hind hips, all joints at zero."""
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    middle = np.mean([data.xpos[model.body(f"{leg}_roll_yoke").id] for leg in LEGS], axis=0)
    return 1000 * float((model.body_mass @ data.xipos / model.body_mass.sum() - middle)[0])


def aim(name: str) -> dict:
    rows = yaml.safe_load((ROOT / "simulation/trunk_aims.yaml").read_text(encoding="utf-8"))
    return next(row for row in rows if row["name"] == name)


@lru_cache
def balance(fill: str) -> tuple[float, float, float]:
    """kg of the robot, mm ahead with the battery where trunk_aims.yaml has it, and mm for each mm of battery."""
    model = load_model(**filled(fill))
    kg = float(model.body_mass.sum())
    return kg, center(model), aim("battery_with_holder")["kg"] / kg


def battery_for(fill: str, mm: float) -> float:
    """Where the middle of the battery has to stand, in mm ahead of the middle between the hips."""
    _, now, lever = balance(fill)
    return aim("battery_with_holder")["at"][0] + (mm - now) / lever


# --- tables -----------------------------------------------------------------------------------------------------------

def table(head: Iterable[str], rows: Iterable[Iterable[str]]) -> str:
    head = list(head)
    return "\n".join("| " + " | ".join(line) + " |" for line in (head, ["---"] * len(head), *map(list, rows)))


def span(values: Iterable[float], digits: int = 1) -> str:
    """"20.1 to 20.5", or one number if both are the same."""
    low, high = (f"{v:.{digits}f}" for v in (min(values), max(values)))
    return low if low == high else f"{low} to {high}"


def dollars(electric: str, motors: str) -> int:
    """What a robot costs more than the plan, which has X6 in front and X4 behind."""
    rows = yaml.safe_load((ROOT / "cad/rig/prices.yaml").read_text(encoding="utf-8"))["drives"]
    price = {kind: next(r["price"] for r in rows if r["parts"][0].startswith(f"RMD-{kind}")) for kind in RATED}
    return LIGHTER_COSTS * (electric == LIGHTER) + 2 * sum(price[drive] for drive in MOTORS[motors]) - 2 * (price["X6"] + price["X4"])


def money(more: int) -> str:
    return f"about ${abs(more):,} {'more' if more > 0 else 'less'}" if more else "as planned"


def choice_table() -> str:
    """Electric parts and motors at the knees, everything on board, the cheapest first."""
    rows = []
    for electric, motors in sorted(((e, m) for e in (CHOSEN, LIGHTER) for m in MOTORS), key=lambda c: dollars(*c)) + [
            (BUDGET, ""), (BUDGET, FRONT_X4)]:
        if robot := walks(balanced(electric + motors)):
            heavy, cost = " \\*" * (robot.kg > MADE_FOR + 0.05), money(dollars(electric, motors)) if electric != BUDGET else ""
            rough = walks(balanced(electric + motors), under="bumps-10mm")
            rows.append((" / ".join(MOTORS[motors]), ELECTRIC[electric], cost, f"{robot.kg:.1f} kg{heavy}",
                         f"**{robot.must_hold('X4'):.1f} N·m**", *three(robot.degrees())[:2],
                         three(rough.degrees())[0] if rough else "not simulated"))
    return table(("Motors at the front / hind knees", "Electric parts", "Costs", "Robot", "An X4 must hold on the rig",
                  "Average walk", "19 of 20 walks stay below", "Average walk over bumps of 10 mm"), rows)


def body_table() -> str:
    """The same choices with a body that weighs 2.05 kg instead of 0.80, see trunks.yaml."""
    rows = []
    for electric, motors in sorted(((e, m) for e in (CHOSEN, LIGHTER) for m in MOTORS), key=lambda c: dollars(*c)):
        if robot := walks(balanced(electric + IN_A_HEAVY_BODY + motors)):
            rows.append((" / ".join(MOTORS[motors]), ELECTRIC[electric], f"{robot.kg:.1f} kg" + " \\*" * (robot.kg > MADE_FOR + 0.05),
                         f"**{robot.must_hold('X4'):.1f} N·m**", *three(robot.degrees())[:2]))
    return table(("Motors at the front / hind knees", "Electric parts", "Robot in a body of 2.05 kg", "An X4 must hold on the rig",
                  "Average walk", "19 of 20 walks stay below"), rows)


def sure_table() -> str:
    """What could still change the result: one thing at a time, for four robots with everything on board."""
    robots = {"X4 / X4, chosen": CHOSEN + FRONT_X4, "X6 / X4, chosen": CHOSEN, "X6 / X6, chosen": CHOSEN + HIND_X6,
              "X6 / X4, budget": BUDGET}

    def row(words: str, extra: str = "", first: int = 0, **options) -> tuple[str, ...]:
        found = [walks(balanced(name + extra), first=first) for name in robots.values()]
        return (words, *(", ".join(three(robot.degrees(**options))[1:]) if robot else "not simulated" for robot in found))
    return table(("What is different", *robots), [
        row("Nothing: all walks, as above"),
        *(row(f"Only walks {i * PANEL + 1} to {(i + 1) * PANEL}", first=first) for i, first in enumerate(SETS)),
        row("The first 54, and heavy rotors in every X4 (0.106 instead of 0.039 kg·m²)", ", heavy rotors"),
        row("The rod of a knee loses 20 % instead of 10", rod=0.9 / 0.8),
        row("The motors hold 10 % less than their makers promise", holds=0.9), row("They hold 10 % more", holds=1.1)])


def conditions_table() -> str:
    """The same robots when something goes wrong, or the ground is not flat."""
    robots = {"X4 / X4, chosen": CHOSEN + FRONT_X4, "X6 / X4, chosen": CHOSEN, "X6 / X4, budget": BUDGET}

    def cell(robot: Robot | None) -> str:
        if not robot:
            return "not simulated"
        fell = f", {robot.fell} fell" if robot.fell else ""
        return f"{robot.degrees().mean():.0f} °C, {robot.passed} of {len(robot.own)}{fell}"
    rows = [("Nothing: the walks above", *(cell(walks(balanced(name))) for name in robots.values()))]
    return table(("What it has to cope with", *robots), rows + [
        (words[0].upper() + words[1:], *(cell(walks(balanced(name), under=under)) for name in robots.values()))
        for under, words in UNDER.items()])


def heaviest(motors: str, holds: float) -> float:
    """kg of a robot with everything on board that stays inside the limits, if its X4 hold so many N·m on the rig: a
    straight line through the robots that walked."""
    robots = [r for electric in ELECTRIC if (r := walks(balanced(electric + motors)))]
    slope, start = np.polyfit([r.kg for r in robots], [r.must_hold("X4") for r in robots], 1)
    return (holds - start) / slope


def allowed_table() -> str:
    return table(("An X4 holds on the rig", "Robot with X6 in front", "Robot with X4 in front"),
                 [(f"{holds:.1f} N·m", *(f"{heaviest(motors, holds):.1f} kg" for motors in ("", FRONT_X4)))
                  for holds in (9.0, 8.5, 8.0, 7.5, 7.0)])


# --- tables of the balance --------------------------------------------------------------------------------------------

def places(fill: str, motors: str = "") -> list[Robot]:
    """The robot of the budget with its center of mass here and there."""
    only = re.compile(re.escape(BUDGET + motors) + r", center of mass [\d.]+ mm ahead")
    names = {r["name"] for r in results()["walks"] if r["fill"] == fill and only.fullmatch(r["name"])}
    return sorted((walks(name, fill) for name in names), key=lambda robot: robot.mm)


@lru_cache
def own_places(motors: str = "") -> np.ndarray:
    """Every walk of the budget's robot: mm ahead that its own robot had, °C of its warmest motor, and its rhythm."""
    return np.hstack([(r.own, r.degrees(), r.rhythm) for fill in FILLS for r in places(fill, motors)])


def rule_table() -> str:
    """How many walks get hot or lose their rhythm, by the balance that each robot really had."""
    ends = [-np.inf, 20, 22, 24, 26, 28, 30, 32, np.inf]
    rows = []
    for start, end in zip(ends, ends[1:]):
        row = [f"less than {end:g}" if start == -np.inf else f"{start:g} or more" if end == np.inf else f"{start:g} to {end:g}"]
        for motors, (low, high) in (("", WINDOW), (FRONT_X4, WINDOW_X4)):
            mm, degrees, rhythm = own_places(motors)
            here = (mm >= start) & (mm < end)
            if here.sum() < 20:
                row += ["", ""]
                continue
            bold = "**" * (low <= start and end <= high)
            row += [f"{bold}{100 * share.mean():.0f} %{bold}" for share in (degrees[here] > WARN, rhythm[here] < RHYTHM)]
        rows.append(row)
    return table(("Center of mass, mm ahead", f"X6 in front: a motor above {WARN:.0f} °C", "the rhythm is lost",
                  f"X4 in front: a motor above {WARN:.0f} °C", "the rhythm is lost"), rows)


def signed(mm: float) -> str:
    return f"{mm:+.0f} mm".replace("-", "−")


def battery_table() -> str:
    rows = []
    for fill, words in FILLS.items():
        kg, now, _ = balance(fill)
        rows.append((words, f"{kg:.1f} kg", f"{now:.0f} mm", *(signed(battery_for(fill, mm)) for mm in WINDOW)))
    return table(("On board for expression", "Robot", "Center of mass ahead with the battery at "
                  f"{signed(aim('battery_with_holder')['at'][0])}", *(f"Battery for {mm:g} mm" for mm in WINDOW)), rows)


def budget_table() -> str:
    how = {"known": "drawn, or from a maker", "estimated": "estimated", "aim": "aim: nobody has designed it"}
    rows = [(name, f"{row['kg']:.2f}", f"{row['mm']:.0f}", " and ".join(how[k] for k in how if row[k] > 0.05),
             f"{row['chosen']:.2f}" if abs(row["chosen"] - row["kg"]) > 0.004 else "")
            for name, row in sorted(weights().items(), key=lambda x: -x[1]["kg"])]
    empty, chosen = (sum(row[key] for row in weights().values()) for key in ("kg", "chosen"))
    fills = {fill: sum(filled(fill).values()) for fill in ("planned", "full")}
    rows += [("**The robot without anything for expression**", f"**{empty:.2f}**", f"{balance('empty')[1]:.0f}", "",
              f"**{chosen:.2f}**"),
             ("Planned for expression", f"{fills['planned']:.2f}", "", "estimated", ""),
             ("**The robot that walks here**", f"**{empty + fills['planned']:.2f}**", f"{balance('planned')[1]:.0f}", "",
              f"**{chosen + fills['planned']:.2f}**"),
             ("Rest of the reserve", f"{fills['full'] - fills['planned']:.2f}", "", "room for more", ""),
             ("**Everything on board**", f"**{empty + fills['full']:.2f}**", f"{balance('full')[1]:.0f}", "",
              f"**{chosen + fills['full']:.2f}**")]
    return table(("", "kg", "mm ahead", "How sure", "With the electric parts that are chosen so far"), rows)


def held(robot: dict) -> dict[str, tuple[float, str]]:
    """°C of the warmest motor if this robot stood, or held one of its poses, for more than half an hour, and where it sits."""
    out = {}
    for pose in ("stand", *NAMED):
        if pose in robot["events"]:                                         # it cannot take one of the poses yet
            degrees, at = hottest(np.array(robot["events"][pose]["load"]) / 1000, robot["name"])
            out[pose] = float(degrees), list(JOINTS)[int(at)]
    return out


def poses_table() -> str:
    robots = [held(robot) for robot in results()["events"]]
    heads = [f"{robot['kg']:.1f} kg, {drive_at('front knee', robot['name'])} at the front knees" for robot in results()["events"]]
    return table(("Pose", *heads), [
        (POSES.get(pose, pose.capitalize()), *("{:.0f} °C, {}".format(*robot[pose]) for robot in robots))
        for pose in robots[0]])


def events_table() -> str:
    """What the legs bear when the robot does not walk."""
    poses = tuple(gesture for gesture in GESTURES if gesture not in ("stand", "sit"))
    names = {"stands still": ("stand",), "holds its hardest pose": poses, "sits down and stands up": ("sit", "stand up"),
             "is let go 60 mm above the floor": ("let go 60 mm above the floor",),
             "loses its power": ("power fails", "power fails while it stands tall")}
    rows = []
    for words, parts in names.items():
        for robot in results()["events"][1:]:
            drive, stop, foot = (max(robot["events"][part][key] for part in parts) for key in ("drive", "stop", "foot"))
            warmest = max((degrees for pose, degrees in held(robot).items() if pose in parts), default=None)
            rows.append((f"It {words}", f"{robot['kg']:.1f} kg, {drive_at('front knee', robot['name'])}",
                         "{:.0f} °C, {}".format(*warmest) if warmest else "",
                         "{:.0f} N·m, {}".format(*drive) if drive[0] else "none",
                         "{:.0f} N·m, {}".format(*stop) if stop[0] >= 0.5 else "none", "{:.0f} N, {}".format(*foot)))
    return table(("The robot", "Weight, front knees", "Warmest motor if it lasts for long", "Hardest pull of a drive",
                  "Hardest push on a stop", "Hardest push on a foot"), rows)


def today_table() -> str:
    """The reserve filled in different ways, with the battery where trunk_aims.yaml has it."""
    rows = []
    for fill, words in FILLS.items():
        kg, mm, _ = balance(fill)
        robot = min(places(fill), key=lambda r: abs(r.mm - mm), default=None)
        if robot and abs(robot.mm - mm) < 0.6:
            rows.append((words[0].upper() + words[1:], f"{kg:.1f} kg", f"{mm:.0f} mm", f"{robot.passed} of {len(robot.own)}",
                         *three(robot.degrees())))
    return table(("Added", "Whole robot", "Center of mass ahead of the middle", "Walks that pass", "Warmest motor: average walk",
                  "19 of 20 walks stay below", "Worst walk"), rows)


def ahead(front: float, hind: float, apart: float = FEET) -> float:
    """mm from the middle between the feet to the center of mass, from what front and hind feet carry."""
    return apart / 2 * (front - hind) / (front + hind)


def scales_table() -> str:
    kg = balance("planned")[0]
    front = kg * (0.5 + BEST / FEET)
    hind, height = kg - front, HEIGHT / 1000
    step, wrong = 0.05, 0.2
    rows = [("Each scale shows steps of 0.1 kg", ahead(front + step, hind - step) - BEST),
            (f"One scale shows {wrong} kg too much, the other {wrong} kg too little", ahead(front + wrong, hind - wrong) - BEST),
            ("The same, but the scales have changed places, and you take the mean of both results",
             (ahead(front + wrong, hind - wrong) + ahead(front - wrong, hind + wrong)) / 2 - BEST),
            ("L is measured 5 mm too long", ahead(front, hind, FEET + 5) - BEST),
            ("One scale stands 5 mm higher than the other", 5 / FEET * 1000 * height)]
    return table(("What is wrong", "The result is wrong by"), [(what, f"{abs(mm):.1f} mm") for what, mm in rows])


def hits_table() -> str:
    names = {CHOSEN + FRONT_X4: "X4 / X4, chosen", CHOSEN: "X6 / X4, chosen", CHOSEN + HIND_X6: "X6 / X6, chosen",
             HEAVY: "X6 / X4, chosen, in a body of 2.05 kg", BUDGET: "X6 / X4, budget",
             CHOSEN + FRONT_X4 + ", heavy rotors": "X4 / X4, chosen, heavy rotors",
             BUDGET + ", heavy rotors": "X6 / X4, budget, heavy rotors", BUDGET + ", hard soles": "X6 / X4, budget, hard soles",
             BUDGET + ", printed soles": "X6 / X4, budget, soles printed from TPU"}
    parts = ("hind knee", "hind hip pitch", "front knee", "front hip pitch", "hind foot", "front foot")
    found = {row["name"]: row for row in results()["stumbles"]}
    rows = [(words, f"{row['kg']:.1f} kg", *("{:,}, {:,}".format(*row["hits"][part]) for part in parts))
            for name, words in names.items() if (row := found.get(balanced(name)))]
    return table(("Robot", "Weight", *(f"{part[0].upper()}{part[1:]}, {'N' if 'foot' in part else 'N·m'}" for part in parts)), rows)


# --- pictures ---------------------------------------------------------------------------------------------------------

INK, SOFT, GRID, BAND = "#191919", "#666666", "#e3e3e3", "#f1f1f1"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
SURE = {"known": ("#0f4a96", "drawn, or from a maker"), "estimated": ("#257de0", "estimated"),
        "aim": ("#84b9f3", "an aim: nobody has designed it")}


def sheet(rows: int = 1, height: float = 4.8, across: int = 1, **options):
    """A figure of the page's width with everything set that all pictures share."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({
        "font.family": ["Inter", "DejaVu Sans"], "font.size": 10, "text.color": INK, "axes.labelcolor": SOFT,
        "axes.edgecolor": GRID, "xtick.color": SOFT, "ytick.color": SOFT, "axes.spines.top": False,
        "axes.spines.right": False, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True})
    return plt.subplots(rows, across, figsize=(8.6, height), dpi=160, **options)


def title(fig, words: str, small: str, left: float = 0.085) -> None:
    height = fig.get_figheight()
    fig.text(left, 1 - 0.32 / height, words, fontsize=13, fontweight="semibold")
    fig.text(left, 1 - 0.58 / height, small, fontsize=9.5, color=SOFT)


def level(ax, value: float, words: str, at: float) -> None:
    """A dashed line across the picture, with its name at its right end."""
    ax.axhline(value, color=SOFT, lw=1.5, dashes=(6, 4), zorder=1)
    ax.annotate(words, (at, value), xytext=(6, 0), textcoords="offset points", va="center", fontsize=9, color=SOFT,
                annotation_clip=False)


def one_dot_for_each_walk(ax, x: np.ndarray, y: np.ndarray) -> None:
    ax.scatter(x, y, s=14, color=BLUE, alpha=0.35, linewidth=0, zorder=2, label="one walk")


def heat_picture() -> None:
    """Every walk of every robot with everything on board: a field for the motors, a strip for the electric parts."""
    fields = {FRONT_X4: "X4 at all four knees", "": "X6 in front, X4 behind", HIND_X6: "X6 at all four knees"}
    names = {BUDGET: "as light as\nthe budget", LIGHTER: "chosen, two\nof them\nlighter", CHOSEN: "chosen"}
    fig, axes = sheet(height=5.6, across=len(fields), sharey=True)
    fig.subplots_adjust(left=0.075, right=0.86, top=0.76, bottom=0.175, wspace=0.06)
    low, high = 37, 3 + max(robot.degrees().max() for m in fields for e in names if (robot := walks(balanced(e + m))))
    for ax, (motors, words) in zip(axes, fields.items()):
        for at, (electric, _) in enumerate(names.items()):
            robot = walks(balanced(electric + motors))
            if not robot:
                continue
            heat = robot.degrees()
            one_dot_for_each_walk(ax, at + 0.5 * (np.arange(len(heat)) * 0.618 % 1 - 0.5), heat)
            for value, color, label in ((heat.mean(), ORANGE, "average"), (np.quantile(heat, OFTEN), INK, "19 of 20 walks stay below")):
                ax.plot([at - 0.33, at + 0.33], [value] * 2, color=color, lw=2.5, solid_capstyle="round", zorder=3, label=label)
            ax.annotate(f"{robot.kg:.1f} kg", (at, low + 0.4), ha="center", va="bottom", fontsize=9.5, color=INK)
        for value in (WARN, STOP):
            ax.axhline(value, color=SOFT, lw=1.5, dashes=(6, 4), zorder=1)
        cost = money(dollars(CHOSEN, motors)).removeprefix("about ")
        ax.set_title(f"{words}\n{cost}", fontsize=10, color=INK, loc="left", pad=8)
        ax.set_xlim(-0.55, len(names) - 0.45), ax.set_xticks(range(len(names)), names.values(), fontsize=8.5, color=INK)
        ax.tick_params(axis="x", length=0), ax.grid(axis="x", visible=False)
        ax.set_ylim(low, high), ax.set_yticks(range(50, int(high) + 1, 10))
    axes[0].set_ylabel("Warmest motor of a leg, °C")
    for value, words in ((WARN, "the\ncontroller warns"), (STOP, "it\nstops the motor")):
        axes[-1].annotate(f"{value:.0f} °C: {words}", (axes[-1].get_xlim()[1], value), xytext=(6, 0), textcoords="offset points",
                          va="center", fontsize=9, color=SOFT, annotation_clip=False)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles[:3], labels[:3], loc="lower center", ncols=3, frameon=False, bbox_to_anchor=(0.47, -0.005), markerscale=2)
    title(fig, "Which motors at the knees, and which electric parts",
          "Simulated walks with everything on board, in a room of 30 °C, if an X4 holds the 8 N·m that its maker promises", 0.075)
    fig.savefig(FOLDER / "heat.png")


def balance_picture() -> None:
    mm, heat, rhythm = own_places()
    fig, (top, low) = sheet(2, 6.4, sharex=True)
    fig.subplots_adjust(left=0.085, right=0.79, top=0.84, bottom=0.09, hspace=0.12)
    middles = np.arange(np.ceil(mm.min()), np.floor(mm.max()) + 0.5)
    for ax, values in ((top, heat), (low, rhythm)):
        ax.axvspan(*WINDOW, color=BAND, zorder=0)
        one_dot_for_each_walk(ax, mm, values)
        near = [values[np.abs(mm - middle) <= 1] for middle in middles]
        ax.plot(middles, [v.mean() if len(v) > 9 else np.nan for v in near], color=ORANGE, lw=2.5, zorder=3, label="average")
    left, right = 5, 37
    level(top, WARN, f"{WARN:.0f} °C: the controller warns", right)
    level(top, STOP, f"{STOP:.0f} °C: it stops the motor", right)
    level(low, RHYTHM, f"{RHYTHM}: least that passes", right)
    low.set_xlim(left, right), low.set_xticks(range(6, 37, 2)), low.set_ylim(0.5, 1.02)
    top.set_ylabel("Warmest motor, °C"), low.set_ylabel("Rhythm")
    low.set_xlabel("Center of mass, mm ahead of the middle between front and hind hips")
    top.legend(loc="upper right", frameon=False, markerscale=2)
    title(fig, "Too far back it gets hot, too far forward it loses its rhythm",
          f"{len(mm):,} simulated walks of the robot that keeps its weight budget. Gray: where the center of mass belongs")
    fig.savefig(FOLDER / "balance.png")


def budget_picture() -> None:
    rows = sorted(weights().items(), key=lambda row: row[1]["kg"])
    fig, ax = sheet(height=5.8)
    fig.subplots_adjust(left=0.43, right=0.965, top=0.86, bottom=0.085)
    for i, (_, row) in enumerate(rows):
        start = 0.0
        for kind, (color, _) in SURE.items():
            if row[kind] > 0.004:
                ax.barh(i, row[kind], left=start, height=0.62, color=color, edgecolor="white", linewidth=1.5, zorder=2)
            start += row[kind]
        more = row["chosen"] - row["kg"] > 0.02
        if more:
            ax.plot([row["chosen"]] * 2, [i - 0.42, i + 0.42], color=ORANGE, lw=3, solid_capstyle="round", zorder=3)
        ax.annotate(f"{row['kg']:.2f}" + (f", chosen parts {row['chosen']:.2f}" if more else ""),
                    (max(row["kg"], row["chosen"]), i), xytext=(8, 0), textcoords="offset points", va="center", fontsize=9)
    ax.set_yticks(range(len(rows)), [name for name, _ in rows], color=INK, fontsize=9.5)
    ax.tick_params(axis="y", length=0), ax.grid(axis="y", visible=False), ax.set_xlim(0, 4.6), ax.set_xlabel("kg")
    for color, words in SURE.values():
        ax.barh([0], [0], color=color, label=words)
    ax.plot([], [], color=ORANGE, lw=3, label="the electric parts that are chosen so far")
    ax.legend(loc="lower right", frameon=False, fontsize=9.5)
    title(fig, "Where the weight goes", f"The robot without anything for expression: {sum(r['kg'] for _, r in rows):.1f} kg. "
          "Nothing has been weighed", 0.03)
    fig.savefig(FOLDER / "budget.png")


SCALE, BOARD = (0.15, 0.15, 0.0125), (0.09, 0.20, 0.009)            # m, half the size of a bathroom scale and of its board
VIEW, MIDDLE = (0.76, 1.36), (0.03, 0.285)                            # m that the picture shows, up and across, and its middle


def on_two_scales() -> tuple[np.ndarray, float, float]:
    """The robot with its joints pinned, front feet on one bathroom scale and hind feet on another. A picture straight
    from its right side, and what the two scales show, in kg."""
    spec = mj.MjSpec.from_file(str(MODEL))
    high = 2 * (SCALE[2] + BOARD[2])
    for x in (FEET / 2000, -FEET / 2000):
        for (dx, dy, dz), z, rgba in ((SCALE, SCALE[2], (0.45, 0.47, 0.50, 1)), (BOARD, high - BOARD[2], (0.80, 0.68, 0.50, 1))):
            spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=(dx, dy, dz), pos=(x, 0, z), rgba=rgba,
                                    contype=1, conaffinity=62)
    spec.body("torso").pos[2] += high
    spec.geom("floor").rgba, spec.geom("floor").material = (1, 1, 1, 1), ""
    sky = next(t for t in spec.textures if t.type == mj.mjtTexture.mjTEXTURE_SKYBOX)
    sky.rgb1 = sky.rgb2 = (1, 1, 1)
    model = spec.compile()
    fill(model, **planned())
    for joint in (model.joint(f"{leg}_{kind}") for leg in LEGS for kind in ("roll", "pitch", "flexion")):
        model.jnt_stiffness[joint.id], model.dof_damping[joint.dofadr[0]] = 2e4, 20.0       # the zero pins
    data, push = mj.MjData(model), np.zeros(6)
    for _ in range(2000):
        mj.mj_step(model, data)
    carried = np.zeros(2)
    for i in range(data.ncon):
        geoms = [model.geom(g).name for g in data.contact[i].geom]
        foot = next((g for g in geoms if g.endswith("_sole")), None)
        if foot:
            mj.mj_contactForce(model, data, i, push)
            carried[int(foot.startswith("r"))] += push[0] / 9.81
    camera, (tall, wide) = mj.MjvCamera(), VIEW
    camera.lookat[:], camera.azimuth, camera.elevation, camera.distance = (*MIDDLE[:1], 0, MIDDLE[1]), 90, -4, 3.0
    model.vis.global_.orthographic, model.vis.global_.fovy = 1, tall
    size = round(1500 * tall), round(1500 * wide)
    model.vis.global_.offheight, model.vis.global_.offwidth = size
    with mj.Renderer(model, *size) as renderer:
        renderer.update_scene(data, camera)
        renderer.scene.flags[mj.mjtRndFlag.mjRND_HAZE] = 0
        return renderer.render().copy(), *carried


def scales_picture() -> None:
    picture, front, hind = on_two_scales()
    (tall, wide), (x, z), mm = VIEW, MIDDLE, ahead(front, hind)
    fig, ax = sheet(height=5.8)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.87, bottom=0.02)
    ax.imshow(picture, extent=(x - wide / 2, x + wide / 2, z - tall / 2, z + tall / 2))
    ax.axis("off")
    feet = -FEET / 2000, FEET / 2000
    for at, kg, name in zip(feet, (hind, front), ("Hind feet", "Front feet")):
        ax.annotate(f"{name}: {kg:.1f} kg", (at, -0.045), ha="center", va="top", fontsize=11, fontweight="semibold")
        ax.plot([at, at], [-0.030, 0.0], color=INK, lw=0.9)
    ax.annotate("", (feet[1], -0.015), (feet[0], -0.015), arrowprops={"arrowstyle": "<->", "color": INK, "lw": 0.9})
    ax.annotate(f"L = {FEET:.0f} mm", (0, -0.022), ha="center", va="top", fontsize=9.5)
    ax.plot([0, 0], [0.17, 0.50], color=INK, lw=1.2, dashes=(5, 4))
    ax.annotate("middle between the feet", (0, 0.505), ha="center", va="bottom", fontsize=9.5)
    ax.scatter([mm / 1000], [HEIGHT / 1000], s=90, color=ORANGE, edgecolor="white", linewidth=1.8, zorder=5)
    ax.annotate(f"center of mass,\n{mm:.0f} mm ahead", (mm / 1000, HEIGHT / 1000), (0.015, 0.10), ha="center", fontsize=9.5,
                arrowprops={"arrowstyle": "-", "color": INK, "lw": 0.9, "shrinkB": 6})
    title(fig, "Two bathroom scales tell where the center of mass is", "Zero pins hold the twelve joints, the motors "
          "are off, and a stiff board lies on each scale", 0.03)
    fig.savefig(FOLDER / "scales.png")


PICTURES = {"heat": heat_picture, "balance": balance_picture, "budget": budget_picture,
            "scales": scales_picture}
TABLES: dict[str, Callable[[], str]] = {
    "choice": choice_table, "body": body_table, "sure": sure_table, "allowed": allowed_table, "conditions": conditions_table, "rule": rule_table,
    "battery": battery_table, "budget": budget_table, "scales": scales_table, "hits": hits_table, "events": events_table,
    "today": today_table, "poses": poses_table}


# --- the page ---------------------------------------------------------------------------------------------------------

def write(check: bool = False) -> list[str]:
    """Fills the tables of PAGES. Returns the names of those that were out of date."""
    stale = []
    for page in PAGES:
        def fresh(match: re.Match, page: Path = page) -> str:
            new = f"{match[1]}\n{TABLES[match[2]]()}\n\n{match[4]}"
            if new != match[0]:
                stale.append(f"{page.name}: {match[2]}")
            return new
        text = page.read_text(encoding="utf-8")
        new = MARK.sub(fresh, text)
        if new != text and not check:
            page.write_text(new, encoding="utf-8")
    return stale


def main() -> int:
    ask = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ask.add_argument("--check", action="store_true", help="write nothing, only say what is out of date")
    ask.add_argument("--collect", nargs="+", metavar="FOLDER", type=Path, help="take over the walks in these folders first")
    wanted = ask.parse_args()
    if wanted.collect:
        collect(wanted.collect)
    stale = write(wanted.check)
    print(("Out of date: " if wanted.check else "Written: ") + "; ".join(stale) if stale else "All tables are up to date.")
    if not wanted.check:
        for draw in PICTURES.values():
            draw()
    return int(wanted.check and bool(stale))


if __name__ == "__main__":
    sys.exit(main())
