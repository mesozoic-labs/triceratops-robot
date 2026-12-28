# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Proves that the printed circuit board is the circuit in boards.yaml, that it can be made, and that its parts last.

    python -m electrical.pcb.check            everything. Needs KiCad 9, takes a few minutes
    python -m electrical.pcb.check --quick    only what works without KiCad, about a minute
    python -m electrical.pcb.check nets       only the checks whose name holds the word

Every line says ok or FAIL, what was compared, and how much of it. The simulations behind `ratings`, `faults` and `stop`
take hours. They run apart (electrical.pcb.results and electrical.pcb.shorts), and this file checks that they belong to
the circuit as it is now.
"""

from __future__ import annotations

import json
import re
import sys
import tempfile
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import yaml

from electrical.boards import OPEN, load_boards, types, value
from electrical.netlist import copper, load_wiring, reach, split
from electrical.pcb import board as pcb
from electrical.pcb import catalog, footprints, heat, order, results, schematic, shorts, tables
from electrical.pcb.project import (BOARD, CLASSES, DEFAULT, FAR, HERE, NAME, PROJECT, SCHEMATIC, class_of, open_pads,
                                    pad_nets, project_text, rules, run, tool)
from electrical.pcb.sexpr import every, get, parse
from robot.definition import load

PINS = HERE / "pins.yaml"
ALIKE = {"resistor", "ceramic", "ptc", "two-way suppressor"}        # parts whose two pins are the same
NAMED = {"plug", "socket", "header"}                           # their pins have names on the board, not in a data sheet

# What KiCad's checks may find: kind, words in the finding, and why it does no harm. Nothing at the moment
ACCEPTED: list[tuple[str, str, str]] = []
# At work every part takes at most this share of what its maker allows ...
ROOM = 0.8
# ... but for these: what, up to which share, why
CLOSER = [
    ("V backward", {"suppressor", "two-way suppressor"}, 1.0,
     "the stand-off voltage is made to be used up to the last volt"),
    ("V", {"two-way suppressor"}, 1.0, "the stand-off voltage is made to be used up to the last volt"),
    ("V at pin VIN", {"module"}, 0.95, "the Teensy takes 3.6 to 5.5 V, and D132 brings 5.25 V down to 4.9 V"),
]


@dataclass
class Check:
    """One proof: what it compares, whether it needs KiCad, and how it is done."""

    name: str
    about: str
    kicad: bool
    job: Callable[[], tuple[str, list[str]]]


CHECKS: list[Check] = []


def check(about: str, kicad: bool = False) -> Callable:
    """Marks a function as a check. It returns what was compared, and what is wrong."""
    def add(job: Callable[[], tuple[str, list[str]]]) -> Callable:
        CHECKS.append(Check(job.__name__, about, kicad, job))
        return job
    return add


# --- the circuit and the files ---------------------------------------------------------------------------------------

@check("boards.yaml: every pin has a net, every net at least two pins, every terminal a text")
def circuit() -> tuple[str, list[str]]:
    boards = load_boards()
    parts, nets = (sum(len(x) for x in some) for some in zip(*((b.fitted(), b.nets) for b in boards.values())))
    return f"{parts} fitted parts, {nets} nets", [f"{b.number}: {x}" for b in boards.values() for x in b.problems()]


@lru_cache
def board_file() -> list:
    return parse(BOARD.read_text())


def board_pads(tree: list) -> dict[str, str]:
    """Every pad in the board file that has a net."""
    out = {}
    for f in every(tree, "footprint"):
        ref = next(p[2] for p in every(f, "property") if p[1] == "Reference")
        for pad in every(f, "pad"):
            if every(pad, "net"):
                out[f"{ref}.{pad[1]}"] = every(pad, "net")[0][2]
    return out


def differences(name: str, found: dict[str, str], wanted: dict[str, str]) -> list[str]:
    return [f"{name}: {k} is on {found.get(k, 'nothing')} instead of {wanted.get(k, 'nothing')}"
            for k in sorted(found.keys() | wanted.keys()) if found.get(k) != wanted.get(k)]


@check("the pads in the board file carry the nets of boards.yaml")
def pads() -> tuple[str, list[str]]:
    found = board_pads(board_file())
    return f"{len(found)} pads", differences("board", found, {**pad_nets(), **open_pads()})


@check("the netlist that KiCad makes from the schematic is the circuit in boards.yaml", kicad=True)
def nets() -> tuple[str, list[str]]:
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder, "nets.net")
        run(tool("kicad-cli"), "sch", "export", "netlist", "--format", "kicadsexpr", "-o", file, SCHEMATIC)
        tree = parse(file.read_text())
    found = {f"{get(n, 'ref')}.{get(n, 'pin')}": get(net, "name") for net in every(tree, "nets", "net")
             for n in every(net, "node")}
    found = {pin: net for pin, net in found.items() if not net.startswith("unconnected-")}
    return f"{len(found)} pins, {len(set(found.values()))} nets", differences("schematic", found, pad_nets())


@check("the files on disk are what the scripts make from the data", kicad=True)
def files() -> tuple[str, list[str]]:
    wrong = []
    made = {PROJECT: project_text(), PROJECT.with_suffix(".kicad_dru"): rules(), **schematic.texts()}
    made |= footprints.library_files()
    for path, text in made.items():
        if not path.exists() or path.read_text() != text:
            wrong.append(f"{path.name} is old. Run python -m electrical.pcb.schematic, then electrical.pcb.board")
    if pcb.finished() != BOARD.read_text():
        wrong.append(f"{BOARD.name} is old, or KiCad 9.0.6 did not make it. Run python -m electrical.pcb.board")
    return f"{len(made) + 1} files, byte for byte", wrong


# --- the robot definition --------------------------------------------------------------------------------------------

# Where the pins of robot.yaml end on the board: a terminal, a pole of a socket, or a pin of a chip
ENDS = {
    **{f"can{n}_{way}": f"U11{n + 1}.{pin}" for n in range(3) for way, pin in (("tx", "TXD"), ("rx", "RXD"))},
    "stop_request_n": "lead.STOP", "contactor_feedback_n": "lead.FB", "supervisor_heartbeat": "lead.HB",
    "contactor_permit": "lead.PERMIT", "fan_pwm": "lead.FAN", "status_red": "lead.LAMP_R",
    "status_green": "lead.LAMP_G",
    "bus_voltage": "lead.VBUS", "bus_current": "lead.IBUS", "imu_sda": "J121.3", "imu_scl": "J121.4",
    **{f"thermistor_{n}": f"lead.T{n}" for n in range(1, 5)},
    **{f"loadcell_{name}": f"lead.{t}" for name, t in (("cs", "CS"), ("mosi", "MOSI"), ("miso", "MISO"), ("sck", "SCK"),
                                                       ("drdy_n", "DRDY"))},
    # from docs/expression.md
    "touch_sda": "J122.3", "touch_scl": "J122.4", "light_1": "J123.2", "light_2": "J124.2",
    "servo_hold": "lead.SERVO_EN"}


@check("each pin that robot.yaml gives the Teensy ends at its terminal, socket or chip, and none is called free")
def robot() -> tuple[str, list[str]]:
    b, named = load_boards()["TR-E-101"], {n: str(pin) for n, pin in load()["controller"]["pins"].items()}
    wrong = [f"robot.yaml has a pin {name}. Say in ENDS where it ends" for name in sorted(named.keys() - ENDS.keys())]
    for name in named.keys() & ENDS.keys():
        net = b.pins[ENDS[name]]
        found = {n[1:] for n in ([net] if re.fullmatch(r"P\d+", net) else b.reach(net)) if re.fullmatch(r"P\d+", n)}
        if found != {named[name]}:
            ends = " and ".join(sorted(found)) or "none"
            wrong.append(f"{name}: {ENDS[name]} ends at pin {ends}, robot.yaml says {named[name]}")
    free = {n[1:] for n in b.nets if re.fullmatch(r"X\d+", n)}
    wrong += [f"pin {pin} is on the header of the free pins, but robot.yaml uses it"
              for pin in sorted(free & set(named.values()))]
    later = sorted(ENDS.keys() - named.keys())
    return f"{len(named)} pins" + (f". Not in robot.yaml yet: {', '.join(later)}" if later else ""), wrong


# --- KiCad's own checks ----------------------------------------------------------------------------------------------

def judged(kind: str, finding: dict) -> str | None:
    """Why a finding does no harm, or None."""
    text = finding["description"] + " " + " ".join(i["description"] for i in finding.get("items", ()))
    return next((why for name, words, why in ACCEPTED if name == kind and words in text), None)


def findings(report: dict, lists: tuple[str, ...]) -> tuple[int, dict[str, int], list[str]]:
    accepted: dict[str, int] = {}
    wrong, count = [], 0
    for found in (v for name in lists for v in report.get(name, ())):
        count += 1
        if why := judged(found["type"], found):
            accepted[f"{found['type']}: {why}"] = accepted.get(f"{found['type']}: {why}", 0) + 1
        else:
            places = " and ".join(i["description"] for i in found.get("items", ()))
            wrong.append(f"{found['severity']} {found['type']}: {found['description']}: {places}")
    return count, accepted, wrong


@check("KiCad's rule check of the schematic finds nothing", kicad=True)
def erc() -> tuple[str, list[str]]:
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder, "erc.json")
        run(tool("kicad-cli"), "sch", "erc", "--format", "json", "--severity-all", "-o", file, SCHEMATIC)
        report = json.loads(file.read_text())
    count, _, wrong = findings({"all": [v for s in report["sheets"] for v in s["violations"]]}, ("all",))
    return f"{len(report['sheets'])} sheets, {count} findings", wrong


@check("KiCad's rule check of the board finds nothing but what is accepted above, and no pin without its track",
       kicad=True)
def drc() -> tuple[str, list[str]]:
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder, "drc.json")
        run(tool("kicad-cli"), "pcb", "drc", "--format", "json", "--severity-all", "--schematic-parity", "-o", file,
            BOARD)
        report = json.loads(file.read_text())
    _, accepted, wrong = findings(report, ("violations", "unconnected_items", "schematic_parity"))
    said = "; ".join(f"accepted {n} × {why}" for why, n in accepted.items())
    return f"distances, holes, prints, connections, parts against the schematic{'; ' if said else ''}{said}", wrong


# --- pins ------------------------------------------------------------------------------------------------------------

def symbol_pins(name: str) -> dict[str, str]:
    """Number and name of every pin of a symbol in KiCad's library."""
    import os
    library, one = name.split(":")
    folder = os.environ.get("KICAD9_SYMBOL_DIR", "/usr/share/kicad/symbols")
    tree = kicad_library(str(Path(folder, f"{library}.kicad_sym")))
    node = next(n for n in every(tree, "symbol") if n[1] == one)
    if get(node, "extends"):
        return symbol_pins(f"{library}:{get(node, 'extends')}")
    return {get(p, "number"): get(p, "name") for u in every(node, "symbol") for p in every(u, "pin")}


@lru_cache
def kicad_library(path: str) -> list:
    return parse(Path(path).read_text())


def pin_table() -> dict[str, dict]:
    table = yaml.safe_load(PINS.read_text())
    return {name: {**table.get(t.get("like"), {}), **t} for name, t in table.items()}


def used_types() -> dict[str, dict]:
    return {p["type"]: types()[p["type"]] for b in load_boards().values() for p in b.parts}


@check("every pin of every part is the pin that its maker's data sheet names (pins.yaml), and the pad has that number")
def pins() -> tuple[str, list[str]]:
    table, wrong, count = pin_table(), [], 0
    for name, t in used_types().items():
        numbers = {p["number"] for p in footprints_on_board()[name]} if name in footprints_on_board() else set()
        if t["kind"] in ALIKE | NAMED:
            if t["kind"] in ALIKE and numbers != {"1", "2"}:
                wrong.append(f"{name}: a part with two pins has the pads {sorted(numbers)}")
            continue
        if name not in table:
            wrong.append(f"{name} is not in pins.yaml")
            continue
        if t.get("by_hand"):
            continue
        ours = {str(pad): names[0] for pad, names in table[name]["pins"].items()}
        count += len(ours)
        if ours != {pad: pin for pin, pad in t["pads"].items()}:
            wrong.append(f"{name}: parts.yaml says {t['pads']}, the data sheet says {ours}")
        if numbers != set(ours):
            wrong.append(f"{name}: the footprint has the pads {sorted(numbers)}, the part has {sorted(ours)}")
    return f"{count} pins of {len(table)} types", wrong


@lru_cache
def footprints_on_board() -> dict[str, list[dict]]:
    """Type of part -> its pads as they are on the board."""
    kinds = {i: t["type"] for b in load_boards().values() for i, t in b.fitted().items()}
    out = {}
    for f in every(board_file(), "footprint"):
        ref = next(p[2] for p in every(f, "property") if p[1] == "Reference")
        if ref in kinds:
            out[kinds[ref]] = [{"number": str(pad[1])} for pad in every(f, "pad") if pad[1] not in ("", "MP")]
    return out


@check("the pin table agrees with KiCad's symbols, where KiCad knows the part", kicad=True)
def symbols() -> tuple[str, list[str]]:
    wrong, known = [], [(n, t) for n, t in pin_table().items() if "kicad" in t and "pins" in t]
    for name, t in known:
        theirs = symbol_pins(t["kicad"])
        for pad, names in t["pins"].items():
            if theirs.get(str(pad)) != str(names[-1]):
                wrong.append(f"{name} pin {pad}: KiCad's {t['kicad']} calls it {theirs.get(str(pad))}, "
                             f"pins.yaml says {names[-1]}")
    return f"{len(known)} types", wrong


@check("every footprint on the board has the pads of its library: number, place, size, shape and hole", kicad=True)
def library() -> tuple[str, list[str]]:
    """Because of this check project.py lets KiCad pass over its own comparison, which also finds our shorter prints."""
    placed = footprints.on_board()
    return (f"{len(placed)} parts, {len({n[1] for n in placed.values()})} footprints",
            [f"{i}: the pads of {node[1]} are not those of the library" for i, node in placed.items()
             if footprints.pads_in(footprints.turned_back(node)) != footprints.pads(node[1])])


# --- distances and heat ----------------------------------------------------------------------------------------------

def least(a: str, b: str) -> float:
    """The distance that two nets must keep, in mm: the larger one of their classes."""
    return max(CLASSES.get(class_of(n), DEFAULT)["clearance"] for n in (a, b))


@check("our own measurement of the distance between any two nets on each layer")
def distances() -> tuple[str, list[str]]:
    wrong, pairs = [], [(half, p) for half in ("controller", "supervisor") for p in shorts.neighbors(half)]
    for half, p in pairs:
        if p.distance < least(p.a, p.b) - 0.051:
            wrong.append(f"{half}: {p.a} and {p.b} are {p.distance} mm apart at {p.at} on {p.layer}, "
                         f"not {least(p.a, p.b)}")
    near = min(p.distance for _, p in pairs)
    return f"{len(pairs)} pairs of neighbors, the closest {near:.2f} mm, {len(FAR)} rules for larger distances", wrong


@check("tracks, areas and vias carry their current and stay cool")
def currents() -> tuple[str, list[str]]:
    ways = heat.ways()
    hottest = max(ways, key=lambda w: w.kelvin / w.limit)
    return (f"{len(ways)} ways, the warmest {hottest.name} with {hottest.kelvin:.0f} K at {hottest.amps:g} A",
            [f"{w.name}: {w.kelvin:.0f} K warmer at {w.amps:g} A, allowed are {w.limit:g} K" for w in ways
             if w.kelvin > w.limit])


# --- parts -----------------------------------------------------------------------------------------------------------

@check("every part at work stays at or below 80 % of its maker's limits, and no wrong voltage breaks one")
def ratings() -> tuple[str, list[str]]:
    found = results.load_results()
    missing = [f"{section}: {name} has not been tried" for section, some in results.jobs().items() for name in some
               if name not in found.get(section, {})]
    if missing or "moments" not in found:
        return "", [f"results.yaml is old or not complete ({len(missing)} cases). Run python -m electrical.pcb.results"]
    kinds = {p["id"]: p["kind"] for b in load_boards().values() for p in b.parts}
    wrong, tightest = [], (0.0, "")
    for number, some in found["work"].items():
        for i, (what, amount, limit) in some.items():
            most = next((m for text, of, m, _ in CLOSER if what == text and kinds[i] in of), ROOM)
            share = abs(amount) / limit
            if share > most:
                wrong.append(f"{number} {i}: {amount:g} {what} of {limit:g}")
            elif most == ROOM:
                tightest = max(tightest, (share, f"{i} with {amount:g} {what} of {limit:g}"))
    for section in ("wrong", "moments"):
        wrong += [f"{name}: {x.get('parts', '')}" for name, x in found[section].items() if not x["ok"]]
    return (f"{sum(map(len, found['work'].values()))} parts at work, the closest {tightest[1]}; "
            f"{len(found['wrong'])} wrong voltages, {len(found['moments'])} sudden ones"), wrong


def told(name: str, says: str) -> Iterator[str]:
    """What the words of the catalog say differently from parts.yaml."""
    t = types()[name]
    words = says.replace("Ω", "Ω ").replace(",", " ")
    limits = t.get("limits", {})
    if t["kind"] == "resistor":
        found = re.search(r"(?<![\d.])([\d.]+)(m|k|M)?Ω", words)
        ohms = value(str(t["value"]))
        if not found or abs(value(found[1] + (found[2] or "")) - ohms) > 1e-6 * ohms:
            yield f"the catalog says {found[0] if found else 'nothing'}, not {t['value']}"
        watts = re.search(r"(?<![\d.])([\d.]+)(m)?W", words)
        if not watts or float(watts[1]) * (1e-3 if watts[2] else 1) < limits["power"] - 1e-9:
            yield f"the catalog says {watts[0] if watts else 'no power'}, not {limits['power']} W"
    if t["kind"] in ("ceramic", "electrolytic", "tantalum"):
        found = re.search(r"(?<![\d.])([\d.]+)(p|n|u|µ)F", words)
        if not found or abs(value(found[1] + found[2].replace("µ", "u")) / value(str(t["value"])) - 1) > 1e-6:
            yield f"the catalog says {found[0] if found else 'nothing'}, not {t['value']}"
        volts = re.search(r"(?<![\d.])([\d.]+)(k)?V\b", words)
        if not volts or float(volts[1]) < limits["volts"]:
            yield f"the catalog says {volts[0] if volts else 'no voltage'}, not {limits['volts']} V"


@check("every part number is in the supplier's catalog, still made, in stock, and has the value that we count on")
def numbers() -> tuple[str, list[str]]:
    known, wrong = catalog.load_catalog(), []
    for name, t in types().items():
        for what, one in ((name, t), (f"{name}, the plug on it", t.get("mate", {}))):
            if "lcsc" not in one:
                continue
            found = known["parts"].get(one["lcsc"])
            if not found:
                wrong.append(f"{what}: {one['lcsc']} is not in catalog.yaml. Run python -m electrical.pcb.catalog")
                continue
            if found["number"] != one["number"]:
                wrong.append(f"{what}: {one['lcsc']} is {found['number']}, not {one['number']}")
            if found["status"] != "Active":
                wrong.append(f"{what}: {one['number']} is {found['status']}")
            if found["stock"] < 50:
                wrong.append(f"{what}: only {found['stock']} pieces of {one['number']} are left")
            if one is t:
                wrong += [f"{what}: {x}" for x in told(name, found["says"])]
    unused = set(types()) - set(used_types()) - {t["type"] for b in load_boards().values() for t in b.fitted().values()}
    wrong += [f"{n} stands in parts.yaml but is on no board" for n in sorted(unused)]
    return f"{len(known['parts'])} numbers, catalog of {known['date']}", wrong


# --- plugs and shorts ------------------------------------------------------------------------------------------------

@check("no plug fits where it does harm: those that carry power are screwed on, and each has its own number of poles")
def plugs() -> tuple[str, list[str]]:
    wrong, seen, loose, strong = [], {}, 0, powered()
    for b in load_boards().values():
        for j, p in b.plugs.items():
            t = types()[p["type"]]
            if (t["pitch"], t["poles"]) in seen:
                wrong.append(f"{j} and {seen[t['pitch'], t['poles']]} take the same plug")
            seen[t["pitch"], t["poles"]] = j
            if t["flange"]:
                continue
            loose += 1
            wrong += [f"{j}: the wire at {t} brings {strong[end]}, but this plug has no screws and fits elsewhere"
                      for t in p["poles"] if (end := f"{b.data['terminals']}.{t}") in strong]
    return f"{len(seen)} plugs, {loose} of them without screws", wrong


def powered() -> dict[str, str]:
    """The terminals of the box that a supply reaches without a resistor between, and which supply that is."""
    w, out = load_wiring(), {}
    for setup in w.data["setups"]:
        edges = copper(w, setup, inside=("link", "fuse", "no", "nc", "quick", "slow", "diode"))
        for source, name in (("PS1.+", "48 V"), ("PS2.+", "24 V"), ("U4.+Vout", "5 V")):
            out |= {end: name for end in reach(edges, source) if split(end)[0] in ("IO", "SUP")}
    return out


@check("no short and no wrong output of the boards keeps an emergency stop from cutting the power")
def stop() -> tuple[str, list[str]]:
    count, wrong = shorts.stop_study()
    return f"{count} trials: every terminal on 24 V, 5 V and 0 V, every pair joined, all outputs stuck on", wrong


@check("every short between neighbors and every open pin that can touch a guard has been tried on this board")
def faults() -> tuple[str, list[str]]:
    said, wrong = [], []
    for half, s in shorts.STUDIES.items():
        known, wanted = shorts.load_study(half), {f.name for f in s.faults()}
        if missing := wanted - set(known):
            wrong.append(f"{half}: {len(missing)} faults have not been tried, such as {min(missing)}. "
                         f"Run python -m electrical.pcb.shorts {half}")
        lost = sum(known.get(n, "").startswith("lost") for n in wanted)
        nothing = sum(known.get(n) == shorts.said([]) for n in wanted)
        said.append(f"{half}: {len(wanted)} faults, {len(wanted) - lost - nothing} cut the power, "
                    f"{nothing} change nothing, {lost} take a guard away and are listed in shorts.yaml")
    return "; ".join(said), wrong


# --- the documents, and what goes to the maker ------------------------------------------------------------------------

@check("the tables and pictures in README.md and boards.md, and the pins of the test program, belong to the data")
def documents() -> tuple[str, list[str]]:
    made = tables.documents()
    wrong = [f"{path.name} is old. Run python -m electrical.pcb.tables" for path, text in made.items()
             if not path.exists() or path.read_text() != text]
    wrong += [f"{x} are joined on the board, but README.md says that no two neighbors are"
              for x in tables.neighbors_apart()]
    return f"{len(made)} files", wrong


@check("the files in order/ belong to the board as it is now", kicad=True)
def orders() -> tuple[str, list[str]]:
    return order.compare()


def main() -> int:
    words = [w for w in sys.argv[1:] if not w.startswith("-")]
    bad = 0
    for c in CHECKS:
        if (words and not any(w in c.name for w in words)) or ("--quick" in sys.argv and c.kicad):
            continue
        what, wrong = c.job()
        bad += bool(wrong)
        print(f"{'FAIL' if wrong else 'ok  '} {c.name}: {c.about}" + (f" ({what})" if what else ""), flush=True)
        for line in wrong[:20] + ([f"and {len(wrong) - 20} more"] if len(wrong) > 20 else []):
            print(f"       {line}", flush=True)
    print(f"{NAME}: {'nothing is wrong' if not bad else f'{bad} checks failed'}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
