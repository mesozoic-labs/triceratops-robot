# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Fills the tables in README.md and boards.md, draws their pictures, and writes the pins of the test program.

    python -m electrical.pcb.tables

A table stands between <!-- made: NAME --> and <!-- made end -->. Everything else in the documents is written by hand.
electrical/pcb/check.py fails when a table is older than the data.
"""

from __future__ import annotations

import math
import re
import sys
from collections.abc import Callable
from functools import lru_cache
from itertools import pairwise
from pathlib import Path

import yaml

from electrical.boards import Board, load_boards, types
from electrical.pcb import catalog, heat, order, shorts
from electrical.pcb.board import fitted
from electrical.pcb.footprints import pads
from electrical.pcb.project import HERE, REVISION
from electrical.pcb.results import OHMS, load_results
from electrical.pictures.board import board_map
from electrical.pictures.board_circuit import controller_circuit, supervisor_circuit
from robot.definition import load
from robot.headers import lines_for

README, BOARDS = HERE / "README.md", HERE.parent / "boards.md"
PINS = HERE / "board_test/pins.h"
IMAGES = HERE.parents[1] / "docs/guide/images/boards"
PRICES = HERE / "prices.yaml"
MARK = re.compile(r"(<!-- made: ([\w-]+) -->\n).*?(<!-- made end -->)", re.S)
CONTROLLER, SUPERVISOR = "TR-E-101", "TR-E-102"
TABLES: dict[str, Callable[[], str]] = {}


def table(job: Callable[[], str]) -> Callable[[], str]:
    """Marks a function as a table. `_` in its name becomes `-`."""
    TABLES[job.__name__.replace("_", "-")] = job
    return job


def grid(head: str, rows: list[list[object]], right: str = "") -> str:
    """A table in Markdown. `right` holds the numbers of the columns whose text stands at the right."""
    names = head.split(" | ")
    line = ["---:" if str(i) in right else "---" for i in range(len(names))]
    return "\n".join("| " + " | ".join(map(str, r)) + " |" for r in [names, line, *rows]) + "\n"


def number(x: float) -> str:
    return f"{x:,.0f}" if abs(x) >= 100 else f"{x:.3g}"


def ohm(x: float) -> str:
    return f"{x / 1000:.3g} kΩ" if x >= 1000 else f"{x:.3g} Ω"


def resistance(low: float, high: float) -> str:
    """What the meter may show. It gives up at some megohms."""
    return f"more than {ohm(low)}" if high > 2e6 else " to ".join(dict.fromkeys((ohm(low), ohm(high))))


def volts(low: float, high: float) -> str:
    """The least and the most. A voltage near 0 comes from leakage, which is different in every part."""
    return "under 0.2" if max(abs(low), abs(high)) < 0.2 else f"{low:.2f} to {high:.2f}"


# --- buying ----------------------------------------------------------------------------------------------------------

def price_of(lcsc: str, count: int) -> float:
    """Dollars for one piece when `count` are bought."""
    steps = catalog.load_catalog()["parts"][lcsc]["price"]
    return steps[max((n for n in steps if n <= count), default=min(steps))]


@lru_cache
def counts() -> dict[str, dict[str, int]]:
    """How many types carry a loading fee and how many joints there are, for each way of soldering."""
    known = catalog.load_catalog()["parts"]
    out = {"types": {"surface": 0, "through": 0}, "joints": {"surface": 0, "through": 0}}
    for kind in order.kinds():
        if "lcsc" in types()[kind] and known[types()[kind]["lcsc"]]["class"] == "Extended":
            out["types"]["through" if order.through(kind) else "surface"] += 1
    for _, kind, name in fitted().values():
        for p in pads(name) if kind and "lcsc" in types()[kind] else ():
            out["joints"]["surface" if p["kind"] == "smd" else "through"] += p["kind"] in ("smd", "thru_hole")
    return out


def three(x: float | list[float]) -> list[float]:
    return x if isinstance(x, list) else [x] * 3


def cost(row: dict, boards: int) -> list[float]:
    """Low, likely and high price of one row of prices.yaml for so many fitted boards."""
    out = three(row.get("order", 0))
    if "parts" in row:
        sum_ = sum(price_of(types()[k]["lcsc"], boards * len(places)) * boards * len(places)
                   for k, places in order.kinds().items() if "lcsc" in types()[k])
        out = [a + b * sum_ for a, b in zip(out, row["parts"])]
    for what, times in (("kind", counts()["types"]), ("joint", {k: n * boards for k, n in counts()["joints"].items()})):
        for how, dollars in row.get(what, {}).items():
            out = [a + b * times[how] for a, b in zip(out, three(dollars))]
    return out


def totals() -> dict[int, list[float]]:
    """Fitted boards -> low, likely and high price of the whole order."""
    data = yaml.safe_load(PRICES.read_text())
    return {n: [sum(x) for x in zip(*(cost(row, n) for row in data["rows"]))] for n in data["sizes"]}


@table
def price() -> str:
    data = yaml.safe_load(PRICES.read_text())
    sizes = data["sizes"]

    def say(x: tuple[float, float, float]) -> str:
        return f"${x[1]:,.0f}" + (f" ({x[0]:,.0f} to {x[2]:,.0f})" if round(x[0]) != round(x[2]) else "")

    rows = [[row["what"], *(say(cost(row, n)) for n in sizes), row["basis"].strip()] for row in data["rows"]]
    rows.append(["**Together**", *(f"**{say(totals()[n])}**" for n in sizes), "without shipping, duty and tax"])
    rows.append(["For one fitted board", *(say([x / n for x in totals()[n]]) for n in sizes), ""])
    return grid(" | ".join(["What", *(f"{n} fitted boards" for n in sizes), "Where the number comes from"]), rows)


@table
def plugs() -> str:
    """The halves of the plugs that go on the cables."""
    rows, sum_ = [], 0.0
    for b in load_boards().values():
        for j, p in b.plugs.items():
            t = types()[p["type"]]
            dollars = price_of(t["mate"]["lcsc"], 1)
            sum_ += dollars
            rows.append([j, " ".join(p["poles"]), t["poles"], f"{t['pitch']:g} mm",
                         "screwed on" if t["flange"] else "pushed in",
                         t["mate"]["number"], t["mate"]["lcsc"], f"${dollars:.2f}"])
    rows.append(["", "", "", "", "", "", "Together", f"${sum_:.2f}"])
    return grid("On the board | Terminals | Poles | Pitch | Hold | Plug (Cixi Kefa) | LCSC number | Price", rows, "27")


@table
def stock() -> str:
    """The parts of which there are few."""
    data, need = catalog.load_catalog(), {}
    for kind, places in order.kinds().items():
        t = types()[kind]
        for one, what in ((t, "on the board"), (t.get("mate", {}), "on the cable")):
            if "lcsc" in one:
                need[one["lcsc"]] = (one["number"], len(places), what, t["swap"])
    few = sorted((data["parts"][n]["stock"], n) for n in need if data["parts"][n]["stock"] < 1000)
    return grid(f"Part | LCSC number | Needed for each board | In stock on {data['date']} | Substitute",
                [[need[n][0], n, f"{need[n][1]}, {need[n][2]}", left, "ask first" if need[n][3] == "no" else need[n][3]]
                 for left, n in few], "3")


@table
def preview() -> str:
    """Which way every part has to lie that has a direction, to tick in front of the assembler's preview."""
    return grid("Parts | Case | Look for | It points | Right",
                [[", ".join(some), words, look, f"**{way}**", "☐"] for words, look, way, some in order.ways()])


# --- the finished board ----------------------------------------------------------------------------------------------

def sayings(number_: str, volts: float) -> dict[str, tuple[bool, float, str, str]]:
    """Terminal -> whether it stands this voltage, and the part that comes nearest to its limit: share, part, words.

    It has to stand it at work and without supply. The part is the one without supply: at work the heaviest load is
    often one that is always there.
    """
    out: dict[str, tuple[bool, float, str, str]] = {}
    for name, x in load_results()["wrong"].items():
        half, terminals, v, _, state = name.split(" ", 4)
        if half == number_ and float(v) == volts:
            share, part, words = max((abs(amount) / limit, part,
                                      f"{part}: {abs(amount):g} of {limit:g} {what.split(' at ')[0]}")
                                     for part, what, amount, limit in x["parts"])
            for t in terminals.split("/"):
                ok, *old = out.get(t, (True, 0.0, "", ""))
                out[t] = (ok and x["ok"], *((share, part, words) if state == "no supply" or not x["ok"] else old))
    return out


def survives(number_: str) -> str:
    """One row for the terminals that behave alike."""
    from electrical.pcb.simulate import BUS
    board, tries = load_boards()[number_], {v: sayings(number_, v) for v in (24.0, BUS["trip"], -5.0, -24.0)}
    rows: dict[tuple, list[tuple[str, float, str]]] = {}
    for t in (t for t in board.leads if board.pins[f"lead.{t}"] != "0V"):
        said = {v: x[t] for v, x in tries.items() if t in x}
        cells = ["-" if v not in said else "yes" if said[v][0] else "**no**" for v in (24.0, BUS["trip"], -5.0, -24.0)]
        if t == "24V":
            cells[:2] = "its own", "Q201 fires"
        _, share, part, words = max(said.values(), key=lambda x: x[1], default=(True, 0.0, "", ""))
        kind = board.part[part]["type"] if part in board.part else part
        rows.setdefault((*cells, kind), []).append((t, share, words if share > 0.01 else "no part is joined with it"))
    return grid(f"Terminals | 24 V | {BUS['trip']:g} V | -5 V | -24 V | The part that comes nearest to its limit",
                [[", ".join(t for t, _, _ in some), *key[:4], max(some, key=lambda x: x[1])[2]]
                 for key, some in rows.items()])


@table
def survives_101() -> str:
    return survives(CONTROLLER)


@table
def survives_102() -> str:
    return survives(SUPERVISOR)


def ohms(number_: str) -> str:
    """The simulation takes every part as its maker names it. Here come 2 % for resistors and meter, and all that a fuse
    that resets itself may have."""
    found, board, rows = load_results()["ohms"], load_boards()[number_], []
    for _, a, b, why in (row for row in OHMS if row[0] == number_):
        low, high = found[f"{number_} {a} {b}"]
        fuses = [types()[board.part[i]["type"]]["ohms"] for i in re.findall(r"F\d+", why)]
        off = sum(most - least for least, most in fuses) / 2
        rows.append([f"{a} and {b}", resistance(0.98 * (low - off), 1.02 * (high + off)), why])
    return grid("Tips at | The meter shows | What it measures", rows)


@table
def ohms_101() -> str:
    return ohms(CONTROLLER)


@table
def ohms_102() -> str:
    return ohms(SUPERVISOR)


def bench(number_: str) -> str:
    """The steps on the workbench side by side: volts, lamps, and what the supplies give.

    What the chips and the Teensy take is known roughly, so a good board may take 40 % more, rounded up to 0.05 A.
    """
    half = {CONTROLLER: "controller", SUPERVISOR: "supervisor"}[number_]
    steps = [x for n, x in load_results()["bench"].items() if n.startswith(half)]
    board = load_boards()[number_]
    pole = {t: f"{j}.{k}" for j, p in board.plugs.items() for k, t in enumerate(p["poles"], 1)}
    rows = [[pole.get(i, i), f"terminal {i}" if i in pole else board.test_points[i],
             *(volts(*x["volts"][i]) for x in steps)]
            for i in steps[0]["volts"]]
    rows += [["lamp", name,
              *(f"**{x['lamps'][name]}**" if x["lamps"][name] == "on" else x["lamps"][name] for x in steps)]
             for name in steps[0]["lamps"]]
    rows += [["supply", f"{net}, at most", *(f"{math.ceil(1.4 * x['amps'][net] / 0.05) * 0.05:.2f} A" for x in steps)]
             for net in steps[0]["amps"] if any(x["amps"][net] >= 0.005 for x in steps)]
    return grid(" | ".join(["Place", "Name", *(f"{chr(65 + k)}" for k in range(len(steps)))]), rows)


@table
def bench_101() -> str:
    return bench(CONTROLLER)


@table
def bench_102() -> str:
    return bench(SUPERVISOR)


# --- the circuit -----------------------------------------------------------------------------------------------------

def terminals(b: Board) -> str:
    rows = []
    for j, p in b.plugs.items():
        for k, t in enumerate(p["poles"], 1):
            pins = [x for x in sorted(b.module_pins(t), key=lambda x: (len(x), x)) if x.isdigit()] if b.sockets else []
            rows.append([f"{j}.{k}", f"**{t}**", b.data["about"][t], ", ".join(pins)][:4 if b.sockets else 3])
    return grid("Pole | Terminal | Carries" + (" | Teensy pin" if b.sockets else ""), rows)


@table
def terminals_101() -> str:
    return terminals(load_boards()[CONTROLLER])


@table
def terminals_102() -> str:
    return terminals(load_boards()[SUPERVISOR])


def blocks(b: Board) -> str:
    """What each group of parts does."""
    where: dict[str, list[str]] = {}
    for p in b.parts:
        where.setdefault(p["block"], []).append(p["id"])
    return grid("Group | Parts | How it works",
                [[x["title"], ", ".join(sorted(where[x["title"]], key=order.natural)), x["note"]]
                                                 for x in b.data["blocks"]])


@table
def blocks_101() -> str:
    return blocks(load_boards()[CONTROLLER])


@table
def blocks_102() -> str:
    return blocks(load_boards()[SUPERVISOR])


@table
def headers() -> str:
    b = load_boards()[CONTROLLER]
    say = lambda net: f"pin {net[1:]}" if re.fullmatch(r"X\d+", net) else net                              # noqa: E731
    a, c = (b.part[j]["pins"] for j in ("J125", "J126"))
    return grid("Pin | J125, free pins | J126, spare wires", [[n, say(a[n]), say(c[n])] for n in a])


@table
def test_points() -> str:
    names = [(i, net) for b in load_boards().values() for i, net in b.test_points.items()]
    half = (len(names) + 1) // 2
    rows = [[*names[k], *(names[k + half] if k + half < len(names) else ("", ""))] for k in range(half)]
    return grid("Test point | Net | Test point | Net", rows)


@table
def lost() -> str:
    """Every single short or open pin that takes a guard away, by guard."""
    rows: dict[tuple[str, str], list[str]] = {}
    for half in shorts.STUDIES:
        now = {f.name for f in shorts.STUDIES[half].faults()}
        for fault, verdict in shorts.load_study(half).items():
            if verdict.startswith("lost: ") and fault in now:
                rows.setdefault((half, verdict.removeprefix("lost: ")), []).append(fault)
    return grid("Half | Guard that is lost | By any one of these", [
        [half, what, "; ".join(faults)]
        for (half, what), faults in sorted(rows.items(), key=lambda x: (x[0][0], -len(x[1])))])


@table
def faults() -> str:
    rows = []
    for half, s in shorts.STUDIES.items():
        known, wanted = shorts.load_study(half), [f.name for f in s.faults()]
        kinds = [known.get(n, "not tried") for n in wanted]
        rows.append([half, len(wanted), sum(k == shorts.OFF for k in kinds), sum(k.startswith("breaks") for k in kinds),
                     sum(k == shorts.said([]) for k in kinds), sum(k.startswith("lost") for k in kinds)])
    heads = "Half | Faults tried | Power goes off | Teensy breaks, power goes off | Nothing is lost | A guard is lost"
    return grid(heads, rows, "12345")


@table
def loads() -> str:
    """The parts that work closest to their limit."""
    rows = []
    for number_, some in load_results()["work"].items():
        shares = sorted(((abs(amount) / limit, i, what, amount, limit) for i, (what, amount, limit) in some.items()),
                        reverse=True)
        rows += [[number_, i, f"{abs(amount):g} {what.split(' at ')[0]}", f"{limit:g}", f"{share:.0%}"]
                 for share, i, what, amount, limit in shares[:6]]
    return grid("Half | Part | At work | Limit of its maker | Share", rows, "4")


@table
def tracks() -> str:
    """The ways that carry most."""
    ways = sorted(heat.ways(), key=lambda w: -w.kelvin / w.limit)[:8]
    return grid("Way | Current | Warmer than the board | Allowed",
                [[w.name, f"{w.amps:g} A", f"{w.kelvin:.0f} K", f"{w.limit:g} K"]
                                                                    for w in ways], "123")


# --- the test program ------------------------------------------------------------------------------------------------

def pins_header() -> str:
    """The pins as boards.yaml joins them, for board_test.ino."""
    b, robot = load_boards()[CONTROLLER], load()
    pin = lambda t: next(iter(b.module_pins(t)))                                                          # noqa: E731
    socket = lambda i: next(n[1:] for n in b.reach(b.part[i]["pins"]["2"]) if re.fullmatch(r"P\d+", n))    # noqa: E731
    free = sorted((n[1:] for n in b.nets if re.fullmatch(r"X\d+", n)), key=int)
    names = {t: pin(t) for t in ("STOP", "FB", "HB", "PERMIT", "FAN", "LAMP_R", "LAMP_G", "CS", "VBUS", "IBUS")}
    names |= {"LIGHT_1": socket("J123"), "LIGHT_2": socket("J124"), "SERVO_HOLD": pin("SERVO_EN")}
    return "\n".join([
        *lines_for(str(PINS.relative_to(HERE.parents[1]))), "",
        "// Written by electrical/pcb/tables.py from electrical/boards.yaml and robot/robot.yaml. Change it there.",
        "#pragma once", "", f'#define REVISION "{REVISION}"', "", "namespace pin {",
        *(f"constexpr int {name} = {n};" for name, n in names.items()),
        f"constexpr int T[] = {{{', '.join(pin(f'T{n}') for n in range(1, 5))}}};",
        f"constexpr int FREE[] = {{{', '.join(free)}}};", "}  // namespace pin", "",
        f"constexpr int CAN_BITS = {robot['control']['can_bitrate']}, LOOP_HZ = {robot['control']['loop_hz']};",
        f"constexpr float DIVIDER = {robot['controller']['bus_voltage_divider']}F;"
        f"  // volts of the bus for one volt at the pin",
        f"constexpr float PULL_UP = {robot['controller']['thermistor']['pull_up']}.0F;  // ohm", ""])


# --- the documents ---------------------------------------------------------------------------------------------------

def filled(path: Path) -> str:
    """The document with fresh tables."""
    def fresh(m: re.Match) -> str:
        if m[2] not in TABLES:
            raise ValueError(f"{path.name}: there is no table {m[2]}")
        return f"{m[1]}\n{TABLES[m[2]]()}\n{m[3]}"
    return MARK.sub(fresh, path.read_text())


def pictures() -> dict[Path, str]:
    b = load_boards()
    return {IMAGES / "map.svg": board_map("TR-E-101-102: terminals, test points and lamps, seen from above"),
            IMAGES / "circuit-controller.svg":
                controller_circuit(b[CONTROLLER], f"Controller {CONTROLLER}: circuit").s.render(),
            IMAGES / "circuit-supervisor.svg":
                supervisor_circuit(b[SUPERVISOR], f"Supervisor {SUPERVISOR}: circuit").s.render()}


def documents() -> dict[Path, str]:
    """Every file that this program writes, as it should be."""
    return {README: filled(README), BOARDS: filled(BOARDS), PINS: pins_header(), **pictures()}


def neighbors_apart() -> list[str]:
    """Neighboring poles that share a net: a meter would beep there on a good board. README.md says that none does."""
    return [f"{j}: {a} and {c}" for b in load_boards().values() for j, p in b.plugs.items()
            for (a, x), (c, y) in pairwise(p["poles"].items()) if x == y]


def main() -> int:
    for path, text in documents().items():
        if path.exists() and path.read_text() == text:
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        print(f"wrote {path.relative_to(HERE.parents[1])}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
