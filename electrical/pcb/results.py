"""Runs every simulation of the two boards and keeps what comes out, because that takes long.

    python -m electrical.pcb.results          runs what results.yaml does not hold yet. About an hour from an empty file
    python -m electrical.pcb.results --all    runs everything again

results.yaml belongs to one state of circuit, parts and models. When one of them changes, all its results are old and
electrical/pcb/check.py says so. The tables in README.md and boards.md are made from it. Nothing in it is measured.
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from functools import lru_cache
from itertools import product
from pathlib import Path

import yaml

from electrical.boards import DIODES, SWITCH, TRANSISTORS, load_boards, types, value
from electrical.pcb import shorts, simulate
from electrical.pcb.simulate import (CLOSED, SHUNT, SUPPLIES, Case, Load, loads, node, settle, terminal_nets, work,
                                     wrong_voltages)

RESULTS = Path(__file__).with_name("results.yaml")
HEAD = """\
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

# What the simulations of the two boards say. Written by electrical/pcb/results.py. Simulated, nothing is measured.
# circuit  a mark of the circuit, the parts and the models that this belongs to
# work     what every part stands when everything works, 5 V and 24 V 5 % too high: what, how much, the maker's limit
# watts    the parts that turn 0.02 W or more into heat then
# pump     the parts of the watchdog while the heartbeat beats: watts, amps, and the current for the coil of K3
# wrong    a wrong voltage on a terminal for a minute: ok or not, and the part that comes nearest to its limit
# moments  the protecting circuits, tried with sudden voltages
# bench    the finished board on the workbench: lowest and highest volts at test points and terminals, which lamps are
#          on, and the most amps that each supply gives
# ohms     resistances between two terminals without any supply
"""
# The board on the workbench, step by step: name -> what is joined. The words come back in README.md.
JOIN = "Rj_{0}_{1} {0} {1} 0.05"
CELLS = (1.15, 1.65)                # V, from a rechargeable cell to a fresh alkaline one
CELL = "Vcell cell 0 {cell}\nRcell1 cell n_sup 0.3\nRcell2 cell n_bus 0.3"
INPUTS = "\n".join(["V24 p24 0 {v24}", JOIN.format("n_stop", "p24"), JOIN.format("n_fb", "p24")])
STARTED = tuple((pin, 0) for pin in (4, 5, 6, 7, 8, 11, 13, 29, 35)) + ((32, 1),)       # board_test.ino after a start
ORDERED = tuple(dict(STARTED + ((4, 1), (5, 1), (32, 0))).items())                      # after its commands p, s, b, b
ALSO = {"TR-E-101": ("3V3_CUR", "HB", "PERMIT", "SERVO_EN"), "TR-E-102": ()}           # terminals that are measured too
BENCH = {
    "supervisor, 24 V and 5 V": Case("TR-E-102", alone=True),
    "supervisor, PERMIT joined with 5V": Case("TR-E-102", alone=True, more=JOIN.format("n_permit", "n_5v")),
    "supervisor, a cell of 1.5 V on VSUP and VBUS": Case("TR-E-102", alone=True, more=CELL),
    "supervisor, PERMIT and VSUP joined with 5V": Case("TR-E-102", alone=True, more="\n".join(
        JOIN.format(n, "n_5v") for n in ("n_permit", "n_sup"))),
    "supervisor, PERMIT and VBUS joined with 5V": Case("TR-E-102", alone=True, more="\n".join(
        JOIN.format(n, "n_5v") for n in ("n_permit", "n_bus"))),
    "controller, 5 V, no Teensy": Case("TR-E-101", alone=True, teensy=False),
    "controller, 5 V, no Teensy, STOP and FB on 24 V": Case("TR-E-101", alone=True, teensy=False, more=INPUTS),
    "controller, with the Teensy, after its start": Case("TR-E-101", alone=True, pins=STARTED),
    "controller, with the Teensy, STOP and FB on 24 V, after p, s, b, b":
        Case("TR-E-101", alone=True, pins=ORDERED, more=INPUTS),
}
# What a good part may do beyond the corners of try_bench(). An output of the LM339 that is low: 0.15 V as a rule, 0.7 V
# at most (maker). D211 leaks a little below its 5.6 V, and EN34 comes through 10 kΩ. The logic supply of U201: 60 mA
# at most (maker), the model takes 25 mA.
LOW, SOFT, MORE_AMPS = {"EN12": 0.7, "EN34": 0.7}, {"EN34": 0.75}, {"TR-E-102": {"5V": 0.035}}
# The share that resistors and meter add. The reference has no resistor behind it, and the trip voltage hangs on it
OFF, EXACT = 0.03, {"VREF": 0.005}
# Which pairs of terminals a multimeter can judge: board, plus, minus, what lies between them
OHMS = [("TR-E-102", "24V", "0V", "R221 and R222"), ("TR-E-102", "HB", "0V", "R201 and R202"),
        ("TR-E-102", "PERMIT", "0V", "R203 and R204"), ("TR-E-102", "VSUP", "0V", "R213 and R214"),
        ("TR-E-102", "VBUS", "0V", "R215 and R216"), ("TR-E-102", "K2-", "0V", "R212 and R211, beside Q202 and D204"),
        ("TR-E-101", "VBUS", "0V_VBUS", "R105"), ("TR-E-101", "CAN0_0V", "0V", "F114"),
        ("TR-E-101", "SERVO_EN", "0V_EN", "D171 blocks the way to STOP"),
        *(("TR-E-101", f"CAN{n}_H", f"CAN{n}_L", f"R17{n + 1} and F11{n + 1}, the switch beside {n} on")
          for n in range(3))]


@lru_cache
def mark() -> str:
    """Changes with everything that the results depend on."""
    circuit = [[p["id"], p["type"], p["value"], sorted(p["pins"].items())]
               for b in load_boards().values() for p in b.parts]
    used = sorted({p["type"] for b in load_boards().values() for p in b.parts})
    limits = {n: [types()[n].get("limits"), types()[n].get("ohms")] for n in used}
    models = [simulate.MODELS, DIODES, TRANSISTORS, SWITCH, simulate.AROUND, simulate.LINES,
              sorted(simulate.OUTPUTS.items()),
              (simulate.SPICE / "models.inc").read_text(), SHUNT, CLOSED, sorted(map(str, BENCH.items()))]
    return hashlib.sha256(json.dumps([circuit, limits, models], sort_keys=True).encode()).hexdigest()[:12]


def short(x: float) -> float:
    return float(f"{x:.3g}")


def told(load: Load) -> list:
    return [load.part, load.what, short(load.amount), load.limit]


def try_work(case: Case) -> dict[str, list]:
    """The heaviest load of every part."""
    best: dict[str, Load] = {}
    for x in loads(case):
        if x.part not in best or best[x.part].share < x.share:
            best[x.part] = x
    return {i: told(x)[1:] for i, x in best.items()}


def try_watts(case: Case) -> dict[str, float]:
    return {x.part: short(x.amount) for x in loads(case) if x.what == "W" and x.amount >= 0.02}


def try_pump(number: str) -> dict[str, float]:
    """Heat and currents of the watchdog, over twelve beats after everything has settled."""
    board = load_boards()[number]
    lines = [*simulate.elements(board), *shorts.around(),
             *(f"Cg_{node(n)} {node(n)} 0 100p" for n in board.nets if n != "0V")]
    pins = {i: [node(net) for net in board.part[i]["pins"].values()] for i in ("R205", "R206", "R207", "R217")}
    curves = {f"w_{i}": f"(v({a})-v({b}))^2/{value(board.part[i]['value'])}" for i, (a, b) in pins.items()}
    curves |= {"ripple": f"(v({pins['R205'][0]})-v({pins['R205'][1]})+v({pins['R206'][0]})-v({pins['R206'][1]}))^2/324",
               "a_D201": f"-v(m_D201)/{SHUNT}", "a_D202": f"(v({node('PUMP')})-v(m_D202))/{SHUNT}"}
    wanted = {name: f"avg {name} from=0.2 to=0.248" for name in curves} | {"K3": "avg i(vk3) from=0.2 to=0.248"}
    got = simulate.measure(lines, "100u 0.25 0 50u", wanted, curves)
    return {**{i: short(got[f"w_{i}"]) for i in pins}, "C201": short(got["ripple"] ** 0.5),
            "D201": short(got["a_D201"]), "D202": short(got["a_D202"]), "K3": short(got["K3"])}


def try_wrong(case: Case) -> dict:
    some = loads(case)
    over = [told(x) for x in some if x.share > 1]
    return {"ok": not over, "parts": over or [told(max(some, key=lambda x: x.share))]}


def try_bench(case: Case) -> dict:
    """The corners: supplies 5 % off, the reference 0.5 % off, an old or a fresh cell. Then resistors and meter."""
    board = load_boards()[case.number]
    lamps = {p["shows"]: p for p in board.parts if p["shows"]}
    places = {**{i: net for i, net in board.test_points.items() if net != "0V"},
              **{t: board.pins[f"lead.{t}"] for t in ALSO[case.number]}}
    volts: dict[str, list[float]] = {}
    amps: dict[str, list[float]] = {}
    taken: dict[str, list[float]] = {}
    for supply, vref, cell in product((0.95, 1.05), (2.483, 2.507), CELLS if "{cell}" in case.more else CELLS[:1]):
        joined = case.more.replace("{cell}", str(cell)).replace("{v24}", f"{24 * supply:g}")
        v = settle(replace(case, supply=supply, more=f"{joined}\n.param VREF={vref}"))
        for i, net in places.items():
            volts.setdefault(i, []).append(v[node(net)])
        for net in SUPPLIES[case.number]:
            given = (v[f"a_{node(net)}"] - v[node(net)]) / simulate.AROUND[case.number][net][1]
            taken.setdefault(net, []).append(given + MORE_AMPS.get(case.number, {}).get(net, 0))
        for name, p in lamps.items():
            amps.setdefault(name, []).append((v[node(p["pins"]["A"])] - v[f"m_{p['id']}".lower()]) / SHUNT)
    points = {}
    for i, net in places.items():
        least, most, off = min(volts[i]), max(volts[i]), EXACT.get(net, OFF)
        points[i] = [round(least - off * abs(least) - 0.005, 2) + 0.0, round(most + off * abs(most) + 0.005, 2) + 0.0]
        low, high = points[i]
        if 0.2 <= high < LOW.get(net, 0):
            points[i] = [0.02, LOW[net]]
        elif low > 2:
            points[i][0] = round(low * SOFT.get(net, 1), 2)
    state = {name: "on" if min(x) > 2e-4 else "off" if max(x) < 2e-5 else "weak" for name, x in amps.items()}
    return {"volts": points, "lamps": state, "amps": {net: round(max(x), 3) for net, x in taken.items()}}


def try_ohms(pair: tuple[str, str, str, str]) -> list[float]:
    """The lowest and the highest resistance that a multimeter may show, whichever way round and at 0.2 to 1 V.

    The models of the chips take a current at any voltage, the real ones none that low. So the resistors alone count as
    a corner of their own.
    """
    number, plus, minus, why = pair
    board, out = load_boards()[number], []
    a, b = (node(board.pins[f"lead.{t}"]) for t in (plus, minus))
    for volts in (0.2, 1.0, -0.2, -1.0):
        v = settle(Case(number, works=False, alone=True, teensy=False,
                        more=f"Vmeter meter {b} {volts}\nRmeter meter {a} 1k"))
        across = v[a] - v[b]
        out.append(1000 * across / (volts - across) if abs(volts - across) > 1e-7 else 1e9)
    alone = sum(value(board.part[i]["value"]) for i in re.findall(r"R\d+", why))
    return [short(min(out)), short(max(*out, alone))]


def jobs() -> dict[str, dict[str, tuple[Callable, object]]]:
    """Section -> name of a result -> how it is found."""
    ports = {number: terminal_nets(b) for number, b in load_boards().items()}

    def say(c: Case) -> str:
        return f"{c.number} {'/'.join(ports[c.number][c.net])} {c.volts:g} V {'at work' if c.works else 'no supply'}"

    return {"work": {c.number: (try_work, c) for c in work()}, "watts": {c.number: (try_watts, c) for c in work()},
            "pump": {"TR-E-102": (try_pump, "TR-E-102")},
            "wrong": {say(c): (try_wrong, c) for c in wrong_voltages()},
            "bench": {name: (try_bench, c) for name, c in BENCH.items()},
            "ohms": {f"{n} {a} {b}": (try_ohms, (n, a, b, why)) for n, a, b, why in OHMS}}


def load_results() -> dict:
    """What is known about the circuit as it is now."""
    found = yaml.safe_load(RESULTS.read_text()) if RESULTS.exists() else {}
    return found if found.get("circuit") == mark() else {"circuit": mark()}


def write(found: dict) -> None:
    order = ("circuit", "work", "watts", "pump", "wrong", "moments", "bench", "ohms")
    RESULTS.write_text(HEAD + yaml.safe_dump({k: found[k] for k in order if k in found}, sort_keys=False, width=118,
                                             default_flow_style=None, allow_unicode=True))


def main() -> int:
    found = load_results() if "--all" not in sys.argv else {"circuit": mark()}
    todo = [(section, name, *job) for section, some in jobs().items() for name, job in some.items()
            if name not in found.setdefault(section, {})]
    print(f"{len(todo)} cases to try", flush=True)
    with ThreadPoolExecutor(2) as pool:
        for (section, name, *_), got in zip(todo, pool.map(lambda t: t[2](t[3]), todo)):
            found[section][name] = got
            print(section, name, got if section != "work" else "", flush=True)
            write(found)
    if "moments" not in found:
        found["moments"] = {f"{name}: {m.text}": {"ok": not m.wrong, **{k: short(v) for k, v in m.got.items()}}
                            for name, some in (("guard", simulate.guard), ("crowbar", simulate.crowbar))
                            for m in some()}
        write(found)
    bad = [n for n, x in {**found["wrong"], **found["moments"]}.items() if not x["ok"]]
    print("\n".join(f"FAIL {n}" for n in bad) or "every case is within the limits")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
