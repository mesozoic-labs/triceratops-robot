# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Breaks the board one short and one open pin at a time, and looks which of its guards are lost.

    python -m electrical.pcb.shorts           tries every fault that shorts.yaml does not hold yet, and writes it there.
                                              From an empty file this takes one to two hours
    python -m electrical.pcb.shorts controller    only this half. The other one is called supervisor
    python -m electrical.pcb.shorts --list    lists the neighbors with their distance and place
    python -m electrical.pcb.shorts --stop    asks the stop model: can the boards defeat the emergency stop? Ten minutes

Neighbors come from the board as laid out: copper of two nets on one layer, NEAR or closer to each other. 0 V counts as
a neighbor of every net, because it fills the space between the tracks. The pins of one part count as neighbors too, so
a part that fails as a short is among the faults. So do the poles that stand side by side in a plug: a strand of wire
that has left its ferrule can join them. Then every pin is opened, see loosened().
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import sys
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass, replace
from functools import lru_cache
from itertools import combinations, pairwise, product
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import cKDTree

from electrical import stop_model
from electrical.boards import Board, load_boards, value
from electrical.netlist import Wiring, load_wiring, split
from electrical.pcb.board import halves, routes
from electrical.pcb.project import GUARD_NETS, HERE, ROOM, SUPPLY_NETS, class_of, layout
from electrical.pcb.router import SIDES, copper, distance
from electrical.pcb.simulate import AROUND, elements, node, run

RESULTS = HERE / "shorts.yaml"
NEAR = 1.0                          # mm
GRAIN = 0.1                         # mm between two points on the edge of a piece of copper
Point = tuple[float, float]


@dataclass(frozen=True)
class Pair:
    """Two nets that lie side by side."""

    a: str
    b: str
    distance: float                 # mm, rounded down to 0.05
    at: Point
    layer: str


def line(a: Point, b: Point) -> Iterator[Point]:
    steps = max(1, math.ceil(math.dist(a, b) / GRAIN))
    for k in range(steps):
        yield a[0] + (b[0] - a[0]) * k / steps, a[1] + (b[1] - a[1]) * k / steps


def edge(kind: int, numbers: list[float]) -> Iterator[Point]:
    """Points along the edge of a shape of router.copper(): 0 rectangle, 1 thick line, 2 polygon."""
    if kind == 1:
        x1, y1, x2, y2, width = numbers
        r, angle = width / 2, math.atan2(y2 - y1, x2 - x1)
        steps = max(4, math.ceil(math.pi * r / GRAIN))
        for x, y, start in ((x2, y2, angle - math.pi / 2), (x1, y1, angle + math.pi / 2)):
            turns = [start + math.pi * k / steps for k in range(steps + 1)]
            yield from ((x + r * math.cos(t), y + r * math.sin(t)) for t in turns)
        if (x1, y1) != (x2, y2):
            for side in (1, -1):
                dx, dy = -side * r * math.sin(angle), side * r * math.cos(angle)
                yield from line((x1 + dx, y1 + dy), (x2 + dx, y2 + dy))
        return
    x1, y1, x2, y2 = numbers if kind == 0 else (0, 0, 0, 0)
    corners = [(x1, y1), (x2, y1), (x2, y2), (x1, y2)] if kind == 0 else list(zip(numbers[::2], numbers[1::2]))
    for a, b in zip(corners, corners[1:] + corners[:1]):
        yield from line(a, b)


def inside(x: float, y: float, corners: list[Point]) -> bool:
    odd = False
    for (x1, y1), (x2, y2) in zip(corners, corners[1:] + corners[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            odd = not odd
    return odd


def apart(one: list[Point], other: list[Point]) -> tuple[float, Point]:
    """The shortest way between two outlines, and the place halfway."""
    far, which = cKDTree(one).query(other)
    k = int(far.argmin())
    (x1, y1), (x2, y2) = one[int(which[k])], other[k]
    return float(far[k]), ((x1 + x2) / 2, (y1 + y2) / 2)


@lru_cache(None)
def neighbors(half: str) -> tuple[Pair, ...]:
    """Every pair of nets of "controller" or "supervisor" that a crumb of solder could join, 0 V left out."""
    shapes = [(net, layers, kind, numbers) for net, layers, _, _, kind, numbers in copper()]
    for what, net, *rest in routes():
        if what == "via":
            shapes.append((net, 3, 1, [*rest[0], *rest[0], 0.6]))
        else:
            layer, width, points = rest
            shapes += [(net, SIDES[layer], 1, [*a, *b, width]) for a, b in zip(points, points[1:])]
    shapes = [s for s in shapes if s[0].startswith(f"/{half}/") and not s[0].endswith("/0V")]
    best: dict[tuple[str, str], Pair] = {}

    def keep(a: str, b: str, far: float, at: Point, layer: str) -> None:
        a, b = sorted((a, b))
        if far <= NEAR and ((a, b) not in best or best[a, b].distance > far + 0.05):
            best[a, b] = Pair(a, b, math.floor(far * 20 + 0.3) / 20, (round(at[0], 1), round(at[1], 1)), layer)

    for layer, bit in SIDES.items():
        mine = [(net.split("/")[-1], p) for net, layers, kind, numbers in shapes if layers & bit
                for p in edge(kind, numbers)]
        names, points = [n for n, _ in mine], np.array([p for _, p in mine])
        code = {n: k for k, n in enumerate(sorted(set(names)))}
        nets = np.array([code[n] for n in names])
        close = cKDTree(points).query_pairs(NEAR, output_type="ndarray")
        close = close[nets[close[:, 0]] != nets[close[:, 1]]]
        far = np.hypot(*(points[close[:, 0]] - points[close[:, 1]]).T)
        for n in np.argsort(far):
            i, j = close[n]
            keep(names[i], names[j], far[n], tuple(((points[i] + points[j]) / 2).tolist()), layer)
    # The supply areas inside the board, with everything that goes through them or stands close beside them
    areas = [(a["net"].split(":")[-1], a["layer"], [tuple(p) for p in a["points"]]) for a in layout()["areas"]
             if a["layer"] not in SIDES and halves(a["net"]).startswith(f"/{half}/")]
    rims = [list(edge(2, [v for p in corners for v in p])) for _, _, corners in areas]
    for n, (name, layer, corners) in enumerate(areas):
        for net, layers, kind, numbers in shapes:
            other = net.split("/")[-1]
            if layers != 3 or other == name:
                continue
            middle = (numbers[0] + numbers[2]) / 2, (numbers[1] + numbers[3]) / 2
            kinds = class_of(name), class_of(other)
            guarded = SUPPLY_NETS & {*kinds} and GUARD_NETS & {*kinds}
            gap = ROOM if guarded else max(0.25, distance(*kinds, False))
            far, at = (0.0, middle) if inside(*middle, corners) else apart(rims[n], list(edge(kind, numbers)))
            keep(name, other, max(gap, far), at, layer)
        for (other, also, _), rim in zip(areas[n + 1:], rims[n + 1:]):
            if also == layer:
                keep(name, other, *apart(rims[n], rim), layer)
    return tuple(sorted(best.values(), key=lambda p: (p.distance, p.a, p.b)))


def side_by_side(board: Board) -> set[tuple[str, str]]:
    """The nets of the poles that are neighbors in a plug."""
    return {(a, b) if a < b else (b, a) for p in board.plugs.values() for a, b in pairwise(p["poles"].values())
            if a != b}


# --- one half with one fault ----------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Fault:
    """Two nets that touch, or a pin without its solder joint."""

    joined: tuple[str, ...] = ()
    broken: str = ""

    @property
    def name(self) -> str:
        return f"{self.broken} open" if self.broken else " touches ".join(self.joined)


def made(pairs: set[tuple[str, str]], pins: list[str]) -> list[Fault]:
    return [Fault(p) for p in sorted({tuple(sorted(p)) for p in pairs})] + [Fault(broken=pin) for pin in pins]


def touching(fault: Fault, at: float) -> list[str]:
    """Lines for ngspice that join the two nets from a moment on."""
    if not fault.joined:
        return []
    a, b = map(node, fault.joined)
    return [f"Vf fault 0 pwl(0 0 {at} 0 {at + 1e-4} 1)", f"Sf {a} {b} fault 0 TOUCH",
            ".model TOUCH SW(vt=0.5 vh=0.1 ron=0.02 roff=1e9)"]


def in_the_air(board: Board, fault: Fault) -> list[list[str]]:
    """Lines for ngspice that pull an open input down, and the same that pull it up. One empty list for other faults."""
    part, _, pin = fault.broken.partition(".")
    kind = board.part[part]["kind"] if part else ""
    if pin not in FLOATS.get(kind, ()):
        return [[]]
    both = (0, 5) if kind != "optocoupler" else (5,)        # an open light coupler carries nothing at any voltage
    return [[f"Vair air 0 {volts}", f"Rair air open_{part}_{pin} 1e6", f"Cair open_{part}_{pin} 0 100p"]
            for volts in both]


def steps(phases: dict[str, tuple[float, float]], *windows: str, low: float, high: float) -> str:
    """A voltage that is `high` in some phases and `low` in the others."""
    points = ["0", str(low)]
    for a, b in sorted(phases[w] for w in windows):
        points += [f"{a:g} {low} {a + 1e-5:.6g} {high}" if a else "", f"{b:g} {high} {b + 1e-5:.6g} {low}"]
    return "pwl(" + " ".join(points) + ")"


# --- the supervisor -------------------------------------------------------------------------------------------------

SUPERVISOR = "TR-E-102"
# What the supervisor is asked to do, one after the other: name, from, to. The fault comes in the middle of "start".
PHASES = {"start": (0.0, 0.15), "work": (0.15, 0.25), "heartbeat low": (0.25, 0.45), "work 2": (0.45, 0.53),
          "heartbeat high": (0.53, 0.73), "work 3": (0.73, 0.81), "permit": (0.81, 0.91), "work 4": (0.91, 0.99),
          "over-voltage": (0.99, 1.09), "work 5": (1.09, 1.15), "precharge": (1.15, 1.23)}
GUARDS = ("heartbeat low", "heartbeat high", "permit", "over-voltage", "precharge")
FAULT_AT = 0.12
# A, a relay that has pulled in stays with this much: 40 % of its voltage (maker), K2 estimated
HOLDS = {"K3": 0.034, "K2": 0.10}
LETS_GO = {"K3": 0.0086, "K2": 0.0224}      # A, 10 % of the voltage: here each relay has let go for sure (maker)
# From which voltage on the inputs of U201 and Q202 are on: the models take the middle, the makers promise only these
# two limits. A fault that leaves an input between them is tried with both.
UNSURE = {"EN12": (1.5, 2.3), "1A": (1.5, 2.3), "EN34": (1.3, 2.2)}
EARLY = {"V(en) > 1.9": "V(en) > 1.5", "V(a) > 1.9": "V(a) > 1.5", "V(g,s) - 1.8": "V(g,s) - 1.3"}
LATE = {"V(en) > 1.9": "V(en) > 2.3", "V(a) > 1.9": "V(a) > 2.3", "V(g,s) - 1.8": "V(g,s) - 2.2"}
# Pins that take next to no current, at least in the models. Without its solder joint such a pin hangs in the air. It
# may be high or low: both are tried.
FLOATS = {"comparator": ("3", "4", "5", "6", "7", "8", "9", "10", "11"), "reference": ("REF",), "switch": ("G",),
          "mosfet": ("G",), "driver": ("EN12", "IN1", "IN2", "EN34", "IN3", "IN4"), "optocoupler": ("3", "4")}
# A fault that joins both inputs of a comparator leaves the answer to its offset, 5 mV at most (maker). Both signs are
# tried.
OFFSETS = tuple({"= (V(m) >": f"= (V(m) {sign} 0.005 >"} for sign in "+-")
# The model of the comparators needs no 0 V pin. The real chip does nothing without it, as without its supply.
DEAD = {"U202.12": "U202.3"}
# A fault can lead the output of a comparator back to its own input. The real chip then swings a hundred thousand times
# a second, which takes hours to calculate. One that begins to pull gently, over 0.2 V, finds the balance between: the
# output then stands at the mean of the swings, and UNSURE sees to it that the chip behind it is tried on and off.
GENTLE = {"> V(p) ? 1 : 0)": "> V(p) ? min(1, (V(m) - V(p)) / 0.2) : 0)"}
# The ways to calculate a fault, one after the other until one ends: longest step, other models, processor seconds
WAYS = (("400u", {}, 20), ("400u", GENTLE, 60), ("50u", GENTLE, 300))


def supervisor_faults() -> list[Fault]:
    """All neighbors, 0 V on every net, all pins of one part joined, and every pin open."""
    board = load_boards()[SUPERVISOR]
    pairs = {(p.a, p.b) for p in neighbors("supervisor")} | {("0V", net) for net in board.nets if net != "0V"}
    pairs |= side_by_side(board)
    pins = []
    for part in board.parts:
        used = [(pin, net) for pin, net in part["pins"].items() if net != "-"]
        if part["kind"] not in ("comparator", "driver"):    # the pins of the chips are among the neighbors
            pairs |= {(a, b) for a, b in combinations(sorted({net for _, net in used}), 2)}
        pins += [f"{part['id']}.{pin}" for pin, _ in (used[:1] if len(used) == 2 else used)]
    return made(pairs, pins)


def around() -> list[str]:
    """The box: supplies that give way when they are shorted, the Teensy's two signals, 48 V behind 100 k, two coils.

    The supplies rise from 0 V. Q201 stays on once it is on: a calculation that begins at 24 V may begin with a short.
    """
    p24, p5, k2, k3 = (node(n) for n in ("24V", "5V", "K2-", "K3+"))
    return [
        "V24s s24 0 pwl(0 0 1m 24)", f"B24 s24 {p24} I = 3*tanh(V(s24,{p24})*10/3)", f"C24 {p24} c24 10u",
        "Rc24 c24 0 0.1",
        "V5s s5 0 pwl(0 0 1m 5)", f"B5 s5 {p5} I = 3.5*tanh(V(s5,{p5})*20/3.5)", f"C5 {p5} c5 10u", "Rc5 c5 0 0.05",
        "Vsq sq 0 pulse(0 3.3 1m 1u 1u 2m 4m)",
        f"Vbeat beat 0 {steps(PHASES, 'heartbeat low', 'heartbeat high', low=1, high=0)}",
        f"Vhigh high 0 {steps(PHASES, 'heartbeat high', low=0, high=3.3)}",
        "Bhb hbs 0 V = V(sq)*V(beat) + V(high)", f"Rhb hbs {node('HB')} 1355",
        f"Vpe pes 0 {steps(PHASES, 'permit', low=3.3, high=0)}", f"Rpe pes {node('PERMIT')} 1355",
        "Vsup sup0 0 48", f"Rsup sup0 {node('SUP')} 100k",
        "Vbus bus0 0 pwl(0 48 0.99 48 0.991 56 1.09 56 1.091 48 1.15 48 1.151 0 1.3 0)",
        f"Rbus bus0 {node('BUS')} 100k", f"Vk3 {k3} k3a 0", "Lk3 k3a k3b 0.5", "Rk3 k3b 0 140",
        f"Vk2 {p24} k2a 0", "Lk2 k2a k2b 1.5", f"Rk2 k2b {k2} 107"]


def relays(fault: Fault, more: list[str], ways: int, chips: dict[str, str] | None = None, way: int = 0
           ) -> tuple[dict[str, dict[str, float]], bool, int]:
    """The current of both relays at the end of every phase, in A, whether an input of a chip is unsure, and which of
    the WAYS worked. `more`: lines of in_the_air() and loosened(). `way`: the first one to try, `ways`: how many."""
    board = load_boards()[SUPERVISOR]
    deck = elements(board, None, fault.broken) + around() + touching(fault, FAULT_AT) + more
    deck += [f"Cg_{node(n)} {node(n)} 0 100p" for n in board.nets if n != "0V"]
    phases, both, working = list(PHASES), ("k3", "k2"), list(PHASES).index("work")
    what = [*((k, f"avg i(V{k})") for k in both),
            *((f"{end}{k}", f"{end} v({node(net)})") for k, net in enumerate(UNSURE) for end in ("min", "max"))]
    ask = lambda n: [f"meas tran {name}_{n} {how} from={PHASES[phases[n]][1] - 0.012:g} "              # noqa: E731
                     f"to={PHASES[phases[n]][1] - 0.001:g}" for name, how in what]
    text = ""
    for way, (step, changes, seconds) in list(enumerate(WAYS[:ways]))[way:]:
        try:                                            # when a relay has let go in "work", the rest tells nothing new
            text = run(deck, "\n".join([
                f"stop when time > {PHASES['work'][1]}", f"tran 100u {PHASES['precharge'][1]} 0 {step}", *ask(working),
                f"if k3_{working} < {HOLDS['K3']} | k2_{working} < {HOLDS['K2']}", "quit", "end", "delete all",
                "resume", *(line for n in range(len(phases)) for line in ask(n))]), seconds, changes | (chips or {}))
            break
        except RuntimeError:                                # a gentle comparator or a finer step often helps
            continue
    found = {m[1]: float(m[2]) for m in re.finditer(r"^((?:k|min|max)\d_\d+)\s*=\s*(\S+)", text, re.M)}
    if len(found) not in (len(what), len(what) * len(phases)):
        raise RuntimeError(f"{fault.name}: ngspice found no answer")
    unsure = any(low < x < high for k, (low, high) in enumerate(UNSURE.values()) for name, x in found.items()
                 if name.startswith((f"min{k}", f"max{k}")))
    currents = {k.upper(): {phase: found.get(f"{k}_{n}", 0.0) for n, phase in enumerate(phases)} for k in both}
    return currents, unsure, way


def loosened(board: Board, fault: Fault) -> list[list[str]]:
    """An open pin twice: without its joint from the start, and with one that breaks at FAULT_AT. The release of K2
    holds itself, so it can stay on after a break that would never have let it come on."""
    if not fault.broken:
        return [[]]
    part, _, pin = fault.broken.partition(".")
    return [[], [f"Vj joint 0 pwl(0 1 {FAULT_AT} 1 {FAULT_AT + 1e-4} 0)",
                 f"Sj open_{part}_{pin} {node(board.part[part]['pins'][pin])} joint 0 JOINT",
                 f"Cj open_{part}_{pin} 0 100p",                    # an output with nothing at it finds no voltage else
                 ".model JOINT SW(vt=0.5 vh=0.1 ron=0.02 roff=1e12)"]]


def undecided(board: Board, fault: Fault) -> bool:
    """Whether the fault joins the two inputs of one comparator."""
    pins = [p["pins"] for p in board.parts if p["kind"] == "comparator"]
    return any({p[str(n)], p[str(n + 1)]} == {*fault.joined} for p in pins for n in (4, 6, 8, 10))


def supervisor_verdict(fault: Fault, ways: int = 3) -> str:
    board, tries = load_boards()[SUPERVISOR], []
    fault = replace(fault, broken=DEAD.get(fault.broken, fault.broken))
    for air, joint, offset in product(in_the_air(board, fault), loosened(board, fault),
                                      OFFSETS if undecided(board, fault) else ({},)):
        currents, unsure, way = relays(fault, air + joint, ways, offset)
        tries += [currents,
                  *(relays(fault, air + joint, ways, offset | chips, way)[0] for chips in (EARLY, LATE) if unsure)]
    on = [c for c in tries if all(c[k]["work"] >= HOLDS[k] for k in HOLDS)]
    if not on:
        return OFF
    return said([g for g in GUARDS if any(c["K2"][g] > LETS_GO["K2"] if g == "precharge" else c["K3"][g] > LETS_GO["K3"]
                                          for c in on)])


# --- the controller -------------------------------------------------------------------------------------------------

CONTROLLER = "TR-E-101"
# The nets that carry a guard. A short between two others can stop the program or a supply, and then the heartbeat ends.
CARRY = {"P4", "HB_C", "HB", "P5", "PERMIT_C", "PERMIT", "STOP", "STOP_A", "LED_STOP", "P2", "FB", "FB_A", "LED_FB",
         "P3", "SERVO_A", "SERVO_N", "SERVO_EN", "SERVO_G", "P32"}
# What happens, in s. In "hangs" the program stands still, once with the heartbeat low and once with it high, and the
# fan signal, the CAN lines and the load-cell amplifier go on. In the last two the stop and both contactors are open.
STAGES = {"starts": (0.0, 0.05), "works": (0.05, 0.062), "hangs low": (0.062, 0.074), "hangs high": (0.074, 0.086),
          "withdraws the permit": (0.086, 0.098), "stop": (0.098, 0.11), "contactors open": (0.11, 0.122)}
LOW, HIGH = 1.5, 2.3                # V, what U201 of the supervisor surely takes for low and for high
PIN_LOW, PIN_HIGH = 0.99, 2.31      # V, the same for a pin of the Teensy: 0.3 and 0.7 times 3.3 V


def controller_faults() -> list[Fault]:
    """The neighbors of the nets in CARRY, 0 V on each of them, the pins of their parts joined, and each one open."""
    board = load_boards()[CONTROLLER]
    pairs = {(p.a, p.b) for p in neighbors("controller") if CARRY & {p.a, p.b}} | {("0V", net) for net in CARRY}
    pairs |= {pair for pair in side_by_side(board) if CARRY & set(pair)}
    pins = []
    for part in board.parts:
        used = [(pin, net) for pin, net in part["pins"].items() if net != "-"]
        if CARRY & {net for _, net in used} and part["kind"] != "module":
            pairs |= {(a, b) for a, b in combinations(sorted({net for _, net in used}), 2)}
            pins += [f"{part['id']}.{pin}" for pin, _ in (used[:1] if len(used) == 2 else used)]
    return made(pairs, pins)


def box() -> list[str]:
    """What hangs on the terminals of the controller, and what the drives and the amplifier send."""
    out = [f"V{name} {name} 0 pulse(0 1 0 1u 1u {ms / 2}m {ms}m)"
           for name, ms in (("fan", 1), ("ready", 1.4), ("bus", 0.6))]
    out += ["Vsq sq 0 pulse(0 1 0 1u 1u 2m 4m)",
            f"Vruns runs 0 {steps(STAGES, 'hangs low', 'hangs high', low=1, high=0)}",
            f"Vhigh high 0 {steps(STAGES, 'hangs high', low=0, high=1)}",
            f"Vpermit permit 0 {steps(STAGES, 'withdraws the permit', low=1, high=0)}"]
    for net, (volts, ohms) in AROUND[CONTROLLER].items():
        wave = {"DRDY": "V = 3.3*V(ready)"}.get(net, f"pwl(0 0 1m {volts:g})")
        wave = {"STOP": steps(STAGES, "stop", low=24, high=0),
                "FB": steps(STAGES, "contactors open", low=24, high=0)}.get(net, wave)
        out += [f"{'B' if wave[0] == 'V' else 'V'}a_{node(net)} a_{node(net)} 0 {wave}",
                f"Ra_{node(net)} a_{node(net)} {node(net)} {ohms:g}"]
    out += [f"Rown{pin} {node(f'P{pin}')} {node('3V3T')} 22k" for pin in (2, 3)]      # firmware/teensy/teensy_board.cpp
    return out + [line for pin in (23, 0, 30)
                  for line in (f"Brx{pin} rx{pin} 0 V = 3.3*V(bus)", f"Rrx{pin} rx{pin} {node(f'P{pin}')} 50")]


BEATS = {4: "V(sq)*V(runs)+V(high)", 5: "V(permit)", 6: "V(fan)", 22: "V(bus)", 1: "V(bus)", 31: "V(bus)"}


def levels(fault: Fault, more: list[str], ways: int) -> dict[str, float]:
    """Highest and lowest voltage of the nets that count, in every stage, in V. `more`: lines of in_the_air()."""
    board = load_boards()[CONTROLLER]
    deck = elements(board, None, fault.broken, False, BEATS) + box() + touching(fault, 0.002) + more
    deck += [f"Cg_{node(n)} {node(n)} 0 100p\nRg_{node(n)} {node(n)} 0 1e9" for n in board.nets if n != "0V"]
    pins = {pin: net for pin, net in board.part["U101"]["pins"].items() if pin.isdigit() or pin == "3V3a"}
    ask = [f"meas tran {what}_{n}_{net} {what} v({node(net)}) from={b - 0.0085:g} to={b - 0.0002:g}"
           for n, (_, b) in enumerate(STAGES.values()) for net in ("HB", "PERMIT", "SERVO_EN", "P2", "P3")
           for what in ("min", "max")]
    ask += [f"meas tran max_9_{net} max v({node(net)}) from=0.05 to=0.122" for net in pins.values()]
    text = ""
    for step in ("50u", "10u")[:ways]:
        try:
            text = run(deck, "\n".join([f"tran 20u {STAGES['contactors open'][1]} 0 {step} uic", *ask]))
            break
        except RuntimeError:
            continue
    found = {m[1].lower(): float(m[2]) for m in re.finditer(r"^(m\w\w_\d_\S+)\s*=\s*(\S+)", text, re.M | re.I)}
    if len(found) < len(ask):
        raise RuntimeError(f"{fault.name}: ngspice found no answer")
    return found


def controller_verdict(fault: Fault, ways: int = 3) -> str:
    found = [judged(levels(fault, more, ways)) for more in in_the_air(load_boards()[CONTROLLER], fault)]
    return min(found, key=lambda text: (not text.startswith("lost"), text == OFF))


def judged(v: dict[str, float]) -> str:
    at = {name: n for n, name in enumerate(STAGES)}
    part = lambda i: value(load_boards()[SUPERVISOR].part[i]["value"])                                     # noqa: E731
    beat, allow = (part(b) / (part(a) + part(b)) for a, b in (("R201", "R202"), ("R203", "R204")))
    volts = lambda what, stage, net: v[f"{what}_{at[stage]}_{net}".lower()]                               # noqa: E731
    if max(x for name, x in v.items() if name.startswith("max_9")) > 4:
        return "breaks the Teensy: the heartbeat ends"
    if (volts("max", "works", "HB") * beat < HIGH or volts("min", "works", "HB") * beat > LOW
            or volts("min", "works", "PERMIT") * allow < HIGH or volts("max", "works", "P2") > PIN_LOW
            or volts("max", "works", "P3") > PIN_LOW):
        return OFF
    lost = []
    for stage in ("hangs low", "hangs high"):
        high, low = volts("max", stage, "HB") * beat, volts("min", stage, "HB") * beat
        if high > LOW and low < HIGH and high - low > 0.3:
            lost.append(stage)
    if volts("max", "withdraws the permit", "PERMIT") * allow > LOW:
        lost.append("permit")
    if volts("min", "stop", "P2") < PIN_HIGH:
        lost.append("stop request")
    if volts("max", "stop", "SERVO_EN") > 0.3:
        lost.append("servo power")
    if volts("min", "contactors open", "P3") < PIN_HIGH:
        lost.append("feedback")
    return said(lost)


# --- the study ------------------------------------------------------------------------------------------------------

OFF = "power goes off"
HEAD = """\
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

# What one short or one open pin does to the two halves of the board. Simulated by electrical/pcb/shorts.py, not
# measured.
# power goes off:   K3 or K2 lets go at once, or they never close. That is safe, and everybody notices.
# breaks the Teensy: more than 4 V on one of its pins. It dies, the heartbeat ends, and the power goes off.
# no guard is lost: everything below still works.
# lost:             these guards do nothing any more. Both stop switches still cut the power: `stop` holds the proof.
#
# Guards of the supervisor. heartbeat low, heartbeat high: K3 lets go when the heartbeat stands still. permit: K3 lets
# go when the permit goes. over-voltage: K3 lets go when the bus gets too high. The comparator that watches the supply
# is a second one for the same case, and its loss alone does not count. precharge: K2 waits until the bus is charged.
# Guards of the controller. hangs low, hangs high: the heartbeat ends with the program. permit: the program can take the
# permit away. stop request, feedback: the program sees the stop switch and the contactors. servo power: a stop takes
# the power of neck, jaw and tail away.
"""


def said(lost: list[str]) -> str:
    return "lost: " + ", ".join(lost) if lost else "no guard is lost"


@dataclass(frozen=True)
class Half:
    """What the study does with one half of the board."""

    number: str
    faults: Callable[[], list[Fault]]
    verdict: Callable[..., str]     # fault, and how many ways to calculate it may be tried
    box: Callable[[], list[str]]

    def mark(self) -> str:
        """Changes with every part and value, so that old results are not taken for a new circuit."""
        circuit = [[p["id"], p["type"], p["value"], sorted(p["pins"].items())]
                   for p in load_boards()[self.number].parts]
        return hashlib.sha256(json.dumps([circuit, self.box()]).encode()).hexdigest()[:12]


STUDIES = {"supervisor": Half(SUPERVISOR, supervisor_faults, supervisor_verdict, around),
           "controller": Half(CONTROLLER, controller_faults, controller_verdict, box)}


def saved() -> dict[str, dict]:
    return yaml.safe_load(RESULTS.read_text()) if RESULTS.exists() else {}


def save(name: str, what: dict) -> None:
    """Writes one part of shorts.yaml and keeps the others."""
    parts = {**saved(), name: what}
    RESULTS.write_text(HEAD + yaml.safe_dump({n: parts[n] for n in (*STUDIES, "stop") if n in parts}, sort_keys=False,
                                             width=200))


def load_study(half: str) -> dict[str, str]:
    """Fault -> verdict, as far as shorts.yaml belongs to the circuit as it is now."""
    old = saved().get(half, {})
    return old.get("faults", {}) if old.get("circuit") == STUDIES[half].mark() else {}


def study(half: str, all_new: bool = False) -> dict[str, str]:
    """Tries what shorts.yaml does not hold yet."""
    s, known = STUDIES[half], {} if all_new else load_study(half)
    wanted = {f.name: f for f in s.faults()}

    def write() -> None:
        save(half, {"circuit": s.mark(), "faults": {n: known[n] for n in wanted if n in known}})

    def job(name: str, ways: int) -> tuple[str, str]:
        try:
            return name, s.verdict(wanted[name], ways)
        except RuntimeError as error:
            return name, f"not solved: {error}"
    if (sound := s.verdict(Fault())) != said([]):       # else every verdict below would be worthless
        raise SystemExit(f"{half}: the board without a fault does not work in the simulation: {sound}")
    todo = [n for n in wanted if n not in known]
    print(f"{half}: {len(wanted)} faults, {len(todo)} of them to try", flush=True)
    for ways in (1, 3):                                 # some faults swing and take many minutes: they come last
        with ThreadPoolExecutor(2) as pool:
            for done in as_completed([pool.submit(job, name, ways) for name in todo if name not in known]):
                name, text = done.result()
                if text.startswith("not solved"):
                    print(f"{name}: {text if ways > 1 else 'later'}", flush=True)
                else:
                    print(f"{name}: {text}", flush=True)
                    known[name] = text
                    write()
    write()
    return {n: known[n] for n in wanted if n in known}


# --- the emergency stop, whatever the boards do -----------------------------------------------------------------------

def thin(w: Wiring) -> dict[str, float]:
    """Terminals whose wire comes through a resistor of 10 kΩ or more: terminal -> ohms. Those that measure the 48 V."""
    out = {}
    for wire in w.wires.values():
        for here, there in ((wire.start, wire.end), (wire.end, wire.start)):
            other = w.devices[split(there)[0]]
            if split(here)[0] in ("IO", "SUP") and other["kind"] == "resistor" and other["ohms"] >= 10e3:
                out[here] = other["ohms"]
    return out


def worst(w: Wiring) -> Iterator[stop_model.Failure]:
    """The boards do the worst they can to each terminal that has a wire, and to all of them at once.

    Two terminals that both hang on 100 kΩ are left out: 54 V drive 0.3 mA through both, which no bus lives on. The stop
    model takes every wire for a good one.
    """
    small = thin(w)
    for device in ("IO", "SUP"):
        for t in w.terminals(device):
            for text, rail in (("24 V", "PS2.+"), ("0 V", "PS2.-"), ("5 V", "U4.+Vout")):
                yield stop_model.Failure(f"{device}.{t} touches {text}", "board", joined=((f"{device}.{t}", rail),))
        for a, b in combinations(w.terminals(device), 2):
            if {f"{device}.{a}", f"{device}.{b}"} <= set(small):
                continue
            yield stop_model.Failure(f"{device}.{a} touches {device}.{b}", "board",
                                     joined=((f"{device}.{a}", f"{device}.{b}"),))
    everything = {"K3 driver": True, "K2 driver": True, "pump": True, "trip": False, "permit": True, "heartbeat": True,
                  "stop request": False, "feedback": True}
    yield stop_model.Failure("every output of both boards stays on and every input lies", "board", stuck=everything)


def stop_problems(setups: tuple[str, ...] = tuple(stop_model.DELAY)) -> tuple[int, list[str]]:
    """Number of trials, and what keeps an emergency stop from cutting the power. The second must be empty."""
    demands = [d for d, two_channels in stop_model.DEMANDS.items() if two_channels]
    wiring: Wiring = load_wiring()
    out, count = [], 0
    for setup in setups:
        for failure in worst(wiring):
            for demand in demands:
                count += 1
                wrong = stop_model.problems(stop_model.trial(setup, failure, demand, wiring), setup)
                out += [f"{setup}, {demand}: {failure.text}: {x}" for x in wrong]
    return count, out


def stop_mark() -> str:
    """Changes with all that the stop model sees of the wiring, with the terminals, and with the model itself."""
    w = load_wiring()
    data = [[[d, v["kind"], v.get("ohms"), w.terminals(d), w.inside(d)] for d, v in w.devices.items()],
            [[x.id, x.group, x.start, x.end] for x in w.wires.values()], w.data["mates"], w.data["setups"],
            [sorted(b.leads) for b in load_boards().values()],
            Path(stop_model.__file__).read_text().split('"""', 2)[2]]                       # without its docstring
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()[:12]


def stop_study() -> tuple[int, list[str]]:
    """stop_problems(), as shorts.yaml remembers it for this wiring."""
    old = saved().get("stop", {})
    if old.get("wiring") != stop_mark():
        return 0, ["wiring or terminals have changed since. Run python -m electrical.pcb.shorts --stop"]
    return old["trials"], old["wrong"]


def main() -> int:
    if "--list" in sys.argv:
        for half in ("supervisor", "controller"):
            pairs = neighbors(half)
            print(f"{half}: {len(pairs)} pairs of nets are {NEAR} mm or less apart, 0 V not counted")
            for p in pairs:
                print(f"  {p.distance:4.2f} mm  {p.a} / {p.b}  at {p.at} on {p.layer}")
        return 0
    if "--stop" in sys.argv:
        count, wrong = stop_problems()
        save("stop", {"wiring": stop_mark(), "trials": count, "wrong": wrong})
        print("\n".join(wrong) or f"Whatever the boards do, both stop switches cut the power: {count} trials")
        return 1 if wrong else 0
    missing = 0
    for half in [h for h in STUDIES if h in sys.argv] or STUDIES:
        known = study(half, "--all" in sys.argv)
        missing += len(STUDIES[half].faults()) - len(known)
        for text in sorted(set(known.values())):
            print(f"{sum(v == text for v in known.values()):4d}  {text}")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
