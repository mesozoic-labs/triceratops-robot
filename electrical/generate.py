# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Writes every picture and every table that is made from the data in this folder.

    python -m electrical.generate             pictures, tables, and the netlist of the supervisor board (about 20 s)
    python -m electrical.generate --full      also the tables of failures and simulations (4 to 6 minutes, ngspice)
    python -m electrical.generate --check     write nothing, fail if a file is out of date. Also with --full

Tables stand in the documents between <!-- table: NAME --> and <!-- end -->. Everything outside these marks is written
by hand.
"""

from __future__ import annotations

import re
import sys
from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor

import yaml

from electrical import calc, tables
from electrical.boards import load_boards
from electrical.netlist import load_wiring
from electrical.pictures import blocks, circuit, layout
from electrical.pictures.board import BoardPicture
from electrical.pictures.box import BoxPicture
from electrical.pictures.cables import harness, pin_to_pin
from electrical.simulate import supervisor_file
from electrical.stop_model import DELAY
from robot.definition import ROOT

PICTURES = "docs/guide/images/wiring"
DOCUMENTS = ("electrical/README.md", "electrical/power.md", "electrical/stop_circuit.md", "electrical/can.md",
             "electrical/boards.md", "electrical/robot.md", "docs/guide/12-wire-the-leg.md")
MARK = re.compile(r"(<!-- table: ([\w-]+) -->\n)(.*?)(<!-- end -->)", re.S)


def picture(name: str) -> str:
    """One picture by its name, without .svg."""
    w, boards = load_wiring(), load_boards()
    if name.startswith("step-"):
        step = next(s for s in w.data["steps"] if s["id"] == name[5:])
        title, wires = f"Step {step['id']}: {step['title']}", [w.wires[i] for i in step["wires"]]
        if step["view"] == "plate":
            return BoxPicture(w, "leg", wires, title, untwist=True, least=layout.LETTERS).draw()
        return harness(w, title) if step["view"] == "harness" else pin_to_pin(w, title, wires)
    if name.startswith("board-"):
        b = boards[f"TR-E-{name[6:9]}"]
        return BoardPicture(b, f"{b.number} {b.data['name']}: where each wire goes").wires()
    limits = {"supply": f"{calc.SUPPLY_VOLTAGE:g} V, limit {calc.SUPPLY_LIMIT:g} A, over-voltage {calc.SUPPLY_OVP:g} V",
              "clamp": f"brakes above supply + {calc.CLAMP_ON[1]:g} V"}
    robot = {"battery": "2 × 6S in series, with BMS", "tether": "48 V supply, for work on a cable",
             "or": "no back-feeding", "main": "60 A, with precharge", "clamp": "active clamp, at most 5 Ω",
             "leg": "pitch and flexion drive", "servo": "12 V for everything that moves in head, tail and back",
             "dcdc": "24 V isolated for stop circuit and Teensy, 12 V for the computer, 5 V for eyes, light, sound",
             "stop": "opens after a fixed delay", "radio": "stops when the signal is lost", "fuse": "15 to 20 A each"}
    rails = yaml.safe_load((ROOT / "robot/expression.yaml").read_text())["power"]["rails"]
    return {
        "box-layout": lambda: layout.box_layout(w, "Where everything sits on the mounting plate"),
        "box-holes": lambda: layout.box_holes(w, "Holes in the walls of the box, seen from inside"),
        "from-the-rig": lambda: layout.kept(w, "What stays of the motor rig's box, with the leg's wire numbers"),
        "tr-e-103": lambda: layout.power_plate(w, "Aluminium plate TR-E-103"),
        "circuit-48v": lambda: circuit.main_circuit(w, "48 V side").s.render(),
        "circuit-stop": lambda: circuit.stop_circuit(w, "Stop circuit").s.render(),
        "blocks-leg": lambda: blocks.box_blocks(
            w, "The electronics box and the leg", {**limits, "delay": f"delay {DELAY['stand']:g} s on the stand"}),
        "blocks-robot": lambda: blocks.robot_blocks("Robot: block diagram, a plan", robot, rails),
        "can-lines": lambda: blocks.can_lines(w, "CAN lines", "S101: switch 0 on"),
        "plugs": lambda: blocks.plugs("Which contact is which"),
    }[name]()


def names() -> list[str]:
    steps = [f"step-{s['id']}" for s in load_wiring().data["steps"]]
    boards = [f"board-{n[-3:]}-wires" for n in load_boards()]
    return [*steps, *boards, "from-the-rig", "box-layout", "box-holes", "tr-e-103", "circuit-48v", "circuit-stop",
            "blocks-leg", "blocks-robot", "can-lines", "plugs"]


def documents(full: bool) -> Iterator[tuple[str, str]]:
    """The documents with fresh tables."""
    fresh = tables.tables() | (tables.SLOW if full else {})
    known = set(fresh) | set(tables.SLOW)
    for path in DOCUMENTS:
        text = (ROOT / path).read_text()

        def new(m: re.Match) -> str:
            if m[2] not in known:
                raise ValueError(f"{path}: there is no table {m[2]}")
            return f"{m[1]}{fresh[m[2]]()}\n{m[4]}" if m[2] in fresh else m[0]
        yield path, MARK.sub(new, text)


def outputs(full: bool = False) -> Iterator[tuple[str, str]]:
    yield "electrical/spice/supervisor.sub", supervisor_file()
    yield from documents(full)
    with ProcessPoolExecutor(2) as pool:
        for name, text in zip(names(), pool.map(picture, names())):
            yield f"{PICTURES}/{name}.svg", text


def main() -> int:
    check, stale = "--check" in sys.argv, []
    for path, text in outputs("--full" in sys.argv):
        target = ROOT / path
        if target.exists() and target.read_text() == text:
            continue
        stale.append(path)
        print(f"{'OUT OF DATE' if check else 'wrote'} {path}")
        if not check:
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(text)
    if not stale:
        print("everything is up to date")
    elif check:
        print("\nRun `python -m electrical.generate`, after a change of the circuit with --full. Commit the result.")
    return 1 if check and stale else 0


if __name__ == "__main__":
    sys.exit(main())
