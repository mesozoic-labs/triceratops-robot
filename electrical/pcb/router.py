# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Lays the tracks that layout.yaml does not name, and writes them into routes.txt.

Called by `python -m electrical.pcb.board --route`. The work is done by router.cpp, so it needs a C++ compiler: g++,
clang++, or the one that CXX names. It takes about two minutes. Look at the result: a router knows distances, not
reasons.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
from collections.abc import Iterator
from pathlib import Path

from electrical.pcb.board import FIDUCIAL_ROOM, HEAD, ROUTES, VIA, fitted, halves, point, rectangle, turn
from electrical.pcb.footprints import pads
from electrical.pcb.project import CLASSES, DEFAULT, FAR, HERE, ToolError, class_of, layout, net_name, pad_nets

STEP = 0.1                          # mm, the grid
KINDS = ["Default", *CLASSES]
SIDES = {"F.Cu": 1, "B.Cu": 2}
HEAD_LINES = """\
# Tracks and vias as the router left them: net, layer, width, then points. Or net, "via", place. In mm from the upper
# left corner of the board. Written by electrical/pcb/router.py, read by electrical/pcb/board.py.
"""


def distance(a: str, b: str, pad: bool) -> float:
    """What two classes keep between each other. `pad`: one of the two is the pad of a part."""
    usual = max((CLASSES.get(k) or DEFAULT)["clearance"] for k in (a, b))
    far = [mm for _, one, other, mm in FAR if (a in one and b in other) or (b in one and a in other)]
    return max(usual, far[-1]) if far and not pad else usual


def copper() -> Iterator[tuple[str, int, int, int, int, list[float]]]:
    """What is there before the router starts: net, layers, class, role, kind of shape and numbers, as in router.cpp."""
    nets = pad_nets()
    for i, (_, _, name) in fitted().items():
        x, y, a = layout()["places"][i]
        for n, p in enumerate(pads(name)):
            net = nets.get(f"{i}.{p['number']}", f"nothing_{i}_{n}")
            dx, dy = turn(p["x"], p["y"], a)
            w, h = p["size"][::-1] if round((a + p["turn"]) / 90) % 2 else p["size"]
            hole = p["kind"] != "smd"
            # nothing forces a test point to stand close to anything, so it keeps the distance of a track
            kind = KINDS.index(class_of(net.split("/")[-1])) + (0 if i.startswith("TP") else len(KINDS))
            if p["shape"] in ("circle", "oval"):
                r = min(w, h) / 2
                shape = 1, [x + dx - w / 2 + r, y + dy - h / 2 + r, x + dx + w / 2 - r, y + dy + h / 2 - r, 2 * r]
            else:
                shape = 0, [x + dx - w / 2, y + dy - h / 2, x + dx + w / 2, y + dy + h / 2]
            yield net, 3 if hole else 1, kind, 2 if hole else 1, *shape
    for net, layer, width, *points in layout()["tracks"]:
        kind = KINDS.index(class_of(net.split(":")[-1]))
        for a, b in zip(points, points[1:]):
            yield halves(net), SIDES[layer], kind, 0, 1, [*point(a), *point(b), width]
    for net, *places in layout()["vias"]:
        for x, y in map(point, places):
            yield halves(net), 3, KINDS.index(class_of(net.split(":")[-1])), 2, 1, [x, y, x, y, VIA[0]]
    for area in layout()["areas"]:
        if area["layer"] in SIDES:
            yield (halves(area["net"]), SIDES[area["layer"]], KINDS.index(class_of(area["net"].split(":")[-1])), 0, 2,
                   [v for p in area["points"] for v in p])


def task() -> str:
    """The input of router.cpp."""
    plan = layout()
    w, h = plan["board"]["width"], plan["board"]["height"]
    left, right = plan["gap"]
    out = [f"board {w} {h} {STEP}"]
    out += [f"class {(CLASSES.get(k) or DEFAULT)['track_width']}" for k in KINDS * 2]
    twice = [(k, pad) for pad in (False, True) for k in KINDS]
    out += [f"gap {i} {j} {distance(a, b, p or q)}" for i, (a, p) in enumerate(twice)
            for j, (b, q) in enumerate(twice[:i + 1])]
    planes = {halves(a["net"]): a["points"] for a in plan["areas"] if a["layer"] == "In2.Cu"}
    ground = {net_name("TR-E-102", "0V"): rectangle(0.5, 0.5, left, h - 0.5),
              net_name("TR-E-101", "0V"): rectangle(right, 0.5, w - 0.5, h - 0.5)}
    shapes = list(copper())
    nets = sorted({s[0] for s in shapes})
    for net in nets:
        corners = [v for p in {**planes, **ground}.get(net, ()) for v in p]
        out.append(f"net {net} {KINDS.index(class_of(net.split('/')[-1]))} {int(net in ground)} {len(corners) // 2} "
                   + " ".join(map(str, corners)))
    out += [f"shape {nets.index(net)} {' '.join(map(str, rest))} {len(numbers)} " + " ".join(f"{v:.4f}"
                                                                                             for v in numbers)
            for net, *rest, numbers in shapes]
    out += [f"closed {x} {y} {HEAD}" for x, y in plan["holes"]]
    out += [f"closed {x} {y} {FIDUCIAL_ROOM}" for x, y in plan["fiducials"] + plan["tooling"]]
    out.append(f"strip {left} 0 {right} {h} 0")
    out += [f"strip {x - a / 2} {y - b / 2} {x + a / 2} {y + b / 2} 0.5" for x, y, a, b in plan["slots"]]
    return "\n".join(out) + "\n"


def solve(given: str, passes: int = 60) -> str:
    """The tracks and vias that router.cpp finds for a task."""
    compiler = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        raise ToolError("no C++ compiler is found. Install g++, or set CXX to its path")
    with tempfile.TemporaryDirectory() as folder:
        program, question, answer = (Path(folder, name) for name in ("router", "task", "result"))
        question.write_text(given)
        subprocess.run([compiler, "-O2", "-std=c++17", "-o", program, HERE / "router.cpp"], check=True)
        if subprocess.run([program, question, answer, str(passes)]).returncode:
            raise ToolError("the router found no way for every net. Move parts in layout.yaml, "
                            "or lay a track there by hand")
        return answer.read_text()


def route() -> None:
    ROUTES.write_text(HEAD_LINES + solve(task()))
