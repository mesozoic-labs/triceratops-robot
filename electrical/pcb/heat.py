# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""How warm the board gets: tracks and areas from their currents, and the whole board from its parts.

    python -m electrical.pcb.heat       every way of layout.yaml that carries more than a signal, then the whole board

Each way starts at some pads of a net and ends at others. The copper between them, with all its areas and vias as they
are in the board file, becomes a net of small resistors, one for each 0.1 mm. That gives the ohms, and the heat of every
spot. The heat spreads in copper and board and leaves through the air on both sides. A single track of 1 mm with 2.4 A
gets 10 K warmer in this model, as in the table IPC-2221 that board designers use.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from electrical.pcb.board import LAYERS, ORIGIN, VIA, halves, pad_places, point, routes
from electrical.pcb.project import BOARD, layout
from electrical.pcb.results import load_results
from electrical.pcb.router import SIDES, copper
from electrical.pcb.sexpr import every, get, parse

STEP = 0.1                          # mm, coarser where a way is long
MOST = 400_000                      # cells
THICK = np.array([0.035, 0.0152, 0.0152, 0.035])        # mm of copper in LAYERS: 1 oz outside, 0.5 oz inside
GAPS = (0.21, 1.065, 0.21)          # mm between the layers of a usual board of 1.6 mm
OHM_MM = 2.0e-5                     # copper at 60 °C
PLATING = 0.018                     # mm of copper in a hole, the least that makers promise
COPPER, PLASTIC = 0.39, 0.0008      # W/(mm K), along the board
AIR = 2 * 10e-6                     # W/(mm² K), both sides together, no fan
Box = tuple[float, float, float, float]


@dataclass(frozen=True)
class Way:
    """A current between two groups of pads."""

    name: str
    amps: float
    ohms: float
    kelvin: float                   # warmer than the air around it
    limit: float
    where: tuple[float, float]


@lru_cache
def filled() -> list[tuple[str, str, list[tuple[float, float]]]]:
    """The filled areas of the board file: net, layer, corners in mm from the corner of the board."""
    tree = parse(BOARD.read_text())
    return [(get(z, "net_name"), get(p, "layer"),
             [(float(q[1]) - ORIGIN[0], float(q[2]) - ORIGIN[1]) for q in every(p, "pts", "xy")])
            for z in every(tree, "zone") for p in every(z, "filled_polygon")]


@lru_cache
def vias() -> list[tuple[str, tuple[float, float]]]:
    out = [(net, rest[0]) for what, net, *rest in routes() if what == "via"]
    return out + [(halves(net), point(p)) for net, *places in layout()["vias"] for p in places]


@lru_cache
def shapes() -> list[tuple[str, int, int, list[float]]]:
    """Pads, tracks and vias: net, layers, kind and numbers, as router.copper() gives them. 3 means all layers."""
    out = [(net, layers, kind, numbers) for net, layers, _, _, kind, numbers in copper()]
    out += [(net, 3, 1, [*at, *at, VIA[0]]) for net, at in vias()]
    for what, net, *rest in routes():
        if what == "track":
            layer, width, points = rest
            out += [(net, SIDES[layer], 1, [*a, *b, width]) for a, b in zip(points, points[1:])]
    return out


def draw(net: str, box: Box, step: float) -> np.ndarray:
    """How much of each cell is copper of the net, or of any net for "": layer, row, column."""
    x0, y0, x1, y1 = box
    fine, size = 5 / step, (round((x1 - x0) / step) * 5, round((y1 - y0) / step) * 5)
    on = lambda p: ((p[0] - x0) * fine, (p[1] - y0) * fine)                                         # noqa: E731
    pictures = {layer: Image.new("L", size) for layer in LAYERS}
    pens = {layer: ImageDraw.Draw(p) for layer, p in pictures.items()}
    for n, layer, corners in filled():
        if net in ("", n):
            pens[layer].polygon([on(p) for p in corners], fill=1)
    for n, bits, kind, numbers in shapes():
        if net not in ("", n):
            continue
        for layer in LAYERS if bits == 3 else ("F.Cu",) if bits == 1 else ("B.Cu",):
            if kind == 1:
                ax, ay, bx, by, width = numbers
                r, (ax, ay), (bx, by) = width / 2 * fine, on((ax, ay)), on((bx, by))
                long = math.hypot(bx - ax, by - ay) or 1
                dx, dy = (by - ay) / long * r, (ax - bx) / long * r
                pens[layer].polygon([(ax + dx, ay + dy), (bx + dx, by + dy), (bx - dx, by - dy), (ax - dx, ay - dy)],
                                    fill=1)
                for x, y in ((ax, ay), (bx, by)):
                    pens[layer].ellipse((x - r, y - r, x + r, y + r), fill=1)
            else:
                corners = list(zip(numbers[::2], numbers[1::2]))
                if kind == 0:
                    corners = [(numbers[i], numbers[j]) for i, j in ((0, 1), (2, 1), (2, 3), (0, 3))]
                pens[layer].polygon([on(p) for p in corners], fill=1)
    whole = np.stack([np.asarray(pictures[layer], dtype=float) for layer in LAYERS])
    rows, columns = size[1] // 5, size[0] // 5
    return whole.reshape(len(LAYERS), rows, 5, columns, 5).mean(axis=(2, 4))


class Net:
    """Resistors between numbered nodes. The same sums serve for currents and for heat."""

    def __init__(self, size: int):
        self.size, self.links = size, []

    def join(self, a: np.ndarray, b: np.ndarray, g: np.ndarray | float) -> None:
        self.links.append((a.ravel(), b.ravel(), np.broadcast_to(g, a.shape).ravel()))

    def neighbors(self, number: np.ndarray, sheet: np.ndarray) -> list[tuple]:
        """Joins every cell with the next one in its row and in its column."""
        out = []
        for axis in (number.ndim - 1, number.ndim - 2):
            one, two = [slice(None)] * number.ndim, [slice(None)] * number.ndim
            one[axis], two[axis] = slice(None, -1), slice(1, None)
            one, two = tuple(one), tuple(two)
            both = (number[one] >= 0) & (number[two] >= 0)
            a, b, g = number[one][both], number[two][both], 2 / (1 / sheet[one][both] + 1 / sheet[two][both])
            self.join(a, b, g)
            out.append((one, both, a, b, g))
        return out

    def solve(self, given: np.ndarray, to_ground: np.ndarray | float) -> np.ndarray:
        a, b, g = (np.concatenate([x[k] for x in self.links]) for k in range(3))
        n, all_nodes = self.size, np.arange(self.size)
        matrix = coo_matrix((np.concatenate([g, g, -g, -g, np.broadcast_to(to_ground, (n,))]),
                             (np.concatenate([a, b, a, b, all_nodes]), np.concatenate([a, b, b, a, all_nodes]))),
                            shape=(n, n))
        return spsolve(matrix.tocsc(), given)


def temperature(watts: np.ndarray, cover: np.ndarray, step: float) -> np.ndarray:
    """Kelvin above the air in every cell, from the watts in every cell and the copper of all layers."""
    number = np.arange(watts.size).reshape(watts.shape)
    net = Net(watts.size)
    net.neighbors(number, COPPER * np.tensordot(THICK, cover, 1) + PLASTIC * 1.6)
    return net.solve(watts.ravel(), AIR * step ** 2).reshape(watts.shape)


def solve(name: str, start: list[str], end: list[str], amps: float, room: float = 10.0
          ) -> tuple[float, float, tuple[float, float]]:
    """Ohms between the two groups of pads, the rise in kelvin at the warmest spot, and where that is. Looks at the
    copper that lies up to `room` mm beside the pads, and farther when there is no way."""
    places = {i: (x - w / 2, y - h / 2, x + w / 2, y + h / 2, kind != "smd")
              for i, ((x, y), (w, h), kind) in pad_places().items() if i in start + end}
    size = layout()["board"]
    box = (max(0, min(b[0] for b in places.values()) - room), max(0, min(b[1] for b in places.values()) - room),
           min(size["width"], max(b[2] for b in places.values()) + room),
           min(size["height"], max(b[3] for b in places.values()) + room))
    step = max(STEP, math.sqrt((box[2] - box[0]) * (box[3] - box[1]) * len(LAYERS) / MOST))
    part = draw(name, box, step)
    part[part < 0.25] = 0
    layers, rows, columns = part.shape
    number = -np.ones(part.shape, dtype=int)
    number[part > 0] = np.arange((part > 0).sum())
    net = Net(int((part > 0).sum()) + 2)
    sheet = (THICK / OHM_MM)[:, None, None] * part                                      # siemens of a square
    flows = net.neighbors(number, sheet)
    barrels = []
    for x, y in [at for n, at in vias() if n == name]:
        c, r = int((x - box[0]) / step), int((y - box[1]) / step)
        if 0 <= r < rows and 0 <= c < columns:
            for n, gap in enumerate(GAPS):
                if min(number[n, r, c], number[n + 1, r, c]) >= 0:
                    barrels.append((number[n, r, c], number[n + 1, r, c],
                                    math.pi * VIA[1] * PLATING / OHM_MM / gap, r, c))
    for a, b, g, *_ in barrels:
        net.join(np.array([a]), np.array([b]), g)
    for group, node in ((start, net.size - 2), (end, net.size - 1)):
        for i in group:
            x1, y1, x2, y2, through = places[i]
            r1, r2, c1, c2 = (int(round((v - o) / step))
                              for v, o in ((y1, box[1]), (y2, box[1]), (x1, box[0]), (x2, box[0])))
            for n in range(layers) if through else (0,):
                cells = number[n, r1:r2, c1:c2]
                net.join(np.full((cells >= 0).sum(), node), cells[cells >= 0], 1e5)      # the solder evens out the pad
    given = np.zeros(net.size)
    given[-2], given[-1] = amps, -amps
    volts = net.solve(given, 1e-9)
    ohms = float(volts[-2] - volts[-1]) / amps
    if ohms > 1:
        if room > 100:
            raise ValueError(f"{name}: no copper leads from {start} to {end}")
        return solve(name, start, end, amps, 4 * room)
    watts = np.zeros(part.shape)
    for one, both, a, b, g in flows:
        some = np.zeros(both.shape)
        some[both] = g * (volts[a] - volts[b]) ** 2
        watts[one] += some
    warm = watts.sum(axis=0)
    for a, b, g, r, c in barrels:
        warm[r, c] += g * (volts[a] - volts[b]) ** 2
    kelvin = temperature(warm, part, step)
    r, c = np.unravel_index(int(kelvin.argmax()), kelvin.shape)
    return ohms, float(kelvin.max()), (round(box[0] + c * step, 1), round(box[1] + r * step, 1))


@lru_cache
def ways() -> list[Way]:
    out = []
    for name, net, start, end, amps, limit in layout()["currents"]:
        ohms, kelvin, where = solve(halves(net), start, end, amps)
        out.append(Way(name, amps, ohms, kelvin, limit, where))
    return out


@lru_cache
def warm_board(step: float = 0.5) -> tuple[np.ndarray, dict[str, float]]:
    """Kelvin above the air all over the board when everything works, and below each part that gets warm."""
    size, found = layout()["board"], load_results()
    heat = dict(layout()["watts"])
    for some in (*found["watts"].values(), {i: x for i, x in found["pump"]["TR-E-102"].items() if i.startswith("R")}):
        heat |= some
    cover = draw("", (0, 0, size["width"], size["height"]), step)
    watts = np.zeros(cover.shape[1:])
    spots = {}
    for i, amount in heat.items():
        pads = [(int(y / step), int(x / step)) for pad, ((x, y), _, _) in pad_places().items()
                if pad.split(".")[0] == i]
        spots[i] = pads
        for r, c in pads:
            watts[r, c] += amount / len(pads)
    kelvin = temperature(watts, cover, step)
    return kelvin, {i: max(float(kelvin[r, c]) for r, c in pads) for i, pads in spots.items()}


def main() -> int:
    for w in ways():
        print(f"{'ok  ' if w.kelvin <= w.limit else 'FAIL'} {w.name}: {w.amps:g} A, {1000 * w.ohms:.1f} mΩ, "
              f"{1000 * w.ohms * w.amps:.0f} mV, {w.kelvin:.1f} K of {w.limit:g} K at {w.where[0]}, {w.where[1]}")
    kelvin, spots = warm_board()
    print(f"the whole board is {kelvin.mean():.0f} K warmer than the air on average and {kelvin.max():.0f} K at most; "
          + ", ".join(f"{i} {k:.0f} K" for i, k in sorted(spots.items(), key=lambda x: -x[1])[:8]))
    return 1 if any(w.kelvin > w.limit for w in ways()) else 0


if __name__ == "__main__":
    sys.exit(main())
