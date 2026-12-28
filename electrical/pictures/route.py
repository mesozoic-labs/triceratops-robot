# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Finds a way for each wire through the gaps between the devices, in right angles, without two wires on one line."""

from __future__ import annotations

import heapq
from bisect import bisect_left
from collections.abc import Sequence

import numpy as np

Point = tuple[float, float]
Box = tuple[float, float, float, float]             # x, y, width, height

LANE = 2.5                          # mm between the lanes that wires may use
APART = 2.3                         # mm that two parallel wires keep
BEND, CROSS, CLOSE = 14.0, 7.0, 120.0       # cost in mm of way: a corner, crossing a wire, running right beside one
EDGE = 1.2                          # mm that wires keep from a device


class Router:
    """All wires of one picture. The area is in mm."""

    def __init__(self, area: Box, obstacles: Sequence[Box], xs: Sequence[float] = (), ys: Sequence[float] = ()):
        x, y, w, h = area
        self.xs = np.array(_lanes(x, x + w, xs))
        self.ys = np.array(_lanes(y, y + h, ys))
        nx, ny = len(self.xs), len(self.ys)
        # cost of an edge to the right (h) and of one down (v), as a factor of nothing plus an extra
        self.h, self.v = np.zeros((ny, nx - 1)), np.zeros((ny - 1, nx))
        for bx, by, bw, bh in obstacles:
            x0, x1, y0, y1 = bx - EDGE, bx + bw + EDGE, by - EDGE, by + bh + EDGE
            rows = (self.ys > y0) & (self.ys < y1)
            columns = (self.xs > x0) & (self.xs < x1)
            self.h[np.ix_(rows, (self.xs[1:] > x0) & (self.xs[:-1] < x1))] = np.inf
            self.v[np.ix_((self.ys[1:] > y0) & (self.ys[:-1] < y1), columns)] = np.inf

    def _node(self, p: Point) -> tuple[int, int]:
        i, j = bisect_left(self.xs, p[0] - 1e-6), bisect_left(self.ys, p[1] - 1e-6)
        return min(j, len(self.ys) - 1), min(i, len(self.xs) - 1)

    def route(self, start: Point, end: Point, first: str = "", last: str = "") -> list[Point]:
        """The cheapest way. `first` and `last` say in which direction ("h" or "v") the wire leaves and arrives."""
        a, b = self._node(start), self._node(end)
        nx, xs, ys = len(self.xs), self.xs.tolist(), self.ys.tolist()
        h, v = self.h.tolist(), self.v.tolist()
        goal = (xs[b[1]], ys[b[0]])
        # a state is (row, column, direction of the last step)
        best: dict[int, float] = {}
        came: dict[int, int] = {}
        code = lambda j, i, d: (j * nx + i) * 2 + d                                     # noqa: E731
        todo: list[tuple[float, float, int]] = []
        for d in (0, 1):
            cost = BEND if first and first != "hv"[d] else 0.0
            best[code(*a, d)] = cost
            heapq.heappush(todo, (cost, cost, code(*a, d)))
        done = set()
        final = None
        while todo:
            _, cost, state = heapq.heappop(todo)
            if state in done:
                continue
            done.add(state)
            place, d = divmod(state, 2)
            j, i = divmod(place, nx)
            if (j, i) == b:
                final = state
                break
            for dj, di, nd in ((0, 1, 0), (0, -1, 0), (1, 0, 1), (-1, 0, 1)):
                jj, ii = j + dj, i + di
                if not (0 <= jj < len(ys) and 0 <= ii < nx):
                    continue
                extra = h[j][min(i, ii)] if nd == 0 else v[min(j, jj)][i]
                if extra == float("inf"):
                    continue
                way = abs(xs[ii] - xs[i]) + abs(ys[jj] - ys[j])
                new = cost + way + extra + (BEND if nd != d else 0.0)
                if (jj, ii) == b and last and last != "hv"[nd]:
                    new += BEND
                key = code(jj, ii, nd)
                if new < best.get(key, float("inf")) - 1e-9:
                    best[key] = new
                    came[key] = state
                    ahead = abs(xs[ii] - goal[0]) + abs(ys[jj] - goal[1])
                    heapq.heappush(todo, (new + ahead, new, key))
        if final is None:
            raise RuntimeError(f"no way from {start} to {end}")
        way, state = [], final
        while state is not None:
            j, i = divmod(state // 2, nx)
            way.append((xs[i], ys[j]))
            state = came.get(state)
        return _straight(way[::-1])

    def occupy(self, points: Sequence[Point], times: int = 1) -> None:
        """Later wires keep away from this one and avoid crossing it. `times=-1` takes that back."""
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            left, right, top, bottom = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
            if abs(y0 - y1) < 1e-6:
                near = np.abs(self.ys - y0) < APART
                self.h[np.ix_(near, (self.xs[1:] > left - APART) & (self.xs[:-1] < right + APART))] += CLOSE * times
                self.v[np.ix_((self.ys[1:] > y0) & (self.ys[:-1] <= y0),
                              (self.xs > left - 0.1) & (self.xs < right + 0.1))] += CROSS * times
            else:
                near = np.abs(self.xs - x0) < APART
                self.v[np.ix_((self.ys[1:] > top - APART) & (self.ys[:-1] < bottom + APART), near)] += CLOSE * times
                self.h[np.ix_((self.ys > top - 0.1) & (self.ys < bottom + 0.1),
                              (self.xs[1:] > x0) & (self.xs[:-1] <= x0))] += CROSS * times


def _lanes(low: float, high: float, exact: Sequence[float]) -> list[float]:
    """Evenly spaced lanes, and the exact places of the terminals. No lane right beside the place of a terminal."""
    keep = sorted({round(e, 3) for e in exact if low <= e <= high})
    count = int((high - low) / LANE)
    even = [low + (high - low) * i / count for i in range(count + 1)]
    return sorted(keep + [round(e, 3) for e in even if all(abs(e - k) > 0.8 for k in keep)])


def _straight(points: list[Point]) -> list[Point]:
    """Leaves out every point where the wire does not turn. Places of terminals and lanes differ by rounding only."""
    out = [points[0]]
    for i in range(1, len(points) - 1):
        three = out[-1], points[i], points[i + 1]
        if all(max(p[k] for p in three) - min(p[k] for p in three) > 0.002 for k in (0, 1)):
            out.append(points[i])
    return out + [points[-1]]
