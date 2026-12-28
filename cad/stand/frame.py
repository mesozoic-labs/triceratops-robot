# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The stand's skeleton as beams and springs: how far the hip gives way, and what each corner bracket has to hold.

Rails, posts and the two bars of the carriage are beams. Each corner bracket is a spring between two of them, and the
board is one wide beam under the rails. Nobody has measured how stiff a bracket of this kind is. BRACKET is an estimate,
and calc.py repeats the answer with brackets three times softer and three times stiffer.

A bracket is held by one screw on each leg, so friction alone keeps it from turning about that screw. Where the friction
is not enough, the bracket turns a little and leaves the rest of the moment to the others. `push` follows that until all
brackets hold.

mm, N, N·mm. Coordinates of the stand (model.py).
"""

from __future__ import annotations

import numpy as np

from cad.common import frame as fr
from cad.rig.calc import E_ALU, E_PLY, G_ALU, MU, PROFILE_TWIST, preload

from . import model as m

AREA = fr.PROFILES[40, 40]["kg_per_m"] / 2.7e-3         # mm2 of a profile
BEND = fr.PROFILES[40, 40]["i_weak"] * 1e4              # mm4
BRACKET = (15e3, 5e6)                   # N/mm along each axis, N·mm/rad about each axis: estimated
SCREWED = (50e3, 1e6)                   # the leg's spine on a bar, one M6 at each place
IN_WOOD = (5e3, 1e5)                    # rail on the board, M8 with a large washer; bar unit on a rail
TABLE = (20e3, 1e6)                     # batten on the table
GRIP_R = 11.0                           # mean radius of the ring that a screw presses on a slot's lips: estimated
END = fr.BRACKET_LEG - m.HOLE               # from a bracket's screw to the end of its leg
Point = tuple[float, float, float]


def _skew(r) -> np.ndarray:
    """For small turns w, w × r = -_skew(r) @ w."""
    return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])


class Skeleton:
    def __init__(self) -> None:
        self.at: list[np.ndarray] = []
        self.pieces: list[tuple[int, int | None, np.ndarray]] = []
        self.joints: dict[str, tuple[int, int | None, np.ndarray, np.ndarray]] = {}
        self.brackets: dict[str, tuple[tuple[Point, Point], tuple[Point, Point]]] = {}

    def node(self, at: Point) -> int:
        self.at.append(np.array(at, float))
        return len(self.at) - 1

    def bar(self, points: list[Point], area: float, bend: tuple[float, float], twist: float, e: float, g: float
            ) -> dict[Point, int]:
        """A straight beam through these points. bend: about the two axes across it that lie closest to x and to z."""
        points = sorted(set(points))
        nodes = {p: self.node(p) for p in points}
        for a, b in zip(points, points[1:]):
            self._beam(nodes[a], nodes[b], e * area, (e * bend[0], e * bend[1]), g * twist)
        return nodes

    def _beam(self, a: int, b: int, ea: float, ei: tuple[float, float], gj: float) -> None:
        d = self.at[b] - self.at[a]
        long = float(np.linalg.norm(d))
        ex = d / long
        ez = np.array([1.0, 0, 0]) if abs(ex[2]) > 0.9 else np.array([0, 0, 1.0])
        ey = np.cross(ez, ex)
        turn = np.kron(np.eye(4), np.array([ex, ey, ez]))
        k = np.zeros((12, 12))
        for (i, j), v in (((0, 6), ea / long), ((3, 9), gj / long)):
            k[np.ix_((i, j), (i, j))] += v * np.array([[1, -1], [-1, 1]])
        # a deflection along the local y bends the beam about the local z, and the other way round
        for (d1, t1, d2, t2), stiff, sign in (((1, 5, 7, 11), ei[1], 1.0), ((2, 4, 8, 10), ei[0], -1.0)):
            c = stiff / long ** 3
            s = sign * long
            k[np.ix_((d1, t1, d2, t2), (d1, t1, d2, t2))] += c * np.array([
                [12, 6 * s, -12, 6 * s], [6 * s, 4 * long ** 2, -6 * s, 2 * long ** 2],
                [-12, -6 * s, 12, -6 * s], [6 * s, 2 * long ** 2, -6 * s, 4 * long ** 2]])
        self.pieces.append((a, b, turn.T @ k @ turn))

    def joint(self, name: str, a: int, b: int | None, at: Point, stiff: tuple[float, float]) -> None:
        """A spring at the point `at` between two nodes, or between a node and the ground."""
        def moves(n: int) -> np.ndarray:
            out = np.eye(6)
            out[:3, 3:] = -_skew(np.array(at) - self.at[n])
            return out
        k = np.diag([stiff[0]] * 3 + [stiff[1]] * 3)
        self.joints[name] = (a, b, k, np.hstack([moves(a), -moves(b)]) if b is not None else moves(a))

    def solve(self, loads: dict[int, np.ndarray]) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """Moves of all nodes (x, y, z, turns about x, y, z), and in each joint the force on its first partner."""
        n = 6 * len(self.at)
        k, f = np.zeros((n, n)), np.zeros(n)
        springs = [(a, b, reach.T @ stiff @ reach) for a, b, stiff, reach in self.joints.values()]
        for a, b, piece in self.pieces + springs:
            rows = [*range(6 * a, 6 * a + 6), *(range(6 * b, 6 * b + 6) if b is not None else ())]
            k[np.ix_(rows, rows)] += piece
        for node, load in loads.items():
            f[6 * node:6 * node + 6] += load
        u = np.linalg.solve(k, f)
        forces = {}
        for name, (a, b, stiff, reach) in self.joints.items():
            own = np.concatenate([u[6 * a:6 * a + 6], u[6 * b:6 * b + 6]]) if b is not None else u[6 * a:6 * a + 6]
            forces[name] = -stiff @ reach @ own
        return u.reshape(-1, 6), forces

    def settle(self, loads: dict[int, np.ndarray]) -> tuple[np.ndarray, dict[str, np.ndarray], dict[str, tuple]]:
        """As `solve`, and each bracket that would turn on its screw gives way until its friction holds the rest.
        Also returns pull at the slot nut and share of the friction for the harder loaded leg of each bracket."""
        for _ in range(60):
            u, forces = self.solve(loads)
            needs, slips = {}, False
            for name, legs in self.brackets.items():
                # the joint's force acts on the first profile, so the first leg feels it and the second its opposite
                got = [leg_load(sign * forces[name][:3], sign * forces[name][3:], *one)
                       for sign, one in zip((1.0, -1.0), legs)]
                needs[name] = tuple(map(max, zip(*got)))
                if needs[name][1] > 1.0:
                    slips = True
                    self.joints[name][2][3:, 3:] *= 0.8
            if not slips:
                break
        return u, forces, needs

    def bending(self, u: np.ndarray, nodes: dict[Point, int]) -> float:
        """The largest bending moment at any node of a beam, N·mm."""
        worst, ordered = 0.0, sorted(nodes)
        index = {(a, b): k for a, b, k in self.pieces}
        for one, two in zip(ordered, ordered[1:]):
            a, b = nodes[one], nodes[two]
            ends = index[a, b] @ np.concatenate([u[a], u[b]])
            along = (self.at[b] - self.at[a]) / np.linalg.norm(self.at[b] - self.at[a])
            for turn in (ends[3:6], ends[9:12]):
                worst = max(worst, float(np.linalg.norm(turn - along * (turn @ along))))
        return worst


def leg_load(force: np.ndarray, moment: np.ndarray, screw: Point, out: Point) -> tuple[float, float]:
    """One leg of a corner bracket: pull at its slot nut (N), and which share of the friction it needs.

    force and moment act on the leg at the bracket's corner, `screw` is the way from there to the leg's screw, and `out`
    points away from the profile. What pulls the leg off pulls at the screw. What tilts it does too, with the leg's edge
    or the corner as the heel. What pushes it along the profile or turns it about the screw is held by friction."""
    screw, out = np.array(screw, float), np.array(out, float)
    along = screw / m.HOLE                                  # from the corner to the leg's end
    across = np.cross(out, along)
    at_screw = moment - np.cross(screw, force)
    tilt = at_screw @ across                                # > 0 presses the leg's end down and lifts the corner
    pull = max(0.0, force @ out + abs(tilt) / (END if tilt > 0 else m.HOLE)
               + abs(at_screw @ along) / (fr.BRACKET_LEG / 2))
    hold = MU * max(preload("M8") - pull, 1.0)
    return pull, float(np.hypot(np.linalg.norm(force - out * (force @ out)), at_screw @ out / GRIP_R)) / hold


def push(hip: float, foot: Point, force: Point, on: str, soft: float = 1.0) -> dict:
    """The leg pushes with its foot at `foot`: `force` (N) acts on the leg, the same force backward on the stand.

    on: what the foot pushes against, "plate" or "bar". soft: how many times stiffer than estimated the joints are."""
    s, x, y = Skeleton(), m.POST_X, m.POST_Y
    metal = AREA, (BEND, BEND), PROFILE_TWIST, E_ALU, G_ALU
    bracket, screwed, wood = (tuple(soft * v for v in kind) for kind in (BRACKET, SCREWED, IN_WOOD))
    ends = (m.RAIL_Y - m.RAIL / 2, m.RAIL_Y + m.RAIL / 2)
    feet = {"guard side": y + m.H + m.HOLE, "post side": y - m.H - m.HOLE}
    rails, posts, bars = {}, {}, {}
    under = m.under_plate()
    for side in (-x, x):
        spots = (*ends, *feet.values(), *m.RAIL_SCREW_Y, *m.BASE_SCREW_Y)
        rails[side] = s.bar([(side, v, 20.0) for v in spots], *metal)
        posts[side] = s.bar([(side, y, v) for v in (40.0, 61.0, *(hip + z for z in m.HANGERS), 1040.0)], *metal)
        for where, v in feet.items():
            sign = 1.0 if where == "guard side" else -1.0
            name = f"foot {where} {m.side_name(side)}"
            s.joint(name, posts[side][side, y, 61.0], rails[side][side, v, 20.0], (side, y + sign * m.H, 40.0), bracket)
            s.brackets[name] = (((0, 0, m.HOLE), (0, sign, 0)), ((0, sign * m.HOLE, 0), (0, 0, 1)))
    for side in (-m.BAR_X, m.BAR_X):
        at = [hip + z for z in (*m.BAR_Z, *m.HANGERS, *(z for bx, z in m.leg.INTERFACE if bx == side))]
        bars[side] = s.bar([(side, m.BAR_Y, v) for v in at], *metal)
        near = x if side > 0 else -x
        for where, z in zip(("lower", "upper"), m.HANGERS):
            name, sign = f"hanger {where} {m.side_name(side)}", 1.0 if side > 0 else -1.0
            s.joint(name, bars[side][side, m.BAR_Y, hip + z], posts[near][near, y, hip + z],
                    (sign * m.CORNER[0], m.CORNER[1], hip + z), bracket)
            s.brackets[name] = (((-sign * m.HOLE, 0, 0), (0, -1, 0)), ((0, -m.HOLE, 0), (-sign, 0, 0)))
    middle = s.node((0.0, 0.0, hip))
    for bx, z in m.leg.INTERFACE:
        s.joint(f"spine {bx:g} {z:g}", middle, bars[bx][bx, m.BAR_Y, hip + z], (bx, m.FACE, hip + z), screwed)
    # the board, as one beam along y in the middle
    thick = m.METRIC.board
    lines = {"batten post side": m.BOARD_Y - 270.0, "batten guard side": m.BOARD_Y + 270.0}
    places = [*m.RAIL_SCREW_Y, m.CELL_AT[1], m.GUARD_Y - 41.0, *lines.values()]
    board = s.bar([(0.0, v, -thick / 2) for v in places], 600.0 * thick, (600 * thick ** 3 / 12, 600 ** 3 * thick / 12),
                  600 * thick ** 3 / 3, E_PLY, E_PLY / 12)
    for name, v in lines.items():
        s.joint(name, board[0.0, v, -thick / 2], None, (0.0, v, -2 * thick), TABLE)
    for side in (-x, x):
        for v in m.RAIL_SCREW_Y:
            s.joint(f"rail screw {m.side_name(side)} {v:g}", rails[side][side, v, 20.0], board[0.0, v, -thick / 2],
                    (side, v, 0.0), wood)
    # the foot and what it pushes against
    force, r = np.array(force, float), np.array(foot) - np.array((0.0, 0.0, hip))
    loads = {middle: np.concatenate([force, np.cross(r, force)])}
    if on == "bar":
        block = s.node((m.middle(m.BLOCK_X), m.middle(m.BLOCK_Y), m.bar_top() - 27.0))
        for side in (-x, x):
            for v in m.BASE_SCREW_Y:
                s.joint(f"bar screw {m.side_name(side)} {v:g}", block, rails[side][side, v, 20.0], (side, v, 40.0),
                        wood)
        loads[block] = np.concatenate([-force, np.cross(np.array(foot) - s.at[block], -force)])
        rest = [block]
    else:                               # the plate shares the force between load cell and strip, like a lever
        cell, outer = board[0.0, m.CELL_AT[1], -thick / 2], board[0.0, m.GUARD_Y - 41.0, -thick / 2]
        share = m.cell_share(foot[1])
        loads[cell] = np.concatenate([[0, 0, -share * force[2]], np.zeros(3)])
        side_load = np.array([-force[0], -force[1], -(1 - share) * force[2]])   # the strip holds all that acts sideways
        arm = np.array([foot[0] - 0.0, m.STRIP_Y - (m.GUARD_Y - 41.0), under - 20.0 + thick / 2])
        loads[outer] = np.concatenate([side_load, np.cross(arm, side_load)])
        rest = [cell, outer]
    u, forces, needs = s.settle(loads)

    def at(node: int, point: Point) -> np.ndarray:
        return u[node][:3] + np.cross(u[node][3:], np.array(point) - s.at[node])

    held = at(rest[0], foot) if on == "bar" else (
        share * at(rest[0], (0.0, m.CELL_AT[1], under)) + (1 - share) * at(rest[1], (0.0, m.STRIP_Y, under)))
    return {"hip": u[middle], "foot": at(middle, foot), "against": held, "forces": forces, "brackets": needs,
            "post": max(s.bending(u, posts[v]) for v in posts), "rail": max(s.bending(u, rails[v]) for v in rails),
            "bar": max(s.bending(u, bars[v]) for v in bars)}
