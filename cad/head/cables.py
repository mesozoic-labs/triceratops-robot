# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Do the cables of the neck find room at every angle of the head?

    python -m cad.head.cables               all corners of the range and what lies between them, some minutes

Three cables cross the joints of the neck: neck cable, USB and the cable of the servo that nods. They are tied to the post
on the base, rise behind the axle of the turn and go through the tube of the tilt into the head, where they are tied again.
The way between post and tube has to find room while it changes: it is long when the nose is down and short when it is up.
The program lets a chain of points settle: it keeps its length, resists bends and stays away from every part of the head.
Weight and stiffness of real cables are not in it.

A fourth cable belongs to the servo of the turn. It crosses only the tilt, in front, and lies still up to a tie on the cage.
Skull and jaw pass over it. For this one the way is given, and the program looks how near they come.
"""

from __future__ import annotations

import os
from collections.abc import Iterator
from functools import lru_cache
from itertools import product

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")      # before numpy: threads make sums as small as these slower

import manifold3d as m3
import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from cad.body.posture import expression
from cad.body.room import head_allowed

from . import layout as L
from . import neck as n

THICK = float(expression()["cables"]["bundle_d"])       # all three together
BEND = 24.0                                             # nowhere tighter, in the middle of the bundle
LENGTH = 106.0                                          # from the upper cable tie on the post to the one at the fin
TIE = np.array([276.5 - THICK / 2, 0.0, 48.0])          # behind the post, going up
FIN = np.array([L.PX + n.CABLE_FIN[0] + 3.8, n.CABLE_FIN[1][1] + THICK / 2, L.RZ])  # beside the fin on the tube block, going forward
SLIDES = 3.0                                            # so much the bundle may move in the tube, mm
LEAST = 0.3                                             # gap to every part
POINTS = 40
GROUPS = ("trunk", "neck_pitch", "neck_yaw", "neck_roll", "pitch lever", "upper pitch link")


@lru_cache
def _bodies() -> dict[str, m3.Manifold]:
    """All parts near the way of the cables, one body for each group."""
    from . import check
    every = check.bodies()
    around = m3.Manifold.cube([130, 70, 150], True).translate([L.PX - 15, 0, 100])
    return {g: m3.Manifold.batch_boolean([m ^ around for m in every[g].values()], m3.OpType.Add) for g in GROUPS}


@lru_cache
def _trees() -> dict[str, cKDTree]:
    return {g: cKDTree(np.array(m.refine_to_length(1.6).to_mesh().vert_properties)[:, :3]) for g, m in _bodies().items()}


def _settle(points: np.ndarray, step: float, frames: dict[str, np.ndarray], push: float) -> np.ndarray:
    """One run of the chain. Its two first and two last points stay where they are."""
    p, near = points.copy(), THICK / 2 + 0.8

    def energy(free: np.ndarray) -> tuple[float, np.ndarray]:
        p[2:-2] = free.reshape(-1, 3)
        slope = np.zeros_like(p)
        d = np.diff(p, axis=0)                                                          # every piece keeps its length
        long = np.linalg.norm(d, axis=1)
        total = 6 * ((long - step) ** 2).sum()
        f = (12 * (long - step) / long)[:, None] * d
        slope[1:] += f
        slope[:-1] -= f
        d = p[2:] - 2 * p[1:-1] + p[:-2]                                                # bends cost, sharp ones a lot
        size = np.maximum(np.linalg.norm(d, axis=1), 1e-9)
        bend = size / step ** 2
        over = np.maximum(0, bend - 1 / (BEND + 1.0))
        total += (3e4 * over ** 2 + 20 * bend ** 2).sum()
        f = ((6e4 * over + 40 * bend) / step ** 2 / size)[:, None] * d
        slope[2:] += f
        slope[1:-1] -= 2 * f
        slope[:-2] += f
        for group, frame in frames.items():                                             # nothing comes nearer than this
            tree = _trees()[group]
            here = (p[2:-2] - frame[:3, 3]) @ frame[:3, :3]
            away, nearest = tree.query(here, distance_upper_bound=near)
            hit = np.isfinite(away)
            deep = near - away[hit]
            total += push * (deep ** 2).sum()
            f = -2 * push * (deep / np.maximum(away[hit], 1e-6))[:, None] * (here[hit] - tree.data[nearest[hit]])
            slope[2:-2][hit] += f @ frame[:3, :3].T
        return total, slope[2:-2].ravel()

    best = minimize(energy, p[2:-2].ravel(), jac=True, method="L-BFGS-B", options={"maxiter": 500, "maxfun": 700})
    p[2:-2] = best.x.reshape(-1, 3)
    return p


def _measure(p: np.ndarray) -> tuple[float, float]:
    d = np.diff(p, axis=0)
    long = np.linalg.norm(d, axis=1)
    bend = np.linalg.norm(np.diff(d / long[:, None], axis=0), axis=1) / ((long[1:] + long[:-1]) / 2)
    return long.sum(), 1 / bend.max()


def _gaps(p: np.ndarray, frames: dict[str, np.ndarray]) -> dict[str, float]:
    """From the skin of the bundle to each group. The ends are tied and lie on post and tube, so they do not count."""
    balls = [m3.Manifold.sphere(THICK / 2, 24).translate(q) for q in p[2:-3]]
    cable = m3.Manifold.batch_boolean([m3.Manifold.batch_hull([a, b]) for a, b in zip(balls, balls[1:])], m3.OpType.Add)
    return {g: cable.min_gap(_bodies()[g].transform(f[:3, :4]), 5.0) for g, f in frames.items()}


def way(pose: dict[str, float], length: float = LENGTH) -> tuple[bool, float, float, dict[str, float], np.ndarray]:
    """Does it fit? Then its length, its tightest bend, its gaps, and its points."""
    frames = {g: L.where(g, pose) for g in GROUPS}
    turn, step = frames["neck_yaw"], length / (POINTS - 1)
    end, forward = turn[:3, :3] @ FIN + turn[:3, 3], turn[:3, 0]
    knots = np.r_[[0] * 3, np.linspace(0, 1, 4), [1] * 3]
    smooth = BSpline.design_matrix(np.linspace(0, 1 - 1e-9, POINTS), knots, 3).toarray()
    best = None
    for high, side in ((94, 0), (108, 0), (100, 8), (100, -8), (118, 0)):               # where it starts from
        p = smooth @ np.array([TIE, TIE + [0, 0, 18], [272, side, high - 14], [288, side, high], end - 16 * forward, end])
        p[0], p[1], p[-2], p[-1] = TIE, TIE + [0, 0, step], end - step * forward, end
        for push in (0.3, 3.0, 20.0):
            p = _settle(p, step, frames, push)
        long, bend = _measure(p)
        gaps = _gaps(p, frames)
        fits = min(gaps.values()) >= LEAST and bend >= 0.95 * BEND and abs(long - length) <= SLIDES
        found = (fits, long, bend, gaps, p)
        if best is None or (fits, min(gaps.values()), bend) > (best[0], min(best[3].values()), best[2]):
            best = found
        if fits:
            break
    return best


def positions() -> Iterator[dict[str, float]]:
    """All corners of the neck's range that the guard allows, up to the hard stops, and what lies between them."""
    (p0, p1), (y0, y1), (r0, r1) = (L.STOP[j] for j in ("neck_pitch", "neck_yaw", "neck_roll"))
    for pitch, yaw, roll in product((p0, p0 / 2, 0.0, p1 / 2, p1), (y0, 0.0, y1), (r0, 0.0, r1)):
        if head_allowed(max(abs(pitch) - 3, 0) * (1 if pitch > 0 else -1), max(abs(roll) - 3, 0)):
            yield {"neck_pitch": pitch, "neck_yaw": yaw, "neck_roll": roll}


# From the right socket of the turn's servo flat over the yaw plate, past the right claw of the cage and up to its right arm,
# where a cable tie holds it from outside. At zero, in the middle of a cable of 4
TURN_THICK = 4.0
TURN_WAY = ((361.5, -9.5, 80.1), (368.0, -11.5, 80.1), (374.0, -15.0, 80.1), (379.0, -16.4, 80.2), (386.0, -16.6, 81.5), (392.0, -17.4, 86.0),
            (396.0, -17.6, 91.0), (396.5, -17.6, 98.0))


def of_the_turn() -> dict[str, tuple[float, dict[str, float]]]:
    """For every part that passes the cable of the turn's servo within 6 mm: the smallest gap, and the pose."""
    from . import check
    balls = [m3.Manifold.sphere(TURN_THICK / 2, 16).translate(p) for p in TURN_WAY]
    cable = m3.Manifold.batch_boolean([m3.Manifold.batch_hull([a, b]) for a, b in zip(balls, balls[1:])], m3.OpType.Add)
    box = np.array(cable.bounding_box()).reshape(2, 3) + ((-6.0,), (6.0,))
    around = m3.Manifold.cube(tuple(box[1] - box[0])).translate(tuple(box[0]))
    out: dict[str, tuple[float, dict[str, float]]] = {}
    for group in ("neck_roll", "jaw", "jaw lever", "jaw link"):
        for roll, jaw in product(check.steps("neck_roll", 9), (0.0,) if group == "neck_roll" else check.steps("jaw", 5)):
            pose = {"neck_roll": roll, "jaw": jaw}
            frame = L.where(group, pose)[:3]
            for name, body in check.bodies()[group].items():
                gap = cable.min_gap(body.transform(frame) ^ around, 6.0)
                if gap < out.get(name, (6.0, {}))[0]:
                    out[name] = (gap, pose)
    return out


def report() -> list[str]:
    print(f"{LENGTH:g} mm from the post to the tube, {THICK:g} thick, nowhere tighter than {0.95 * BEND:.0f}. Nod, turn, tilt:")
    wrong = []
    for pose in positions():
        fits, long, bend, gaps, _ = way(pose)
        text = "  ".join(f"{a:4.0f}" for a in pose.values())
        close = min(gaps, key=gaps.get)
        text += f"   length {long:5.1f}   tightest bend {bend:4.0f}   nearest part {gaps[close]:4.1f} ({close})"
        print(text + ("" if fits else "   DOES NOT FIT"))
        if not fits:
            wrong.append("no room for the cables of the neck at nod, turn, tilt" + text)
    name, (gap, pose) = min(of_the_turn().items(), key=lambda q: q[1][0])
    text = f"cable of the turn's servo: {name} passes at {gap:.1f} mm, tilt {pose['neck_roll']:.0f}, jaw {pose['jaw']:.0f}"
    print(text)
    return wrong + ([text] if gap < 1.0 else [])


def main() -> int:
    bad = report()
    print(f"{len(bad)} times without room" if bad else "They find room everywhere")
    return int(bool(bad))


if __name__ == "__main__":
    raise SystemExit(main())
