"""Is there room for the cables of the neck at every angle of the head?

    python -m cad.body.cable_loop            25 positions of the head, about 2 minutes

The cables leave the port, stand in a loop on the left of the neck and go over its axes into the head. The loop keeps
its length while the head moves, so it has to find room when it is stretched and when it is far too long. The program
lets a chain of points settle: it keeps its length, resists sharp bends and stays away from everything in
cad/body/arrangement.py. Then it checks the result with solids. Weight and stiffness of real cables are not in it.
"""

from __future__ import annotations

import os
from collections.abc import Iterator
from functools import lru_cache
from itertools import product

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")      # before numpy: threads make sums as small as these slower

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from cad.body import arrangement as A, room
from cad.body.room import E, Solid, head_move, moved, turn, union

C = E["cables"]
THICK, BEND, LENGTH = C["bundle_d"], C["bend_radius"], C["neck_loop"]["length"]
START = np.array([266.0, 12.5, 36.0])                   # in the opening of the foot, going up
END = np.array([371.0, 14.0, 113.0])                    # in the head, going forward
POINTS = 48
GIVES = 3.0                                             # both ends of a cable move by this much, mm (estimated)


def _surface(solid: Solid) -> np.ndarray:
    return np.array(solid.refine_to_length(2.0).to_mesh().vert_properties[:, :3], float)


@lru_cache
def _around() -> dict[str, cKDTree]:
    """Points on the surface of everything in the way, by the joint that moves it."""
    parts = {joint: list(found.values()) for joint, found in A.PARTS["neck"].items()}
    parts["trunk"] += [s for n, s in room.trunk().items() if "rib_4" in n]              # front rib of the body
    return {joint: cKDTree(np.vstack([_surface(s) for s in solids])) for joint, solids in parts.items()}


def _settle(points: np.ndarray, step: float, trees: list[tuple[cKDTree, np.ndarray]], push: float) -> np.ndarray:
    """One run of the chain. Its two first and two last points stay where they are."""
    p = points.copy()

    def energy(free: np.ndarray) -> tuple[float, np.ndarray]:
        p[2:-2] = free.reshape(-1, 3)
        slope = np.zeros_like(p)
        d = np.diff(p, axis=0)                                                          # every link keeps its length
        long = np.linalg.norm(d, axis=1)
        total = 4 * ((long - step) ** 2).sum()
        f = (8 * (long - step) / long)[:, None] * d
        slope[1:] += f
        slope[:-1] -= f
        d = p[2:] - 2 * p[1:-1] + p[:-2]                                                # sharp bends cost a lot
        size = np.maximum(np.linalg.norm(d, axis=1), 1e-9)
        bend = size / step ** 2
        over = np.maximum(0, bend - 1 / (BEND + 1.5))
        total += (3e4 * over ** 2 + 0.5 * bend ** 2).sum()
        f = ((6e4 * over + bend) / step ** 2 / size)[:, None] * d
        slope[2:] += f
        slope[1:-1] -= 2 * f
        slope[:-2] += f
        for tree, frame in trees:                                                       # nothing comes nearer than this
            here = (p[3:-1] - frame[:3, 3]) @ frame[:3, :3]
            away, nearest = tree.query(here, distance_upper_bound=THICK / 2 + 0.9)
            hit = np.isfinite(away)
            deep = THICK / 2 + 0.9 - away[hit]
            total += push * (deep ** 2).sum()
            f = -2 * push * (deep / np.maximum(away[hit], 1e-6))[:, None] * (here[hit] - tree.data[nearest[hit]])
            slope[3:-1][hit] += f @ frame[:3, :3].T
        return total, slope[2:-2].ravel()
    best = minimize(energy, p[2:-2].ravel(), jac=True, method="L-BFGS-B", options={"maxiter": 400, "maxfun": 600})
    p[2:-2] = best.x.reshape(-1, 3)
    return p


def _measure(p: np.ndarray) -> tuple[float, float]:
    d = np.diff(p, axis=0)
    long = np.linalg.norm(d, axis=1)
    bend = np.linalg.norm(np.diff(d / long[:, None], axis=0), axis=1) / ((long[1:] + long[:-1]) / 2)
    return long.sum(), 1 / bend.max()


def _in_the_way(p: np.ndarray, angles: tuple[float, float, float]) -> list[str]:
    balls = [Solid.sphere(THICK / 2 - 0.2, 16).translate(q) for q in p[2:-1]]
    cable = union(Solid.batch_hull([a, b]) for a, b in zip(balls, balls[1:]))
    around = {n: s for group in A.placed("neck", angles).values() for n, s in group.items()}
    return [n for n, s in around.items() if (s ^ cable).volume() > 0.5]


def loop(angles: tuple[float, float, float], length: float = LENGTH) -> tuple:
    """Does it fit? Then its length, its tightest bend, what it touches, and its points."""
    pitch, yaw, roll = angles
    move = turn("neck_pitch", pitch)
    frames = {"trunk": np.eye(4), "neck_pitch": move, "neck_yaw": move @ turn("neck_yaw", yaw),
              "neck_roll": head_move(pitch, yaw, roll)}
    trees = [(tree, frames[joint]) for joint, tree in _around().items()]
    trees.append((cKDTree(np.vstack([_surface(s) for s in A.neck_rods(pitch).values()])), np.eye(4)))
    head, step = frames["neck_roll"], length / (POINTS - 1)
    end, forward = head[:3, :3] @ END + head[:3, 3], head[:3, 0]
    knots = np.r_[[0] * 3, np.linspace(0, 1, 4), [1] * 3]
    smooth = BSpline.design_matrix(np.linspace(0, 1 - 1e-9, POINTS), knots, 3).toarray()
    best = None
    for high, back in ((130, 0), (150, 5), (115, 15), (140, 25), (165, 10)):            # where the loop starts from
        p = smooth @ np.array([START, START + [0, 2, 45], [268 - back, START[1] + 3, high], [310, 16, high + 8],
                               end - 45 * forward, end])
        p[0], p[1], p[-2], p[-1] = START, START + [0, 0, step], end - step * forward, end
        for push in (0.3, 3.0, 10.0):
            p = _settle(p, step, trees, push)
        long, bend = _measure(p)
        touches = _in_the_way(p, angles)
        found = (not touches and bend >= 0.95 * BEND and abs(long - length) <= GIVES, long, bend, touches, p)
        if best is None or (found[0], -len(touches), bend) > (best[0], -len(best[3]), best[2]):
            best = found
        if found[0]:
            break
    return best


def positions() -> Iterator[tuple[float, float, float]]:
    """All corners of the neck's range that the guard allows, and what lies between them."""
    for pitch, yaw, roll in product((-25, 0, 28), (-35, 0, 35), (-25, 0, 25)):
        if room.head_allowed(pitch, roll):
            yield pitch, yaw, roll
    yield from product((-20,), (-35, 35), (-25, 25))


def report() -> None:
    print(f"A loop of {LENGTH} mm, {THICK} mm thick, nowhere tighter than {BEND} mm. Pitch, yaw, roll of the head:")
    good = []
    for angles in positions():
        fits, long, bend, touches, _ = loop(angles)
        good.append(fits)
        print(f"  {angles[0]:4d} {angles[1]:4d} {angles[2]:4d}  {'fits' if fits else 'NO ROOM'}  {long:5.1f} mm long, "
              f"tightest bend {bend:4.1f} mm{'  touches ' + ', '.join(touches) if touches else ''}", flush=True)
    print(f"It fits in {sum(good)} of {len(good)} positions.")


if __name__ == "__main__":
    report()
