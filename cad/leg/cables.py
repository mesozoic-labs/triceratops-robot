# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The cables of the leg: where they are held, how long each free piece is, and how it bends while the joints move.

    python -m cad.leg.cables            the free pieces with their tightest bend, and how long each wire has to be

A free piece is a bundle of silicone wires that is held at both ends by parts that move against each other. Its shape is
that of an elastic rod of fixed length: bending and weight in balance, found anew for every pose. Real cables are less
regular, so every free piece keeps the bend with a length that is a few millimeters off, and the last step of the
assembly asks for a test by hand.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from itertools import product
from pathlib import Path

import cadquery as cq
import manifold3d
import numpy as np
from scipy.optimize import minimize

from cad.common.assembly import Assembly
from cad.common.clearance import mesh

from . import layout as L
from . import model as M

BEND = 25.0                                 # mm, tightest bend allowed for the middle of a bundle that moves
STILL_BEND = 10.0                           # the same for pieces that do not move: three times a wire, estimated
BUNDLE_D = 9.0                              # two 16 AWG wires and a twisted pair in a braided sleeve, estimated
STIFF, WEIGHT = 200.0, 0.5e-3               # N·mm² to bend such a bundle, and N/mm that it weighs, both estimated
OFF = 5.0                                   # mm by which a free piece may be too long or too short
AIR = 3.0                                   # mm between a cable that moves and any other part, away from its ends
NODES = 24
Vec = tuple[float, float, float]


@dataclass(frozen=True)
class Loop:
    """A free piece of cable. Ends in the leg frame at zero; the directions point along the cable, from its start to its
    end."""

    name: str
    joint: str                              # the joint it crosses, "" if nothing moves
    groups: tuple[str, str]
    start: Vec
    leaves: Vec
    end: Vec
    arrives: Vec
    length: float
    lies_on: tuple[str, ...] = ()           # parts that the ends are tied to
    bulge: Vec = (0.0, 0.0, 0.0)            # which way to bend if there are several: pushes the first guess

    def ends(self, q: L.Q) -> list[np.ndarray]:
        a, b = (L.place(g, q) for g in self.groups)
        def at(m, p):
            return (m @ np.array([*p, 1.0]))[:3]
        def turn(m, v):
            return m[:3, :3] @ np.array(v) / np.linalg.norm(v)
        return [at(a, self.start), turn(a, self.leaves), at(b, self.end), turn(b, self.arrives)]


# --- where the bundles are held ---------------------------------------------------------------------------------------
PLUG_TO_TIE = 32.0                          # from a drive's housing to the tie: plug 17 mm, then 15 mm of wire


def _seen(loc: cq.Location, p: Vec) -> Vec:
    return cq.Vertex.makeVertex(*p).moved(loc).toTuple()


def plug_end(loc: cq.Location, drive: str, which: int = 0) -> tuple[Vec, Vec]:
    """Where the wires leave the tie behind a plug, and in which direction. It is the end of the room that
    `Drive.plug_space` keeps."""
    d = M.DRIVES[drive]
    r, z = d.body_d / 2 - 2.0 + PLUG_TO_TIE, sum(d.connector_z) / 2
    c, s = L.polar(1.0, d.connector_angles[which])
    at, far = _seen(loc, (r * c, r * s, z)), _seen(loc, ((r + 1) * c, (r + 1) * s, z))
    return at, tuple(b - a for a, b in zip(at, far))


def bracket(p: tuple[float, float], z: float = M.BRACKET_H) -> Vec:
    """A point of the cable bracket in the leg frame. p: outboard and up from the roll axis, z in front of the
    bulkhead."""
    return (L.BULKHEAD[1] + z, L.ROLL_Y + p[0], p[1])


def loops(knee: str = "X4") -> tuple[Loop, ...]:
    """The three pieces that cross a joint. knee: the drive there."""
    z = L.TOP[1] + M.SADDLE_H
    c, s = L.polar(1.0, M.GUIDE_TURN)
    from_knee, from_pitch = plug_end(M.knee_drive_loc(knee), knee), plug_end(M.pitch_drive_loc(), "X4")
    return (Loop("knee drive to guide", "pitch", ("thigh", "yoke"), *from_knee, (*M.GUIDE_START, z), (0, -1, 0),
                 L.FREE_CABLE["pitch"][knee], ("knee drive", "cable guide", "cable guide/guide/1")),
            Loop("guide to bracket", "roll", ("yoke", "hip"), (*M.GUIDE_END, z), (c, s, 0),
                 bracket(M.BRACKET_KNEE), (0, 0, -1), L.FREE_CABLE["roll, knee cable"],
                 ("cable guide", "cable bracket")),
            Loop("pitch drive to bracket", "roll", ("yoke", "hip"), *from_pitch, bracket(M.BRACKET_PITCH), (0, 0, 1),
                 L.FREE_CABLE["roll, pitch cable"], ("pitch drive", "cable bracket")))


def roll_loc() -> cq.Location:
    return L.across(L.ROLL_FACE) * M.ROLL_TWIST


def used_plug(joint: str, drive: str) -> int:
    """Which of the two connectors of a drive the harness goes into. At the roll drive it is the lower one."""
    return min((0, 1), key=lambda n: plug_end(roll_loc(), drive, n)[1][2]) if joint == "roll" else 0


UNDER = -(max(abs(z) for z in M.SPINE_Z) + BUNDLE_D / 2 + 0.5)      # height of the cable tied under the roll plate
JOINTS = {"JP": 17.0, "JN": -17.0}          # height of the two lever connectors on the bracket


def entry(joint: str, place: int) -> Vec:
    """Where a wire goes into JP or JN. place: 0 is the uppermost of the five."""
    return bracket((M.BRACKET_FIELD + 9.3, JOINTS[joint] + 11.8 - 5.9 * place), 4.0 + 4.2)


def still() -> dict[str, Loop]:
    """The pieces on the hip module that do not move. Bundles, and the single wires in front of JP and JN."""
    out = {}
    def loop(name, start, leaves, end, arrives, length, bulge=(0.0, 0.0, 0.0)) -> None:
        out[name] = Loop(name, "", ("hip", "hip"), start, leaves, end, arrives, length, bulge=bulge)
    from_roll = plug_end(roll_loc(), "X4", used_plug("roll", "X4"))
    corner = (sum(L.ROLL_PLATE) / 2, L.ROLL_Y + M.TIE_HOLE[0], UNDER)
    edge = (L.BULKHEAD[1] + 2.0, L.ROLL_Y + M.TIE_HOLE[0], UNDER - 3.0)
    low = bracket((M.BRACKET_KNEE[0], M.BRACKET_KNEE[1] - M.SADDLE_L))
    high = bracket((M.BRACKET_PITCH[0], M.BRACKET_PITCH[1] + M.SADDLE_L))
    straight = float(np.linalg.norm(np.subtract(edge, corner))) + 0.3
    loop("roll drive to roll plate", *from_roll, corner, (1, 0, 0), 108.0)
    loop("along the spine", corner, (1, 0, 0), edge, (1, 0, 0), straight)
    loop("roll cable to pitch cable", edge, (1, 0, 0), high, (0, 0, -1), 120.0)
    loop("pitch cable to knee cable", high, (0, 0, 1), low, (0, 0, 1), 75.0, bulge=(40.0, 0.0, 0.0))
    # drive, where its bundle ends and in which direction, its places in JP and JN, the lengths of the two wires
    for what, start, leaves, places, lengths in (("roll", edge, (1, 0, 0), (3, 3), (90.0, 70.0)),
                                                 ("pitch", high, (0, 0, 1), (2, 0), (60.0, 60.0)),
                                                 ("knee", low, (0, 0, -1), (1, 2), (105.0, 90.0))):
        for joint, place, length in zip(JOINTS, places, lengths):
            loop(f"{what} to {joint}", start, leaves, entry(joint, place), (0, -1, 0), length)
    return out


# --- how long the wires have to be ------------------------------------------------------------------------------------
STRIP, SPARE = 11.0, 30.0                   # bare end in a lever connector; more, to solder a plug a second time


def guide_length() -> float:
    start, _, end = M.guide_path()
    bend = np.radians(M.GUIDE_TURN + 90.0) * M.GUIDE_BEND
    return (M.GUIDE_START[1] - start[1]) + bend + float(np.hypot(*np.subtract(M.GUIDE_END, end)))


def wires() -> list[tuple[str, str, int, int]]:
    """The wires of the harness that end at the drives, X4 everywhere: ids in electrical/wiring.yaml, from where to
    where, length of the way, length to cut. All in mm."""
    fixed, free = {k: v.length for k, v in still().items()}, {p.name: p.length for p in loops()}
    tie = PLUG_TO_TIE - 17.0                                                   # from the solder in the plug to the tie
    roll = tie + fixed["roll drive to roll plate"] + fixed["along the spine"]
    pitch = M.SADDLE_L + free["pitch drive to bracket"] + tie                  # from the end of the saddle to the plug
    knee = M.SADDLE_L + free["guide to bracket"] + guide_length() + free["knee drive to guide"] + tie
    ways = (("613, 614", "JP, JN to P17, roll drive", max(fixed["roll to JP"], fixed["roll to JN"]) + roll + STRIP),
            ("615, 616", "JP, JN to P18, pitch drive", max(fixed["pitch to JP"], fixed["pitch to JN"]) + pitch + STRIP),
            ("617, 618", "JP, JN to P19, flexion drive", max(fixed["knee to JP"], fixed["knee to JN"]) + knee + STRIP),
            ("621, 622", "P17 to P18", roll + fixed["roll cable to pitch cable"] + pitch),
            ("623, 624", "P18 to P19", pitch + fixed["pitch cable to knee cable"] + knee))
    return [(ids, text, round(way), 10 * int(np.ceil((way + SPARE) / 10))) for ids, text, way in ways]


def cut_today() -> dict[int, int]:
    """What electrical/wiring.yaml says today, in mm."""
    import yaml
    data = yaml.safe_load((Path(__file__).parents[2] / "electrical" / "wiring.yaml").read_text())
    out = {}
    def look(node) -> None:
        if isinstance(node, dict):
            if "mm" in node and isinstance(node.get("id"), int):
                out[node["id"]] = node["mm"]
            for v in node.values():
                look(v)
        elif isinstance(node, list):
            for v in node:
                look(v)
    look(data)
    return out


# --- for pictures -----------------------------------------------------------------------------------------------------
RED, BLACK, WHITE = "#b3261e", "#1f1f1f", "#7fa6c9"


def lines(knee: str = "X4") -> list[tuple[str, np.ndarray, float, str]]:
    """The whole harness at the zero pose: name, points, thickness and color of each piece."""
    out = [(p.name, shape(p), BUNDLE_D, BLACK) for p in loops(knee)]
    for name, p in still().items():
        single = name.endswith(("JP", "JN"))
        thick = 3.0 if single else 2.6 if "cable to" in name else BUNDLE_D
        out.append((name, shape(p), thick, RED if name.endswith("JP") else WHITE if thick == 2.6 else BLACK))
    guide = [(*p, L.TOP[1] + M.SADDLE_H) for p in (M.GUIDE_START, *M.guide_path(), M.GUIDE_END)]
    out.append(("in the guide", np.array(guide), BUNDLE_D, BLACK))
    for name, (x, y), step in (("in the bracket, knee", M.BRACKET_KNEE, -M.SADDLE_L),
                               ("in the bracket, pitch", M.BRACKET_PITCH, M.SADDLE_L)):
        out.append((name, np.array([bracket((x, y)), bracket((x, y + step))]), BUNDLE_D, BLACK))
    # the two thick wires from the electronics box
    for joint, place, color, side in (("JP", 0, RED, 0.0), ("JN", 1, BLACK, 5.0)):
        a, top = entry(joint, place), bracket((-37.0 + side, 60.0), 12.0)
        long = float(np.linalg.norm(np.subtract(a, top))) + 32.0
        supply = Loop(joint, "", ("hip", "hip"), a, (0, 1, 0), top, (0, 0, 1), long)
        out.append((f"supply to {joint}", shape(supply), 4.0, color))
    return out


# --- the shape of a loop ----------------------------------------------------------------------------------------------

def shape(loop: Loop, q: L.Q = (0, 0, 0, 0)) -> np.ndarray:
    """The middle line of the cable in this pose, NODES + 1 points, each piece equally long.

    The unknowns are the directions of the pieces. The first and the last one are given, and all together must lead from
    one end to the other. numpy should use one thread here: with several, this is 100 times slower on a busy machine."""
    p0, d0, p1, d1 = loop.ends(q)
    h = loop.length / NODES
    # to start with: a curve that leaves and arrives in the right directions
    t = np.linspace(0, 1, NODES + 1)[:, None]
    reach, push = 0.6 * loop.length, np.array(loop.bulge)
    curve = ((1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * (p0 + reach * d0 + push)
             + 3 * (1 - t) * t ** 2 * (p1 - reach * d1 + push) + t ** 3 * p1)
    first = np.diff(curve, axis=0)
    above = WEIGHT * h * h * (NODES - np.arange(NODES) - 0.5)   # what a rising piece lifts: all of the cable behind it

    def unit(x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        v = x.reshape(-1, 3)
        long = np.linalg.norm(v, axis=1)[:, None]
        return v / long, long

    def back(g: np.ndarray, u: np.ndarray, long: np.ndarray) -> np.ndarray:
        return ((g - (g * u).sum(1)[:, None] * u) / long).ravel()

    def energy(x: np.ndarray) -> tuple[float, np.ndarray]:
        u, long = unit(x)
        step = np.diff(np.vstack([d0, u, d1]), axis=0)
        g = STIFF / h * (step[:-1] - step[1:])
        g[:, 2] += above[1:-1]
        return float(0.5 * STIFF / h * (step ** 2).sum() + (above[1:-1] * u[:, 2]).sum()), back(g, u, long)

    def gap(x: np.ndarray) -> np.ndarray:
        return (unit(x)[0].sum(0) + d0 + d1) * h - (p1 - p0)

    def gap_slope(x: np.ndarray) -> np.ndarray:
        u, long = unit(x)
        return np.array([back(np.tile(h * e, (len(u), 1)), u, long) for e in np.eye(3)])

    start = (first / np.linalg.norm(first, axis=1)[:, None])[1:-1].ravel()
    found = minimize(energy, start, jac=True, method="SLSQP", constraints={"type": "eq", "fun": gap, "jac": gap_slope},
                     options={"maxiter": 300, "ftol": 1e-7})
    u = np.vstack([d0, unit(found.x)[0], d1])
    return p0 + np.vstack([np.zeros(3), np.cumsum(u, axis=0) * h])


def tightest(p: np.ndarray) -> float:
    """Radius of the tightest bend, from every two pieces that meet."""
    step = np.diff(p, axis=0)
    u = step / np.linalg.norm(step, axis=1)[:, None]
    turn = np.arccos(np.clip((u[1:] * u[:-1]).sum(1), -1, 1))
    return float(np.linalg.norm(step, axis=1).mean() / max(turn.max(), 1e-9))


def misses(p: np.ndarray, loop: Loop, q: L.Q) -> float:
    """How far the cable ends from where it is held, in mm. Above zero it is too short for this pose."""
    return float(np.linalg.norm(p[-1] - loop.ends(q)[2]))


# --- checks -----------------------------------------------------------------------------------------------------------

def poses(joint: str, n: int) -> list[L.Q]:
    (_, low), (_, high) = L.limits(joint)
    along = [low + (high - low) * k / (n - 1) for k in range(n)]
    return [(x, 0, 0, 0) if joint == "roll" else (0, x, 0, 0) for x in along]


def bends(knee: str = "X4", n: int = 9) -> dict[str, dict[str, float]]:
    """For each free piece: its length, the tightest bend over the whole range, and the same if it is OFF mm too long or
    too short."""
    out = {}
    for loop in loops(knee):
        worst = {}
        for change in (-OFF, 0.0, OFF):
            one = replace(loop, length=loop.length + change)
            lines = [(shape(one, q), q) for q in poses(loop.joint, n)]
            taut = max(misses(p, one, q) for p, q in lines)
            worst[change] = 0.0 if taut > 0.5 else min(tightest(p) for p, _ in lines)
        out[loop.name] = {"length_mm": loop.length, "tightest_bend_mm": round(worst[0.0], 1),
                          "if_too_short_mm": round(worst[-OFF], 1), "if_too_long_mm": round(worst[OFF], 1)}
    return out


def tube(p: np.ndarray, r: float = BUNDLE_D / 2) -> manifold3d.Manifold:
    """The cable as a body: balls along the line, joined by their convex hulls."""
    ball = manifold3d.Manifold.sphere(r, 12)
    balls = [ball.translate(q.tolist()) for q in p]
    return manifold3d.Manifold.batch_boolean([manifold3d.Manifold.batch_hull([a, b]) for a, b in zip(balls, balls[1:])],
                                             manifold3d.OpType.Add)


def clearances(a: Assembly, n: int = 5) -> dict[tuple[str, str], tuple[float, L.Q]]:
    """Air between each piece that moves and every part of the leg, and between the two that cross the roll joint, over
    all poses of roll and pitch, in mm. Only what is nearer than 12 mm is listed. A piece touches the parts that hold
    it: against those its first and last 12 mm do not count."""
    reach = 12.0
    pieces = loops(a.drives["knee"])
    solids = [(i.name, i.group, mesh(i.shape, 0.1, 0.4)) for i in a.items if i.group in L.GROUPS]
    best: dict[tuple[str, str], tuple[float, L.Q]] = {}

    def note(pair: tuple[str, str], gap: float, q: L.Q) -> None:
        if gap < best.get(pair, (reach,))[0]:
            best[pair] = (gap, q)

    for piece in pieces:
        skip = int(np.ceil(reach / (piece.length / NODES)))
        for own in poses(piece.joint, n):
            line = shape(piece, own)
            whole, middle = tube(line), tube(line[skip:-skip])
            swings = [own]
            if piece.joint == "roll":
                swings = [(own[0], pitch, 0.0, 0.0) for _, pitch, _, _ in poses("pitch", 7)]
            for name, group, solid in solids:
                body = middle if name.startswith(piece.lies_on) else whole
                for q in swings if group not in ("hip", "yoke") else swings[:1]:    # these two do not turn with pitch
                    note((piece.name, name), body.min_gap(solid.transform(L.place(group, q)[:3, :4]), reach), q)
    for own in poses("roll", n):
        one, two = (tube(shape(piece, own)) for piece in pieces[1:])
        note((pieces[1].name, pieces[2].name), one.min_gap(two, reach), own)
    (_, straight), (_, bent) = L.limits("flexion")
    for name in ("roll drive to roll plate", "along the spine"):    # these hold still while the leg moves past them
        bundle = tube(shape(still()[name]))
        for part, group, solid in solids:
            if group == "hip":
                continue
            rolls = [q[0] for q in poses("roll", 2 * n - 1)]
            pitches = [q[1] for q in poses("pitch", 7)] if group != "yoke" else [0.0]
            flexions = [straight, bent] if group not in ("yoke", "thigh") else [0.0]
            for q in product(rolls, pitches, flexions, [0.0]):
                note((name, part), bundle.min_gap(solid.transform(L.place(group, q)[:3, :4]), reach), q)
    return best


def problems(a: Assembly, n: int = 5) -> list[str]:
    out = []
    for name, found in bends(a.drives["knee"], 2 * n - 1).items():
        for key, least in (("tightest_bend_mm", BEND), ("if_too_short_mm", 0.9 * BEND), ("if_too_long_mm", 0.9 * BEND)):
            if found[key] < least:
                what = key.replace("_mm", "").replace("_", " ")
                out.append(f"cable {name}: {what} {found[key]:g} mm, wanted {least:g}")
    for name, piece in still().items():
        if (r := tightest(shape(piece))) < STILL_BEND:
            out.append(f"cable {name}: tightest bend {r:.1f} mm, wanted {STILL_BEND:g}")
    return out + [f"cable {one} comes within {gap:.1f} mm of {two} at roll {q[0]:.0f}, pitch {q[1]:.0f}"
                  for (one, two), (gap, q) in clearances(a, n).items() if gap < AIR]


def main() -> None:
    for knee in ("X4", "X6"):
        print(f"free pieces with an {knee} at the knee")
        for name, found in bends(knee).items():
            print(f"  {name}: {found['length_mm']:g} mm, tightest bend {found['tightest_bend_mm']:g} mm, "
                  f"{found['if_too_short_mm']:g} and {found['if_too_long_mm']:g} mm if it is {OFF:g} mm shorter or "
                  f"longer")
    print("pieces that do not move")
    for name, p in still().items():
        line = shape(p)
        print(f"  {name}: {p.length:.0f} mm, tightest bend {tightest(line):.0f} mm")
    today = cut_today()
    print("wires")
    for ids, text, way, cut in wires():
        has = today.get(int(ids.split(",")[0]))
        short = ": TOO SHORT" if has is not None and has < cut else ""
        print(f"  {ids} {text}: way {way} mm, cut to {cut} mm. Chapter 12 has {has} mm{short}")


if __name__ == "__main__":
    main()
