# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What the gears feel when the foot of the hanging leg runs against the bar (setup D). Simulated, nothing is measured.

`calc.py` makes the table of cad/stand/README.md from it.

The leg moves in one plane. Thigh, lower leg and foot are stiff bodies with the masses of cad/leg/masses.json. Each of
the two drives, hip pitch and knee, has a rotor of its own behind a gear that gives like a spring. The front end of the
sole is round and gives too, and the ankle has its spring and its stops. The hip hangs on the carriage, whose mass and
stiffness come from the model of the stand. At the start the foot moves level and forward with the speed `v`, as in the
middle of a step, and touches the bar. Weight and drives are left out: the hit is over before they matter.

Two numbers are uncertain and decide a lot: the inertia of the X4's rotor (two sources, both are shown) and how much its
gear gives (estimated from bought gears of this size; the rig measures it).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

from cad.leg import layout as L
from robot.definition import load

from . import model as m

MASSES = Path(L.__file__).with_name("masses.json")
GEAR = 8600.0                           # N·m/rad between rotor and output of an X4: estimated
SOLES = {"soft": 140e3, "hard": 550e3}  # N/m: the leg's own sole under 200 N, and one of 88 Shore A
FRICTION = 0.85                         # sole on wood, as in the simulated walks
OUTPUT = 0.0004                         # kg·m2 that turns with a drive's output: estimated
LIFT, ANKLE_X = 0.033, -0.015           # m, the foot at its fastest in the simulated walk: over the floor, from the hip
FLOOR = m.WALK_HIP / 1000               # m from the hip down to the floor in that walk
STEP, TIME = 1e-5, 0.03                 # s


@dataclass(frozen=True)
class Case:
    v: float                            # m/s
    rotor: float                        # kg·m2 at the output
    sole: float                         # N/m
    bar: float = 0.045                  # m over the floor
    gear: float = GEAR                  # N·m/rad


@lru_cache
def leg() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Mass (kg), center seen from the joint above (m, x and z) and inertia (kg·m2) of thigh, lower leg and foot."""
    bodies = [json.loads(MASSES.read_text())["bodies"][name] for name in ("upper link", "lower link", "foot")]
    return (np.array([b["mass_kg"] for b in bodies]),
            np.array([[b["center_from_joint_m"][0], b["center_from_joint_m"][2]] for b in bodies]),
            np.array([b["inertia_about_center_kg_m2"][1][1] for b in bodies]))


KNEE, SHANK = np.array(L.KNEE) / 1000, (np.array(L.ANKLE) - np.array(L.KNEE)) / 1000
TOE = np.array([L.SOLE_STRAIGHT / 2, -L.SOLE_DROP]) / 1000      # middle of the round front end of the sole


def turned(angle: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """Positive swings what hangs down backward, as in robot.yaml."""
    c, s = np.cos(angle), np.sin(angle)
    return np.stack([c * vector[0] + s * vector[1], c * vector[1] - s * vector[0]], -1)


def swung(vector: np.ndarray) -> np.ndarray:
    """How the end of a turned vector moves for each radian more."""
    return np.stack([vector[..., 1], -vector[..., 0]], -1)


def bend(x: float, z: float) -> tuple[float, float]:
    """Hip pitch and flexion (rad, 0 in the zero pose) that put the ankle there: m, seen from the hip."""
    low, high = math.radians(-50.0), math.radians(39.0)
    for _ in range(50):                 # the more the knee is bent, the nearer the ankle is to the hip
        bent = (low + high) / 2
        ankle = KNEE + turned(np.array(bent), SHANK)
        low, high = (bent, high) if np.hypot(*ankle) > math.hypot(x, z) else (low, bent)
    return math.atan2(ankle[1], ankle[0]) - math.atan2(z, x), bent


def stance() -> tuple[float, float]:
    """Angles of thigh and lower leg (rad, 0 in the zero pose) when the foot is at its fastest."""
    pitch, flexion = bend(ANKLE_X, -(FLOOR - LIFT - (L.SOLE_DROP + L.SOLE_R) / 1000))
    return pitch, pitch + flexion


BACK = 50.0                             # mm that the foot waits behind the bar while somebody measures the play


def at_the_bar(back: float = 0.0, bar: float = m.BARS[1]) -> tuple[float, float]:
    """Hip pitch and flexion (rad) when the sole reaches 12 mm under the bar's upper edge and touches the bar, or stands
    `back` mm behind that. This is how the test program of setup D moves the foot."""
    under = m.hip_bar(bar) - m.bar_top() + 12.0 - L.SOLE_DROP - L.SOLE_R    # mm, the ankle under the hip
    front = L.SOLE_STRAIGHT / 2 + math.sqrt(L.SOLE_R ** 2 - (L.SOLE_R - 12.0) ** 2)
    return bend((m.BLOCK_X[0] - front - back) / 1000, -under / 1000)


def run(cases: list[Case], hip_mass: float, hip_spring: tuple[float, float],
        losses: bool = True) -> dict[str, np.ndarray]:
    """The largest values during the hit, for all cases at once: torque in the gears of knee and hip pitch (N·m), force
    of the bar on the foot, back and up, and force of the hip on the stand fore-aft (N).

    hip_mass: kg that move with the hip but do not turn with the thigh. hip_spring: N/m, fore-aft and upward.
    losses: friction and damping. Without them the energy has to stay the same: that is the test of the equations."""
    n, keep = len(cases), 1.0 if losses else 0.0
    v, rotor, sole, bar, gear = (np.array([getattr(c, name) for c in cases])
                                 for name in ("v", "rotor", "sole", "bar", "gear"))
    mass, center, inertia = leg()
    foot = load()["geometry"]["foot"]
    r, stop = foot["sole_radius"], math.radians(foot["ankle_range_deg"][1])
    thigh, shank = stance()
    # hip forward, hip up, and the angles of thigh, lower leg and foot. The foot hangs in the middle of its ankle spring
    q, speed = np.tile([0.0, 0.0, thigh, shank, shank], (n, 1)), np.zeros((n, 5))
    ways = np.stack([swung(turned(q[0, 2], KNEE)), swung(turned(q[0, 3], SHANK))], 1)
    speed[:, 2:4] = v[:, None] * np.linalg.solve(ways, np.array([1.0, 0.0]))
    speed[:, 4] = speed[:, 3]
    rotors = np.stack([q[:, 2], q[:, 3] - q[:, 2]], 1)              # pitch and knee, at their outputs
    rotor_speed = np.stack([speed[:, 2], speed[:, 3] - speed[:, 2]], 1)
    top = bar - FLOOR
    toe = turned(q[:, 2], KNEE) + turned(q[:, 3], SHANK) + turned(q[:, 4], TOE)
    face = toe[:, 0] + np.sqrt(np.maximum(r ** 2 - np.maximum(toe[:, 1] - top, 0.0) ** 2, 0.0)) + 1e-5
    spring = np.array(hip_spring)
    hip_damping = keep * 2 * 0.03 * np.sqrt(spring * (hip_mass + mass.sum()))
    gear_damping, sole_damping = keep * 0.1 * np.sqrt(gear * 0.01)[:, None], keep * 0.2 * np.sqrt(sole * 0.3)
    own = np.diag([hip_mass, hip_mass, inertia[0] + 2 * OUTPUT, inertia[1] + OUTPUT, inertia[2]])
    own[2, 3] = own[3, 2] = -OUTPUT                                 # the knee's output turns against the thigh
    ex, ez, none = np.tile([1.0, 0.0], (n, 1)), np.tile([0.0, 1.0], (n, 1)), np.zeros((n, 2))
    most = {name: np.zeros(n) for name in ("knee", "pitch", "back", "up", "hip")}
    energy = []
    for count in range(round(TIME / STEP) + 1):
        to_knee, to_ankle, to_toe = turned(q[:, 2], KNEE), turned(q[:, 3], SHANK), turned(q[:, 4], TOE)
        arms = [(turned(q[:, 2], center[0]), none, none), (to_knee, turned(q[:, 3], center[1]), none),
                (to_knee, to_ankle, turned(q[:, 4], center[2]))]
        inert, f = np.tile(own, (n, 1, 1)), np.zeros((n, 5))
        for body, arm in enumerate(arms):
            way = np.stack([ex, ez, *map(swung, arm)], 2)
            outward = sum(a * speed[:, 2 + k, None] ** 2 for k, a in enumerate(arm))
            inert += mass[body] * np.einsum("nki,nkj->nij", way, way)
            f += mass[body] * np.einsum("nki,nk->ni", way, outward)
        f[:, :2] -= spring * q[:, :2] + hip_damping * speed[:, :2]
        wound = rotors - np.stack([q[:, 2], q[:, 3] - q[:, 2]], 1)
        joint_speed = np.stack([speed[:, 2], speed[:, 3] - speed[:, 2]], 1)
        torque = gear[:, None] * wound + gear_damping * (rotor_speed - joint_speed)
        bent = q[:, 4] - q[:, 3]
        over = bent - np.clip(bent, -stop, stop)
        ankle = (-foot["ankle_stiffness"] * bent - 400.0 * over
                 - keep * foot["ankle_damping"] * (speed[:, 4] - speed[:, 3]))
        f[:, 2] += torque[:, 0] - torque[:, 1]
        f[:, 3] += torque[:, 1] - ankle
        f[:, 4] += ankle
        # the round front end of the sole against the bar's rear face or its upper edge
        middle = q[:, :2] + to_knee + to_ankle + to_toe
        gap = middle - np.stack([np.maximum(middle[:, 0], face), np.minimum(middle[:, 1], top)], 1)
        apart = np.maximum(np.linalg.norm(gap, axis=1), 1e-9)
        out = gap / apart[:, None]
        along = np.stack([-out[:, 1], out[:, 0]], 1)
        way = np.stack([ex, ez, swung(to_knee), swung(to_ankle), swung(to_toe - r * out)], 2)
        moves = np.einsum("nki,ni->nk", way, speed)
        deep = np.maximum(r - apart, 0.0)
        press = np.where(deep > 0, np.maximum(sole * deep - sole_damping * (moves * out).sum(1), 0.0), 0.0)
        rub = keep * FRICTION * press * np.tanh((moves * along).sum(1) / 0.1)
        push = press[:, None] * out - rub[:, None] * along
        f += np.einsum("nki,nk->ni", way, push)
        if count in (0, round(TIME / STEP)):
            energy.append(np.einsum("ni,nij,nj->n", speed, inert, speed) / 2
                          + (rotor[:, None] * rotor_speed ** 2).sum(1) / 2
                          + gear * (wound ** 2).sum(1) / 2 + (spring * q[:, :2] ** 2).sum(1) / 2
                          + foot["ankle_stiffness"] * bent ** 2 / 2 + 400.0 * over ** 2 / 2 + sole * deep ** 2 / 2)
        speed = speed + STEP * np.linalg.solve(inert, f[..., None])[..., 0]
        rotor_speed = rotor_speed - STEP * torque / rotor[:, None]
        q, rotors = q + STEP * speed, rotors + STEP * rotor_speed
        for name, value in (("knee", np.abs(torque[:, 1])), ("pitch", np.abs(torque[:, 0])), ("back", -push[:, 0]),
                            ("up", push[:, 1]), ("hip", spring[0] * np.abs(q[:, 0]))):
            most[name] = np.maximum(most[name], value)
    return most | {"energy before": energy[0], "energy after": energy[1]}
