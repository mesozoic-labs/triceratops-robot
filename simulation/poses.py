# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Poses and gestures by name, and a player that moves the simulated robot through them.

    model = load_model()                    load_model(head=0.35) puts 0.35 kg into the head's place of the mass reserve
    player = Player(model)
    player.play("bow")
    mujoco.set_mjcb_control(player)         or call player(model, data) before every mj_step

The player does what the program on the real robot has to do: it works out the joint angles for a posture, moves there
smoothly, and is never faster than a joint may turn. simulation/tests plays everything in here and checks every limit.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from cad.body.posture import JOINTS, LEGS, ROBOT, Posture, Step, expression, solve

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "simulation" / "triceratops60.xml"
EXPRESSION = expression()
PLACES = ("head", "front", "back", "tail")          # of the mass reserve
FACE = EXPRESSION["joints"]                         # joints of head and tail, each with its limits and speed
EVERY = 2                                           # the targets change every so many milliseconds: 500 times a second
UNHURRIED = 1.3                                     # so many times slower than the fastest that expression.yaml allows
BODY_TIME = 1.0                                     # seconds for a move of the whole body, about twice the shortest
FADE = 1.2                                          # seconds from wherever the servos are to where a gesture wants them


# --- the model --------------------------------------------------------------------------------------------------------

def planned() -> dict[str, float]:
    """Kilograms that the planned parts for the expression add at each place."""
    fill = yaml.safe_load((ROOT / "robot" / "bodies.yaml").read_text(encoding="utf-8"))["budget"]["planned_fill"]
    return {name: fill[f"reserve_{name}"] for name in PLACES}


def whole_reserve() -> dict[str, float]:
    return {name: EXPRESSION["mass"]["places"][name]["most"] for name in PLACES}


def load_model(**kg: float) -> mj.MjModel:
    """The robot. Keywords fill the places of the mass reserve, in kilograms: head, front, back, tail."""
    model = mj.MjModel.from_xml_path(str(MODEL))
    fill(model, **kg)
    return model


def fill(model: mj.MjModel, **kg: float) -> None:
    """Puts mass into the places of the reserve, and gives neck and tail the balance springs that go with it."""
    for place, mass in kg.items():
        model.body(f"reserve_{place}").mass[0] = mass
    for joint, place in (("neck_pitch", "head"), ("tail_pitch", "tail")):
        if place in kg:
            share = kg[place] / EXPRESSION["mass"]["places"][place]["most"]
            today, full = (EXPRESSION["balance"][joint][k] for k in ("today", "full"))
            now = {k: today[k] + share * (full[k] - today[k]) for k in today}
            pull = -now["spring"] if joint == "neck_pitch" else now["spring"]
            j = model.joint(joint)
            if joint == "neck_pitch":
                j.stiffness[0] = now["per_radian"]
            j.qpos_spring[0] = pull / j.stiffness[0]
    mj.mj_setConst(model, mj.MjData(model))


# --- what the robot can do --------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Pose:
    """A posture of the body with the angles of head and tail in degrees, held for so many seconds."""

    body: Posture = Posture()
    joints: tuple[tuple[str, float], ...] = ()
    hold: float = 0.0

    def angle(self, joint: str) -> float:
        return dict(self.joints).get(joint, 0.0)


STAND = Pose()


def pose(entry: dict, hold: float = 1.5) -> Pose:
    """One entry in the style of `poses` in expression.yaml."""
    feet: dict[str, Step] = {}
    for name, step in entry.get("feet", {}).items():
        feet |= {leg: Step(**step) for leg in (LEGS if name == "all" else [name])}
    return Pose(Posture(**entry.get("body", {}), feet=feet), tuple(entry.get("joints", {}).items()), hold)


def look(hold: float = 0.6, body: dict | None = None, **joints: float) -> Pose:
    return pose({"joints": joints, "body": body or {}}, hold)


NAMED = {name: pose(entry) for name, entry in EXPRESSION["poses"].items()}
_LEAN = 0.8 * EXPRESSION["posture"]["range"]["lean"][1]
SHUT = 0.92 * FACE["left_lid"]["range_deg"][1]      # degrees of a lid that sleeps
# Name -> what it is, and the poses one after the other. The poses of expression.yaml are in it under their own names.
GESTURES: dict[str, tuple[str, list[Pose]]] = {
    "stand": ("all joints at zero", [STAND]),
    "bow": ("a greeting", [NAMED["greeting_bow"], STAND]),
    "lean": ("to its right, then to its left", [look(body={"lean": _LEAN}), look(body={"lean": -_LEAN}), STAND]),
    "look_around": ("left, right, up", [look(neck_yaw=32, neck_pitch=-6), look(neck_yaw=-32, neck_pitch=-6),
                                        look(neck_pitch=-22, neck_roll=8), STAND]),
    "tilt": ("the head, to both sides", [look(neck_roll=24, neck_yaw=8), look(neck_roll=-24, neck_yaw=-8), STAND]),
    "yawn": ("jaw, lids and brows", [look(1.0, jaw=24, neck_pitch=-12, left_brow=16, right_brow=16,
                                          left_lid=SHUT, right_lid=SHUT), STAND]),
    "sit": ("the firmware's SIT: the drives brake softly, then let go", []),
}
# A pose with its feet wider apart than they stand would need steps first.
GESTURES |= {name: (EXPRESSION["poses"][name]["text"], [p, STAND]) for name, p in NAMED.items()
             if all(step.up > 0 for step in p.body.feet.values())}


def ease(u: float) -> float:
    """From 0 to 1 with a smooth start and end. In the middle it is 1.875 times as fast as on average."""
    u = min(1.0, max(0.0, u))
    return u ** 3 * (10 - 15 * u + 6 * u * u)


def between(a: Posture, b: Posture, s: float) -> Posture:
    """The posture on the way from a to b. s goes from 0 to 1."""
    def mix(x, y, names: tuple[str, ...]) -> dict[str, float]:
        return {k: getattr(x, k) + s * (getattr(y, k) - getattr(x, k)) for k in names}
    feet = {leg: Step(**mix(a.feet.get(leg, Step()), b.feet.get(leg, Step()), ("forward", "outward", "up")))
            for leg in {**a.feet, **b.feet}}
    return Posture(**mix(a, b, ("forward", "left", "up", "lean", "bow", "twist")), feet=feet)


def seconds(a: Pose, b: Pose) -> float:
    """How long the way takes, so that no joint of head and tail turns faster than planned."""
    ways = [0.3, BODY_TIME if a.body != b.body else 0.0]
    for joint in FACE:
        ways.append(1.875 * abs(b.angle(joint) - a.angle(joint)) / FACE[joint]["speed"] * UNHURRIED)
    return max(ways)


def way(poses: list[Pose]) -> list[Pose]:
    """The same poses with stops between them: a foot leaves the floor after the body has moved, and lands before."""
    out = [STAND]
    for p in poses:
        for q in (out[-1], p):
            if any(step.up > 0 for step in q.body.feet.values()):
                planted = {leg: step for leg, step in q.body.feet.items() if step.up <= 0}
                out.append(replace(q, body=replace(q.body, feet=planted), hold=0.2))
        out.append(p)
    return out[1:]


class Player:
    """Sets the targets of all servos. While nothing plays, it leaves them alone, so that the viewer's sliders work."""

    def __init__(self, model: mj.MjModel):
        self.joints = [model.actuator(i).name for i in range(model.nu)]
        self.legs = [i for i, name in enumerate(self.joints) if name in JOINTS]
        self.gains = model.actuator_gainprm.copy(), model.actuator_biasprm.copy()
        self.playing: str | None = None
        self.asked: str | None = None
        self.last = -math.inf

    def play(self, name: str) -> None:
        """Starts with the next step. A gesture that still runs is broken off, softly."""
        if name not in GESTURES:
            raise KeyError(f"no gesture called {name}. There are: {', '.join(GESTURES)}")
        self.asked = name

    def targets(self, body: Posture, head_and_tail: dict[str, float]) -> np.ndarray:
        """Radians for every servo. head_and_tail: joint -> degrees. Joints that are not in it go to zero."""
        legs = solve(body)
        return np.radians([getattr(legs[n[:2]], n[3:]) if n in JOINTS else head_and_tail.get(n, 0.0)
                           for n in self.joints])

    def _start(self, model: mj.MjModel, data: mj.MjData) -> None:
        self.playing, self.asked, self.began = self.asked, None, data.time
        self.steps = way(GESTURES[self.playing][1])
        sits = self.playing == "sit"
        awake = model.actuator_gainprm[self.legs[0], 0] > 0
        self._let_go(model, "damp" if sits else "stand")
        # Whatever the servos were asked before, the first move starts there.
        now = data.ctrl.copy() if awake else np.array([data.joint(n).qpos[0] for n in self.joints])
        data.ctrl[:] = now
        self.offset = now - self.targets(Posture(), {})

    def _let_go(self, model: mj.MjModel, gains: str | None) -> None:
        """Gives the leg drives other gains, as the firmware does. None: no power."""
        kp, kd = (ROBOT["control"]["gains"][gains][k] for k in ("kp", "kd")) if gains else (0, 0)
        model.actuator_gainprm[self.legs, 0] = kp
        model.actuator_biasprm[self.legs, 1], model.actuator_biasprm[self.legs, 2] = -kp, -kd

    def __call__(self, model: mj.MjModel, data: mj.MjData) -> None:
        if data.time < self.last:                           # somebody pressed reset
            self.playing, self.asked = None, None
            self._let_go(model, "stand")
        self.last = data.time
        if self.asked:
            self._start(model, data)
        if not self.playing or round(data.time / model.opt.timestep) % EVERY:
            return
        t = data.time - self.began
        if self.playing == "sit":
            if t > ROBOT["control"]["sit_time"]:
                self._let_go(model, None)
                self.playing = None
            return
        fade, before = 1 - ease(t / FADE), STAND
        for step in self.steps:
            span = seconds(before, step)
            if t <= span + step.hold:
                break
            t -= span + step.hold
            before = step
        else:
            if fade == 0:
                self.playing = None
            t, span, before = 1.0, 1.0, step
        s = ease(t / span)
        body = between(before.body, step.body, s)
        head_and_tail = {n: before.angle(n) + s * (step.angle(n) - before.angle(n)) for n in FACE}
        data.ctrl[:] = self.targets(body, head_and_tail) + fade * self.offset


def duration(name: str) -> float:
    """Seconds from the first move to the last."""
    if name == "sit":
        return ROBOT["control"]["sit_time"]
    steps = way(GESTURES[name][1])
    return max(FADE, sum(seconds(a, b) + b.hold for a, b in zip([STAND, *steps], steps)))
