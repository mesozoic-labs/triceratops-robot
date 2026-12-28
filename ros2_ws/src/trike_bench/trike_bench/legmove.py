# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Moves the leg on its stand along a path, all three joints at once, and looks up what its foot does."""

from __future__ import annotations

import math
from collections.abc import Callable

from . import link_messages as msg
from .board import Trouble
from .kinematics import Angles, Leg, Point, inside
from .robot import CONTROL, JOINTS
from .session import Session, smooth

STEP = 0.005        # s, for the speed along a path
QUIET = 0.6         # rad/s, joints on their way to the next test


def slopes(leg: Leg, at: Angles) -> list[Point]:
    h = 1e-5
    here = leg.forward(at)
    ways = [leg.forward(at._replace(**{name: getattr(at, name) + h})) for name in Angles._fields]
    return [Point(*((b - a) / h for a, b in zip(here, way))) for way in ways]


class Mover:
    def __init__(self, s: Session, gains: str = "stand") -> None:
        self.s, self.board = s, s.board
        self.names = [name for name, _, _ in self.board.slots]
        self.leg = Leg(JOINTS[self.names[0]]["leg"])
        if [JOINTS[n]["kind"] for n in self.names] != list(Angles._fields):
            raise Trouble("This test is made for one leg on its stand.")
        self.kp, self.kd = CONTROL["gains"][gains]["kp"], CONTROL["gains"][gains]["kd"]
        self.target: Angles | None = None       # where the leg was sent last

    # --- what is ------------------------------------------------------------------------------------------------------

    def angles(self) -> Angles:
        return Angles(*(self.board.angle(i) for i in range(3)))

    def torques(self) -> Angles:
        return Angles(*(self.board.status.slots[i].torque for i in range(3)))

    def slopes(self, at: Angles) -> list[Point]:
        """How far the ankle moves for each radian of roll, of pitch and of flexion, in m."""
        return slopes(self.leg, at)

    def foot_speed(self) -> float:
        """Forward speed of the ankle, m/s."""
        slots = self.board.status.slots
        return sum(way.x * slots[i].velocity for i, way in enumerate(self.slopes(self.angles())))

    def push(self, down: float, at: Angles) -> Angles:
        """The torques with which the foot presses on the ground with this force, N. The roll drive works too, because
        the foot stands beside its axis."""
        return Angles(*(-down * way.z for way in self.slopes(at)))

    def can(self, x: float, z: float) -> Angles | None:
        """The angles that put the ankle at (x, z) from the hip pitch axis, roll at zero. None if it cannot go there."""
        bent = self.leg.bend(x, z)
        found = bent and Angles(0.0, *bent)
        return found if found and all(inside(n, a, 0.01) for n, a in zip(self.names, found)) else None

    def reach(self, x: float, z: float) -> Angles:
        found = self.can(x, z)
        if not found:
            raise Trouble(f"The foot cannot get to a place {1000 * x:.0f} mm in front of the hip and {-1000 * z:.0f} "
                          "mm below it.")
        return found

    # --- what is to be ------------------------------------------------------------------------------------------------

    def path(self, seconds: float, way: Callable[[float], Angles], extra: Callable[[float], Angles] | None = None,
             until: Callable[[], bool] | None = None, name: str = "") -> bool:
        """way(t): the joints' angles after t seconds. extra(t): torques on top. Returns whether `until` came true.
        With a name the piece can be found again in the log."""
        board, begin = self.board, self.board.port.now()

        def stream() -> msg.Command:
            t = min(board.port.now() - begin, seconds)
            here, later = way(t), way(min(t + STEP, seconds))
            more = extra(t) if extra else Angles(0.0, 0.0, 0.0)
            command = msg.Command()
            for i in range(3):
                command.slots[i] = msg.SlotCommand(mode=msg.Mode.IMPEDANCE, position=here[i], torque=more[i],
                                                   velocity=(later[i] - here[i]) / STEP, kp=self.kp, kd=self.kd)
            self.target = here
            return command

        def enough() -> bool:
            board.check(msg.State.ACTIVE)
            return until is not None and until()

        if name:
            self.s.mark(name)
        board.stream, board.every = stream, 0.01
        found = board.run(seconds, enough)
        if name:
            self.s.mark(f"{name}_END")
        return found

    def to(self, goal: Angles, fastest: float = QUIET, **more) -> bool:
        """Every joint on a straight way from where it is to the goal, without a jerk."""
        start = self.target or self.angles()
        seconds = max(1.5 * max(abs(g - a) for g, a in zip(goal, start)) / fastest, 0.3)
        return self.path(seconds, lambda t: Angles(*(smooth(t, a, g, seconds) for a, g in zip(start, goal))), **more)

    def stay(self, seconds: float, extra: Callable[[float], Angles] | None = None, **more) -> bool:
        here = self.target or self.angles()
        return self.path(seconds, lambda t: here, extra, **more)

    def arrived(self) -> float:
        """The largest difference between where a joint is and where it was sent, in degrees."""
        return max(math.degrees(abs(a - b)) for a, b in zip(self.angles(), self.target))
