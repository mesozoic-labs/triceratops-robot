# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Slow test motions for one leg, sent to its controller. The drives have to work already: call /trike/arm first.

    ros2 run trike_motion move stand              all joints to zero: the height of the standing robot
    ros2 run trike_motion move sit                the body 50 mm lower
    ros2 run trike_motion move squat --times 10   down and up again
    ros2 run trike_motion move circle             the foot draws circles
    ros2 run trike_motion move sine pitch         one joint swings
    ros2 run trike_motion move to 0 10 20         roll, pitch and flexion in degrees

Ctrl-C ends a motion at once, and the program waits until the leg holds where it is. While one motion runs, no other
one can begin.
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint
from trike_bench.kinematics import Angles

from . import motions

CONTROLLER = "/leg_controller"
UNDER_WAY = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
LISTEN = 0.4        # s in which we listen whether the leg already follows somebody
STILL = 1e-4        # rad. A target that moves by more than that is a motion
STANDS = 0.3        # s in which a leg that stands still keeps its target, and its angles
SWAYS = 0.02        # rad by which these may differ meanwhile
HEAR = 1.0          # s for an answer about the end of a motion. After that a person has to act
LEAD = 1.0          # s to get to the first angles, because somebody else may have moved the leg a little meanwhile


class Trouble(Exception):
    pass


class Ended(Exception):
    """Somebody wants the program to end."""


class Mover(Node):
    ended = 0           # how often somebody has said that this program shall end
    sent = False        # a motion is on its way, or has been

    def __init__(self) -> None:
        super().__init__("move")
        self.states: list[tuple[float, JointTrajectoryControllerState]] = []        # with the time when it came
        self.goals: list[GoalStatus] = []
        action = f"{CONTROLLER}/follow_joint_trajectory"
        self.create_subscription(JointTrajectoryControllerState, f"{CONTROLLER}/controller_state",
                                 lambda message: self.states.append((time.monotonic(), message)), 10)
        self.create_subscription(GoalStatusArray, f"{action}/_action/status", self.hear,
                                 qos_profile_action_status_default)
        self.client = ActionClient(self, FollowJointTrajectory, action)

    def hear(self, message: GoalStatusArray) -> None:
        self.goals = message.status_list

    def listen(self, done, seconds: float) -> bool:
        """Until done() or until the time is over."""
        end = time.monotonic() + seconds
        while not done():
            if time.monotonic() > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def wait(self, done, seconds: float) -> bool:
        """The same, but Ctrl-C ends it. It does so only here, never between a question and its answer."""
        self.listen(lambda: self.ended or done(), seconds)
        if self.ended:
            raise Ended
        return bool(done())

    def armed(self) -> None:
        """Whoever types a motion before /trike/arm gets an answer. It must not begin when somebody else arms."""
        manager = self.create_client(ListControllers, "/controller_manager/list_controllers")
        if not self.wait(manager.service_is_ready, 5.0):
            raise Trouble("nobody answers. Does the launch run on this computer, and with the same ROS_DOMAIN_ID?")
        answer = manager.call_async(ListControllers.Request())
        if not self.wait(answer.done, 5.0):
            raise Trouble("the controller manager is silent")
        if not any(f"/{c.name}" == CONTROLLER and c.state == "active" for c in answer.result().controller):
            raise Trouble("the leg is not armed. Arm it first, and wait for the answer: ros2 service call /trike/arm "
                          "std_srvs/srv/Trigger")

    def alone(self) -> None:
        """Nobody else may move the leg now. A second motion would pull it out of the first one."""
        self.states.clear()
        self.wait(lambda: False, LISTEN)
        told = [message.reference.positions for _, message in self.states]
        if way(told) > STILL or any(g.status in UNDER_WAY for g in self.goals):
            raise Trouble("another motion runs. End it with Ctrl-C where it was started, or wait for its end")

    def now(self, leg: str | None) -> tuple[str, Angles]:
        """Which leg, and the angles that its joints are told to hold. Under load the real ones hang a little lower.
        A motion that began there would let the leg sag."""
        self.armed()
        silent = "the leg controller is silent. Call /trike/sit, then /trike/arm"
        if not self.wait(lambda: self.states, 5.0) or not self.wait(self.client.server_is_ready, 5.0):
            raise Trouble(silent)
        self.alone()
        self.states.clear()
        if not self.wait(lambda: self.states, 5.0):
            raise Trouble(silent)
        state = self.states[-1][1]
        told = dict(zip(state.joint_names, state.reference.positions))
        legs = [name.removesuffix("_roll") for name in told if name.endswith("_roll")]
        if leg is None and len(legs) == 1:
            leg = legs[0]
        if leg not in legs:
            raise Trouble(f"say which leg: --leg {' or '.join(legs)}")
        return leg, Angles(*(told[f"{leg}_{kind}"] for kind in Angles._fields))

    def stands(self) -> bool:
        """For a moment the leg has been told the same, and has done it."""
        last = [message for at, message in self.states if at > self.states[-1][0] - STANDS]
        return (0 < len(last) < len(self.states) and way([m.reference.positions for m in last]) <= STILL
                and way([m.feedback.positions for m in last]) <= SWAYS)

    def stop(self, asked) -> None:
        """Ends our motion and comes back when the leg stands still. The controller may not even have said yes to it:
        then it would begin after the end of this program."""
        def hear(done) -> None:
            if self.listen(done, HEAR):
                return
            print("\nTHE LEG MAY STILL MOVE. Press the red button. The leg controller does not answer.", flush=True)
            if not self.listen(done, 10 * HEAR):
                raise Trouble("nobody has said that the leg stands still. Press the red button")
        hear(asked.done)
        if asked.result().accepted:
            hear(asked.result().cancel_goal_async().done)
            self.states.clear()
            hear(self.stands)

    def play(self, leg: str, moments: list[motions.Moment]) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f"{leg}_{kind}" for kind in Angles._fields]
        for moment in moments:              # the first one is where the leg was a moment ago
            point = JointTrajectoryPoint(positions=list(moment.angles), velocities=list(moment.speeds))
            at = LEAD + moment.time
            whole = math.floor(at)
            point.time_from_start = Duration(sec=whole, nanosec=int(1e9 * (at - whole)))
            goal.trajectory.points.append(point)
        if self.ended:
            raise Ended
        self.sent = True
        asked = self.client.send_goal_async(goal)
        try:
            if not self.wait(asked.done, 5.0):
                raise Trouble("the leg controller does not answer")
            if not asked.result().accepted:
                raise Trouble("the leg controller refuses this motion. It says why in its own window")
            result = asked.result().get_result_async()
            if not self.wait(result.done, LEAD + moments[-1].time + 10.0):
                raise Trouble("the leg controller did not say that the motion is over")
        except (Ended, Trouble):
            self.stop(asked)
            raise
        answer = result.result()
        if answer.status == GoalStatus.STATUS_SUCCEEDED:
            return
        wrong = answer.result.error_string.strip(" .") or "it was stopped"
        raise Trouble(f"the motion did not end as planned ({wrong}). Did a stop come, does something block the leg, or "
                      "is its load too heavy? If the drives still work, every joint holds now")


def way(places) -> float:
    """How far the joint that moves most gets, in rad."""
    return max((max(angles) - min(angles) for angles in zip(*places)), default=0.0)


def options(words: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="move", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--leg", choices=("fl", "fr", "rl", "rr"), help="which leg, if there is more than one")
    kinds = parser.add_subparsers(dest="motion", required=True)

    def kind(name: str, text: str, **numbers: tuple[float, str]) -> argparse.ArgumentParser:
        sub = kinds.add_parser(name, help=text, description=text)
        for option, (usual, what) in numbers.items():
            sub.add_argument(f"--{option}", type=type(usual), default=usual, metavar="N", help=f"{what} (%(default)s)")
        return sub

    kind("stand", "all joints to zero, the foot in a straight line", up=(0.0, "mm higher than that"),
         seconds=(3.0, "how long it takes"))
    kind("sit", "the body lower, the foot in a straight line", down=(50.0, "mm"), seconds=(3.0, "how long it takes"))
    kind("squat", "down and up again", down=(50.0, "mm"), period=(4.0, "seconds for once"), times=(3, "how often"))
    kind("circle", "the foot draws circles, seen from the side", radius=(25.0, "mm"),
         period=(4.0, "seconds for one circle"), turns=(5, "how many"))
    one = kind("sine", "one joint swings", degrees=(8.0, "to each side"), period=(4.0, "seconds for once"),
               turns=(5, "how often"))
    one.add_argument("joint", choices=Angles._fields)
    away = kind("to", "to these angles, all joints together", seconds=(0.0, "how long it takes, 0: slowly"))
    away.add_argument("degrees", nargs=3, type=float, metavar=("ROLL", "PITCH", "FLEXION"))
    return parser.parse_args(words)


def plan(o: argparse.Namespace, leg: str, now: Angles) -> tuple[str, list[motions.Moment]]:
    """What will move, in words, and the motion."""
    if o.motion == "stand":
        return f"The leg goes to standing height, {o.up:+.0f} mm", motions.height(leg, now, o.up / 1000, o.seconds)
    if o.motion == "sit":
        return f"The body goes {o.down:.0f} mm below standing height", motions.height(leg, now, -o.down / 1000,
                                                                                      o.seconds)
    if o.motion == "squat":
        return (f"The body goes {o.down:.0f} mm down and up again, {o.times} times",
                motions.squat(leg, now, o.down / 1000, o.period, o.times))
    if o.motion == "circle":
        return (f"The foot draws {o.turns} circles with a radius of {o.radius:.0f} mm",
                motions.circle(leg, now, o.radius / 1000, o.period, o.turns))
    if o.motion == "sine":
        return (f"{leg}_{o.joint} swings by {o.degrees:.0f}° to each side, {o.turns} times",
                motions.sine(leg, now, o.joint, math.radians(o.degrees), o.period, o.turns))
    return (f"The joints go to {', '.join(f'{v:.0f}°' for v in o.degrees)}",
            motions.to(leg, now, Angles(*(math.radians(v) for v in o.degrees)), o.seconds))


def main() -> None:
    o = options(remove_ros_args(sys.argv)[1:])

    def end(number: int, _) -> None:
        Mover.ended += 1
        if Mover.ended > 4:         # the program hangs, and somebody insists
            signal.signal(number, signal.SIG_DFL)
            signal.raise_signal(number)
    for name in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(name, end)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)      # a motion has to be cancelled before ROS ends
    node = Mover()
    try:
        leg, now = node.now(o.leg)
        text, moments = plan(o, leg, now)
        print(f"{text}. It takes {LEAD + moments[-1].time:.0f} s. Ctrl-C ends it.", flush=True)
        node.play(leg, moments)
        print("Done. The leg holds.")
    except (Trouble, motions.NotPossible) as problem:
        sys.exit(f"This does not work: {problem}.")
    except Ended:
        sys.exit(f"\nEnded. {'The leg holds where it is' if node.sent else 'This program has moved nothing'}.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
