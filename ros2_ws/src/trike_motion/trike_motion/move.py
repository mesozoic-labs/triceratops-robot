"""Slow test motions for one leg, sent to its controller. The drives have to work already: call /trike/arm first.

    ros2 run trike_motion move stand              all joints to zero: the height of the standing robot
    ros2 run trike_motion move sit                the body 50 mm lower
    ros2 run trike_motion move squat --times 10   down and up again
    ros2 run trike_motion move circle             the foot draws circles
    ros2 run trike_motion move sine pitch         one joint swings
    ros2 run trike_motion move to 0 10 20         roll, pitch and flexion in degrees

Ctrl-C ends a motion at once. The leg then holds where it is.
"""

from __future__ import annotations

import argparse
import math
import signal
import sys

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint
from trike_bench.kinematics import Angles

from . import motions

CONTROLLER = "/leg_controller"


class Trouble(Exception):
    pass


class Ended(Exception):
    """Somebody wants the program to end."""


class Mover(Node):
    def __init__(self) -> None:
        super().__init__("move")
        self.state: JointTrajectoryControllerState | None = None
        self.create_subscription(JointTrajectoryControllerState, f"{CONTROLLER}/controller_state", self.hear, 1)
        self.client = ActionClient(self, FollowJointTrajectory, f"{CONTROLLER}/follow_joint_trajectory")

    def hear(self, message: JointTrajectoryControllerState) -> None:
        self.state = message

    def wait(self, done, seconds: float) -> bool:
        """Listens until done() or until the time is over."""
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while not done():
            if self.get_clock().now().nanoseconds > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def now(self, leg: str | None) -> tuple[str, Angles]:
        """Which leg, and the angles that its joints are told to hold. Under load the real ones hang a little lower.
        A motion that began there would let the leg sag."""
        self.state = None
        if not self.wait(lambda: self.state is not None, 5.0):
            raise Trouble("the leg controller is silent. Do the drives work? ros2 service call /trike/arm "
                          "std_srvs/srv/Trigger")
        told = dict(zip(self.state.joint_names, self.state.reference.positions))
        legs = [name.removesuffix("_roll") for name in told if name.endswith("_roll")]
        if leg is None and len(legs) == 1:
            leg = legs[0]
        if leg not in legs:
            raise Trouble(f"say which leg: --leg {' or '.join(legs)}")
        return leg, Angles(*(told[f"{leg}_{kind}"] for kind in Angles._fields))

    def play(self, leg: str, moments: list[motions.Moment]) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f"{leg}_{kind}" for kind in Angles._fields]
        for moment in moments[1:]:          # the first one is where the leg is
            point = JointTrajectoryPoint(positions=list(moment.angles), velocities=list(moment.speeds))
            whole = math.floor(moment.time)
            point.time_from_start = Duration(sec=whole, nanosec=int(1e9 * (moment.time - whole)))
            goal.trajectory.points.append(point)
        if not self.client.wait_for_server(5.0):
            raise Trouble("the leg controller does not listen")
        asked = self.client.send_goal_async(goal)
        if not self.wait(asked.done, 5.0) or not asked.result().accepted:
            raise Trouble("the leg controller refuses this motion. It says why in its own window")
        handle = asked.result()
        result = handle.get_result_async()
        try:
            in_time = self.wait(result.done, moments[-1].time + 10.0)
        except (Ended, KeyboardInterrupt):
            cancelled = handle.cancel_goal_async()
            self.wait(cancelled.done, 2.0)
            raise
        if not in_time:
            raise Trouble("the leg controller did not say that the motion is over")
        answer = result.result()
        if answer.status == GoalStatus.STATUS_SUCCEEDED:
            return
        wrong = answer.result.error_string.strip(" .") or "it was stopped"
        raise Trouble(f"the motion did not end as planned ({wrong}). Did a stop come, does something block the leg, or "
                      "is its load too heavy? If the drives still work, every joint holds now")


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
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)      # a motion has to be cancelled before ROS ends

    def end(*_) -> None:
        raise Ended
    for name in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(name, end)
    node = Mover()
    try:
        leg, now = node.now(o.leg)
        text, moments = plan(o, leg, now)
        print(f"{text}. It takes {moments[-1].time:.0f} s. Ctrl-C ends it.", flush=True)
        node.play(leg, moments)
        print("Done. The leg holds.")
    except (Trouble, motions.NotPossible) as problem:
        sys.exit(f"This does not work: {problem}.")
    except (Ended, KeyboardInterrupt):
        sys.exit("\nEnded. The leg holds where it is.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
