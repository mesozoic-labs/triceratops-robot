# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Ctrl-C in `move`, against a leg controller that takes its time or does not listen."""

import os
import signal
import subprocess
import threading
import time

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from domain_coordinator import domain_id
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["rl_roll", "rl_pitch", "rl_flexion"]


class LegController(Node):
    """Says yes to a motion after `thinks` s, then moves the knee until somebody cancels."""

    def __init__(self, thinks: float = 0.0, listens: bool = True, state: str = "active") -> None:
        super().__init__("leg_controller")
        self.thinks, self.state, self.angle, self.moves = thinks, state, 0.0, False
        self.asked, self.over = threading.Event(), threading.Event()
        group = ReentrantCallbackGroup()
        self.create_service(ListControllers, "/controller_manager/list_controllers", self.show, callback_group=group)
        self.told = self.create_publisher(JointTrajectoryControllerState, "/leg_controller/controller_state", 10)
        self.create_timer(0.02, self.tell, callback_group=group)
        self.server = ActionServer(
            self, FollowJointTrajectory, "/leg_controller/follow_joint_trajectory", self.follow, goal_callback=self.yes,
            cancel_callback=lambda _: CancelResponse.ACCEPT if listens else CancelResponse.REJECT, callback_group=group)

    def show(self, _, answer):
        answer.controller = [ControllerState(name="leg_controller", state=self.state)]
        return answer

    def tell(self) -> None:
        if self.moves:
            self.angle += 0.005
        place = JointTrajectoryPoint(positions=[0.0, 0.0, self.angle])
        self.told.publish(JointTrajectoryControllerState(joint_names=JOINTS, reference=place, feedback=place))

    def yes(self, _):
        self.asked.set()
        time.sleep(self.thinks)
        return GoalResponse.ACCEPT

    def follow(self, goal):
        self.moves = True
        while not goal.is_cancel_requested and not self.over.wait(0.01):
            pass
        self.moves = False
        if goal.is_cancel_requested:
            goal.canceled()
        return FollowJointTrajectory.Result()


@pytest.fixture
def controller():
    """Makes one that runs in threads of its own."""
    with domain_id() as domain:                                 # nobody else on this computer hears us
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        rclpy.init()
        executor, made = MultiThreadedExecutor(4), []

        def make(**how):
            made.append(LegController(**how))
            executor.add_node(made[0])
            threading.Thread(target=executor.spin, daemon=True).start()
            return made[0]
        yield make
        for leg in made:
            leg.over.set()
        executor.shutdown()
        for leg in made:
            leg.server.destroy()
            leg.destroy_node()
        rclpy.shutdown()


def move(leg):
    """Types a motion and waits until the controller has been asked for it."""
    program = subprocess.Popen(["ros2", "run", "trike_motion", "move", "circle"], stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True, start_new_session=True)
    while not leg.asked.wait(0.05):
        assert program.poll() is None, program.stdout.read()
    return program


def ctrl_c(program):
    os.killpg(program.pid, signal.SIGINT)
    said = program.communicate(timeout=40)[0]
    print(said, flush=True)
    return said


@pytest.mark.parametrize("thinks", [0.0, 0.5, 2.5])
def test_the_leg_stands_still_when_the_program_is_gone(controller, thinks):
    """Also when Ctrl-C comes before the controller has said yes to the motion."""
    leg = controller(thinks=thinks)
    program = move(leg)
    said = ctrl_c(program)
    assert "The leg holds where it is" in said
    assert ("red button" in said) == (thinks > 1.0)             # nobody waits long for this advice
    place = leg.angle
    time.sleep(max(1.0, thinks))
    assert leg.angle == place


def test_a_second_ctrl_c_does_not_interrupt_the_first(controller):
    leg = controller(thinks=0.8)
    program = move(leg)
    for _ in range(2):
        os.killpg(program.pid, signal.SIGINT)
        time.sleep(0.2)
    assert "The leg holds where it is" in ctrl_c(program)
    assert not leg.moves


def test_it_does_not_claim_what_it_does_not_know(controller):
    leg = controller(listens=False)
    program = move(leg)
    time.sleep(0.5)
    said = ctrl_c(program)
    assert "Press the red button" in said and "holds where it is" not in said
    assert program.returncode == 1


def test_a_motion_typed_before_the_arm_does_not_wait_for_it(controller):
    leg = controller(state="inactive")
    with pytest.raises(AssertionError, match="/trike/arm"):
        move(leg)
    assert not leg.asked.is_set()
