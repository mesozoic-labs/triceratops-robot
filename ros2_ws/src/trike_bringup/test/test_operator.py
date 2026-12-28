# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The operator at the start, when the controller manager is late. On a busy computer the programs find each other only
after seconds, and an answer may get lost. The joints have to show up all the same, without anybody calling
/trike/arm."""

import os
import threading
import time

import pytest
import rclpy
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from domain_coordinator import domain_id
from rclpy.executors import MultiThreadedExecutor
from trike_bringup import operator


class Manager:
    """Stands in for the controller manager. It has loaded both controllers of the leg and starts none by itself."""

    def __init__(self, slow: float = 0.0) -> None:
        self.slow, self.switched = slow, []                 # s that the first answer takes, and what somebody asked for
        self.node = rclpy.create_node("controller_manager")
        self.end = self.node.destroy_node
        self.node.create_service(ListControllers, "~/list_controllers", self.list)
        self.node.create_service(SwitchController, "~/switch_controller", self.switch)

    def list(self, _, answer):
        time.sleep(self.slow)
        self.slow = 0.0
        answer.controller = [ControllerState(name=name, state="inactive") for name in
                             ("joint_state_broadcaster", "leg_controller")]
        return answer

    def switch(self, request, answer):
        self.switched.append((list(request.activate_controllers), list(request.deactivate_controllers)))
        answer.ok = True
        return answer


@pytest.fixture
def start():
    """Lets somebody work in the background, and ends everybody after the test. A node that stays behind would still
    offer its services, and the next test would ask somebody who does not listen any more."""
    with domain_id() as domain:                             # nobody else on this computer hears us
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        rclpy.init()
        working = []

        def work(somebody, node) -> None:
            executor = MultiThreadedExecutor(4)
            executor.add_node(node)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            working.append((somebody, executor, thread))

        yield work
        for _, executor, thread in working:
            executor.shutdown()
            thread.join(10.0)
        for somebody, _, _ in working:
            somebody.end()
        rclpy.shutdown()


def shown(manager: Manager, seconds: float) -> list:
    end = time.monotonic() + seconds
    while not manager.switched and time.monotonic() < end:
        time.sleep(0.05)
    time.sleep(0.5)                                         # nothing else may follow
    return manager.switched


ONLY_THE_JOINTS = [(["joint_state_broadcaster"], [])]       # no drive starts and no controller gets the joints


def test_the_controller_manager_comes_late(start):
    somebody = operator.Operator()
    start(somebody, somebody)
    time.sleep(4.0)                                         # longer than the operator waits for it at once
    manager = Manager()
    start(manager, manager.node)
    assert shown(manager, 20.0) == ONLY_THE_JOINTS


def test_the_first_answer_gets_lost(start, monkeypatch):
    monkeypatch.setattr(operator, "WAIT", 0.5)
    manager = Manager(slow=1.5)
    start(manager, manager.node)
    somebody = operator.Operator()
    start(somebody, somebody)
    assert shown(manager, 20.0) == ONLY_THE_JOINTS
