"""Two services for the person at the robot: /trike/arm and /trike/sit. The driver itself offers /trike/clear.

This program is the only one that switches controllers. The launch file starts it when all of them are loaded.

arm   connects the board if it has to, starts the drives and gives them to the leg controller. Every joint holds
sit   takes the drives away from the controller. The board brakes the joints for a second and lets go
"""

from __future__ import annotations

import threading

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SetHardwareComponentState
from controller_manager_msgs.srv import SwitchController
from lifecycle_msgs.msg import State
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

HARDWARE = "trike"
CONTROLLER = "leg_controller"
SHOWS = ("joint_state_broadcaster", "imu_broadcaster")
WAIT = 15.0         # s. The first start of the drives after START takes the longest


class Trouble(Exception):
    pass


class Operator(Node):
    def __init__(self) -> None:
        super().__init__("operator")
        self.group = ReentrantCallbackGroup()       # a service that waits for others
        self.busy = threading.Lock()
        kinds = {"list_hardware_components": ListHardwareComponents, "list_controllers": ListControllers,
                 "set_hardware_component_state": SetHardwareComponentState, "switch_controller": SwitchController}
        self.manager = {name: self.create_client(kind, f"/controller_manager/{name}", callback_group=self.group)
                        for name, kind in kinds.items()}
        self.why = self.create_client(Trigger, f"/{HARDWARE}/why", callback_group=self.group)
        for name, action in (("arm", self.arm), ("sit", self.sit)):
            self.create_service(Trigger, f"/{HARDWARE}/{name}", self.answer(action), callback_group=self.group)
        self.once = self.create_timer(0.0, self.begin, callback_group=self.group)

    def begin(self) -> None:
        """Shows the joints from the beginning, if the board is there."""
        self.once.cancel()
        with self.busy:
            try:
                self.switch(list(SHOWS), [])
            except Trouble as problem:
                self.get_logger().warning(str(problem))

    def answer(self, action):
        def serve(_, response):
            if not self.busy.acquire(blocking=False):
                response.message = "one thing at a time"
                return response
            try:
                response.message = action()
                response.success = True
            except Trouble as problem:
                response.message = str(problem)
            finally:
                self.busy.release()
            if response.success:
                self.get_logger().info(response.message)
            else:
                self.get_logger().error(response.message)
            return response
        return serve

    def call(self, client, request):
        """Asks another node and waits. Our executor has more threads, so the answer still gets through."""
        if not client.wait_for_service(3.0):
            raise Trouble(f"{client.srv_name} is not there. Does the controller manager run?")
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(WAIT):
            raise Trouble(f"{client.srv_name} does not answer")
        return future.result()

    def hardware(self) -> int:
        found = self.call(self.manager["list_hardware_components"], ListHardwareComponents.Request()).component
        for component in found:
            if component.name == HARDWARE:
                return component.state.id
        raise Trouble("the controller manager does not know the robot's driver")

    def bring(self, state: int, label: str) -> None:
        request = SetHardwareComponentState.Request(name=HARDWARE, target_state=State(id=state, label=label))
        if self.call(self.manager["set_hardware_component_state"], request).ok and self.hardware() == state:
            return
        reason = "look at the controller manager's messages"
        if self.why.wait_for_service(0.5):
            reason = self.call(self.why, Trigger.Request()).message or reason
        raise Trouble(reason)

    def switch(self, on: list[str], off: list[str]) -> None:
        there = {c.name: c.state for c in self.call(self.manager["list_controllers"],
                                                    ListControllers.Request()).controller}
        request = SwitchController.Request(
            activate_controllers=[c for c in on if there.get(c) == "inactive"],
            deactivate_controllers=[c for c in off if there.get(c) == "active"],
            strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 5
        if (request.activate_controllers or request.deactivate_controllers) and not self.call(
                self.manager["switch_controller"], request).ok:
            raise Trouble("the controllers do not change over: look at the controller manager's messages")

    def arm(self) -> str:
        if self.hardware() == State.PRIMARY_STATE_ACTIVE:
            self.switch([*SHOWS, CONTROLLER], [])
            return "The drives work already."
        if self.hardware() == State.PRIMARY_STATE_UNCONFIGURED:      # it was never there, or the cable was out
            self.bring(State.PRIMARY_STATE_INACTIVE, "inactive")
        self.switch(list(SHOWS), [])
        self.bring(State.PRIMARY_STATE_ACTIVE, "active")
        self.switch([CONTROLLER], [])
        return "The drives work. Every joint holds where it is."

    def sit(self) -> str:
        self.switch([], [CONTROLLER])
        if self.hardware() == State.PRIMARY_STATE_ACTIVE:
            self.bring(State.PRIMARY_STATE_INACTIVE, "inactive")
        return "The drives are limp."


def main() -> None:
    rclpy.init()
    node, executor = Operator(), MultiThreadedExecutor(4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
