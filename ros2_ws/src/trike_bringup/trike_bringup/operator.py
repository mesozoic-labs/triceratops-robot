"""Two services for the person at the robot: /trike/arm and /trike/sit. The driver itself offers /trike/clear and
/trike/why.

This program is the only one that switches controllers. The launch file starts it when all of them are loaded.

arm   connects the board if it has to, starts the drives and gives them to the leg controller. Every joint holds. No
      controller that worked before keeps the joints: it might still hold an old command
sit   The board brakes the joints for a second and lets go. It is always possible, also while /trike/arm is under way,
      and it always has the last word: for 3 seconds after it nobody arms. Somebody may have typed arm before somebody
      else typed sit, and `ros2` needs a second or more to start. So the older word may arrive after the newer one
"""

from __future__ import annotations

import contextlib
import threading
import time

import rclpy
from controller_manager_msgs.srv import ConfigureController, ListControllers, ListHardwareComponents
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

HARDWARE = "trike"
CONTROLLER = "leg_controller"
SHOWS = ("joint_state_broadcaster", "imu_broadcaster")
WAIT = 20.0         # s for one answer. The first start of the drives after START takes the longest, up to 12 s
RECENT = 1.0        # s. A program that has sent a motion within this time is still sending
QUIET = 3.0         # s after a /trike/sit in which nobody arms


class Trouble(Exception):
    pass


class Operator(Node):
    def __init__(self) -> None:
        super().__init__("operator")
        self.group = ReentrantCallbackGroup()       # a service that waits for others
        self.busy = threading.Lock()
        self.begun = threading.Event()              # the joints are shown, or there is no board yet
        self.sits: list[bool] = []                  # one for each /trike/sit that waits or works just now
        self.last_sit = -1e9                        # when somebody last said it, or got the answer
        self.heard = -1e9                           # when somebody last sent a motion to the leg
        # Our questions to others have a node and a thread of their own. So their answers get through even when every
        # thread of the services waits for something.
        self.asker = rclpy.create_node("operator_asks")
        kinds = {"list_hardware_components": ListHardwareComponents, "list_controllers": ListControllers,
                 "set_hardware_component_state": SetHardwareComponentState, "switch_controller": SwitchController,
                 "configure_controller": ConfigureController}
        self.manager = {name: self.asker.create_client(kind, f"/controller_manager/{name}")
                        for name, kind in kinds.items()}
        self.driver = {name: self.asker.create_client(Trigger, f"/{HARDWARE}/{name}") for name in ("why", "give_up")}
        self.asker.create_subscription(JointTrajectory, f"/{CONTROLLER}/joint_trajectory", self.hear, 1)
        self.answers = SingleThreadedExecutor()
        self.answers.add_node(self.asker)
        threading.Thread(target=self.answers.spin, daemon=True).start()
        for name, action in (("arm", self.arm), ("sit", self.sit)):
            self.create_service(Trigger, f"/{HARDWARE}/{name}", self.answer(name, action), callback_group=self.group)
        self.once = self.create_timer(0.0, self.begin, callback_group=self.group)

    def begin(self) -> None:
        """Shows the joints from the beginning, if the board is there."""
        self.once.cancel()
        try:
            self.switch(list(SHOWS), [])
        except Trouble as problem:
            self.get_logger().warning(str(problem))
        self.begun.set()

    def hear(self, _) -> None:
        self.heard = time.monotonic()

    def answer(self, name, action):
        def serve(_, response):
            asked = time.monotonic()
            try:
                with self.turn(name == "sit"):
                    response.message = action(asked)
                    response.success = True
            except Trouble as problem:
                response.message = str(problem)
            if response.success:
                self.get_logger().info(response.message)
            else:
                self.get_logger().error(response.message)
            return response
        return serve

    @contextlib.contextmanager
    def turn(self, sits: bool):
        """One thing at a time. But nobody who says sit is turned away, and that ends an arming that is under way."""
        if not sits:
            self.begun.wait(WAIT)
            if not self.busy.acquire(blocking=False):
                raise Trouble("somebody says sit just now" if self.sits else
                              "one thing at a time: another /trike/arm is still under way")
        else:
            self.last_sit = time.monotonic()
            self.sits.append(True)          # from now on nobody arms
            if self.busy.locked() and self.driver["give_up"].service_is_ready():
                # The arming may wait for the motors for seconds. Nobody needs the answer: sit() looks for itself.
                self.driver["give_up"].call_async(Trigger.Request())
            self.busy.acquire()
        try:
            yield
        finally:
            self.busy.release()
            if sits:
                self.last_sit = time.monotonic()
                self.sits.pop()

    # --- questions to the controller manager and the driver -----------------------------------------------------------

    def call(self, client, request):
        """Asks another node and waits."""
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

    def controllers(self) -> dict:
        found = self.call(self.manager["list_controllers"], ListControllers.Request()).controller
        return {c.name: c for c in found}

    def movers(self) -> list[str]:
        """The controllers that work and command joints."""
        return [name for name, c in self.controllers().items()
                if c.state == "active" and (c.claimed_interfaces or c.required_command_interfaces)]

    def bring(self, state: int, label: str) -> None:
        request = SetHardwareComponentState.Request(name=HARDWARE, target_state=State(id=state, label=label))
        if self.call(self.manager["set_hardware_component_state"], request).ok and self.hardware() == state:
            return
        reason = "look at the controller manager's messages"
        if self.driver["why"].wait_for_service(0.5):
            reason = self.call(self.driver["why"], Trigger.Request()).message or reason
        raise Trouble(reason)

    def switch(self, on: list[str], off: list[str]) -> None:
        there = {name: c.state for name, c in self.controllers().items()}
        for name in on:                 # without a board at the start, a controller could not be prepared yet
            if there.get(name) == "unconfigured":
                if self.call(self.manager["configure_controller"], ConfigureController.Request(name=name)).ok:
                    there[name] = "inactive"
        request = SwitchController.Request(
            activate_controllers=[c for c in on if there.get(c) == "inactive"],
            deactivate_controllers=[c for c in off if there.get(c) == "active"],
            strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 5
        if (request.activate_controllers or request.deactivate_controllers) and not self.call(
                self.manager["switch_controller"], request).ok:
            raise Trouble("the controllers do not change over: look at the controller manager's messages")

    # --- what the person wants ----------------------------------------------------------------------------------------

    def unless(self, asked: float) -> None:
        """Ends an arming that somebody does not want any more, or that would not leave the leg at rest."""
        if self.sits or self.last_sit > asked - QUIET:
            raise Trouble(f"somebody said sit just now. If the leg may start all the same, wait {QUIET:.0f} s and call "
                          "/trike/arm again")
        if time.monotonic() - self.heard < RECENT:
            senders = {f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in
                       self.asker.get_publishers_info_by_topic(f"/{CONTROLLER}/joint_trajectory")}
            raise Trouble("a program still sends motions to the leg, and it would begin to move at once. End that "
                          f"program first: {', '.join(sorted(senders)) or 'its name is not known'}")

    def arm(self, asked: float) -> str:
        state = self.hardware()
        if state == State.PRIMARY_STATE_ACTIVE:
            movers = self.movers()
            if movers and movers != [CONTROLLER]:
                return (f"The drives work already, and {', '.join(movers)} has the joints. /trike/sit and then "
                        "/trike/arm give them back to the leg controller.")
            self.switch([*SHOWS, CONTROLLER], [])
            return "The drives work already."
        self.unless(asked)
        if state == State.PRIMARY_STATE_UNCONFIGURED:       # it was never there, or the cable was out
            self.bring(State.PRIMARY_STATE_INACTIVE, "inactive")
        self.switch(list(SHOWS), self.movers())
        self.unless(asked)
        try:
            self.bring(State.PRIMARY_STATE_ACTIVE, "active")
            self.unless(asked)
            self.switch([CONTROLLER], [])
        except Trouble:
            self.limp()         # an arming that fails must not leave the motors on
            raise
        return "The drives work. Every joint holds where it is."

    def limp(self) -> None:
        try:
            state = self.hardware()
            if state == State.PRIMARY_STATE_ACTIVE:
                self.bring(State.PRIMARY_STATE_INACTIVE, "inactive")
        except Trouble as problem:
            raise Trouble(f"THE MOTORS MAY STILL BE ON. Press the red button. ({problem})") from None
        if state not in (State.PRIMARY_STATE_ACTIVE, State.PRIMARY_STATE_INACTIVE):
            raise Trouble("there is no connection to the board, so nobody here knows what the motors do. The board "
                          "lets them go when it hears nothing. Press the red button to be sure")

    def sit(self, _) -> str:
        self.limp()                     # first the motors: a controller that does not want to end cannot keep them on
        try:
            self.switch([], self.movers())
        except Trouble as problem:
            self.get_logger().warning(f"The drives are limp, but {problem}")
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
        node.answers.shutdown(timeout_sec=1.0)
        node.asker.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
