"""The whole leg on the virtual board, started like a person starts it: arm, follow, stop in the middle of a motion,
lose a drive, pull the cable. The tests run in the order of their numbers, in one started system."""

import math
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path

import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from domain_coordinator import domain_id
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["rl_roll", "rl_pitch", "rl_flexion"]
FOLDER = tempfile.TemporaryDirectory(prefix="trike_leg_")
PORT = Path(FOLDER.name) / "board"
DOMAIN = domain_id()                                        # nobody else on this computer hears us
os.environ["ROS_DOMAIN_ID"] = str(DOMAIN.__enter__())


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    everything = PathJoinSubstitution([FindPackageShare("trike_bringup"), "launch", "robot.launch.py"])
    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", os.environ["ROS_DOMAIN_ID"]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(everything), launch_arguments={
            "profile": "leg", "virtual": "true", "rviz": "false", "port": str(PORT)}.items()),
        launch_testing.actions.ReadyToTest()])


class TestLeg(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_leg")
        cls.states, cls.health = [], {}
        cls.node.create_subscription(JointState, "/joint_states", cls.states.append, 10)
        cls.node.create_subscription(DiagnosticArray, "/diagnostics", cls.hear, 10)
        cls.follow = ActionClient(cls.node, FollowJointTrajectory, "/leg_controller/follow_joint_trajectory")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def hear(cls, message):
        for status in message.status:
            cls.health[status.name.split(": ")[-1]] = status

    # --- what a person does -------------------------------------------------------------------------------------------

    def until(self, done, seconds, what):
        end = time.monotonic() + seconds
        while not done():
            self.assertLess(time.monotonic(), end, f"after {seconds} s still not: {what}")
            time.sleep(0.02)

    def call(self, name):
        client = self.node.create_client(Trigger, f"/trike/{name}")
        self.assertTrue(client.wait_for_service(30.0), f"nobody offers /trike/{name}")
        answer = client.call_async(Trigger.Request())
        self.until(answer.done, 40.0, f"an answer of /trike/{name}")
        print(f"/trike/{name}: {answer.result().success}, {answer.result().message}", flush=True)
        return answer.result()

    def arm(self):
        """START presses itself on the virtual board. It takes a moment until the drives have answered."""
        end = time.monotonic() + 40.0
        while not (answer := self.call("arm")).success and time.monotonic() < end:
            time.sleep(1.0)
        self.assertTrue(answer.success, answer.message)

    def board(self, command):
        Path(f"{PORT}.control").write_text(command + "\n", encoding="utf-8")

    def angles(self):
        self.states.clear()
        self.until(lambda: self.states, 5.0, "a joint state")
        state = self.states[-1]
        return [state.position[state.name.index(j)] for j in JOINTS]

    def send(self, goal, seconds):
        trajectory = FollowJointTrajectory.Goal()
        trajectory.trajectory.joint_names = JOINTS
        trajectory.trajectory.points = [JointTrajectoryPoint(positions=goal, velocities=[0.0] * 3,
                                                             time_from_start=Duration(sec=seconds))]
        self.assertTrue(self.follow.wait_for_server(10.0))
        handle = self.follow.send_goal_async(trajectory)
        self.until(handle.done, 5.0, "an answer to the motion")
        return handle.result()

    def move(self, goal, seconds=2):
        handle = self.send(goal, seconds)
        self.assertTrue(handle.accepted)
        result = handle.get_result_async()
        self.until(result.done, seconds + 20.0, "the end of the motion")
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED, result.result().result.error_string)

    def state(self):
        values = self.health["board"].values if "board" in self.health else []
        return {v.key: v.value for v in values}.get("state", "")

    # --- the story ----------------------------------------------------------------------------------------------------

    def test_1_does_nothing_by_itself(self):
        self.until(lambda: self.states, 90.0, "a joint state")
        before = self.angles()
        time.sleep(1.0)
        self.assertLess(max(abs(a - b) for a, b in zip(before, self.angles())), 0.02)
        self.until(lambda: self.state() == "OFF", 20.0, "the board in OFF, with the drives limp")

    def test_2_follows(self):
        self.arm()
        for goal in ([0.0, 0.0, 0.0], [0.1, -0.2, 0.3], [0.0, 0.0, 0.0]):
            self.move(goal)
            for name, now, wanted in zip(JOINTS, self.angles(), goal):
                self.assertAlmostEqual(now, wanted, delta=0.05, msg=name)

    def test_3_stop_in_the_middle_of_a_motion(self):
        self.arm()
        self.move([0.0, 0.0, 0.0])
        handle = self.send([0.0, 0.3, 0.3], 4)
        result = handle.get_result_async()
        time.sleep(1.5)
        self.board("stop")
        self.until(result.done, 5.0, "the end of the motion")
        self.assertNotEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        self.until(lambda: self.state() == "FAULT", 10.0, "FAULT")
        self.until(lambda: self.health["board"].level == DiagnosticStatus.ERROR, 5.0, "the diagnostics say so")

        self.assertIn("STOP", self.call("why").message)      # without trying to arm first
        refused = self.call("arm")
        self.assertFalse(refused.success)
        self.assertIn("STOP", refused.message)
        self.board("release")
        self.assertFalse(self.call("arm").success, "turning the button back is not enough")
        self.assertTrue(self.call("clear").success)
        self.arm()
        self.move([0.0, 0.1, 0.0])

    def test_4_a_drive_falls_out(self):
        self.arm()
        self.board("unplug 8")
        self.until(lambda: self.state() == "FAULT", 10.0, "FAULT")
        refused = self.call("arm")
        self.assertFalse(refused.success)
        self.assertIn("DRIVE_LOST", refused.message)
        self.board("plug 8")
        self.assertTrue(self.call("clear").success)
        self.arm()
        self.move([0.0, 0.0, 0.0])

    def test_5_the_cable_is_pulled(self):
        self.arm()
        self.board("usb out")
        self.until(lambda: self.health["board"].level == DiagnosticStatus.ERROR, 10.0, "the diagnostics say so")
        self.assertFalse(self.call("arm").success)
        self.board("usb in")
        time.sleep(1.0)
        # The board stopped because nobody spoke to it. A person has to say that this is known.
        end = time.monotonic() + 60.0
        while not self.call("arm").success and time.monotonic() < end:
            self.call("clear")
            time.sleep(1.0)
        self.move([0.0, 0.0, 0.0])

    def test_6_sits_down(self):
        self.arm()
        answer = self.call("sit")
        self.assertTrue(answer.success, answer.message)
        self.until(lambda: self.state() == "OFF", 5.0, "the board in OFF")
        self.assertTrue(all(math.isfinite(a) for a in self.angles()))


@launch_testing.post_shutdown_test()
class TestEnd(unittest.TestCase):
    def test_everybody_ended_well(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
