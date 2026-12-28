# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The whole leg on the virtual board, started like a person starts it: arm, follow, stop in the middle of a motion,
lose a drive, pull the cable. The tests run in the order of their numbers, in one started system."""

import math
import os
import subprocess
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
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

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

    def ask(self, name):
        client = self.node.create_client(Trigger, f"/trike/{name}")
        self.assertTrue(client.wait_for_service(30.0), f"nobody offers /trike/{name}")
        return client.call_async(Trigger.Request())

    def call(self, name):
        answer = self.ask(name)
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

    def board_says(self, key):
        values = self.health["board"].values if "board" in self.health else []
        return {v.key: v.value for v in values}.get(key, "")

    def state(self):
        return self.board_says("state")

    def state_now(self):
        self.health.clear()
        self.until(lambda: self.state(), 10.0, "news of the board")
        return self.state()

    def fastest(self, seconds):
        """rad/s that any joint reaches from now on, and how far they get."""
        self.states.clear()
        time.sleep(seconds)
        states = list(self.states)
        speed = max(abs(v) for s in states for v in s.velocity)
        way = max(abs(a - b) for s in states for a, b in zip(s.position, states[0].position))
        return speed, way

    def ros2(self, *words):
        done = subprocess.run(["ros2", *words], capture_output=True, text=True, timeout=60, check=False)
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)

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
        # Nobody plugs a motor in before the voltmeter is dark. One that wakes up in the last moment of the 48 V cannot
        # confirm any more that it has let go, and the board would call that dangerous.
        self.until(lambda: float(self.board_says("48 V bus (V)") or 48.0) < 5.0, 10.0, "the end of the 48 V")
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

    def test_6_sit_has_the_last_word(self):
        """Somebody says sit while the drives still start, and while the joints hold for the first seconds."""
        for later in (0.02, 0.1, 0.4, 3.0):
            self.call("sit")
            time.sleep(10.5)                                        # so long after a sit nobody arms
            arm = self.ask("arm")
            time.sleep(later)
            answer = self.call("sit")
            self.assertTrue(answer.success, answer.message)
            self.until(arm.done, 20.0, "an answer of /trike/arm")
            time.sleep(0.5)                                         # nothing may start the drives later
            self.assertEqual(self.state_now(), "OFF", f"sit {later} s after arm")

    def test_6b_an_arm_that_comes_late(self):
        """Typed before the sit, in another terminal. But `ros2` needs a second or more to start."""
        self.arm()
        self.assertTrue(self.call("sit").success)
        for later in (0.0, 1.5, 7.0):
            time.sleep(later)
            refused = self.call("arm")
            self.assertFalse(refused.success)
            self.assertIn("call /trike/arm again", refused.message)
        self.assertEqual(self.state_now(), "OFF")
        self.arm()                                                  # a little later it works, as the answer says

    def test_7_nobody_gets_the_joints_back_after_a_sit(self):
        """Another controller was at work, with a command far from where the leg hangs now."""
        file = Path(FOLDER.name) / "other.yaml"
        file.write_text(f"""other_controller:
  ros__parameters:
    type: joint_trajectory_controller/JointTrajectoryController
    joints: [{", ".join(JOINTS)}]
    command_interfaces: [position, velocity]
    state_interfaces: [position, velocity]
""", encoding="utf-8")
        self.ros2("run", "controller_manager", "spawner", "other_controller", "--inactive", "-p", str(file))
        for by_hand in (False, True):
            self.arm()
            self.move([0.0, 0.0, 0.0])
            self.ros2("control", "switch_controllers", "--deactivate", "leg_controller", "--activate",
                      "other_controller")
            if by_hand:     # nobody asks the operator
                self.ros2("control", "set_hardware_component_state", "trike", "inactive")
                time.sleep(2.0)
                hangs = self.angles()
                self.ros2("control", "set_hardware_component_state", "trike", "active")
            else:
                self.assertTrue(self.call("sit").success)
                time.sleep(2.0)
                hangs = self.angles()
                self.assertGreater(max(map(abs, hangs)), 0.2, "the leg has fallen, so the old command is far away")
                self.arm()
            speed, _ = self.fastest(2.0)
            self.assertLess(speed, 0.5)
            self.assertLess(max(abs(a - b) for a, b in zip(hangs, self.angles())), 0.1)
            self.call("sit")

    def test_8_a_program_still_sends(self):
        """It would pull the leg away as soon as the drives work."""
        self.arm()
        self.call("sit")
        time.sleep(10.5)
        sender = self.node.create_publisher(JointTrajectory, "/leg_controller/joint_trajectory", 1)
        goal = JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
            positions=[0.0, 0.4, 0.6], time_from_start=Duration(nanosec=500_000_000))])
        action = FollowJointTrajectory.Goal(trajectory=goal)
        for pause, send in ((0.1, lambda: sender.publish(goal)), (4.0, lambda: sender.publish(goal)),
                            (0.5, lambda: self.follow.send_goal_async(action)),
                            (4.0, lambda: self.follow.send_goal_async(action))):
            timer = self.node.create_timer(pause, send)
            hangs = self.angles()
            self.states.clear()
            refused = self.call("arm")
            self.assertFalse(refused.success)
            self.assertIn("still sends", refused.message)
            self.assertIn("test_leg", refused.message)
            way = max(abs(a - s.position[s.name.index(j)]) for s in list(self.states) for j, a in zip(JOINTS, hangs))
            self.assertLess(way, 0.05, "the leg has not moved")
            self.node.destroy_timer(timer)
            self.assertEqual(self.state_now(), "OFF")
        self.arm()
        self.move([0.0, 0.0, 0.0])

    def test_9_no_joint_runs_away(self):
        """A goal with next to no time for the way: 4 rad/s."""
        self.arm()
        self.move([0.0, 0.0, 0.0])
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=[0.0, -0.2, 0.2],
                                                       time_from_start=Duration(nanosec=50_000_000))]
        self.follow.send_goal_async(goal)
        speed, way = self.fastest(2.0)
        self.assertLess(speed, 2.5)                                 # the target runs with 1.5 rad/s at most
        self.assertGreater(way, 0.15)

    def test_a_sits_down(self):
        self.arm()
        answer = self.call("sit")
        self.assertTrue(answer.success, answer.message)
        self.until(lambda: self.state() == "OFF", 5.0, "the board in OFF")
        self.assertTrue(all(math.isfinite(a) for a in self.angles()))


@launch_testing.post_shutdown_test()
class TestEnd(unittest.TestCase):
    def test_everybody_ended_well(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
