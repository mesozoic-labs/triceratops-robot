# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""`move` as a person types it, against the whole leg on the virtual board."""

import os
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from domain_coordinator import domain_id
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from std_srvs.srv import Trigger

FOLDER = tempfile.TemporaryDirectory(prefix="trike_move_")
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


class TestMove(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_move")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def arm(self):
        client = self.node.create_client(Trigger, "/trike/arm")
        self.assertTrue(client.wait_for_service(90.0))
        for _ in range(40):
            answer = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.node, answer, timeout_sec=40.0)
            if answer.result().success:
                return
            time.sleep(1.0)
        self.fail(answer.result().message)

    def start(self, *words):
        return subprocess.Popen(["ros2", "run", "trike_motion", "move", *words], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, start_new_session=True)

    def move(self, *words):
        program = self.start(*words)
        said = program.communicate(timeout=90)[0]
        print(f"move {' '.join(words)}: {program.returncode}\n{said}", flush=True)
        return program.returncode, said

    def test_1_says_that_nothing_works_yet(self):
        self.node.create_client(Trigger, "/trike/arm").wait_for_service(90.0)
        code, said = self.move("stand")
        self.assertEqual(code, 1)
        self.assertIn("/trike/arm", said)

    def test_2_moves(self):
        self.arm()
        for words in (["stand", "--seconds", "2"], ["squat", "--times", "1", "--period", "3"],
                      ["circle", "--turns", "2", "--period", "3"], ["sine", "pitch", "--turns", "2", "--period", "3"],
                      ["to", "0", "5", "10"], ["sit"]):
            code, said = self.move(*words)
            self.assertEqual(code, 0, said)
            self.assertIn("Done", said)

    def test_3_refuses(self):
        self.arm()
        code, said = self.move("to", "0", "0", "170")
        self.assertEqual(code, 1)
        self.assertIn("rl_flexion", said)

    def test_4_can_be_ended(self):
        self.arm()
        self.assertEqual(self.move("stand")[0], 0)
        program = self.start("squat", "--times", "10")
        self.assertIn("Ctrl-C", program.stdout.readline())
        time.sleep(2.0)
        os.killpg(program.pid, signal.SIGINT)
        self.assertIn("holds where it is", program.communicate(timeout=20)[0])
        code, said = self.move("stand")             # and it works on
        self.assertEqual(code, 0, said)

    def test_5_one_motion_at_a_time(self):
        """A second one would pull the leg out of the first."""
        self.arm()
        self.assertEqual(self.move("stand")[0], 0)
        first = self.start("squat", "--times", "2")
        self.assertIn("Ctrl-C", first.stdout.readline())
        time.sleep(1.5)
        code, said = self.move("stand")
        self.assertEqual(code, 1)
        self.assertIn("another motion runs", said)
        self.assertIn("Done", first.communicate(timeout=60)[0])         # and the first one has not noticed it
