# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Shows the robot, or one leg, in RViz, with a slider for each joint. Nothing real moves.

ros2 launch trike_description show.launch.py model:=robot
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package, model = FindPackageShare("trike_description"), LaunchConfiguration("model")
    text = Command(["xacro ", PathJoinSubstitution([package, "urdf", [model, ".xacro"]])])
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="robot", choices=["robot", "leg"]),
        DeclareLaunchArgument("rviz", default_value="true", description="false: without the picture"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(text, value_type=str)}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution([package, "rviz",
                                                                                       [model, ".rviz"]])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
