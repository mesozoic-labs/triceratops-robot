"""Starts everything for one leg on its stand, or for the whole robot.

    ros2 launch trike_bringup robot.launch.py profile:=leg virtual:=true      try it without any hardware
    ros2 launch trike_bringup robot.launch.py profile:=leg                    the leg on its stand, over USB

The drives stay limp until somebody calls /trike/arm. Ctrl-C ends everything, and the leg sits down.
"""

import fcntl
import os
import tempfile
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

VIRTUAL_PORT = "/tmp/trike_board"
LOCKS = []          # open files. The lock of each one ends with this process


def only_one() -> None:
    """Two of these would both answer to /trike/arm, one for the leg and one for nothing."""
    domain = os.environ.get("ROS_DOMAIN_ID") or "0"
    path = Path(tempfile.gettempdir()) / f"trike_launch_{os.getuid()}_{domain}"
    LOCKS.append(path.open("a", encoding="utf-8"))
    try:
        fcntl.flock(LOCKS[-1], fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        raise RuntimeError("This launch already runs on this computer, in another terminal. End it there with Ctrl-C "
                           "first.") from None


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    only_one()
    profile, virtual = value("profile"), value("virtual").lower() == "true"
    port = value("port") or (VIRTUAL_PORT if virtual else "")
    if virtual and Path(port).exists():
        raise RuntimeError(f"A virtual board already runs at {port}. End it first: type quit where it runs.")
    ours = FindPackageShare("trike_bringup").perform(context)
    description = FindPackageShare("trike_description").perform(context)
    import xacro
    model = xacro.process_file(f"{description}/urdf/{profile}.xacro",
                               mappings={"port": port, "gains": value("gains"), "fastest": value("fastest")}).toxml()
    controllers = ["joint_state_broadcaster", *(["imu_broadcaster"] if profile == "robot" else []), "leg_controller"]
    # Whatever ends this launch, also `kill`, ends its programs with it. None may stay behind and keep the leg at work.
    here = {"output": "screen", "prefix": "setpriv --pdeathsig INT"}

    def node(package, executable, **more):
        return Node(package=package, executable=executable, exec_name=executable, **here | more)

    # Loads the controllers and ends. The operator then switches them on, some at once and some with the drives.
    loader = node("controller_manager", "spawner", arguments=[*controllers, "--inactive"])
    # Somebody who practices on a computer in the same network calls the same services. They must not reach this leg.
    actions = [] if value("network").lower() == "true" else [
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
        SetEnvironmentVariable("ROS_STATIC_PEERS", "")]
    if virtual:
        program = FindPackagePrefix("trike_hardware").perform(context) + "/lib/trike_hardware/virtual_board"
        actions.append(ExecuteProcess(cmd=[program, "--profile", profile, "--port", port, "--calibrated",
                                           *value("virtual_options").split()], name="virtual_board", **here))
    return actions + [
        node("controller_manager", "ros2_control_node", parameters=[f"{ours}/config/{profile}.yaml"],
             remappings=[("~/robot_description", "/robot_description")]),
        node("robot_state_publisher", "robot_state_publisher", parameters=[{"robot_description": model}]),
        loader,
        RegisterEventHandler(OnProcessExit(target_action=loader, on_exit=[node("trike_bringup", "operator")])),
        node("rviz2", "rviz2", arguments=["-d", f"{description}/rviz/{profile}.rviz"],
             condition=IfCondition(LaunchConfiguration("rviz")), output="log"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="leg", choices=["leg", "robot"],
                              description="which drives are there"),
        DeclareLaunchArgument("virtual", default_value="false", choices=["true", "false"],
                              description="true: a virtual board instead of the Teensy"),
        DeclareLaunchArgument("port", default_value="", description="serial port, if it is not found by itself"),
        DeclareLaunchArgument("gains", default_value="stand", choices=["stand", "walk"],
                              description="how stiff a joint holds, if nobody says anything else"),
        DeclareLaunchArgument("fastest", default_value="1.5",
                              description="rad/s: no joint's target runs faster, whoever commands it. 0: any speed "
                                          "that the board allows, for a policy that has proven itself"),
        DeclareLaunchArgument("network", default_value="false", choices=["true", "false"],
                              description="true: other computers in the network may see and move the robot"),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"], description="show it in RViz"),
        DeclareLaunchArgument("virtual_options", default_value="",
                              description="more options for the virtual board, such as '--start-by-hand'"),
        OpaqueFunction(function=start),
    ])
