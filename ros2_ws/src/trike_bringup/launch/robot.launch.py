"""Starts everything for one leg on its stand, or for the whole robot.

    ros2 launch trike_bringup robot.launch.py profile:=leg virtual:=true      try it without any hardware
    ros2 launch trike_bringup robot.launch.py profile:=leg                    the leg on its stand, over USB

The drives stay limp until somebody calls /trike/arm.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

VIRTUAL_PORT = "/tmp/trike_board"


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    profile, virtual = value("profile"), value("virtual").lower() == "true"
    port = value("port") or (VIRTUAL_PORT if virtual else "")
    if virtual and Path(port).exists():
        raise RuntimeError(f"A virtual board already runs at {port}. End it first: type quit where it runs.")
    ours = FindPackageShare("trike_bringup").perform(context)
    description = FindPackageShare("trike_description").perform(context)
    import xacro
    model = xacro.process_file(f"{description}/urdf/{profile}.xacro",
                               mappings={"port": port, "gains": value("gains")}).toxml()
    controllers = ["joint_state_broadcaster", *(["imu_broadcaster"] if profile == "robot" else []), "leg_controller"]
    here = {"output": "screen"}
    # Loads the controllers and ends. The operator then switches them on, some at once and some with the drives.
    loader = Node(package="controller_manager", executable="spawner", arguments=[*controllers, "--inactive"], **here)
    operator = Node(package="trike_bringup", executable="operator", **here)
    actions = []
    if virtual:
        program = FindPackagePrefix("trike_hardware").perform(context) + "/lib/trike_hardware/virtual_board"
        actions.append(ExecuteProcess(cmd=[program, "--profile", profile, "--port", port, "--calibrated",
                                           *value("virtual_options").split()], name="virtual_board", **here))
    return actions + [
        Node(package="controller_manager", executable="ros2_control_node", parameters=[f"{ours}/config/{profile}.yaml"],
             remappings=[("~/robot_description", "/robot_description")], **here),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": model}], **here),
        loader,
        RegisterEventHandler(OnProcessExit(target_action=loader, on_exit=[operator])),
        Node(package="rviz2", executable="rviz2", arguments=["-d", f"{description}/rviz/{profile}.rviz"],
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
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"], description="show it in RViz"),
        DeclareLaunchArgument("virtual_options", default_value="",
                              description="more options for the virtual board, such as '--start-by-hand'"),
        OpaqueFunction(function=start),
    ])
