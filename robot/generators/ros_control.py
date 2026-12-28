# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""ros2_ws/src/trike_description/urdf/control.xacro: what ros2_control may command and read, for the leg and the robot.

The joints are those of the profiles in robot.yaml, in the board's order. trike_hardware refuses any others.
"""

from __future__ import annotations

OUTPUT = "ros2_ws/src/trike_description/urdf/control.xacro"
TOP = """\
<?xml version="1.0"?>
<!-- Written by robot/generate.py from robot.yaml. Do not edit. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- One drive. A command that nobody gives (NaN) means: stay here, with the gains of `gains`. -->
  <xacro:macro name="drive" params="name">
    <joint name="${name}">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
      <command_interface name="kp"/>
      <command_interface name="kd"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
    </joint>
  </xacro:macro>
"""
IMU = """\
      <sensor name="imu">
        <state_interface name="orientation.x"/>
        <state_interface name="orientation.y"/>
        <state_interface name="orientation.z"/>
        <state_interface name="orientation.w"/>
        <state_interface name="angular_velocity.x"/>
        <state_interface name="angular_velocity.y"/>
        <state_interface name="angular_velocity.z"/>
        <state_interface name="linear_acceleration.x"/>
        <state_interface name="linear_acceleration.y"/>
        <state_interface name="linear_acceleration.z"/>
      </sensor>
"""


def system(profile: str, joints: list[str], imu: bool) -> str:
    """port: empty to look for the Teensy. gains: stand or walk, for joints that nobody gives a stiffness. fastest: how
    fast a joint's target may run, rad/s, 0 for any speed."""
    places = [*joints, *(f"case_{i}" for i in range(1, 5))]
    warm = "".join(f'        <state_interface name="{name}"/>\n' for name in places)
    return (f'\n  <xacro:macro name="{profile}_control" params="port gains fastest">\n'
            '    <ros2_control name="trike" type="system">\n'
            "      <hardware>\n"
            "        <plugin>trike_hardware/TrikeSystem</plugin>\n"
            f'        <param name="profile">{profile}</param>\n'
            '        <param name="port">${port}</param>\n'
            '        <param name="gains">${gains}</param>\n'
            '        <param name="fastest">${fastest}</param>\n'
            "      </hardware>\n"
            + "".join(f'      <xacro:drive name="{name}"/>\n' for name in joints) + (IMU if imu else "")
            + '      <sensor name="power">\n        <state_interface name="voltage"/>\n'
            '        <state_interface name="current"/>\n      </sensor>\n'
            f'      <sensor name="temperature">\n{warm}      </sensor>\n'
            "    </ros2_control>\n  </xacro:macro>\n")


def render(definition) -> str:
    out = TOP
    for profile in ("leg", "robot"):
        slots = definition["profiles"][profile]["slots"]
        joints = [j["name"] for j in (definition["joints"] if slots == "all_joints" else slots)]
        out += system(profile, joints, imu=profile == "robot")
    return out + "</robot>\n"
