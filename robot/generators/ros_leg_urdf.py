# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""ros2_ws/src/trike_description/urdf/leg.urdf: the left hind leg alone, on a stand, as the profile `leg` moves it.

`base_link` is the chassis origin here as well. So the leg stands in RViz where it will be in the robot, and a program
for the leg finds the same frames as in the robot. The stand is only drawn, much simpler than the one in cad/stand.
"""

from __future__ import annotations

from generators.ros_robot_urdf import HEAD, link, looks, tag, tree

OUTPUT = "ros2_ws/src/trike_description/urdf/leg.urdf"


def stand(definition, leg: str) -> list[str]:
    """A plate on the floor, a post behind the hip and an arm to it."""
    robot = definition
    hip, side, floor = robot["legs"][leg]["hip"], robot["legs"][leg]["side"], -robot["chassis"]["origin_height"]
    back, inside = hip[0] - 0.16, hip[1] - side * 0.10
    shapes = [{"type": "box", "size": [0.22, 0.20, 0.009], "at": [hip[0] + 0.03, hip[1], floor - 0.009]},
              {"type": "box", "size": [0.02, 0.02, (0.12 - floor) / 2], "at": [back, inside, (0.12 + floor) / 2]},
              {"type": "box", "size": [0.09, 0.02, 0.02], "at": [hip[0] - 0.07, inside, hip[2] + 0.02]}]
    lines = [line for s in shapes for line in looks({"name": "stand", "look": "wood", **s})]
    return [*link("stand", None, lines), "  " + tag("joint", [tag("parent", link="base_link"),
                                                            tag("child", link="stand")], name="stand_mount",
                                                  type="fixed")]


def render(definition) -> str:
    leg = "rl"
    lines = tree(definition, lambda name: name.startswith(f"{leg}_")) + stand(definition, leg)
    what = "The left hind leg on a stand."
    return HEAD.format(what=what, name="triceratops_leg") + "\n".join(lines) + "\n</robot>\n"
