# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""ros2_ws/src/trike_description/urdf/robot.urdf: the whole robot for RViz, for ROS programs and for simulators.

Places, axes and limits come from robot.yaml and expression.yaml, masses and shapes from bodies.yaml, all three through
the same program that writes the MuJoCo model. So the two models cannot drift apart. ros_leg_urdf.py uses it as well.

A joint's limits here are those for commands. A body with two joints gets a link without mass between them. What a body
only reserves room for has no mass and is left out.
"""

from __future__ import annotations

import math
from xml.sax.saxutils import quoteattr

import yaml

from generators.mujoco_model import LOOKS, ROOT, joints_of, num, places

OUTPUT = "ros2_ws/src/trike_description/urdf/robot.urdf"
HEAD = """\
<?xml version="1.0"?>
<!-- Written by robot/generate.py from robot.yaml, expression.yaml and bodies.yaml. Do not edit.
     {what} -->
<robot name="{name}">
"""
SMOOTH = "package://trike_description/meshes/"      # made from simulation/meshes.json when the package is built
# RViz has one lamp, behind the camera. In the colors of the simulation everything would be nearly black there.
COLORS = {name: [0.4 + 0.6 * float(v) for v in color.split()] for name, color in LOOKS.items()}
COLORS |= {"pad": [0.2, 0.2, 0.2], "pupil": [0.05, 0.05, 0.05], "wood": [0.85, 0.74, 0.55]}


def tag(element: str, inside: list[str] | None = None, **attributes) -> str:
    """One element, on one line."""
    words = [element]
    for key, value in attributes.items():
        if value is not None:
            text = value if isinstance(value, str) else num(*value) if isinstance(value, (list, tuple)) else num(value)
            words.append(f"{key}={quoteattr(text)}")
    return f"<{' '.join(words)}/>" if inside is None else f"<{' '.join(words)}>{''.join(inside)}</{element}>"


# --- directions -------------------------------------------------------------------------------------------------------

def angles(x: list[float], y: list[float]) -> list[float]:
    """Roll, pitch and yaw of a frame, given its x and y axes."""
    z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    pitch = math.atan2(-x[2], math.hypot(x[0], x[1]))
    if math.hypot(x[0], x[1]) < 1e-9:           # straight up or down: roll and yaw turn about the same line
        return [math.atan2(-z[1], y[1]), pitch, 0.0]
    return [math.atan2(y[2], z[2]), pitch, math.atan2(x[1], x[0])]


def along(start: list[float], end: list[float]) -> tuple[list[float], list[float], float]:
    """Middle, angles and length of something round whose axis runs from start to end."""
    way = [b - a for a, b in zip(start, end)]
    length = math.dist(start, end)
    tilt = [0.0, math.atan2(math.hypot(way[0], way[1]), way[2]), math.atan2(way[1], way[0])]
    return [(a + b) / 2 for a, b in zip(start, end)], tilt, length


# --- shapes -----------------------------------------------------------------------------------------------------------

def solids(s: dict) -> list[tuple[list[float], list[float], str]]:
    """What a shape of bodies.yaml is made of here: (place, angles, geometry). URDF has no capsule and no ellipsoid."""
    size = s.get("size", 0.0)
    size = list(size) if isinstance(size, (list, tuple)) else [size]
    at = s.get("at", [0.0, 0.0, 0.0])
    if s["type"] in ("capsule", "cylinder"):
        if "from" in s:
            middle, tilt, length = along(s["from"], s["to"])
        else:
            half = [size[1] * v for v in frame_z(s.get("axes"))]
            middle, tilt, length = along([a - h for a, h in zip(at, half)], [a + h for a, h in zip(at, half)])
        found = [(middle, tilt, tag("cylinder", radius=size[0], length=length))]
        if s["type"] == "capsule":
            ends = (s["from"], s["to"]) if "from" in s else ([a - h for a, h in zip(at, half)],
                                                             [a + h for a, h in zip(at, half)])
            found += [(list(end), [0.0] * 3, tag("sphere", radius=size[0])) for end in ends]
        return found
    axes = s.get("axes")
    tilt = angles(axes[:3], axes[3:]) if axes else [0.0] * 3
    if s["type"] == "box":
        return [(at, tilt, tag("box", size=[2 * v for v in size]))]
    if s["type"] == "sphere":
        return [(at, tilt, tag("sphere", radius=size[0]))]
    if s["type"] == "ellipsoid":
        return [(at, tilt, tag("mesh", filename=SMOOTH + "ball.stl", scale=size))]
    if s["type"] == "mesh":
        name = s["mesh"] + ("_mirrored" if s.get("mirrored") else "")
        return [(at, tilt, tag("mesh", filename=f"{SMOOTH}{name}.stl"))]
    raise ValueError(f"{s['name']}: this program does not know the shape {s['type']}")


def frame_z(axes: list[float] | None) -> list[float]:
    if not axes:
        return [0.0, 0.0, 1.0]
    x, y = axes[:3], axes[3:]
    return [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]


def looks(s: dict) -> list[str]:
    """The lines for one shape: how it looks, and what it can touch."""
    lines = []
    for at, tilt, geometry in solids(s):
        place = [tag("origin", xyz=at, rpy=tilt), tag("geometry", [geometry])]
        if "look" in s:
            lines.append(tag("visual", [*place, tag("material", name=s["look"])]))
        if s.get("contact"):
            lines.append(tag("collision", place))
    return lines


# --- links and joints -------------------------------------------------------------------------------------------------

def link(name: str, body: dict | None = None, extra: list[str] = ()) -> list[str]:
    if body is None and not extra:
        return [f"  {tag('link', name=name)}"]
    inside = []
    if body:
        xx, yy, zz, xy, xz, yz = body["inertia"]
        inside = [tag("inertial", [tag("origin", xyz=body["center"]), tag("mass", value=body["mass"]),
                                   tag("inertia", ixx=xx, iyy=yy, izz=zz, ixy=xy, ixz=xz, iyz=yz)])]
        # RViz paints a whole link in the color of its first shape. So what is special goes first.
        inside += [*extra, *(line for s in body["shapes"] for line in looks(s))]
    else:
        inside = extra
    return [f'  <link name="{name}">', *(f"    {line}" for line in inside), "  </link>"]


def fixed(name: str, parent: str, at: list[float], tilt: list[float] | None = None) -> list[str]:
    """A frame of its own on another link."""
    return [*link(name), f"  {tag('joint', [tag('parent', link=parent), tag('child', link=name),
                                             tag('origin', xyz=at, rpy=tilt)], name=name + '_mount', type='fixed')}"]


def moving(name: str, j: dict, parent: str, child: str, at: list[float], speeds: dict[str, float]) -> str:
    """speeds: rad/s for each kind of leg drive."""
    low, high = (math.radians(v) for v in j.get("command", j["range"]))
    if "drive" in j:
        effort, speed = j["torque"], speeds[j["drive"]]
    elif "stiffness" in j:                      # an ankle: only its spring moves it, up to this torque at the end
        effort, speed = j["stiffness"] * high, 20.0
    else:
        effort, speed = j["torque"], math.radians(j["speed"])
    more = [tag("dynamics", damping=j["damping"], friction=0.0)] if "damping" in j else []
    return "  " + tag("joint", [tag("parent", link=parent), tag("child", link=child), tag("origin", xyz=at),
                                tag("axis", xyz=j["axis"]),
                                tag("limit", lower=low, upper=high, effort=effort, velocity=speed), *more],
                      name=name, type="revolute")


def sole(leg: str, foot: dict) -> list[str]:
    """The round sole, which bodies.yaml leaves out because it belongs to robot.yaml."""
    half, low = foot["sole_straight"] / 2, -foot["sole_centre_below_ankle"]
    return looks({"name": f"{leg}_sole", "type": "capsule", "size": foot["sole_radius"], "from": [-half, 0.0, low],
                  "to": [half, 0.0, low], "look": "pad", "contact": "sole"})


def tree(definition, wanted) -> list[str]:
    """Links and joints of all bodies whose name is wanted, below `base_link`, the origin of the chassis."""
    robot = definition
    expression = yaml.safe_load((ROOT / "robot/expression.yaml").read_text(encoding="utf-8"))
    bodies = yaml.safe_load((ROOT / "robot/bodies.yaml").read_text(encoding="utf-8"))["bodies"]
    joints, at = joints_of(robot, expression), places(robot, expression, bodies)
    speeds = {kind: d["speed_limit_rpm"] * math.tau / 60.0 for kind, d in robot["drives"].items()}
    foot = robot["geometry"]["foot"]
    lines = [f"  {tag('material', [tag('color', rgba=[*color, 1])], name=n)}" for n, color in COLORS.items()]
    lines += link("base_link")
    for name, body in bodies.items():
        if not wanted(name) or not body["mass"]:
            continue
        leg = name[:2]
        lines += link(name, body, sole(leg, foot) if name.endswith("_foot") else [])
        parent, here = body["parent"], at[name]
        if parent is None:
            lines.append("  " + tag("joint", [tag("parent", link="base_link"), tag("child", link=name)],
                                    name=f"{name}_mount", type="fixed"))
        elif not wanted(parent):                # the leg on its stand: what carries it stands still
            parent = "base_link"
        for i, j in enumerate(body["joints"]):
            last = i == len(body["joints"]) - 1
            child = name if last else f"{j}_link"
            beside = [a - b for a, b in zip(joints[j]["at"], joints[body["joints"][0]]["at"])]
            if not last:
                lines += link(child)
            lines.append(moving(j, joints[j], parent, child, here if i == 0 else beside, speeds))
            if last and any(abs(v) > 1e-9 for v in beside):
                raise ValueError(f"{name}: its last joint does not sit where the body begins")
            parent = child
        if name.endswith("_foot"):              # where the sole touches a level floor when the foot is level
            down = foot["sole_centre_below_ankle"] + foot["sole_radius"]
            lines += fixed(f"{leg}_sole", name, [0.0, 0.0, -down])
        for p in body["points"]:
            if p["name"] == "imu":
                axes = p.get("axes")
                lines += fixed("imu_link", name, p["at"], angles(axes[:3], axes[3:]) if axes else None)
    return lines


def render(definition) -> str:
    what = "The whole robot. Its feet are at the height of `base_link` minus chassis.origin_height."
    return HEAD.format(what=what, name="triceratops") + "\n".join(tree(definition, lambda name: True)) + "\n</robot>\n"
