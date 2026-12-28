# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""simulation/triceratops60.xml: the robot as a MuJoCo model, for looking at it and for training it.

Where the numbers come from:
  robot.yaml               legs: places, axes, limits, stops, torques, gains, ankle and sole
  expression.yaml          head and tail: places, axes, limits, springs, friction, clutches, speeds, the mass reserve
  bodies.yaml              what each body weighs, looks like and can touch, and which joint carries it
  simulation/meshes.json   outlines for the eye, and those of head and tail that can touch something
What none of them knows stands below as a named constant. simulation/tests/test_december.py shows that this program
turns the numbers of the December model back into that model.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from xml.sax.saxutils import quoteattr

import yaml

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = "simulation/triceratops60.xml"

# --- not measured yet -------------------------------------------------------------------------------------------------
# Taken over from the training model until the motor rig has measured real drives. They change together, in the second
# bundle for the main repository, with the torque per ampere, the delay and the torque that a drive can hold for long.
ROTOR = {"X4": 0.03888, "X6": 0.0253936}                    # kg·m²: the spinning rotor as the joint feels it
DRIVE_FRICTION = 0.6                                        # N·m
JOINT_DAMPING = {"roll": 0.14, "pitch": 0.14, "flexion": 0.20}      # N·m·s/rad
ANKLE_INERTIA = 0.0002                                      # kg·m², only to keep the simulation calm

# How much of a swing the rubber of a leg's end stops swallows. A guess: urethane swallows little.
STOP_DAMPING_RATIO = 0.2

# Servos of head and tail: stiffness (N·m/rad), damping by the servo (N·m·s/rad), damping and inertia of the joint.
# Values of the training model, close to what the maker's settings give. neck_roll moves like neck_yaw, a brow like a
# lid.
SERVOS = {
    "neck_pitch": (8, 0.3, 0.04, 0.0002),
    "neck_yaw": (6, 0.2, 0.04, 0.0002),
    "tail_yaw": (5, 0.15, 0.04, 0.0002),
    "tail_pitch": (8, 0.2, 0.04, 0.0002),
    "jaw": (3, 0.08, 0.01, 0.0003),
    "left_lid": (0.2, 0.004, 0.001, 0.00002),
    "right_lid": (0.2, 0.004, 0.001, 0.00002),
    "neck_roll": (6, 0.2, 0.04, 0.0002),
    "left_brow": (0.2, 0.004, 0.001, 0.00002),
    "right_brow": (0.2, 0.004, 0.001, 0.00002),
}
# The lids are the only joints of the head without a slip clutch in expression.yaml. Their servo, an XL330-M077 with
# 0.215 N·m at 1.47 A, is limited to 0.6 A (parts.lid_servos.basis there).
LID_TORQUE = 0.215 * 0.6 / 1.47


# --- the rest of the training model's text ----------------------------------------------------------------------------
HEAD = """\
  <compiler angle="degree" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast" solver="Newton" iterations="80" gravity="0 0 -9.81"
          cone="elliptic" impratio="{impratio}"/>
  <statistic center="0 0 0.272" extent="0.88" meansize="0.056"/>
  <visual>
    <global azimuth="128" elevation="-16" offwidth="1600" offheight="1000"/>
    <rgba rangefinder="0 0 0 0" frustum="0 0 0 0" fog=".31 .37 .40 1" haze=".31 .37 .40 1"/>
    <headlight ambient=".32 .32 .32" diffuse=".62 .62 .62" specular=".16 .16 .16"/>
    <map znear=".015" zfar="80"/>
  </visual>
"""
LOOKS = {
    "rail": ".28 .39 .4", "bracket": ".17 .25 .28", "rotor": ".20 .23 .24", "cap": ".57 .61 .62",
    "carbon": ".15 .31 .30", "skin": ".35 .50 .36", "crest": ".48 .64 .45", "horn": ".85 .78 .59",
    "pad": ".105 .115 .11", "compute": ".16 .32 .47",
    "power": ".72 .39 .17", "sensor": ".12 .17 .22", "lens": ".16 .61 .69", "harness": ".46 .20 .15",
    "iris": ".93 .52 .10", "pupil": ".012 .010 .010", "lid": ".47 .50 .33", "socket": ".29 .33 .23",
    "brow": ".17 .19 .115",
}
# What touches what: a class meets every class whose bit is in its second number. Leg shapes meet each other, the trunk
# and the shell of head and tail. Shapes on trunk and head never meet their own kind.
DEFAULTS = """\
  <default>
    <geom contype="0" conaffinity="0" group="1" mass="0" solref=".008 1" solimp=".93 .99 .002" friction=".8 .012 .001"/>
    <joint limited="true" damping=".14" armature=".002"/>
    <default class="chassis_collision"><geom contype="2" conaffinity="61" group="3"/></default>
    <default class="distal_collision"><geom contype="16" conaffinity="63"/></default>
    <default class="upper_collision"><geom contype="32" conaffinity="63"/></default>
    <default class="shell_collision"><geom contype="4" conaffinity="59"/></default>
    <default class="sole">
      <geom contype="8" conaffinity="63" condim="4" friction=".85 .018 .001" solref=".006 1"/>
    </default>
  </default>
"""
WORLD = """\
    <light pos="1 -2 3" dir="-.3 .6 -1" diffuse=".8 .8 .76" directional="true"/>
    <light pos="-1 1 1.8" dir=".2 -.2 -1" diffuse=".45 .51 .60" castshadow="false" directional="true"/>
    <geom name="floor" type="plane" size="0 0 .05" material="floor_mat" contype="1" conaffinity="62" group="0"
          friction="0.85 .012 .001"/>
    <camera name="overview" mode="fixed" fovy="23" pos="1.2 -1.68 0.8" xyaxes=".814 .581 0 -.136 .190 .972"/>
    <camera name="side" mode="fixed" fovy="25" pos="0 -1.696 0.392" xyaxes="1 0 0 0 .04 .9992"/>
"""


# --- small helpers ----------------------------------------------------------------------------------------------------

def num(*values: float) -> str:
    """Ten digits are far finer than anything here is known, and no two computers print them differently."""
    return " ".join(f"{v:.10g}" if v else "0" for v in values)


def tag(element: str, end: str = "/", /, **attributes) -> str:
    """<element name="value" .../>. Attributes that are None are left out, class_ is written class."""
    words = [element]
    for key, value in attributes.items():
        if value is None:
            continue
        text = value if isinstance(value, str) else num(*value) if isinstance(value, (list, tuple)) else num(value)
        words.append(f"{key.rstrip('_')}={quoteattr(text)}")
    return f"<{' '.join(words)}{end}>"


# --- joints -----------------------------------------------------------------------------------------------------------

def joints_of(robot: dict, expression: dict) -> dict[str, dict]:
    """Every joint by name: its point in the chassis frame in meters, axis, stops, limit for commands, torque.

    Angles in degrees. Between `range` and `hard` the rubber of a leg's stop gives way.
    """
    found: dict[str, dict] = {}
    torque = {"left_lid": LID_TORQUE, "right_lid": LID_TORQUE, **expression["ports"]["clutch"]}
    for name, j in expression["joints"].items():
        if name in SERVOS:
            found[name] = {"at": [v / 1000 for v in j["at"]], "axis": j["axis"], "range": j["stop_deg"],
                           "command": j["range_deg"], "torque": torque[name], "speed": j.get("speed")}
    foot = robot["geometry"]["foot"]
    for leg, part in robot["legs"].items():
        g, side = robot["geometry"][part["end"]], part["side"]
        hip = part["hip"]
        pitch = [hip[0], hip[1] + side * robot["geometry"]["leg_plane_offset"], hip[2]]
        knee = [pitch[0] + g["knee"][0], pitch[1], pitch[2] + g["knee"][1]]
        points = {"roll": hip, "pitch": pitch, "flexion": knee,
                  "ankle": [knee[0] + g["ankle"][0], pitch[1], knee[2] + g["ankle"][1]]}
        for j in robot["joints"]:
            if j["leg"] == leg:
                found[j["name"]] = {
                    "at": points[j["kind"]], "axis": j["axis"], "range": j["stop_deg"], "command": j["soft_deg"],
                    "torque": j["torque_limit"], "drive": j["drive"], "kind": j["kind"], "hard": j.get("hard_deg")}
        found[f"{leg}_ankle"] = {"at": points["ankle"], "axis": [0, 1, 0], "range": foot["ankle_range_deg"],
                                 "stiffness": foot["ankle_stiffness"], "damping": foot["ankle_damping"]}
    return found


def places(robot: dict, expression: dict, tree: dict[str, dict]) -> dict[str, list[float]]:
    """Where each body starts, from the start of the body that carries it. tree: `bodies` of bodies.yaml."""
    joints = joints_of(robot, expression)
    start: dict[str, list[float]] = {}
    for name, body in tree.items():
        if body["joints"]:
            start[name] = joints[body["joints"][0]]["at"]
        elif name.startswith("reserve_"):
            start[name] = [v / 1000 for v in expression["mass"]["places"][name[8:]]["at"]]
        else:
            start[name] = [0.0, 0.0, 0.0]
    out = {}
    for name, body in tree.items():
        above = start[body["parent"]] if body["parent"] else [0.0, 0.0, -robot["chassis"]["origin_height"]]
        out[name] = [round(a - b, 10) for a, b in zip(start[name], above)]
    return out


# --- the text ---------------------------------------------------------------------------------------------------------

def shape(s: dict) -> str:
    """One geom. Something without a look is there for contacts only."""
    kind = {k: s.get(k) for k in ("name", "type", "mesh", "size")}
    if s.get("mirrored"):
        kind["mesh"] = f"{s['mesh']}_mirrored"
    ends = [*s["from"], *s["to"]] if "from" in s else None
    seen = {"material": s["look"]} if "look" in s else {"rgba": [0, 0, 0, 0], "group": 3}
    if "look" in s and "rgba" in s:
        seen["rgba"] = s["rgba"]
    touches = {"chassis": "chassis_collision", "distal": "distal_collision", "upper": "upper_collision",
               "shell": "shell_collision", "sole": "sole", None: None}[s.get("contact")]
    return tag("geom", **kind, pos=s.get("at"), fromto=ends, xyaxes=s.get("axes"), class_=touches, **seen)


def point(p: dict) -> str:
    if "fovy" in p:
        return tag("camera", name=p["name"], pos=p["at"], xyaxes=p["axes"], fovy=p["fovy"])
    return tag("site", name=p["name"], pos=p["at"], xyaxes=p.get("axes"), size=0.0024, rgba=[0, 0.7, 0.8, 0])


def sole(leg: str, foot: dict, rubber: dict) -> list[str]:
    """The round sole, and the box around it that catches the whole force of the floor, like the load cell."""
    half, r, low = foot["sole_straight"] / 2, foot["sole_radius"], -foot["sole_centre_below_ankle"]
    around = 0.0004
    return [tag("geom", name=f"{leg}_sole", type="capsule", size=r, fromto=[-half, 0, low, half, 0, low],
                class_="sole", material="pad", solref=rubber.get("solref"), solimp=rubber.get("solimp")),
            tag("site", name=f"{leg}_load_cell", type="box", pos=[0, 0, low],
                size=[half + r + around, r + around, r + around], rgba=[0, 0.7, 0.8, 0]),
            tag("site", name=f"{leg}_toe", pos=[half + r, 0, low - r], size=0.0024, rgba=[0, 0.7, 0.8, 0])]


# Which way a balance spring turns its joint: against the weight. It is so soft that its torque hardly changes.
SPRING_LIFTS = {"neck_pitch": -1, "jaw": -1, "tail_pitch": 1}


def joint(name: str, j: dict, start: list[float], balance: dict, bodies: dict) -> str:
    """start: where the body begins that the joint moves. A second joint of the same body may sit elsewhere."""
    if "drive" in j:                                                        # a leg drive
        more = {"damping": JOINT_DAMPING[j["kind"]], "armature": ROTOR[j["drive"]], "frictionloss": DRIVE_FRICTION,
                **(stop(j, bodies["ease"][name], bodies["rubber"][j["kind"]]) if "ease" in bodies else {})}
    elif "stiffness" in j:                                                  # an ankle
        more = {"damping": j["damping"], "armature": ANKLE_INERTIA, "stiffness": j["stiffness"]}
    else:                                                                   # a servo of head or tail
        _, _, damping, armature = SERVOS[name]
        hold = balance.get(name, {})
        hold = hold.get("today", hold)
        more = {"damping": damping, "armature": armature, "frictionloss": hold.get("friction")}
        if "spring" in hold:
            # MuJoCo has no spring that pulls harder the more it gives way. There a constant pull is close enough:
            # simulation/tests holds it against the friction of the joint.
            stiffness = max(hold["per_radian"] if SPRING_LIFTS[name] < 0 else 0, 0.001)
            more |= {"stiffness": stiffness,
                     "springref": SPRING_LIFTS[name] * math.degrees(hold["spring"] / stiffness)}
    beside = [round(a - b, 10) for a, b in zip(j["at"], start)]
    return tag("joint", name=name, pos=beside if any(beside) else None, axis=j["axis"], range=j["range"], **more)


def stop(j: dict, ease: float, torque: float) -> dict:
    """The rubber of a leg joint's end stops: `torque` where metal meets metal, and ten times as much a degree later.

    solimp holds five numbers: MuJoCo's impedance d rises from the first to the second within `width`, slowly until the
    middle, then steeply. A stop pushes back with  stiffness d² r / (dmax² (1 - d) ease)  at r radians, where ease is
    how easily the joint moves, in 1/(kg·m²). bodies.yaml has it.
    """
    give = math.radians(min(abs(h - s) for h, s in zip(j["hard"], j["range"])))
    low, high, width, middle, power = 0.6, 0.97, 1.5 * give, 0.8, 10
    at_metal = low + (high - low) * (give / width) ** power / middle ** (power - 1)
    stiffness = torque / give * high ** 2 * (1 - at_metal) * ease / at_metal ** 2
    felt = stiffness * low ** 2 / (high ** 2 * (1 - low) * ease)            # N·m/rad when the rubber is first touched
    damping = 2 * STOP_DAMPING_RATIO * math.sqrt(felt / ease) * high * (1 - low) * ease / low
    return {"solreflimit": [-float(f"{stiffness:.4g}"), -float(f"{damping:.4g}")],
            "solimplimit": [low, high, float(f"{width:.4g}"), middle, power]}


def model(robot: dict, expression: dict, bodies: dict, meshes: dict) -> str:
    """The whole file. bodies, meshes: the content of bodies.yaml and simulation/meshes.json."""
    tree = bodies["bodies"]
    joints, at = joints_of(robot, expression), places(robot, expression, tree)
    children: dict[str | None, list[str]] = {}
    for name, body in tree.items():
        children.setdefault(body["parent"], []).append(name)

    def write(name: str, indent: str) -> list[str]:
        b = tree[name]
        i = b["inertia"]
        inside = ['<freejoint name="floating_base"/>'] if b["parent"] is None else []
        inside += [joint(j, joints[j], joints[b["joints"][0]]["at"], expression["balance"], bodies)
                   for j in b["joints"]]
        inside.append(tag("inertial", pos=b["center"], mass=b["mass"],
                          **({"fullinertia": i} if b["mass"] else {"diaginertia": [0, 0, 0]})))
        inside += [shape(s) for s in b["shapes"]] + [point(p) for p in b["points"]]
        if name.endswith("_foot"):
            inside += sole(name[:2], robot["geometry"]["foot"], bodies.get("rubber", {}).get("sole", {}))
        lines = [f"{indent}  {x}" for x in inside]
        for child in children.get(name, []):
            lines += write(child, indent + "  ")
        return [f"{indent}{tag('body', '', name=name, pos=at[name])}", *lines, f"{indent}</body>"]

    used = {(s["mesh"], bool(s.get("mirrored"))) for b in tree.values() for s in b["shapes"] if "mesh" in s}
    assets = [tag("material", name=n, rgba=f"{c} 1") for n, c in LOOKS.items()]
    assets += ['<texture name="sky" type="skybox" builtin="gradient" rgb1=".19 .25 .29" rgb2=".41 .46 .48" height="512"'
               ' width="256"/>',
               '<texture name="floor_tex" type="2d" builtin="checker" rgb1=".22 .24 .25" rgb2=".26 .28 .29" width="256"'
               ' height="256"/>',
               '<material name="floor_mat" texture="floor_tex" texrepeat="6 6" texuniform="true" reflectance=".012"/>']
    for name, mirrored in sorted(used):
        mesh = meshes[name]
        assets.append(tag("mesh", name=name + ("_mirrored" if mirrored else ""), scale="1 -1 1" if mirrored else None,
                          vertex=[v for p in mesh["points"] for v in p], face=[v for f in mesh["faces"] for v in f]))

    drives = [j["name"] for j in robot["joints"]]
    servos = [n for n in SERVOS if any(n in b["joints"] for b in tree.values())]
    hold = robot["control"]["gains"]["stand"]
    actuators = []
    for name in drives + servos:
        kp, kv = (hold["kp"], hold["kd"]) if name in drives else SERVOS[name][:2]
        j = joints[name]
        actuators.append(tag("position", name=name, joint=name, kp=kp, kv=kv,
                             ctrlrange=[math.radians(v) for v in j["command"]],
                             forcerange=[-j["torque"], j["torque"]]))

    sensors = [tag("framequat", name="imu_orientation", objtype="site", objname="imu"),
               tag("gyro", name="imu_angular_velocity", site="imu"),
               tag("accelerometer", name="imu_specific_force", site="imu"),
               *(tag("rangefinder", name=f"{s}_tof_distance", site=f"{s}_tof_ray") for s in ("left", "right"))]
    for leg in robot["legs"]:
        sensors.append(tag("touch", name=f"{leg}_normal_load", site=f"{leg}_load_cell"))
        for kind in ("roll", "pitch", "flexion", "ankle"):
            sensors += [tag("jointpos", name=f"{leg}_{kind}_angle", joint=f"{leg}_{kind}"),
                        tag("jointvel", name=f"{leg}_{kind}_rate", joint=f"{leg}_{kind}")]
    # In this order they stand in the training model. What is new comes after them, so that no index moves.
    angle = lambda n: tag("jointpos", name=f"{n}_angle", joint=n)                                     # noqa: E731
    effort = lambda n: tag("actuatorfrc", name=f"{n}_effort", actuator=n)                             # noqa: E731
    sensors += [angle("neck_pitch"), angle("tail_yaw")]
    sensors += [effort(n) for n in (*drives, "neck_pitch", "neck_yaw", "tail_yaw", "tail_pitch")]
    sensors += [angle("neck_yaw"), angle("tail_pitch")]
    if "neck_roll" in servos:
        sensors += [angle("neck_roll"), effort("neck_roll")]

    numbers = [tag("numeric", name=f"{n}_speed", data=math.radians(joints[n]["speed"])) for n in servos
               if joints[n]["speed"]]
    # For whoever fills the mass reserve: what is planned for each place, and the most that it may take. Kilograms.
    numbers += [tag("numeric", name=f"{n}_kg", data=[bodies["budget"]["planned_fill"][n],
                                                     expression["mass"]["places"][n[8:]]["most"]])
                for n in tree if n.startswith("reserve_")]

    head = HEAD.format(impratio=num(bodies.get("rubber", {}).get("sole", {}).get("impratio", 10)))

    def block(name: str, lines: list[str]) -> list[str]:
        return [f"  <{name}>", *(f"    {x}" for x in lines), f"  </{name}>"] if lines else []
    return "\n".join([
        '<?xml version="1.0"?>',
        "<!-- Generated by robot/generate.py from robot.yaml, expression.yaml and bodies.yaml in robot/. Do not edit.",
        "     simulation/README.md explains it. -->",
        '<mujoco model="triceratops60">', head.rstrip(), *block("asset", assets), DEFAULTS.rstrip(),
        "  <worldbody>", WORLD.rstrip(), *write(next(iter(tree)), "    "), "  </worldbody>",
        *block("actuator", actuators), *block("sensor", sensors), *block("custom", numbers),
        *block("keyframe", ['<key name="neutral"/>', '<key name="home"/>']), "</mujoco>", ""])


def render(robot: dict) -> str:
    read = lambda name: (ROOT / name).read_text(encoding="utf-8")                                     # noqa: E731
    expression, bodies = (yaml.safe_load(read(f"robot/{name}.yaml")) for name in ("expression", "bodies"))
    return model(robot, expression, bodies, json.loads(read("simulation/meshes.json")))
