# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Where every link is, for a URDF and for a MuJoCo file, both worked out from the text alone. No ROS, no MuJoCo."""

import math
import xml.etree.ElementTree as ET

import numpy as np


def numbers(text, default):
    return np.array([float(v) for v in text.split()] if text else default, dtype=float)


def about(axis, angle):
    """Turns about an axis by an angle."""
    x, y, z = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def place(turn, at):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = turn, at
    return out


class Urdf:
    def __init__(self, text):
        self.root = ET.fromstring(text)
        self.joints = {}
        for j in self.root.findall("joint"):
            origin, axis, limit = j.find("origin"), j.find("axis"), j.find("limit")
            self.joints[j.get("name")] = {
                "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                "at": numbers(origin.get("xyz") if origin is not None else None, [0, 0, 0]),
                "tilt": numbers(origin.get("rpy") if origin is not None else None, [0, 0, 0]),
                "axis": numbers(axis.get("xyz") if axis is not None else None, [1, 0, 0]),
                "limit": {k: float(v) for k, v in limit.attrib.items()} if limit is not None else {}}
        self.links = {link.get("name"): link for link in self.root.findall("link")}

    def moving(self):
        return [n for n, j in self.joints.items() if j["type"] != "fixed"]

    def places(self, angles):
        """Of every link, seen from the root."""
        children = {j["child"] for j in self.joints.values()}
        found = {next(n for n in self.links if n not in children): np.eye(4)}
        waiting = dict(self.joints)
        while waiting:
            ready = [n for n, j in waiting.items() if j["parent"] in found]
            assert ready, f"these joints hang on nothing: {list(waiting)}"
            for name in ready:
                j = waiting.pop(name)
                r, p, y = j["tilt"]
                tilt = about([0, 0, 1], y) @ about([0, 1, 0], p) @ about([1, 0, 0], r)
                turn = about(j["axis"], angles.get(name, 0.0)) if j["type"] != "fixed" else np.eye(3)
                found[j["child"]] = found[j["parent"]] @ place(tilt, j["at"]) @ place(turn, [0, 0, 0])
        return found

    def mass(self):
        return sum(float(m.get("value")) for m in self.root.iter("mass"))


class Mujoco:
    """Enough of MuJoCo's rules for our two models: bodies without a tilt of their own, hinges, and geoms."""

    def __init__(self, path):
        self.root = ET.parse(path).getroot()
        self.trunk = self.root.find("worldbody").find("body")

    def places(self, angles):
        """Of every body, and of the lowest line of every sole, seen from the trunk."""
        found = {}

        def visit(body, here):
            assert body.get("quat") is None and body.get("euler") is None, body.get("name")
            for j in body.findall("joint"):
                at = numbers(j.get("pos"), [0, 0, 0])
                turn = about(numbers(j.get("axis"), [0, 0, 1]), angles.get(j.get("name"), 0.0))
                here = here @ place(np.eye(3), at) @ place(turn, [0, 0, 0]) @ place(np.eye(3), -at)
            found[body.get("name")] = here
            for g in body.findall("geom"):
                if (g.get("name") or "").endswith("_sole"):
                    ends = numbers(g.get("fromto"), None).reshape(2, 3)
                    found[g.get("name")] = here @ place(np.eye(3), ends.mean(0) - [0, 0, float(g.get("size"))])
            for child in body.findall("body"):
                visit(child, here @ place(np.eye(3), numbers(child.get("pos"), [0, 0, 0])))

        visit(self.trunk, np.eye(4))
        return found
