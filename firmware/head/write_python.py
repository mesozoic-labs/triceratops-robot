# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The Python side: trike_head_link/messages.py. It needs nothing but Python."""

from __future__ import annotations

from .generate import CRC_SIZE, HEADER_SIZE, NOTE, layout

TYPES = {"u8": "c_uint8", "i8": "c_int8", "char": "c_char", "u16": "c_uint16", "i16": "c_int16", "u32": "c_uint32",
         "i32": "c_int32", "f32": "c_float"}
WIDTH = 120


def wrapped(text: str, indent: str, first: str = "# ") -> list[str]:
    lines, line = [], f"{indent}{first}".rstrip(" ") if not text else f"{indent}{first}"
    for word in " ".join((text or "").split()).split(" "):
        if len(line) + 1 + len(word) > WIDTH:
            lines.append(line.rstrip())
            line = indent + ("# " if first == "# " else "")
        line += word + " "
    return [*lines, line.rstrip()]


def docstring(text: str, indent: str = "    ") -> list[str]:
    lines = wrapped(text, indent, '"""')
    if len(lines) == 1 and len(lines[0]) + 3 <= WIDTH:
        return [lines[0] + '"""']
    return [*lines, f'{indent}"""']


def struct(data: dict, name: str, doc: str, fields: list[dict]) -> list[str]:
    placed, size = layout(fields, data["counts"])
    out = ["", "", f"class {name}(LittleEndianStructure):", *docstring(doc), "", "    _pack_ = 1", "    _fields_ = ["]
    for f in placed:
        kind = f"ctypes.{TYPES[f['type']]}" + (f" * {f['count']}" if f["count"] > 1 else "")
        notes = ", ".join(x for x in (f.get("unit"), f.get("enum") or f.get("flags"), f.get("doc", "")) if x)
        line = f'        ("{f["name"]}", {kind}),'
        if len(line) + 4 + len(notes) <= WIDTH:
            out.append(line + (f"  # {notes}" if notes else ""))
        else:
            out += [*wrapped(notes, "        "), line]
    return [*out, "    ]", "", "", f"assert ctypes.sizeof({name}) == {size}"]


def messages(data: dict) -> str:
    link, head, joints, half = data["link"], data["head"], data["joints"], data["guard"]["with_half_the_turn"]
    out = ['"""The messages between a computer and the head, and what the head is made of.', "", f"{NOTE}.",
           "Angles are degrees. Joints stand in the order of JOINTS everywhere.", '"""', "",
           "from __future__ import annotations", "",
           "import ctypes", "from ctypes import LittleEndianStructure", "from enum import IntEnum, IntFlag",
           "from typing import NamedTuple", "",
           f"VERSION = {link['version']}", f"FINGERPRINT = 0x{data['fingerprint']:08X}",
           f"HEADER_SIZE = {HEADER_SIZE}", f"CRC_SIZE = {CRC_SIZE}",
           f"WATCHDOG = {data['watchdog']}  # seconds: without a Move for so long the head settles",
           f"LIGHTS = {data['counts']['LIGHTS']}  # along the edge of the frill, from the lower left end over the top",
           f"PADS = {tuple(head['pads'])!r}".replace("'", '"'),
           "# The firmware keeps these sums. A program that plans motions should keep them too.",
           f"NOSE_DOWN_PLUS_JAW = {data['guard']['nose_down_plus_jaw']}  # neck_pitch above zero, plus jaw",
           f"TWICE_NOSE_UP_PLUS_TILT = {data['guard']['twice_nose_up_plus_tilt']}"
           "  # twice neck_pitch below zero, plus neck_roll without its sign",
           "# On the robot, beside its front legs, half of neck_yaw without its sign counts as well.",
           f"NOSE_DOWN_PLUS_JAW_PLUS_HALF_TURN = {half['nose_down_plus_jaw']}",
           f"NOSE_UP_PLUS_TILT_PLUS_HALF_TURN = {half['nose_up_plus_tilt']}  # neck_pitch below zero, taken once",
           "", "",
           "class Joint(NamedTuple):", '    """One joint. low and high: allowed range. rest: where it settles."""', "",
           "    name: str", "    low: float", "    high: float", "    speed: float  # degrees per second",
           "    acceleration: float  # degrees per second squared", "    rest: float", "    positive: str", "", "",
           "JOINTS = ("]
    out += [f"    Joint(\"{j['name']}\", {float(j['range'][0])}, {float(j['range'][1])}, {float(j['speed'])}, "
            f"{float(j['acceleration'])}, {float(j['rest'])}, \"{j['positive']}\")," for j in joints]
    out += [")", "JOINT_INDEX = {joint.name: index for index, joint in enumerate(JOINTS)}", "", "",
            "class MoodPose(NamedTuple):",
            '    """How a mood looks at rest: firmware/head/head.yaml explains the fields."""', "",
            "    pitch: float", "    roll: float", "    jaw: float", "    lids: float  # 0 wide open, 1 shut",
            "    brows: tuple[float, float]  # left, right", "    gaze: tuple[float, float]  # ahead, up",
            "    pupil: float", "    pace: float", "    color: tuple[int, int, int]", "    glow: float", "", "",
            "MOODS = {"]
    for name, m in head["moods"].items():
        pose = ", ".join(str(float(m[key])) for key in ("pitch", "roll", "jaw", "lids"))
        gaze = (float(m["ahead"]), float(m["up"]))
        out.append(f"    \"{name}\": MoodPose({pose}, {tuple(map(float, m['brows']))}, {gaze}, {float(m['pupil'])}, "
                   f"{float(m['pace'])}, {tuple(m['color'])}, {float(m['glow'])}),")
    out.append("}")
    for group, base in (("enums", "IntEnum"), ("flags", "IntFlag")):
        for name, item in link[group].items():
            out += ["", "", f"class {name}({base}):", *docstring(item["doc"]), ""]
            for key, (value, doc) in item["values"].items():
                line = f"    {key} = {value if group == 'enums' else f'1 << {value}'}"
                if len(line) + 4 + len(doc) <= WIDTH:
                    out.append(line + (f"  # {doc}" if doc else ""))
                else:
                    out += [*wrapped(doc, "    "), line]
    out += struct(data, "Header", "Goes before every payload.", link["header"])
    for name, item in link["messages"].items():
        out += struct(data, name, item["doc"], item["fields"])
    out += ["", "", "MESSAGES = {"]
    out += [f"    0x{item['id']:02X}: {name}," for name, item in link["messages"].items()]
    return "\n".join([*out, "}", "TYPE_OF = {cls: number for number, cls in MESSAGES.items()}", ""])
