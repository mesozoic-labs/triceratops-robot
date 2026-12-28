# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The C++ side: link_messages.hpp and config.hpp."""

from __future__ import annotations

import itertools

from .generate import CRC_SIZE, HEADER_SIZE, NOTE, layout

TYPES = {"u8": "uint8_t", "i8": "int8_t", "char": "char", "u16": "uint16_t", "i16": "int16_t", "u32": "uint32_t",
         "i32": "int32_t", "f32": "float"}
WHOLE_NUMBERS = {"size", "count", "pictures", "missed_replies", "tries"}
WIDTH = 120


def camel(name: str) -> str:
    return "k" + "".join(p[:1].upper() + p[1:].lower() for p in name.split("_"))


def pascal(name: str) -> str:
    return camel(name)[1:]


def snake(name: str) -> str:
    return "".join("_" + c.lower() if c.isupper() else c for c in name).lstrip("_")


def number(value: float) -> str:
    text = repr(round(float(value), 6))
    return f"{text}F"


def comment(text: str, indent: str = "") -> list[str]:
    """A comment above a line, wrapped."""
    words, lines, line = " ".join((text or "").split()).split(" "), [], f"{indent}//"
    for word in words:
        if len(line) + 1 + len(word) > WIDTH:
            lines.append(line)
            line = f"{indent}//"
        line += f" {word}"
    return [*lines, line] if words != [""] else []


def aligned(lines: list[str]) -> list[str]:
    """Comments behind lines that follow each other stand below each other, as clang-format wants it."""
    out: list[str] = []
    for behind, group in itertools.groupby(lines, lambda line: ";  // " in line):
        group = list(group)
        widest = max(line.find("  // ") for line in group) if behind else 0
        out += [f"{line.split('  // ')[0]:<{widest}}  // {line.split('  // ', 1)[1]}" if behind else line
                for line in group]
    return out


def struct(data: dict, name: str, doc: str, fields: list[dict]) -> list[str]:
    placed, size = layout(fields, data["counts"])
    out = [*comment(doc), f"struct {name} {{"]
    for f in placed:
        array = f"[{f['count']}]" if f["count"] > 1 else ""
        notes = ", ".join(x for x in (f.get("unit"), f.get("enum") or f.get("flags"), f.get("doc")) if x)
        line = f"  {TYPES[f['type']]} {f['name']}{array};"
        if len(line) + 4 + len(notes) <= WIDTH:
            out.append(line + (f"  // {notes}" if notes else ""))
        else:
            out += [*comment(notes, "  "), line]
    check = f"static_assert(sizeof({name}) == {size}, \"{name} must have no hidden padding\");"
    return [*aligned(out), "};", check, ""]


def messages(data: dict) -> str:
    link, counts = data["link"], data["counts"]
    longest = max(layout(m["fields"], counts)[1] for m in link["messages"].values())
    out = [f"// {NOTE}: change link.yaml.", "#pragma once", "", "#include <cstddef>", "#include <cstdint>", "",
           "namespace head::link {", "",
           f"inline constexpr uint8_t kVersion = {link['version']};",
           f"inline constexpr std::size_t kHeaderSize = {HEADER_SIZE};",
           f"inline constexpr std::size_t kCrcSize = {CRC_SIZE};",
           f"inline constexpr std::size_t kMaxPayload = {longest};", ""]
    for name, item in link["enums"].items():
        out += [*comment(item["doc"]), f"enum class {name} : uint8_t {{"]
        for key, (value, doc) in item["values"].items():
            out += [*comment(doc, "  "), f"  {camel(key)} = {value},"]
        out += ["};", f"inline constexpr uint8_t k{name}Count = {len(item['values'])};",
                f"constexpr const char* name({name} value) {{", "  switch (value) {"]
        out += [f"    case {name}::{camel(key)}: return \"{key}\";" for key in item["values"]]
        out += ["  }", "  return \"?\";", "}", ""]
    for name, item in link["flags"].items():
        out += [*comment(item["doc"]), f"namespace {snake(name)} {{"]
        for key, (bit, doc) in item["values"].items():
            out += [*comment(doc), f"inline constexpr uint32_t {camel(key)} = 1U << {bit};"]
        out += ["constexpr const char* name(unsigned bit) {", "  switch (bit) {"]
        out += [f"    case {bit}: return \"{key.replace('_', ' ')}\";" for key, (bit, _) in item["values"].items()]
        out += ["    default: return \"?\";", "  }", "}", f"}}  // namespace {snake(name)}", ""]
    out += struct(data, "Header", "Goes before every payload.", link["header"])
    for name, item in link["messages"].items():
        out += struct(data, name, item["doc"], item["fields"])
    out += ["enum class Type : uint8_t {"]
    out += [f"  k{name} = 0x{item['id']:02X}," for name, item in link["messages"].items()]
    out += ["};", "", "// Number of a message type, so that one template can send any of them.",
            "template <typename T>",
            "struct TypeOf;"]
    for name in link["messages"]:
        out += ["template <>", f"struct TypeOf<{name}> {{", f"  static constexpr Type value = Type::k{name};", "};"]
    return "\n".join([*out, "", "}  // namespace head::link", ""])


def constants(name: str, values: dict) -> list[str]:
    """A part of head.yaml as a namespace of constants."""
    out = [f"namespace {name} {{"]
    for key, value in values.items():
        if isinstance(value, dict):
            out += constants(key, value)
        elif isinstance(value, list):
            numbers = ", ".join(number(v) for v in value)
            out.append(f"inline constexpr std::array<float, {len(value)}> {camel(key)} = {{{numbers}}};")
        elif key in WHOLE_NUMBERS:
            out.append(f"inline constexpr int {camel(key)} = {value};")
        else:
            out.append(f"inline constexpr float {camel(key)} = {number(value)};")
    return [*out, f"}}  // namespace {name}"]


def config(data: dict) -> str:
    head, joints = data["head"], data["joints"]
    models = list(head["models"])
    points, half = max(len(j["drive"]) for j in joints), data["guard"]["with_half_the_turn"]
    out = [f"// {NOTE}: change head.yaml, robot/expression.yaml or cad/head/drive.yaml.",
           "// clang-format off", "#pragma once", "",
           "#include <array>", "#include <cstddef>", "#include <cstdint>", "",
           "namespace head {", "",
           f"inline constexpr uint32_t kFingerprint = 0x{data['fingerprint']:08X};",
           f'inline constexpr char kFingerprintText[] = "fingerprint {data["fingerprint"]:08X}";',
           f"inline constexpr std::size_t kJoints = {len(joints)};",
           f"inline constexpr std::size_t kLights = {data['counts']['LIGHTS']};",
           f"inline constexpr std::size_t kPads = {data['counts']['PADS']};",
           f"inline constexpr float kWatchdog = {number(data['watchdog'])};  // seconds without a word from the PC",
           "// False: angles of rods and levers are assumptions, one servo degree for each joint degree",
           f"inline constexpr bool kDriveKnown = {str(data['drives_known']).lower()};",
           "// Sums that must not get larger (`guard` in robot/expression.yaml). The last two hold beside front legs",
           f"inline constexpr float kNoseDownPlusJaw = {number(data['guard']['nose_down_plus_jaw'])};",
           f"inline constexpr float kTwiceNoseUpPlusTilt = {number(data['guard']['twice_nose_up_plus_tilt'])};",
           f"inline constexpr float kNoseDownPlusJawPlusHalfTurn = {number(half['nose_down_plus_jaw'])};",
           f"inline constexpr float kNoseUpPlusTiltPlusHalfTurn = {number(half['nose_up_plus_tilt'])};", "",
           "enum class Joint : uint8_t {"]
    out += [f"  {camel(j['name'])} = {i}," for i, j in enumerate(joints)]
    out += ["};", "constexpr std::size_t at(Joint joint) { return static_cast<std::size_t>(joint); }", "",
            "enum class Chain : uint8_t { k12V = 0, k5V = 1 };", "",
            "struct Model {", "  const char* name;", "  uint16_t number;",
            "  bool current;       // has current control", "  float most_drive;  // share of its full drive",
            "  float stall_nm;    // at standstill with full drive", "  float free_speed;  // degrees per second",
            "  uint16_t velocity;  // Velocity Limit as delivered",
            "  uint8_t hot;", "  float volts_low, volts_high;", "  uint8_t shutdown;", "};",
            f"inline constexpr std::array<Model, {len(models)}> kModels = {{{{"]
    for name in models:
        m = head["models"][name]
        # The limit of expression.yaml is for the 12 V servos. The small ones have their current limit
        numbers = [data["most_drive"] if m["full"] is None else 1, m["stall"], 6 * m["free"]]
        out.append(f"    {{\"{name}\", {m['number']}, {str(m['full'] is not None).lower()}, "
                   f"{', '.join(map(number, numbers))}, {m['velocity']}, {m['hot']}, "
                   f"{', '.join(map(number, m['volts']))}, "
                   f"{m['shutdown']}}},")
    out += ["}};", "", "struct DrivePoint {", "  float joint, servo;  // degrees", "};",
            f"inline constexpr std::size_t kDrivePoints = {points};", "",
            "struct JointConfig {", "  const char* name;", "  const char* label;", "  uint8_t servo;",
            "  uint8_t model;  // place in kModels", "  Chain chain;", "  bool neck;  // carries the whole head",
            "  uint8_t wave_stand, wave_robot;  // when it feels for its stop",
            "  float low, high;            // allowed range", "  float stop_low, stop_high;  // hard stops",
            "  float speed;                // degrees per second",
            "  float acceleration;         // degrees per second squared",
            "  float force;                // N·m at the horn: the most it gives when it is blocked",
            "  float hold_stand, hold_robot;  // share of it while the joint stands or moves slowly",
            "  float clutch;               // N·m at which its clutch slips, 0: it has none",
            "  uint16_t milliamps;         // the most it draws, 0: it has no such setting",
            "  uint16_t gain;              // Position P Gain that the firmware has to set, 0: as delivered",
            "  float lag;                  // seconds that the servo runs behind a moving goal",
            "  float swing;                // s²: how far its goal has to run ahead for each unit of acceleration",
            "  bool find_high;             // which stop it feels for", "  float find_speed;",
            "  float rest;", "  uint8_t points;", "  std::array<DrivePoint, kDrivePoints> drive;", "};",
            "inline constexpr std::array<JointConfig, kJoints> kJoint = {{"]
    for j in joints:
        table = ", ".join(f"{{{number(a)}, {number(b)}}}" for a, b in j["drive"])
        label = j["name"].replace("_", " ").upper()
        numbers = ", ".join(map(number, (*j["range"], *j["stop"], j["speed"], j["acceleration"], j["force"],
                                         *j["hold"], j["clutch"])))
        numbers += f", {j['milliamps']}, {j['gain']}, {number(j['lag'])}, {number(j['swing'])}"
        out += [f"    {{\"{j['name']}\", \"{label}\", {j['servo']}, {models.index(j['model'])}, "
                f"Chain::k{j['volts']}V, {str(j['name'].startswith('neck_')).lower()}, {j['wave'][0]}, {j['wave'][1]},",
                f"     {numbers},",
                f"     {str(j['find']['stop'] == 'high').lower()}, {number(j['find']['speed'])}, {number(j['rest'])}, "
                f"{len(j['drive'])}, {{{{{table}}}}}}},"]
    out += ["}};", "", "struct MoodConfig {", "  float pitch, roll, jaw;", "  float lids;  // 0 open, 1 shut",
            "  float brow_left, brow_right;", "  float ahead, up;  // where the pupils rest", "  float pupil;",
            "  float breath_time, breath_deg;", "  float blink, glance;  // average seconds between two, 0: none",
            "  float reach_side, reach_up;", "  float pace;", "  uint8_t red, green, blue;", "  float glow;", "};",
            f"inline constexpr std::array<MoodConfig, {len(head['moods'])}> kMoods = {{{{"]
    for name, m in head["moods"].items():
        values = [m["pitch"], m["roll"], m["jaw"], m["lids"], *m["brows"], m["ahead"], m["up"], m["pupil"],
                  *m["breath"], m["blink"], m["glance"], *m["reach"], m["pace"]]
        out += [f"    // {name}", f"    {{{', '.join(number(v) for v in values)},",
                f"     {', '.join(str(c) for c in m['color'])}, {number(m['glow'])}}},"]
    out += ["}};", "", "inline constexpr std::array<const char*, kPads> kPadName = {"
            + ", ".join(f'"{p}"' for p in head["pads"]) + "};", ""]
    for part in ("safety", "settings", "life", "ear", "eyes", "lights"):
        out += [*constants(part, head[part]), ""]
    return "\n".join([*out, "}  // namespace head", ""])
