# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""LINK.md, the description for people, and the tables of README.md that show numbers."""

from __future__ import annotations

import textwrap

from .generate import NOTE, layout


def clean(text: str) -> str:
    return " ".join((text or "").split()).replace("|", "\\|")


def paragraph(text: str) -> list[str]:
    return [*textwrap.wrap(text, 120, break_long_words=False, break_on_hyphens=False), ""]


def table(head: tuple[str, ...], rows: list[tuple]) -> list[str]:
    return ["| " + " | ".join(head) + " |", "|" + " --- |" * len(head),
            *("| " + " | ".join(str(c) for c in row) + " |" for row in rows), ""]


# --- README.md --------------------------------------------------------------------------------------------------------

MARK, END = "<!-- made by generate.py: {} -->", "<!-- end: {} -->"


def moods(data: dict) -> list[str]:
    meaning = data["link"]["enums"]["Mood"]["values"]

    def brows(pose: dict) -> str:
        left, right = pose["brows"]
        words = ["down", "level", "up"]
        both = [words[(side > 5) - (side < -5) + 1] for side in (left, right)]
        return both[0] if both[0] == both[1] else f"left {both[0]}, right {both[1]}"

    rows = []
    for name, pose in data["head"]["moods"].items():
        nose = round(pose["pitch"])
        pupil = "wide" if pose["pupil"] > 0.7 else "small" if pose["pupil"] < 0.2 else "medium"
        rows.append((f"`{name}`", clean(meaning[name][1].split(".")[0]), brows(pose),
                     f"{100 * (1 - pose['lids']):.0f} %", pupil,
                     f"{abs(nose)}° {'down' if nose > 0 else 'up'}", f"{abs(pose['roll'])}°" if pose["roll"] else "",
                     f"{pose['jaw']}°" if pose["jaw"] else ""))
    return table(("Mood", "What it means", "Front ends of the brows", "Eyes open", "Pupils", "Nose", "Tilt", "Mouth"),
                 rows)


def settings(data: dict) -> list[str]:
    fields = {f["name"]: f for f in data["link"]["messages"]["Settings"]["fields"]}
    rows = [(f"`{name}`", clean(fields[name]["doc"]), f"{value:g}{' min' if fields[name].get('unit') == 'min' else ''}")
            for name, value in data["head"]["settings"].items() if name != "eye_turn"]
    rows.append(("`left_eye`, `right_eye`", "How the display is mounted, in quarter turns: 0, 1, 2 or 3", "0"))
    return table(("Setting", "What it does", "As delivered"), rows)


def limits(data: dict) -> list[str]:
    """What keeps people and the head safe, where the number stands, and the test that shows it."""
    own, plan = "[head.yaml](head.yaml)", "[expression.yaml](../../robot/expression.yaml)"
    s, guard, half = data["head"]["safety"], data["guard"], data["guard"]["with_half_the_turn"]
    held, find = s["held"], s["find"]
    neck = [j["force"] for j in data["joints"] if j["name"].startswith("neck")]
    names = {"neck_pitch": "the nod", "neck_yaw": "the turn", "neck_roll": "the tilt", "jaw": "the jaw"}
    stronger = "".join(f", {names.get(j['name'], j['name'])} {100 * j['hold'][0]:.0f} %" for j in data["joints"]
                       if j["hold"][0] != s["hold"])
    robot = sorted({100 * j["hold"][1] for j in data["joints"] if j["name"].startswith("neck")})
    small = sum(j["volts"] == 5 for j in data["joints"])
    rows = [
        ("Nothing moves before START. After a fault, after LIMP, after new numbers and after a restart of the "
         "controller a person has to press STOP and START on the stand. No program can do it for them", "",
         "on the stand no program brings the servos back: somebody has to press STOP and START"),
        (f"The servos never get their power back before they were really without it for {s['dead']['time']} s", own,
         "LIMP and LIVE in one breath: the servos lose their power before they get it again"),
        ("First every servo has to answer, be of the right type, take its settings and send fresh numbers. A lid has "
         "to stand where a lid can be. Until then none may pull", own,
         "one servo is not there: nothing moves, and the eyes name it"),
        ("A new servo without a number never moves", own, "a new servo never moves, wherever it is plugged in"),
        ("To find its angle a joint goes slowly to a hard stop, with no more force than it has while it holds. After "
         f"{find['tries']} tries in vain it is a fault", own,
         "a rod is off, or something sits in the way of a joint"),
        ("Each joint keeps its range, speed and acceleration, whatever the computer sends", plan,
         "wild wishes never lead out of range, into a forbidden corner, or too fast"),
        (f"The head keeps clear of the body: nose down plus mouth at most {guard['nose_down_plus_jaw']}°, twice nose "
         f"up plus tilt at most {guard['twice_nose_up_plus_tilt']}°. On the robot half the turn counts as well, "
         f"because of the front legs: nose down plus mouth plus half the turn at most {half['nose_down_plus_jaw']}°, "
         f"nose up plus tilt plus half the turn at most {half['nose_up_plus_tilt']}°", plan,
         "wild wishes never lead out of range, into a forbidden corner, or too fast"),
        ("On the robot the neck comes to the middle before it feels for its stops, by what it remembers of them. So "
         "chin and frill touch no leg, even if one clutch has slipped by 12 degrees at night", own,
         "it wakes without touching a leg, wherever the head hangs and even if clutches have slipped at night"),
        (f"Full force only for a joint that moves fast. While it holds or moves slowly it has {100 * s['hold']:.0f} %"
         f"{stronger}. On the robot the neck has {robot[0]:.0f} to {robot[-1]:.0f} %. Full force of the neck is "
         f"{min(neck):g} to {max(neck):g} N·m at the servo", own,
         "a finger under a closing lid, brow or jaw feels little, and it does not last"),
        (f"What somebody holds gives way: jaw, lids and brows after {held['time_face']} s, the neck after "
         f"{held['time_neck']} s. Then only {100 * held['soft']:.0f} % of the force is left for "
         f"{held['give_way'][0]:g} s. After that it tries again, gently, and if it is still held it waits longer, up "
         f"to {held['give_way'][-1]:g} s", own,
         "a child holds the horns: the neck gives way, and comes back when it is let go"),
        ("Something thin, a finger tip or a cable, stops a joint so near to its goal that it hardly shows. It feels "
         f"the whole holding force for {held['thin']['time']} s, then the joint gives way in the same manner", own,
         "something thin is in the way: no joint presses on for long, and less and less often"),
        ("While the head wakes, a joint that waits for its turn goes along with whoever moves it. When it has to give "
         f"more than {100 * s['pushed']['load']:.0f} % of its holding force, that takes it {s['pushed']['time']} s",
         own,
         "somebody turns the head by hand while it wakes: it goes along, slowly too, and does not spring back"),
        ("A servo that tells the same numbers for ever, or a place where it cannot be, is a fault after "
         f"{0.01 * s['missed_replies']:g} s. One that uses more force than it may is a fault after "
         f"{0.01 * (s['missed_replies'] + 2):g} s, one that lets go by itself after {0.02 * len(data['joints']):g} s "
         f"at most, one that neither follows nor pushes after {s['idle']['time']} s", own,
         "a servo sends the same numbers for ever: its joint stops within a few hundredths of a second"),
        ("After a blow, when a clutch may have slipped, the joint stays where it is until a person asks it to feel for "
         "its stop", own,
         "a blow makes a clutch slip: that joint stays where it is until somebody asks it to find its stop"),
        (f"The {small} small servos together get at most {s['most_amps_5v']} A", own,
         "all small servos are blocked at once: together they never ask for more than their converter gives"),
        (f"{s['warm_below_hot']} °C below a servo's limit the head moves less. {s['stop_below_hot']} °C below the "
         "limit it switches all servos off", own, "warm: it moves less. Hot: it stops, before the servo does"),
        (f"A supply below {s['rail_12v'][0]} V or above {s['rail_12v'][1]:g} V, or a small servo rail outside "
         f"{s['rail_5v'][0]} to {s['rail_5v'][1]} V, is a fault", own,
         "the 5 V converter is dead or weak, a wrong supply, a fuse"),
        (f"Without a Move from the computer for {data['watchdog']} s the head settles gently: with "
         f"{s['settle_speed']}°/s, lids and brows with {100 * s['settle_share']:.0f} % of their speed", plan,
         "the computer falls silent: the head settles, rests and lets go"),
        (f"If the program hangs, every servo stops by itself after {s['servo_watchdog']} s, and the controller "
         f"restarts after {s['chip_watchdog']} s", own,
         "the controller hangs while a joint moves: every servo stops by itself"),
        ("STOP needs no program. It takes the current from all servos",
         "[electrical/head](../../electrical/head/README.md#how-stop-works-and-its-daily-test)",
         "STOP lets go at once, in every state"),
    ]
    return table(("Rule", "Its numbers stand in", "Test that shows it"), rows)


def readme(data: dict, text: str) -> str:
    """README.md with these tables as they are now."""
    for name, make in {"moods": moods, "settings": settings, "limits": limits}.items():
        mark, end = MARK.format(name), END.format(name)
        if text.count(mark) != 1 or text.count(end) != 1:
            raise ValueError(f"README.md: the marks of the table {name} are missing or there twice")
        before, rest = text.split(mark)
        text = before + mark + "\n" + "\n".join(make(data)) + end + rest.split(end)[1]
    return text


# --- LINK.md ----------------------------------------------------------------------------------------------------------


def document(data: dict) -> str:
    link, joints, head = data["link"], data["joints"], data["head"]
    out = [f"<!-- {NOTE}. Change link.yaml, head.yaml or", "     robot/expression.yaml. -->", "",
           "# Commands and states of the head", "",
           "> **Keep hands out of the head while a program moves it.** The neck can press harder than a finger can "
           "bear:", "> [docs/expression.md](../../docs/expression.md).", "",
           *paragraph("The head is a serial port on the USB cable (115200 or any other speed, the number does not "
                      "matter). Both sides send packets:"),
           "```text", "COBS( header | payload | crc32 ) 0x00", "```", "",
           *paragraph("All numbers are little-endian. crc32 is the usual one (zlib, IEEE 802.3) over header and "
                      "payload. A packet that fails its length, version or checksum is dropped without a reply. Python "
                      "code for all this is in [python/trike_head_link](python/trike_head_link/). It needs nothing but "
                      "`pyserial`."),
           *paragraph("**The usual way:** send Hello, read the Identity and compare the fingerprint. Send the Request "
                      "LIVE, or WAKE and then Move 20 to 100 times a second. Read the Status, which comes 50 times a "
                      f"second. When the last Move is older than {data['watchdog']} s the head settles by itself."),
           *paragraph("**What the firmware never leaves to the computer:** the range of every joint, the forbidden "
                      "corners, speed, acceleration and force. It limits every Move, and the warnings of the Status "
                      "show it."),
           "**Who writes a program for the head** should know:", "",
           "- `Head.wake()` waits as long as the head needs. That can be half a minute on the robot. The robot has to "
           "stand", "  meanwhile, because the nose goes down as far as it can.",
           "- A fault belongs before a person's eyes. `Head.faults()` gives the words for it. Never clear faults in a "
           "loop.",
           "- On the stand no program brings the servos back after a fault, LIMP, new numbers or a restart. The answer "
           "is", "  PRESS_START: then ask a person to press STOP and START.",
           "- Beside front legs a turned head has less room. A gesture that breaks the sums below comes out smaller, "
           "and the", "  Status warns with GUARD.",
           "- A joint that somebody holds gives way and comes back later. So look at the real angles, not only at the "
           "targets.",
           "- `Head.time` is the head's own clock. A busy computer does not disturb it.", "",
           *paragraph(f"This document belongs to version {link['version']}, fingerprint `{data['fingerprint']:08X}`. "
                      "The fingerprint changes with everything that both sides have to agree on, not with a word of "
                      "explanation."),
           "## Joints", "",
           "Angles are degrees. This is the order of every table in the messages. A program finds the same numbers as "
           "`JOINTS`", "in [messages.py](python/trike_head_link/messages.py).", ""]
    out += table(("Place", "Name", "Positive", "Range", "Fastest, °/s", "Acceleration, °/s²", "Rests at",
                  "Servo number"),
                 [(i, f"`{j['name']}`", j["positive"], f"{j['range'][0]:g} to {j['range'][1]:g}", f"{j['speed']:g}",
                   f"{j['acceleration']:g}", f"{j['rest']:g}", j["servo"]) for i, j in enumerate(joints)])
    guard, half = data["guard"], data["guard"]["with_half_the_turn"]
    out += ["The firmware also keeps these sums, so that the head never touches the body:", "",
            f"- `neck_pitch` above zero plus `jaw`: at most {guard['nose_down_plus_jaw']}°. The jaw gives way.",
            f"- twice `neck_pitch` below zero plus `neck_roll` without its sign: at most "
            f"{guard['twice_nose_up_plus_tilt']}°. The tilt gives way.",
            "- on the robot, beside its front legs: `neck_pitch` above zero plus `jaw` plus half of `neck_yaw` without "
            "its sign:", f"  at most {half['nose_down_plus_jaw']}°. The jaw gives way first, then the nod.",
            "- on the robot: `neck_pitch` below zero plus `neck_roll` plus half of `neck_yaw`, all without their "
            "signs:",
            f"  at most {half['nose_up_plus_tilt']}°. The tilt gives way first, then the nod.", "",
            f"Touch pads: {', '.join(head['pads'])}. Lights: {data['counts']['LIGHTS']}.", "", "## Messages", "",
            "Header of every packet:", ""]

    def fields(items: list[dict]) -> list[str]:
        placed, size = layout(items, data["counts"])
        rows = [(f["offset"], f"`{f['name']}`", f["type"] + (f" × {f['count']}" if f["count"] > 1 else ""),
                 f.get("unit", ""), clean(" ".join(filter(None, [
                     f"[{f.get('enum') or f.get('flags')}](#{(f.get('enum') or f.get('flags') or '').lower()})."
                     if f.get("enum") or f.get("flags") else "", f.get("doc", "")])))) for f in placed]
        return [*table(("Byte", "Field", "Type", "Unit", "Meaning"), rows)[:-1], "", f"{size} bytes.", ""]

    out += fields(link["header"])
    for name, item in link["messages"].items():
        sender = {"computer": "computer to head", "head": "head to computer", "both": "both ways"}[item["from"]]
        out += [f"### {name}", "", *paragraph(f"Number 0x{item['id']:02X}, {sender}. {clean(item['doc'])}"),
                *fields(item["fields"])]
    out += ["## Lists", ""]
    for name, item in link["enums"].items():
        out += [f"### {name}", "", *paragraph(clean(item["doc"]))]
        out += table(("Value", "Name", "Meaning"), [(v, f"`{k}`", clean(d)) for k, (v, d) in item["values"].items()])
    out += ["## Bits", ""]
    for name, item in link["flags"].items():
        out += [f"### {name}", "", *paragraph(clean(item["doc"]))]
        out += table(("Bit", "Name", "Meaning"), [(v, f"`{k}`", clean(d)) for k, (v, d) in item["values"].items()])
    return "\n".join(out).rstrip("\n") + "\n"
