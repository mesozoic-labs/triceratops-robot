# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Load and check robot.yaml. Everything that needs a robot constant imports this instead of copying the number."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
SOURCE = Path(__file__).resolve().parent / "robot.yaml"
LINK_SOURCE = SOURCE.with_name("link.yaml")
RPM = math.tau / 60.0                       # rad/s per rpm


class DefinitionError(ValueError):
    """robot.yaml says something that cannot be true."""


def load(path: Path = SOURCE) -> dict:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    check(data)
    return data


def config_hash(data: dict) -> int:
    """32-bit fingerprint of robot.yaml and link.yaml. The Teensy and the computer compare it before anything moves.

    Comments and the two progress markers do not count, so writing "measured: true" needs no new firmware.
    """
    link = yaml.safe_load(LINK_SOURCE.read_text(encoding="utf-8"))
    counted = {k: v for k, v in data.items() if k not in ("status", "measured")}
    text = json.dumps([counted, link], sort_keys=True, separators=(",", ":"))
    return int.from_bytes(hashlib.sha256(text.encode()).digest()[:4], "big")


def drive_sign(joint: dict) -> int:
    """+1 if the drive's output turns with the joint, -1 if it turns against it.

    Taken with the output face towards you and anticlockwise as positive. Whether a real drive counts that way is
    checked on the bench: see `direction` in calibration/README.md.
    """
    dot = sum(a * b for a, b in zip(joint["axis"], joint["output_normal"]))
    if abs(dot) != 1:
        raise DefinitionError(f"{joint['name']}: the drive's output must point along the joint axis")
    return int(dot)


def profile_slots(data: dict, name: str) -> list[dict]:
    """The drives of a profile, each with its full joint entry when it is a robot joint."""
    slots = data["profiles"][name]["slots"]
    joints = {j["name"]: j for j in data["joints"]}
    if slots == "all_joints":
        return [{"name": j["name"], "node": j["node"], "bus": j["bus"], "required": True, "joint": j}
                for j in data["joints"]]
    return [{**s, "joint": joints.get(s["name"])} for s in slots]


def check(d: dict) -> None:
    def need(ok: bool, message: str) -> None:
        if not ok:
            raise DefinitionError(message)

    need(d.get("schema") == "triceratops.robot/v1", "unknown schema")
    joints = d["joints"]
    names = [j["name"] for j in joints]
    nodes = [j["node"] for j in joints]
    need(len(set(names)) == len(names) == 12, "twelve different joint names are needed")
    need(len(set(nodes)) == 12 and all(1 <= n <= 32 for n in nodes), "CAN IDs must be unique and between 1 and 32")
    for j in joints:
        n = j["name"]
        need(j["drive"] in d["drives"], f"{n}: unknown drive {j['drive']}")
        need(n == f"{j['leg']}_{j['kind']}", f"{n}: the name must be leg_kind")
        lo, hi = 0, 1
        need(j["hard_deg"][lo] < j["stop_deg"][lo] < j["soft_deg"][lo] < 0 < j["soft_deg"][hi] < j["stop_deg"][hi]
             < j["hard_deg"][hi], f"{n}: limits must nest hard > stop > soft around zero")
        need(j["range_deg"][lo] <= j["stop_deg"][lo] and j["stop_deg"][hi] <= j["range_deg"][hi],
             f"{n}: a stop may not sit outside the range the training model uses")
        drive = d["drives"][j["drive"]]
        need(j["torque_limit"] <= 0.70 * drive["peak_torque"] + 1e-9, f"{n}: torque limit above 70 % of the drive's peak")
        strength = d["leg_strength"].get(d["legs"][j["leg"]]["end"], math.inf)
        need(j["torque_limit"] <= strength, f"{n}: torque limit above the {strength} N·m that this leg's parts stand")
        drive_sign(j)
    for bus in {j["bus"] for j in joints}:
        need(sum(j["bus"] == bus for j in joints) == 4, f"bus {bus} must carry four drives")
    for name in d["profiles"]:
        slots = profile_slots(d, name)
        need(0 < len(slots) <= 12, f"profile {name}: 1 to 12 drives")
        ids = [(s["bus"], s["node"]) for s in slots]
        need(len(set(ids)) == len(ids), f"profile {name}: the same CAN ID twice on one bus")
    rig = d["profiles"]["bench"]["limits"]
    for name, drive in d["drives"].items():
        need(0 < rig["jump"][name] <= rig["torque"][name] <= drive["peak_torque"],
             f"rig limits of an {name}: jump, torque and the drive's peak must rise in this order")
        need(0 < rig["first_torque"][name] <= 0.1 * drive["peak_torque"] + 1e-9,
             f"rig limits of an {name}: a tenth of the drive's peak at most until somebody has measured it")
    need(rig["rise_time"] > 0, "rig limits: the torque needs time to rise")
    geo = d["geometry"]
    for end in ("fore", "hind"):
        g = geo[end]
        need(math.isclose(math.hypot(*g["knee"]), g["upper_length"], abs_tol=2e-5), f"{end}: upper length")
        need(math.isclose(math.hypot(*g["ankle"]), g["lower_length"], abs_tol=2e-5), f"{end}: lower length")
        need(math.isclose(math.dist(g["knee"], g["drive_axis"]), g["rod_length"], abs_tol=2e-5), f"{end}: rod length")
        need(abs(g["knee"][0] + g["ankle"][0]) < 1e-6, f"{end}: the ankle must sit under the hip at zero")
        hip_z = next(leg["hip"][2] for leg in d["legs"].values() if leg["end"] == end)
        foot = geo["foot"]
        floor = (d["chassis"]["origin_height"] + hip_z + g["knee"][1] + g["ankle"][1]
                 - foot["sole_centre_below_ankle"] - foot["sole_radius"])
        need(abs(floor) < 2e-5, f"{end}: the foot misses the floor by {1000 * floor:.2f} mm at zero")
    volts = d["bus_voltage"]
    need(volts["min"] < volts["warn_low"] < volts["full"] < volts["clamp"] < volts["trip"]
         <= min(x["max_voltage"] for x in d["drives"].values()), "bus voltages must rise in order and stay below 55 V")
    need(d["control"]["host_gone"] >= 3, "host_gone: at least 3 s, because a busy computer is silent now and then")
    pins = list(d["controller"]["pins"].values())
    need(len(set(pins)) == len(pins), "a Teensy pin is used twice")


if __name__ == "__main__":
    definition = load()
    print(f"robot.yaml is consistent. Design {definition['design_revision']}, fingerprint {config_hash(definition):08x}")
