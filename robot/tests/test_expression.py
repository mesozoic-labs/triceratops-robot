# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Checks of the room for expression. Run from the repository's root: python -m pytest robot/tests/test_expression.py

They answer three questions about robot/expression.yaml. Does everything planned still fit into what is kept free? Can
the body do what the file promises? Does a stop reach everything that moves? The CAD side of the same file is checked
in cad/tests/test_placeholders.py.
"""

import copy
import json
import math
import re
import sys
from fnmatch import fnmatch
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.body.posture import (  # noqa: E402
    ANKLE, JOINTS, LEGS, OFFSET, ROBOT, SENSE, SOLE_DROP, SOLE_R, Posture, Step, allowed, expression, furthest, margins,
    solve, tightest)

E = expression()
STUDY = json.loads((ROOT / "cad" / "body" / "study.json").read_text())
STATUS = {"D14", "D77", "D78", "proposed", "option"}
RAILS = {"SERVO_12V": "servo_12v", "ON_5V": "on_5v"}


# --- does it fit? -----------------------------------------------------------------------------------------------------

def problems(e: dict) -> list[str]:
    """Everything that is wrong with the reserve, in words. The later options are tried one at a time."""
    planned = {n: p for n, p in e["parts"].items() if p["status"] != "option"}
    found = []
    for name in [None, *(n for n in e["parts"] if n not in planned)]:
        parts = [*planned.values(), *([e["parts"][name]] if name else [])]
        found += [f"with {name}: {f}" if name else f for f in _too_much(e, parts)]
    found += _wrong_names(e) + _wrong_power(e) + _wrong_pins(e)
    return list(dict.fromkeys(found))


def _too_much(e: dict, parts: list[dict]) -> list[str]:
    found, total = [], 0.0
    for place, m in e["mass"]["places"].items():
        kg = sum(p["kg"] - p["in_model"] for p in parts if p["place"] == place)
        total += max(0.0, kg)
        if kg > m["most"] + 1e-9:
            found.append(f"{place}: {kg:.3g} kg planned, {m['most']:g} kg reserved")
    if total > e["mass"]["most"]:
        found.append(f"together: {total:.3g} kg planned, {e['mass']['most']:g} kg reserved")
    for rail, key in RAILS.items():
        for port, q in e["power"]["rails"][rail]["ports"].items():
            amps = sum(p[key][1] for p in parts if p["port"] == port)
            if amps > q["amps"] + 1e-9:
                found.append(f"{rail} at {port}: {amps:.3g} A planned, {q['amps']:g} A reserved")
    # All servos but that of the nod need 5 V, and hang on one small converter in the head or one in the tail. Where a
    # program shares out what the converter gives, they never draw more than its limit together.
    small = e["power"]["small_servos"]
    for port in e["power"]["rails"]["SERVO_12V"]["ports"]:
        watts = 12 * sum(p["servo_12v"][1] for p in parts if p["port"] == port
                         and any(name in p["example"] for name in small["names"]))
        amps = min(watts * small["efficiency"] / small["volts"], small["shared"].get(port, math.inf))
        if amps > small["converter_amps"]:
            gives = small["converter_amps"]
            found.append(f"{port}: {amps:.3g} A for the small servos, their converter gives {gives} A")
    return found


def _wrong_names(e: dict) -> list[str]:
    ports = {port for r in e["power"]["rails"].values() for port in r["ports"]} | {"trunk"}
    known = {"channel": e["channels"], "place": e["mass"]["places"], "port": ports, "status": STATUS}
    found = []
    for name, p in e["parts"].items():
        for key, names in known.items():
            if p[key] not in names:
                found.append(f"{name}: unknown {key} {p[key]}")
        if not p["basis"]:
            found.append(f"{name}: say where the numbers come from")
        if re.search("maker|shop", p["basis"]) and not any(part in p["example"] for part in e["sources"]):
            found.append(f"{name}: add the page of its example to sources")
        if any(p[k][0] > p[k][1] for k in RAILS.values()):
            found.append(f"{name}: typical current above the highest")
        # Only servos move anything here. Their power has to come from the rail that a stop takes.
        if "ROBOTIS X" in p["example"] and p["on_5v"] != [0, 0]:
            found.append(f"{name}: a servo on ON_5V, where no stop reaches it")
        if "ROBOTIS X" in p["example"] and not p["servo_12v"][1]:
            found.append(f"{name}: a servo without power from SERVO_12V")
        # The controllers live through a stop. On SERVO_12V they would go off with it, and eyes and lights with them.
        if name.endswith("controller") and (p["servo_12v"] != [0, 0] or not p["on_5v"][1]):
            found.append(f"{name}: a controller has to live on ON_5V")
    return found


def _wrong_power(e: dict) -> list[str]:
    found, plug = [], e["ports"]["connector"]
    pins = list(plug["pins"].values())
    if sorted(plug["pins"]) != list(range(1, 13)):
        found.append("the plug does not have the contacts 1 to 12")
    for rail, back in (("SERVO_12V", "0V_SERVO"), ("ON_5V", "0V")):
        if pins.count(rail) != pins.count(back):
            found.append(f"{rail} has another number of contacts than its return")
    for rail, r in e["power"]["rails"].items():
        if sum(q["amps"] for q in r["ports"].values()) > r["converter_amps"]:
            found.append(f"{rail}: the ports may take more than the converter gives")
        carries = pins.count(rail) * plug["contact_current"]
        for port, q in r["ports"].items():
            if q["fuse"] < 1.3 * q["amps"]:
                found.append(f"{rail} at {port}: the fuse would blow in normal use")
            if port in e["ports"]["places"] and q["fuse"] > carries:
                found.append(f"{rail} at {port}: the fuse does not protect the plug")
    if e["power"]["rails"]["SERVO_12V"]["stop"] != "off":
        found.append("a stop does not take SERVO_12V")
    return found


def _wrong_pins(e: dict) -> list[str]:
    data, used = e["data"], set(ROBOT["controller"]["pins"].values())
    ours = [*data["teensy_pins"].values(), *data["teensy_spare"]]
    found = [f"Teensy pin {p} is taken in robot.yaml" for p in ours if p in used]
    if len(set(ours)) != len(ours) or set(ours) | used != set(range(42)):
        found.append("the lists of Teensy pins have a pin twice, or forget one")
    usb = data["jetson_usb"]
    if usb["camera"] + usb["teensy"] + usb["hub"] + usb["free"] != usb["total"]:
        found.append("the computer's USB sockets do not add up")
    if sum(v for k, v in data["hub_ports"].items() if k != "total") > data["hub_ports"]["total"]:
        found.append("the hub has too few sockets")
    return found


def test_everything_planned_fits():
    assert problems(E) == []


def changed(path: str, value) -> dict:
    """A copy of the file with one value replaced. path looks like "parts.purr.kg"."""
    data = copy.deepcopy(E)
    *parents, last = path.split(".")
    target = data
    for key in parents:
        target = target[key]
    assert last in target
    target[last] = value
    return data


@pytest.mark.parametrize("path, value, complaint", [
    ("parts.back_touch.kg", 0.4, "back: 0.* kg planned, 0.23 kg reserved"),
    ("parts.moving_frill.kg", 0.4, "with moving_frill: head: 0.* kg planned, 0.35 kg reserved"),
    ("parts.voice_box.on_5v", [0.3, 2.4], "ON_5V at voice: 2.4 A planned, 2 A reserved"),
    ("parts.moving_frill.servo_12v", [0.1, 3.0], "with moving_frill: SERVO_12V at neck: * planned, 5.5 A reserved"),
    ("power.small_servos.shared", {}, "neck: 5.* A for the small servos, their converter gives 5 A"),
    ("power.small_servos.shared.neck", 5.5, "neck: 5.5 A for the small servos, their converter gives 5 A"),
    ("power.small_servos.converter_amps", 2, "tail: 2.4 A for the small servos, their converter gives 2 A"),
    ("parts.jaw_servo.on_5v", [0.1, 0.5], "jaw_servo: a servo on ON_5V, where no stop reaches it"),
    ("parts.head_controller.servo_12v", [0.02, 0.05], "head_controller: a controller has to live on ON_5V"),
    ("parts.purr.channel", "hum", "purr: unknown channel hum"),
    ("parts.purr.basis", "", "purr: say where the numbers come from"),
    ("parts.roll_servo.example", "ROBOTIS XC330-T288-T", "roll_servo: add the page of its example to sources"),
    ("mass.most", 0.4, "together: 0.* kg planned, 0.4 kg reserved"),
    ("power.rails.SERVO_12V.stop", "on", "a stop does not take SERVO_12V"),
    ("power.rails.SERVO_12V.converter_amps", 8, "SERVO_12V: the ports may take more than the converter gives"),
    ("power.rails.ON_5V.ports.neck.fuse", 15, "ON_5V at neck: the fuse does not protect the plug"),
    ("power.rails.ON_5V.ports.neck.fuse", 2, "ON_5V at neck: the fuse would blow in normal use"),
    ("data.teensy_pins.light_1", 22, "Teensy pin 22 is taken in robot.yaml"),
    ("data.hub_ports.total", 3, "the hub has too few sockets"),
])
def test_a_wrong_number_is_noticed(path, value, complaint):
    found = problems(changed(path, value))
    assert any(fnmatch(line, complaint) for line in found), found


def test_servo_power_follows_the_stop_line():
    """The converter's enable pin: high while no stop is active, low after a stop and with a broken wire."""
    s = E["power"]["servo_enable"]
    up, down, leak = s["series_ohm"], s["pull_down_ohm"], s["converter_pull_up_ohm"]
    for bus in (ROBOT["bus_voltage"]["min"], ROBOT["bus_voltage"]["trip"]):
        for stop_line in (24 * 0.9, 24 * 1.1):
            on = ((stop_line - s["diode_v"]) / up + bus / leak) / (1 / up + 1 / down + 1 / leak)
            assert 3.5 < on < 5.5
        assert bus * down / (down + leak) < 0.3              # the diode blocks, or the wire is gone


# --- the body ---------------------------------------------------------------------------------------------------------

WIDE = {n: Step(outward=E["posture"]["wide"]["feet_outward"]) for n in LEGS}


@pytest.mark.parametrize("wide", [False, True])
def test_the_body_reaches_what_the_file_promises(wide):
    promised = E["posture"]["wide" if wide else "range"]
    start = Posture(feet=WIDE if wide else {})
    for key, ends in promised.items():
        if key == "feet_outward":
            continue
        for sign, end in zip((-1, 1), ends):
            far, why = furthest(key, sign, start)
            assert 0 <= sign * (far - end) <= 1.5, f"{key}: {end} promised, {far:.1f} possible ({why})"


def test_the_ranges_do_not_add_up():
    """Each range holds for one motion alone, and the document warns about it. Whoever mixes motions asks the solver."""
    ends = E["posture"]["range"]
    assert not allowed(Posture(**{key: high for key, (_, high) in ends.items()}))
    assert STUDY["reach"]["mixtures inside the range that can be reached"] < 0.5


def test_a_front_foot_can_leave_the_floor():
    free = E["posture"]["front_left_foot_free"]
    assert allowed(Posture(**free, feet={"fl": Step(up=80)}))
    assert allowed(Posture(**(free | {"left": -free["left"]}), feet={"fr": Step(up=80)}))
    loads = STUDY["reach"]["on three feet"]["load_N"]           # simulated: the other three carry the robot
    assert loads["fl"] == 0 and min(loads[n] for n in ("fr", "rl", "rr")) > 10
    kg = ROBOT["chassis"]["mass_expected"]
    assert sum(loads.values()) == pytest.approx(9.81 * kg, abs=2)


def posture_of(pose: dict) -> Posture:
    feet: dict[str, Step] = {}
    for name, step in pose.get("feet", {}).items():
        feet |= {leg: Step(**step) for leg in (LEGS if name == "all" else [name])}
    return Posture(**pose["body"], feet=feet)


@pytest.mark.parametrize("name", E["poses"])
def test_every_pose_is_inside_the_limits(name):
    pose = E["poses"][name]
    why, room = tightest(posture_of(pose))
    assert room >= 1.0, f"{name} leaves {room:.1f}° at {why}"
    joints = pose["joints"]
    for joint, angle in joints.items():
        low, high = E["joints"][joint]["range_deg"]
        assert low <= angle <= high, f"{name}: {joint}"
    assert keeps_the_guard(joints), name
    study = STUDY["poses"][name]
    assert study["room"] == pytest.approx(room, abs=0.1), "run python -m cad.body.study poses"
    assert study["stands"] and max(study["torque"], study["simulated"]) < 0.8


def keeps_the_guard(joints: dict[str, float]) -> bool:
    pitch, yaw, roll, jaw = (joints.get(n, 0.0) for n in ("neck_pitch", "neck_yaw", "neck_roll", "jaw"))
    guard, down, up, turn = E["guard"], max(0.0, pitch), max(0.0, -pitch), abs(yaw) / 2
    legs = guard["with_half_the_turn"]
    return (down + jaw <= guard["nose_down_plus_jaw"] and 2 * up + abs(roll) <= guard["twice_nose_up_plus_tilt"]
            and down + jaw + turn <= legs["nose_down_plus_jaw"] and up + abs(roll) + turn <= legs["nose_up_plus_tilt"])


def test_the_guard_refuses_the_corners():
    assert keeps_the_guard({"neck_pitch": 28}) and keeps_the_guard({"jaw": 25})
    assert keeps_the_guard({"neck_roll": -25, "neck_yaw": 35})
    assert not keeps_the_guard({"neck_pitch": 20, "jaw": 15})
    assert not keeps_the_guard({"neck_pitch": -25, "neck_roll": -20})
    assert not keeps_the_guard({"neck_pitch": 15, "neck_yaw": 30})
    assert not keeps_the_guard({"neck_pitch": -10, "neck_roll": 25, "neck_yaw": 30})


def _turn(axis: str, a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


def test_the_angles_put_the_feet_where_they_belong():
    """Forward again, on a way of its own: from the solved angles to the line on which each sole touches the floor."""
    rng, count = np.random.default_rng(3), 0
    size = {"forward": 60, "left": 50, "up": 45, "lean": 9, "bow": 9, "twist": 10}
    while count < 60:
        p = Posture(**{k: float(rng.uniform(-v, v)) for k, v in size.items()})
        if not allowed(p):
            continue
        count += 1
        body = _turn("z", math.radians(p.twist)) @ _turn("y", math.radians(p.bow)) @ _turn("x", math.radians(p.lean))
        for name, leg in solve(p).items():
            spec = ROBOT["legs"][name]
            g, side = ROBOT["geometry"][spec["end"]], spec["side"]
            roll = _turn("x", side * math.radians(leg.roll))
            pitch = roll @ _turn("y", math.radians(leg.pitch))
            shank = pitch @ _turn("y", SENSE[name] * math.radians(leg.flexion))
            foot = shank @ _turn("y", math.radians(leg.ankle))
            ankle = np.array(spec["hip"]) + roll @ [0, side * OFFSET, 0]
            ankle = ankle + pitch @ [g["knee"][0], 0, g["knee"][1]] + shank @ [g["ankle"][0], 0, g["ankle"][1]]
            axis = np.array(p.origin) + body @ (ankle + foot @ [0, 0, -SOLE_DROP])      # middle of the sole's cylinder
            along = body @ foot @ [1, 0, 0]
            assert abs(along[2]) < 1e-9, "the sole does not lie flat"
            assert axis[2] == pytest.approx(SOLE_R, abs=1e-5), "the sole floats or sinks in"
            # The cylinder has rolled sideways by its radius times the angle. Undo that: the foot must be at its place.
            across = np.array([-along[1], along[0]])
            tilt = -math.asin((body @ foot @ [0, 1, 0])[2])
            home = np.array([spec["hip"][0], spec["hip"][1] + side * OFFSET])
            assert np.allclose(axis[:2] - SOLE_R * tilt * across, home, atol=1e-5)


def test_margins_name_the_limit_that_stops():
    low, high = JOINTS["fl_roll"]["soft_deg"]
    room = margins(solve(Posture()))
    assert room["fl_roll low"] == pytest.approx(-low, abs=1e-3)
    assert room["fl_roll high"] == pytest.approx(high, abs=1e-3)
    assert room["rl_ankle high"] == pytest.approx(ANKLE[1], abs=1e-3)
    assert tightest(Posture(up=-70))[1] < 0 and not allowed(Posture(up=-70))
    assert tightest(Posture(up=400))[1] == -math.inf        # the legs are too short for this


# --- head and tail ----------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", E["joints"])
def test_joint(name):
    j, study = E["joints"][name], STUDY["joints"][name]
    (low, high), (first, last) = j["range_deg"], j["stop_deg"]
    assert first <= low - 2 and high + 2 <= last, "the hard stop has to stand behind the software limit"
    assert low <= 0 <= high
    assert np.linalg.norm(j["axis"]) == pytest.approx(1)
    turn, seconds = j["fastest"]
    assert turn <= high - low
    assert j["speed"] == pytest.approx(1.875 * turn / seconds, abs=1), "peak speed of a move with smooth ends"
    assert study["torque"] <= j["torque"], "run python -m cad.body.study joints"
    clutch = E["ports"]["clutch"].get(name)
    # In the head, where the clutches are drawn, cad/tests/test_head.py also holds them against the servos.
    assert clutch is None or clutch >= 1.25 * j["torque"], "the clutch would slip in a gesture"
    felt = max(found.get(name, 0.0) for found in STUDY["feet"]["moving"].values())
    if felt:
        assert felt <= j["shock"] <= clutch, "the clutch would slip while the robot walks or stomps"


def test_head_and_tail_stay_where_they_are_without_power():
    """Friction holds what the spring leaves over: at every allowed angle, in every direction, with the reserve used."""
    for joint, b in E["balance"].items():
        friction = b.get("full", b)["friction"]
        assert friction == STUDY["joints"][joint]["friction"], "run python -m cad.body.study joints"
        left = STUDY["joints"][joint]["weight"]
        if joint == "jaw":                                  # its spring may shut the mouth: 2 N, 30 mm from the hinge
            assert left <= 0.03 * 2.2
        else:
            assert friction >= 1.05 * left, joint
    for state, b in STUDY["balance"].items():
        joint, load = state.split()
        spring = E["balance"][joint][load]
        assert b["friction"] == spring["friction"] and b["mismatch"] < spring["friction"], state
        assert load == "today" or b["coil_spring"] < spring["friction"], "the drawn spring: cad/head, cad/body"


def test_the_pinch_table_belongs_to_the_present_clutches():
    found, clutch = STUDY["pinch"], E["ports"]["clutch"]
    assert found["jaw"]["30 mm from the hinge"]["push_N"] == round(1000 * clutch["jaw"] / 30), "study pinch is old"
    # The document warns that these places hurt a finger. If they no longer do, the text has to change with them.
    assert found["neck opening, neck"]["most_N"] > 78 and found["skull and frill, front hips"]["most_N"] > 78


def test_the_foot_lets_go_between_a_gesture_and_a_fall():
    b, rating, study = E["ports"]["breakaway"], E["ports"]["rating"], STUDY["feet"]
    hardest = max(v for found in study["moving"].values() for k, v in found.items() if k.endswith("Nm"))
    assert hardest <= b["normal_peak"] <= b["torque"] - b["tolerance"]
    assert b["torque"] + b["tolerance"] < study["tipping"]["at_port_Nm"], "a pull would tip the robot first"
    assert not any(found.get("fell") for found in study["moving"].values())
    assert 2 * (b["torque"] + b["tolerance"]) <= rating["torque"]
    assert b["cable_slack"] > b["lanyard"], "the cord has to come tight before the cables do"


def test_the_robot_can_carry_the_whole_reserve():
    """The study was made with the masses of the file, and no leg drive gets too hot with all of them."""
    kg = ROBOT["chassis"]["mass_expected"] + sum(p["most"] for p in E["mass"]["places"].values())
    whole = STUDY["walking"]["runs"]["the whole reserve"]
    assert whole["kg"] == pytest.approx(kg, abs=0.02), "run python -m cad.body.study walking"
    assert max(max(whole[gait]) for gait in ("walk", "brisk", "trot")) <= 1.0
    assert max(STUDY["still"]["full"].values()) <= 1.0
