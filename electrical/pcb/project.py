# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What schematic, board and checks share: names, sheets, nets, and where KiCad's tools are."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import uuid
from functools import lru_cache
from pathlib import Path

import yaml

from electrical.boards import OPEN, load_boards, types

HERE = Path(__file__).parent
NAME = "TR-E-101-102"
TITLE = "Controller and supervisor"
REVISION = "A"
DATE = "2026-12-24"                 # of this revision
CREDIT = "Triceratops robot by Michael Kudlaty, Mesozoic Labs"
ADDRESS = "https://github.com/mesozoic-labs/triceratops-robot"
LICENSE = "CERN-OHL-P-2.0"
SHEETS = {"TR-E-101": "controller", "TR-E-102": "supervisor"}      # each half of the board is one sheet
PROJECT, SCHEMATIC, BOARD = (HERE / f"{NAME}.{end}" for end in ("kicad_pro", "kicad_sch", "kicad_pcb"))

# Nets that need more than the usual distance or width. The supervisor's outputs hold the coils of K2 and K3: 24 V on
# K3+ or RES would hold K3 for good. K2- jumps above 30 V for a moment whenever its coil is switched off, and so do the
# CAN lines when 48 V touch them. The heartbeat and the servo power each have a class of their own. "limits" is what the
# comparators compare. "own beat" is what goes on beating when the program hangs.
CLASSES = {
    "supervisor": {"clearance": 0.5, "track_width": 0.6,
                   "nets": ["24V", "24V_F", "V24", "PUMP", "PUMP_IN", "1Y", "2Y", "OV_C", "OV_B"]},
    "holds K3": {"clearance": 0.5, "track_width": 0.6, "nets": ["K3+", "RES"]},
    "over 30 V": {"clearance": 0.6, "track_width": 0.6, "nets": ["K2-"]},
    "can": {"clearance": 0.6, "track_width": 0.3,
            "nets": [f"CAN{n}_{e}" for n in range(3) for e in "HLSR"] + ["CAN_0V"]},
    "24 V": {"clearance": 0.3, "track_width": 0.3,
             "nets": ["STOP", "STOP_A", "FB", "FB_A", "SERVO_A", "LAMP_R", "LAMP_G"]},
    "heartbeat": {"clearance": 0.3, "track_width": 0.25, "nets": ["P4", "HB_C", "HB"]},
    "permit": {"clearance": 0.25, "track_width": 0.25,
               "nets": ["P2", "P3", "P5", "PERMIT_C", "PERMIT", "EN12", "EN34"]},
    "limits": {"clearance": 0.2, "track_width": 0.25, "nets": ["BUS", "BUS80", "SUP", "SUP80", "VREF", "REF40"]},
    "servo": {"clearance": 0.3, "track_width": 0.25, "nets": ["SERVO_N", "SERVO_G", "SERVO_EN"]},
    "own beat": {"clearance": 0.2, "track_width": 0.25, "nets": ["P6", "FAN_N", "FAN_S", "FAN", "P9", "DRDY_C", "DRDY",
                                                                 "P0", "P1", "P22", "P23", "P30", "P31"]},
    "ground": {"clearance": 0.2, "track_width": 0.5, "nets": ["0V"]},
    "power": {"clearance": 0.2, "track_width": 0.8,
              "nets": ["5V", "5V_R", "5V_D", "5V_MID", "5V_IO", "VIN", "V5", "LIGHT_5V", "LIGHT_1V", "LIGHT_2V", "3V3X",
                       "3V3_EXT", "5V_EXT", "3V3S"]},
}
# What the check of the schematic makes of each finding, where KiCad's own choice does not fit
ERC: dict[str, str] = {}
DEFAULT = {"clearance": 0.2, "track_width": 0.25}
ALL = {"Default", *CLASSES}
# Tracks and areas that keep more distance than the pins of the parts allow: why, classes, from which classes, mm. The
# last one that fits counts. ROOM is more than electrical/pcb/shorts.py calls a neighbor.
ROOM = 1.05
FAR = [("a net that can pass 30 V", {"over 30 V"}, ALL - {"over 30 V"}, ROOM),
       ("a net that can pass 30 V (CAN)", {"can"}, ALL - {"can"}, 1.0),
       ("24 V would kill the Teensy", {"24 V"}, ALL - {"24 V", "ground", "can", "over 30 V"}, 0.5),
       ("a short here takes a guard away. There is room for 0 V in between", {"heartbeat", "permit", "servo"},
        ALL - {"ground", "can", "over 30 V"}, ROOM),
       ("a short here shifts a limit", {"limits"}, {"limits", "supervisor", "power"}, ROOM),
       ("a short here can hold K3 whatever the program does", {"holds K3"}, ALL - {"ground", "holds K3"}, ROOM)]

GUARD_NETS = {"permit", "heartbeat", "servo", "24 V", "holds K3", "limits"}
SUPPLY_NETS = {"power", "supervisor"}       # their areas inside the board keep ROOM from everything that crosses them


def rules() -> str:
    """Rules for the check of the board that go beyond the classes."""
    has = lambda who, classes: " || ".join(f"{who}.hasNetclass('{c}')" for c in sorted(classes))            # noqa: E731
    out = ["(version 1)"]
    for why, one, other, least in FAR:
        condition = f"({has('A', one)}) && ({has('B', other)}) && A.Type != 'Pad' && B.Type != 'Pad'"
        out.append(f'\n(rule "{why}"\n\t(condition "{condition}")\n\t(constraint clearance (min {least}mm)))')
    out.append(f'\n(rule "a supply area stays away from the pins of the guards"\n\t(condition "A.Type == \'Zone\' && '
               f"({has('A', SUPPLY_NETS)}) && ({has('B', GUARD_NETS)})\")\n\t(constraint clearance (min {ROOM}mm)))")
    return "\n".join(out) + "\n"


class ToolError(RuntimeError):
    pass


@lru_cache
def layout() -> dict:
    return yaml.safe_load((HERE / "layout.yaml").read_text())


def net_name(number: str, net: str) -> str:
    """The net as KiCad names it: with the sheet in front, because both halves have a 0V of their own."""
    return f"/{SHEETS[number]}/{net}"


def pad_nets() -> dict[str, str]:
    """Every pad of the board that has a net: R101.1 -> /controller/STOP."""
    return {pad: net_name(number, net) for number, b in load_boards().items() for pad, net in b.pads().items()}


def open_pads() -> dict[str, str]:
    """Pads that stay open, with the net that KiCad invents for each."""
    return {f"{p['id']}.{pad}": f"unconnected-({p['id']}-{pin}-Pad{pad})"
            for b in load_boards().values() for p in b.parts
            for pin, pad in types()[p["type"]]["pads"].items() if p["pins"].get(pin) == OPEN}


def class_of(net: str) -> str:
    """The class of a net without its sheet."""
    return next((name for name, c in CLASSES.items() if net in c["nets"]), "Default")


def identity(*what: object) -> str:
    """The same id for the same thing every time, so that a file made twice is the same file."""
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "/".join([ADDRESS, NAME, *map(str, what)])))


def tool(name: str) -> str:
    """The path of kicad-cli, or of a Python that has KiCad's module pcbnew."""
    if name == "kicad-cli":
        found = os.environ.get("KICAD_CLI") or shutil.which("kicad-cli")
        if not found:
            raise ToolError("kicad-cli is not found. Install KiCad 9, or set KICAD_CLI to its path")
        return found
    for one in (os.environ.get("KICAD_PYTHON"), "/usr/bin/python3", shutil.which("python3")):
        if one and subprocess.run([one, "-c", "import pcbnew"], capture_output=True).returncode == 0:
            return one
    raise ToolError("no Python with KiCad's module pcbnew is found. Set KICAD_PYTHON to the one that comes with KiCad")


def run(*command: object, folder: Path | None = None) -> str:
    done = subprocess.run([str(c) for c in command], cwd=folder, capture_output=True, text=True)
    if done.returncode:
        raise ToolError(f"{' '.join(map(str, command[:4]))} ...\n{done.stdout[-1500:]}\n{done.stderr[-1500:]}")
    return done.stdout


def project_text() -> str:
    """The project file: the rules that the two checks of KiCad use."""
    def one(name: str, clearance: float, track_width: float, priority: int, nets: object = None) -> dict:
        return {"bus_width": 12, "clearance": clearance, "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25,
                "diff_pair_width": 0.2, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1, "name": name,
                "pcb_color": "rgba(0, 0, 0, 0.000)", "priority": priority, "schematic_color": "rgba(0, 0, 0, 0.000)",
                "track_width": track_width, "via_diameter": 0.6, "via_drill": 0.3, "wire_width": 6}
    names = sorted(set(pad_nets().values()))
    data = {
        "board": {"design_settings": {
            "defaults": {"zones": {"min_clearance": 0.25}}, "meta": {"version": 2},
            "rule_severities": {"footprint_symbol_mismatch": "error", "missing_footprint": "error",
                                "net_conflict": "error", "extra_footprint": "error", "duplicate_footprints": "error",
                                "isolated_copper": "warning",
                                "lib_footprint_issues": "ignore", "lib_footprint_mismatch": "ignore"},
            "rules": {"max_error": 0.005, "min_clearance": 0.15, "min_connection": 0.15,
                      "min_copper_edge_clearance": 0.4, "min_hole_clearance": 0.25, "min_hole_to_hole": 0.3,
                      "min_resolved_spokes": 2, "min_text_height": 0.75,
                      "min_text_thickness": 0.11, "min_through_hole_diameter": 0.3, "min_track_width": 0.2,
                      "min_via_annular_width": 0.13, "min_via_diameter": 0.5, "use_height_for_length_calcs": True}}},
        "erc": {"rule_severities": ERC},
        "meta": {"filename": PROJECT.name, "version": 3},
        "net_settings": {
            "classes": [one("Default", DEFAULT["clearance"], DEFAULT["track_width"], 2147483647),
                        *(one(name, c["clearance"], c["track_width"], n)
                          for n, (name, c) in enumerate(CLASSES.items()))],
            "meta": {"version": 4}, "net_colors": None, "netclass_assignments": None,
            "netclass_patterns": [{"netclass": class_of(n.split("/")[-1]), "pattern": n} for n in names
                                  if class_of(n.split("/")[-1]) != "Default"]},
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
        "sheets": [], "text_variables": {}}
    return json.dumps(data, indent=2) + "\n"


def write_project() -> None:
    PROJECT.write_text(project_text())
    PROJECT.with_suffix(".kicad_dru").write_text(rules())
