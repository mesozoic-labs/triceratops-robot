# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""ros2_ws/src/trike_hardware/generated_from.txt: from which robot.yaml and link.yaml the generated files come.

The build of the driver compares it with the two files. So nobody drives a motor with a limit that was changed in YAML
only: the change reaches the code through robot/generate.py, which writes this file together with all the others.
"""

from __future__ import annotations

import hashlib

from definition import LINK_SOURCE, SOURCE

OUTPUT = "ros2_ws/src/trike_hardware/generated_from.txt"


def render(d: dict) -> str:
    return "".join(f"{p.name} {hashlib.sha256(p.read_bytes()).hexdigest()}\n" for p in (SOURCE, LINK_SOURCE))
