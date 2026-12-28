# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Finds and runs KiCad 9's command line program."""

from __future__ import annotations

import os
import shutil
import subprocess


class NoKicad(RuntimeError):
    pass


def run(*words: object) -> str:
    program = os.environ.get("KICAD_CLI") or shutil.which("kicad-cli")
    if not program:
        raise NoKicad("kicad-cli is missing: install KiCad 9, or let KICAD_CLI name it")
    done = subprocess.run([program, *map(str, words)], capture_output=True, text=True)
    if done.returncode:
        raise RuntimeError(f"kicad-cli {' '.join(map(str, words[:3]))}: {done.stdout}{done.stderr}")
    return done.stdout
