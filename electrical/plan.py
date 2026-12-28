# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads tests.yaml and works out what each row should show."""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import yaml

from electrical.boards import load_boards
from electrical.meter import Meter
from electrical.netlist import Wiring, WiringError, split

SOURCE = Path(__file__).with_name("tests.yaml")


@dataclass(frozen=True)
class Reading:
    row: dict
    start: str
    end: str
    unit: str                       # ohm or volt
    value: float

    @property
    def good(self) -> bool:
        low, high = self.row[self.unit]
        return low <= self.value and (high is None or self.value <= high)


@lru_cache
def tests() -> dict:
    return yaml.safe_load(SOURCE.read_text())


def many(x: str | list[str]) -> list[str]:
    return x if isinstance(x, list) else [x]


def exists(w: Wiring, end: str) -> None:
    device, terminal = split(end)
    if not (device in w.devices and terminal in w.terminals(device)) and not any(
            end in b.pins or end in b.test_points for b in load_boards().values()):
        raise WiringError(f"tests.yaml: {end} does not exist")


def readings(w: Wiring, setup: str) -> list[Reading]:
    """Every row of the tests before power that can be worked out."""
    states: dict[tuple, list[tuple[dict, str]]] = {}
    for row in [*tests()["cold"]["box"], *tests()["cold"][setup]]:
        if not row.get("by_hand"):
            key = *(tuple(row.get(k, ())) for k in ("pressed", "without", "pulled")), row.get("plugs", False)
            for end in many(row["to"]):
                exists(w, row["from"])
                exists(w, end)
                states.setdefault(key, []).append((row, end))
    out = []
    for (pressed, without, pulled, plugs), some in states.items():
        meter = Meter(w, setup, pressed=pressed, without=without, pulled=pulled, plugs=plugs)
        values = meter.ohms([(row["from"], end) for row, end in some])
        out += [Reading(row, row["from"], end, "ohm", value) for (row, end), value in zip(some, values)]
    return out


def voltages(w: Wiring, setup: str) -> Iterator[Reading]:
    """Every row of the first power, no drive plugged in."""
    for stage in tests()["live"]:
        meter = Meter(w, setup, on=stage.get("relays", ()), clamp=stage.get("clamp", False))
        sources = {"XD0.F": 0.0, **stage["sources"]}
        for row in stage["rows"]:
            for end in many(row["to"]) if not row.get("by_hand") else ():
                exists(w, row["from"])
                exists(w, end)
                turned = row["from"].endswith(("GND1", "0V")) and not end.endswith(("GND1", "0V"))
                a, b = (end, row["from"]) if turned else (row["from"], end)
                yield Reading(row, a, b, "volt", meter.volt(a, sources) - meter.volt(b, sources))
