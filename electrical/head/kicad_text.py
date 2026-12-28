# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads and writes the bracket format of KiCad's files, and finds symbols in its libraries."""

from __future__ import annotations

import copy
import os
import re
from functools import lru_cache
from pathlib import Path

from electrical.head.kicad import NoKicad

TOKEN = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')
SYMBOLS = Path(os.environ.get("KICAD9_SYMBOL_DIR", "/usr/share/kicad/symbols"))
HERE = Path(__file__).parent


class Text(str):
    """A word that stands in quotes in the file."""


def unescape(match: re.Match) -> str:
    return "\n" if match[1] == "n" else match[1]


def parse(text: str) -> list:
    """The first bracket of a text as nested lists."""
    stack: list[list] = [[]]
    for m in TOKEN.finditer(text):
        if m[1]:
            stack.append([])
        elif m[2]:
            done = stack.pop()
            stack[-1].append(done)
            if len(stack) == 1:
                break
        else:
            stack[-1].append(Text(re.sub(r"\\(.)", unescape, m[3])) if m[3] is not None else m[4])
    return stack[0][0]


def dump(node: object, depth: int = 0) -> str:
    if isinstance(node, Text):
        return '"' + node.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'
    if isinstance(node, float):
        return f"{node:.4f}".rstrip("0").rstrip(".")
    if not isinstance(node, (list, tuple)):
        return str(node)
    if not any(isinstance(x, (list, tuple)) for x in node):
        return "(" + " ".join(dump(x) for x in node) + ")"
    words = " ".join(dump(x) for x in node if not isinstance(x, (list, tuple)))
    lists = "".join("\n" + "\t" * (depth + 1) + dump(x, depth + 1) for x in node if isinstance(x, (list, tuple)))
    return f"({words}{lists}\n" + "\t" * depth + ")"


def every(node: list, name: str) -> list[list]:
    return [x for x in node if isinstance(x, list) and x and x[0] == name]


def first(node: list, name: str) -> list:
    return every(node, name)[0]


@lru_cache
def library(name: str) -> list:
    home = HERE if name == "head" else SYMBOLS
    if not home.exists():
        raise NoKicad("the symbols of KiCad 9 are missing: install it, or let KICAD9_SYMBOL_DIR name their folder")
    return parse((home / f"{name}.kicad_sym").read_text())


@lru_cache
def symbol(full_name: str) -> list:
    """A symbol as a drawing wants it: with everything that it takes over from another symbol."""
    folder, name = full_name.split(":")
    own = next(s for s in every(library(folder), "symbol") if s[1] == name)
    base = every(own, "extends")
    if base:
        parent = copy.deepcopy(symbol(f"{folder}:{base[0][1]}"))
        changed = {p[1]: p for p in every(own, "property")}
        kept = [changed.pop(x[1], x) if isinstance(x, list) and x[0] == "property" else x for x in parent]
        for unit in every(kept, "symbol"):
            unit[1] = Text(unit[1].replace(base[0][1], name))
        own = [kept[0], Text(name), *kept[2:], *changed.values()]
    out = copy.deepcopy(own)
    out[1] = Text(full_name)
    return out


def pins(full_name: str) -> dict[int, dict[str, tuple[float, float, float, str, str]]]:
    """Unit -> contact -> x, y (upward), angle, name, kind. Unit 0 belongs to all units."""
    out: dict[int, dict] = {}
    for unit in every(symbol(full_name), "symbol"):
        number = int(unit[1].rsplit("_", 2)[1])
        for pin in every(unit, "pin"):
            x, y, angle = map(float, first(pin, "at")[1:4])
            out.setdefault(number, {})[first(pin, "number")[1]] = (x, y, angle, first(pin, "name")[1], pin[1])
    return out
