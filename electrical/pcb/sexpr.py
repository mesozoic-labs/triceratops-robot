# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads and writes the bracket format of KiCad's files. Quoted("0V") is a text with quotes, "at" a word without."""

from __future__ import annotations

import re

TOKEN = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')


class Quoted(str):
    """A text that stands in quotes in the file."""


def parse(text: str) -> list:
    """The first expression in a text, as nested lists."""
    stack: list[list] = [[]]
    for m in TOKEN.finditer(text):
        if m[1]:
            stack.append([])
        elif m[2]:
            done = stack.pop()
            stack[-1].append(done)
            if len(stack) == 1:
                break
        elif m[3] is not None:
            stack[-1].append(Quoted(re.sub(r"\\(.)", lambda x: {"n": "\n"}.get(x[1], x[1]), m[3])))
        else:
            stack[-1].append(m[4])
    return stack[0][0]


def every(node: list, *names: str) -> list[list]:
    """All children with this name. More names go down one level each."""
    found = [node]
    for name in names:
        found = [child for one in found for child in one if isinstance(child, list) and child and child[0] == name]
    return found


def get(node: list, *names: str, default=None):
    """The first value of the first child with this name."""
    found = every(node, *names)
    return found[0][1] if found and len(found[0]) > 1 else default


def number(x: float) -> str:
    out = f"{x:.4f}".rstrip("0").rstrip(".")
    return out.replace("-0", "0") if abs(x) < 5e-5 else out


def dump(node, depth: int = 0) -> str:
    """The text of nested lists and tuples. A list whose children are only words stays in one line."""
    if isinstance(node, Quoted):
        return '"' + node.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'
    if isinstance(node, (int, float)) and not isinstance(node, bool):
        return number(node)
    if isinstance(node, str):
        return node
    simple = all(not isinstance(x, (list, tuple)) for x in node) or (len(node) <= 8 and all(
        not isinstance(x, (list, tuple)) or all(not isinstance(y, (list, tuple)) for y in x) for x in node)
        and node[0] not in ("symbol", "footprint", "sheet"))
    if simple:
        return "(" + " ".join(dump(x) for x in node) + ")"
    pad = "\t" * (depth + 1)
    head = []
    rest = list(node)
    while rest and not isinstance(rest[0], (list, tuple)):
        head.append(dump(rest.pop(0)))
    return "(" + " ".join(head) + "".join("\n" + pad + dump(x, depth + 1) for x in rest) + "\n" + "\t" * depth + ")"
