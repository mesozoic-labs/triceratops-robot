# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Load and check link.yaml, and work out where each field sits in its message."""

from __future__ import annotations

from pathlib import Path

import yaml

SOURCE = Path(__file__).resolve().parent / "link.yaml"
SIZES = {"u8": 1, "i8": 1, "char": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4, "f32": 4}
HEADER_SIZE = 8
CRC_SIZE = 4
MAX_PAYLOAD = 1024


class LinkError(ValueError):
    """link.yaml says something that cannot work."""


def load(path: Path = SOURCE) -> dict:
    link = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    check(link)
    return link


def layout(link: dict, fields: list[dict]) -> tuple[list[dict], int]:
    """Each field with its offset and size, and the size of the whole. Fields must fall on their natural boundary."""
    out, at = [], 0
    for field in fields:
        count = field.get("count", 1)
        if field["type"] in SIZES:
            unit = align = SIZES[field["type"]]
        else:
            _, unit = layout(link, link["structs"][field["type"]]["fields"])
            align = 4
        if at % align:
            raise LinkError(f"{field['name']} would sit at byte {at}: move it or add padding")
        out.append({**field, "count": count, "offset": at, "size": unit * count})
        at += unit * count
    return out, at


def check(link: dict) -> None:
    if link.get("schema") != "triceratops.link/v1":
        raise LinkError("unknown schema")
    if layout(link, link["header"])[1] != HEADER_SIZE:
        raise LinkError(f"the header must be {HEADER_SIZE} bytes")
    for name, struct in link["structs"].items():
        if layout(link, struct["fields"])[1] % 4:
            raise LinkError(f"{name}: a struct must be a multiple of 4 bytes")
    ids = [m["id"] for m in link["messages"].values()]
    if len(set(ids)) != len(ids):
        raise LinkError("two messages share a number")
    for name, message in link["messages"].items():
        _, size = layout(link, message["fields"])
        if size % 4 or size > MAX_PAYLOAD:
            raise LinkError(f"{name}: {size} bytes must be a multiple of 4 and at most {MAX_PAYLOAD}")
        if (message["from"] == "board") != (message["id"] >= 0x80) and message["from"] != "both":
            raise LinkError(f"{name}: numbers from 0x80 belong to the board")
        for field in message["fields"]:
            if "enum" in field and field["enum"] not in link["enums"]:
                raise LinkError(f"{name}.{field['name']}: unknown enum")
            if "flags" in field and field["flags"] not in link["flags"]:
                raise LinkError(f"{name}.{field['name']}: unknown flags")
    for group in ("enums", "flags"):
        for name, item in link[group].items():
            for key in item["values"]:
                if not isinstance(key, str):
                    raise LinkError(f'{name}: YAML read a name as {key}. Put quotes around names such as "OFF" and "ON"')
            numbers = [v[0] for v in item["values"].values()]
            if len(set(numbers)) != len(numbers):
                raise LinkError(f"{name}: two values share a number")
