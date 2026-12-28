# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Reads circuit.yaml: the parts, contacts and nets of the head's two circuit boards."""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import yaml

HERE = Path(__file__).parent


@dataclass(frozen=True)
class Part:
    """One part on a board: where each of its contacts goes, and where it sits (x, y, turned by degrees)."""
    ref: str
    what: str
    shape: dict
    buy: dict
    nets: dict[str, str | None]
    at: tuple[float, float, float]
    group: int

    def net(self, contact: str) -> str | None:
        return self.nets.get(contact)

    @property
    def symbol(self) -> str:
        return self.shape["symbol"]

    @property
    def footprint(self) -> str:
        return self.shape["footprint"]


@dataclass(frozen=True)
class Board:
    id: str
    name: str
    revision: int
    size: tuple[float, float]
    holes: list[tuple[float, float]]
    layers: int
    thickness: float
    groups: list[dict]
    names: dict[str, str]
    names_at: dict[str, list[float]]
    copper: list[dict]
    vias: dict[str, list[tuple[float, float]]]
    texts: list[list]
    credit: tuple[float, float]
    parts: dict[str, Part] = field(default_factory=dict)

    @property
    def nets(self) -> dict[str, list[tuple[str, str]]]:
        """Each net with the contacts that it joins: (part, contact)."""
        out: dict[str, list[tuple[str, str]]] = {}
        for part in self.parts.values():
            for contact, net in part.nets.items():
                if net:
                    out.setdefault(net, []).append((part.ref, contact))
        return out

    def value(self, part: Part) -> str:
        """The word beside a part in the diagram: what is printed at a plug, or what the part is."""
        return self.names.get(part.ref, part.what)


def contacts(nets: list | dict) -> dict[str, str | None]:
    """A list counts from contact 1, a table names the contacts."""
    pairs = nets.items() if isinstance(nets, dict) else enumerate(nets, 1)
    return {str(contact): net for contact, net in pairs}


@lru_cache
def load() -> dict[str, Board]:
    data = yaml.safe_load((HERE / "circuit.yaml").read_text())
    buy = {str(name): entry for name, entry in data["buy"].items()}
    boards = {}
    for board_id, b in data["boards"].items():
        parts: dict[str, Part] = {}
        for number, group in enumerate(b["groups"]):
            for ref, (what, nets, at) in group["parts"].items():
                if ref in parts:
                    raise ValueError(f"{board_id}: {ref} is there twice")
                bought = buy[str(what)]
                bought = bought | {"others": data["others"].get(bought["shape"], "no")}
                parts[ref] = Part(ref, str(what), data["shapes"][bought["shape"]], bought, contacts(nets), tuple(at),
                                  number)
        boards[board_id] = Board(board_id, b["name"], b["revision"], tuple(b["size"]), [tuple(h) for h in b["holes"]],
                                 b["layers"], b["thickness"], b["groups"], b["names"], b["names_at"], b["copper"],
                                 b["vias"], b["texts"], tuple(b["credit"]), parts)
    return boards
