# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The shopping list of the leg's electrics, bill.yaml, put together with what the motor rig already has.

    python -m electrical.bill            what to buy for the leg, with and without the parts of the rig

An ID means the same part everywhere. So a line whose ID also stands in rig/bill.yaml says there what the part is and
what it costs, and in bill.yaml only how many the leg needs, how many of them come from the rig, and what for.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, fields
from functools import cache
from pathlib import Path

import yaml

HERE = Path(__file__).parent
OWN, RIG = HERE / "bill.yaml", HERE / "rig" / "bill.yaml"
ONCE = ("text", "maker", "part_number", "low", "price", "high", "basis", "date", "source", "metres")
BASIS = ("read", "records", "estimated")
DEAR = 20                           # above this price, in dollars, a line says whether the robot can use the part later


class BillError(ValueError):
    pass


@dataclass(frozen=True)
class Line:
    """One part. Prices are US dollars for one piece, without tax and shipping."""

    id: str
    quantity: int                   # what the leg needs, all in all
    text: str
    low: float
    price: float
    high: float
    basis: str
    where: str = ""
    need: str = ""
    rig: int = 0                    # how many of them come out of the motor rig
    maker: str = ""
    part_number: str = ""
    date: str = ""
    source: str = ""
    note: str = ""
    later: str = ""                 # can it move into the robot when the legs are tested? Yes, no or perhaps, and why
    metres: float | None = None     # length of one roll
    shared: bool = False            # the ID stands in the rig's bill too

    @property
    def buy(self) -> int:
        return self.quantity - self.rig

    def cost(self, count: int) -> tuple[float, float, float]:
        return count * self.low, count * self.price, count * self.high


def rig_lines() -> dict[str, dict]:
    return {one["id"]: one for one in yaml.safe_load(RIG.read_text())["electrics"]}


def _line(raw: dict, there: dict[str, dict]) -> Line:
    shared = there.get(raw["id"])
    if shared:
        twice = [key for key in ONCE if key in raw]
        if twice:
            raise BillError(f"{raw['id']} stands in the rig's bill: leave {', '.join(twice)} out here, it is there")
        raw = {**{key: shared[key] for key in (*ONCE, "need") if key in shared}, **raw}
        if raw.get("rig", 0) > shared["quantity"]:
            raise BillError(f"{raw['id']}: {raw['rig']} from the rig, but it has only {shared['quantity']}")
    elif raw.get("rig"):
        raise BillError(f"{raw['id']} cannot come from the rig, its bill does not have it")
    unknown = set(raw) - {f.name for f in fields(Line)}
    missing = {"id", "quantity", "text", "low", "price", "high", "basis"} - set(raw)
    if unknown or missing:
        raise BillError(f"{raw['id']}: unknown {sorted(unknown)}, missing {sorted(missing)}")
    line = Line(**{**raw, "date": str(raw.get("date", "")), "shared": bool(shared)})
    if not 0 < line.low <= line.price <= line.high:
        raise BillError(f"{line.id}: the prices {line.low}, {line.price}, {line.high} are not in order")
    if not 0 <= line.rig <= line.quantity or line.basis not in BASIS:
        raise BillError(f"{line.id}: quantity {line.quantity}, {line.rig} from the rig, basis {line.basis}")
    if line.basis != "estimated" and not line.source:
        raise BillError(f"{line.id}: a price that was {line.basis} needs its source")
    if line.price > DEAR and not line.later or line.later and not line.later.startswith(("Yes", "No", "Perhaps")):
        raise BillError(f"{line.id}: `later` must say yes, no or perhaps, and why")
    return line


@cache
def load_bill() -> tuple[Line, ...]:
    """The list `leg`."""
    there, lines = rig_lines(), []
    for raw in yaml.safe_load(OWN.read_text())["leg"]:
        lines.append(_line(raw, there))
    ids = [line.id for line in lines]
    if len(ids) != len(set(ids)):
        raise BillError(f"twice in the list: {sorted({i for i in ids if ids.count(i) > 1})}")
    return tuple(lines)


def tools() -> list[dict]:
    return yaml.safe_load(OWN.read_text())["tools"]


def robot() -> list[dict]:
    """The plan for the whole robot. Not a list to order from: many prices are missing."""
    return yaml.safe_load(OWN.read_text())["robot"]


def sums(lines: tuple[Line, ...] | None = None) -> dict[str, tuple[float, float, float]]:
    """Low, likely and high: what a builder with the rig buys, what the rig's parts are worth, and all of it."""
    lines = load_bill() if lines is None else lines

    def add(count) -> tuple[float, float, float]:
        return tuple(round(sum(line.cost(count(line))[i] for line in lines), 2) for i in range(3))

    return {"buy": add(lambda line: line.buy), "rig": add(lambda line: line.rig),
            "all": add(lambda line: line.quantity)}


def main() -> int:
    for line in load_bill():
        print(f"{line.id:24} {line.quantity:3} needed {line.rig:3} from the rig {line.buy:3} to buy  "
              f"{line.cost(line.buy)[1]:8.2f}  {line.text[:80]}")
    for name, text in (("buy", "to buy, with the parts of the rig"), ("rig", "worth of the parts from the rig"),
                       ("all", "to buy without the rig")):
        low, price, high = sums()[name]
        print(f"{text:36} ${price:,.0f} (${low:,.0f} to ${high:,.0f})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
