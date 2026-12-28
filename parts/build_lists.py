# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes the order list of each stage of the robot from the bills and price tables that exist.

    python -m parts.build_lists             check everything, then write what has changed
    python -m parts.build_lists --check     check, and say which files are out of date; writes nothing

For the stage "rig" it writes the tables in parts/rig.md and in chapters 2 and 3 of the guide, the file parts/rig.csv
and the pictures of the parts that a laser cuts. Text between two marker comments is written by this program: change
the source, not the text. The sources stand in STAGES. catalog.yaml adds what no bill says.

It needs Python 3.10 or newer with PyYAML and NumPy, and takes a few seconds. It needs no CAD packages.

To add a stage: give it an entry in STAGES, put its parts into catalog.yaml, and write a page parts/<stage>.md with the
marker comments of the blocks that you want (BLOCKS at the end has them all).
"""

from __future__ import annotations

import csv
import io
import json
import os
import re
import sys
import textwrap
from collections import Counter
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, field
from functools import lru_cache
from itertools import groupby
from pathlib import Path

import yaml

from parts import pictures
from robot.definition import ROOT

HERE = Path(__file__).parent
CHAPTERS = ("docs/guide/02-order-the-rig.md", "docs/guide/03-order-made-parts.md")     # they have blocks as well
MARK = re.compile(r"(<!-- made by parts/build_lists\.py: (\w+) ([\w -]+) -->\n)(.*?)(<!-- end: \2 \3 -->)", re.S)
RANGE = ("low", "price", "high")

Range = tuple[float, float, float]


# --- what a stage consists of ----------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Stage:
    """Where the numbers of one stage stand. What a stage does not have, stays empty."""

    bill: str = ""                              # cad/<set>/bill.json: parts to make and to buy
    prices: str = ""                            # cad/<set>/prices.yaml
    electrics: str = ""                         # electrical/<set>/bill.yaml
    lists: tuple[str, ...] = ("electrics",)     # the lists in it that belong to this stage
    shared: str = ""                            # another such bill, for lines that name a part without its price
    manifest: str = ""                          # machine/<set>/manifest.json
    sums: str = ""                              # page where the CAD programs print their prices and sums
    wiring: Callable[[], tuple[dict, dict]] = lambda: ({}, {})      # what the wiring needs, names in its pictures
    electric_sum: Callable[[str], float] | None = None              # the same sum, calculated by the electronics
    chapters: dict[int, str] = field(default_factory=dict)
    tools: str = ""                             # page that adds up the tools of all chapters


def rig_wiring() -> tuple[dict[str, float], dict[str, set[str]]]:
    """How many pieces or meters of each part the rig's wiring needs, and its names in the pictures: LC1D09BD is K1."""
    from electrical.rig import check
    wiring = check.load_rig()
    needs: dict[str, float] = dict(check.parts_needed(wiring))
    bill = {x["id"] for x in check.bill()["electrics"]}
    for (awg, color), meters in check.wire_needed(wiring).items():
        roll = f"WIRE-{awg}AWG-{color.upper()}"
        roll = roll if roll in bill else f"WIRE-{awg}AWG-SET"           # of a set the color that needs most counts
        needs[roll] = max(needs.get(roll, 0), meters)
    needs["CABLE-4X0.75"] = max(x.mm for x in wiring.wires.values() if x.cable == "C03") / 1000
    names: dict[str, set[str]] = {}
    for name, thing in (*wiring.devices.items(), *wiring.cables.items()):
        for part in [thing["bill"]] if isinstance(thing["bill"], str) else thing["bill"]:
            names.setdefault(part, set()).add(name)
    return needs, names


def rig_electric_sum(which: str) -> float:
    from electrical.rig import check
    return check.total(which)


STAGES = {
    "rig": Stage(
        bill="cad/rig/bill.json", prices="cad/rig/prices.yaml", manifest="machine/rig/manifest.json",
        electrics="electrical/rig/bill.yaml", sums="cad/rig/README.md", wiring=rig_wiring,
        electric_sum=rig_electric_sum,
        chapters={4: "docs/guide/04-build-the-rig.md", 5: "docs/guide/05-wire-the-rig.md",
                  7: "docs/guide/07-flash-the-teensy.md"}, tools="docs/guide/01-before-you-start.md"),
}


@dataclass(frozen=True)
class Step:
    """A piece of a chapter in which somebody works with parts."""

    chapter: int
    name: str
    link: str
    text: str


@dataclass
class Line:
    """One line of an order. It has one price and mostly one part."""

    ids: list[str]
    texts: list[str]                            # what it is, for each ID
    needed: list[float]                         # pieces, or meters of wire, for each ID
    order: str                                  # what goes into the basket
    group: str                                  # the list from which it comes
    kind: str = ""                              # the kind of shop. Empty: catalog.yaml says it
    pieces: float | None = None                 # how many pieces or meters that gives. None: nobody has counted
    low: float | None = None                    # US dollars for the whole line, without tax and shipping
    price: float | None = None
    high: float | None = None
    basis: str = ""                             # read | records | estimated
    date: str = ""
    source: str = ""
    note: str = ""
    maker: str = ""                             # maker and number of what the link shows
    must: str = ""
    where: str = ""
    again: str = ""                             # the stage that uses it again
    extra: bool = False                         # the stage works without it
    steps: list[Step] = field(default_factory=list)

    @property
    def known(self) -> dict:
        """What catalog.yaml says about it."""
        return next((catalog()["parts"][i] for i in self.ids if i in catalog()["parts"]), {})

    @property
    def gone(self) -> str:
        """What to do when its only maker stops."""
        return self.known.get("gone", "")

    @property
    def shop(self) -> str:
        return self.kind or self.known.get("shop", "")

    @property
    def shops(self) -> list[str]:
        """The shop of the link first, then others that were seen with the same part."""
        first = [domain(self.source)] if self.source.startswith("https://") else []
        return first + [s for s in self.known.get("also", []) if s not in first]


# --- read ------------------------------------------------------------------------------------------------------------

@lru_cache
def catalog() -> dict:
    return yaml.safe_load((HERE / "catalog.yaml").read_text(encoding="utf-8"))


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def read_data(path: str) -> dict:
    """A .json or .yaml file, or nothing if the stage has none."""
    return {} if not path else json.loads(read(path)) if path.endswith(".json") else yaml.safe_load(read(path))


def domain(url: str) -> str:
    return re.sub(r"^https://(www\.)?([^/]+).*", r"\2", url)


def number(text: str) -> float:
    return float(text.replace(",", "").replace("\u2212", "-"))


def dollars(row: dict) -> dict:
    """The three prices of a row. A bill with one price only gives it three times, one in another currency none."""
    price = row.get("price") if row.get("currency", "USD") == "USD" else None
    return {"price": price, "low": row.get("low", price), "high": row.get("high", price)}


def made_lines(stage: Stage) -> Iterator[Line]:
    """Parts that a shop makes: described in the manifest, priced in the bill or on the page of the CAD programs."""
    rows = re.findall(r"^\| (TR-[A-Z]+-\d+) \| [^|]+ \| (\d+) \| ([\d,.]+) \| ([\d,.]+) \| ([\d,.]+) \|$",
                      read(stage.sums) if stage.sums else "", re.M)
    printed_ = {part: (int(pieces), *map(number, three)) for part, pieces, *three in rows}
    bill = read_data(stage.bill).get("made", {})
    for part, x in read_data(stage.manifest).get("parts", {}).items():
        if x["process"] not in catalog()["made"]:
            continue                                                                # somebody saws it by hand
        row = bill.get(part, 0)
        row = row if isinstance(row, dict) else {"quantity": row}
        pieces, low, price, high = printed_.get(part, (x["quantity"], *row.get("usd", (None, None, None))))
        yield Line([part], [f"{x['name']}, {x['material']}"], [row["quantity"]], str(pieces), "made",
                   catalog()["made"][x["process"]], pieces, low, price, high, "estimated",
                   source=f"{stage.sums}#prices", must=f"{x['stock']}. {x['finish'].capitalize()}", where=x["name"])


def mechanical_lines(stage: Stage) -> Iterator[Line]:
    """Bought parts of the CAD model, joined with their price table."""
    bill = read_data(stage.bill).get("bought", {})
    left = dict.fromkeys(bill)
    for group, rows in read_data(stage.prices).items():
        for x in rows:
            parts = [bill.get(i, {}) for i in x["parts"]]
            for part in x["parts"]:
                left.pop(part, None)
            if "buy" not in x:
                continue                                                            # another bill has its price
            yield Line(x["parts"], [p.get("text", "") for p in parts], [wanted(p) for p in parts], str(x["buy"]), group,
                       pieces=x.get("pieces"), basis=x["basis"], date=str(x["date"]), source=x["source"],
                       note=x["note"], where="; ".join(places(p) for p in parts), again=parts[0].get("again", ""),
                       extra=all(p.get("only_for") for p in parts), **dollars(x))
    for part in left:                                                               # nobody has looked for a price yet
        if (n := wanted(bill[part])) > 0:
            yield Line([part], [bill[part]["text"]], [n], f"{n:g}", "mechanics", pieces=n, where=places(bill[part]))


def wanted(part: dict) -> float:
    """How many to buy: a part that comes from an earlier stage is there already."""
    return part.get("to_buy", part.get("quantity", 0))


def places(part: dict) -> str:
    where = part.get("where", "")
    return ", ".join(f"{k} {n}" for k, n in where.items()) if isinstance(where, dict) else str(where)


def electric_lines(stage: Stage, needs: dict[str, float]) -> Iterator[Line]:
    bill = read_data(stage.electrics)
    shared = {x["id"]: x for rows in read_data(stage.shared).values() for x in rows}
    for x in (x for name in stage.lists for x in bill.get(name, [])):
        x = shared.get(x["id"], {}) | x if "text" not in x else x
        n, meters = x["quantity"] - x.get("rig", 0), x.get("metres")
        if n <= 0:
            continue
        three = {k: None if v is None else v * n for k, v in dollars(x).items()}
        order = f"{n:g} × {meters:g} m" + " of each color" * x["id"].endswith("-SET") if meters else f"{n:g}"
        yield Line([x["id"]], [x["text"]], [needs.get(x["id"], n * (meters or 1))], order, "electrics",
                   pieces=n * (meters or 1), basis=x.get("basis", ""), date=str(x.get("date", "")), source=x["source"],
                   note=x.get("note", "").replace("see README.md", f"see {os.path.dirname(stage.electrics)}/README.md"),
                   maker=" ".join(y for y in (x["maker"], x["part_number"]) if y and y != "any"),
                   must=x.get("need", ""), where=str(x["where"]), again=x.get("again", ""), **three)


def steps(stage: Stage) -> Iterator[Step]:
    """The steps of the chapters in the order in which somebody works through them. Looking and testing do not count."""
    kinds = {r"Step (\w+)\.": "", r"(A[2-4]|E[13])\.": "", r"Part (G)\.": "", "Cut the profiles": "cutting",
             "The day before": "the day before", "The ways of the cables": "cables", "Put the X6 on": "X6"}
    for chapter, path in stage.chapters.items():
        start, *rest = re.split(r"^#{2,3} (.+)$", read(path), flags=re.M)
        if chapter == 7:                        # its parts stand in a table before the first heading
            yield Step(chapter, "at the start", path, start)
        for heading, text in zip(rest[::2], rest[1::2]):
            for kind, name in kinds.items():
                if found := re.match(kind, heading):
                    yield Step(chapter, name or found[1], f"{path}#{anchor(heading)}", f"{heading}\n{text}")


def anchor(heading: str) -> str:
    """What GitHub makes of a heading."""
    return re.sub(r"[^\w -]", "", heading.lower()).replace(" ", "-")


def uses(step: Step, line: Line, names: dict[str, set[str]]) -> bool:
    """Does the step name one of the parts: by its ID, by its name in the pictures or in the words of the catalog?"""
    words = [rf"(?<![\w.-]){re.escape(w)}(?![\w-])" for i in line.ids for w in (i, *names.get(i, ()))]
    words += [w for i in line.ids if (w := catalog()["parts"].get(i, {}).get("words", {}).get(step.chapter))]
    return any(re.search(w, step.text) for w in words)


def priced(stage: Stage, needs: dict[str, float] | None = None) -> list[Line]:
    """Everything that a stage buys, in no order. No price depends on `needs`, so the sums take nothing but PyYAML."""
    return [*made_lines(stage), *mechanical_lines(stage), *electric_lines(stage, needs or {})]


@lru_cache
def lines(name: str) -> tuple[Line, ...]:
    """The whole order of a stage: by kind of shop, and there by the step that needs the part first."""
    stage = STAGES[name]
    needs, names = stage.wiring()
    out, plan = priced(stage, needs), list(steps(stage))
    for x in out:
        x.steps = [s for s in plan if uses(s, x, names)]
        x.maker, x.must = x.maker or x.known.get("offer", ""), x.must or x.known.get("must", "")
    shops = [*catalog()["shops"], ""]
    return tuple(sorted(out, key=lambda x: (shops.index(x.shop), plan.index(x.steps[0]) if x.steps else len(plan))))


# --- add up ----------------------------------------------------------------------------------------------------------

def add(some: Iterable[Line]) -> Range:
    some = list(some)
    return tuple(sum(getattr(x, which) or 0 for x in some) for which in RANGE)


@dataclass(frozen=True)
class Printed:
    """The sums on the page of the CAD programs, and what they add for tax and shipping."""

    rows: dict[str, Range]                      # in whole dollars, by the first words of the row
    tax: float
    shipping: float
    limit: float

    def all_in(self, x: float) -> float:
        return x * (1 + self.tax) + self.shipping


def printed(stage: Stage) -> Printed | None:
    if not stage.sums:
        return None
    text = read(stage.sums)
    rows = {name: tuple(map(number, three)) for name, *three in re.findall(
        r"^\| ([a-z][^|]*?) \| ([\d,\u2212]+) \| ([\d,\u2212]+) \| ([\d,\u2212]+) \|$", text, re.M)}
    tax, shipping = re.search(r"with (\d+) % sales tax and \$(\d+) for shipping", text).groups()
    limit = re.search(r"left of the \$([\d,]+)", text)[1]
    return Printed(rows, int(tax) / 100, float(shipping), number(limit))


# --- check -----------------------------------------------------------------------------------------------------------

def problems(name: str) -> list[str]:
    """Everything that would make somebody order the wrong thing."""
    stage, order = STAGES[name], lines(name)
    return [*check_lines(order), *check_sums(stage, order), *check_chapters(stage, order), *check_ways(name, order)]


def check_lines(order: Iterable[Line]) -> Iterator[str]:
    seen = Counter(i for x in order for i in x.ids)
    yield from (f"{i} stands in {n} lines" for i, n in seen.items() if n > 1)
    for x in order:
        name = ", ".join(x.ids)
        if x.shop not in catalog()["shops"]:
            yield f"{name}: catalog.yaml does not say what kind of shop sells it"
        if not all(x.texts):
            yield f"{name}: has a price, but the bill does not know it"
        if len(x.ids) == 1 and x.pieces is not None and x.pieces < x.needed[0]:
            yield f"{name}: {x.pieces:g} ordered, {x.needed[0]:g} needed"
        if None not in (x.low, x.price, x.high) and not x.low <= x.price <= x.high:
            yield f"{name}: low, likely and high are not in order"
        if x.price is not None and x.basis not in catalog()["basis"]:
            yield f"{name}: nobody knows where its price comes from"
        if x.basis == "read" and not (x.source.startswith("https://") and x.date):
            yield f"{name}: a price that was read needs its link and date"
        unused = any("unused" in catalog()["parts"].get(i, {}) for i in x.ids)
        if unused == bool(x.steps):
            yield f"{name}: " + ("a chapter uses it now, take `unused` out of catalog.yaml" if unused else
                                 "no chapter uses it. Give catalog.yaml its `words`, or say under `unused` why it is "
                                 "ordered")


def check_catalog() -> Iterator[str]:
    ordered = {i for name in STAGES for x in lines(name) for i in x.ids}
    yield from (f"catalog.yaml: no list orders {i}" for i in catalog()["parts"] if i not in ordered)


def check_sums(stage: Stage, order: Iterable[Line]) -> Iterator[str]:
    """The sums must be those that the CAD programs print and the electronics calculate."""
    page, package = printed(stage), os.path.dirname(stage.sums).replace("/", ".")
    if not page:
        return
    groups = {"mechanics": ("made", "mechanics"), "brake": ("brake",), "drives": ("drives",),
              "electrics": ("electrics",), "sum": ("made", "mechanics", "brake", "drives", "electrics")}
    for row, members in groups.items():
        ours = add(x for x in order if x.group in members)
        theirs = next((v for k, v in page.rows.items() if k.startswith(row)), None)
        if theirs is None or any(abs(a - b) > 0.51 for a, b in zip(ours, theirs)):
            yield (f"{row}: the list adds up to {tuple(round(x, 2) for x in ours)}, {stage.sums} says {theirs}. "
                   f"If a price or a quantity has changed, first run python -m {package}.build")
    if stage.electric_sum:
        for which, ours in zip(RANGE, add(x for x in order if x.group == "electrics")):
            if abs(ours - stage.electric_sum(which)) > 0.005:
                yield f"electrics: {ours:.2f} here, {stage.electric_sum(which):.2f} by the electronics"
    likely = page.all_in(add(order)[1])
    if likely > page.limit:
        yield f"the likely sum with tax and shipping is ${likely:,.0f}, above the limit of ${page.limit:,.0f}"


def check_chapters(stage: Stage, order: Iterable[Line]) -> Iterator[str]:
    """Every ID and every type name in the chapters must stand in the list."""
    ids = {i for x in order for i in x.ids} | set(read_data(stage.bill).get("made", {}))
    ids |= {x["id"] for x in read_data(stage.electrics).get("tools", [])}
    words = " ".join(" ".join((*x.ids, *x.texts, x.maker, x.must, x.note)) for x in order)
    for path in stage.chapters.values():
        text = re.sub(r"```.*?```|\]\([^)]*\)", " ", read(path), flags=re.S)
        for word in sorted(set(re.findall(r"`([A-Z][A-Z0-9]+(?:[-.][\w.%×]+)*)`", text))):
            if re.search(r"[\d-]", word) and word not in ids:
                yield f"{path}: {word} is not in the list"
        for word in sorted(set(re.findall(r"(?<![\w`.-])[A-Z][A-Z0-9]*(?:-[A-Z0-9]+)+(?![\w`-])", text))):
            if re.search(r"\d", word) and word not in words:
                yield f"{path}: the type {word} is not in the list"


def check_ways(name: str, order: Iterable[Line]) -> Iterator[str]:
    """What catalog.yaml says about waiting and about the first order must name lines of the list."""
    ids, first = {i for x in order for i in x.ids}, catalog()["first"].get(name)
    for x in [*catalog()["leave_out"].get(name, []), *([first] if first else [])]:
        yield from (f"catalog.yaml, \"{x['what']}\": {i} is not in the list" for i in x["lines"] if i not in ids)


# --- write -----------------------------------------------------------------------------------------------------------

def rows(head: Iterable[str], body: Iterable[Iterable[object]]) -> str:
    """A Markdown table."""
    head = list(head)
    return "\n".join("| " + " | ".join(str(c) for c in row) + " |" for row in (head, ["---"] * len(head), *body))


def whole(x: float) -> str:
    return f"${x:,.0f}"


def cents(x: float | None) -> str:
    return "?" if x is None else f"${x:,.2f}"


def link(text: str, target: str, page: str) -> str:
    """A link from one page of the repository to another one, or to the web."""
    if not target.startswith("https://"):
        path, _, place = target.partition("#")
        target = os.path.relpath(path, os.path.dirname(page)).replace(os.sep, "/") + (f"#{place}" if place else "")
    return f"[{text}]({target})"


def wrapped(text: str) -> str:
    """Prose in lines of at most 120 characters. Links and names stay in one piece."""
    whole_ = re.sub(r"\[[^\]]*\]\([^)]*\)|`[^`]*`", lambda m: m[0].replace(" ", "\0"), text)
    return textwrap.fill(whole_, 120, break_long_words=False, break_on_hyphens=False).replace("\0", " ")


def what(x: Line, page: str) -> str:
    """What it is, what the link shows, what any other product must do, and what we know about the offer."""
    several = len(x.ids) > 1
    parts = [f"`{i}` {f'{n:g} × ' if several else ''}{text}" for i, text, n in zip(x.ids, x.texts, x.needed)]
    note = re.sub(r"\bsee (\S+/README\.md)", lambda m: "see " + link("the notes", m[1], page), x.note)
    return "<br>".join(parts + [y for y in (x.maker and f"*{x.maker}*", x.must and f"**Must:** {x.must}", note,
                                            x.gone and f"**If it is no longer made:** {x.gone}") if y])


def amount(x: Line) -> str:
    if len(x.ids) > 1 or x.pieces == x.needed[0]:
        return f"**{x.order}**"
    unit = " m" if re.search(r"\d m\b", x.order) and x.group == "electrics" else ""
    return f"**{x.order}**<br>{x.needed[0]:.3g}{unit} needed"


def price(x: Line, page: str) -> str:
    out = [f"**{cents(x.price)}**"]
    if (x.low, x.high) != (x.price, x.price):
        out.append(f"{cents(x.low)} to {cents(x.high)}")
    target = x.source if x.source.startswith("https://") else x.source.split(",")[0]
    text = "how" if x.group == "made" else domain(target) if target.startswith("https://") else "our notes"
    out.append(" ".join(y for y in (x.basis, x.date) if y) + (f", {link(text, target, page)}" if target else ""))
    if others := x.shops[1:]:
        out.append("also: " + ", ".join(others))
    return "<br>".join(out)


def step_words(name: str) -> str:
    """The name of a step in a sentence: "step 4", "part G". A3, F1 and "at the start" speak for themselves."""
    return f"step {name}" if name.isdigit() else f"part {name}" if len(name) == 1 else name


def used(x: Line, page: str, most: int = 4) -> str:
    """The first steps that use the part, by chapter."""
    out = []
    for chapter, found in groupby(x.steps, key=lambda s: s.chapter):
        found = list(found)
        out.append(f"**Chapter {chapter}:** " + ", ".join(link(step_words(s.name), s.link, page) for s in found[:most])
                   + (" and later" if len(found) > most else ""))
    return "<br>".join(out)


def list_block(name: str, page: str) -> str:
    """One table for each kind of shop."""
    out = []
    for shop, words in catalog()["shops"].items():
        some = [x for x in lines(name) if x.shop == shop]
        if not some:
            continue
        body = [(amount(x), what(x, page), price(x, page), used(x, page)) for x in some]
        low, likely, high = add(some)
        out += [f"## {words['name']}", wrapped(words["text"]),
                rows(("Order", "Part", "Price for all", "Used in"), body),
                f"Together {whole(likely)} ({whole(low)} to {whole(high)})."]
    return "\n\n".join(x for x in out if x)


def sums_block(name: str, page: str) -> str:
    """What each kind of shop gets, and the whole."""
    order, said = lines(name), printed(STAGES[name])
    body = [(link(title, f"parts/{name}.md#{anchor(title)}", page) if page != f"parts/{name}.md" else
             f"[{title}](#{anchor(title)})", *map(whole, add(x for x in order if x.shop == shop)))
            for shop, title in ((k, v["name"]) for k, v in catalog()["shops"].items())
            if any(x.shop == shop for x in order)]
    total = add(order)
    body.append(("**Together**", *(f"**{whole(x)}**" for x in total)))
    if said:
        body.append((f"**With {100 * said.tax:.0f} % sales tax and {whole(said.shipping)} for shipping**",
                     *(f"**{whole(said.all_in(x))}**" for x in total)))
    return rows(("Kind of part", "Low", "Likely", "High"), body)


def leave_out_block(name: str, page: str) -> str:
    """What can wait: what it saves, and what you do not learn without it."""
    body = []
    for x in catalog()["leave_out"][name]:
        some = [y for y in lines(name) if set(y.ids) & set(x["lines"])]
        body.append((x["what"], ", ".join(f"`{i}`" for i in x["lines"]), whole(add(some)[1]), x["loss"]))
    return rows(("Leave out", "Lines of the list", "Saves", "What you lose"), body)


def ways_block(name: str, page: str) -> str:
    """How much of the list to order at once."""
    order, said, first = lines(name), printed(STAGES[name]), catalog()["first"][name]
    body = [(first["what"], first["answers"], whole(add(x for x in order if set(x.ids) & set(first["lines"]))[1]), "")]
    extra = {i for x in catalog()["leave_out"][name] if x.get("smallest") for i in x["lines"]}
    for title, answers, some in (
            (*catalog()["ways"][name]["smallest"], [x for x in order if not set(x.ids) & extra]),
            (*catalog()["ways"][name]["all"], order)):
        body.append((title, answers, whole(add(some)[1]), whole(said.all_in(add(some)[1]))))
    return rows(("Order", "What it answers", "Likely price", "With tax and shipping"), body)


def parcels(order: Iterable[Line]) -> list[tuple[str, list[Line]]]:
    """Few shops that together have everything: each time the one that has most of what is still missing."""
    left, out = [x for x in order if x.shops], []
    while left:
        count = Counter(s for x in left for s in x.shops)
        best = min(count, key=lambda s: (-count[s], s))
        out.append((best, [x for x in left if best in x.shops]))
        left = [x for x in left if best not in x.shops]
    return out


def parcels_block(name: str, page: str) -> str:
    order = [x for x in lines(name) if x.shops and x.shop not in ("motors", "laser")]       # one shop each, no choice
    plan, links = parcels(order), {x.shops[0] for x in order}
    body = [(shop, len(some), ", ".join(f"`{i}`" for x in some for i in x.ids)) for shop, some in plan]
    return (f"The links lead to {len(links)} shops. These {len(plan)} have everything that has a link:\n\n"
            + rows(("Shop", "Lines", "Parts"), body))


def tools_block(name: str, page: str) -> str:
    """Tools that somebody may own already. They are in no sum."""
    stage = STAGES[name]
    tools = read_data(stage.electrics).get("tools", [])
    body = [(f"`{x['id']}`", x["text"], f"It must {x['need']}" if x["need"] else "",
             f"{whole(x['price'])}, {x['basis']}") for x in tools]
    out = (rows(("ID", "Tool", "What counts", "About"), body)
           + f"\n\nTogether about {whole(sum(x['price'] for x in tools))} if you own none of them.")
    if stage.tools and (all_ := all_tools(stage.tools)):
        chapter = f"chapter {int(os.path.basename(stage.tools)[:2])}"
        out += (f" The tools of all chapters, these among them, cost about {whole(all_)}: "
                f"{link(chapter, stage.tools + '#tools', page)}.")
    return out


def all_tools(page: str) -> float | None:
    """What the tools of a whole stage cost together, as the page says it."""
    said = re.search(r"All of it together: about \$([\d,]+)", read(page))
    return number(said[1]) if said else None


def made_block(name: str, page: str) -> str:
    """The parts from the laser with their files."""
    stage, body = STAGES[name], []
    made = read_data(stage.manifest)["parts"]
    folder = os.path.dirname(stage.manifest)
    for x in sorted((x for x in lines(name) if x.shop == "laser"), key=lambda x: x.ids):
        part = made[x.ids[0]]
        files = {f.rsplit(".", 1)[1]: link(f.rsplit(".", 1)[1].upper(), f"{folder}/{f}", page) for f in part["files"]}
        size = " × ".join(f"{side:g}" for side in part["size_mm"][:2])
        body.append((f"`{x.ids[0]}`<br>{part['name']}", x.order, f"{part['material']}<br>{part['stock']}<br>{size} mm",
                     " ".join(files[k] for k in ("dxf", "pdf", "step")),
                     f"**{whole(x.price)}**<br>{whole(x.low)} to {whole(x.high)}"))
    body.append(("together", "", "", "", "**{1}**<br>{0} to {2}".format(*map(whole, add(
        x for x in lines(name) if x.shop == "laser")))))
    return rows(("Part", "Pieces", "Material, sheet, size", "Files", "Fair price for all pieces"), body)


def pictures_block(name: str, page: str) -> str:
    """The pictures of the parts from the laser. Whoever cannot see them gets the holes in words."""
    out = []
    for path, two in pictures.pairs(STAGES[name].manifest).items():
        said = ". ".join(f"{number_} {part['name']}: " + "; ".join(line for line, _ in pictures.words(shape))
                         for number_, part, shape in two)
        out.append(f"![{said}]({os.path.relpath(path, os.path.dirname(page)).replace(os.sep, '/')})")
    return "\n\n".join(out)


BLOCKS = {"list": list_block, "sums": sums_block, "leave out": leave_out_block, "ways": ways_block,
          "parcels": parcels_block, "tools": tools_block, "made parts": made_block, "pictures": pictures_block}


def page_text(page: str) -> str:
    """The page with fresh blocks."""
    return MARK.sub(lambda m: f"{m[1]}\n{BLOCKS[m[3]](m[2], page)}\n\n{m[5]}", read(page))


def table_file(name: str) -> str:
    """The same list for a spreadsheet, with two empty columns to tick off."""
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(("ordered", "arrived", "kind of shop", "id", "what", "order", "needed", "maker and number", "must",
                     "low $", "likely $", "high $", "price from", "date", "link", "also at", "note",
                     "if it is no longer made", "where",
                     "used in (chapter: steps)", "used again", "extra"))
    for x in lines(name):
        steps_ = "; ".join(f"{c}: " + ", ".join(s.name for s in found)
                           for c, found in groupby(x.steps, key=lambda s: s.chapter))
        three = ["" if v is None else f"{v:.2f}" for v in (x.low, x.price, x.high)]
        gone = re.sub(r"\[([^\]]*)\]\([^)]*\)|`", r"\1", x.gone)
        writer.writerow(("", "", catalog()["shops"][x.shop]["name"], " + ".join(x.ids), " + ".join(x.texts), x.order,
                         " + ".join(f"{n:.3g}" for n in x.needed), x.maker, x.must.replace("**", ""), *three, x.basis,
                         x.date, x.source, ", ".join(x.shops[1:]), x.note, gone, x.where, steps_, x.again,
                         "yes" if x.extra else ""))
    return out.getvalue()


def files() -> dict[str, str]:
    """Every file that this program writes, as it should be."""
    out = {page: page_text(page) for page in (*(f"parts/{name}.md" for name in STAGES), *CHAPTERS)}
    for name, stage in STAGES.items():
        out[f"parts/{name}.csv"] = table_file(name)
        out |= pictures.files(stage.manifest)
    return out


def main() -> int:
    only_check = "--check" in sys.argv[1:]
    wrong = [f"{name}: {x}" for name in STAGES for x in problems(name)] + list(check_catalog())
    if wrong:
        print("\n".join(wrong))
        print("order lists: nothing written, because these checks failed")
        return 1
    stale = {path: text for path, text in files().items() if not (ROOT / path).is_file() or read(path) != text}
    for path, text in stale.items():
        if not only_check:
            (ROOT / path).parent.mkdir(parents=True, exist_ok=True)
            (ROOT / path).write_text(text, encoding="utf-8", newline="\n")
        print("OUT OF DATE" if only_check else "wrote", path)
    if only_check and stale:
        print("run python -m parts.build_lists")
        return 1
    for name, stage in STAGES.items():
        low, likely, high = add(lines(name))
        said = printed(stage)
        print(f"{name}: {len(lines(name))} lines, {cents(low)} to {cents(high)}, likely {cents(likely)}"
              + (f", with tax and shipping {whole(said.all_in(likely))}" if said else ""))
    print("order lists: up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
