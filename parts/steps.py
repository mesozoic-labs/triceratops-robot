# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The robot in nine stages, each paid by itself: makes the tables of docs/steps.md from steps.yaml and the bills.

In this program and in steps.yaml a stage is called a step. On the pages it is a stage, because a chapter has steps.

    python -m parts.steps               check everything, then write the tables into docs/steps.md, and parts/steps.json
    python -m parts.steps --check       check, and say whether both are up to date; writes nothing
    python -m parts.steps --pace 1500 --hours 20    the dates with $1,500 a month and 20 hours a week
    python -m parts.steps --json        the steps with today's costs, for other programs
    python -m parts.steps --names       every amount that steps.yaml can take from another list

Text between two marker comments is written by this program: change steps.yaml, not the text. It needs Python 3.10 or
newer with PyYAML, and takes about a second. It needs no CAD packages.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import textwrap
from collections import Counter
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from functools import lru_cache
from typing import NamedTuple

import yaml

from electrical import bill as electrics
from parts.build_lists import (HERE, STAGES, all_tools, anchor, domain, link, priced, printed, read, read_data, rows,
                               whole)
from robot.definition import ROOT, load as robot_definition

PAGE = "docs/steps.md"
FOR_PROGRAMS = "parts/steps.json"               # the website makes its own table of the stages from it
GUIDE = "docs/guide/README.md"                  # its table has the same steps
TOOLS = STAGES["rig"].tools                     # adds up the tools for the rig
MARK = re.compile(r"(<!-- made by parts/steps\.py: ([\w ]+) -->\n)(.*?)(<!-- end: \2 -->)", re.S)
NAME = re.compile(r"\{(.+?)\}")                 # {PNOZ-S5} in a note becomes the price of this part
LEGS = "Metal and printed parts"                # so begin the lines that a workshop makes for the legs
MOVED = 100                                     # dollars. Who moves a step further than this says why
BASIS = ("read", "estimated")
LISTS = {"cad/rig/README.md": "the rig's list", "cad/stand/README.md": "the stand's page",
         "docs/expression.md": "the plan for head and tail", TOOLS: "chapter 1",
         "docs/guide/12-wire-the-leg.md": "chapter 12", "electrical/bill.yaml": "the list of the leg's electrics",
         "electrical/pcb/README.md": "the board's page", "electrical/robot.md": "the plan of the robot's electrics",
         "hardware/triceratops_build/design/PARTS_60CM.md": "the parts record of November 2026",
         "hardware/triceratops_kickoff/PARTS_PREMIUM.md": "the parts record of November 2026"}


class Amount(NamedTuple):
    """US dollars: the best offer seen, what to expect, a dear shop."""

    low: float
    likely: float
    high: float

    def times(self, n: float) -> Amount:
        return Amount(*(n * x for x in self))


def add(some: Iterable[Amount]) -> Amount:
    some = list(some)
    return Amount(*(sum(x[i] for x in some) for i in range(3)))


# --- read ------------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Line:
    text: str
    amount: Amount                              # for the whole line, without tax and shipping
    basis: str
    source: str = ""
    date: str = ""
    note: str = ""


@dataclass(frozen=True)
class Payment:
    """What is paid at once."""

    name: str
    shipping: float
    parcels: float                              # months from the order until the last one is there
    hours: float                                # one person's work after that, until its tests have passed
    after: dict[str, float]                     # what has to be done before the order, and how much of its hours
    lines: tuple[Line, ...]
    tax: float

    @property
    def extra(self) -> Amount:
        """Tax and shipping."""
        return Amount(*(self.tax * x + self.shipping for x in add(x.amount for x in self.lines)))

    @property
    def amount(self) -> Amount:
        return add([*(x.amount for x in self.lines), self.extra])


@dataclass(frozen=True)
class Step:
    number: int
    name: str
    brings: str
    state: str
    told: float                                 # what the owner was told when the steps were decided
    moved: str = ""
    stop: str = ""
    payments: tuple[Payment, ...] = ()
    reached: dict = field(default_factory=dict)

    @property
    def amount(self) -> Amount:
        return add(x.amount for x in self.payments)


@lru_cache
def data() -> dict:
    return yaml.safe_load((HERE / "steps.yaml").read_text(encoding="utf-8"))


def three(row: dict) -> Amount:
    return Amount(row["low"], row["price"], row["high"])


def rig_groups() -> dict[str, Amount]:
    """The groups of the rig's page to the cent. The page shows whole dollars: added up they miss its own sum."""
    out, names = {}, {"made": "mechanics", "brake": "brake, an extra"}
    for x in priced(STAGES["rig"]):
        name = f"rig: {names.get(x.group, x.group)}"
        out[name] = add([out.get(name, Amount(0, 0, 0)), Amount(x.low, x.price, x.high)])
    return out


@lru_cache
def known() -> dict[str, Amount]:
    """Every amount that another list of this repository has."""
    rig, stand = read_data("cad/rig/prices.yaml"), read_data("cad/stand/bill.json")["bought"]
    out = {f"rig: {name}": Amount(*row) for name, row in printed(STAGES["rig"]).rows.items()} | rig_groups()
    out |= {x["parts"][0]: three(x) for x in rig["drives"]}
    out |= {x["id"]: Amount(*3 * [x["price"]]) for x in electrics.robot() if x["price"]}    # a plan with one price each
    out |= {x.id: Amount(*x.cost(1)) for x in electrics.load_bill()}
    out["leg electrics"], out["rig in leg box"] = (Amount(*electrics.sums()[which]) for which in ("buy", "rig"))
    out["leg tools"] = add(three(x) for x in electrics.tools())
    if said := all_tools(TOOLS):
        out["rig tools"] = Amount(*3 * [said])
    out["leg stand"] = add(three(x) for x in read_data("cad/stand/prices.yaml")["stand"])
    # The stand is made of the rig's frame. Its wooden parts come from the rig's board and have no line of their own
    again = {"PLYWOOD-18-610x610"} | {part for part, x in stand.items() if x["from_rig"]}
    out["rig in leg stand"] = add(three(x) for some in rig.values() for x in some if again & set(x["parts"]))
    for x in read_data("robot/expression.yaml")["parts"].values():
        name = "expression: options" if x["status"] == "option" else f"expression: {x['port']}"
        out[name] = add([out.get(name, Amount(0, 0, 0)), Amount(*3 * [x["usd"]])])
    return out


def cost(raw: dict) -> Amount:
    """The amounts of a line: from other lists, then what steps.yaml itself says."""
    found = add(known()[name].times(n * raw.get("times", 1)) for name, n in raw.get("take", {}).items())
    return Amount(*(raw.get(which, x) for which, x in zip(Amount._fields, found)))


def remark(raw: dict) -> str:
    """The note, with prices in the place of names in braces."""
    return NAME.sub(lambda m: whole(known()[m[1]].likely), raw.get("note", ""))


@lru_cache
def all_steps() -> tuple[Step, ...]:
    out = []
    for raw in data()["steps"]:
        payments = tuple(Payment(
            x["name"], x["shipping"], x["parcels"], x["hours"], x.get("after", {}),
            tuple(Line(y["text"], cost(y), y["basis"], y.get("source", ""),
                       f"{y['date'].day} {y['date']:%b %Y}" if "date" in y else "", remark(y))
                  for y in x["lines"]), data()["tax"]) for x in raw.get("payments", []))
        out.append(Step(**{**raw, "payments": payments}))
    return tuple(out)


def legs_one_by_one() -> float:
    """What a workshop gets for the parts of all legs, before tax."""
    return sum(x.amount.likely for step in all_steps() for payment in step.payments for x in payment.lines
               if x.text.startswith(LEGS))


# --- how long it takes -----------------------------------------------------------------------------------------------

class Task(NamedTuple):
    """A payment and the work with what it brings, or the tests until the robot has reached something."""

    name: str
    step: int
    dollars: float
    parcels: float
    hours: float
    after: dict[str, float]


class Dates(NamedTuple):
    """Months from the first order."""

    order: float
    begin: float
    done: float


def tasks() -> Iterator[Task]:
    for step in all_steps():
        for x in step.payments:
            yield Task(x.name, step.number, x.amount.likely * (1 + data()["reserve"]), x.parcels, x.hours, x.after)
        if step.reached:
            yield Task(step.reached["name"], step.number, 0.0, 0.0, step.reached["hours"], step.reached["after"])


def plan(per_month: float, hours: float, slower: float = 1.0, strict: bool = False) -> dict[str, Dates]:
    """When each payment is made, when the work with it begins, and when its tests have passed. Day by day.

    The same amount is put aside at the start of every month, and what is not needed stays. The payments keep their
    order, and each one waits for what its `after` names. One person does one thing after the other: what stands first
    in steps.yaml comes first, as soon as its parcels are there. A strict plan orders nothing for a step before
    everything of the steps before it has passed its tests.
    """
    everything = {x.name: x for x in tasks()}
    left = {name: slower * x.hours for name, x in everything.items()}
    order, begin, done, spent, day = {}, {}, {}, 0.0, 0

    def may_come(x: Task) -> bool:
        if strict and x.dollars:
            return all(name in done for name, y in everything.items() if y.step < x.step)
        return all(left[name] <= (1 - share) * slower * everything[name].hours + 1e-9
                   for name, share in x.after.items())

    while len(done) < len(everything):
        month, today = day * 12 / 365, hours * 52 / 365                     # what one day has room for
        for x in everything.values():
            if x.name not in order:
                paid = spent + x.dollars <= per_month * (math.floor(month) + 1)
                if paid and may_come(x):
                    order[x.name], spent = month, spent + x.dollars
                elif x.dollars:
                    break                                                   # nothing that comes later overtakes it
        for x in everything.values():
            if x.name in order and x.name not in done and month >= order[x.name] + slower * x.parcels and today > 0:
                begin.setdefault(x.name, month)
                left[x.name], today = max(0.0, left[x.name] - today), max(0.0, today - left[x.name])
                if left[x.name] < 1e-9:
                    done[x.name] = month + 12 / 365
        day += 1
    first = min(order.values())
    return {name: Dates(order[name] - first, begin[name] - first, done[name] - first) for name in everything}


# --- check -----------------------------------------------------------------------------------------------------------

def problems() -> Iterator[str]:
    """Everything that would make somebody plan with wrong numbers."""
    if wrong := [*check_names(), *check_order()]:       # with one of these nothing else can be worked out
        yield from wrong
        return
    for step in all_steps():
        yield from check_step(step)
    yield from check_rig()
    yield from check_motors()
    if legs_one_by_one() <= data()["at_once"]:
        yield f"legs: \"{LEGS}\" cost {whole(legs_one_by_one())} in stages 2 to 4. Is `at_once` still right?"
    for page, some in data()["quotes"].items():
        text = " ".join(read(page).split())
        yield from (f"{page} no longer says \"{x}\". Is {PAGE} still right? Then correct `quotes`"
                    for x in some if x not in text)


def check_names() -> Iterator[str]:
    """Another list may drop a part or give it a new name."""
    lines = [x for step in data()["steps"] for payment in step.get("payments", []) for x in payment["lines"]]
    for x in (*lines, *data()["again"], *data()["left_out"]):
        yield from (f"\"{x['text']}\" takes {name}, but no list has a price for it"
                    for name in (*x.get("take", {}), *NAME.findall(x.get("note", ""))) if name not in known())


def check_order() -> Iterator[str]:
    """Nothing waits for something that comes later or that nobody knows."""
    before: set[str] = set()
    for step in data()["steps"]:
        for x in (*step.get("payments", []), *([step["reached"]] if "reached" in step else [])):
            yield from (f"stage {step['number']}, {x['name']}: waits for \"{name}\", which does not come before it"
                        for name in x.get("after", {}) if name not in before)
            before.add(x["name"])


def guide_table() -> dict[str, list[str]]:
    """What the guide says about each step, without bold type and links."""
    plain = re.sub(r"\*\*|\[([^\]]*)\]\([^)]*\)", lambda m: m[1] or "", read(GUIDE))
    table = (line.strip("| ").split(" | ") for line in plain.splitlines() if re.match(r"\| \d+\. ", line))
    return {name: said for name, *said in table}


def check_step(step: Step) -> Iterator[str]:
    here = f"stage {step.number}"
    said = guide_table().get(f"{step.number}. {step.name}")
    if said is None:
        yield f"{here}: {GUIDE} does not call it \"{step.name}\""
    elif said != [step.brings, step.state]:
        yield f"{here}: `brings` and `state` have to be the same as in {GUIDE}: {' / '.join(said)}"
    for x in (x for payment in step.payments for x in payment.lines):
        if not 0 < x.amount.low <= x.amount.likely <= x.amount.high:
            yield f"{here}, {x.text}: low, likely and high are not in order"
        if x.basis not in BASIS or (x.basis == "read" and not x.source):
            yield f"{here}, {x.text}: where does the price come from?"
        if x.source.startswith("https://") and not x.date:
            yield f"{here}, {x.text}: a shop's price needs its date"
    now = step.amount.likely
    if (abs(now - step.told) > MOVED) != bool(step.moved):
        yield (f"{here}: {whole(now)} today, {whole(step.told)} when the stages were decided. "
               + ("Take `moved` out" if step.moved else "Say why under `moved`"))


def check_rig() -> Iterator[str]:
    """The rig's page adds up its groups, tax and shipping itself. Both sums must agree to the dollar."""
    theirs = next((x for name, x in known().items() if name.startswith("rig: with")), None)
    ours = all_steps()[1].amount
    if theirs is None or any(abs(a - b) > 0.6 for a, b in zip(ours, theirs)):
        yield f"motor rig: {', '.join(map(whole, ours))} here, but {STAGES['rig'].sums} has another sum: {theirs}"


def check_motors() -> Iterator[str]:
    """Steps 1 to 5 bring exactly the motors of one robot."""
    buy = Counter(x["parts"][0] for x in read_data("cad/rig/prices.yaml")["drives"])
    for x in (x for step in data()["steps"][2:6] for payment in step["payments"] for x in payment["lines"]):
        for name, n in x.get("take", {}).items():
            buy[name] += n * x.get("times", 1)
    have = {name.split("-")[1]: n for name, n in buy.items() if name.startswith("RMD-")}        # RMD-X4-P36-36-E-L: X4
    need = dict(Counter(x["drive"] for x in robot_definition()["joints"]))
    if need != have:
        yield f"motors: the robot needs {need}, steps 1 to 5 buy {have}"


# --- write -----------------------------------------------------------------------------------------------------------

def about(x: float) -> str:
    """To the nearest hundred: more would look as if we knew it."""
    return whole(round(x, -2))


def span(x: Amount) -> str:
    return f"{about(x.low)} to {about(x.high)}"


def wrapped(text: str, first: str = "", others: str = "") -> str:
    """Prose in lines of at most 120 characters. Links stay in one piece."""
    whole_links = re.sub(r"\[[^\]]*\]\([^)]*\)", lambda m: m[0].replace(" ", "\0"), text)
    return textwrap.fill(whole_links, 120, initial_indent=first, subsequent_indent=others, break_long_words=False,
                         break_on_hyphens=False).replace("\0", " ")


def points(some: Iterable[tuple[str, str]]) -> str:
    """A list of names in bold type, each with its explanation."""
    return "\n".join(wrapped(f"**{name}:** {text}", "- ", "  ") for name, text in some)


def steps_block() -> str:
    """All steps with their likely cost and the sum so far."""
    body, so_far = [], 0.0
    for x in all_steps():
        so_far += x.amount.likely
        name, price = f"{x.number}. {x.name}", f"**{about(x.amount.likely)}**"
        body.append((f"[{name}](#{anchor(name)})" if x.payments else name, x.brings,
                     f"{price}<br>{span(x.amount)}" if x.payments else price, about(so_far), x.state))
    total = add(x.amount for x in all_steps())
    body.append(("**Together**", "", f"**{about(total.likely)}**<br>{span(total)}", "", ""))
    body.append((f"**With {100 * data()['reserve']:.0f} % in reserve**", "",
                 f"**{about(total.likely * (1 + data()['reserve']))}**", "", ""))
    head = ("Stage", "What you have at the end", "Likely cost,<br>low to high", "Sum so far", "How far it is")
    return rows(head, body) + "\n\n" + wrapped(
        f"US dollars, with {100 * data()['tax']:.0f} % sales tax and shipping in the United States. Elsewhere count "
        "with your own tax, and with duty on what comes from abroad.")


def sure_block() -> str:
    """How much of the sum rests on prices that somebody has seen."""
    everything = add(x.amount for x in all_steps()).likely
    seen = (1 + data()["tax"]) * sum(x.amount.likely for step in all_steps() for payment in step.payments
                                     for x in payment.lines if x.basis != "estimated")
    return wrapped(f"**How sure is that?** Of the {about(everything)}, about {about(seen)} rest on prices that "
                   f"somebody has seen. About {about(everything - seen)} are estimated, most of it for the metal parts "
                   "of the legs, the skin and the head.")


def leg_by_leg_block() -> str:
    """How much dearer it is to order the legs one after the other."""
    more = (legs_one_by_one() - data()["at_once"]) * (1 + data()["tax"])
    return wrapped(f"**Leg by leg costs about {about(more)} more** than all four legs at once, because a workshop has "
                   "to prepare its machines three times (estimated). In return you pay for no leg twice when the first "
                   "one shows a mistake.")


def moved_block() -> str:
    """What changed since the owner decided."""
    body = [(f"{x.number}. {x.name}", f"{whole(x.told)} then, {whole(round(x.amount.likely, -1))} today. {x.moved}")
            for x in all_steps() if x.moved]
    told, today = sum(x.told for x in all_steps()), add(x.amount for x in all_steps()).likely
    return points([*body, ("All nine stages", f"{whole(told)} then, {about(today)} today.")])


def stop_block() -> str:
    """Steps after which one can stop, and what one has then."""
    so_far, body = 0.0, []
    for x in all_steps():
        so_far += x.amount.likely
        if x.stop:
            body.append((f"{x.number}. {x.name}", about(so_far), x.stop))
    return rows(("After stage", "Paid so far", "What you have"), body)


def nearest(months: float) -> int:
    """To whole months. Python's round() would make 10 of 10.5, but 12 of 11.5."""
    return math.floor(months + 0.5)


def pace_table(rates: Iterable[float], hours: float) -> str:
    """Who puts aside how much, pays what when, and sees the robot walk when."""
    plans, body = [plan(x, hours) for x in rates], []
    for step in all_steps():
        for x in step.payments:
            pay = whole(round(x.amount.likely * (1 + data()["reserve"]), -1))
            body.append((f"{step.number}. {x.name}", f"{pay}<br>{x.parcels * 52 / 12:.0f} weeks, {x.hours} hours",
                         *(str(nearest(y[x.name].order)) for y in plans)))
        if step.reached:
            name = step.reached["name"]
            body.append((f"**{name}**", f"{step.reached['hours']} hours",
                         *(f"**{nearest(y[name].done)}**" for y in plans)))
    return rows(("Order", "Pay,<br>wait, then work", *(f"With {whole(x)}<br>a month" for x in rates)), body)


def hours_table() -> str:
    """The same for fewer and for more hours in a week, and for what goes wrong."""
    much, less = data()["pace"]
    ways = {f"{whole(much)}<br>a month": (much, {}), f"{whole(less)}<br>a month": (less, {}),
            f"{whole(much)}, and all takes a quarter longer": (much, {"slower": data()["slower"]}),
            f"{whole(much)}, and nothing is ordered early": (much, {"strict": True})}
    demo = all_steps()[-1].reached["name"]
    return rows(("Hours a week", *ways), [
        (f"**{hours}**", *(str(nearest(plan(dollars, hours, **how)[demo].done)) for dollars, how in ways.values()))
        for hours in sorted(data()["hours_a_week"])])


def pace_block() -> str:
    """Both tables for the numbers in steps.yaml, and in words."""
    (much, _), (usual, few, many) = data()["pace"], data()["hours_a_week"]
    demo = all_steps()[-1].reached["name"]
    work = f"{round(sum(x.hours for x in tasks()), -1)} hours of work for one person"
    first, slow, fast, rich = (nearest(plan(*x)[demo].done)
                               for x in ((much, usual), (much, few), (much, many), (1e6, usual)))
    money = f"with all the money at once, month {rich}" if rich < first else "more money makes nothing faster"
    return "\n\n".join((
        f"With {usual} hours a week:", pace_table(data()["pace"], usual),
        wrapped(f"**The first public demo is possible about {first} months after the first order,** with {whole(much)} "
                f"a month and {usual} hours a week. Your time decides more than your money: this is {work}. "
                f"With {many} hours a week it is month {fast}, with {few} hours month {slow}, and {money}."),
        "Months from the first order to the first public demo:", hours_table()))


def motors_block() -> str:
    """What follows from the torque that the motors hold, for a light and for a heavy rotor of the X4."""
    need = json.loads(read("cad/rig/constants.json"))["needed"]
    good, least, hips = (tuple(need[rotor][joint][how] for rotor in ("light_rotor", "heavy_rotor"))
                         for joint, how in (("hind_knee", "cool"), ("hind_knee", "least"), ("hind_hip_pitch", "least")))
    dearer = 2 * (known()["RMD-X6-P20-60-E"].likely - known()["RMD-X4-P36-36-E-L"].likely)
    table = rows(("The X4 holds, if its rotor is light", "or if it is heavy", "Then"), (
        (f"{good[0]} N·m or more", f"{good[1]} N·m or more", "The X4 goes to every place where it is planned. "
         "**Order the leg**"),
        (f"{least[0]} to {good[0]} N·m", f"{least[1]} to {good[1]} N·m", "The X4 stays, but the robot has to rest "
         "between walks, or get lighter. **Decide which, then order the leg**"),
        (f"{hips[0]} to {least[0]} N·m", f"{hips[1]} to {least[1]} N·m", "The larger X6 goes into both hind knees: "
         f"about ${round(dearer, -1):.0f} and 1.0 kg more for the robot. The leg is drawn for it, with three other "
         "parts. **Order the leg with these**"),
        ("less", "less", "The X6 in the hind hips too, or a robot that only crawls. **Order nothing.** This plan has "
         "to be made again")))
    front, hind = need["light_rotor"]["front_knee"], need["X6_at_hind_knee"]
    return table + "\n\n" + wrapped(
        f"**The X6** has to hold {front['cool']} N·m in a front knee, and {front['least']} N·m at the very least. In "
        f"a hind knee it is {hind['cool']} and {hind['least']} N·m. If it holds less, the robot has to get lighter "
        "before anybody pays for a front leg.")


def again_block() -> str:
    """Parts that work again in a later step."""
    return rows(("What", "Bought in stage", "Works again in stage", "New it costs"),
                [(x["text"], x["from"], x["to"], whole(cost(x).likely)) for x in data()["again"]])


def left_out_block() -> str:
    """What no sum on the page contains."""
    body = []
    for x in data()["left_out"]:
        money, where = cost(x).likely, f" ({place(x['source'])})" if "source" in x else ""
        body.append((x["text"], whole(round(money, -1)) if money else "", remark(x) + where))
    return rows(("What", "About", "Remark"), body)


def place(source: str) -> str:
    """A link to the page where a number stands."""
    path = source.partition("#")[0]
    return link(domain(path) if path.startswith("https://") else LISTS.get(path, path), source, PAGE) if path else ""


def sums_block() -> str:
    """One table for each step, and what there is to say about its lines."""
    out = []
    for step in (x for x in all_steps() if x.payments):
        body = []
        for x in step.payments:
            body += [(y.text, *map(whole, y.amount),
                      f"{y.basis} {y.date}".strip() + (f", {place(y.source)}" if y.source else "")) for y in x.lines]
            extra = f"Sales tax of {100 * x.tax:.0f} %, {whole(x.shipping)} for shipping"
            body.append((extra, *map(whole, x.extra), ""))
            if len(step.payments) > 1:
                body.append((f"*{x.name}*", *(f"*{whole(y)}*" for y in x.amount), ""))
        body.append((f"**Stage {step.number}**", *(f"**{whole(y)}**" for y in step.amount), ""))
        out += [f"### {step.number}. {step.name}", rows(("What", "Low", "Likely", "High", "Source"), body),
                points((y.text, y.note) for x in step.payments for y in x.lines if y.note)]
    return "\n\n".join(out)


BLOCKS = {"steps": steps_block, "how sure": sure_block, "leg by leg": leg_by_leg_block, "moved": moved_block,
          "stop": stop_block, "pace": pace_block, "motors": motors_block, "again": again_block,
          "left out": left_out_block, "sums": sums_block}


def page_text() -> str:
    """The page with fresh tables."""
    return MARK.sub(lambda m: f"{m[1]}\n{BLOCKS[m[2]]()}\n\n{m[4]}", read(PAGE))


def for_programs() -> str:
    """The stages in JSON. Dollars with tax and shipping, and in words as the page rounds them."""
    out, so_far = [], Amount(0.0, 0.0, 0.0)
    for x in all_steps():
        so_far = add((so_far, x.amount))
        out.append({"number": x.number, "name": x.name, "brings": x.brings, "state": x.state, "stop": x.stop,
                    **{which: round(y) for which, y in x.amount._asdict().items()}, "so_far": round(so_far.likely),
                    **{name: {which: about(y) for which, y in amount._asdict().items()}
                       for name, amount in (("about", x.amount), ("about_so_far", so_far))}})
    return json.dumps(out, indent=2, ensure_ascii=False)


def main(words: list[str] | None = None) -> int:
    ask = argparse.ArgumentParser(prog="python -m parts.steps", description="Makes the tables of docs/steps.md.")
    ask.add_argument("--check", action="store_true", help="only say whether both files are up to date")
    ask.add_argument("--pace", type=float, metavar="DOLLARS", help="show the dates for another amount per month")
    ask.add_argument("--hours", type=float, metavar="HOURS", help="and for other hours of work in a week")
    ask.add_argument("--json", action="store_true", help="show the steps with today's costs, for other programs")
    ask.add_argument("--names", action="store_true", help="show what steps.yaml can take from other lists")
    asked = ask.parse_args(words)
    if any(x is not None and x <= 0 for x in (asked.pace, asked.hours)):
        ask.error("--pace and --hours need a number above zero")
    if asked.names:
        print("\n".join(f"{name:44} {', '.join(map(whole, x))}" for name, x in known().items()))
        return 0
    if wrong := list(problems()):
        print("\n".join(wrong))
        print("steps: nothing written, because these checks failed")
        return 1
    if asked.json:
        print(for_programs())
        return 0
    if asked.pace or asked.hours:
        print(pace_table([asked.pace] if asked.pace else data()["pace"], asked.hours or data()["hours_a_week"][0]))
        return 0
    for name, text in {PAGE: page_text(), FOR_PROGRAMS: for_programs() + "\n"}.items():
        if (ROOT / name).is_file() and read(name) == text:
            continue
        if asked.check:
            print(f"OUT OF DATE {name}\nrun python -m parts.steps")
            return 1
        (ROOT / name).write_text(text, encoding="utf-8", newline="\n")
        print("wrote", name)
    for x in all_steps():
        print(f"{x.number}. {x.name:40} {whole(x.amount.likely):>8}   {span(x.amount)}")
    total = add(x.amount for x in all_steps()).likely
    kept = total * (1 + data()["reserve"])
    print(f"steps: up to date, likely {whole(total)} together, {whole(kept)} with the reserve")
    return 0


if __name__ == "__main__":
    sys.exit(main())
