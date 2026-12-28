# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""What the electrics of the head cost and weigh, from parts.yaml, and the sheet for the cable shop.

    python3 -m electrical.head.bill            prints the list, the sums and what is wrong with them
    python3 -m electrical.head.bill --cables   writes order/cables.pdf and order/cables.csv. Needs matplotlib
"""

from __future__ import annotations

import csv
import io
import math
import re
import sys
import textwrap

import yaml

from electrical.head.circuit import HERE, Board, load

ROOT = HERE.parents[1]
LIST = yaml.safe_load((HERE / "parts.yaml").read_text())
PARTS, CABLES = {p["id"]: p for p in LIST["parts"]}, LIST["cables"]
DATE = "2026-12-24"
COPPER, INSULATION, GLASS = 8.96, 1.35, 1.85  # g/cm3: copper, PVC, the board's glass fiber
SIDES = {"head": "In the head, also on the robot", "stand": "Only in the stand"}

# --- Weight -----------------------------------------------------------------------------------------------------------


def wire(awg: int, outside: float | None = None) -> float:
    """Grams of one meter of wire. `outside`: its diameter with insulation, in mm."""
    bare = 0.127 * 92 ** ((36 - awg) / 39)
    copper, whole = (math.pi / 4 * d * d for d in (bare, outside or bare + 0.75))
    return copper * COPPER + (whole - copper) * INSULATION


def board_grams(board: Board) -> float:
    area = board.size[0] * board.size[1] / 100  # cm2
    copper = area * 0.7 * (2 * 0.0035 + (board.layers - 2) * 0.0015) * COPPER  # 70 % of 35 um outside, 15 um inside
    return area * board.thickness / 10 * GLASS + copper + sum(p.buy.get("grams", 0.01) for p in board.parts.values())


def grams(number: str) -> float:
    """One piece as it is used."""
    if number in CABLES:
        c = CABLES[number]
        return len(c["wires"]) * c["length"] / 1000 * wire(c["awg"], c["od"]) + c["grams"]
    if number in LIST["ready"]:
        c = LIST["ready"][number]
        return c["wires"] * c["length"] / 1000 * wire(c["awg"]) + c["grams"]
    if number in load():
        return board_grams(load()[number])
    return PARTS[number]["grams"]


def servo_cables() -> float:
    c = LIST["with_the_servos"]
    return c["cables"] * (3 * c["length"] / 1000 * wire(c["awg"]) + c["grams"])


def weights() -> dict[str, float]:
    """Grams in the head and in the stand, spares not counted. Displays, servos and buttons are in cad/head."""
    out = {side: sum(p.get("used", p["quantity"]) * grams(p["id"]) for p in PARTS.values() if p["side"] == side)
           for side in SIDES}
    out["head"] += servo_cables()
    return out


# --- Money ------------------------------------------------------------------------------------------------------------


def costs(side: str | None = None) -> tuple[float, float, float]:
    rows = [p for p in PARTS.values() if side in (None, p["side"])]
    return tuple(sum(p["quantity"] * p[k] for p in rows) for k in ("low", "price", "high"))


# --- What can be wrong with it ----------------------------------------------------------------------------------------

# Cable, end -> what its contacts have to be: the plug of a board, or the robot's port
ENDS = {("TR-H-701", 0): "port", ("TR-H-701", 1): ("TR-H-703", "J1"), ("TR-H-707", 0): ("TR-H-703", "J6"),
        ("TR-H-711", 0): ("TR-H-713", "J5"), ("TR-H-711", 1): "port"}
SAME = {"0V_SERVO": "0V", "SWITCHED_12V": "12 V", "DATA_12": "DATA"}  # the two returns meet at the head board's plug


def pins(end: str | tuple[str, str]) -> dict[int, str]:
    if end == "port":
        robot = yaml.safe_load((ROOT / "robot/expression.yaml").read_text())
        return robot["ports"]["connector"]["pins"]
    board, plug = end
    return {int(contact): net for contact, net in load()[board].parts[plug].nets.items() if contact.isdigit() and net}


def problems() -> list[str]:
    out = []
    for p in PARTS.values():
        if not 0 < p["low"] <= p["price"] <= p["high"]:
            out.append(f"{p['id']}: low, price and high are not in order")
        if p["basis"] not in ("read", "calculated", "estimated") or (p["basis"] == "read" and not p["source"]):
            out.append(f"{p['id']}: where does the price come from?")
        if p["side"] not in SIDES or grams(p["id"]) <= 0:
            out.append(f"{p['id']}: which side, and how heavy?")
    for number, cable in CABLES.items():
        for end in (0, 1):
            used = [w[end] for w in cable["wires"]]
            if len(set(used)) < len(used):
                out.append(f"{number}: two wires in one contact")
            found = pins(ENDS[number, end]) if (number, end) in ENDS else {}
            for w in cable["wires"]:
                want = found.get(w[end], "nothing") if found else w[2]
                if SAME.get(want, want) != SAME.get(w[2], w[2]):
                    out.append(f"{number}: contact {w[end]} at end {end + 1} carries {w[2]}, but there it is {want}")
    skeleton = ROOT / "cad/head/prices.yaml"
    if skeleton.exists():
        names = set(re.findall(r"[\w.-]+", skeleton.read_text()))
        out += [f"{n}: {e['name']} is not in cad/head/prices.yaml" for n, e in LIST["elsewhere"].items()
                if e["name"] not in names]
    return out


# --- For people -------------------------------------------------------------------------------------------------------


def table() -> str:
    """The list in Markdown, for README.md."""
    out = []
    for side, title in SIDES.items():
        out += [f"**{title}**", "",
                "| Part | Pieces | What | Order, or what fits instead | Each: low / likely / high | Price from "
                "| Grams |",
                "| --- | ---: | --- | --- | ---: | --- | ---: |"]
        for p in PARTS.values():
            if p["side"] != side:
                continue
            name = " ".join(t for t in (p["maker"], p["part_number"]) if t)
            basis = f"[{p['basis']}]({p['source']})" if p["source"] else p["basis"]
            out.append(f"| {p['id']} | {p['quantity']} | {p['text']} | {name}. {p['need'][0].upper()}{p['need'][1:]} | "
                       f"${p['low']:.2f} / {p['price']:.2f} / {p['high']:.2f} | {basis} | {grams(p['id']):.0f} |")
        if side == "head":
            out.append(f"| | {LIST['with_the_servos']['cables']} | Cables that come with the servos | | | | "
                       f"{servo_cables():.0f} together |")
        low, likely, high = costs(side)
        out += [f"| | | **together** | | **${low:.0f} / {likely:.0f} / {high:.0f}** | | "
                f"**{weights()[side]:.0f}** |", ""]
    out += ["Notes:", ""] + [textwrap.fill(f"- {p['id']}: {p['note']}.", 120, subsequent_indent="  ",
                                           break_long_words=False, break_on_hyphens=False)
                             for p in PARTS.values() if p["note"]]
    return "\n".join(out)


COLORS = {"red": "#D62728", "black": "#222222", "orange": "#E8820C", "blue": "#1F5FBF", "white": "#B8B8B8"}


def drawing() -> bytes:
    """One page: every cable with its housings, contacts, wires and lengths."""
    import matplotlib
    matplotlib.use("pdf")
    import matplotlib.pyplot as plt
    figure = plt.figure(figsize=(11.69, 8.27))
    page = figure.add_axes((0, 0, 1, 1))
    page.set(xlim=(0, 297), ylim=(210, 0))
    page.axis("off")

    def write(x: float, y: float, text: str, size: float = 8, **more) -> None:
        page.text(x, y, text, fontsize=size, va="center", family="DejaVu Sans", **more)

    write(10, 9, "Cables for the head of the Triceratops robot, one piece of each", 13, weight="bold")
    write(10, 15.5, "Lengths from housing to housing, 5 mm more or less. Stranded copper wire, insulation for 60 V and "
          "80 °C or more. Wires loose or held together with a few ties, no hard sleeve.")
    write(10, 20.5, "Contacts are counted as the maker of the housing counts them (number on the housing or in its "
          "drawing). Crimp with the maker's contacts for the wire. Do not solder the ends.")
    write(10, 25.5, "Test every wire from contact to contact, and that no contact is joined to another one except "
          "those of the same name.")
    y = 35.0
    for number, cable in CABLES.items():
        high = len(cable["wires"]) * 4.3
        write(10, y, f"{number}   {cable['name']}", 11, weight="bold")
        write(10, y + 5.5, f"{cable['length']} mm. {len(cable['wires'])} wires of {cable['awg']} AWG, each at most "
              f"{cable['od']} mm thick with its insulation")
        top = y + 11
        for end, (x, side) in enumerate(((78, "right"), (212, "left"))):
            info = cable["ends"][end]
            page.add_patch(plt.Rectangle((x - 7, top - 2), 14, high + 0.5, fill=False, lw=1.1))
            tx = x - 10 if side == "right" else x + 10
            name, _, kind = info["housing"].partition(", ")
            for i, line in enumerate((name, f"contacts {info['contact']}", info["place"], kind)):
                write(tx, top + 1 + 4.3 * i, line, 7.6, ha=side, weight="bold" if i == 0 else "normal")
        for i, (one, two, what, color) in enumerate(cable["wires"]):
            at = top + 1 + 4.3 * i
            page.plot((85, 205), (at, at), color=COLORS[color], lw=2.0, solid_capstyle="butt")
            write(78, at, str(one), 8.5, ha="center")
            write(212, at, str(two), 8.5, ha="center")
            write(145, at, f" {what}, {color} ", 7.2, ha="center", bbox={"fc": "white", "ec": "none", "pad": 0.6})
        y = top + high + 4
        if "also" in cable:
            write(10, y, cable["also"])
            y += 5
        y += 5
    write(10, 203, f"Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/"
          f"triceratops-robot. electrical/head, {DATE}. Made from parts.yaml, nothing here has been built yet.", 7)
    out = io.BytesIO()
    figure.savefig(out, format="pdf", metadata={"CreationDate": None, "Title": "Cables for the head", "Producer": None})
    plt.close(figure)
    return out.getvalue()


def sheet() -> str:
    """The same as a table: one line per wire."""
    rows = [["Cable", "Name", "Length mm", "AWG", "Housing 1", "Contact 1", "Housing 2", "Contact 2", "Carries",
             "Color"]]
    for number, c in CABLES.items():
        one, two = (e["housing"].split(",")[0] for e in c["ends"])
        rows += [[number, c["name"], c["length"], c["awg"], one, a, two, b, what, color]
                 for a, b, what, color in c["wires"]]
    text = io.StringIO()
    csv.writer(text, lineterminator="\n").writerows(rows)
    return text.getvalue()


def main() -> int:
    if "--cables" in sys.argv:
        (HERE / "order/cables.pdf").write_bytes(drawing())
        (HERE / "order/cables.csv").write_text(sheet())
        return 0
    print(table())
    total = costs()
    print(f"\nEverything: ${total[0]:.0f} / {total[1]:.0f} / {total[2]:.0f}. "
          + ", ".join(f"{k} {v:.0f} g" for k, v in weights().items()))
    for number in PARTS:
        print(f"  {number} {PARTS[number].get('used', PARTS[number]['quantity'])} x {grams(number):.1f} g")
    print("\n".join(problems()))
    return 1 if problems() else 0


if __name__ == "__main__":
    sys.exit(main())
