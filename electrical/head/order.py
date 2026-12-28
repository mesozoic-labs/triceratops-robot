# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes the files that go to the maker of the two boards. README.md says where each of them goes.

    python3 -m electrical.head.order               writes order/. Needs KiCad 9
    python3 -m electrical.head.order --pictures    writes pictures/: both sides of both boards. Needs its 3D models too
    python3 -m electrical.head.order --price       what two fitted boards cost, calculated

The files in order/ come out the same, byte for byte, as long as the board files and KiCad stay the same.
"""

from __future__ import annotations

import csv
import io
import math
import re
import sys
import tempfile
import zipfile
from pathlib import Path

from electrical.head.circuit import HERE, Board, Part, load
from electrical.head.kicad import run
from electrical.head.kicad_text import every, first, parse

ORDER, PICTURES = HERE / "order", HERE / "pictures"
DATE = "2026-12-24"  # stands in the files instead of the time at which somebody made them
SIDES = ["F.Mask", "B.Mask", "F.Paste", "F.SilkS", "B.SilkS", "Edge.Cuts"]

# Degrees against the clock that JLCPCB's own drawing of a case is turned against KiCad's. From the tables of two open
# tools: github.com/bennymeg/Fabrication-Toolkit and github.com/matthewlai/JLCKicadTools. TO-252, the case of the
# converter and the small 8-pin case are not in them or not in one voice. The maker's preview shows whether it is right
TURNS = {"SOT-23": 180, "SOIC-": 270, "TI_SO-PowerPAD": 270, "VSSOP-8": 270, "CP_Elec_": 180, "TO-252": 180,
         "JST_PH_S": 180, "JST_SH_SM": 180}

# What JLCPCB asks for the small service ("economic"), in US dollars. From search results of its own help pages, 24 Dec
# 2026: https://jlcpcb.com/help/article/PCB-Assembly-FAQs. Other pages of it differ by some cents. The prices of the
# bare boards are from memory
SETUP, STENCIL, LOADING, JOINT = 8.00, 1.50, 3.00, 0.0017  # LOADING: for each type of part that is not always loaded
PIN, PINS = 0.0173, 3.50  # soldered by hand: each pin, and once per order
CREDIT = ("Triceratops robot by Michael Kudlaty, Mesozoic Labs", "https://github.com/mesozoic-labs/triceratops-robot")
BARE = {4: 7.00, 2: 4.00}  # five bare boards up to 100 x 100 mm, by layers


def stem(board: Board) -> str:
    return f"{board.id}-{board.revision}"


def table(rows: list[list]) -> str:
    out = io.StringIO()
    csv.writer(out, lineterminator="\n").writerows(rows)
    return out.getvalue()


def bought(board: Board) -> dict[str, list[Part]]:
    """Number at the maker's shop -> the places that it goes to."""
    out: dict[str, list[Part]] = {}
    for part in board.parts.values():
        if "lcsc" in part.buy:
            out.setdefault(part.buy["lcsc"], []).append(part)
    return out


def parts_list(board: Board) -> str:
    rows = [["Comment", "Designator", "Footprint", "JLCPCB Part #", "Maker and part number", "Quantity",
             "Another part instead"]]
    for number, parts in bought(board).items():
        what = re.sub(r"^socket strip \d$", "socket strip, 20 contacts", parts[0].what)
        rows.append([what, ",".join(p.ref for p in parts), parts[0].footprint.split(":")[1], number,
                     parts[0].buy["part"], len(parts), parts[0].buy["others"]])
    return table(rows)


def footprints(board: Board) -> dict[str, list]:
    """Name of a part -> its footprint in the board file."""
    tree = parse((HERE / f"{board.id}.kicad_pcb").read_text())
    return {next(p[2] for p in every(f, "property") if p[1] == "Reference"): f for f in every(tree, "footprint")}


def drilled(footprint: list) -> bool:
    return any(pad[2] == "thru_hole" for pad in every(footprint, "pad"))


def placement(board: Board) -> str:
    """Millimeters from the lower left corner, y upward, degrees against the clock. The middle of the pads for plugs."""
    rows, shapes = [["Designator", "Mid X", "Mid Y", "Layer", "Rotation"]], footprints(board)
    for part in board.parts.values():
        if "lcsc" not in part.buy:
            continue
        x, y, turn = part.at
        name = part.footprint.split(":")[1]
        if drilled(shapes[part.ref]) and not name.startswith("TI_SO"):
            places = [first(pad, "at") for pad in every(shapes[part.ref], "pad") if pad[1]]
            xs, ys = [float(p[1]) for p in places], [float(p[2]) for p in places]
            dx, dy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
            c, s = round(math.cos(math.radians(turn))), round(math.sin(math.radians(turn)))
            x, y = x + dx * c + dy * s, y - dx * s + dy * c
        more = next((v for k, v in TURNS.items() if name.startswith(k)), 0)
        rows.append([part.ref, f"{x:.3f}", f"{board.size[1] - y:.3f}", "Top", f"{(turn + more) % 360:g}"])
    return table(rows)


def gerbers(board: Board) -> bytes:
    """All layers and holes in one zip."""
    file = HERE / f"{board.id}.kicad_pcb"
    copper = ["F.Cu", *(f"In{n}.Cu" for n in range(1, board.layers - 1)), "B.Cu"]
    with tempfile.TemporaryDirectory() as folder:
        run("pcb", "export", "gerbers", "-l", ",".join(copper + SIDES), "--subtract-soldermask",
            "--use-drill-file-origin", "-o", f"{folder}/", file)
        run("pcb", "export", "drill", "--drill-origin", "plot", "--excellon-separate-th", "-o", f"{folder}/", file)
        time = re.compile(r"\d{4}-\d\d-\d\d[T ]\d\d:\d\d:\d\d([+-]\d\d:?\d\d)?")
        files = {p.name: time.sub(f"{DATE}T00:00:00+00:00", p.read_text()) for p in sorted(Path(folder).iterdir())}
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for name, text in files.items():
            info = zipfile.ZipInfo(name, (*map(int, DATE.split("-")), 0, 0, 0))
            info.compress_type, info.external_attr = zipfile.ZIP_DEFLATED, 0o644 << 16
            archive.writestr(info, text)
    return out.getvalue()


def drawing(board: Board) -> bytes:
    """One page A4: every part with its name, and a dot at contact 1 where a part has a right way round."""
    drawn = []
    for layers, color in (("Edge.Cuts,F.Fab", "#000000"), ("Dwgs.User", "#E00000")):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder, "drawing.svg")
            run("pcb", "export", "svg", "--mode-single", "--black-and-white", "--exclude-drawing-sheet",
                "--page-size-mode", 2, "--drill-shape-opt", 1, "-l", layers, "-o", file, HERE / f"{board.id}.kicad_pcb")
            text = file.read_text()
        body = text[text.index(">", text.index("<svg")) + 1:text.rindex("</svg>")]
        body = re.sub(r"<(title|desc)>.*?</\1>|<!--.*?-->", "", body, flags=re.S)
        drawn.append(body.strip().replace("#000000", color))
        if color == "#000000":
            x, y, width, height = map(float, re.search(r'viewBox="([^"]+)"', text)[1].split())
    scale = min(281 / width, 172 / height)
    lines = [f"{board.id} {board.name}, revision {board.revision}. Seen from above, all parts on this side. "
             f"{board.size[0]} x {board.size[1]} mm, {board.thickness} mm thick, {board.layers} layers of copper.",
             "Red dot: contact 1 of a part that must not be turned round (diode, lamp: the side with the bar). "
             f"This page is {scale:.2f} times as large as the board.", *CREDIT]
    title = "".join(f'<text x="8" y="{10 + 5 * i}" font-family="sans-serif" font-size="3.6">{line}</text>'
                    for i, line in enumerate(lines))
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="297mm" height="210mm" viewBox="0 0 297 210">'
            f'<rect width="297" height="210" fill="white"/>{title}<g transform="translate(8 32) scale({scale:.4f}) '
            f'translate({-x:g} {-y:g})">{''.join(drawn)}</g></svg>\n').encode()


def diagram(board: Board) -> bytes:
    """The circuit diagram, for people."""
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder, "diagram.pdf")
        run("sch", "export", "pdf", "-o", file, HERE / f"{board.id}.kicad_sch")
        return re.sub(rb"/CreationDate \(D:\d{14}\)", f"/CreationDate (D:{DATE.replace('-', '')}000000)".encode(),
                      file.read_bytes())


def price(board: Board, fitted: int = 2) -> dict[str, float]:
    """US dollars before tax and shipping, five bare boards of which `fitted` get their parts."""
    shapes, kinds = footprints(board), bought(board)
    pins = sum(len(every(shapes[p.ref], "pad")) for parts in kinds.values() for p in parts if drilled(shapes[p.ref])
               and not p.footprint.split(":")[1].startswith("TI_SO"))
    joints = sum(len(every(shapes[p.ref], "pad")) for parts in kinds.values() for p in parts) - pins
    return {
        "parts": fitted * sum(p.buy["usd"] for parts in kinds.values() for p in parts),
        "five bare boards": BARE[board.layers],
        "setup and stencil": SETUP + STENCIL,
        "loading": LOADING * sum(not parts[0].buy.get("loaded") for parts in kinds.values()),
        "soldering": fitted * joints * JOINT + PINS + fitted * pins * PIN,
    }


def files(board: Board) -> dict[str, bytes]:
    name = stem(board)
    return {f"{name}-gerber.zip": gerbers(board), f"{name}-parts.csv": parts_list(board).encode(),
            f"{name}-placement.csv": placement(board).encode(), f"{name}-drawing.svg": drawing(board),
            f"{name}-schematic.pdf": diagram(board)}


def main() -> None:
    if "--price" in sys.argv:
        for board in load().values():
            items = price(board)
            print(f"{board.id} {board.name}, two fitted: ${sum(items.values()):.0f}  "
                  + ", ".join(f"{k} {v:.2f}" for k, v in items.items()))
        return
    if "--pictures" in sys.argv:
        PICTURES.mkdir(exist_ok=True)
        for board in load().values():
            for side, name in (("top", "front"), ("bottom", "back")):
                run("pcb", "render", "--side", side, "--width", 1500, "--height", 1100, "--quality", "basic",
                    "--background", "opaque", "-o", PICTURES / f"{board.id}-{name}.png", HERE / f"{board.id}.kicad_pcb")
        return
    ORDER.mkdir(exist_ok=True)
    for board in load().values():
        for name, content in files(board).items():
            (ORDER / name).write_bytes(content)
            print(name, len(content), "bytes")


if __name__ == "__main__":
    main()
