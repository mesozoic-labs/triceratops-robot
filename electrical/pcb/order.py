# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes the files that go to the maker of the board, and the pictures that help to check his preview.

    python -m electrical.pcb.order              writes electrical/pcb/order/. Needs KiCad 9
    python -m electrical.pcb.order --pictures   the two pictures of the fitted board too. Needs KiCad's 3D models

All files but the two pictures come out the same, byte for byte, each time. electrical/pcb/check.py relies on that.
"""

from __future__ import annotations

import csv
import io
import math
import re
import sys
import tempfile
import zipfile
from functools import lru_cache
from pathlib import Path

from electrical.boards import load_boards, types
from electrical.pcb.board import LAYERS, VIA, fitted, turn
from electrical.pcb.drawing import shown_value
from electrical.pcb.footprints import outline, pads
from electrical.pcb.project import (ADDRESS, BOARD, CLASSES, CREDIT, DATE, DEFAULT, HERE, LICENSE, NAME, REVISION,
                                    TITLE, layout, run, tool)

ORDER = HERE / "order"
STEM = f"{NAME}-{REVISION}"
GERBERS, PARTS, PLACES, SHEET = (ORDER / f"{STEM}-{end}"
                                 for end in ("gerber.zip", "parts.csv", "placement.csv", "drawing.pdf"))
PICTURES = {"top": ORDER / f"{STEM}-top.png", "bottom": ORDER / f"{STEM}-bottom.png"}
PLOTTED = [*LAYERS, "F.Paste", "F.SilkS", "B.SilkS", "F.Mask", "B.Mask", "Edge.Cuts"]

# The assembler's own drawing of a case may lie differently from KiCad's: degrees against the clock that are added.
# Three open tools that write such files for JLCPCB agree on the first five: github.com/bennymeg/Fabrication-Toolkit (29
# Sep 2026), github.com/matthewlai/JLCKicadTools and github.com/INTI-CMNB/KiBot. TO-252 and the switch are in none of
# them. These two come from github.com/CDFER/JLCPCB-Kicad-Library, which holds the assembler's own drawings: there
# TO-252 lies in two ways, and only a sister of the switch is in it. Nothing is verified with JLCPCB: README.md says how
# to check it in the preview.
TURNS = [(r"SOT-23", 180), (r"SOT-223", 180), (r"SOIC-", 270), (r"CP_Elec_", 180), (r"CP_EIA-", 180), (r"TO-252", 180),
         (r"SW_DIP_", 270)]
# Where the drawing in that library has its middle, seen from KiCad's, in mm: for TO-252 it is closer to the legs
MIDDLES = [(r"TO-252", (-1.65, 0.0))]
# What a preview must show at the red dot of the drawing
MARKS = {"plug": "pole 1", "diode": "cathode, the band", "zener": "cathode, the band",
         "suppressor": "cathode, the band",
         "led": "cathode, the green mark or the cut corner", "electrolytic": "plus, the side without the black mark",
         "tantalum": "plus, the side with the bar", "dip switch": "switch 1", "socket": "pole 1"}


def natural(i: str) -> tuple[str, int]:
    return re.sub(r"\d", "", i), int(re.sub(r"\D", "", i))


def kinds() -> dict[str, list[str]]:
    """Type of part -> the places it goes to, in the order of parts.yaml."""
    where: dict[str, list[str]] = {}
    for i, (_, kind, _) in fitted().items():
        if kind:
            where.setdefault(kind, []).append(i)
    return {kind: sorted(where[kind], key=natural) for kind in types() if kind in where}


def through(kind: str) -> bool:
    """Whether the part has pins that go through the board."""
    return any(p["kind"] == "thru_hole" for p in pads(footprint_name(kind)))


def footprint_name(kind: str) -> str:
    return next(name for _, k, name in fitted().values() if k == kind)


def table(rows: list[list]) -> str:
    out = io.StringIO()
    csv.writer(out, lineterminator="\n").writerows(rows)
    return out.getvalue()


def parts_list() -> str:
    """The first four columns have the names that JLCPCB looks for."""
    rows = [["Comment", "Designator", "Footprint", "JLCPCB Part #", "Manufacturer", "MPN", "Quantity", "Soldered",
             "Substitute"]]
    for kind, places in kinds().items():
        t = types()[kind]
        rows.append([f"{shown_value(kind)} {t['kind']}", ",".join(places), footprint_name(kind).split(":")[1],
                     t.get("lcsc", ""),
                     t["maker"], t["number"], len(places), "through hole" if through(kind) else "surface",
                     "ask first" if t["swap"] == "no" else t["swap"]])
    return table(rows)


def middle(name: str) -> tuple[float, float]:
    """Where the assembler's drawing has its origin. With pins it is the middle of the pads, else KiCad's origin."""
    if moved := next((at for pattern, at in MIDDLES if re.match(pattern, name.split(":")[1])), None):
        return moved
    xs = [p["x"] + s * p["size"][0] / 2 for p in pads(name) for s in (-1, 1)]
    ys = [p["y"] + s * p["size"][1] / 2 for p in pads(name) for s in (-1, 1)]
    x, y = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    return (x, y) if any(p["kind"] == "thru_hole" for p in pads(name)) else (0.0, 0.0)


def placement(turned: bool = True) -> str:
    """Millimeters from the lower left corner, y upward, degrees against the clock."""
    rows, height = [["Designator", "Mid X", "Mid Y", "Layer", "Rotation"]], layout()["board"]["height"]
    for i, (_, kind, name) in sorted(fitted().items(), key=lambda x: natural(x[0])):
        if kind:
            x, y, a = layout()["places"][i]
            dx, dy = turn(*middle(name), a)
            more = next((d for pattern, d in TURNS if re.match(pattern, name.split(":")[1])), 0) if turned else 0
            rows.append([i, f"{x + dx:.3f}", f"{height - y - dy:.3f}", "Top", f"{(a + more) % 360:g}"])
    return table(rows)


@lru_cache
def gerbers() -> bytes:
    """One zip of all layers and holes. The time that KiCad writes into each file becomes the date of the revision."""
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder, "out")
        out.mkdir()
        run(tool("kicad-cli"), "pcb", "export", "gerbers", "-l", ",".join(PLOTTED), "--subtract-soldermask",
            "--use-drill-file-origin", "--precision", 5, "-o", f"{out}/", BOARD)
        run(tool("kicad-cli"), "pcb", "export", "drill", "--drill-origin", "plot", "--excellon-separate-th", "-o",
            f"{out}/", BOARD)
        files = {}
        for path in sorted(out.iterdir()):
            text = path.read_text()
            text = re.sub(r"\d{4}-\d\d-\d\d[T ]\d\d:\d\d:\d\d([+-]\d\d:?\d\d)?", f"{DATE}T00:00:00+00:00", text)
            files[path.name] = text
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for name, text in files.items():
            info = zipfile.ZipInfo(name, (*map(int, DATE.split("-")), 0, 0, 0))
            info.compress_type, info.external_attr = zipfile.ZIP_DEFLATED, 0o644 << 16
            z.writestr(info, text)
    return out.getvalue()


# --- which way the parts lie ------------------------------------------------------------------------------------------

BAND, LEG, DOT = "the light band", "the single leg", "the dot at pin 1"
# What the preview shows of a part that has a direction: beginning of the footprint or kind of part, the words for its
# case, what to look for, and where that lies on the footprint: pads, or a direction x, y
SIGNS: list[tuple[str, str, str, tuple]] = [
    ("led", "lamp", "the green mark", ("K",)), ("diode", "flat diode", BAND, ("K",)),
    ("zener", "flat diode", BAND, ("K",)), ("suppressor", "flat diode", BAND, ("K",)),
    ("electrolytic", "round can", "the black half of the top", ("-",)), ("tantalum", "yellow block", "the bar", ("+",)),
    ("SOT-23-5", "case with five legs", "the side with two legs", ("4", "5")), ("SOT-23", "three legs", LEG, ("3",)),
    ("SOT-223", "three legs and a wide one", "the wide leg", (1, 0)),
    ("TO-252", "two legs and a metal plate", "the metal plate", (1, 0)),
    ("SOIC", "chip", DOT, ("1",)), ("SMDIP", "chip with four legs", DOT, ("1",)),
    ("SW_DIP", "three switches", "the number 1", ("1",)),
    ("JST_SH", "small socket", "the four small legs", ("1", "2", "3", "4")),
    ("JST_XH", "white socket with three pins", "the wall with two slots", (0, -1)),
    ("Plug_", "green plug", "the opening, over the edge", (0, 1))]
WAYS = {(0, -1): "up", (0, 1): "down", (-1, 0): "left", (1, 0): "right", (-1, -1): "upper left", (1, -1): "upper right",
        (-1, 1): "lower left", (1, 1): "lower right"}


def ways() -> list[tuple[str, str, str, list[str]]]:
    """Case, what to look for, where it points on the board seen from above, and the parts for which that is right."""
    out: dict[tuple[str, str, str], list[str]] = {}
    for i, (_, kind, name) in fitted().items():
        what, case = types()[kind]["kind"] if kind else "", name.split(":")[1]
        sign = next((s for s in SIGNS if s[0] == what or case.startswith(s[0])), None)
        if not sign or what == "two-way suppressor":
            continue
        _, words, look, at = sign
        if isinstance(at[0], str):
            names = [str(types()[kind]["pads"].get(p, p)) for p in at]
            some = [(p["x"], p["y"]) for p in pads(name) if p["number"] in names]
            at = tuple(sum(c) / len(some) for c in zip(*some))
        x, y = turn(*at, layout()["places"][i][2])
        most = max(abs(x), abs(y))
        way = WAYS[tuple(int(math.copysign(1, c)) if abs(c) > 0.2 * most else 0 for c in (x, y))]
        out.setdefault((words, look, way), []).append(i)
    order = [s[1] for s in SIGNS]
    return [(*key, sorted(some, key=natural)) for key, some in sorted(out.items(), key=lambda x: order.index(x[0][0]))]


# --- the drawing ------------------------------------------------------------------------------------------------------

def marked(i: str) -> tuple[float, float] | None:
    """Where pin 1 of a part lies that must not be turned round, or None."""
    _, kind, name = fitted()[i]
    if not kind or types()[kind]["kind"] in ("resistor", "ceramic", "ptc", "two-way suppressor", "socket strip",
                                             "header"):
        return None
    x, y, a = layout()["places"][i]
    first = next(p for p in pads(name) if p["number"] == "1")
    dx, dy = turn(first["x"], first["y"], a)
    return x + dx, y + dy


def notes() -> list[tuple[str, list[str]]]:
    """What the drawing says beside the picture."""
    plan, count = layout(), {k: len(v) for k, v in kinds().items()}
    outline, slot = plan["board"], plan["slots"][0][2:]
    pins = sum(count[k] * len(pads(footprint_name(k))) for k in count if through(k))
    pierced = sum(n for k, n in count.items() if through(k))
    surface = sum(count.values()) - pierced
    finest = min([DEFAULT["track_width"], *(c["track_width"] for c in CLASSES.values())])
    return [
        ("Board", [f"{outline['width']} × {outline['height']} mm, corners {outline['corner']} mm round, 1.6 mm thick",
                   "FR-4, 4 layers from above: F.Cu parts, In1.Cu 0 V, In2.Cu supplies, B.Cu",
                   "copper 35 µm outside, 17.5 µm inside",
                   f"tracks {finest:g} mm or wider, {DEFAULT['clearance']:g} mm apart or more",
                   f"vias {VIA[0]:g} mm with a hole of {VIA[1]:g} mm, covered with solder mask",
                   "solder mask green, print white, finish HASL without lead or ENIG",
                   "every board is tested electrically"]),
        ("Parts", [f"all on the upper side: {surface} on the surface, {pierced} in holes with {pins} pins",
                   "nothing stays empty. What may be fitted instead stands in the parts list",
                   "the Teensy 4.1 and the plugs of the cables do not come with the board"]),
        ("Holes", [f"{len(plan['holes'])} for M3, 3.2 mm, without copper, at x, y from the upper left corner:",
                   "   ".join(f"{x:g} | {y:g}" for x, y in plan["holes"][:4]),
                   "   ".join(f"{x:g} | {y:g}" for x, y in plan["holes"][4:]),
                   f"{len(plan['slots'])} slots {min(slot):g} × {max(slot):g} mm for cable ties"])]


def drawing() -> bytes:
    """One page A4: the board from above in its real size, with a red dot at pin 1 of every part that has one."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
    plt.rcParams.update({"font.family": "DejaVu Sans", "pdf.fonttype": 3})
    figure = plt.figure(figsize=(297 / 25.4, 210 / 25.4))
    ax = figure.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, 297), ylim=(210, 0))
    ax.axis("off")
    plan, (ox, oy) = layout(), (14, 26)
    w, h = plan["board"]["width"], plan["board"]["height"]
    ax.add_patch(Rectangle((5, 5), 287, 200, fill=False, lw=0.6))
    ax.add_patch(FancyBboxPatch((ox + 2, oy + 2), w - 4, h - 4, boxstyle="round,pad=2", fc="#f3f6f2", ec="black",
                                lw=0.8))
    for x1, x2 in [plan["gap"]]:
        ax.add_patch(Rectangle((ox + x1, oy), x2 - x1, h, fc="#dddddd", ec="none"))
    for x, y in plan["holes"]:
        ax.add_patch(Circle((ox + x, oy + y), 1.6, fc="white", ec="black", lw=0.6))
    for x, y, a, b in plan["slots"]:
        ax.add_patch(Rectangle((ox + x - a / 2, oy + y - b / 2), a, b, fc="white", ec="black", lw=0.6))
    for i, (_, kind, name) in fitted().items():
        x, y, a = plan["places"][i]
        if not kind:
            ax.add_patch(Circle((ox + x, oy + y), 1, fc="#eeeeee", ec="#999999", lw=0.3))
            continue
        (x1, y1), (x2, y2) = (turn(*p, a) for p in (outline(name)[:2], outline(name)[2:]))
        x1, x2, y1, y2 = min(x1, x2) + x + ox, max(x1, x2) + x + ox, min(y1, y2) + y + oy, max(y1, y2) + y + oy
        dot = marked(i)
        ax.add_patch(Rectangle((x1, y1), x2 - x1, y2 - y1, fc="#ffe9c7" if dot else "white", ec="#555555", lw=0.3))
        long, high = x2 - x1, y2 - y1
        size = min(6.0, 2.83 * max(long, high) / (0.62 * len(i)), 2.83 * min(long, high) / 1.1)
        ax.text((x1 + x2) / 2, (y1 + y2) / 2, i, size=max(2.2, size), rotation=0 if long >= high else 90, ha="center",
                va="center")
        if dot:
            ax.add_patch(Circle((ox + dot[0], oy + dot[1]), 0.55, fc="red", ec="none", zorder=5))
    arrow = {"arrowstyle": "<->", "lw": 0.5, "shrinkA": 0, "shrinkB": 0}
    ax.annotate("", (ox, oy - 5), (ox + w, oy - 5), arrowprops=arrow)
    ax.text(ox + w / 2, oy - 6, f"{w} mm", size=7, ha="center", va="bottom")
    ax.annotate("", (ox - 4, oy), (ox - 4, oy + h), arrowprops=arrow)
    ax.text(ox - 5, oy + h / 2, f"{h} mm", size=7, ha="right", va="center", rotation=90)
    ax.text(ox, 14, f"{STEM}  {TITLE}: board and fitting, seen from above, 1 : 1", size=11, weight="bold", va="center")
    y = oy + h + 9
    for n, (title, lines) in enumerate(notes()):
        x = (14, 14, 160)[n]
        y = oy + h + 9 if n in (0, 2) else y + 7
        ax.text(x, y, title, size=8, weight="bold", va="center")
        for line in lines:
            y += 4.2
            ax.text(x, y, line, size=6.5, va="center")
    x, y = ox + w + 6, oy + 2
    ax.text(x, y, "Red dot: pin 1", size=8, weight="bold", va="center")
    ax.text(x, y + 4.2, "The preview must show there:", size=6.5, va="center")
    y += 9
    for what, sign in {**MARKS, "every chip and transistor": "pin 1, a dot or a cut edge"}.items():
        ax.text(x, y, {"led": "lamp", "zener": "Zener diode"}.get(what, what), size=6.5, va="center", weight="bold")
        ax.text(x, y + 3.6, sign, size=6.5, va="center")
        y += 8
    ax.text(x, y + 2, "The openings of all plugs", size=6.5, va="center")
    ax.text(x, y + 5.6, "face the edge of the board.", size=6.5, va="center")
    ax.text(160, 188, CREDIT, size=7, weight="bold", va="center")
    ax.text(160, 192.5, ADDRESS, size=6.5, va="center")
    ax.text(160, 197, f"{NAME}, revision {REVISION}, {DATE}. License {LICENSE}. All sizes in mm.", size=6.5,
            va="center")
    out = io.BytesIO()
    figure.savefig(out, format="pdf", metadata={"CreationDate": None, "Producer": None, "Creator": None, "Title": STEM})
    plt.close(figure)
    return out.getvalue()


# --- all together -----------------------------------------------------------------------------------------------------

def texts() -> dict[Path, bytes]:
    return {GERBERS: gerbers(), PARTS: parts_list().encode(), PLACES: placement().encode(), SHEET: drawing()}


def compare() -> tuple[str, list[str]]:
    """What is made, and which files on disk are not what comes out now."""
    made = texts()
    wrong = [f"{path.name} is old. Run python -m electrical.pcb.order" for path, content in made.items()
             if not path.exists() or path.read_bytes() != content]
    wrong += [f"{path.name} is missing. Run python -m electrical.pcb.order --pictures" for path in PICTURES.values()
              if not path.exists()]
    return f"{len(made)} files byte for byte, {len(PICTURES)} pictures", wrong


def pictures() -> None:
    """What the fitted board looks like."""
    from PIL import Image
    with tempfile.TemporaryDirectory() as folder:
        for side, path in PICTURES.items():
            raw = Path(folder, f"{side}.png")
            run(tool("kicad-cli"), "pcb", "render", "--side", side, "--width", 3200, "--height", 2000, "--zoom", 1.55,
                "--quality", "basic", "--background", "opaque", "-o", raw, BOARD)
            with Image.open(raw) as image:
                small = image.convert("RGB").resize((1600, 1000), Image.LANCZOS).quantize(128, dither=Image.Dither.NONE)
                small.save(path, optimize=True)


def main() -> int:
    ORDER.mkdir(exist_ok=True)
    for path, content in texts().items():
        path.write_bytes(content)
        print(f"wrote {path.name}: {len(content) / 1000:.0f} kB")
    if "--pictures" in sys.argv:
        pictures()
        print("wrote", ", ".join(p.name for p in PICTURES.values()))
    boards = load_boards()
    print(f"{sum(len(b.fitted()) for b in boards.values())} parts of {len(kinds())} types")
    return 0


if __name__ == "__main__":
    sys.exit(main())
