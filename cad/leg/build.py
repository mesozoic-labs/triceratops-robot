"""Makes every file that belongs to the hind leg from the model.

    python -m cad.leg.build             run the checks, then write what has changed
    python -m cad.leg.build --check     only say which files are out of date; writes nothing

It writes machine/leg/ and print/leg/ (what a workshop and a print service get), the folder x6-option in both (the parts
that differ when an X6 drives hip pitch or knee), cad/leg/bill.json (what to make and to buy for one leg),
cad/leg/masses.json (for whoever updates the simulation) and the tables in cad/leg/README.md and in
docs/guide/11-build-the-leg.md. Text between two marker comments is written by this program: change the model, not the
text. The checks and the stress calculation keep their results in check.json and stress.json. The pictures have their
own command, cad.leg.pictures.
"""

from __future__ import annotations

import json
import math
import sys
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np

from cad.common.clearance import mesh
from cad.common.drives import DRIVES, Drive
from cad.common.export import slug, write
from cad.common.part import Part
from robot.definition import ROOT

from . import cables, check, masses, strength, stress
from . import layout as L
from . import model as M
from .assembly import bill, leg, needed
from .steps import STEPS, number
from .strength import markdown

HERE = Path(__file__).parent
GUIDE = ROOT / "docs/guide/11-build-the-leg.md"
HOW = {"mill": "milled", "turn": "turned", "print": "printed", "scissors": "cut with scissors"}
X6_ONLY = frozenset({"TR-L-204", "TR-L-207", "TR-L-305", "TR-L-706", "TR-L-707"})
# parts that are one outline all the way through, or nearly: the DXF gives a workshop the outline to price
FLAT = frozenset(f"TR-L-{n}" for n in (102, 103, 201, 202, 203, 204, 205, 210, 301, 302, 305, 501, 502, 503, 602, 703))
SMALL = frozenset({"TR-L-701", "TR-L-707"})             # the engraved credit makes their files the largest of all


@lru_cache
def parts() -> tuple[Part, ...]:
    """Every part to make, as the workshop gets it: guards with their engraved words."""
    words = {p.number: p for p in (M.front_guard("X4"), M.front_guard("X6"))}
    return tuple(words.get(p.number, p) for p in check.made_parts())


def groups() -> dict[str, list[Part]]:
    return {"leg": [p for p in parts() if p.number not in X6_ONLY],
            "leg/x6-option": [p for p in parts() if p.number in X6_ONLY]}


# --- the other leg ----------------------------------------------------------------------------------------------------

# These go into the right leg without being turned over: the lower link with its foot is built the same for both legs.
# Its two sides mirror each other. The cable slot of the foot then looks inward.
MOVES = {"TR-L-501": "same, as inner plate", "TR-L-502": "same, as outer plate", "TR-L-601": "same",
         "TR-L-602": "same", "TR-L-604": "same"}


def right_leg(part: Part) -> str:
    return MOVES.get(part.number) or ("same" if both_legs(part) else "mirror image")


def both_legs(part: Part) -> bool:
    """True if the mirror image of this part is the same part, turned over or round: then it also fits the right leg.
    An engraved number does not count."""
    solid = cq.Compound.makeCompound(part.solid.vals())
    body = mesh(solid, 0.05, 0.3).translate([-v for v in solid.Center().toTuple()])
    mirrored = body.mirror((0.0, 1.0, 0.0))
    # Its long axis has to come to lie where it was. Round parts have none: there every angle is tried.
    t = cq.Shape.matrixOfInertia(solid)
    skew, apart = 2 * t[0][1], t[0][0] - t[1][1]
    axis = math.degrees(math.atan2(skew, apart))                        # twice its angle, as the mirror needs it
    round_ = math.hypot(skew, apart) < 0.02 * (t[0][0] + t[1][1])
    angles = np.arange(0.0, 360.0, 5.0) if round_ else (0.0, 180.0, axis, axis + 180.0)
    best = max(((a, 0.0, float(c)) for a in (0.0, 180.0) for c in angles),
               key=lambda turn: (body ^ mirrored.rotate(turn)).volume())
    other = mirrored.rotate(best)
    left = [p for half in (body - other, other - body) for p in half.decompose()]
    # The mirrored letters are less than 0.4 mm thick by this measure, the edges of the mesh hardly anything.
    return all(2 * p.volume() / p.surface_area() < 0.45 for p in left)


# --- tables -----------------------------------------------------------------------------------------------------------

def made_table(chosen: list[Part], folder: str) -> str:
    """Parts with a link to the drawing, or for a printed part to the 3D view."""
    count = bill()["made"]
    rows = []
    for p in chosen:
        base, kind = ("print", "stl") if p.process == "print" else ("machine", "pdf")
        link = f"../../{base}/{folder}/{slug(p)}.{kind}"
        rows.append((f"[{p.number}]({link})", p.name, count.get(p.number, 1), f"{p.material}, {HOW[p.process]}",
                     p.stock, f"{1000 * p.mass_kg:.{0 if p.mass_kg > 0.001 else 1}f} g", right_leg(p)))
    return markdown(("Number", "Part", "Quantity", "Material", "Stock", "Mass each", "Right leg"), rows)


def step_table(key: str) -> str:
    """What a step of the guide needs."""
    rows = []
    for line in needed(key):
        torque = "" if line.torque is None else "see text" if line.torque == 0 else f"{line.torque:g} N·m"
        rows.append((line.quantity, f"`{line.id}`", line.text, torque, "yes" if line.locker else ""))
    return markdown(("Quantity", "Part", "What it is", "Tighten to", "Threadlocker"), rows)


def bought_table() -> str:
    rows = []
    for key, b in bill()["bought"].items():
        steps = ", ".join(str(number(place.rsplit(" ", 1)[0])) for place in b["where"].split(", "))
        rows.append((b["quantity"], f"`{key}`", b["text"], steps))
    return markdown(("Quantity", "Part", "What it is", "Used in step"), rows)


@lru_cache
def option() -> dict:
    """What changes in the bill when hip pitch or knee take an X6 instead of an X4."""
    def numbers(a=None) -> tuple[dict[str, int], dict[str, int]]:
        found = bill(a)
        return found["made"], {key: line["quantity"] for key, line in found["bought"].items()}
    four = numbers()
    out = {}
    for place, a in (("hip pitch", leg("X6", "X4")), ("knee", leg("X4", "X6"))):
        out[place] = {what: _change(*pair) for what, pair in zip(("made", "bought"), zip(four, numbers(a)))}
    return out


def _change(a: dict[str, int], b: dict[str, int]) -> dict[str, int]:
    return {key: b.get(key, 0) - a.get(key, 0) for key in sorted(a | b) if b.get(key, 0) != a.get(key, 0)}


def option_table() -> str:
    rows = []
    for place, change in option().items():
        every = [*change["made"].items(), *change["bought"].items()]
        less, more = (", ".join(f"{abs(n)} × `{key}`" for key, n in every if (n > 0) == plus) for plus in (False, True))
        rows.append((place, less, more))
    return markdown(("X6 at the", "Leave out", "Take instead"), rows)


def joints_table() -> str:
    rows = []
    for kind, name, plus in (("roll", "Hip roll", "foot outward"), ("pitch", "Hip pitch", "foot back"),
                             ("flexion", "Knee", "knee bends")):
        (low, low_hard), (high, high_hard) = L.limits(kind)
        rows.append((name, plus, f"{low:g}° to {high:g}°", f"{low_hard:g}° and {high_hard:g}°",
                     f"{L.JOINTS[kind]['torque_limit']:g} N·m"))
    low, high = L.ROBOT["geometry"]["foot"]["ankle_range_deg"]
    rows.append(("Ankle", "", f"{low:g}° to {high:g}°, metal, no rubber", "the same", "no drive, two springs"))
    head = "Joint", "Positive means", "Free to move", "Metal meets metal at", "Torque that the software allows"
    return markdown(head, rows)


def measure_table() -> str:
    """What to measure on a delivered drive. All values from cad/common/drives.py, which has them from the maker's
    drawings."""
    def both(f) -> tuple[str, str]:
        return f(DRIVES["X4"]), f(DRIVES["X6"])
    def pins(ring) -> str:
        if ring is None:
            return "no holes"
        kind = "pins" if ring.post else "holes"
        return f"{len(ring.points())} {kind} {ring.d:g} mm on a {ring.circle:g} mm circle"
    def over(d) -> str:
        """Over the outsides of two dowels in the housing: they lie opposite each other."""
        return f"{d.housing_pins.circle + d.housing_pins.d:.2f} mm"
    def hub_over(d) -> str:
        """Over the outsides of two of three dowels in the hub, 120 degrees apart."""
        return "" if d.hub_pins is None else f"{d.hub_pins.circle * math.sin(math.radians(60)) + d.hub_pins.d:.2f} mm"
    def thread(screws) -> str:
        late = f", they start {screws.lead:g} mm deep" if screws.lead else ""
        return f"{len(screws.points())} × {screws.size}, {screws.depth:g} mm deep{late}"
    def aside(d) -> float:
        return min(abs(a - b) for a in d.connector_angles for b in d.housing_pins.angles)
    long, wide = Drive.plug_space.__defaults__
    rows = [("Type on the label", *both(lambda d: d.sku), "read it"),
            ("Housing, diameter", *both(lambda d: f"{d.body_d:g} mm"), "caliper"),
            ("Mounting face to the rear end", *both(lambda d: f"{d.back:g} mm"), "caliper"),
            ("Hub, diameter and height over the mounting face", *both(lambda d: f"{d.hub_d:g} mm, {d.hub_h:g} mm"),
             "caliper"),
            ("Threads in the housing", *both(lambda d: thread(d.housing_screws)), "turn a screw in by hand"),
            ("Threads in the hub", *both(lambda d: thread(d.hub_screws)), "turn a screw in by hand"),
            ("Pins of the housing", *both(lambda d: pins(d.housing_pins)), "look"),
            ("Over two dowels or pins of the housing", *both(over), "caliper"),
            ("Pin holes of the hub", *both(lambda d: pins(d.hub_pins)), "look"),
            ("Over two dowels in the hub", *both(hub_over), "caliper"),
            ("Connectors, distance behind the mounting face",
             *both(lambda d: f"{-d.connector_z[1]:g} to {-d.connector_z[0]:g} mm"), "caliper"),
            ("Connectors, angle from the pins of the housing", *both(lambda d: f"{aside(d):g}°"),
             "lay it on the printed drawing"),
            ("Room that a plug with the start of its wires may take",
             *both(lambda d: f"{long:g} × {wide:g} × {d.connector_z[1] - d.connector_z[0]:g} mm"),
             "push a plug in, drive unpowered"),
            ("Mass", *both(lambda d: f"{1000 * d.mass:g} g"), "kitchen scale")]
    return markdown(("What", *both(lambda d: f"{d.name}, expected"), "How"), rows)


def cables_table() -> str:
    """The three free pieces of cable, from the last full check."""
    found = check.last_run()["variants"]
    rows = []
    for v in found.values():
        for name, c in v.get("cables", {}).items():
            rows.append((name, v["drives"], f"{c['length_mm']:g} mm", f"{c['tightest_bend_mm']:.0f} mm",
                         f"{min(c['if_too_short_mm'], c['if_too_long_mm']):.0f} mm"))
    head = ("Free piece", "Drives", "Length between the ties", "Tightest bend, radius",
            f"The same if it is {cables.OFF:g} mm too long or too short")
    return markdown(head, rows)


def wires_table() -> str:
    today = cables.cut_today()
    rows = []
    for ids, text, way, cut in cables.wires():
        has = today.get(int(ids.split(",")[0]))
        short = ", **too short**" if has is not None and has < cut else ""
        rows.append((ids, text, f"{way} mm", f"{cut} mm", f"{has} mm{short}"))
    return markdown(("Wires", "From, to", "Way along the leg", "Cut to", "In `electrical/wiring.yaml`"), rows)


def heat_table() -> str:
    """How well the mounts of the leg cool a drive. The numbers are kept in cad/rig/calc.py, next to the rig's own."""
    from cad.rig import calc                # here, because it takes some seconds and only this table needs it
    rows = [("Plate of the motor rig", name, f"{calc.heat_paths()[f'drive plate {name}, painted'] + calc.CASE:.2f}",
             "", "100 %", "") for name in DRIVES]
    for joint, by_drive in calc.LEG.items():
        for name, cools in by_drive.items():
            likely, worst = (f"{away + calc.CASE:.2f}" for away in cools)
            holds, least, _ = (f"{100 * share:.0f} %" for share in calc.on_the_leg(joint, name))
            rows.append((joint.capitalize(), name, likely, worst, holds, least))
    head = ("Mount", "Drive", "Watts for each degree above the room", "at worst", "Torque it holds, the rig = 100 %",
            "at worst")
    return markdown(head, rows)


def zero_table() -> str:
    head = "Pin", "Distance from the joint", "Off by, root of the sum of squares", "Off by, if all tolerances add up"
    return markdown(head, [(name, f"{r:.0f} mm", f"{likely:.2f}°", f"{worst:.2f}°")
                           for name, (r, likely, worst) in check.zero_error().items()])


def checked_table() -> str:
    """What the last full check said about each combination of drives."""
    data = check.last_run()["variants"]
    rows = []
    for name, v in data.items():
        one, two, gap, _ = v["gaps"][0]
        rows.append((name[0].upper() + name[1:], f"{len(v['problems'])} problems" if v["problems"] else "no problem",
                     f"{gap:.1f} mm, {one} to {two}"))
    return markdown(("Drives", "Result", "Smallest gap between parts that move against each other"), rows)


def gaps_table() -> str:
    """The smallest gaps that the last full check found, over all four combinations of drives."""
    found = check.last_run()["variants"]
    least: dict[tuple[str, str], tuple[float, str]] = {}
    for v in found.values():
        for one, two, gap, pose in v["gaps"]:
            pair = (one.split("/")[0], two.split("/")[0])           # without the name of a shape inside a part
            if pair not in least or gap < least[pair][0]:
                least[pair] = (gap, pose)
    rows = [(f"{one} to {two}", f"{gap:.1f} mm", pose)
            for (one, two), (gap, pose) in sorted(least.items(), key=lambda x: x[1][0])[:8]]
    names = [n for n in next(iter(found.values()))["distances"] if n != "lower leg to its line"]
    rows += [(n, f"{min(v['distances'][n] for v in found.values()):.1f} mm", "all poses") for n in names]
    reach = max(v["distances"]["lower leg to its line"] for v in found.values())
    note = ("Seen from the side, nothing on the lower leg and the foot is farther than "
            f"{reach:.1f} mm from the line knee to ankle. The\nsoftware counts on that when it keeps the front and the "
            "hind leg apart.")
    return markdown(("Between", "Smallest gap", "Where"), rows) + "\n\n" + note


# --- files ------------------------------------------------------------------------------------------------------------

def fill(text: str, name: str, content: str) -> str:
    """Replaces what stands between the two markers of this name."""
    start, end = f"<!-- made by cad/leg/build.py: {name} -->", f"<!-- end: {name} -->"
    before, rest = text.split(start)
    return f"{before}{start}\n\n{content}\n\n{end}{rest.split(end)[1]}"


def as_json(data: dict) -> str:
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def texts() -> dict[Path, str]:
    """The text files as they should be."""
    out = {HERE / "bill.json": as_json(bill() | {"option_x6": option()}), HERE / "masses.json": as_json(masses.data())}
    readme = HERE / "README.md"
    if readme.exists():
        page = readme.read_text()
        made, option_ = (made_table(chosen, folder) for folder, chosen in groups().items())
        for name, content in {
                "joints": joints_table(), "measure": measure_table(), "made parts": made, "x6 parts": option_,
                "x6 changes": option_table(), "checked": checked_table(), "gaps": gaps_table(),
                "strength": strength.table(), "grip": strength.grip_table(), "stops": strength.bumper_table(),
                "zero": zero_table(), "cables": cables_table(), "wires": wires_table(), "heat": heat_table(),
                "masses": "\n".join(masses.table())}.items():
            page = fill(page, name, content)
        out[readme] = page
    if GUIDE.exists():
        page = GUIDE.read_text()
        tables = {f"parts for step {number(s.key)}": lambda s=s: step_table(s.key) for s in STEPS}
        tables["bought parts"] = bought_table
        for name, content in tables.items():
            if f"<!-- made by cad/leg/build.py: {name} -->" in page:        # the guide shows only the tables it wants
                page = fill(page, name, content())
        out[GUIDE] = page
    return out


def files(only_check: bool) -> list[str]:
    """Writes the files, or with only_check says which are out of date."""
    stale = []
    for group, chosen in groups().items():
        stale += write(chosen, group, check=only_check, flat=FLAT, packed=True, small=SMALL)
    for path, text in texts().items():
        if path.exists() and path.read_text() == text:
            continue
        if only_check:
            stale.append(str(path.relative_to(ROOT)))
        else:
            path.write_text(text)
    return stale


def main() -> int:
    if "--check" in sys.argv[1:]:
        stale = files(True) + check.outdated() + stress.outdated()
        if stale:
            print("out of date, run python -m cad.leg.build:\n  " + "\n  ".join(stale))
            return 1
        print("leg: files are up to date")
        return 0
    old = check.outdated() + stress.outdated()
    if old:
        print("\n".join(old))
        print("leg: nothing written. Run python -m cad.leg.check and python -m cad.leg.stress first")
        return 1
    problems = check.failed() + strength.problems()
    if problems:
        print("\n".join(problems))
        print("leg: nothing written, because the leg has these problems")
        return 1
    files(False)
    print("leg: files are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
