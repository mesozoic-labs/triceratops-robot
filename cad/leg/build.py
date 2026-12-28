# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Makes every file that belongs to the hind leg from the model.

    python -m cad.leg.build             run the checks, then write what has changed
    python -m cad.leg.build --check     only say which files are out of date; writes nothing

It writes machine/leg/ and print/leg/ (what workshops and a print service get), in both of them the folders `right` (the
mirror images that a right leg needs) and `x6-option` (the parts that differ when an X6 drives the knee), the folder
print/leg/sole-mold (two halves in which anybody can cast the sole), cad/leg/bill.json (what to make and to buy for one
leg), cad/leg/masses.json (for whoever updates the simulation), cad/leg/ASSEMBLY.md (the steps with their pictures) and
the tables in cad/leg/README.md and in docs/guide/11-build-the-leg.md. Text between two marker comments is written by
this program: change the model, not the text. The checks, the stress calculation and the cooling keep their results in
check.json, stress.json and heat.json. The pictures have their own command, cad.leg.pictures.
"""

from __future__ import annotations

import json
import math
import sys
from collections.abc import Iterable
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np

from cad.common.clearance import mesh
from cad.common.drives import DRIVES, Drive
from cad.common.export import slug, write
from cad.common.part import Part
from robot.definition import ROOT

from . import cables, check, masses, prices, strength, stress
from . import layout as L
from . import model as M
from .assembly import bill, leg, needed
from .steps import ALWAYS, STEPS, TOOLS, number
from .strength import markdown, wrapped

HERE = Path(__file__).parent
GUIDE = ROOT / "docs/guide/11-build-the-leg.md"
STEP_PICTURES = "../../docs/guide/images/leg/"
HOW = {"mill": "milled", "turn": "turned", "print": "printed", "cast": "cast", "scissors": "cut with scissors"}


def numbers(*which: int) -> frozenset[str]:
    """Part numbers, each also as the mirror image for the right leg."""
    return frozenset(f"TR-L-{n}{side}" for n in which for side in ("", "R"))


X6_ONLY = numbers(305, 402, 706)
# parts that are one outline all the way through, or nearly: the DXF gives a workshop the outline to price
FLAT = numbers(102, 103, 201, 202, 203, 205, 210, 301, 302, 305, 502, 703)
SMALL = numbers(*range(100, 800))           # all parts: pockets and engraved words come with thousands of small faces


@lru_cache
def parts() -> tuple[Part, ...]:
    """Every part to make, as the workshop gets it: the front guard with its engraved words."""
    guard = M.front_guard()
    return tuple(guard if p.number == guard.number else p for p in check.made_parts())


@lru_cache
def groups() -> dict[str, list[Part]]:
    """The folders below machine/ and print/, and what belongs into them."""
    out = {"leg": [p for p in parts() if p.number not in X6_ONLY],
           "leg/x6-option": [p for p in parts() if p.number in X6_ONLY]}
    return out | {f"{folder}/right": [M.for_right_leg(p) for p in chosen if not both_legs(p)]
                  for folder, chosen in out.items()} | {"leg/sole-mold": list(M.sole_mold())}


# --- the other leg ----------------------------------------------------------------------------------------------------

@lru_cache
def both_legs(part: Part) -> bool:
    """True if the mirror image of this part is the same part, turned over or round: then it also fits the right leg.
    An engraved number does not count."""
    solid = cq.Compound.makeCompound((getattr(part, "plain", None) or part.solid).vals())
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
    return all(2 * p.volume() / p.surface_area() < 0.1 for p in left)      # the edges of the mesh are thinner than that


# --- tables -----------------------------------------------------------------------------------------------------------

def paper(part: Part, folder: str) -> str:
    """The drawing of a part, or for a printed part its 3D view, as a link from this folder."""
    base, kind = ("print", "stl") if part.process == "print" else ("machine", "pdf")
    return f"[{part.number}](../../{base}/{folder}/{slug(part)}.{kind})"


def made_table(folder: str) -> str:
    """The parts of a folder, and what the right leg takes in their place."""
    count = bill()["made"]
    right = {p.number: paper(p, f"{folder}/right") for p in groups().get(f"{folder}/right", ())}
    rows = [(paper(p, folder), p.name, count.get(p.number, 1), f"{p.material}, {HOW[p.process]}", p.stock,
             f"{1000 * p.mass_kg:.0f} g", right.get(p.number + "R", "the same")) for p in groups()[folder]]
    return markdown(("Number", "Part", "Quantity", "Material", "Stock", "Mass each", "Right leg"), rows)


def step_table(key: str) -> str:
    """What a step of the guide needs."""
    rows = []
    for line in needed(key):
        torque = "" if line.torque is None else "see text" if line.torque == 0 else f"{line.torque:g} N·m"
        head = f", head{'s' if line.quantity > 1 else ''} on {line.where}" if line.where else ""
        locker = "" if line.torque is None else "yes" if line.locker else "no"
        rows.append((line.quantity, f"`{line.id}`", line.text + head, torque, locker))
    return markdown(("Quantity", "Part", "What it is", "Tighten to", "Threadlocker"), rows)


def bought_table() -> str:
    rows = []
    for key, b in bill()["bought"].items():
        steps = ", ".join(str(number(place.rsplit(" ", 1)[0])) for place in b["where"].split(", "))
        rows.append((b["quantity"], f"`{key}`", b["text"], steps))
    return markdown(("Quantity", "Part", "What it is", "Used in step"), rows)


@lru_cache
def option() -> dict[str, dict[str, int]]:
    """What changes in the bill when the knee takes an X6 instead of an X4."""
    def numbers(a=None) -> tuple[dict[str, int], dict[str, int]]:
        found = bill(a)
        return found["made"], {key: line["quantity"] for key, line in found["bought"].items()}
    return {what: {key: new.get(key, 0) - old.get(key, 0) for key in sorted(old | new)
                   if new.get(key, 0) != old.get(key, 0)}
            for what, old, new in zip(("made", "bought"), numbers(), numbers(leg("X4", "X6")))}


def option_table() -> str:
    changed = [*option()["made"].items(), *option()["bought"].items()]
    less, more = ([f"{abs(n)} × `{key}`" for key, n in changed if (n > 0) == plus] for plus in (False, True))
    long = max(len(less), len(more))
    return markdown(("Leave out", "Take instead"),
                    list(zip(*(column + [""] * (long - len(column)) for column in (less, more)))))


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
    """How well the mounts of the leg cool a drive."""
    from cad.rig import calc, leg_heat      # here, because they take some seconds and only this table needs them
    rows = [("Plate of the motor rig", name, f"{calc.heat_paths()[f'drive plate {name}, painted'] + calc.CASE:.2f}",
             "", "100 %", "") for name in DRIVES]
    for joint, by_drive in leg_heat.stored().items():
        for name, cools in by_drive.items():
            likely, worst = (f"{away + calc.CASE:.2f}" for away in cools)
            holds, least = (f"{100 * share:.0f} %" for share in leg_heat.holds(name, cools))
            rows.append((joint.capitalize(), name, likely, worst, holds, least))
    head = ("Mount", "Drive", "Watts for each degree above the room", "at worst", "Torque it holds, the rig = 100 %",
            "at worst")
    return markdown(head, rows)


def zero_table() -> str:
    head = "Pin", "Distance from the joint", "Off by, root of the sum of squares", "Off by, if all tolerances add up"
    return markdown(head, [(name, f"{r:.0f} mm", f"{likely:.2f}°", f"{worst:.2f}°")
                           for name, (r, likely, worst) in check.zero_error().items()])


def checked_table() -> str:
    """What the last full check said about the leg with either drive at the knee."""
    data = check.last_run()["variants"]
    rows = []
    for name, v in data.items():
        one, two, gap, _ = v["gaps"][0]
        rows.append((name[0].upper() + name[1:], f"{len(v['problems'])} problems" if v["problems"] else "no problem",
                     f"{gap:.1f} mm, {one} to {two}"))
    return markdown(("Drives", "Result", "Smallest gap between parts that move against each other"), rows)


def gaps_table() -> str:
    """The smallest gaps that the last full check found, over both legs: X4 or X6 at the knee."""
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
    note = wrapped(f"Seen from the side, nothing on the lower leg and the foot is farther than {reach:.1f} mm from the "
                   "line knee to ankle. The software counts on that when it keeps the front and the hind leg apart.")
    return markdown(("Between", "Smallest gap", "Where"), rows) + "\n\n" + note


def price_table() -> str:
    chosen = groups()["leg"]
    return prices.table(chosen, bill(), frozenset(p.number for p in chosen if not both_legs(p)))


# The heavier leg that this one has replaced in December 2026, worked out with the same programs
BEFORE = {"yoke to sole": 1423.0, "hip module": 345.0, "leg": 2848.0, "made": 1726.0, "numbers": 35, "screws": 118,
          "hind knee": 0.492, "hip pitch": 0.565, "roll": 0.431}


def lighter_table() -> str:
    """This leg next to the heavier one."""
    from cad.rig import calc, leg_heat
    a, found = leg(), bill()
    body, cools = masses.bodies(a), leg_heat.stored()
    made = prices.sums(groups()["leg"], found)["Made parts together"][1]
    screws = sum(line["quantity"] for name, line in found["bought"].items()
                 if name.startswith(("ISO4762-", "ISO10642-", "ISO4029-")))         # the last is the set screw
    def grams(v: float) -> str:
        return f"{v:,.0f} g"
    def percent(new: float, old: float) -> str:
        change = round(100 * (new / old - 1))
        return f"{change:+d} %" if change else "0 %"
    rows = [(what, form(BEFORE[key]), form(new), percent(new, BEFORE[key])) for what, key, new, form in (
        ("From the yoke to the sole, without drives", "yoke to sole", 1000 * masses.structure(body), grams),
        ("Hip module, without its drive", "hip module", body["hip module"].structure, grams),
        ("Whole leg with three X4", "leg", sum(b.mass for b in body.values()), grams),
        ("Parts to make, different ones", "numbers", len(found["made"]), str),
        ("Screws", "screws", screws, str),
        ("Made parts of the first leg, likely price, estimated", "made", made, lambda v: f"${v:,.0f}"),
        *((f"Cooling of the {name} drive, watts for each degree above the room", joint,
           cools[joint]["X4"][0] + calc.CASE, lambda v: f"{v:.2f}")
          for name, joint in (("knee", "hind knee"), ("pitch", "hip pitch"), ("roll", "roll"))))]
    return markdown(("", "Before", "Now", "Change"), rows)


# The same drive with another bearing at its output, from the maker's shop page of 24 December 2026
CROSSED = {"sku": "RMD-X4-P36-36-E", "price": 321, "radial": 1500.0, "turns_at": 1.14}


def risk_text() -> str:
    """The rows of the strength table that no change of the leg can mend."""
    rows = {r.place.part: r.factors["stumble"] for r in strength.rows()
            if r.place.part in ("Knee drive", "Pitch drive") and "stumble" in r.factors}
    knee, pitch = rows["Knee drive"], rows["Pitch drive"]
    may, more = strength.RADIAL["X4"], CROSSED["radial"] / strength.RADIAL["X4"]
    return wrapped(
        "**Open risk: the bearings inside the drives.** When the robot stumbles, the bearing at the output of the knee "
        f"drive gets {may / knee:,.0f} N from the side and the one of the hip pitch drive {may / pitch:,.0f} N "
        f"(calculated from simulated stumbles). The maker allows {may:,.0f} N: the factors are {knee:.2f} and "
        f"{pitch:.2f}, and they should be 1 or more. Nothing in the leg can change that, and nobody publishes what "
        "such a bearing stands once in a while. **The first leg on the stand shows it.** Order the drives of the "
        "other legs after that.") + "\n\n" + wrapped(
        f"The maker sells the same drive with a crossed roller bearing, {CROSSED['sku']}, for ${CROSSED['price']} "
        f"instead of $269 (its shop page of 24 December 2026). It allows {CROSSED['radial']:,.0f} N, so the factors "
        f"would be {knee * more:.2f} and {pitch * more:.2f}. But it turns harder when something pushes from outside, "
        f"{CROSSED['turns_at']:g} instead of 0.2 N·m, and whether it fits the same holes is not known. The leg is not "
        "drawn for it.") + "\n\n" + heaviest_text(knee, pitch)


def heaviest_text(knee: float, pitch: float) -> str:
    """How heavy the robot may get. knee, pitch: factors of the drives' own bearings in a stumble."""
    planned, heavy = strength.MASS, strength.HEAVIEST
    kg, row, case = strength.too_heavy()[0]
    part = row.place.part.split(", ")[0]
    first = f"the bearing inside the {part.lower()}" if part.endswith(" drive") else f"{part} ({row.place.what})"
    return wrapped(
        f"**Made for a robot of up to {heavy:g} kg.** With the electric parts chosen so far the robot comes to about "
        "20 kg (calculated): [how heavy it may be](../../hardware/triceratops_build/LOADS_AND_WEIGHT.md). The loads "
        f"were simulated with {planned:g} kg. For {heavy:g} kg a stumble is counted "
        f"{100 * (heavy / planned - 1):.0f} % harder, and everything else in the leg still keeps "
        f"the factor it needs (calculated). The two bearings above get worse: {knee * planned / heavy:.2f} and "
        f"{pitch * planned / heavy:.2f}. The 10 % are an average: single stumbles of a robot of 20.3 kg hit its hips "
        "up to 1.3 times as hard (simulated). Then small spots yield, in the foot and beside pins, dowels and stop "
        "blocks, and nothing breaks (calculated). In a robot that is heavier still, two things give way first. "
        f"From {kg:.1f} kg on, {first} misses its factor {CASE_WORDS[case]} (calculated). And in a fall on the side "
        "the bumper round the knee drive is used up, so that metal hits the floor (simulated).")


CASE_WORDS = {"peak": "at the highest torque of the drives", "stumble": "in a stumble", "foot": "when the foot lands",
              "hard stop": "when the power fails and the leg drops onto its stops", "reversed": "on a long walk"}


def limit_text() -> str:
    return wrapped(
        "**An X6 is stronger than this leg.** It can give 60 N·m for a moment. The leg is made for "
        f"{strength.STRONG:g} N·m at hip pitch and knee. In [`robot.yaml`](../../robot/robot.yaml) the `torque_limit` "
        "of these joints must not be higher. A test compares them.")


# --- the page with the steps ------------------------------------------------------------------------------------------

def page_of_steps() -> str:
    """cad/leg/ASSEMBLY.md, all of it."""
    def here(text: str) -> str:             # the links in steps.py start in docs/guide
        return text.replace("](12-", "](../../docs/guide/12-")
    def listed(lines: Iterable[str], mark: str) -> str:
        return "\n".join(wrapped(here(line), f"{mark} ") for line in lines)
    out = ["# How the leg goes together",
           wrapped("The order of assembly of the left hind leg, with the parts of each step. `python -m cad.leg.build` "
                   "writes this page from [steps.py](steps.py): change it there. **Nobody has built a leg yet.**"),
           wrapped("Buy and measure first: [README.md](README.md#before-you-order-measure-the-drives) says how. A "
                   "right leg goes together as in a mirror, with the parts that have an R behind their number."),
           "What is new in a picture is blue. Pictures and torques come from the model. No torque has been tried.",
           wrapped("**Tools:** " + "; ".join(TOOLS) + "."), "**For every step:**", listed(ALWAYS, "-")]
    for s in STEPS:
        n = number(s.key)
        box = ["> [!WARNING]\n" + wrapped(s.careful, "> ")] if s.careful else []
        out += [f"## Step {n}: {s.title}", f"![{s.title}]({STEP_PICTURES}step-{n:02d}.png)", step_table(s.key), *box,
                listed(s.do, "1."), "**Check before you go on:**", listed(s.check, "-")]
    return "\n\n".join(out) + "\n"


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
        for name, content in {
                "risk": risk_text(), "lighter": lighter_table(), "joints": joints_table(), "measure": measure_table(),
                "made parts": made_table("leg"), "mold": made_table("leg/sole-mold"),
                "x6 parts": made_table("leg/x6-option"), "x6 changes": option_table(), "x6 limit": limit_text(),
                "prices": price_table(), "bought prices": prices.bought_table(bill()),
                "checked": checked_table(), "gaps": gaps_table(), "strength": strength.table(),
                "grip": strength.grip_table(), "stops": strength.bumper_table(), "zero": zero_table(),
                "cables": cables_table(), "wires": wires_table(), "heat": heat_table(),
                "masses": "\n".join(masses.table())}.items():
            page = fill(page, name, content)
        out[readme] = page
    out[HERE / "ASSEMBLY.md"] = page_of_steps()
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


def old_results() -> list[str]:
    """Stored results that belong to another state of the leg."""
    from cad.rig import leg_heat
    return check.outdated() + stress.outdated() + leg_heat.outdated()


def main() -> int:
    if "--check" in sys.argv[1:]:
        stale = files(True) + old_results()
        if stale:
            print("out of date, run python -m cad.leg.build:\n  " + "\n  ".join(stale))
            return 1
        print("leg: files are up to date")
        return 0
    old = old_results()
    if old:
        print("\n".join(old))
        print("leg: nothing written. Run python -m cad.leg.check, python -m cad.leg.stress or python -m "
              "cad.rig.leg_heat first")
        return 1
    problems = check.failed() + strength.problems() + prices.problems(bill()["bought"])
    if problems:
        print("\n".join(problems))
        print("leg: nothing written, because the leg has these problems")
        return 1
    files(False)
    print("leg: files are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
