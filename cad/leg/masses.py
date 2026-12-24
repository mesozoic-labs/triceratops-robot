"""Mass, center of mass and inertia of everything that moves together, next to what the training model assumes.

    python -m cad.leg.masses

Everything here is calculated from the model or taken from a data sheet. Nothing has been weighed.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cadquery as cq
import numpy as np

from cad.common.assembly import Assembly, Item
from cad.common.drives import Drive
from cad.common.part import Part

from . import layout as L
from .assembly import leg

GRAMS = {                                   # bought parts whose solid here is simpler than the real thing
    "6804-2RS": 18.0,                       # NSK gives 17 g for the open bearing, NTN 19 g for the shielded one
    "6804-2RS-MAX": 18.5,                   # several bicycle shops, for the Enduro bearing
    "ROD-END-M6-FEMALE-RIGHT": 26.0,        # shops say 20 to 27 g for the SKF one
    "ROD-END-M6-FEMALE-LEFT": 26.0,
}
STEEL, URETHANE = 7.85e-3, 1.2e-3           # g/mm³

# Which groups of the assembly make one body of the training model. That model counts crank and rod with the upper link.
BODIES = {"hip module": ("hip",), "yoke": ("yoke",), "upper link": ("thigh", "crank", "rod"),
          "lower link": ("shank", "springs"), "foot": ("foot",)}
# The joint of each body in the leg frame, mm
ORIGIN = {"hip module": (0.0, L.ROLL_Y, 0.0), "yoke": (0.0, L.ROLL_Y, 0.0), "upper link": (0.0, 0.0, 0.0),
          "lower link": (L.KNEE[0], 0.0, L.KNEE[1]), "foot": (L.ANKLE[0], 0.0, L.ANKLE[1])}

# The left hind leg of the training model `triceratops_horridus_robot.xml` in the repository mesozoic-labs (derived from
# build commit 2ef9868a): name, grams, middle in millimeters from the body's joint. Drives are marked with a star.
TRAINING = {
    "hip module": (("*roll drive", 360.0, (-72.0, 0.0, 0.0)), ("boom", 46.0, (-29.0, -45.0, 0.0)),
                   ("plate", 42.0, (-106.5, -21.0, 0.0))),
    "yoke": (("*pitch drive", 360.0, (0.0, 18.0, 0.0)), ("yoke", 24.224, (-15.15, -23.7, 0.0))),
    "upper link": (("strut", 86.488, (60.06, 46.0, -72.31)), ("*knee drive", 360.0, (57.505, 0.0, -69.233)),
                   ("drive crank", 39.890, (57.505, -41.75, -69.233)), ("rod", 29.978, (110.352, -41.75, -89.036)),
                   ("cover", 46.417, (60.06, 0.0, -72.31)), ("hub", 25.0, (0.0, 15.25, 0.0))),
    "lower link": (("axle", 6.914, (0.0, -0.375, 0.0)), ("strut", 76.117, (-60.06, 0.0, -69.69)),
                   ("output crank", 29.978, (0.0, -41.75, 0.0)), ("cover", 30.945, (-60.06, 0.0, -69.69))),
    "foot": (("hub", 20.755, (0.0, 0.0, -10.4)), ("sole", 69.191, (0.0, 0.0, -12.0))),
}


@dataclass
class Body:
    """Grams and millimeters, leg frame, all joints at zero. Inertia about the body's own center of mass, in kg·m²."""

    made: float = 0.0
    bought: float = 0.0
    drives: float = 0.0
    moment: np.ndarray = field(default_factory=lambda: np.zeros(3))
    about_origin: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))

    @property
    def structure(self) -> float:
        return self.made + self.bought

    @property
    def mass(self) -> float:
        return self.structure + self.drives

    @property
    def center(self) -> np.ndarray:
        return self.moment / self.mass

    @property
    def inertia(self) -> np.ndarray:
        return (self.about_origin - self.mass * _far(self.center)) * 1e-9

    def add(self, kind: str, grams: float, center, own: np.ndarray | float = 0.0) -> None:
        """own: inertia about the thing's own center, in g·mm²."""
        setattr(self, kind, getattr(self, kind) + grams)
        self.moment = self.moment + grams * np.array(center)
        self.about_origin = self.about_origin + grams * _far(np.array(center)) + own


def _far(r: np.ndarray) -> np.ndarray:
    return float(r @ r) * np.eye(3) - np.outer(r, r)


def grams(item: Item) -> tuple[str, float]:
    """Made, bought or drive, and its mass."""
    thing = item.thing
    if isinstance(thing, Part):
        return "made", 1000.0 * thing.mass_kg
    if isinstance(thing, Drive):
        return "drives", 1000.0 * thing.mass
    return "bought", GRAMS.get(thing.id, item.shape.Volume() * (URETHANE if thing.id.startswith("PU-") else STEEL))


def bodies(a: Assembly | None = None) -> dict[str, Body]:
    a = a or leg()
    out = {name: Body() for name in BODIES}
    of = {group: name for name, groups in BODIES.items() for group in groups}
    for item in a.items:
        kind, mass = grams(item)
        own = np.array(cq.Shape.matrixOfInertia(item.shape)) * mass / item.shape.Volume()
        out[of[item.group]].add(kind, mass, item.shape.Center().toTuple(), own)
    return out


def training() -> dict[str, Body]:
    """The same for the training model. Its inertias are not worked out here."""
    out = {}
    for name, things in TRAINING.items():
        out[name] = Body()
        for what, mass, at in things:
            out[name].add("drives" if what.startswith("*") else "made", mass, np.array(ORIGIN[name]) + np.array(at))
    return out


MOVING = ("yoke", "upper link", "lower link", "foot")                       # yoke to sole


def structure(found: dict[str, Body]) -> float:
    """Kilograms from the yoke to the sole, without drives."""
    return sum(found[name].structure for name in MOVING) / 1000.0


def table(a: Assembly | None = None) -> list[str]:
    """Markdown rows for the README."""
    ours, theirs = bodies(a), training()
    def at(b: Body) -> str:
        return ", ".join(str(round(v)) for v in b.center)          # round() knows no -0
    rows = ["| Moves together | Made parts, g | Bought parts, g | Drive, g | **All, g** | Center of mass x, y, z, mm | "
            "Training model, g | Its center of mass |", "| --- | ---: | ---: | ---: | ---: | --- | ---: | --- |"]
    for name, b in ours.items():
        t = theirs[name]
        rows.append(f"| {name.capitalize()} | {b.made:.0f} | {b.bought:.0f} | {b.drives:.0f} | **{b.mass:.0f}** | "
                    f"{at(b)} | {t.mass:.0f} | {at(t)} |")
    made, bought, drives, mass = (sum(getattr(b, key) for b in ours.values())
                                  for key in ("made", "bought", "drives", "mass"))
    rows.append(f"| **Whole leg** | {made:.0f} | {bought:.0f} | {drives:.0f} | **{mass:.0f}** | | "
                f"{sum(b.mass for b in theirs.values()):.0f} | |")
    return rows


def data(a: Assembly | None = None) -> dict:
    """What cad/leg/masses.json holds, for whoever updates the simulation."""
    out = {}
    for name, b in bodies(a).items():
        center = b.center - np.array(ORIGIN[name])
        out[name] = {"mass_kg": round(b.mass / 1000, 4), "without_drive_kg": round(b.structure / 1000, 4),
                     "center_from_joint_m": [round(float(v) / 1000, 5) for v in center],
                     "inertia_about_center_kg_m2": [[round(float(v), 7) for v in row] for row in b.inertia]}
    what = ("left hind leg, three X4, all joints at zero, x forward, y outboard, z up. Calculated from the model, "
            "nothing weighed. Without cables, grease and knee boot. Crank and rod count with the upper link.")
    joints = {name: [round(v / 1000, 6) for v in at] for name, at in ORIGIN.items()}
    return {"what": what, "joint_m": joints, "bodies": out}


def main() -> None:
    a = leg()
    print("\n".join(table(a)))
    print(f"structure from yoke to sole without drives: {structure(bodies(a)):.3f} kg, in the training model "
          f"{structure(training()):.3f} kg")


if __name__ == "__main__":
    main()
