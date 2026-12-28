# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Bought parts that appear in the models: screws, pins, bearings, rod ends, rods. The `id` is the key in parts/catalog.yaml."""

from __future__ import annotations

from dataclasses import dataclass

import cadquery as cq

from .part import Feature

# head diameter, head height, hex key (ISO 4762 socket head, ISO 10642 flat head, ISO 7380 button head)
SOCKET = {"M2.5": (4.5, 2.5, 2.0), "M3": (5.5, 3.0, 2.5), "M4": (7.0, 4.0, 3.0), "M5": (8.5, 5.0, 4.0),
          "M6": (10.0, 6.0, 5.0), "M8": (13.0, 8.0, 6.0), "M10": (16.0, 10.0, 8.0)}
FLAT = {"M3": (6.72, 1.86, 2.0), "M4": (8.96, 2.48, 2.5), "M5": (11.2, 3.1, 3.0), "M6": (13.44, 3.72, 4.0)}
NUT = {"M3": (5.5, 4.0), "M4": (7.0, 5.0), "M5": (8.0, 5.0), "M6": (10.0, 6.0), "M8": (13.0, 8.0), "M10": (17.0, 10.0)}
WASHER = {"M3": (7.0, 0.5), "M4": (9.0, 0.8), "M5": (10.0, 1.0), "M6": (12.0, 1.6), "M8": (16.0, 1.6), "M10": (20.0, 2.0)}
# Deep-groove ball bearings, sealed: bore, outside, width (mm), dynamic and static load (N). Typical catalogue values.
BEARINGS = {"6800": (10, 19, 5, 1720, 840), "6801": (12, 21, 5, 1920, 1040), "6802": (15, 24, 5, 2070, 1260),
            "6803": (17, 26, 5, 2190, 1470), "6804": (20, 32, 7, 4000, 2470), "6900": (10, 22, 6, 2700, 1270),
            "6901": (12, 24, 6, 2890, 1460), "6902": (15, 28, 7, 4350, 2260), "6000": (10, 26, 8, 4550, 1970),
            "6001": (12, 28, 8, 5100, 2370), "6002": (15, 32, 9, 5600, 2830), "608": (8, 22, 7, 3300, 1370),
            "625": (5, 16, 5, 1730, 670), "688": (8, 16, 5, 1250, 590), "6005": (25, 47, 12, 10100, 5850)}


@dataclass(frozen=True)
class Bought:
    """A bought part with a simple shape, in its own frame."""

    id: str
    text: str
    shape: cq.Workplane
    holes: tuple[Feature, ...] = ()     # threads that a screw may end in: a slot nut, a load cell, an insulator

    def solid(self) -> cq.Workplane:
        return self.shape


@dataclass(frozen=True)
class Screw:
    """Head above z = 0 and shank below it: z = 0 is the face under the head (for flat heads, the surface)."""

    size: str
    length: float
    head: str = "socket"            # socket | flat
    grade: str = "12.9"

    @property
    def d(self) -> float:
        return float(self.size[1:])

    @property
    def id(self) -> str:
        standard = {"socket": "ISO4762", "flat": "ISO10642"}[self.head]
        grade = "10.9" if self.head == "flat" and self.grade == "12.9" else self.grade
        return f"{standard}-{self.size}x{self.length:g}-{grade}"

    @property
    def key(self) -> float:
        return (SOCKET if self.head == "socket" else FLAT)[self.size][2]

    def solid(self) -> cq.Workplane:
        shank = cq.Workplane("XY").circle(self.d / 2).extrude(-self.length)
        if self.head == "socket":
            d, h, key = SOCKET[self.size]
            head = cq.Workplane("XY").circle(d / 2).extrude(h)
            socket = cq.Workplane("XY").workplane(offset=h).polygon(6, key / 0.8660254).extrude(-h / 2)
            return shank.union(head).cut(socket)
        d, h, key = FLAT[self.size]
        cone = cq.Workplane(obj=cq.Solid.makeCone(d / 2, self.d / 2, h, cq.Vector(0, 0, 0), cq.Vector(0, 0, -1)))
        return shank.union(cone).cut(cq.Workplane("XY").polygon(6, key / 0.8660254).extrude(-h / 2))


def pin(d: float, length: float) -> Bought:
    """Hardened dowel pin, ISO 8734, m6. Centred on the origin, along z."""
    return Bought(f"ISO8734-{d:g}x{length:g}", f"Dowel pin {d:g} m6 × {length:g}, hardened",
                  cq.Workplane("XY").circle(d / 2).extrude(length / 2, both=True))


def nut(size: str) -> Bought:
    """Prevailing-torque nut, ISO 7040 / DIN 985. Sits on z = 0, upwards."""
    across, height = NUT[size]
    shape = cq.Workplane("XY").polygon(6, across / 0.8660254).circle(float(size[1:]) / 2).extrude(height)
    return Bought(f"DIN985-{size}-8", f"Locknut {size}, class 8", shape)


def washer(size: str) -> Bought:
    d, h = WASHER[size]
    shape = cq.Workplane("XY").circle(d / 2).circle(float(size[1:]) / 2 + 0.2).extrude(h)
    return Bought(f"ISO7089-{size}-200HV", f"Washer {size}, 200 HV", shape)


def bearing(name: str) -> Bought:
    """Centred on the origin, axis along z."""
    bore, outside, width, _, _ = BEARINGS[name]
    shape = cq.Workplane("XY").circle(outside / 2).circle(bore / 2).extrude(width / 2, both=True)
    return Bought(f"{name}-2RS", f"Ball bearing {name}-2RS, {bore} × {outside} × {width}", shape)
