# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The rig's pictures of its box: where everything sits, the holes in the walls, the wires of each step, the cables."""

from __future__ import annotations

from electrical.netlist import split
from electrical.pictures.box import GROUND, BoxPicture, Frame
from electrical.pictures.cables import pin_to_pin
from electrical.pictures.layout import measure
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg, text_width
from electrical.rig.net import SETUP, Rig

WALL = 170                          # mm of wall in front of the mounting plate that the drawing shows
RAIL_TEXT = ((74, 58), (276, 96), (10, 233))        # where the length of each rail stands in the layout, mm
# The voltmeter's wires go along the left wall to the hinge of the door: how high above the plate, how far left, how low
TO_DOOR = {702: (-10, -10, 371), 703: (-6.5, -6, 367)}
BLUE = "#2f5f9b"


class RigBox(BoxPicture):
    """The rig's box: one plate, START in the upper wall, the voltmeter in the door, which is drawn below the plate."""

    def enlarge(self, scale: float) -> RigBox:
        """In this scale, in px per mm, and never narrower than its title."""
        self.scale = scale
        missing = (text_width(self.title, 15, True) + 20) / scale - (self.x1 - self.x0)
        if missing > 0:
            self.x0, self.x1 = self.x0 - missing / 2, self.x1 + missing / 2
        return self

    def _route(self) -> dict[int, list[tuple[float, float]]]:
        ways = super()._route()
        for x in self.wires:                            # the bent legs of a resistor that lies across two terminals
            if any(self.w.bridge(split(e)[0]) for e in (x.start, x.end)):
                p, q = ways[x.id][0], ways[x.id][-1]
                a, b = (p, q) if self.w.bridge(split(x.end)[0]) else (q, p)
                ways[x.id] = [a, (a[0], b[1]), b]
            if x.id in TO_DOOR:
                p, q = ways[x.id][0], ways[x.id][-1]
                above, left, low = TO_DOOR[x.id]
                ways[x.id] = [p, (p[0], above), (left, above), (left, low), (q[0], low), q]
        return ways

    def ground(self, s: Svg) -> None:
        self.labels: list[tuple[float, float, str, str]] = []
        width, height = self.w.data["plate"]
        self._area(s, 0, 0, width, height, GROUND["plate"], "mounting plate")
        for x, y, long in self.w.data["rails"]:
            a, b = self.xy(x, y - 17.5), self.xy(x + long, y + 17.5)
            s.rect(*a, b[0] - a[0], b[1] - a[1], "#e9ecef", "#d3d8dd", 1)
        self._area(s, 6, -62, 120, 42, GROUND["wall"], "in the upper wall")
        self._area(s, 6, 362, 230, 46, GROUND["wall"], "in the door", right=True)

    def device(self, s: Svg, d: str) -> None:
        """A resistor carries its name inside if there is room, so that names never lie on wires."""
        x, y, w, h = self.devices[d]
        (left, top), (right, bottom) = self.xy(x, y), self.xy(x + w, y + h)
        wide, tall = right - left, bottom - top
        size = min(10.0, min(wide, tall) - 1.5)
        if self.w.devices[d]["place"] != "inline" or size < 7 or max(wide, tall) < text_width(d, size, True) + 3:
            super().device(s, d)
            return
        s.rect(left, top, wide, tall, "#ecd3b8", INK, 1, 3)
        s.text((left + right) / 2, (top + bottom) / 2, d, size, INK, "middle", True, -90 if tall > wide else 0)

    def _name(self, s: Svg, d: str, name: str, frame: Frame, taken: list[Frame], used: bool) -> None:
        """No name on a device that only shows a corner."""
        if used or (frame[0] >= 0 and frame[2] <= s.width and frame[1] >= self.head and frame[3] <= s.height):
            super()._name(s, d, name, frame, taken, used)


def step(w: Rig, number: str) -> str:
    """The wires of one working step: on the plate, or core by core for the cables."""
    one = next(s for s in w.data["steps"] if s["id"] == number)
    wires, title = [w.wires[i] for i in one["wires"]], f"Step {number}: {one['title']}"
    if one["view"] != "plate":
        return pin_to_pin(w, title, wires)
    picture = RigBox(w, SETUP, wires, title)
    return picture.enlarge(picture.scale).draw()


def whole(w: Rig, view: str, title: str) -> str:
    """All wires of all the steps with this view in one picture."""
    ids = [i for s in w.data["steps"] if s["view"] == view for i in s["wires"]]
    picture = RigBox(w, SETUP, [w.wires[i] for i in ids], title)
    return picture.enlarge(1500 / (picture.x1 - picture.x0)).draw()


def layout(w: Rig, title: str) -> str:
    """The mounting plate with everything on it."""
    show = [d for d, v in w.devices.items() if v["place"] in ("plate", "top", "door")]
    picture = RigBox(w, SETUP, [], title, margin=26, show=show)
    width, height = w.data["plate"]
    picture.x0, picture.y0, picture.x1, picture.y1 = -8, -70, width + 32, height + 84
    picture.scale = 1000 / (picture.x1 - picture.x0)
    picture.quiet = True
    s = picture.start()
    for x, y, long in w.data["rails"]:
        s.line([picture.xy(x, y), picture.xy(x + long, y)], "#4b7bb5", 1, dash="8 4")
    for d in show:
        picture.device(s, d)
    for (x, y, long), spot in zip(w.data["rails"], RAIL_TEXT):
        s.text(*picture.xy(*spot), f"rail {long} mm, left end at {x} mm, middle at {y} mm", 10, BLUE, halo=True)
    (x0, y0), (x1, y1) = picture.xy(0, 0), picture.xy(width, height)
    measure(s, (x0, y1 + 152), (x1, y1 + 152), f"{width}")
    measure(s, (x1 + 34, y0), (x1 + 34, y1), f"{height}")
    return picture.finish(s)


def holes(w: Rig, title: str) -> str:
    """The walls and the open door folded flat around the mounting plate, seen from inside."""
    width, height = w.data["plate"]
    gap, scale, high = 26, 1.12, 160
    side, above, head = WALL + gap, high + gap, 56
    s = Svg((2 * side + width) * scale + 12, (above + 2 * height + gap) * scale + head + 30, title)
    s.text(8, 18, title, 15, bold=True)

    def at(x: float, y: float) -> tuple[float, float]:
        return 6 + (x + side) * scale, head + (y + above) * scale

    a, b = at(0, 0), at(width, height)
    s.rect(*a, b[0] - a[0], b[1] - a[1], GROUND["plate"], FAINT, 1, 3)
    for d, v in w.devices.items():                      # the devices, faint, to find one's way
        if v["place"] == "plate":
            x, y, dx, dy = w.box(d)
            s.rect(*at(x, y), dx * scale, dy * scale, PAPER, "#d5dade", 1, 2)
            if dx > 20:
                s.text(*at(x + dx / 2, y + dy / 2), d, 9, "#8b939c", "middle")
    s.text(*at(width / 2, height + 12), "mounting plate. Below it the door, opened downward", 11, SOFT, "middle")
    faces = {"left wall": (-side, 0, WALL, height), "right wall": (width + gap, 0, WALL, height),
             "upper wall": (0, -above, width, high), "door": (0, height + gap, width, height)}
    for name, (x, y, dx, dy) in faces.items():
        s.rect(*at(x, y), dx * scale, dy * scale, GROUND["wall"], INK, 1.2, 3)
        s.text(*at(x + dx / 2, y + (dy + 12 if name != "upper wall" else -9)), name, 11, INK, "middle", True)
    for hole in w.data["holes"]:
        first, deep = hole["at"]
        x, y = {"left": (-gap - deep, first), "right": (width + gap + deep, first), "top": (first, -gap - deep),
                "door": (first, gap + 2 * height - deep)}[hole["wall"]]     # hinged below: its upper edge is far away
        r = max(hole["size"] / 2 * scale, 2.6)
        (px, py) = at(x, y)
        s.circle(px, py, r, PAPER, INK, 1.5)
        s.line([(px - 4, py), (px + 4, py)], INK, 0.8)
        s.line([(px, py - 4), (px, py + 4)], INK, 0.8)
        what = hole["text"].split(", ")[-1]
        if hole["wall"] in ("top", "door"):
            s.text(px + r + 7, py, hole["letter"], 13, INK, "start", True)
            s.text(px + r + 21, py, what, 10, SOFT, "start")
        elif sum(o["wall"] == hole["wall"] and o["at"][0] == first for o in w.data["holes"]) > 1:
            s.text(px, py + r + 11, hole["letter"], 13, INK, "middle", True)        # a row: the text stands upright
            s.text(px, py + r + 22, what, 10, SOFT, "end", angle=-90)
        else:
            way, anchor = (-1, "end") if hole["wall"] == "left" else (1, "start")
            s.text(px + way * (r + 7), py, hole["letter"], 13, INK, anchor, True)
            s.text(px + way * (r + 21), py, what, 10, SOFT, anchor)
    return s.render()
