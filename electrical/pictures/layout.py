# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures of the box itself: where every device sits, the holes in the walls, and the aluminium plate TR-E-103."""

from __future__ import annotations

from electrical.netlist import Wiring, at_home, split, stays
from electrical.pictures.box import GROUND, BoxPicture, wrap
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg, text_width

DEEP = 170                          # mm of wall in front of the mounting plate that the drawing shows
GAP = 26                            # mm between the walls that are folded flat
RAIL_TEXT = ((6, 114), (270, 105), (6, 238))        # where the length of each rail stands in the layout, mm
LETTERS = 12                        # px in a picture 1000 px wide: still readable when a page shows it 700 px wide
BLUE = "#2f5f9b"


def box_layout(w: Wiring, title: str) -> str:
    """The mounting plate with all devices and the rails, the upper wall above it, the open door below it."""
    inside = [d for d in w.devices if w.devices[d]["place"] in ("plate", "power_plate")]
    walls = [d for d in w.devices if w.devices[d]["place"] in ("top", "door")]
    picture = BoxPicture(w, "leg", [], title, margin=26, show=inside + walls, least=LETTERS)
    width, height = w.data["plate"]
    picture.x0, picture.y0, picture.x1, picture.y1 = -8, -70, width + 32, height + 84
    picture.scale = 1000 / (picture.x1 - picture.x0)
    picture.quiet = True
    s = picture.start()
    for x, y, long in w.data["rails"]:
        s.line([picture.xy(x, y), picture.xy(x + long, y)], "#4b7bb5", 1, dash="8 4")
    for d in inside + walls:
        picture.device(s, d)
    for (x, y, long), spot in zip(w.data["rails"], RAIL_TEXT):
        s.text(*picture.xy(*spot), f"rail {long} mm, left end at {x} mm, middle at {y} mm", 11.5, BLUE, halo=True)
    (x0, y0), (x1, y1) = picture.xy(0, 0), picture.xy(width, height)
    measure(s, (x0, y1 + 152), (x1, y1 + 152), f"{width}")
    measure(s, (x1 + 34, y0), (x1 + 34, y1), f"{height}")
    return picture.finish(s)


def kept(w: Wiring, title: str) -> str:
    """What is left in the box of the motor rig: the parts that stay at their places, and the wires between them."""
    here = [d for d, v in w.devices.items() if at_home(w, d) and v["place"] != "outside"]
    wires = [w.wires[i] for i in sorted(stays(w))
             if all(split(end)[0] in here for end in (w.wires[i].start, w.wires[i].end))]
    return BoxPicture(w, "leg", wires, title, show=here, untwist=True, only=here, least=LETTERS).draw()


def box_holes(w: Wiring, title: str) -> str:
    """The walls and the open door folded flat around the mounting plate, seen from inside. The new holes are blue."""
    width, height = w.data["plate"]
    wide = w.data["box"][0]                             # the lower wall is measured from the outer left wall
    scale, high, before = 1.12, 160, (wide - width) / 2
    side, above, head = DEEP + GAP, high + GAP, 72
    down = height + 2 * GAP + DEEP                      # upper edge of the open door in the drawing
    s = Svg((2 * side + width) * scale + 12, (above + down + height) * scale + head + 30, title)
    s.text(8, 18, title, 15, bold=True)
    s.text(8, 36, "Black: drilled already for the motor rig. Blue: new for the leg. The table says what each hole is "
                  "for.", 11, SOFT)

    def at(x: float, y: float) -> tuple[float, float]:
        return 6 + (x + side) * scale, head + (y + above) * scale

    a, b = at(0, 0), at(width, height)
    s.rect(*a, b[0] - a[0], b[1] - a[1], GROUND["plate"], FAINT, 1, 3)
    for d, v in w.devices.items():                      # the devices, faint, to find one's way
        if v["place"] == "plate":
            x, y, dx, dy = w.box(d)
            s.rect(*at(x, y), dx * scale, dy * scale, PAPER, "#d5dade", 1, 2)
            if dx > 20:
                s.text(*at(x + dx / 2, y + dy / 2), d, 11, "#8b939c", "middle")
    x, y, dx, dy = w.data["power_plate"]
    s.rect(*at(x, y), dx * scale, dy * scale, GROUND["power_plate"], "#d5dade", 1, 2)
    s.text(*at(x + dx / 2, y + dy / 2), "TR-E-103", 11, SOFT, "middle")
    s.text(*at(width / 2, height + 12), "mounting plate", 11, SOFT, "middle")
    faces = {"left wall": (-side, 0, DEEP, height), "right wall": (width + GAP, 0, DEEP, height),
             "upper wall": (0, -above, width, high), "lower wall": (-before, height + GAP, wide, DEEP),
             "door, opened downward": (0, down, width, height)}
    for name, (x, y, dx, dy) in faces.items():
        s.rect(*at(x, y), dx * scale, dy * scale, GROUND["wall"], INK, 1.2, 3)
        s.text(*at(x + dx / 2, y + (dy + 12 if name != "upper wall" else -9)), name, 11, INK, "middle", True)
    for hole in w.data["holes"]:
        first, deep = hole["at"]
        far = down - GAP - deep                         # the lower wall is measured from the door, its lower edge here
        x, y = {"left": (-GAP - deep, first), "right": (width + GAP + deep, first), "top": (first, -GAP - deep),
                "bottom": (first - before, far), "door": (first, down + height - deep)}[hole["wall"]]
        half, r = hole.get("square", 0) / 2, max(hole["size"] / 2 * scale, 2.6)
        ink = BLUE if hole.get("new") else INK
        spots = [(x + i * half, y + j * half) for i in (-1, 1) for j in (-1, 1)] if half else \
            [(x, down - GAP - one) for one in hole.get("row", [deep])] if "row" in hole else [(x, y)]
        for spot in spots:
            px, py = at(*spot)
            s.circle(px, py, r, PAPER, ink, 1.5)
            s.line([(px - 4, py), (px + 4, py)], ink, 0.8)
            s.line([(px, py - 4), (px, py + 4)], ink, 0.8)
        px, py = at(x, y)
        if half:
            s.rect(*at(x - 40, y - 40), 80 * scale, 80 * scale, "none", FAINT, 1, 3, "5 4")
        what = "fan" if half else hole["text"].split(", ")[0 if "row" in hole else -1]
        if hole["wall"] in ("door", "bottom"):
            edge = at(*[(width, 0), (wide - before, 0)][hole["wall"] == "bottom"])[0]
            way, anchor = (1, "start") if px + r + 21 + text_width(what, 11.5) < edge - 4 else (-1, "end")
            s.text(px + way * (r + 7), py, hole["letter"], 13, ink, anchor, True)
            s.text(px + way * (r + 21), py, what, 11.5, SOFT, anchor)
        elif hole["wall"] == "top" or sum(o["wall"] == hole["wall"] and o["at"][0] == first
                                          for o in w.data["holes"]) > 1:            # a row: the text stands upright
            s.text(px, py + r + 11, hole["letter"], 13, ink, "middle", True)
            s.text(px, py + r + 22, what, 11.5, SOFT, "end", angle=-90)
        else:
            way, anchor = (-1, "end") if hole["wall"] == "left" else (1, "start")
            beside = 0 if half else r
            s.text(px + way * (beside + 7), py, hole["letter"], 13, ink, anchor, True)
            s.text(px + way * (beside + 21), py, what, 11.5, SOFT, anchor)
    return s.render()


def power_plate(w: Wiring, title: str) -> str:
    """TR-E-103 with the outlines of its parts and its own four holes."""
    px, py, width, height = w.data["power_plate"]
    scale, head, left = 3.6, 62, 56
    s = Svg(width * scale + left + 90, height * scale + head + 60, title)
    s.text(8, 18, title, 15, bold=True)
    at = lambda x, y: (left + x * scale, head + y * scale)                                              # noqa: E731
    s.rect(*at(0, 0), width * scale, height * scale, GROUND["power_plate"], INK, 1.6, 2)
    for d in w.devices:
        if w.devices[d]["place"] == "power_plate":
            x, y, dx, dy = w.box(d)
            s.rect(*at(x - px, y - py), dx * scale, dy * scale, PAPER, INK, 1.2, 3)
            lines = wrap(w.devices[d]["name"], dx * scale - 8, 11.5)
            cx, cy = at(x - px + dx / 2, y - py + dy / 2)
            top = cy - (len(lines) * 13) / 2
            s.text(cx, top, d, 13, INK, "middle", True)
            for i, line in enumerate(lines):
                s.text(cx, top + 15 + 13 * i, line, 11.5, INK, "middle")
    for x, y in w.data["power_plate_holes"]:
        s.circle(*at(x, y), 4.3 / 2 * scale, PAPER, INK, 1.5)
        cx, cy = at(x, y)
        s.text(cx, cy + 17 if y > 70 else cy - 16, f"{x} / {y}", 11.5, INK, "middle", True, halo=True)
    (x0, y0), (x1, y1) = at(0, 0), at(width, height)
    measure(s, (x0, y1 + 26), (x1, y1 + 26), f"{width}")
    measure(s, (x1 + 30, y0), (x1 + 30, y1), f"{height}")
    s.text(left, head - 20,
           "Four holes 4.3 mm for the spacers: distance from the left edge / from the upper edge, in mm", 11, SOFT)
    return s.render()


def measure(s: Svg, a: tuple[float, float], b: tuple[float, float], text: str) -> None:
    """A dimension line in mm."""
    s.arrow([a, b], SOFT, 1.1, 7, both=True)
    level = abs(a[1] - b[1]) < 1
    x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    for (px, py) in (a, b):
        s.line([(px, py - 6), (px, py + 6)] if level else [(px - 6, py), (px + 6, py)], SOFT, 1)
    s.text(x, y - 9 if level else y, text, 11, SOFT, "middle" if level else "start", halo=not level) if level else \
        s.text(x + 7, y, text, 11, SOFT)
