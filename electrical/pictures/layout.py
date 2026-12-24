"""Pictures of the box itself: where every device sits, the holes in the walls, and the aluminium plate TR-E-103."""

from __future__ import annotations

from electrical.netlist import Wiring
from electrical.pictures.box import GROUND, BoxPicture, wrap
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg

LETTERS = "ABCDEFGHJKLMNPQRSTU"     # names of the holes, without I and O
DEEP = 170                          # mm of wall in front of the mounting plate that the drawing shows


def box_layout(w: Wiring, title: str) -> str:
    """The mounting plate with all devices and the rails."""
    inside = [d for d in w.devices if w.devices[d]["place"] in ("plate", "power_plate")]
    picture = BoxPicture(w, "bench", [], title, margin=26, show=inside + ["S2", "H1", "H2", "H3"])
    width, height = w.data["plate"]
    picture.x0, picture.y0, picture.x1, picture.y1 = -8, -70, width + 32, height + 30
    picture.scale = 1000 / (picture.x1 - picture.x0)
    picture.quiet = True
    s = picture.start()
    for x, y, long in w.data["rails"]:
        a, b = picture.xy(x, y), picture.xy(x + long, y)
        s.line([a, b], "#4b7bb5", 1, dash="8 4")
        s.text(*picture.xy(x, 111 if y < 100 else 236), f"rail {long} mm, middle at {y} mm", 10, "#2f5f9b")
    for d in inside:
        picture.device(s, d)
    for d in ("S2", "H1", "H2", "H3"):
        picture.device(s, d)
    (x0, y0), (x1, y1) = picture.xy(0, 0), picture.xy(width, height)
    measure(s, (x0, y1 + 34), (x1, y1 + 34), f"{width}")
    measure(s, (x1 + 34, y0), (x1 + 34, y1), f"{height}")
    return picture.finish(s)


def box_holes(w: Wiring, title: str) -> str:
    """The walls folded flat around the mounting plate, seen from inside."""
    width, height = w.data["plate"]
    gap, scale = 26, 1.12
    side, above = DEEP + gap, 160 + gap
    head = 40
    s = Svg((2 * side + width) * scale + 12, (above + height) * scale + head + 30, title)
    s.text(8, 18, title, 15, bold=True)
    at = lambda x, y: (6 + (x + side) * scale, head + (y + above) * scale)                              # noqa: E731
    walls = {"left": (-side, 0, DEEP, height), "right": (width + gap, 0, DEEP, height), "top": (0, -above, width, 160)}
    names = {"left": "left wall", "right": "right wall", "top": "upper wall"}
    a, b = at(0, 0), at(width, height)
    s.rect(*a, b[0] - a[0], b[1] - a[1], GROUND["plate"], FAINT, 1, 3)
    for d in w.devices_of("bench"):                     # the devices, faint, to find one's way
        if w.devices[d]["place"] == "plate":
            x, y, dx, dy = w.box(d)
            s.rect(*at(x, y), dx * scale, dy * scale, PAPER, "#d5dade", 1, 2)
            if dx > 20:
                s.text(*at(x + dx / 2, y + dy / 2), d, 9, FAINT, "middle")
    x, y, dx, dy = w.data["power_plate"]
    s.rect(*at(x, y), dx * scale, dy * scale, GROUND["power_plate"], "#d5dade", 1, 2)
    s.text(*at(x + dx / 2, y + dy / 2), "TR-E-103", 9, SOFT, "middle")
    s.text(*at(width / 2, height + 12), "mounting plate", 11, SOFT, "middle")
    for wall, (x, y, dx, dy) in walls.items():
        s.rect(*at(x, y), dx * scale, dy * scale, GROUND["wall"], INK, 1.2, 3)
        s.text(*at(x + dx / 2, y + (dy + 12 if wall != "top" else -9)), names[wall], 11, INK, "middle", True)
    for letter, hole in zip(LETTERS, w.data["holes"]):
        first, deep = hole["at"]
        x, y = {"left": (-gap - deep, first), "right": (width + gap + deep, first),
                "top": (first, -gap - deep)}[hole["wall"]]
        half, r = hole.get("square", 0) / 2, max(hole["size"] / 2 * scale, 2.6)
        for i, j in ((-1, -1), (-1, 1), (1, -1), (1, 1)) if half else ((0, 0),):
            s.circle(*at(x + i * half, y + j * half), r, PAPER, INK, 1.5)
        px, py = at(x, y)
        if half:
            s.rect(*at(x - 40, y - 40), 80 * scale, 80 * scale, "none", FAINT, 1, 3, "5 4")
        s.line([(px - 4, py), (px + 4, py)], INK, 0.8)
        s.line([(px, py - 4), (px, py + 4)], INK, 0.8)
        what = hole["text"].split(", ")[-1] if not half else "fan"
        if hole["wall"] == "top" or first == 213:       # these stand in a row: letter below, the table tells the rest
            s.text(px, py + r + 11, letter, 13, INK, "middle", True)
            continue
        way, anchor = (-1, "end") if hole["wall"] == "left" else (1, "start")
        s.text(px + way * ((0 if half else r) + 7), py, letter, 13, INK, anchor, True)
        s.text(px + way * ((0 if half else r) + 21), py, what, 10, SOFT, anchor)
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
            lines = wrap(w.devices[d]["name"], dx * scale - 8, 10)
            cx, cy = at(x - px + dx / 2, y - py + dy / 2)
            top = cy - (len(lines) * 12) / 2
            s.text(cx, top, d, 12, INK, "middle", True)
            for i, line in enumerate(lines):
                s.text(cx, top + 14 + 12 * i, line, 10, INK, "middle")
    for x, y in w.data["power_plate_holes"]:
        s.circle(*at(x, y), 4.3 / 2 * scale, PAPER, INK, 1.5)
        cx, cy = at(x, y)
        s.text(cx, cy + 16 if y > 70 else cy - 15, f"{x} / {y}", 10, INK, "middle", True, halo=True)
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
