# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Pictures of the electronics box: where everything sits, and the wires of one working step. The upper wall stands
above the mounting plate, the door below it, opened downward."""

from __future__ import annotations

import re
from collections import defaultdict
from collections.abc import Sequence

from electrical.netlist import SIDES, Wire, Wiring, split
from electrical.pictures.route import Router, _straight
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg, text_width

WIDTH = 1000                        # px, the widest picture
STUB = 3.4                          # mm that a wire goes straight out of its terminal
Frame = tuple[float, float, float, float]           # left, top, right, bottom in px
OUT = {"top": (0, -1), "bottom": (0, 1), "left": (-1, 0), "right": (1, 0)}
THICK = {12: 5.0, 14: 4.4, 16: 3.8, 18: 3.0, 20: 2.8, 22: 2.4, 24: 2.2, 26: 2.0, 28: 2.6}
GROUND = {"plate": "#f7f8f9", "power_plate": "#e6eaee", "wall": "#eef4fb"}
PALE = (10.0, 10.5)                                 # px of the terminals that a step does not use: at least, at most
# The voltmeter's wires go along the left wall to the hinge of the door: how high above the plate, how far left, how low
TO_DOOR = {138: (-10, -10, 371), 139: (-6.5, -6, 367)}
# Wires 101 and 106 of the leg have 48 V before START. The wires of the other steps keep away from the places where
# these two run. Only the way to K1: A1 has to cross them
LIVE = {101: [(-32, 60), (3, 60), (3, 23), (13, 23), (13, 30)],
        106: [(13, 100), (13, 103), (22, 103), (22, 21), (37.25, 21), (37.25, 26)]}


def wrap(text: str, width: float, size: float, bold: bool = False) -> list[str]:
    """Breaks a text into lines, but never between a number and its unit."""
    lines: list[str] = []
    for word in re.sub(r"(\d) (V|A|mm|Ω|kΩ|µF|°C)(?!\w)", "\\1\u00a0\\2", text).split(" "):
        if lines and text_width(f"{lines[-1]} {word}", size, bold) <= width:
            lines[-1] += " " + word
        else:
            lines.append(word)
    return lines


class BoxPicture:
    def __init__(self, w: Wiring, setup: str, wires: Sequence[Wire], title: str, margin: float = 7.0,
                 show: Sequence[str] = (), untwist: bool = False, only: Sequence[str] | None = None,
                 least: float = 7.0):
        """`least`: the letters, in px, for the wires and terminals of this step and for the devices' names, in a
        picture 1000 px wide. Where they are too large to stand side by side, they stand one behind the other. The
        names of the other terminals are left out where they would be tiny. Without it the letters shrink until
        everything has room."""
        self.w, self.title, self.untwist, self.least = w, title, untwist, least
        self.spans: dict[str, tuple[float, float]] = {}         # the left and right edge of each area, by its name
        self.wires = list(wires)
        crosses = any("K1.A1" in (x.start, x.end) for x in self.wires)      # this terminal lies between the two
        self.live = [LIVE[i] for i in LIVE if setup == "leg" and not crosses and w.wires[i] not in self.wires]
        self.used = {split(e)[0] for x in self.wires for e in (x.start, x.end)} | set(show)
        self.devices = {d: w.box(d) for d in w.devices_of(setup) if only is None or d in only}
        far = ("inline", "outside", "wall", "door")     # drawn only where a wire of this step goes to them
        self.devices = {d: b for d, b in self.devices.items() if b and (w.devices[d]["place"] not in far
                                                                        or d in self.used)}
        self.at = defaultdict(list)                     # (terminal, side) -> its wires in this step
        for x in self.wires:
            for end in (x.start, x.end):
                self.at[end, self._side(x, end)].append(x)
        boxes = [self.devices[d] for d in self.used]
        x0, y0 = min(b[0] for b in boxes), min(b[1] for b in boxes)
        x1, y1 = max(b[0] + b[2] for b in boxes), max(b[1] + b[3] for b in boxes)
        self.area = (x0 - 40, y0 - 40, x1 - x0 + 80, y1 - y0 + 80)
        self.ways = self._route()
        points = [p for way in self.ways.values() for p in way]
        self.x0 = min([x0, *(p[0] for p in points)]) - margin
        self.y0 = min([y0, *(p[1] for p in points)]) - margin
        self.x1 = max([x1, *(p[0] for p in points)]) + margin
        self.y1 = max([y1, *(p[1] for p in points)]) + margin
        self.scale = min(WIDTH / (self.x1 - self.x0), 3.6)

    def _side(self, x: Wire, end: str) -> str:
        """The side of its device where this wire leaves. A terminal on the rail has a clamp above and one below: wires
        inside the box go in above, the cores of cables below. Where two cores meet, the one that leaves the box goes
        in below, or the first of two that leave it."""
        device = split(end)[0]
        if self.w.devices[device]["kind"] != "strip":
            return self.w.place(end)[2]
        cores = sorted((y for y in self.w.wires.values() if end in (y.start, y.end) and y.cable),
                       key=lambda y: "outside" not in [self.w.devices[split(e)[0]]["place"] for e in (y.start, y.end)])
        return "bottom" if x.cable and x is cores[0] else "top"

    def _end(self, x: Wire, end: str) -> tuple[tuple[float, float], tuple[float, float], str]:
        """The terminal, the end of the straight piece in front of it, and its direction. Two wires at one terminal lie
        side by side."""
        px, py, own = self.w.place(end)
        side = self._side(x, end)
        if side != own:
            py += self.devices[split(end)[0]][3]
        dx, dy = OUT[side]
        mine = self.at[end, side]
        shift = (mine.index(x) - (len(mine) - 1) / 2) * 2.0
        px, py = (px + shift, py) if dy else (px, py + shift)
        return (px, py), (round(px + dx * STUB, 3), round(py + dy * STUB, 3)), "v" if dy else "h"

    def _route(self) -> dict[int, list[tuple[float, float]]]:
        ways = self._ways()
        return self._ways() if self.untwist and self._turned(ways) else ways

    def _turned(self, ways: dict[int, list[tuple[float, float]]]) -> bool:
        """Where wires share a terminal, the one that turns to the left lies on the left. True if one had to move."""
        moved = False
        for (end, side), mine in self.at.items():
            axis = 0 if OUT[side][1] else 1

            def lean(x: Wire) -> int:
                way = ways[x.id] if x.start == end else ways[x.id][::-1]
                return next((1 if p[axis] > way[0][axis] else -1 for p in way
                             if abs(p[axis] - way[0][axis]) > STUB), 0)
            before = list(mine)
            mine.sort(key=lean)
            moved = moved or mine != before
        return moved

    def _ways(self) -> dict[int, list[tuple[float, float]]]:
        ends = {x.id: (self._end(x, x.start), self._end(x, x.end)) for x in self.wires}
        stubs = [e[1] for pair in ends.values() for e in pair]
        router = Router(self.area, list(self.devices.values()), [s[0] for s in stubs], [s[1] for s in stubs])
        for pair in ends.values():                      # keep the front of every terminal free for its own wire
            for p, q, _ in pair:
                router.occupy([p, q])
        for way in self.live:
            router.occupy(way, 20)
        ways = {}
        length = lambda x: sum(abs(a - b) for a, b in zip(ends[x.id][0][1], ends[x.id][1][1]))             # noqa: E731
        for x in sorted(self.wires, key=lambda x: (length(x), x.id)):
            (p, p1, d0), (q, q1, d1) = ends[x.id]
            router.occupy([p, p1], -1)
            router.occupy([q, q1], -1)
            leg = 0 < x.mm <= 40                        # the leg of a resistor right at the terminal
            if x.id in TO_DOOR:
                above, left, low = TO_DOOR[x.id]
                way = [p, (p[0], above), (left, above), (left, low), (q[0], low), q]
            else:
                way = [p, q] if leg else _straight([p, *router.route(p1, q1, d0, d1), q])
            router.occupy(way)
            ways[x.id] = way
        return ways

    # --- drawing -----------------------------------------------------------------------------------------------------

    def xy(self, x: float, y: float) -> tuple[float, float]:
        return (x - self.x0) * self.scale, (y - self.y0) * self.scale + self.head

    head = 34                                           # px for the title
    quiet = False                                       # leaves out the names of the terminals

    def start(self) -> Svg:
        s = Svg((self.x1 - self.x0) * self.scale, (self.y1 - self.y0) * self.scale + self.head, self.title)
        self.ground(s)
        return s

    def draw(self) -> str:
        s = self.start()
        for d in self.devices:
            if d not in self.used:
                self.device(s, d)
        for x in sorted(self.wires, key=lambda x: -THICK[x.awg]):
            s.wire([self.xy(*p) for p in self.ways[x.id]], x.color, THICK[x.awg])
        for d in self.devices:
            if d in self.used:
                self.device(s, d)
        return self.finish(s)

    def finish(self, s: Svg) -> str:
        for x, y, name, anchor in self.labels:
            size = max(9, self.least)
            wide = text_width(name, size)
            if self.least > 7:                          # something is in the way: the nearest free place in its area
                left, span = x if anchor == "start" else x - wide, self.spans[name]
                x += next((dx for pale in (True, False) for i in range(80) for dx in (5 * i, -5 * i)
                           if span[0] < left + dx and left + dx + wide < span[1] and self._clear(
                               s, (left + dx - 3, y - size * 0.4, left + dx + wide + 3, y + size * 0.4), pale)), 0)
            s.text(x, y, name, size, SOFT, anchor, halo=True)
        s.rect(0, 0, s.width, self.head - 2, PAPER, None)
        s.text(8, 16, self.title, 15, bold=True)
        return s.render()

    def ground(self, s: Svg) -> None:
        self.labels: list[tuple[float, float, str, str]] = []
        width, height = self.w.data["plate"]
        self._area(s, 0, 0, width, height, GROUND["plate"], "mounting plate")
        for x, y, long in self.w.data["rails"]:
            a, b = self.xy(x, y - 17.5), self.xy(x + long, y + 17.5)
            s.rect(*a, b[0] - a[0], b[1] - a[1], "#e9ecef", "#d3d8dd", 1)
        if any(self.w.devices[d]["place"] == "power_plate" for d in self.devices):
            self._area(s, *self.w.data["power_plate"], GROUND["power_plate"], "plate TR-E-103", right=True)
        self._area(s, 8, -64, 132, 42, GROUND["wall"], "in the upper wall")
        self._area(s, 6, 362, 230, 46, GROUND["wall"], "in the door", right=True)

    def _area(self, s: Svg, x: float, y: float, w: float, h: float, color: str, name: str, right: bool = False) -> None:
        a, b = self.xy(x, y), self.xy(x + w, y + h)
        self.spans[name] = a[0], b[0]
        s.rect(*a, b[0] - a[0], b[1] - a[1], color, FAINT, 1, 3)
        left, top = max(a[0], 0) + 5, max(a[1], self.head) + 9
        if b[1] > self.head + 12 and b[0] > 60 and a[1] >= self.head - 1:
            self.labels.append((min(b[0], s.width) - 14, top, name, "end") if right else (left, top, name, "start"))

    def device(self, s: Svg, d: str) -> None:
        v, used = self.w.devices[d], d in self.used
        x, y, w, h = self.devices[d]
        (left, top), (right, bottom) = self.xy(x, y), self.xy(x + w, y + h)
        if v["place"] == "inline":
            s.rect(left, top, right - left, bottom - top, "#d9b38c", INK, 1, 3)
            if self.least > 7:
                self._beside(s, d, (left, top, right, bottom), ("right", "left", "top", "bottom"), INK)
                return
            beside = any(o != d and self.w.devices[o]["place"] == "inline" and 0 < b[0] - x < 8
                         for o, b in self.devices.items())
            s.text(left - 4 if beside else right + 4, (top + bottom) / 2, d, 10, INK, "end" if beside else "start",
                   True, halo=True)
            return
        s.rect(left, top, right - left, bottom - top, PAPER if used else "#f0f2f4", INK if used else FAINT,
               1.4 if used else 1, 3)
        frame = (left, top, right, bottom)
        taken = [box for side in SIDES for box in self._terminals(s, d, side, frame)] if used and not self.quiet else []
        self._name(s, d, v["name"], frame, taken, used)

    def _terminals(self, s: Svg, d: str, side: str, frame: Frame) -> list[Frame]:
        """Names of the terminals, and the numbers of the wires that come here in this step. Returns their room."""
        strip = self.w.devices[d]["kind"] == "strip"
        names = [str(t) for t in self.w.devices[d].get("top" if strip and side == "bottom" else side, [])]
        if not names:
            return []
        left, top, right, bottom = frame
        upright = side in ("top", "bottom")
        numbers = {n: self._numbers(d, side, n) for n in names}
        if "inset" in self.w.devices[d] and not any(numbers.values()):
            return []                                   # a crowded device: only the sides that this step uses
        room = right - left if upright else (bottom - top) * (1 - 2 * self.w.devices[d].get("inset", 0))
        if self.least > 7:
            return (self._upright_names if upright else self._level_names)(s, d, side, frame, names, numbers, room)
        size = max(7.0, min(10.5, room / len(names) * 0.9))
        if upright:                                     # smaller letters on a low device: top and bottom must not meet
            tall = sum(max([text_width(str(n), 1) + text_width(self._numbers(d, one, str(n)), 1, True)
                            for n in self.w.devices[d].get(one, [])],
                           default=0) for one in ("top", "bottom"))
            size = max(7.0, min(size, (bottom - top - 22) / tall))
        taken = []
        for n in names:
            px, py = self.xy(*self.w.place(f"{d}.{n}")[:2])
            mine, wide = numbers[n], text_width(n, size)
            ink, long = INK if mine else "#9aa2ab", wide + (5 + text_width(mine, size, True) if mine else 0)
            if upright:
                edge, way, anchor = (top, 1, "end") if side == "top" else (bottom, -1, "start")
                _upright(s, px, edge + 4 * way, n, size, ink, anchor)
                if mine:
                    _upright(s, px, edge + (9 + wide) * way, mine, size, INK, anchor, True)
                far = edge + (5 + long) * way
                taken.append((px - size * 0.55, min(edge, far), px + size * 0.55, max(edge, far)))
                continue
            way, anchor = (1, "start") if side == "left" else (-1, "end")
            s.text(px + 4 * way, py, n, size, ink, anchor)
            inside = right - left > 95
            if mine and inside:
                s.text(px + (9 + wide) * way, py, mine, size, INK, anchor, True)
            elif mine:
                s.text(px - 3 * way, py - 8, mine, min(size, 9.5), INK, "end" if side == "left" else "start", True,
                       halo=True)
            far = px + (6 + (long if inside else wide)) * way
            taken.append((min(px, far), py - size * 0.6, max(px, far), py + size * 0.6))
        return taken

    def _upright_names(self, s: Svg, d: str, side: str, frame: Frame, names: list[str], numbers: dict[str, str],
                       room: float) -> list[Frame]:
        """The terminals above or below. Those of this step in large letters, one behind the other where they would
        touch, with a thin line to their place. The other ones pale, or only a short mark where there is no room."""
        edge, way, anchor = (frame[1], 1, "end") if side == "top" else (frame[3], -1, "start")
        high = frame[3] - frame[1]
        longest = max((text_width(n, 1) + text_width(numbers[n], 1, True) for n in names if numbers[n]), default=1)
        big = max(self._floor(s), min(self.least, (high - 23) / longest))
        places = {n: self.xy(*self.w.place(f"{d}.{n}")[:2])[0] for n in names}
        rows: list[tuple[list[float], list[float]]] = []        # for each row where its labels stand, and how long
        taken: list[Frame] = []
        for n in (n for n in names if numbers[n]):
            x, wide, parts = places[n], text_width(n, big), [numbers[n]]
            if 9 + wide + text_width(numbers[n], big, True) > high - 6:
                parts = numbers[n].split(" ")                   # a low device: one number beside the other
            row = next((i for i, (xs, _) in enumerate(rows) if all(abs(x - a) >= big * 0.86 for a in xs)), len(rows))
            if row == len(rows):
                rows.append(([], []))
            start = 4 + sum(max(long) + 5 for _, long in rows[:row])
            long = wide + 5 + max(text_width(text, big, True) for text in parts)
            rows[row][0].append(x)
            rows[row][1].append(long)
            if row:
                s.line([(x, edge + way), (x, edge + (start - 2) * way)], INK, 0.8)
            _upright(s, x, edge + start * way, n, big, INK, anchor)
            for i, text in enumerate(parts):
                _upright(s, x + i * big, edge + (start + 5 + wide) * way, text, big, INK, anchor, True)
            far = edge + (start + 1 + long) * way
            taken.append((x - big * 0.5, min(edge, far), x + big * (len(parts) - 0.5), max(edge, far)))
        deep = max((sum(max(long) + 5 for _, long in rows), 0))
        small = min(PALE[1], room / len(names) * 1.05, (high - 22 - deep) / 2 / max(text_width(n, 1) for n in names))
        for n in (n for n in names if not numbers[n]):
            x = places[n]
            if small < PALE[0] or any(a < x + small * 0.45 and x - small * 0.45 < c for a, _, c, _ in taken):
                s.line([(x, edge + way), (x, edge + 5 * way)], "#9aa2ab", 1.2)
                continue
            _upright(s, x, edge + 4 * way, n, small, "#9aa2ab", anchor)
            far = edge + (5 + text_width(n, small)) * way
            taken.append((x - small * 0.45, min(edge, far), x + small * 0.45, max(edge, far)))
        return taken

    def _level_names(self, s: Svg, d: str, side: str, frame: Frame, names: list[str], numbers: dict[str, str],
                     room: float) -> list[Frame]:
        """The terminals at the left or at the right. The number of the wire follows the name. Where the device is
        narrow, it stands outside, above the wire or below it, if no wire passes there."""
        left, _, right, _ = frame
        way, anchor, back = (1, "start", "end") if side == "left" else (-1, "end", "start")
        big = min(self.least, max(PALE[0], room / len(names) * 1.1))
        outside: dict[str, float] = {}
        for n in (n for n in names if numbers[n]):
            x, y = self.xy(*self.w.place(f"{d}.{n}")[:2])
            ends = sorted((x - 3 * way, x - (3 + text_width(numbers[n], big, True)) * way))
            for at in (y - big * 0.5 - 4, y + big * 0.5 + 4):
                if n not in outside and self._clear(s, (ends[0], at - big * 0.4, ends[1], at + big * 0.4)):
                    outside[n] = at
        inside = right - left > 95 or any(numbers[n] and n not in outside for n in names)
        taken: list[Frame] = []
        for n in sorted(names, key=lambda n: not numbers[n]):
            px, py = self.xy(*self.w.place(f"{d}.{n}")[:2])
            mine, size = numbers[n], big if numbers[n] else min(PALE[1], big)
            if not mine and any(b < py + size * 0.4 and py - size * 0.4 < e for _, b, _, e in taken):
                s.line([(px + way, py), (px + 5 * way, py)], "#9aa2ab", 1.2)
                continue
            s.text(px + 4 * way, py, n, size, INK if mine else "#9aa2ab", anchor)
            wide = text_width(n, size)
            if mine and inside:
                s.text(px + (9 + wide) * way, py, mine, size, INK, anchor, True)
                wide += 5 + text_width(mine, size, True)
            elif mine:
                s.text(px - 3 * way, outside[n], mine, size, INK, back, True, halo=True)
            far = px + (6 + wide) * way
            taken.append((min(px, far), py - size * 0.5, max(px, far), py + size * 0.5))
        return taken

    def _floor(self, s: Svg) -> float:
        """The smallest letters of this step. A narrow picture is not shrunk on a page, so they may be smaller."""
        return self.least * max(700, s.width) / 1000

    def _clear(self, s: Svg, box: Frame, pale: bool = False) -> bool:
        """Is this space in the picture free of wires and of the devices of this step? `pale`: of the others too."""
        if box[0] < 2 or box[1] < self.head or box[2] > s.width - 2 or box[3] > s.height - 2:
            return False
        for x in self.wires:
            way, thick = [self.xy(*p) for p in self.ways[x.id]], THICK[x.awg] / 2 + 1
            for (a, b), (c, e) in zip(way, way[1:]):
                if (min(a, c) - thick < box[2] and max(a, c) + thick > box[0]
                        and min(b, e) - thick < box[3] and max(b, e) + thick > box[1]):
                    return False
        for d in (d for d in self.devices if pale or d in self.used):
            x, y, w, h = self.devices[d]
            (a, b), (c, e) = self.xy(x, y), self.xy(x + w, y + h)
            if a < box[2] and c > box[0] and b < box[3] and e > box[1]:
                return False
        return True

    def _beside(self, s: Svg, d: str, frame: Frame, order: Sequence[str], ink: str) -> None:
        """The short name of a device near it, where no wire passes. If there is no such place, at the first side."""
        left, top, right, bottom = frame
        size = max(10, self.least)
        wide, high, x, y = text_width(d, size, True), size * 0.75, (left + right) / 2, (top + bottom) / 2
        spots = []
        for away in range(0, 30, 3):
            for aside in (0, 5, -5, 10, -10):
                spots += [{"right": (right + 4 + away + wide / 2, y + aside),
                           "left": (left - 4 - away - wide / 2, y + aside),
                           "top": (x + aside, top - 3 - away - high / 2),
                           "bottom": (x + aside, bottom + 3 + away + high / 2)}[side] for side in order]
        at = next((p for pale in (True, False) for p in spots if self._clear(
            s, (p[0] - wide / 2 - 1, p[1] - high / 2, p[0] + wide / 2 + 1, p[1] + high / 2), pale)), spots[0])
        s.text(*at, d, size, ink, "middle", True, halo=True)

    def _numbers(self, d: str, side: str, terminal: str) -> str:
        return " ".join(str(x.id) for x in self.at.get((f"{d}.{terminal}", side), ()))

    def _name(self, s: Svg, d: str, name: str, frame: Frame, taken: list[Frame], used: bool) -> None:
        """The device's name at the largest size that finds a free place, as near to the middle as possible."""
        if self.least > 7 and not used:                 # cut by the edge of the picture: in the part that shows
            whole, frame = frame, (max(frame[0], 0), max(frame[1], self.head), min(frame[2], s.width),
                                   min(frame[3], s.height))
            if frame != whole and (frame[2] - frame[0] < text_width(d, 13, True) + 6 or frame[3] - frame[1] < 20):
                return
        left, top, right, bottom = frame
        ink, middle = INK if used else SOFT, ((left + right) / 2, (top + bottom) / 2)
        for size, full in ((12, True), (11, True), (10, True), (9, True), (8, True), (12, False), (10, False),
                           (8.5, False)):
            if self.least > 7 and size < self._floor(s) and (full or used):
                continue
            for room in ((right - left - 6,) if right - left < 150 else (right - left - 6, 110)):
                lines = wrap(name, room, size - 1) if full else []
                wide = max([text_width(line, size - 1) for line in lines] + [text_width(d, size + 1, True)])
                tall = (len(lines) * 1.12 + 1.3) * size if lines or self.least <= 7 else size
                spot = _free(frame, taken, wide, tall, middle)
                if spot:
                    y = spot[1] - tall / 2 + size * (0.7 if lines or self.least <= 7 else 0.5)
                    s.text(spot[0], y, d, size + 1, ink, "middle", True)
                    for i, line in enumerate(lines):
                        s.text(spot[0], y + size * (1.25 + 1.12 * i), line, size - 1, ink, "middle")
                    return
        v = self.w.devices[d]                           # no room inside: beside it, away from its terminals
        if self.least > 7:
            self._beside(s, d, frame, ("bottom", "top", "right", "left") if "top" in v and "bottom" not in v else
                         ("right", "top", "bottom", "left") if "left" in v else ("top", "bottom", "right", "left"), ink)
        elif "top" in v and "bottom" not in v:
            s.text(middle[0], bottom + 8, d, 10, ink, "middle", True, halo=True)
        elif "left" in v:
            s.text(right + 4, middle[1], d, 10, ink, bold=True, halo=True)
        else:
            s.text(middle[0], top - 7, d, 10, ink, "middle", True, halo=True)


def _free(frame: Frame, taken: list[Frame], wide: float, tall: float,
          middle: tuple[float, float]) -> tuple[float, float] | None:
    """The middle of a free rectangle of this size inside the frame, or None."""
    left, right = frame[0] + wide / 2 + 2, frame[2] - wide / 2 - 2
    top, bottom = frame[1] + tall / 2 + 1, frame[3] - tall / 2 - 1
    if left > right or top > bottom:
        return None
    spots = [(left + (right - left) * i / 24, top + (bottom - top) * j / 12) for i in range(25) for j in range(13)]
    for x, y in sorted(spots, key=lambda p: (abs(p[0] - middle[0]) + 1.5 * abs(p[1] - middle[1]), p)):
        if all(x + wide / 2 < a or x - wide / 2 > c or y + tall / 2 < b or y - tall / 2 > e for a, b, c, e in taken):
            return x, y
    return None


def _upright(s: Svg, x: float, y: float, text: str, size: float, color: str, anchor: str, bold: bool = False) -> None:
    """Text that reads from below to above, its middle on x."""
    s.add("text", text.replace("&", "&amp;").replace("<", "&lt;"), x=x + size * 0.35, y=y, font_size=size, fill=color,
          text_anchor=None if anchor == "start" else anchor, font_weight="bold" if bold else None,
          transform=f"rotate(-90 {x + size * 0.35:.1f} {y:.1f})")
