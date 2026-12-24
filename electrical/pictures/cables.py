"""Drawings of the cables: which core goes from where to where, and how long it is."""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Sequence

from electrical.netlist import Wire, Wiring, split
from electrical.pictures.box import THICK, wrap
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg, text_width

ROW = 26                            # px between two cores
HEAD = 40


class CablePicture:
    """Devices stand in columns, cores run from column to column. `rows` says on which row a core arrives at a device.
    A core between two devices of one column goes around on the right."""

    def __init__(self, w: Wiring, title: str, columns: dict[str, float], rows: dict[tuple[str, int], float],
                 gap: float = 330,
                 box: float = 128, notes: Sequence[tuple[float, float, str]] = ()):
        self.w, self.title, self.columns, self.rows = w, title, columns, rows
        self.gap, self.box, self.notes = gap, box, notes
        self.wires = [w.wires[i] for i in sorted({i for _, i in rows})]
        self.loops = [x for x in self.wires if columns[split(x.start)[0]] == columns[split(x.end)[0]]]

    def x(self, column: float) -> float:
        return 14 + column * (self.box + self.gap)

    def y(self, row: float) -> float:
        return HEAD + 34 + row * ROW

    def draw(self) -> str:
        last = max(self.columns.values())
        width = self.x(last) + self.box + 14
        if any(self.columns[split(x.start)[0]] == last for x in self.loops):
            width += 60 + 12 * len(self.loops)
        s = Svg(width, self.y(max(self.rows.values())) + ROW + 14, self.title)
        s.text(8, 18, self.title, 15, bold=True)
        groups: dict[tuple[str, float, float], list[Wire]] = defaultdict(list)
        for x in self.wires:
            a, b = sorted((self.columns[split(x.start)[0]], self.columns[split(x.end)[0]]))
            if x.cable and a != b:
                groups[x.cable, a, b].append(x)
        self.told: set[int] = set()                     # cores whose length is written on their cable
        for (cable, _, _), some in groups.items():
            self._sheath(s, cable, some)
        for x in self.wires:
            self._core(s, x)
        for d in self.columns:
            self._device(s, d)
        for column, row, text in self.notes:
            s.text(self.x(column), self.y(row), text, 11, SOFT)
        return s.render()

    def _ends(self, x: Wire) -> tuple[tuple[float, float], tuple[float, float]]:
        a, b = sorted((split(x.start)[0], split(x.end)[0]), key=lambda d: (self.columns[d], self.rows[d, x.id]))
        far = self.x(self.columns[b]) + (self.box if self.columns[a] == self.columns[b] else 0)
        return (self.x(self.columns[a]) + self.box, self.y(self.rows[a, x.id])), (far, self.y(self.rows[b, x.id]))

    def _sheath(self, s: Svg, cable: str, some: list[Wire]) -> None:
        ends = [self._ends(x) for x in some]
        rows = [e[1][1] for e in ends]                  # the cable lies where its cores arrive
        level = all(e[0][1] == e[1][1] for e in ends)
        left, right = max(e[0][0] for e in ends) + (46 if level else 100), min(e[1][0] for e in ends) - 46
        top, bottom = min(rows) - 11, max(rows) + 11
        tall = bottom - top > ROW * (len(some) + 0.5)
        if len(some) < 2 or right - left < 30 or tall or len({x.mm for x in some}) > 1:
            return
        s.rect(left, top, right - left, bottom - top, "#eef0f3", FAINT, 1.2, 10)
        self.told |= {x.id for x in some}
        s.text((left + right) / 2, top - 8, f"{cable}, {long(some[0].mm)}", 11, INK, "middle", True, halo=True)

    def _core(self, s: Svg, x: Wire) -> None:
        (x0, y0), (x1, y1) = self._ends(x)
        if x in self.loops:                             # around on the right, the inner loops first
            out = max(x0, x1) + 46 + 12 * [y.id for y in reversed(self.loops)].index(x.id)
            points = [(x0, y0), (out, y0), (out, y1), (x1, y1)]
            s.wire(points, x.color, THICK[x.awg] + 0.4, round_=8)
            s.text(x0 + 8, y0 - 8, f"{x.id}", 10.5, INK, bold=True, halo=True)
            s.text(x0 + 8, y1 - 8, f"{x.id}", 10.5, INK, bold=True, halo=True)
            if x is self.loops[0] or x.mm != self.loops[self.loops.index(x) - 1].mm:
                s.text(max(points[1][0], out + 12) + 6, (y0 + y1) / 2, long(x.mm), 11, INK, bold=True, halo=True)
            return
        points = [(x0, y0), (x1, y1)] if y0 == y1 else _curve((x0, y0), (x1, y1))
        s.wire(points, x.color, THICK[x.awg] + 0.4, round_=0)
        s.text(x0 + 8, y0 - 8, f"{x.id}", 10.5, INK, bold=True, halo=True)
        flat = y0 == y1
        if not x.cable:
            s.text((x0 + x1) / 2, y0 - 9, long(x.mm), 11, INK, "middle", True, halo=True)
        if x1 - x0 > 90:
            told = x.id in self.told or flat and not x.cable
            s.text(x1 - 8, y1 - 8, f"{x.id}" if told else f"{long(x.mm)}, {x.id}", 10.5, INK, "end", True, halo=True)

    def _pieces(self, d: str) -> list[list[int]]:
        """The wires of a device, in groups that no other device of the same column interrupts."""
        column = sorted((row, device, i) for (device, i), row in self.rows.items()
                        if self.columns[device] == self.columns[d])
        out: list[list[int]] = []
        before = None
        for _, device, i in column:
            if device == d:
                if before == d:
                    out[-1].append(i)
                else:
                    out.append([i])
            before = device
        return out

    def _device(self, s: Svg, d: str) -> None:
        for piece in self._pieces(d):
            self._piece(s, d, {i: self.rows[d, i] for i in piece})

    def _piece(self, s: Svg, d: str, mine: dict[int, float]) -> None:
        x, top, bottom = self.x(self.columns[d]), self.y(min(mine.values())), self.y(max(mine.values()))
        s.rect(x, top - 12, self.box, bottom - top + 24, PAPER, INK, 1.4, 4)
        labels = set()
        for i, row in mine.items():
            wire = self.w.wires[i]
            here, there = (wire.start, wire.end) if split(wire.start)[0] == d else (wire.end, wire.start)
            left = self.columns[split(there)[0]] < self.columns[d]
            if (split(here)[1], row, left) not in labels:
                labels.add((split(here)[1], row, left))
                s.text(x + 6 if left else x + self.box - 6, self.y(row), split(here)[1], 11, INK,
                       "start" if left else "end")
        # the name stands in the free part of the box, with as much of the full name as finds room
        wide = {left: max([text_width(t, 11) for t, _, side in labels if side == left], default=0)
                for left in (True, False)}
        room = self.box - wide[True] - wide[False] - 6 * ((wide[True] > 0) + (wide[False] > 0)) - 12
        middle = x + (self.box + wide[True] - wide[False]) / 2
        name = self.w.devices[d]["name"]
        lines = wrap(name, room, 10.5)
        tall = len(lines) * 12.5 + 15
        if tall > bottom - top + 22 or max(text_width(line, 10.5) for line in lines) > room + 4 or len(lines) > 3:
            s.text(middle, (top + bottom) / 2, d, 12.5, INK, "middle", True)
            if len(mine) > 1:                           # the name stands above
                s.text(x + self.box / 2, top - 20, name, 10.5, SOFT, "middle", halo=True)
            return
        y = (top + bottom) / 2 - tall / 2 + 7
        s.text(middle, y, d, 12.5, INK, "middle", True)
        for k, line in enumerate(lines):
            s.text(middle, y + 14 + 12.5 * k, line, 10.5, INK, "middle")


def long(mm: float) -> str:
    return f"{mm / 1000:g} m" if mm >= 100 else f"{mm:g} mm"


def _curve(a: tuple[float, float], b: tuple[float, float]) -> list[tuple[float, float]]:
    """A smooth S from a to b that leaves and arrives level. It bends near a: the rest of the way is straight."""
    start, span = 34.0, min(96.0, (b[0] - a[0]) * 0.6)
    out = [(a[0], a[1]), (a[0] + start, a[1])]
    for i in range(1, 12):
        t = i / 12
        out.append((a[0] + start + (span - start) * t, a[1] + (b[1] - a[1]) * t * t * (3 - 2 * t)))
    return out + [(a[0] + span, b[1]), b]


def pin_to_pin(w: Wiring, title: str, wires: Sequence[Wire], gap: float = 330) -> str:
    """One row for each core, cable by cable. The device inside the box stands left, the one outside right."""
    columns: dict[str, float] = {}
    rows: dict[tuple[str, int], float] = {}
    row, before = 0.0, None
    for x in wires:
        a, b = split(x.start)[0], split(x.end)[0]
        left, right = (a, b) if w.devices[a]["place"] in ("plate", "wall", "top") else (b, a)
        if before is not None:
            row += 1 if (x.cable, right) == before else 1.7 if x.cable == before[0] else 2.2
        before = (x.cable, right)
        columns.setdefault(left, 0.0)
        columns.setdefault(right, 1.0)
        rows[left, x.id] = rows[right, x.id] = row
    return CablePicture(w, title, columns, rows, gap).draw()


# Where the plugs of the two harnesses stand: device -> column, and device, wires, first row. Two cores that share a
# contact of a plug get a row each.
LEADS = {
    "bench": ({"P1": 0, "P3": 0, "P2": 0, "P11": 1, "P12": 2, "R9": 3},
              [("P1", (501, 502), 0), ("P3", (505, 506), 3), ("P2", (503, 504), 6), ("P11", (501, 502), 0),
               ("P11", (505, 506), 3),
               ("P11", (507, 508), 3), ("P12", (507, 508), 3), ("P12", (503, 504), 6), ("P12", (509, 510), 3),
               ("R9", (509, 510), 3)]),
    "leg": ({"P24": 0, "P23": 0, "JP": 1, "JN": 1, "P17": 2, "P18": 2, "P19": 2, "R10": 3},
            [("P24", (619, 620), 0), ("P17", (619, 620), 0), ("P23", (611, 612), 6), ("JP", (613, 615, 617), 4),
             ("JP", (611,), 5),
             ("JN", (614, 616, 618), 8.5), ("JN", (612,), 9.5), ("P17", (613, 614), 2), ("P17", (621, 622), 2),
             ("P18", (615, 616), 7), ("P18", (622, 621, 623, 624), 6), ("P19", (617, 618), 13),
             ("P19", (624, 623, 625, 626), 12),
             ("R10", (625, 626), 14)]),
}


def leads(w: Wiring, title: str, setup: str) -> str:
    """The leads to the drives of the bench or the leg, with every splice."""
    columns, blocks = LEADS[setup]
    rows = {(d, i): first + k for d, wires, first in blocks for k, i in enumerate(wires)}
    return CablePicture(w, title, columns, rows, gap=150, box=126).draw()
