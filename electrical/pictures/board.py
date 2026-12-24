"""Pictures of the two soldered boards, hole by hole: first the insulated wires, then the parts and the leads."""

from __future__ import annotations

from electrical.boards import BOTTOM, RAIL_Y, ROW_Y, TEENSY_TOP, TOP, Board, Hole, body, pin_holes
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, WIRE, Svg, text_width

STEP = 15.6                         # px between two holes
LEFT = 40
RAIL = {"+": "#d3222a", "-": "#1d63c4"}
# Color of a wire by the net it belongs to: the same meaning as in wiring.yaml.
NET_COLOR = {"0V": "grey", "3V3": "pink", "5V": "orange", "24V": "brown"}


class BoardPicture:
    def __init__(self, board: Board, title: str):
        self.b, self.title = board, title
        self.columns = board.data["columns"]
        self.net = {pin: name for name, pins in board.data["nets"].items() for pin in pins}
        groups = board.strips()
        self.of_strip = {groups[h.strip]: self.net[pin] for pin, h in board.pins.items() if pin in self.net}
        self.groups = groups
        self.head, self.foot = 112, 80

    def at(self, x: float, y: float) -> tuple[float, float]:
        return LEFT + (x - 1) * STEP, self.head + (y + 3) * STEP

    def hole(self, h: Hole) -> tuple[float, float]:
        return self.at(*h.xy)

    def color(self, h: Hole) -> str:
        return NET_COLOR.get(self.of_strip.get(self.groups.get(h.strip, ""), ""), "green")

    def base(self) -> Svg:
        s = Svg(LEFT + self.columns * STEP + 26, self.head + 17 * STEP + self.foot, self.title)
        s.text(8, 18, self.title, 15, bold=True)
        (x0, y0), (x1, y1) = self.at(0.2, -3.8), self.at(self.columns + 0.8, 14.8)
        s.rect(x0, y0, x1 - x0, y1 - y0, "#fbfaf5", INK, 1.2, 4)
        for row, y in {**RAIL_Y, **ROW_Y}.items():
            for column in range(1, self.columns + 1):
                s.circle(*self.at(column, y), 2.1, "#d4d0c2", None)
            for column, anchor in ((0.0, "end"), (self.columns + 1.0, "start")):
                x, yy = self.at(column, y)
                s.text(x + (-3 if anchor == "end" else 3), yy, row, 10, SOFT, anchor)
        for rail, y in RAIL_Y.items():
            (a, yy), (b, _) = self.at(0.6, y), self.at(self.columns + 0.4, y)
            shift = -7 if rail in ("T+", "B-") else 7
            s.line([(a, yy + shift), (b, yy + shift)], RAIL[rail[1]], 1.2)
        for column in range(1, self.columns + 1):
            if column == 1 or column % 5 == 0:
                s.text(*self.at(column, -1), f"{column}", 9.5, INK, "middle", True)
                s.text(*self.at(column, 12), f"{column}", 9.5, INK, "middle", True)
        rails = self.b.data["rails"]
        s.text(LEFT, 36, f"Rails: T+ and B+ {rails['T+']}" + ("" if rails["T+"] == rails["B+"]
                                                              else f" and {rails['B+']}") + ", T- and B- 0 V",
               11, SOFT)
        return s

    def wires(self) -> str:
        self.head, self.foot = 66, 26
        s = self.base()
        self._wires(s)
        return s.render()

    def _wires(self, s: Svg) -> None:
        for a, b in sorted(self.b.wires, key=lambda w: -abs(w[0].column - w[1].column)):
            points = self._bow(a, b)
            color = self.color(a)
            s.line(points, PAPER, 5.4)
            s.line(points, WIRE[color], 3)
        for a, b in self.b.wires:
            for h in (a, b):
                s.circle(*self.hole(h), 3.6, WIRE[self.color(a)], INK, 0.9)

    def _bow(self, a: Hole, b: Hole) -> list[tuple[float, float]]:
        """A wire along a row is drawn as a bow, so that it does not hide the holes it passes."""
        (x0, y0), (x1, y1) = self.hole(a), self.hole(b)
        level = abs(y0 - y1) < 2.5 * STEP and abs(x1 - x0) > 1.5 * STEP
        high = (0.35 + 0.035 * abs(a.column - b.column)) * STEP * (-1 if a.row in TOP + "fgh" or a.row[0] == "T"
                                                                   else 1) if level else 0.0
        if not level:
            return [(x0, y0), (x1, y1)]
        out = []
        for i in range(17):
            t = i / 16
            out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t + high * 4 * t * (1 - t)))
        return out

    def parts(self) -> str:
        s = self.base()
        for a, b in self.b.wires:                       # what is there already, faint
            s.line(self._bow(a, b), "#dcd8cb", 2.4)
        for p in self.b.parts:
            self._part(s, p)
        self._leads(s)
        self._labels(s)
        return s.render()

    def _part(self, s: Svg, p: dict) -> None:
        holes = pin_holes(p)
        kind = p["kind"]
        x0, y0, x1, y1 = body(p)
        (left, top), (right, bottom) = self.at(x0, y0), self.at(x1, y1)
        if kind == "teensy":
            self._teensy(s, holes, left, top, right, bottom)
            return
        if kind.startswith("dip"):
            s.rect(left, top + 5, right - left, bottom - top - 10, "#3a4048", INK, 1.2, 3)
            for name, h in holes.items():
                s.circle(*self.hole(h), 3.2, "#c9ced4", INK, 1)
            x, y = self.hole(holes["1"])
            s.circle(x - 1, y - 11, 2.4, PAPER, None)   # the dot at pin 1
            s.text((left + right) / 2, (top + bottom) / 2 - 7, p["id"], 11, PAPER, "middle", True)
            s.text((left + right) / 2, (top + bottom) / 2 + 7, p["value"], 9.5 if kind != "dip4" else 8, PAPER,
                   "middle")
            return
        points = [self.hole(h) for h in holes.values()]
        if kind == "to92":
            s.rect(left, top, right - left, bottom - top, "#3a4048", INK, 1.2, 8)
            for (x, y), name in zip(points, holes):
                s.circle(x, y, 3.2, "#c9ced4", INK, 1)
            s.text((left + right) / 2, bottom + 8, f"{p['id']} {p['value']}", 9.5, INK, "middle", True, halo=True)
            return
        s.line(points, "#7d858e", 2)
        for x, y in points:
            s.circle(x, y, 3, "#c9ced4", INK, 1)
        cx, cy = (left + right) / 2, (top + bottom) / 2
        if kind == "electrolytic":
            s.circle(cx, cy, (right - left) / 2, "#2f5f9b", INK, 1.2)
            x, y = points[0]
            low = max(py for _, py in points) > cy + 1  # the plus hole is not on the middle line
            s.text(x + (9 if low else -1), y - (0 if low else 11), "+", 14, PAPER, "middle", True)
            for px, py in points:
                s.circle(px, py, 2.4, "#c9ced4", None)
            s.text(cx, cy + (18 if low else 11), p["id"], 10, PAPER, "middle", True)
            if not low:
                s.text(cx, cy + 21, f"{p['value']}F".replace("u", "µ"), 8.5, PAPER, "middle")
            return
        if kind.startswith("diode"):
            s.rect(left, top, right - left, bottom - top, "#4a4f57", INK, 1, 2)
            level = right - left > bottom - top
            x, y = points[1]                            # the ring marks the cathode
            if level:
                edge = right - 5 if x > cx else left + 2
                s.rect(edge, top, 3, bottom - top, "#e8e8e8", None)
            else:
                edge = bottom - 5 if y > cy else top + 2
                s.rect(left, edge, right - left, 3, "#e8e8e8", None)
        elif kind == "ceramic":
            s.rect(left, top, right - left, bottom - top, "#e8a33d", INK, 1, 5)
        elif p.get("stand"):
            s.circle(cx, cy, 6.4, "#cfe3f1", INK, 1.1)
        else:
            s.rect(left, top, right - left, bottom - top, "#cfe3f1", INK, 1, 3)

    def _labels(self, s: Svg) -> None:
        """Number and value of the small parts: on the body if they fit, otherwise at the first free place beside it."""
        taken = [self._frame(p) for p in self.b.parts]
        taken += [(x - 4, y - 4, x + 4, y + 4) for x, y in map(self.hole, self.b.pins.values())]
        for p in self.b.parts:
            if p["kind"] in ("teensy", "to92", "electrolytic") or p["kind"].startswith("dip"):
                continue
            left, top, right, bottom = self._frame(p)
            cx, cy, value = (left + right) / 2, (top + bottom) / 2, str(p["value"])
            value = f"{value}F".replace("u", "µ") if p["kind"] == "ceramic" else value
            ink = PAPER if p["kind"].startswith("diode") else INK
            texts = (f"{p['id']} {value}", p["id"])
            if p.get("stand"):                          # upright resistor: beside its long leg
                (_, y0), (_, y1) = (self.hole(h) for h in pin_holes(p).values())
                self._upright(s, cx + 10, (y0 + y1) / 2 + (4 if y1 < y0 else -4), p["id"], INK)
                continue
            level, long = right - left > bottom - top, max(right - left, bottom - top)
            inside = next((t for t in texts if text_width(t, 9, True) <= long - 3), None)
            if inside and level:
                s.text(cx, cy, inside, 9, ink, "middle", True)
            elif inside:
                self._upright(s, cx, cy, inside, ink)
            else:
                w = text_width(p["id"], 9, True) / 2
                spots = [(cx, top - 6), (cx, bottom + 7), (right + 4 + w, cy), (left - 4 - w, cy)]
                free = [(x, y) for x, y in spots if not any(x + w > a and x - w < c and y + 4 > b and y - 4 < d
                                                            for a, b, c, d in taken)]
                x, y = (free or spots)[0]
                taken.append((x - w, y - 5, x + w, y + 5))
                s.text(x, y, p["id"], 9, INK, "middle", True, halo=True)

    def _frame(self, p: dict) -> tuple[float, float, float, float]:
        x0, y0, x1, y1 = body(p)
        return *self.at(x0, y0), *self.at(x1, y1)

    @staticmethod
    def _upright(s: Svg, x: float, y: float, text: str, ink: str) -> None:
        s.add("text", text, x=x + 3.2, y=y, font_size=9, fill=ink, text_anchor="middle", font_weight="bold",
              transform=f"rotate(-90 {x + 3.2:.1f} {y:.1f})", paint_order="stroke" if ink == INK else None,
              stroke=PAPER if ink == INK else None, stroke_width=2.5 if ink == INK else None)

    def _teensy(self, s: Svg, holes: dict[str, Hole], left: float, top: float, right: float, bottom: float) -> None:
        s.rect(left - 8, top - 6, right - left + 16, bottom - top + 12, "#1f6b4a", INK, 1.2, 4)
        s.rect(left - 18, (top + bottom) / 2 - 12, 30, 24, "#c9ced4", INK, 1.2, 2)
        s.text(left + 18, (top + bottom) / 2, "USB", 9.5, PAPER, bold=True)
        s.text((left + right) / 2, (top + bottom) / 2, "U101 Teensy 4.1, in socket strips", 12, PAPER, "middle", True)
        for name, h in holes.items():
            x, y = self.hole(h)
            s.circle(x, y, 3, "#c9ced4", INK, 1)
            label = {"3V3a": "3V", "3V3b": "3V", "GND1": "G", "GND2": "G", "GND3": "G", "VIN": "5V"}.get(name, name)
            s.text(x, y + (12 if name in TEENSY_TOP else -12), label, 8.5, PAPER, "middle")

    def _leads(self, s: Svg) -> None:
        """Leads go straight out of the board, with their name outside."""
        for name, h in self.b.leads.items():
            upper = h.row in TOP or h.row[0] == "T"
            x, y = self.hole(h)
            edge = self.at(0, -3.8 if upper else 14.8)[1] + (-6 if upper else 6)
            color = WIRE[self.color(h)]
            s.line([(x, y), (x, edge)], PAPER, 5)
            s.line([(x, y), (x, edge)], color, 2.8)
            s.circle(x, y, 3.6, color, INK, 0.9)
            s.add("text", name, x=x + 3.7, y=edge + (-4 if upper else 4), font_size=10.5, fill=INK, font_weight="bold",
                  text_anchor=None if upper else "end",
                  transform=f"rotate(-90 {x + 3.7:.1f} {edge + (-4 if upper else 4):.1f})")
