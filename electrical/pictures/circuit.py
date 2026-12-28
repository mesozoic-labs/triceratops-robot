# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Circuit diagrams of the box. A line between two symbols is one wire of wiring.yaml: it is looked up by its two ends,
so a drawing that shows a connection the data does not have cannot be made."""

from __future__ import annotations

from collections.abc import Sequence

from electrical.netlist import Wiring, split
from electrical.pictures.svg import INK, PAPER, SOFT, Svg

LONG = 44                           # px between the two pins of a symbol
LETTERS = (11.0, 12.0, 11.5)        # px of the terminals, of the wires' numbers and of the notes in the drawings below
Point = tuple[float, float]
# Symbols that can stand between two terminals of a device.
KIND = {"fuse": "fuse", "resistor": "resistor", "lamp": "lamp", "voltmeter": "voltmeter", "current_sensor": "sensor",
        "capacitor": "capacitor", "bridge": "diode", "thermal": "nc", "clamp": "clamp", "two_nc": "nc", "one_no": "no"}


class Symbols:
    """Symbols on a canvas. (x, y) is the first pin; the second is LONG to the right, or below if `down`."""

    def __init__(self, width: float, height: float, title: str):
        self.s = Svg(width, height, title)
        self.s.text(8, 18, title, 15, bold=True)
        self.pins: dict[str, Point] = {}
        self.note = 10.0

    def symbol(self, kind: str, x: float, y: float, down: bool = False) -> Point:
        s = self.s
        at = (lambda u, v: (x - v, y + u)) if down else (lambda u, v: (x + u, y + v))
        box = lambda u0, v0, u1, v1: [at(u0, v0), at(u1, v0), at(u1, v1), at(u0, v1)]                     # noqa: E731
        if kind in ("no", "nc"):
            s.line([at(0, 0), at(11, 0)], INK, 1.8)
            s.line([at(33, 0), at(LONG, 0)], INK, 1.8)
            if kind == "no":
                s.line([at(11, 0), at(32, -11)], INK, 1.8)
            else:
                s.line([at(33, 0), at(33, -10)], INK, 1.8)
                s.line([at(11, 0), at(36, -8)], INK, 1.8)
        elif kind in ("fuse", "resistor", "coil", "sensor", "clamp"):
            s.line([at(0, 0), at(LONG, 0)], INK, 1.8)
            half = {"coil": 9, "clamp": 12, "sensor": 11}.get(kind, 6)
            s.polygon(box(8, -half, 36, half), PAPER, INK, 1.8)
            if kind == "fuse":
                s.line([at(8, 0), at(36, 0)], INK, 1.2)
            elif kind == "coil":
                s.line([at(17, -9), at(27, 9)], INK, 1.2)
            elif kind == "sensor":
                s.text(*at(22, 0), "A", 12, INK, "middle", True)
            elif kind == "clamp":                       # the ideal diode in the plus line
                s.polygon([at(16, -6), at(16, 6), at(26, 0)], INK)
                s.line([at(26, -6), at(26, 6)], INK, 1.8)
        elif kind in ("lamp", "voltmeter"):
            s.line([at(0, 0), at(LONG, 0)], INK, 1.8)
            s.circle(*at(22, 0), 10, PAPER, INK, 1.8)
            if kind == "lamp":
                s.line([at(15, -7), at(29, 7)], INK, 1.5)
                s.line([at(15, 7), at(29, -7)], INK, 1.5)
            else:
                s.text(*at(22, 0), "V", 12, INK, "middle", True)
        elif kind == "diode":
            s.line([at(0, 0), at(LONG, 0)], INK, 1.8)
            s.polygon([at(15, -7), at(15, 7), at(28, 0)], PAPER, INK, 1.8)
            s.line([at(28, -8), at(28, 8)], INK, 2)
        elif kind == "diode_back":                      # points to the first pin
            s.line([at(0, 0), at(LONG, 0)], INK, 1.8)
            s.polygon([at(29, -7), at(29, 7), at(16, 0)], PAPER, INK, 1.8)
            s.line([at(16, -8), at(16, 8)], INK, 2)
        elif kind == "capacitor":
            s.line([at(0, 0), at(19, 0)], INK, 1.8)
            s.line([at(25, 0), at(LONG, 0)], INK, 1.8)
            for u in (19, 25):
                s.line([at(u, -10), at(u, 10)], INK, 2.4)
        else:
            raise ValueError(kind)
        return at(LONG, 0)

    def dot(self, x: float, y: float) -> None:
        self.s.circle(x, y, 3, INK, None)

    def tag(self, x: float, y: float, text: str, right: bool = True, sub: str = "") -> None:
        """An arrow-shaped label where the line goes on in another drawing."""
        wide = 7.2 * len(text) + 16
        w = wide if right else -wide
        tip = 8 if right else -8
        self.s.polygon([(x, y), (x + tip, y - 11), (x + w, y - 11), (x + w, y + 11), (x + tip, y + 11)], "#eef4fb",
                       SOFT, 1.2)
        self.s.text(x + (w + tip) / 2, y, text, 11, INK, "middle", True)
        if sub:
            self.s.text(x + (w + tip) / 2, y + 19, sub, self.note, SOFT, "middle")


class WireCircuit(Symbols):
    """A diagram whose lines are wires of wiring.yaml."""

    def __init__(self, w: Wiring, width: float, height: float, title: str,
                 letters: tuple[float, float, float] = (8.5, 9.5, 10.0)):
        """`letters`: how large the names of the terminals, the numbers of the wires and the notes are, in px."""
        super().__init__(width, height, title)
        self.w = w
        self.small, self.number, self.note = letters
        self.drawn: set[int] = set()
        self.ends = {frozenset((x.start, x.end)): x.id for x in w.wires.values()}
        self.s.text(8, 38, "Drawn without power. The blue numbers are the wires, the small grey ones the terminals.",
                    11, SOFT)

    def part(self, first: str, second: str, x: float, y: float, down: bool = False, kind: str = "", note: str = "",
             name: str = "",
             above: bool = True) -> Point:
        """A symbol between two terminals of one device, for example K1.21 and K1.22."""
        device, a = split(first)
        other, b = split(second)
        assert device == other and {a, b} <= set(self.w.terminals(device)), (first, second)
        kind = kind or self._kind(device, a, b)
        end = self.symbol(kind, x, y, down)
        self.pins[first], self.pins[second] = (x, y), end
        s = self.s
        if down:
            s.text(x + 14, y + LONG / 2 - (6 if note else 0), name or device, 12, INK, bold=True)
            if note:
                s.text(x + 14, y + LONG / 2 + 8, note, self.note, SOFT)
            s.text(x - 4, y - 1, a, self.small, SOFT, "end")
            s.text(x - 4, y + LONG + 1, b, self.small, SOFT, "end")
        else:
            s.text(x + LONG / 2, y - 21 if above else y + 19, name or device, 12, INK, "middle", True)
            if note:
                s.text(x + LONG / 2, y + 21 if above else y + 32, note, self.note, SOFT, "middle")
            wide = kind in ("coil", "lamp", "sensor")
            s.text(x + (3 if wide else 4.5), y + 8, a, self.small, SOFT, "end" if wide else "middle")
            s.text(x + LONG - (3 if wide else 4.5), y + 8, b, self.small, SOFT, "start" if wide else "middle")
        return end

    def _kind(self, device: str, a: str, b: str) -> str:
        for p, q, what in self.w.inside(device):
            if {p, q} == {f"{device}.{a}", f"{device}.{b}"} and what in ("no", "nc", "coil", "quick", "slow"):
                return "no" if what in ("quick", "slow") else what
        return KIND[self.w.devices[device]["kind"]]

    def pin(self, end: str, x: float, y: float) -> None:
        assert split(end)[1] in self.w.terminals(split(end)[0]), end
        self.pins[end] = (x, y)

    def wire(self, a: str, b: str, *via: Point, label: Point | None = None) -> None:
        """The wire between two terminals. `via` are its corners; without them the line must be straight."""
        number = self.ends.get(frozenset((a, b)))
        if number is None:
            raise ValueError(f"wiring.yaml has no wire from {a} to {b}")
        points = [self.pins[a], *via, self.pins[b]]
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            assert abs(x0 - x1) < 0.6 or abs(y0 - y1) < 0.6, (a, b, points)
        self.s.line(points, INK, 1.8)
        self.drawn.add(number)
        if label is None:                               # beside the middle of the longest piece
            (x0, y0), (x1, y1) = max(zip(points, points[1:]), key=lambda p: abs(p[0][0] - p[1][0])
                                     + abs(p[0][1] - p[1][1]))
            label = ((x0 + x1) / 2, (y0 + y1) / 2 - 7) if abs(y0 - y1) < 0.6 else (x0 + 13, (y0 + y1) / 2)
        self.s.text(*label, str(number), self.number, "#1d63c4", "middle", halo=True)

    def bar(self, device: str, x0: float, y0: float, x1: float, y1: float, text: str = "") -> None:
        """A distribution block: everything on the thick line is joined."""
        self.s.line([(x0, y0), (x1, y1)], INK, 5)
        if not text:
            return
        if abs(y0 - y1) < 1:
            self.s.text(x0, y0 + 17, f"{device}: {text}", 11, INK, bold=True)
        else:
            self.s.text(x0, y0 - 12, f"{device}: {text}", 11, INK, "start" if x0 < 300 else "end", True)


def stop_circuit(w: Wiring, title: str) -> WireCircuit:
    """The stop circuit as a ladder: 24 V plus at the left, minus at the right."""
    c = WireCircuit(w, 1000, 884, title, LETTERS)
    s, left, right = c.s, 62, 940
    c.bar("XD2", left, 82, left, 846, "24 V +")
    c.bar("XD3", right, 82, right, 736, "24 V −")

    def row(y: float, start: str, parts: Sequence[tuple], end: str, xs: Sequence[float]) -> None:
        """One current path: the wires between the parts are looked up."""
        c.pin(start, *(c.pins.get(start) if start in c.pins else (left, y)))
        before = start
        for (first, second, *more), x in zip(parts, xs):
            note, kind = (more + ["", ""])[:2]
            c.part(first, second, x, y, note=note, kind=kind)
            c.wire(before, first)
            before = second
        if end not in c.pins:
            c.pin(end, right, y)
        c.wire(before, end)

    # supply of the stop relay
    y = 106
    c.pin("XD2.1", left, y)
    c.pin("XD3.2", right, y)
    s.rect(420, y - 15, 170, 30, PAPER, INK, 1.8, 3)
    s.text(505, y, "KS stop relay", 12, INK, "middle", True)
    s.text(426, y + 7, "A1", c.small, SOFT)
    s.text(584, y + 7, "A2", c.small, SOFT, "end")
    c.pin("KS.A1", 420, y)
    c.pin("KS.A2", 590, y)
    c.wire("XD2.1", "KS.A1")
    c.wire("KS.A2", "XD3.2")

    # the two channels. The input circuits of the relay stand as labels at both ends
    for y, a, b, first, second, xs, k in ((176, "S11", "S12", "11", "12", ("1", "2", "3"), ("11", "14")),
                                          (246, "S21", "S22", "21", "22", ("4", "5", "6"), ("21", "24"))):
        c.tag(150, y, f"KS {a}", right=False)
        c.pin(f"KS.{a}", 150, y)
        c.pins[f"KS.{b}"] = (850, y)
        for terminal, x in zip(xs, (210, 394, 578)):
            c.pin(f"XS.{terminal}", x, y)
        c.part(f"S0.{first}", f"S0.{second}", 270, y, note="first stop button")
        c.part(f"S1.{first}", f"S1.{second}", 454, y, note="second stop button")
        c.part(f"K3.{k[0]}", f"K3.{k[1]}", 660, y, note="supervisor relay")
        c.tag(850, y, f"KS {b}")
        chain = [f"KS.{a}", f"XS.{xs[0]}", f"S0.{first}", None, f"S0.{second}", f"XS.{xs[1]}", f"S1.{first}", None,
                 f"S1.{second}",
                 f"XS.{xs[2]}", f"K3.{k[0]}", None, f"K3.{k[1]}", f"KS.{b}"]
        for p, q in zip(chain, chain[1:]):
            if p and q:                                 # the last number stands right of the line to START
                c.wire(p, q, label=(812, y - 7) if q.startswith("KS") else None)
        for terminal, x in zip(xs, (210, 394, 578)):
            s.circle(x, y, 3.6, PAPER, INK, 1.5)
            s.text(x, y + 14, f"XS.{terminal}", c.small, SOFT, "middle")

    # start and feedback loop. It is fed from channel 1, behind the contact of K3
    y = 316
    c.pin("KS.S34", 850, y)
    c.tag(850, y, "KS S34")
    c.part("S2.3", "S2.4", 240, y, note="START")
    c.wire("K3.14", "S2.3", (770, 176), (770, 282), (120, 282), (120, y), label=(580, 275))
    c.dot(770, 176)
    row(y, "S2.4", [("K1.21", "K1.22", "mirror contact"), ("K2.21", "K2.22", "mirror contact"), ("K5.41", "K5.42", "")],
        "KS.S34", (390, 540, 690))

    # coils
    row(396, "XD2.4", [("K3.31", "K3.34", ""), ("KS.37", "KS.38", "opens after the delay"),
                       ("K1.A1", "K1.A2", "contactor 1")], "XD3.5", (180, 400, 640))
    c.pin("SUP.K2-", 800, 476)
    c.tag(800, 476, "SUP K2-", sub="closes when charged")
    row(476, "XD2.5", [("K3.41", "K3.44", ""), ("KS.47", "KS.48", "opens after the delay"),
                       ("K5.31", "K5.34", "holds itself"),
                       ("K2.A1", "K2.A2", "contactor 2")], "SUP.K2-", (180, 310, 480, 640))
    c.pin("KS.23", 480, 546)
    c.part("KS.23", "KS.24", 480, 546, note="opens at once")
    c.wire("K5.31", "KS.23", (458, 476), (458, 546), label=(444, 512))
    c.dot(458, 476)
    c.wire("KS.24", "K5.34", (560, 546), (560, 476), label=(546, 512))
    c.dot(560, 476)
    c.pin("K5.A1", 640, 546)
    c.part("K5.A1", "K5.A2", 640, 546, note="precharge relay")
    c.pin("XD3.6", right, 546)
    c.wire("K2.A1", "K5.A1", (600, 476), (600, 546), label=(586, 512))
    c.dot(600, 476)
    c.wire("K5.A2", "XD3.6")

    # supervisor relay
    y = 616
    c.pin("SUP.K3+", 330, y)
    c.tag(330, y, "SUP K3+", right=False, sub="supervisor board")
    c.part("TH1.1", "TH1.2", 440, y, note="85 °C")
    c.part("K3.A1", "K3.A2", 640, y, note="supervisor relay")
    c.pin("XD3.4", right, y)
    c.wire("SUP.K3+", "TH1.1")
    c.wire("TH1.2", "K3.A1")
    c.wire("K3.A2", "XD3.4")

    # signals to the Teensy, and lamps
    ends = {"IO.STOP": "IO STOP", "IO.FB": "IO FB", "IO.LAMP_R": "IO LAMP_R", "IO.LAMP_G": "IO LAMP_G"}
    for y, end in zip((686, 756, 816), ("IO.STOP", "IO.FB", "IO.LAMP_R")):
        c.pin(end, 760, y)
        c.tag(760, y, ends[end])
    row(686, "XD2.7", [("KS.13", "KS.14", "opens at once")], "IO.STOP", (400,))
    row(756, "XD2.8", [("K1.13", "K1.14", ""), ("K2.13", "K2.14", "")], "IO.FB", (330, 480))
    c.pin("IO.LAMP_G", 760, 862)
    c.tag(760, 862, "IO LAMP_G")
    row(816, "XD2.6", [("H1.X1", "H1.X2", "")], "IO.LAMP_R", (480,))
    c.part("H2.X1", "H2.X2", 480, 862)
    c.wire("H1.X1", "H2.X1", (440, 816), (440, 862), label=(428, 840))
    c.dot(440, 816)
    c.wire("H2.X2", "IO.LAMP_G")
    return c


def main_circuit(w: Wiring, title: str) -> WireCircuit:
    """The 48 V side: supply and contactors above, the bus of the drives below, the 0 V star point between them."""
    c = WireCircuit(w, 1000, 716, title, LETTERS)
    s, y, zero, bus = c.s, 170, 392, 662

    def box(x: float, top: float, wide: float, high: float, name: str, text: str,
            pins: dict[str, tuple[float, float, str]]) -> None:
        s.rect(x, top, wide, high, PAPER, INK, 1.8, 3)
        s.text(x + wide / 2, top + high / 2 - 7, name, 12, INK, "middle", True)
        s.text(x + wide / 2, top + high / 2 + 9, text, c.note, SOFT, "middle")
        for end, (px, py, anchor) in pins.items():
            c.pin(end, px, py)
            dx, dy = {"start": (5, 0), "end": (-5, 0), "middle": (0, -9)}[anchor]
            s.text(px + dx, py + dy, split(end)[1], c.small, SOFT, anchor)

    # supply
    box(8, 146, 70, 346, "PS1", "supply", {"PS1.+": (78, y, "end"), "PS1.-": (78, zero, "end"),
                                           "PS1.EARTH": (78, 474, "end")})
    c.part("F1.1", "F1.2", 106, y, note="15 A")
    for device, x in (("K1", 194), ("K2", 424)):
        for i, (a, b) in enumerate((("1", "2"), ("3", "4"), ("5", "6"))):
            c.part(f"{device}.{a}", f"{device}.{b}", x + 70 * i, y)
    c.part("U1.IP+", "U1.IP-", 676, y, note="to IO IBUS")
    box(770, 128, 160, 122, "U2 regen clamp", "ideal diode and brake",
        {"U2.IN+": (770, y, "start"), "U2.OUT+": (930, y, "end"), "U2.IN-": (792, 250, "middle"),
         "U2.OUT-": (824, 250, "middle"),
         "U2.BR1": (862, 250, "middle"), "U2.BR2": (906, 250, "middle")})
    c.part("R2.1", "R2.2", 862, 300, note="2 Ω")
    c.pin("XD1.F", 972, y)
    for a, b in (("PS1.+", "F1.1"), ("F1.2", "K1.1"), ("K1.2", "K1.3"), ("K1.4", "K1.5"), ("K1.6", "K2.1"),
                 ("K2.2", "K2.3"), ("K2.4", "K2.5"),
                 ("U1.IP-", "U2.IN+"), ("U2.OUT+", "XD1.F")):
        c.wire(a, b)
    c.wire("K2.6", "U1.IP+", label=(624, y - 7))
    c.wire("U2.BR1", "R2.1", label=(850, 282))
    c.wire("U2.BR2", "R2.2", label=(918, 282))

    # precharge around K2
    c.part("K5.11", "K5.14", 410, 80, note="precharge relay")
    c.part("K5.21", "K5.24", 482, 80)
    c.part("R1.1", "R1.2", 564, 80, note="22 Ω")
    c.wire("K1.6", "K5.11", (378, 80))
    c.wire("K5.14", "K5.21")
    c.wire("K5.24", "R1.1")
    c.wire("R1.2", "K2.6")
    for x, yy in ((378, y), (608, y), (608, 80), (396, y), (396, 246)):
        c.dot(x, yy)

    # 0 V star point
    c.bar("XD0", 110, zero, 934, zero)
    s.text(420, zero - 13, "XD0: 0 V star point", 11, INK, bold=True)
    c.pin("XD0.F", 110, zero)
    c.wire("PS1.-", "XD0.F")
    for end, x in (("XD0.4", 396), ("XD0.8", 690), ("XD0.2", 792), ("XD0.3", 824), ("XD0.7", 912), ("XD0.1", 150),
                   ("XD0.6", 300), ("XD0.5", 856)):
        c.pin(end, x, zero)
    c.part("D1.+", "D1.-", 396, 246, down=True, kind="diode_back", note="against a swapped supply")
    c.wire("K2.1", "D1.+", (396, y))
    c.wire("D1.-", "XD0.4")
    c.part("R8.1", "R8.2", 432, 246, name="R8 100 kΩ")
    c.wire("D1.+", "R8.1")
    c.pin("SUP.VSUP", 514, 246)
    c.tag(514, 246, "SUP VSUP")
    c.wire("R8.2", "SUP.VSUP")
    c.wire("U2.IN-", "XD0.2", label=(779, 372))
    c.wire("U2.OUT-", "XD0.3", label=(837, 372))
    c.part("R3.1", "R3.2", 640, 246, down=True, note="1 kΩ")
    c.wire("R1.2", "R3.1", (640, 80), label=(653, 124))
    c.part("R4.2", "R4.1", 690, 340, note="1 kΩ")
    c.wire("R3.2", "R4.2", (640, 340))
    c.wire("R4.2", "XD0.8", label=(677, 368))
    c.dot(690, 340)
    c.pin("XD1.4", 972, 340)
    c.wire("R4.1", "XD1.4", label=(760, 333))

    # the other 0 V blocks
    for end, x, text in (("XD0.9", 420, "XD3"), ("XD0.10", 500, "XD4")):
        c.pin(end, x, zero)
        c.pin("XD3.1" if text == "XD3" else "XD4.1", x, zero + 44)
        s.line([(x - 22, zero + 44), (x + 22, zero + 44)], INK, 5)
        s.text(x, zero + 58, {"XD3": "XD3: 24 V −", "XD4": "XD4: 0 V logic"}[text], c.note, SOFT, "middle")
    c.wire("XD3.1", "XD0.9")
    c.wire("XD4.1", "XD0.10")

    # earth
    c.bar("PE", 110, 474, 250, 474)
    s.text(110, 490, "PE: earth stud", 11, INK, bold=True)
    c.pin("PE.a", 110, 474)
    c.pin("PE.b", 150, 474)
    c.wire("PS1.EARTH", "PE.a", label=(96, 466))
    c.wire("PE.b", "XD0.1")
    for end, x, other, text in (("PE.c", 210, "FRAME.stud", "frame"), ("PE.d", 246, "DOOR.stud", "door")):
        c.pin(end, x, 474)
        c.pin(other, x, 520)
        c.wire(end, other, label=(x + 13, 504))
        s.text(x, 529, text, c.note, SOFT, "middle")

    # bus of the drives
    c.bar("XD1", 972, y, 972, bus)
    c.bar("XD1", 410, bus, 972, bus)
    c.bar("XD1", 410, 592, 410, bus)
    s.text(560, bus + 18, "XD1: BUS +", 11, INK, bold=True)
    for end, x in (("XD1.1", 912), ("XD1.5", 856), ("XD1.6", 712), ("XD1.7", 572)):
        c.pin(end, x, bus)
    c.part("C1.-", "C1.+", 912, 500, down=True, note="4700 µF")
    c.wire("C1.-", "XD0.7")
    c.wire("XD1.1", "C1.+")
    for r, x, source, target, text in (("R6", 712, "XD1.6", "IO.VBUS", "IO VBUS"),
                                       ("R7", 572, "XD1.7", "SUP.VBUS", "SUP VBUS")):
        c.part(f"{r}.2", f"{r}.1", x, 578, down=True, note="100 kΩ")
        c.pin(target, x - 20, 540)
        c.tag(x - 20, 540, text, right=False)
        c.wire(source, f"{r}.1", label=(x + 13, 642))
        c.wire(f"{r}.2", target, (x, 540), label=(x + 13, 556))
    c.part("H3.-", "H3.+", 856, 580, down=True)
    s.text(838, 602, "BUS LIVE", c.note, SOFT, "end")
    c.wire("XD1.5", "H3.+", label=(843, 648))
    c.wire("H3.-", "XD0.5", label=(843, 500))

    # the output
    c.pin("XD1.2", 410, 592)
    c.part("F2.2", "F2.1", 336, 592, note="15 A")
    box(78, 578, 96, 50, "X1", "to the leg", {"X1.+": (174, 592, "end"), "X1.-": (174, 614, "end")})
    c.wire("XD1.2", "F2.1")
    c.wire("F2.2", "X1.+", label=(222, 585))
    c.wire("XD0.6", "X1.-", (300, 614), label=(222, 607))
    return c
