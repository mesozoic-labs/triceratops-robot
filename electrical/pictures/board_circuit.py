"""Circuit diagrams of the two boards. The lines are drawn by hand here, so `problems` turns the drawing back into nets
and compares them with boards.yaml, pin by pin."""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Sequence

from electrical.boards import Board
from electrical.pictures.circuit import LONG, Point, Symbols
from electrical.pictures.svg import INK, PAPER, SOFT

SYMBOL = {"resistor": "resistor", "resistor1w": "resistor", "resistor2w": "resistor", "ceramic": "capacitor",
          "electrolytic": "capacitor",
          "diode": "diode", "diode1a": "diode"}


class NetCircuit(Symbols):
    def __init__(self, board: Board, width: float, height: float, title: str):
        super().__init__(width, height, title)
        self.b = board
        self.parts = {p["id"]: p for p in board.parts}
        self.lines: list[list[Point]] = []
        self.names: list[tuple[Point, str]] = []        # where the drawing names a net instead of drawing the line
        self.at: dict[str, list[Point]] = defaultdict(list)                     # a pin may be drawn twice

    def two(self, part: str, x: float, y: float, down: bool = False, flip: bool = False, below: bool = False,
            left: bool = False) -> None:
        """A part with two pins. `flip` puts pin 2 first. `below` and `left` say where its name stands."""
        p = self.parts[part]
        kind = SYMBOL[p["kind"]]
        if flip and kind == "diode":
            kind = "diode_back"
        end = self.symbol(kind, x, y, down)
        first, second = ("2", "1") if flip else ("1", "2")
        self.at[f"{part}.{first}"].append((x, y))
        self.at[f"{part}.{second}"].append(end)
        value = f"{p['value']}F" if kind == "capacitor" else f"{p['value']} Ω" if kind == "resistor" else p["value"]
        value = value.replace("uF", " µF").replace("nF", " nF").replace("k Ω", " kΩ")
        if down:
            side, anchor = (-13, "end") if left else (13, "start")
            self.s.text(x + side, y + LONG / 2 - 6, part, 11, INK, anchor, True)
            self.s.text(x + side, y + LONG / 2 + 7, value, 9.5, SOFT, anchor)
        else:
            self.s.text(x + LONG / 2, y + (18 if below else -15), f"{part}  {value}", 10, INK, "middle", True)
        if p["kind"] == "electrolytic":                 # plus sits at pin 1
            px, py = self.at[f"{part}.1"][-1]
            qx, qy = self.at[f"{part}.2"][-1]
            self.s.text(px + (qx - px) * 0.28 - (9 if down else 0), py + (qy - py) * 0.28 + (0 if down else 9), "+", 11,
                        INK, "middle", True)

    def line(self, *points: Point) -> None:
        self.lines.append(list(points))
        self.s.line(points, INK, 1.7)

    def net(self, x: float, y: float, name: str, way: str = "right") -> None:
        """Names the net at this place: ground and supply signs, leads off the board, links inside the drawing."""
        self.names.append(((x, y), name))
        s = self.s
        if name == "0V":
            s.line([(x, y), (x, y + 7)], INK, 1.7)
            for i, half in enumerate((9, 6, 3)):
                s.line([(x - half, y + 7 + 3.5 * i), (x + half, y + 7 + 3.5 * i)], INK, 1.7)
        elif name in ("5V", "24V", "3V3"):
            s.line([(x, y), (x, y - 7)], INK, 1.7)
            s.line([(x - 8, y - 7), (x + 8, y - 7)], INK, 2.2)
            s.text(x, y - 15, {"5V": "5 V", "24V": "24 V", "3V3": "3.3 V"}[name], 10, INK, "middle", True)
        elif any(name == n and f"lead.{lead}" in pins for n, pins in self.b.data["nets"].items()
                 for lead in self.b.leads) or name in self.inner:
            self.tag(x, y, self.inner.get(name, name), right=way == "right")
        else:
            raise ValueError(name)

    inner: dict[str, str] = {}

    def chip(self, x: float, y: float, wide: float, high: float, name: str, text: str, pins: dict[str, Point],
             labels: dict[str, str]) -> None:
        """A box with pins at its edge. `pins` gives PART.PIN -> place. One above or below the box gets a short lead."""
        s = self.s
        s.rect(x, y, wide, high, PAPER, INK, 1.8, 3)
        s.text(x + wide / 2, y + high / 2 - (6 if text else 0), name, 11.5, INK, "middle", True)
        s.text(x + wide / 2, y + high / 2 + 8, text, 9.5, SOFT, "middle")
        for pin, (px, py) in pins.items():
            self.at[pin].append((px, py))
            number, inside = pin.split(".")[1], labels.get(pin, "")
            if px <= x:
                s.text(x - 3, py - 6, number, 8.5, SOFT, "end")
                s.text(x + 4, py, inside, 9, INK)
            elif px >= x + wide:
                s.text(x + wide + 3, py - 6, number, 8.5, SOFT)
                s.text(x + wide - 4, py, inside, 9, INK, "end")
            else:
                up = py <= y
                edge = y if up else y + high
                s.line([(px, edge), (px, py)], INK, 1.7)
                s.text(px + 4, edge + (-6 if up else 7), number, 8.5, SOFT)
                s.text(px, edge + (9 if up else -8), inside, 9, INK, "middle")

    def comparator(self, x: float, y: float, name: str, plus: str, minus: str, out: str, plus_up: bool = True) -> None:
        """A comparator with an open output: it can only pull down. Tip at the right."""
        s = self.s
        s.polygon([(x, y - 24), (x, y + 24), (x + 44, y)], PAPER, INK, 1.8)
        s.text(x + 15, y, name, 10, INK, "middle", True)
        for pin, up in ((plus, plus_up), (minus, not plus_up)):
            yy = y - 12 if up else y + 12
            self.at[pin].append((x, yy))
            s.text(x + 5, yy, "+" if pin == plus else "−", 11, INK, "middle", True)
            s.text(x - 3, yy - 6, pin.split(".")[1], 8.5, SOFT, "end")
        self.at[out].append((x + 44, y))
        s.text(x + 46, y - 7, out.split(".")[1], 8.5, SOFT)

    def cross(self, *points: Point) -> None:
        for p in points:
            self.dot(*p)

    def problems(self) -> list[str]:
        """Compares the drawing with the nets of boards.yaml."""
        parent: dict[object, object] = {}

        def find(a: object) -> object:
            parent.setdefault(a, a)
            while parent[a] != a:
                a = parent[a]
            return a

        def on(p: Point, a: Point, b: Point) -> bool:
            """Whether p lies on the line from a to b."""
            return (min(a[0], b[0]) - 0.6 <= p[0] <= max(a[0], b[0]) + 0.6
                    and min(a[1], b[1]) - 0.6 <= p[1] <= max(a[1], b[1]) + 0.6
                    and abs((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])) < 40)

        marks: list[tuple[Point, object]] = [(p, ("pin", pin)) for pin, places in self.at.items() for p in places]
        marks += [(p, ("name", name)) for p, name in self.names]
        ends = [(line[i], ("line", n)) for n, line in enumerate(self.lines) for i in (0, -1)]
        for n, line in enumerate(self.lines):
            for a, b in zip(line, line[1:]):
                for p, what in marks + ends:
                    if on(p, a, b):
                        parent[find(what)] = find(("line", n))
        for i, (p, what) in enumerate(marks):           # pins and names that sit right on each other
            for q, other in marks[i + 1:]:
                if abs(p[0] - q[0]) < 0.6 and abs(p[1] - q[1]) < 0.6:
                    parent[find(what)] = find(other)
        nets = {name: {p for p in pins if not p.startswith("lead.")} for name, pins in self.b.data["nets"].items()}
        for name, pins in self.b.data["nets"].items():
            for pin in pins:
                if pin.startswith("lead.") and not any(n == name for _, n in self.names):
                    nets[name].add(pin)                 # a lead must be named somewhere
        of = {pin: name for name, pins in self.b.data["nets"].items() for pin in pins}
        out = []
        groups = defaultdict(set)
        for what in list(parent):
            groups[find(what)].add(what)
        seen = set()
        for members in groups.values():
            found = {of.get(x[1]) if x[0] == "pin" else x[1] for x in members if x[0] != "line"} - {None}
            seen |= {x[1] for x in members if x[0] == "pin"}
            if len(found) > 1:
                out.append(f"the drawing joins the nets {sorted(found)}")
        for name, pins in nets.items():
            if len(pins) < 2:
                continue
            where = {find(("pin", p)) for p in pins if p in self.at}
            where |= {find(("name", n)) for _, n in self.names if n == name}
            missing = sorted(p for p in pins if p not in self.at)
            if missing:
                out.append(f"{name}: {missing} not drawn")
            if len(where) > 1:
                out.append(f"{name} falls apart in the drawing")
        return out


def supervisor_circuit(b: Board, title: str) -> NetCircuit:
    c = NetCircuit(b, 1000, 800, title)
    c.inner = {"EN12": "EN12", "VREF": "VREF", "REF40": "REF40", "K2-": "K2-", "SUP": "VSUP", "BUS": "VBUS",
               "SUP80": "SUP80"}
    s = c.s

    # 1. watchdog: the heartbeat pumps the coil of K3
    y = 120
    s.text(8, 46, "1. Watchdog. Only a heartbeat that keeps changing pumps charge into C202 and holds K3.", 12, INK,
           bold=True)
    c.net(96, y, "HB", "left")
    c.two("R201", 110, y)
    c.line((96, y), (110, y))
    c.two("R202", 176, y + 14, down=True, left=True)
    c.chip(226, 92, 116, 148, "U201 L293D", "drivers 1 and 2",
           {"U201.2": (226, y), "U201.7": (226, y + 40), "U201.1": (226, y + 80), "U201.3": (342, y),
            "U201.6": (342, y + 40),
            "U201.16": (252, 81), "U201.8": (316, 81), "U201.4": (246, 240), "U201.5": (270, 240),
            "U201.12": (296, 240), "U201.13": (320, 240)},
           {"U201.2": "1A", "U201.7": "2A", "U201.1": "EN1,2", "U201.3": "1Y", "U201.6": "2Y", "U201.16": "VCC1",
            "U201.8": "VCC2"})
    c.line((154, y), (226, y))
    c.line((176, y), (176, y + 14))
    c.line((200, y), (200, y + 40), (226, y + 40))
    c.net(176, y + 58, "0V")
    c.net(252, 81, "5V")
    c.net(316, 81, "24V")
    c.line((246, 240), (246, 252), (320, 252), (320, 240))
    c.line((270, 240), (270, 252))
    c.line((296, 240), (296, 252))
    c.net(283, 252, "0V")
    c.two("R205", 356, y)
    c.two("R206", 356, y + 40, below=True)
    c.line((342, y), (356, y))
    c.line((342, y + 40), (356, y + 40))
    c.line((400, y), (424, y))
    c.line((400, y + 40), (412, y + 40), (412, y))
    c.two("C201", 424, y)
    c.line((468, y), (524, y))
    c.two("D201", 488, y + 22, down=True, flip=True)
    c.line((488, y), (488, y + 22))
    c.net(488, y + 66, "0V")
    c.two("D202", 524, y)
    c.line((568, y), (640, y))
    c.two("C202", 604, y + 22, down=True)
    c.line((604, y), (604, y + 22))
    c.net(604, y + 66, "0V")
    c.two("R207", 640, y)
    c.line((684, y), (800, y))
    c.two("D203", 740, y + 22, down=True, flip=True)
    c.line((740, y), (740, y + 22))
    c.net(740, y + 66, "0V")
    c.net(800, y, "K3+")
    s.text(806, y + 22, "to TH1 and the coil of K3", 10, SOFT)
    c.cross((176, y), (200, y), (412, y), (488, y), (604, y), (740, y), (270, 252), (296, 252))

    # 2. permit and over-voltage trip
    y = 200
    c.net(96, y, "PERMIT", "left")
    c.two("R203", 110, y)
    c.line((96, y), (110, y))
    c.line((154, y), (226, y))
    c.two("R204", 176, y + 30, down=True, left=True)
    c.line((176, y), (176, y + 30))
    c.net(176, y + 74, "0V")
    c.line((206, y), (206, y + 72))
    c.net(206, y + 72, "EN12")
    c.cross((176, y), (206, y))

    s.text(8, 326, "2. Over-voltage. A or B pulls EN12 low above the trip voltage.", 12, INK, bold=True)
    y = 386
    c.comparator(300, y, "A", "U202.7", "U202.6", "U202.1")
    c.comparator(300, y + 76, "B", "U202.5", "U202.4", "U202.2")
    c.net(262, y - 12, "VREF", "left")
    c.line((262, y - 12), (300, y - 12))
    c.net(262, y + 12, "SUP", "left")
    c.line((262, y + 12), (300, y + 12))
    c.net(262, y + 64, "VREF", "left")
    c.line((262, y + 64), (300, y + 64))
    c.net(262, y + 88, "BUS", "left")
    c.line((262, y + 88), (300, y + 88))
    c.line((344, y), (372, y), (372, y + 76), (344, y + 76))
    c.line((372, y + 38), (392, y + 38))
    c.net(392, y + 38, "EN12")
    c.cross((372, y + 38))

    # dividers and reference
    s.text(520, 326, "Sense dividers and reference. R7 and R8, 100 kΩ, sit at the bus.", 12, INK, bold=True)
    for x, lead, cap, upper, lower, inner in ((560, "BUS", "C208", "R215", "R216", "BUS80"),
                                              (720, "SUP", "C209", "R213", "R214", "")):
        c.net(x - 8, 366, lead, "left")
        c.line((x - 8, 366), (x + 62, 366))
        c.two(cap, x, 384, down=True, flip=True)
        c.line((x, 366), (x, 384))
        c.net(x, 428, "0V")
        c.two(upper, x + 62, 374, down=True)
        c.line((x + 62, 366), (x + 62, 374))
        c.two(lower, x + 62, 434, down=True)
        c.line((x + 62, 418), (x + 62, 434))
        c.net(x + 62, 478, "0V")
        c.cross((x, 366), (x + 62, 426))
        if lead == "SUP":
            c.line((x + 62, 426), (x + 72, 426))
            c.net(x + 72, 426, "SUP80")
    c.two("R208", 880, 372, down=True, flip=True)
    c.net(880, 372, "5V")
    c.line((880, 416), (880, 434))
    c.chip(858, 434, 44, 34, "U203", "", {"U203.K": (880, 434), "U203.A": (880, 479), "U203.REF": (902, 451)}, {})
    c.line((902, 451), (928, 451), (928, 420), (880, 420))
    c.line((928, 420), (938, 420))
    c.net(938, 420, "VREF")
    c.net(880, 479, "0V")
    c.cross((880, 420), (928, 420))

    # 3. release of K2
    s.text(8, 540, "3. Release of K2. K2 may close only when the bus is charged: C and D hold driver 3 off until then.",
           12, INK, bold=True)
    y = 604
    c.comparator(180, y, "C", "U202.9", "U202.8", "U202.14")
    c.comparator(180, y + 76, "D", "U202.11", "U202.10", "U202.13")
    c.net(150, y - 12, "BUS", "left")
    c.line((150, y - 12), (180, y - 12))
    c.net(150, y + 12, "SUP80", "left")
    c.line((150, y + 12), (180, y + 12))
    c.net(150, y + 64, "SUP", "left")
    c.line((150, y + 64), (180, y + 64))
    c.net(150, y + 88, "REF40", "left")
    c.line((150, y + 88), (180, y + 88))
    c.line((224, y), (252, y), (252, y + 76), (224, y + 76))
    c.line((252, y + 38), (400, y + 38))
    c.two("R209", 290, y - 16, down=True, flip=True)
    c.net(290, y - 16, "5V")
    c.line((290, y + 28), (290, y + 38))
    c.two("C206", 330, y + 50, down=True)
    c.line((330, y + 38), (330, y + 50))
    c.net(330, y + 94, "0V")
    c.chip(400, y + 8, 96, 84, "U201", "driver 3",
           {"U201.9": (400, y + 38), "U201.10": (400, y + 74), "U201.15": (448, y + 103), "U201.11": (496, y + 38)},
           {"U201.9": "EN3,4", "U201.10": "3A", "U201.15": "4A", "U201.11": "3Y"})
    c.line((400, y + 74), (386, y + 74), (386, y + 84))
    c.net(386, y + 84, "0V")
    c.net(448, y + 103, "0V")
    c.line((496, y + 38), (560, y + 38))
    c.net(560, y + 38, "K2-")
    s.text(566, y + 60, "to the coil of K2", 10, SOFT)
    c.cross((252, y + 38), (290, y + 38), (330, y + 38), (530, y + 38))

    # 40 V reference, with R212 for a little hysteresis
    c.net(676, y - 12, "VREF", "left")
    c.line((676, y - 12), (690, y - 12))
    c.two("R210", 690, y - 12)
    c.line((734, y - 12), (830, y - 12))
    c.two("R211", 760, y + 4, down=True)
    c.line((760, y - 12), (760, y + 4))
    c.net(760, y + 48, "0V")
    c.two("C210", 812, y + 4, down=True, flip=True)
    c.line((812, y - 12), (812, y + 4))
    c.net(812, y + 48, "0V")
    c.net(830, y - 12, "REF40")
    c.two("R212", 580, y + 88, below=True, flip=True)
    c.line((530, y + 38), (530, y + 88), (580, y + 88))
    c.line((624, y + 88), (644, y + 88))
    c.net(644, y + 88, "REF40")
    c.cross((760, y - 12), (812, y - 12))

    # supply of the chips
    s.text(700, y + 82, "Supply of the chips", 12, INK, bold=True)
    for x, part, name in ((716, "C204", "5V"), (776, "C207", "5V"), (836, "C205", "24V"), (896, "C203", "24V")):
        c.two(part, x, y + 122, down=True, flip=part == "C205")
        c.net(x, y + 122, name)
        c.net(x, y + 166, "0V")
    c.chip(946, y + 133, 44, 22, "U202", "", {"U202.3": (968, y + 122), "U202.12": (968, y + 166)}, {})
    c.net(968, y + 122, "5V")
    c.net(968, y + 166, "0V")
    return c


def controller_circuit(b: Board, title: str) -> NetCircuit:
    c = NetCircuit(b, 1000, 880, title)
    s = c.s
    x0, x1, foot = 480, 630, 824
    left = {"2": 96, "3": 206, "14": 316, "15": 420, "24": 520, "25": 608, "26": 696, "27": 784}
    right = {"7": 96, "8": 126, "6": 156, "4": 320, "5": 348, "22": 396, "23": 424, "10": 472, "11": 500, "12": 528,
             "13": 556, "9": 584,
             "VIN": 660, "3V3a": 720, "3V3b": 742}
    words = {"2": "stop request", "3": "contactor feedback", "14": "bus voltage", "15": "bus current",
             "24": "thermistor 1", "25": "thermistor 2",
             "26": "thermistor 3", "27": "thermistor 4", "7": "red", "8": "green", "6": "fan", "4": "heartbeat",
             "5": "permit", "22": "CAN TX",
             "23": "CAN RX", "10": "CS", "11": "MOSI", "12": "MISO", "13": "SCK", "9": "DRDY", "VIN": "5 V",
             "3V3a": "3.3 V", "3V3b": "3.3 V"}
    pins = {f"U101.{p}": (x0, y) for p, y in left.items()} | {f"U101.{p}": (x1, y) for p, y in right.items()}
    pins |= {"U101.GND1": (520, foot), "U101.GND2": (555, foot), "U101.GND3": (590, foot)}
    c.chip(x0, 70, x1 - x0, foot - 70, "U101", "Teensy 4.1", pins, {f"U101.{p}": t for p, t in words.items()})

    def up(part: str, x: float, y: float) -> None:      # from the line at y up to 3.3 V
        c.two(part, x, y - 56, down=True, flip=True)
        c.line((x, y - 12), (x, y))
        c.net(x, y - 56, "3V3")
        c.dot(x, y)

    def down(part: str, x: float, y: float, flip: bool = False) -> None:
        c.two(part, x, y + 10, down=True, flip=flip)
        c.line((x, y), (x, y + 10))
        c.net(x, y + 54, "0V")
        c.dot(x, y)

    # two 24 V inputs through optocouplers
    for y, lead, series, opto, pull in ((96, "STOP", "R101", "U102", "R103"), (206, "FB", "R102", "U103", "R104")):
        c.net(80, y, lead, "left")
        c.line((80, y), (96, y))
        c.two(series, 96, y, flip=True)
        c.line((140, y), (200, y))
        c.chip(200, y - 16, 84, 66, opto, "PC817", {f"{opto}.1": (200, y), f"{opto}.2": (200, y + 34),
                                                    f"{opto}.4": (284, y), f"{opto}.3": (284, y + 34)}, {})
        for x, edge in ((184, 200), (300, 284)):
            c.line((edge, y + 34), (x, y + 34), (x, y + 42))
            c.net(x, y + 42, "0V")
        c.line((284, y), (x0, y))
        up(pull, 390, y)

    # bus voltage and bus current
    y = 316
    c.net(80, y, "VBUS", "left")
    c.line((80, y), (x0, y))
    down("R105", 130, y)
    down("C101", 230, y, flip=True)
    up("D101", 390, y)
    y = 420
    c.net(80, y, "IBUS", "left")
    c.line((80, y), (130, y))
    c.two("R106", 130, y)
    c.line((174, y), (x0, y))
    down("C102", 230, y)

    # thermistors
    for i, y in enumerate((520, 608, 696, 784), start=1):
        c.net(80, y, f"T{i}", "left")
        c.line((80, y), (210, y))
        up(f"R11{i}", 130, y)
        c.two(f"R12{i}", 210, y)
        c.line((254, y), (x0, y))
        down(f"C11{i}", 310, y)
        up(f"D11{i}", 390, y)

    # lamps and fan. The fan signal goes through the driver twice, so that high means on
    c.chip(700, 78, 100, 126, "U104", "ULN2803A", {"U104.1": (700, 96), "U104.3": (700, 126), "U104.7": (700, 156),
                                                   "U104.5": (700, 186),
                                                   "U104.18": (800, 96), "U104.16": (800, 126), "U104.12": (800, 156),
                                                   "U104.14": (800, 186),
                                                   "U104.9": (750, 215)}, {})
    c.net(750, 215, "0V")
    for y in (96, 126, 156):
        c.line((x1, y), (700, y))
    for y, name in ((96, "LAMP_R"), (126, "LAMP_G"), (186, "FAN")):
        c.line((800, y), (830, y))
        c.net(830, y, name)
    c.line((800, 156), (816, 156), (816, 244), (684, 244), (684, 186), (700, 186))
    c.two("R107", 830, 244)
    c.line((816, 244), (830, 244))
    c.line((874, 244), (894, 244))
    c.net(894, 244, "3V3")
    c.dot(816, 244)

    # signals that go straight out
    for y, name in ((320, "HB"), (348, "PERMIT"), (396, "CAN_TX"), (424, "CAN_RX"), (472, "CS"), (500, "MOSI"),
                    (528, "MISO"), (556, "SCK"), (584, "DRDY")):
        c.line((x1, y), (690, y))
        c.net(690, y, name)
    for y, text in ((334, "to the supervisor board"), (410, "to the CAN transceiver U3"),
                    (528, "to the load-cell amplifier U5")):
        s.text(800, y, text, 10.5, SOFT)
    c.line((x1, 660), (690, 660))
    c.net(690, 660, "5V")
    s.text(710, 652, "from XV", 10.5, SOFT)
    c.line((x1, 720), (690, 720))
    c.line((x1, 742), (660, 742), (660, 720))
    c.net(690, 720, "3V3")
    c.dot(660, 720)
    s.text(710, 712, "leads 3V3_CAN, 3V3_ADC, 3V3_CUR", 10.5, SOFT)
    c.line((520, foot), (520, foot + 12), (590, foot + 12), (590, foot))
    c.line((555, foot), (555, foot + 12))
    c.dot(555, foot + 12)
    c.net(555, foot + 12, "0V")
    s.text(610, foot + 22, "leads 0V, 0V2, 0V_CAN, 0V_ADC, 0V_CUR", 10.5, SOFT)
    return c
