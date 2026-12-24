"""Block diagrams of the bench, the leg and the robot, and the layout of the CAN lines. Ratings come from the data."""

from __future__ import annotations

from collections.abc import Sequence

from electrical import calc
from electrical.netlist import Wiring
from electrical.pictures.box import wrap
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg

POWER, CONTROL, SIGNAL, CAN = "#d3222a", "#8d3fb0", "#1f9a48", "#1d63c4"
FILL = {"power": "#fdeeee", "stop": "#f5ecfa", "logic": "#ebf7ef", "outside": "#f4f5f7", "drive": "#fff6e0"}
Point = tuple[float, float]


class Blocks:
    def __init__(self, width: float, height: float, title: str):
        self.s = Svg(width, height, title)
        self.s.text(8, 18, title, 15, bold=True)
        self.box: dict[str, tuple[float, float, float, float]] = {}

    def block(self, name: str, x: float, y: float, w: float, h: float, title: str, text: str = "",
              kind: str = "logic") -> None:
        s = self.s
        self.box[name] = (x, y, w, h)
        s.rect(x, y, w, h, FILL[kind], INK, 1.4, 5)
        heads = wrap(title, w - 10, 12, True)
        lines = [line for part in text.split("\n") for line in wrap(part, w - 10, 10)] if text else []
        top = y + h / 2 - (len(heads) * 14 + len(lines) * 12.5) / 2 + 7
        for i, line in enumerate(heads):
            s.text(x + w / 2, top + 14 * i, line, 12, INK, "middle", True)
        for i, line in enumerate(lines):
            s.text(x + w / 2, top + 14 * len(heads) + 12.5 * i, line, 10, SOFT, "middle")

    def side(self, name: str, side: str, share: float = 0.5) -> Point:
        x, y, w, h = self.box[name]
        return {"left": (x, y + h * share), "right": (x + w, y + h * share), "top": (x + w * share, y),
                "bottom": (x + w * share, y + h)}[side]

    def link(self, a: Point, b: Point, color: str, text: str = "", via: Sequence[Point] = (), width: float = 2.4,
             both: bool = False,
             at: Point | None = None, anchor: str = "middle") -> None:
        points = [a, *via, b]
        self.s.arrow(points, color, width, 9, both)
        if text:
            if at is None:
                (x0, y0), (x1, y1) = max(zip(points, points[1:]), key=lambda p: abs(p[0][0] - p[1][0])
                                         + abs(p[0][1] - p[1][1]))
                at = ((x0 + x1) / 2, (y0 + y1) / 2 - 9)
            for i, line in enumerate(text.split("\n")):
                self.s.text(at[0], at[1] + 12 * i, line, 10, color, anchor, True, halo=True)

    def legend(self, x: float, y: float) -> None:
        for i, (color, text) in enumerate(((POWER, "48 V power"), (CONTROL, "stop circuit, 24 V"), (SIGNAL, "signals"),
                                           (CAN, "CAN"))):
            self.s.line([(x + 150 * i, y), (x + 150 * i + 26, y)], color, 3)
            self.s.text(x + 150 * i + 32, y, text, 10.5, INK)


def box_blocks(w: Wiring, setup: str, title: str, limits: dict[str, str]) -> str:
    """Bench or leg: the electronics box is the same, what hangs on it differs."""
    b = Blocks(1000, 560, title)
    s = b.s
    s.rect(182, 40, 610, 446, "#fbfbfc", FAINT, 1.4, 8, "7 5")
    s.text(192, 474, "electronics box", 11, SOFT)
    leg = setup == "leg"
    amps = {d: f"{w.devices[d]['amps']} A" for d in ("F1", "F2", "F3", "F4")}
    b.block("PS1", 12, 62, 142, 76, "Bench supply", limits["supply"], "outside")
    b.block("K", 206, 62, 164, 76, "Contactors K1, K2", f"fuse F1 {amps['F1']}, precharge K5 with 22 Ω", "power")
    b.block("U2", 416, 62, 170, 76, "Regen clamp and bus", limits["clamp"], "power")
    b.block("F", 632, 62, 140, 76, "Outputs OUT-A, OUT-B", f"fuses F2, F3: {amps['F2']} each", "power")
    if leg:
        names = [("M7", "Roll drive"), ("M8", "Pitch drive"), ("M9", "Flexion drive")]
    else:
        names = [("M1", "Drive under test"), ("M2", "Load drive")]
    for i, (d, name) in enumerate(names):
        b.block(d, 838, 52 + 74 * i, 130, 54, name, w.devices[d]["slot"], "drive")
    b.block("PS2", 12, 214, 142, 56, "24 V adapter", f"fuse F4 {amps['F4']}", "outside")
    b.block("S0", 12, 296, 142, 52, "Emergency stop", "2 NC contacts", "stop")
    b.block("S1", 12, 370, 142, 52, "Second stop button" if leg else "Guard switch", "2 NC contacts", "stop")
    b.block("KS", 206, 214, 164, 90, "Stop relay KS", limits["delay"], "stop")
    b.block("SUP", 416, 214, 170, 90, "Supervisor board and relay K3",
            "heartbeat, permit, over-voltage trip, bus charged", "stop")
    b.block("IO", 416, 372, 170, 90, "Controller board", "Teensy 4.1", "logic")
    b.block("U3", 632, 372, 140, 40, "CAN transceiver", "", "logic")
    b.block("U6", 206, 392, 164, 50, "USB isolator", "", "logic")
    b.block("PC", 206, 500, 164, 44, "Computer", "", "outside")

    b.link(b.side("PS1", "right"), b.side("K", "left"), POWER, "48 V", at=(168, 88))
    b.link(b.side("K", "right"), b.side("U2", "left"), POWER)
    b.link(b.side("U2", "right"), b.side("F", "left"), POWER)
    if leg:
        s.text(800, 42, "OUT-A only", 10, POWER, "start", True)
        x = 814
        s.line([b.side("F", "right"), (x, 100)], POWER, 2.4)
        s.line([(x, 79), (x, 227)], POWER, 2.4)
        for d, _ in names:
            y = b.side(d, "left", 0.5)[1]
            b.link((x, y), b.side(d, "left"), POWER)
    else:
        b.link((772, 84), (838, 84), POWER)
        b.link((772, 118), (838, 153), POWER, via=((812, 118), (812, 153)))
    # stop circuit
    b.link(b.side("PS2", "right", 0.5), b.side("KS", "left", 0.31), CONTROL, "24 V", at=(180, 232))
    b.link(b.side("S0", "right"), b.side("KS", "left", 0.62), CONTROL, via=((178, 322), (178, 270)))
    b.link(b.side("S1", "right"), b.side("KS", "left", 0.85), CONTROL, via=((190, 396), (190, 290)))
    b.link(b.side("KS", "top"), b.side("K", "bottom"), CONTROL, "coils", at=(296, 178), anchor="start")
    b.link(b.side("SUP", "left"), b.side("KS", "right"), CONTROL, "K3", at=(393, 249))
    b.link(b.side("U2", "bottom"), b.side("SUP", "top"), SIGNAL, "bus voltage", at=(508, 178), anchor="start")
    b.link(b.side("IO", "top", 0.35), b.side("SUP", "bottom", 0.35), SIGNAL, "heartbeat\nand permit",
           at=(484, 334), anchor="start")
    b.link(b.side("KS", "bottom", 0.8), b.side("IO", "left", 0.25), SIGNAL, "stop request,\ncontactor feedback",
           via=((337, 382), (396, 382), (396, 394.5)), at=(330, 326), anchor="end")
    # signals and CAN
    b.link((586, 392), (632, 392), CAN, both=True)
    (x0, y0), first = b.side("U3", "right"), b.side(names[0][0], "right")       # the line begins at the first drive
    b.link((x0, y0), first, CAN, "CAN, 1 Mbit/s", via=((986, y0), (986, first[1])), both=True, at=(884, y0 - 8))
    for (d, _), (e, _) in zip(names, names[1:]):
        b.link(b.side(d, "bottom", 0.5), b.side(e, "top", 0.5), CAN, both=True)
    b.link(b.side("U6", "right"), b.side("IO", "left", 0.5), SIGNAL, both=True)
    b.link(b.side("PC", "top"), b.side("U6", "bottom"), SIGNAL, "USB", both=True, at=(306, 478), anchor="start")
    b.block("BT1", 838, 424, 150, 50, "Load cell, four thermistors", "", "outside")
    b.link((838, 440), (586, 440), SIGNAL, at=(700, 454), text="load cell through amplifier U5")
    b.legend(400, 528)
    return s.render()


def robot_blocks(title: str, text: dict[str, str]) -> str:
    """The robot: a plan. The texts with the ratings come from the caller."""
    b = Blocks(1000, 640, title)
    s = b.s
    b.block("BAT", 12, 60, 150, 74, "Battery 12S", text["battery"], "power")
    b.block("TETHER", 12, 158, 150, 58, "Tether", text["tether"], "outside")
    b.block("OR", 206, 92, 128, 78, "Ideal diodes", text["or"], "power")
    b.block("K", 378, 92, 150, 78, "Main fuse, contactors K1, K2", text["main"], "power")
    b.block("CLAMP", 572, 92, 156, 78, "Clamp and capacitors", text["clamp"], "power")
    for i, (name, line) in enumerate((("FL", "front left"), ("FR", "front right"), ("RL", "hind left"),
                                      ("RR", "hind right"))):
        b.block(name, 838, 52 + 72 * i, 150, 56, f"Leg {line}", text["leg"], "drive")
    b.block("DCDC", 572, 226, 156, 78, "Converters that stay on", text["dcdc"], "power")
    b.block("SERVO", 572, 324, 156, 62, "Head, neck, jaw, tail", text["servo"], "drive")
    b.block("KS", 206, 262, 150, 76, "Stop relay", text["stop"], "stop")
    b.block("RADIO", 12, 240, 150, 54, "Radio stop", text["radio"], "stop")
    b.block("BUTTON", 12, 314, 150, 54, "Stop button on the back", "2 NC contacts", "stop")
    b.block("SUP", 396, 262, 132, 76, "Supervisor", "heartbeat, over-voltage, over-speed", "stop")
    b.block("IO", 396, 404, 132, 92, "Teensy 4.1", f"motor loop at {calc.ROBOT['control']['loop_hz']} Hz", "logic")
    b.block("JET", 206, 404, 150, 92, "Jetson Orin Nano Super", "ROS 2, camera, policy", "logic")
    b.block("ROLL", 838, 368, 150, 56, "Four roll drives", "in the trunk", "drive")
    for i in range(3):
        b.block(f"T{i}", 590, 404 + 62 * i, 130, 42, f"CAN bus {i}", ("front legs", "hind legs", "roll drives")[i],
                "logic")
    b.link(b.side("BAT", "right"), b.side("OR", "left", 0.25), POWER, via=((184, 97), (184, 111.5)))
    b.link(b.side("TETHER", "right"), b.side("OR", "left", 0.75), POWER, via=((184, 187), (184, 150.5)))
    b.link(b.side("OR", "right"), b.side("K", "left"), POWER)
    b.link(b.side("K", "right"), b.side("CLAMP", "left"), POWER)
    x = 782
    s.line([b.side("CLAMP", "right"), (x, 131)], POWER, 2.4)
    s.line([(x, 80), (x, 396)], POWER, 2.4)
    for name in ("FL", "FR", "RL", "RR", "ROLL"):
        b.link((x, b.side(name, "left")[1]), b.side(name, "left"), POWER)
    b.link((x, 355), b.side("SERVO", "right"), POWER)
    s.text(x - 6, 62, text["fuse"], 10, POWER, "middle", True, halo=True)
    b.link(b.side("OR", "bottom"), b.side("DCDC", "left", 0.3), POWER, "before the contactors",
           via=((270, 214), (550, 214), (550, 249.4)), at=(416, 206), anchor="start")
    b.link(b.side("KS", "top", 0.75), b.side("K", "bottom", 0.2), CONTROL, "coils", via=((318.5, 236), (408, 236)),
           at=(346, 246))
    b.link(b.side("SUP", "left"), b.side("KS", "right"), CONTROL)
    b.link(b.side("RADIO", "right"), b.side("KS", "left", 0.3), CONTROL, via=((184, 267), (184, 284.8)))
    b.link(b.side("BUTTON", "right"), b.side("KS", "left", 0.75), CONTROL, via=((184, 341), (184, 319)))
    b.link(b.side("IO", "top"), b.side("SUP", "bottom"), SIGNAL, "heartbeat, permit", at=(470, 372), anchor="start")
    b.link(b.side("KS", "bottom", 0.8), b.side("IO", "left", 0.15), SIGNAL, "stop request",
           via=((326, 384), (376, 384), (376, 417.8)), at=(318, 372), anchor="end")
    b.link(b.side("JET", "right", 0.6), b.side("IO", "left", 0.6), SIGNAL, "USB", both=True, at=(376, 470))
    y = [b.side(f"T{i}", "right")[1] for i in range(3)]
    b.link((528, y[0]), (590, y[0]), CAN, both=True)
    b.link((528, 452), (590, y[1]), CAN, both=True, via=((566, 452), (566, y[1])))
    b.link((528, 478), (590, y[2]), CAN, both=True, via=((552, 478), (552, y[2])))
    for i, legs in enumerate(("front", "hind")):
        s.arrow([(720, y[i]), (806, y[i])], CAN, 2.4, 9, True)
        s.text(730, y[i] + 14, f"one lead to each {legs} leg", 10.5, CAN, "start", True)
    b.link(b.side("T2", "right"), b.side("ROLL", "bottom"), CAN, "all four roll drives", via=((913, y[2]),), both=True,
           at=(800, y[2] + 14))
    b.legend(206, 616)
    return s.render()


def can_lines(w: Wiring, title: str, transceiver: str) -> str:
    """The CAN lines as they lie: every drive on one line, an end resistor at both ends, no branches."""
    b = Blocks(1000, 462, title)
    s = b.s
    meters = lambda i: f"{w.wires[i].mm / 1000:g} m"                                                    # noqa: E731

    def chain(y: float, name: str, nodes: Sequence[tuple[str, str, str]], gaps: Sequence[str],
              ends: tuple[int, int]) -> None:
        """nodes: title, text, kind. ends: which nodes carry the 120 Ω."""
        s.text(8, y - 38, name, 12.5, INK, bold=True)
        wide = 104
        step = (984 - wide) / (len(nodes) - 1)
        s.line([(8 + wide / 2, y), (8 + step * (len(nodes) - 1) + wide / 2, y)], CAN, 5)
        for i, (head, text, kind) in enumerate(nodes):
            b.block(f"{y}{i}", 8 + step * i, y - 22, wide, 44, head, text, kind)
            if i in ends:
                x = 8 + step * i + wide / 2
                s.rect(x - 30, y + 27, 60, 18, "#e3ecf9", CAN, 1.2, 3)
                s.text(x, y + 36, "120 Ω", 10.5, CAN, "middle", True)
        for i, gap in enumerate(gaps):
            s.text(8 + step * i + wide + (step - wide) / 2, y - 12, gap, 10.5, INK, "middle", halo=True)

    chain(92, "Bench", [("U3", f"{transceiver}, switch on", "logic"), ("X3 and P3", "M12 at the box", "outside"),
                        ("P11", "drive under test", "drive"),
                        ("P12", "load drive", "drive")], (meters(418), meters(505), meters(507)), (0, 3))
    chain(200, "Leg", [("U3", f"{transceiver}, switch on", "logic"), ("X3 and P24", "M12 at the box", "outside"),
                       ("P17", "roll drive", "drive"),
                       ("P18", "pitch drive", "drive"), ("P19", "flexion drive", "drive")],
          (meters(418), meters(619), meters(621), meters(623)), (0, 4))
    chain(308, "Robot, bus 0 and bus 1 (plan)", [("Flexion drive", "right leg", "drive"),
                                                 ("Pitch drive", "right leg", "drive"),
                                                 ("M12", "at the hip", "outside"),
                                                 ("Transceiver", "end resistor off", "logic"),
                                                 ("M12", "at the hip", "outside"), ("Pitch drive", "left leg", "drive"),
                                                 ("Flexion drive", "left leg", "drive")], ("", "", "", "", "", ""),
          (0, 6))
    chain(416, "Robot, bus 2 in the trunk (plan)", [("Roll drive", "front right", "drive"),
                                                    ("Roll drive", "front left", "drive"),
                                                    ("Transceiver", "end resistor off", "logic"),
                                                    ("Roll drive", "hind left", "drive"),
                                                    ("Roll drive", "hind right", "drive")], ("", "", "", ""), (0, 4))
    return s.render()


def plugs(title: str) -> str:
    """The connectors seen from outside, with what each contact carries. Sizes from the drive maker's 3D models."""
    s = Svg(1000, 330, title)
    s.text(8, 18, title, 15, bold=True)
    mm = 17.0

    def combined(x: float, y: float, turned: bool) -> None:
        way = -1 if turned else 1
        at = lambda u, v: (x + way * u * mm, y + way * v * mm)                                          # noqa: E731
        s.polygon([at(-7.0, -2.6), at(1.6, -2.6), at(3.0, -1.2), at(3.0, 1.2), at(1.6, 2.6), at(-7.0, 2.6)], "#f3d36b",
                  INK, 1.6)
        s.polygon([at(3.2, -2.5), at(6.9, -2.5), at(6.9, 2.5), at(3.2, 2.5)], "#f3d36b", INK, 1.6)
        for u, name, color in ((-4.6, "VCC", POWER), (0.4, "GND", INK)):
            s.circle(*at(u, 0), 1.0 * mm, "#d9b64a", INK, 1.4)
            px, py = at(u, 0)
            s.text(px, py, "+" if name == "VCC" else "−", 16, INK, "middle", True)
            s.text(px, y + 3.9 * mm, name, 13, color, "middle", True)
        for v, name in ((-1.0, "CANH"), (1.0, "CANL")):
            s.circle(*at(5.05, v), 0.42 * mm, "#d9b64a", INK, 1.2)
            px, py = at(5.05, v)
            s.line([(px, py), (px + way * 44, py)], CAN, 1.2)
            s.text(px + way * 48, py, name, 13, CAN, "end" if turned else "start", True)

    s.text(190, 66, "On the X4 drive", 13, INK, "middle", True)
    combined(170, 130, False)
    s.text(500, 66, "On the X6 drive: turned half a turn", 13, INK, "middle", True)
    combined(520, 130, True)
    for i, line in enumerate(("Drive standing on its output side, seen from outside. Read from the maker's 3D models "
                              "and not yet seen on a real drive.",
                              "The two cut corners are at the GND contact. Compare this with your drive and its sheet "
                              "before you solder a plug.")):
        s.text(8, 236 + 17 * i, line, 11, SOFT)

    # XT60
    x, y = 850, 130
    at = lambda u, v: (x + u * mm * 0.82, y + v * mm * 0.82)                                            # noqa: E731
    s.text(x, 66, "XT60, OUT-A and OUT-B", 13, INK, "middle", True)
    s.polygon([at(-8, -4), at(5, -4), at(8, -1.6), at(8, 1.6), at(5, 4), at(-8, 4)], "#f3d36b", INK, 1.6)
    for u, sign, name, color in ((-3.6, "+", "plus", POWER), (3.6, "−", "minus", INK)):
        s.circle(*at(u, 0), 2.2 * mm * 0.82, "#d9b64a", INK, 1.4)
        s.text(*at(u, 0), sign, 18, INK, "middle", True)
        s.text(at(u, 0)[0], y + 5.4 * mm * 0.82, name, 13, color, "middle", True)
    s.text(8, 280, "XT60: + and − are molded into the plug. Trust the marks, not the shape.", 11, SOFT)
    return s.render()
