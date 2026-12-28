# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Three circuit diagrams of the rig: 48 V, 24 V with the stop circuit, and the Teensy with its modules.

Every line between two symbols is one wire of wiring.yaml. It is looked up by its two ends, so a diagram cannot show a
wire that the data does not have. `missing()` lists the wires that no diagram shows.
"""

from __future__ import annotations

from collections.abc import Sequence

from electrical.pictures.circuit import LONG, WireCircuit
from electrical.pictures.svg import INK, PAPER, SOFT
from electrical.rig.net import Rig, load_rig


class Circuit(WireCircuit):
    def bar(self, device: str, x0: float, y0: float, x1: float, y1: float, text: str = "") -> None:
        """A block or lever connector: all its terminals are joined."""
        super().bar(device, x0, y0, x1, y1)
        if text:
            level = abs(y0 - y1) < 1
            self.s.text(x0 if level else x0 + 8, y0 + 16 if level else y0 - 2, f"{device}: {text}", 11, INK, bold=True)

    def on(self, *ends: tuple[str, float, float]) -> None:
        """Terminals of a bar, with their names."""
        for end, x, y in ends:
            self.pin(end, x, y)
            self.dot(x, y)

    def block(self, device: str, x: float, y: float, w: float, h: float, text: str,
              left: Sequence[tuple[str, float]] = (), right: Sequence[tuple[str, float]] = (),
              top: Sequence[tuple[str, float]] = (), bottom: Sequence[tuple[str, float]] = ()) -> None:
        """A module as a box. Each pin: (name, distance along its side)."""
        s = self.s
        s.rect(x, y, w, h, PAPER, INK, 1.8, 3)
        lines = text.split("\n")
        for i, line in enumerate(lines):
            s.text(x + w / 2, y + h / 2 + (i - (len(lines) - 1) / 2) * 14, line, 12 if i == 0 else 10,
                   INK if i == 0 else SOFT, "middle", i == 0)
        for name, d in left:
            self.pin(f"{device}.{name}", x, y + d)
            s.text(x + 5, y + d, name, 9.5, INK)
        for name, d in right:
            self.pin(f"{device}.{name}", x + w, y + d)
            s.text(x + w - 5, y + d, name, 9.5, INK, "end")
        for name, d in top:
            self.pin(f"{device}.{name}", x + d, y)
            s.text(x + d, y + 9, name, 9.5, INK, "middle")
        for name, d in bottom:
            self.pin(f"{device}.{name}", x + d, y + h)
            s.text(x + d, y + h - 9, name, 9.5, INK, "middle")


def power(w: Rig, title: str) -> Circuit:
    """48 V: from the supply to the motor, and everything that hangs on it."""
    c = Circuit(w, 1000, 590, title)
    s, y, zero = c.s, 120, 420
    c.block("PS1", 14, 90, 96, 360, "PS1\n48 V supply", right=[("+", y - 90), ("-", zero - 90), ("EARTH", 345)])
    c.part("F1.1", "F1.2", 150, y, note="10 A")
    c.wire("PS1.+", "F1.1")
    for a, b, x in (("1", "2", 262), ("3", "4", 344), ("5", "6", 426)):
        c.part(f"K1.{a}", f"K1.{b}", x, y, note="pole")
    c.wire("F1.2", "K1.1")
    c.wire("K1.2", "K1.3")
    c.wire("K1.4", "K1.5")
    c.block("U2", 530, 90, 140, 120, "U2\nregen clamp", left=[("IN+", 30), ("IN-", 90)],
            right=[("OUT+", 30), ("OUT-", 90)], bottom=[("BR1", 40), ("BR2", 100)])
    c.wire("K1.6", "U2.IN+")
    c.part("R2.1", "R2.2", 578, 262, note="brakes", name="R2, 2 Ω", above=False)
    c.wire("U2.BR1", "R2.1", (570, 262), label=(556, 240))
    c.wire("U2.BR2", "R2.2", (630, 262), label=(644, 240))

    c.bar("XD1", 730, 104, 730, 290, "BUS +")
    c.on(("XD1.F", 730, y), ("XD1.2", 730, y + 30), ("XD1.6", 730, 214), ("XD1.5", 730, 274))
    c.wire("U2.OUT+", "XD1.F")
    c.bar("XD0", 134, zero, 984, zero)
    s.text(300, zero + 16, "XD0: 0 V star point", 11, INK, bold=True)

    # motor lead and motor
    c.block("P11", 876, 104, 46, 250, "P11\nplug", left=[("VCC", 46), ("GND", 90)])
    s.rect(922, 104, 64, 250, "#fff6e0", INK, 1.8, 3)
    s.text(954, 222, "M1", 12, INK, "middle", True)
    s.text(954, 236, "the motor", 10, SOFT, "middle")
    c.wire("XD1.2", "P11.VCC", label=(850, 143))
    c.on(("XD0.6", 856, zero))
    c.wire("XD0.6", "P11.GND", (856, 194), label=(843, 320))
    s.text(866, 90, "motor lead, 3 m", 10, SOFT, "middle")

    # voltmeter and sense wire
    c.part("R6.1", "R6.2", 748, 214, note="100 kΩ")
    c.wire("XD1.6", "R6.1", label=(743, 229))
    c.tag(792, 214, "WV")
    s.line([(780, 274), (780, 322)], INK, 1.8)
    s.circle(780, 298, 12, PAPER, INK, 1.8)
    s.text(780, 298, "V", 12, INK, "middle", True)
    s.text(798, 298, "H3", 12, INK, bold=True)
    c.pin("H3.+", 780, 274)
    c.pin("H3.-", 780, 322)
    c.wire("XD1.5", "H3.+", label=(755, 266))
    c.on(("XD0.5", 780, zero))
    c.wire("H3.-", "XD0.5")

    # diode, clamp and the rest of 0 V
    c.part("D1.+", "D1.-", 238, 230, down=True, kind="diode_back", note="against a swapped supply")
    c.wire("K1.1", "D1.+", (238, y), label=(251, 176))
    c.dot(238, y)
    c.on(("XD0.F", 134, zero), ("XD0.4", 238, zero), ("XD0.2", 510, zero), ("XD0.3", 690, zero))
    c.wire("PS1.-", "XD0.F", label=(122, zero - 8))
    c.wire("D1.-", "XD0.4")
    c.wire("U2.IN-", "XD0.2", (510, 180))
    c.wire("U2.OUT-", "XD0.3", (690, 180))

    # earth
    ground = 510
    c.bar("PE", 150, ground, 560, ground)
    s.text(300, ground - 14, "PE: earth stud of the box", 11, INK, bold=True)
    c.pin("PE.a", 150, ground)
    c.wire("PS1.EARTH", "PE.a", (130, 435), (130, ground), label=(143, 470))
    c.on(("PE.b", 200, ground), ("XD0.1", 200, zero), ("PE.c", 440, ground), ("PE.d", 540, ground))
    c.wire("PE.b", "XD0.1")
    s.text(212, 476, "the one link", 10, SOFT)
    for end, name, x in (("FRAME.stud", "frame", 440), ("DOOR.stud", "door", 540)):
        c.pin(end, x, 552)
        c.wire("PE.c" if x == 440 else "PE.d", end)
        s.text(x, 566, name, 11, INK, "middle", True)
    c.on(("FRAME.stud-2", 440, 552))
    c.pin("RAIL.stud", 340, 552)
    c.wire("FRAME.stud-2", "RAIL.stud")
    s.text(340, 566, "front rail", 11, INK, "middle", True)

    # 0 V of 24 V and of the logic
    for end, bar, x, text in (("XD0.9", "XD3.1", 620, "XD3: 24 V −"),
                              ("XD0.10", "XD4.1", 750, "XD4: 0 V of the logic"),
                              ("XD0.7", "P11.SH", 900, "shield of the motor lead")):
        c.on((end, x, zero))
        c.pin(bar, x, 480)
        c.wire(bar, end)
        s.text(x, 494, text, 11, INK, "middle", True)
    return c


def stop(w: Rig, title: str) -> Circuit:
    """24 V as a ladder: plus at the left, minus at the right."""
    c = Circuit(w, 1000, 812, title)
    s, left, right = c.s, 56, 944
    c.bar("XD2", left, 80, left, 600)
    c.bar("XD3", right, 80, right, 600)
    s.text(left - 40, 66, "XD2: 24 V +", 11, INK, bold=True)
    s.text(right + 40, 66, "XD3: 24 V −", 11, INK, "end", True)

    def through(end: str, x: float, y: float) -> None:
        """A terminal on the rail that a line passes through."""
        c.pin(end, x, y)

    def ring(end: str, x: float, y: float) -> None:
        s.circle(x, y, 3.6, PAPER, INK, 1.5)
        s.text(x, y + 14, end, 9, SOFT, "middle")

    # --- the coil's line: first row plus side, second row START, coil and minus side
    y = 130
    s.text(left + 14, y - 40, "The coil's line. It carries current only while the button is released and the "
           "Teensy agrees.", 11, "#2f5f9b")
    c.on(("XD2.1", left, y))
    through("XS.1", 150, y)
    through("XS.2", 372, y)
    c.part("S0.11", "S0.12", 236, y, note="emergency stop")
    c.part("TH1.1", "TH1.2", 470, y, note="brake resistor too hot")
    c.part("KR.3A-C", "KR.3A-NO", 640, y, note="relay 3: permit", name="KR")
    for a, b in (("XD2.1", "XS.1"), ("XS.1", "S0.11"), ("S0.12", "XS.2"), ("XS.2", "TH1.1"), ("TH1.2", "KR.3A-C")):
        c.wire(a, b)
    ring("XS.1", 150, y)
    ring("XS.2", 372, y)

    y2 = 270
    c.part("K1.13", "K1.14", 180, y2, note="holds itself")
    c.wire("KR.3A-NO", "K1.13", (800, y), (800, 180), (100, 180), (100, y2), label=(450, 173))
    c.part("S2.3", "S2.4", 180, y2 - 54, note="", name="S2 START")
    c.wire("K1.13", "S2.3", (140, y2), (140, y2 - 54), label=(153, y2 - 27))
    c.wire("S2.4", "K1.14", (264, y2 - 54), (264, y2), label=(277, y2 - 27))
    c.dot(140, y2)
    c.dot(264, y2)
    c.part("K1.A1", "K1.A2", 390, y2, kind="coil", note="coil")
    c.wire("K1.14", "K1.A1", label=(330, y2 - 7))
    c.part("KR.1B-C", "KR.1B-NO", 560, y2, note="relay 1: button released", name="KR")
    c.wire("K1.A2", "KR.1B-C")
    c.part("KR.3B-C", "KR.3B-NO", 740, y2, note="relay 3: permit", name="KR")
    c.wire("KR.1B-NO", "KR.3B-C")
    c.on(("XD3.5", right, y2))
    c.wire("KR.3B-NO", "XD3.5")

    # --- the watching contacts
    y3 = 374
    s.text(left + 14, y3 - 40, "The watching contacts. R18 lets through 5 mA at most: too little to hold the coil.", 11,
           "#2f5f9b")
    c.on(("XD2.2", left, y3))
    c.part("R18.1", "R18.2", 90, y3, note="4.7 kΩ")
    c.wire("XD2.2", "R18.1", label=(73, y3 - 7))
    c.bar("XR", 170, y3 - 12, 170, y3 + 82)
    s.text(178, y3 - 14, "XR", 11, INK, bold=True)
    c.on(("XR.1", 170, y3), ("XR.5", 170, y3 + 10), ("XR.2", 170, y3 + 70))
    c.wire("R18.2", "XR.1", label=(152, y3 - 7))
    through("XS.4", 270, y3 + 10)
    c.part("S0.21", "S0.22", 370, y3 + 10, note="emergency stop")
    through("XS.5", 510, y3 + 10)
    c.wire("XR.5", "XS.4")
    c.wire("XS.4", "S0.21")
    c.wire("S0.22", "XS.5")
    c.part("K1.21", "K1.22", 370, y3 + 70, note="mirror contact")
    c.wire("XR.2", "K1.21")
    # the inputs of the relay module: three electronic switches with one common minus
    top = y3 - 16
    s.rect(660, top, 150, 226, "none", SOFT, 1.2, 4, "6 4")
    s.text(666, top - 9, "KR, relay module", 11, INK, bold=True)
    for name, text, yy in (("IN1", "relay 1", y3 + 10), ("IN2", "relay 2", y3 + 70), ("IN3", "relay 3", y3 + 130)):
        end = c.symbol("coil", 690, yy)
        c.pin(f"KR.{name}", 690, yy)
        s.text(690 - 3, yy + 8, name, 8.5, SOFT, "end")
        s.text(712, yy - 18, text, 11, INK, "middle", True)
        s.line([end, (780, yy)], INK, 1.8)
        c.dot(780, yy)
    s.line([(780, y3 + 10), (780, y3 + 190)], INK, 1.8)
    s.rect(696, y3 + 178, 34, 24, PAPER, INK, 1.8)
    s.text(713, y3 + 190, "supply", 9, INK, "middle")
    s.line([(690, y3 + 190), (696, y3 + 190)], INK, 1.8)
    s.line([(730, y3 + 190), (780, y3 + 190)], INK, 1.8)
    c.pin("KR.V+", 690, y3 + 190)
    s.text(687, y3 + 198, "V+", 8.5, SOFT, "end")
    c.pin("KR.GND", 780, y3 + 190)
    c.dot(780, y3 + 190)
    s.text(786, y3 + 200, "GND", 8.5, SOFT)
    c.wire("XS.5", "KR.IN1")
    c.wire("K1.22", "KR.IN2")
    ring("XS.4", 270, y3 + 10)
    ring("XS.5", 510, y3 + 10)
    c.on(("XD3.2", right, y3 + 190))
    c.wire("KR.GND", "XD3.2", label=(880, y3 + 183))
    c.on(("XD2.4", left, y3 + 190))
    c.wire("XD2.4", "KR.V+")
    c.tag(470, y3 + 130, "TA 5: permit", right=False)
    c.pin("TA.5", 470, y3 + 130)
    c.wire("TA.5", "KR.IN3", label=(540, y3 + 123))
    c.part("R11.1", "R11.2", 606, y3 + 130, down=True)
    s.text(596, y3 + 152, "1 kΩ", 10, SOFT, "end")
    c.wire("KR.IN3", "R11.1", label=(638, y3 + 123))
    c.dot(606, y3 + 130)
    c.wire("R11.2", "KR.GND", (606, y3 + 208), (780, y3 + 208), label=(636, y3 + 217))

    # --- the adapter
    y4 = 640
    s.text(left + 14, y4 + 28, "The adapter, and what relays 1 and 2 tell the Teensy", 11, "#2f5f9b")
    y4 += 70
    c.block("PS2", 90, y4 - 22, 90, 84, "PS2\n24 V adapter", right=[("+", 22), ("-", 62)])
    c.part("F4.1", "F4.2", 226, y4, note="1 A")
    c.wire("PS2.+", "F4.1")
    c.pin("XD2.F", 330, y4)
    c.tag(330, y4, "XD2")
    c.wire("F4.2", "XD2.F")
    c.pin("XD3.F", 330, y4 + 40)
    c.tag(330, y4 + 40, "XD3")
    c.wire("PS2.-", "XD3.F")
    c.pin("XD4.3", 500, y4)
    c.tag(500, y4, "XD4: 0 V", right=False)
    c.part("KR.1A-C", "KR.1A-NO", 590, y4, note="relay 1", name="KR")
    c.wire("XD4.3", "KR.1A-C", label=(530, y4 - 7))
    c.pin("TA.2", 720, y4)
    c.wire("KR.1A-NO", "TA.2")
    c.tag(720, y4, "TA 2: 0 V = button released")
    c.part("KR.2A-C", "KR.2A-NC", 590, y4 + 66, note="relay 2", name="KR")
    c.wire("KR.1A-C", "KR.2A-C", (562, y4), (562, y4 + 66), label=(549, y4 + 33))
    c.dot(562, y4)
    c.pin("TA.3", 720, y4 + 66)
    c.wire("KR.2A-NC", "TA.3")
    c.tag(720, y4 + 66, "TA 3: 0 V = not proven open")
    return c


def teensy(w: Rig, title: str) -> Circuit:
    """The Teensy on its adapter: relays, bus voltage and thermistors left, CAN, USB and the load cell right."""
    c = Circuit(w, 1000, 800, title)
    s, x0, x1 = c.s, 400, 540
    left = {"2": 110, "3": 140, "5": 170, "14": 230, "GND3": 286, "15": 330, "GND1": 370, "24": 470, "25": 540,
            "26": 610, "27": 670, "3V3a": 710}
    right = {"GND2": 120, "VIN": 146, "22": 172, "23": 198, "USB": 310, "3V3b": 370, "10": 510, "13": 534, "11": 558,
             "12": 582, "9": 606}
    c.block("TA", x0, 80, x1 - x0, 690, "TA\nTeensy 4.1 on its\nterminal adapter",
            left=[(n, y - 80) for n, y in left.items()], right=[(n, y - 80) for n, y in right.items()])

    for pin, end, text in (("2", "KR.1A-NO", "KR 1A-NO: stop request"), ("3", "KR.2A-NC", "KR 2A-NC: feedback"),
                           ("5", "KR.IN3", "KR IN3: permit")):
        c.pin(end, 300, left[pin])
        c.tag(300, left[pin], text, right=False)
        c.wire(end, f"TA.{pin}")

    # 0 V of the logic at the left, the divider for the bus voltage
    zero, y = 60, left["14"]
    c.bar("XD4", zero, 272, zero, 626)
    s.text(zero - 46, 258, "XD4: 0 V", 11, INK, bold=True)
    c.pin("XD1.6", 130, y)
    c.tag(130, y, "XD1: BUS +", right=False)
    c.part("R6.1", "R6.2", 170, y, note="100 kΩ")
    c.wire("XD1.6", "R6.1", label=(150, y - 7))
    c.bar("WV", 262, y - 12, 262, y + 12)
    s.text(262, y - 22, "WV", 11, INK, "middle", True)
    c.on(("WV.1", 262, y), ("WV.2", 262, y))
    c.wire("R6.2", "WV.1", label=(238, y - 7))
    c.wire("WV.2", "TA.14", label=(316, y - 7))
    c.part("R14.1", "R14.2", 366, y + 6, down=True, name=" ")
    s.text(354, y + 28, "R14, 5.1 kΩ", 12, INK, "end", True)
    c.wire("TA.14", "R14.1", (366, y), label=(383, y - 7))
    c.dot(366, y)
    c.wire("R14.2", "TA.GND3", (366, left["GND3"]), label=(383, left["GND3"] - 7))
    c.dot(366, left["GND3"])
    c.on(("XD4.4", zero, left["GND3"]), ("XD4.2", zero, left["GND1"]))
    c.wire("TA.GND3", "XD4.4", label=(210, left["GND3"] - 7))
    c.wire("TA.GND1", "XD4.2", label=(210, left["GND1"] - 7))
    c.wire("TA.15", "TA.GND1", (366, left["15"]), (366, left["GND1"]), label=(354, 350))
    c.dot(366, left["GND1"])
    s.text(360, left["15"], "not used, so 0 V", 10, SOFT, "end")

    # thermistors
    for i, (pin, up) in enumerate((("24", "4"), ("25", "3"), ("26", "2")), 1):
        y = left[pin]
        c.on((f"XD4.{i + 4}", zero, y))
        c.pin(f"RT{i}.2", 96, y)
        c.pin(f"RT{i}.1", 96 + LONG, y)
        c.symbol("resistor", 96, y)
        s.line([(106, y + 11), (130, y - 11)], INK, 1.3)
        s.text(118, y - 21, f"RT{i}", 12, INK, "middle", True)
        s.text(118, y + 20, "thermistor", 10, SOFT, "middle")
        c.wire(f"XD4.{i + 4}", f"RT{i}.2")
        c.pin(f"XM.{i}", 196, y)
        c.wire(f"XM.{i}", f"RT{i}.1")
        c.wire(f"XM.{i}", f"TA.{pin}", label=(250, y - 7))
        s.circle(196, y, 3.6, PAPER, INK, 1.5)
        s.text(196, y + 14, f"XM.{i}", 9, SOFT, "middle")
        # the resistor to 3.3 V, drawn from right to left
        c.symbol("resistor", 296, y - 28)
        c.pins[f"R{14 + i}.1"], c.pins[f"R{14 + i}.2"] = (340, y - 28), (296, y - 28)
        s.text(318, y - 43, f"R{14 + i}", 12, INK, "middle", True)
        s.text(318, y - 12, "10 kΩ", 10, SOFT, "middle")
        c.wire(f"TA.{pin}", f"R{14 + i}.1", (366, y), (366, y - 28), label=(379, y - 18))
        c.dot(366, y)
        c.pin(f"XP.{up}", 268, y - 28)
        c.tag(268, y - 28, "XP", right=False)
        c.wire(f"R{14 + i}.2", f"XP.{up}", label=(282, y - 35))
    c.bar("XP", 330, left["27"] - 10, 330, left["3V3a"] + 10)
    s.text(322, 690, "XP: 3.3 V for the thermistors", 11, INK, "end", True)
    c.on(("XP.1", 330, left["27"]), ("XP.5", 330, left["3V3a"]))
    c.wire("XP.1", "TA.27")
    c.wire("TA.3V3a", "XP.5")
    s.text(322, left["27"] + 2, "input 4: no sensor", 10, SOFT, "end")

    # CAN
    c.block("U3", 690, 98, 100, 152, "U3\nCAN module", left=[("GND", 22), ("5V", 48), ("TX", 74), ("RX", 100)],
            right=[("H", 26), ("L", 112), ("G", 138)])
    for a, b in (("TA.VIN", "U3.5V"), ("TA.22", "U3.TX"), ("TA.23", "U3.RX")):
        c.wire(a, b)
    c.wire("TA.GND2", "U3.GND", label=(640, 113))
    c.pin("XD4.F", 575, 84)
    c.tag(575, 84, "XD4: 0 V")
    c.wire("TA.GND2", "XD4.F", (575, 120), label=(562, 102))
    c.dot(575, 120)
    high, low = 846, 936
    c.bar("WH", high, 100, high, 198)
    c.bar("WL", low, 138, low, 270)
    s.text(high, 88, "WH", 11, INK, "middle", True)
    s.text(low + 12, 144, "WL", 11, INK, bold=True)
    c.on(("WH.1", high, 110), ("WH.2", high, 124), ("WH.3", high, 148), ("WH.4", high, 190), ("WL.3", low, 148),
         ("WL.4", low, 190), ("WL.2", low, 210), ("WL.1", low, 262))
    c.wire("U3.H", "WH.2")
    c.wire("U3.L", "WL.2", label=(818, 203))
    for r, a, b, y in (("R12", "WH.3", "WL.3", 148), ("R13", "WH.4", "WL.4", 190)):
        c.part(f"{r}.1", f"{r}.2", high + 23, y, name=f"{r}, 120 Ω")
        c.wire(a, f"{r}.1", label=(high + 13, y - 7))
        c.wire(f"{r}.2", b, label=(low - 12, y - 7))
    c.pin("P11.CANH", 880, 110)
    c.tag(880, 110, "P11 CANH")
    c.wire("WH.1", "P11.CANH", label=(863, 103))
    c.pin("P11.CANL", 910, 262)
    c.tag(910, 262, "P11 CANL", right=False)
    c.wire("WL.1", "P11.CANL", label=(922, 255))
    c.pin("XD0.8", 824, 236)
    c.tag(824, 236, "XD0")
    c.wire("U3.G", "XD0.8")

    # USB
    c.block("U6", 690, 284, 104, 44, "", left=[("device", 26)], right=[("host", 26)])
    s.text(742, 294, "U6, USB isolator", 11, INK, "middle", True)
    c.wire("TA.USB", "U6.device")
    c.pin("PC.USB", 846, 310)
    c.tag(846, 310, "computer")
    c.wire("U6.host", "PC.USB")

    # load cell
    pins = {"DVDD": 460, "AVDD": 484, "CS": 510, "SCLK": 534, "MOSI": 558, "MISO": 582, "DRDY": 606, "DGND": 640,
            "AGND": 664, "CLK": 688}
    c.block("U5", 690, 440, 126, 268, "U5\nload-cell\namplifier", left=[(n, y - 440) for n, y in pins.items()],
            right=[("AIN0", 100), ("AIN1", 160)])
    for pin, name in (("10", "CS"), ("13", "SCLK"), ("11", "MOSI"), ("12", "MISO"), ("9", "DRDY")):
        c.wire(f"TA.{pin}", f"U5.{name}")
    c.bar("XA", 620, 360, 620, 494)
    s.text(620, 348, "XA: 3.3 V", 11, INK, "middle", True)
    c.on(("XA.1", 620, 370), ("XA.4", 620, 400), ("XA.2", 620, 460), ("XA.3", 620, 484))
    c.wire("TA.3V3b", "XA.1")
    c.wire("XA.2", "U5.DVDD")
    c.wire("XA.3", "U5.AVDD")
    c.bar("XD4", 620, 630, 620, 764)
    s.text(620, 778, "XD4: 0 V", 11, INK, "middle", True)
    c.on(("XD4.8", 620, 640), ("XD4.10", 620, 664), ("XD4.11", 620, 688), ("XD4.12", 620, 730), ("XD4.9", 620, 754))
    c.wire("XD4.8", "U5.DGND")
    c.wire("XD4.10", "U5.AGND")
    c.wire("XD4.11", "U5.CLK")
    c.block("BT1", 906, 380, 80, 392, "BT1\nload cell",
            left=[("E+", 20), ("S+", 160), ("S-", 220), ("E-", 350), ("SH", 374)])
    for end, a, b, y in (("XM.5", "XA.4", "BT1.E+", 400), ("XM.7", "U5.AIN0", "BT1.S+", 540),
                         ("XM.8", "U5.AIN1", "BT1.S-", 600), ("XM.6", "XD4.12", "BT1.E-", 730)):
        c.pin(end, 850, y)
        c.wire(end, a)
        c.wire(end, b)
        s.circle(850, y, 3.6, PAPER, INK, 1.5)
        s.text(850, y + 14 if end != "XM.6" else y - 12, end, 9, SOFT, "middle")
    c.wire("XD4.9", "BT1.SH")
    return c


def draw(w: Rig) -> dict[str, Circuit]:
    return {"circuit-48v": power(w, "48 V: from the supply to the motor"),
            "circuit-stop": stop(w, "24 V: stop button, relays and the contactor's coil"),
            "circuit-teensy": teensy(w, "The Teensy: bus voltage, thermistors, CAN, USB and load cell")}


def missing(w: Rig) -> list[int]:
    return sorted(set(w.wires) - set().union(*(c.drawn for c in draw(w).values())))


if __name__ == "__main__":
    print("not in a diagram:", missing(load_rig()))
