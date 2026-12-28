# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Three pictures that come before the wiring: what is joined with what, where it stands, and the motor's plug."""

from __future__ import annotations

from electrical.pictures.blocks import CAN, CONTROL, POWER, SIGNAL, Blocks
from electrical.pictures.svg import FAINT, INK, PAPER, SOFT, Svg
from electrical.rig import sizing
from electrical.rig.net import Rig

BOX = (508, 203)                    # mm, the enclosure from above: it stands on a long side
BOARD = (600, 600)                  # mm, the rig's base board: cad/rig/model.py
BUTTON = (165, -240)                # mm, the stop button on it, from its middle: cad/rig/model.py
# The contacts of the plug on an X4, in mm: see electrical/can.md
PLUG = {"VCC": (-4.6, 0.0), "GND": (0.4, 0.0), "CANH": (5.05, -1.0), "CANL": (5.05, 1.0)}


def blocks(w: Rig, title: str) -> str:
    b = Blocks(1000, 520, title)
    s = b.s
    s.rect(186, 44, 610, 396, "#fbfbfc", FAINT, 1.4, 8, "7 5")
    s.text(196, 428, "electronics box", 11, SOFT)
    amps = {d: w.devices[d]["amps"] for d in ("F1", "F4")}
    b.block("STRIP", 12, 150, 142, 52, "Switched power strip", "your second way to stop", "outside")
    b.block("PS1", 12, 64, 142, 60, "48 V supply PS1", f"set to {sizing.SUPPLY:g} V, {sizing.LIMIT:g} A at most",
            "outside")
    b.block("PS2", 12, 228, 142, 52, "24 V adapter PS2", "", "outside")
    b.block("S0", 12, 310, 142, 56, "Emergency stop S0", "2 contacts that open", "stop")
    b.block("K1", 212, 64, 150, 60, "Contactor K1", f"behind fuse F1, {amps['F1']} A", "power")
    b.block("U2", 412, 64, 150, 60, "Regen clamp U2", "burns braking energy in R2", "power")
    b.block("XD1", 612, 64, 160, 60, "BUS + and star point XD0", "voltmeter H3 shows this voltage", "power")
    b.block("M1", 846, 64, 142, 60, "One motor M1", "X4 or X6", "drive")
    b.block("KR", 212, 228, 150, 138, "Relay module KR", f"behind fuse F4, {amps['F4']} A\nrelay 1: button released\n"
            "relay 2: contactor open\nrelay 3: permit", "stop")
    b.block("TA", 432, 228, 130, 138, "Teensy 4.1", "on its terminal adapter TA", "logic")
    b.block("U3", 612, 228, 160, 40, "CAN module U3", "", "logic")
    b.block("U5", 612, 282, 160, 40, "Load-cell amplifier U5", "", "logic")
    b.block("U6", 612, 336, 160, 40, "USB isolator U6", "", "logic")
    b.block("RT", 846, 180, 142, 40, "3 thermistors", "", "outside")
    b.block("BT1", 846, 282, 142, 40, "Load cell BT1", "", "outside")
    b.block("PC", 846, 336, 142, 40, "Computer", "", "outside")
    b.block("S2", 212, 462, 150, 36, "START S2", "", "stop")

    b.link(b.side("STRIP", "top"), b.side("PS1", "bottom"), SOFT)
    b.link(b.side("STRIP", "bottom"), b.side("PS2", "top"), SOFT)
    b.link(b.side("PS1", "right"), b.side("K1", "left"), POWER, "48 V", at=(172, 84))
    b.link(b.side("K1", "right"), b.side("U2", "left"), POWER)
    b.link(b.side("U2", "right"), b.side("XD1", "left"), POWER)
    b.link(b.side("XD1", "right"), b.side("M1", "left"), POWER, "3 m", at=(820, 84))
    b.link(b.side("PS2", "right"), b.side("KR", "left", 0.19), CONTROL, "24 V", at=(172, 244))
    b.link(b.side("S0", "right"), b.side("KR", "left", 0.8), CONTROL, both=True, text="3 m", at=(172, 328))
    b.link(b.side("KR", "top"), b.side("K1", "bottom"), CONTROL, "coil", at=(296, 176), anchor="start")
    b.link(b.side("S2", "top"), b.side("KR", "bottom"), CONTROL)
    b.link(b.side("KR", "right", 0.3), b.side("TA", "left", 0.3), SIGNAL, "stop,\nfeedback", at=(397, 246))
    b.link(b.side("TA", "left", 0.75), b.side("KR", "right", 0.75), SIGNAL, "permit", at=(397, 320))
    b.link(b.side("XD1", "bottom", 0.2), b.side("TA", "top", 0.8), SIGNAL, "bus voltage", via=((644, 176), (536, 176)),
           at=(590, 167))
    b.link(b.side("TA", "right", 0.145), b.side("U3", "left"), CAN, both=True)
    b.link(b.side("TA", "right", 0.535), b.side("U5", "left"), SIGNAL)
    b.link(b.side("TA", "right", 0.93), b.side("U6", "left"), SIGNAL, both=True)
    b.link(b.side("U3", "right"), b.side("M1", "bottom", 0.12), CAN, "CAN", via=((820, 248), (820, 150), (863, 150)),
           both=True, at=(806, 214), anchor="end")
    b.link(b.side("RT", "left"), b.side("TA", "top", 0.93), SIGNAL, via=((553, 200),), at=(700, 191),
           text="case, plate, air")
    b.link(b.side("BT1", "left"), b.side("U5", "right"), SIGNAL)
    b.link(b.side("PC", "left"), b.side("U6", "right"), SIGNAL, "USB", both=True)
    b.legend(400, 480)
    return s.render()


def table(w: Rig, title: str) -> str:
    """The table from above."""
    scale, head = 0.62, 40                              # px per mm
    s = Svg(1000, 560, title)
    s.text(8, 18, title, 15, bold=True)

    def box(x: float, y: float, dx: float, dy: float, name: str, text: str = "",
            color: str = PAPER) -> tuple[float, float]:
        """Millimetres on the table, from its left rear corner. Returns the middle in px."""
        s.rect(20 + x * scale, head + y * scale, dx * scale, dy * scale, color, INK, 1.5, 4)
        cx, cy = 20 + (x + dx / 2) * scale, head + (y + dy / 2) * scale
        lines = text.split("\n") if text else []
        s.text(cx, cy - 7 * len(lines), name, 12, INK, "middle", True)
        for i, line in enumerate(lines):
            s.text(cx, cy - 7 * len(lines) + 15 + 13 * i, line, 10, SOFT, "middle")
        return cx, cy

    long, wide = 1550, 710                              # mm, the part of the table that the picture shows
    s.rect(20, head, long * scale, wide * scale, "#fbf7ee", FAINT, 1.4, 6)
    s.text(28, head + 428, "table, at least 1.6 × 0.7 m", 11, SOFT)
    reach = lambda c: max(x.mm for x in w.wires.values() if x.cable == c) / 1000                        # noqa: E731

    def lead(points: list[tuple[float, float]], color: str, text: str, at: tuple[float, float],
             anchor: str = "middle") -> None:
        s.line(points, color, 3, round_=10)
        s.text(*at, text, 10.5, INK, anchor, True, halo=True)

    supply = box(30, 60, 220, 150, "48 V supply PS1", "OUTPUT button in front", "#fdeeee")
    west, broad, deep = 330, BOX[0], BOX[1]
    plate = box(west, 40, broad, deep, "Electronics box", "START on top, voltmeter in the door, door toward you",
                "#eef4fb")
    bx, by = 930, wide - BOARD[1]                       # its front edge level with that of the table: chapter 4, step 8
    s.rect(20 + bx * scale, head + by * scale, BOARD[0] * scale, BOARD[1] * scale, "#f3e3c3", INK, 1.5, 4)
    middle = 20 + (bx + BOARD[0] / 2) * scale, head + (by + BOARD[1] / 2) * scale
    s.circle(*middle, 48 * scale, "#fff6e0", INK, 1.5)
    s.text(middle[0], middle[1], "motor", 11, INK, "middle", True)
    s.text(20 + bx * scale + 10, head + (by + BOARD[1]) * scale - 14, "the rig on its board, clamped to the table",
           10.5, SOFT)
    stop = middle[0] + BUTTON[0] * scale, middle[1] - BUTTON[1] * scale
    s.rect(stop[0] - 21, stop[1] - 21, 42, 42, "#ffe066", INK, 1.5, 3)
    s.circle(*stop, 12, POWER, INK, 1.5)
    s.text(stop[0], stop[1] - 31, "S0", 12, INK, "middle", True)
    strip = box(30, 500, 330, 60, "Switched power strip", "", "#f4f5f7")
    computer = box(470, 430, 300, 200, "Computer", "you sit here", "#ebf7ef")

    left, right = 20 + west * scale, 20 + (west + broad) * scale
    end = 20 + 250 * scale
    lead([(end, supply[1] - 14), (left, supply[1] - 14)], POWER, f"{reach('C01'):g} m",
         ((end + left) / 2, supply[1] - 26))
    lead([(right, plate[1] - 34), (middle[0], plate[1] - 34), (middle[0], middle[1] - 48 * scale)], POWER,
         f"motor lead {reach('C21'):g} m", (right + 76, plate[1] - 46), "start")
    lead([(right, plate[1] + 6), (right + 24, plate[1] + 6), (right + 24, stop[1]), (stop[0] - 21, stop[1])], CONTROL,
         f"stop cable {reach('C03'):g} m", (right + 76, stop[1] - 12), "start")
    lead([(computer[0], head + (40 + deep) * scale), (computer[0], computer[1] - 100 * scale)], SIGNAL,
         f"USB {reach('C05'):g} m", (computer[0] + 8, head + 330 * scale), "start")
    lead([(supply[0] - 30, head + 210 * scale), (supply[0] - 30, strip[1] - 30 * scale)], INK, "mains",
         (supply[0] - 22, head + 350 * scale), "start")
    adapter = 20 + 290 * scale, head + 330 * scale
    s.rect(adapter[0] - 30, adapter[1] - 18, 60, 36, PAPER, INK, 1.5, 4)
    s.text(*adapter, "PS2", 11, INK, "middle", True)
    lead([(adapter[0], adapter[1] - 18), (adapter[0], plate[1] + 20), (left, plate[1] + 20)], CONTROL,
         f"24 V, {reach('C02'):g} m", (adapter[0] - 8, adapter[1] - 40), "end")
    lead([(adapter[0], adapter[1] + 18), (adapter[0], strip[1] - 30 * scale)], INK, "", adapter)
    s.text(8, 500, "Within your reach while you sit: the emergency stop S0, the switch of the strip, the OUTPUT "
           "button.", 11, INK, bold=True)
    s.text(8, 520, f"The wire from the box to the frame of the rig is {w.wires[105].mm / 1000:g} m long, the leads of "
           f"the load cell and the thermistors {reach('C09'):g} m.", 11, SOFT)
    return s.render()


def plug(title: str) -> str:
    """The plug on both motors and on the lead, with what each contact carries. Below: where the lead and the cap go."""
    s, mm = Svg(1000, 452, title), 17.0
    s.text(8, 18, title, 15, bold=True)

    def face(x: float, y: float, way: int, lead: bool) -> None:
        """way -1: turned half a turn, or seen in a mirror (then the upper contact stays above)."""
        up = 1 if lead else way
        at = lambda u, v: (x + way * u * mm, y + up * v * mm)                                           # noqa: E731
        body = "#f3d36b" if not lead else "#ead9a0"
        outline = (-7.0, -2.6), (1.6, -2.6), (3.0, -1.2), (3.0, 1.2), (1.6, 2.6), (-7.0, 2.6)
        s.polygon([at(*p) for p in outline], body, INK, 1.6)
        s.polygon([at(3.2, -2.5), at(6.9, -2.5), at(6.9, 2.5), at(3.2, 2.5)], body, INK, 1.6)
        for name, (u, v) in PLUG.items():
            px, py = at(u, v)
            power = name in ("VCC", "GND")
            s.circle(px, py, (1.0 if power else 0.42) * mm, "#3a3f45" if lead else "#d9b64a", INK, 1.4)
            if power:
                s.text(px, py, "+" if name == "VCC" else "−", 16, PAPER if lead else INK, "middle", True)
                s.text(px, y + 3.9 * mm, name, 13, POWER if name == "VCC" else INK, "middle", True)
            else:
                s.line([(px + way * 8, py), (px + way * 44, py)], CAN, 1.2)
                s.text(px + way * 48, py, name, 13, CAN, "end" if way < 0 else "start", True)

    for x, text in ((150, "X4 motor"), (500, "X6 motor: turned half a turn"), (850, "Lead, looking into its plug")):
        s.text(x, 58, text, 13, INK, "middle", True)
    face(130, 122, 1, False)
    face(530, 122, -1, False)
    face(870, 122, -1, True)
    lines = ("Motors standing on their output side, seen from outside. Read from the maker's 3D models, not yet seen "
             "on a real motor.",
             "The end with the two cut corners is GND. The two thin contacts lie beside it. The lead is the mirror "
             "image: it has holes where the motor has pins.")
    for i, line in enumerate(lines):
        s.text(8, 226 + 18 * i, line, 11.5, SOFT)

    x, y, r = 130, 352, 48                              # the motor on the rig, with a plug above and one below
    s.circle(x, y, r, "#e9ecef", INK, 1.6)
    s.text(x, y, "motor", 13, INK, "middle", True)
    s.wire([(x, y - r - 12), (x, y - r - 28), (330, y - r - 28)], "black", 5)
    s.rect(x - 20, y - r - 16, 40, 18, "#f3d36b", INK, 1.4, 2)
    s.rect(x - 20, y + r - 2, 40, 14, "#f3d36b", INK, 1.4, 2)
    s.rect(x - 27, y + r + 4, 54, 24, POWER, INK, 1.4, 5)
    s.text(x, y + r + 16, "cap", 13, PAPER, "middle", True)
    s.text(340, y - r - 28, "The lead goes into the upper plug.", 13, INK, bold=True)
    s.line([(x + 30, y + r + 16), (330, y + r + 16)], POWER, 1.2)
    s.text(340, y + r + 16, "The free plug gets a cap (XT30-CAP) or tape around it.", 13, POWER, bold=True)
    s.text(340, y + r + 34, "By the maker's drawing both plugs are joined inside: the free one carries 48 V as well.",
           11.5, SOFT)
    return s.render()
