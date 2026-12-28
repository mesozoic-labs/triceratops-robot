# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The rig as a machine with an operator: supplies, contacts, relays, contactor, the Teensy's firmware, and one failure.

It answers "what is on after this button?". The relay module and the contactor follow the voltages that solve.py finds,
the Teensy follows the rules of firmware/core/src/controller.cpp. Times are left out: only what is steady in the end
counts.
"""

from __future__ import annotations

from collections.abc import Callable
from copy import copy
from dataclasses import dataclass, field, replace

from electrical import calc
from electrical.rig import solve
from electrical.rig.net import Rig, load_rig
from electrical.rig.solve import STAR, Network, Part

RATIO = calc.ROBOT["controller"]["bus_voltage_divider"]
BUS = calc.BUS
PICK_UP, DROP_OUT = 12.0, 2.4       # V at K1's coil. It surely closes from 16.8 V (0.7 of 24 V, maker) and surely opens
# below 2.4 V (0.1 of 24 V, the lowest that IEC 60947-4-1 allows). In between the study takes the worse case.
INPUT_ON, INPUT_OFF = 2.5, 0.5      # V at an input of the relay module (maker)
RELAYS_WORK = 16.8                  # V, the relay module's lowest supply voltage (maker)
HIGH = 2.31                         # V, from here on the Teensy surely reads "high" (0.7 of 3.3 V, chip maker)
LIT = 6.0                           # V, from here on the voltmeter lights up (maker)
SPI = (("TA.10", "U5.CS"), ("TA.11", "U5.MOSI"), ("TA.12", "U5.MISO"), ("TA.13", "U5.SCLK"), ("TA.9", "U5.DRDY"))
CAN_NEEDS = 30.0                    # ohm between CAN high and low. Below this the CAN module is overloaded (half of 60)
STANDS = {"VIN": 5.5}               # V that a terminal of the Teensy stands. All others: 3.6 V
LEADS_AWAY = 0.001                  # A that a pin's own protection leads away (usual practice, no figure of the maker)
TOO_HOT = 60.0                      # W in the brake resistor for a long time: the thermal switch opens (estimated)


@dataclass(frozen=True)
class Failure:
    text: str = "nothing"
    cut: tuple[int, ...] = ()                           # wires that are broken or were forgotten
    shorts: tuple[tuple[str, str], ...] = ()            # terminals that touch
    closed: tuple[tuple[str, str], ...] = ()            # contacts that stay closed
    opened: tuple[tuple[str, str], ...] = ()            # contacts that stay open
    held: tuple[str, ...] = ()                          # what stays "on" or pressed: K1, KR.1, S2
    dead: tuple[str, ...] = ()                          # what never moves
    ohms: tuple[tuple[str, float], ...] = ()            # resistors with another value
    blown: tuple[str, ...] = ()                         # fuses
    supply: float = solve.SUPPLY
    parts: tuple[Part, ...] = ()
    off: tuple[str, ...] = ()                           # PS1, PS2 or USB: gives nothing. computer: says nothing
    stuck: bool | None = None                           # level at which the Teensy's permit pin is stuck
    group: str = ""                                     # wire, contact, part, core, neighbor
    shown: str = ""                                     # what shows it if none of the tests does

    def without(self, off: tuple[str, ...]) -> Failure:
        """The same failure, and these supplies give nothing."""
        return replace(self, off=off)


@dataclass
class Machine:
    failure: Failure = field(default_factory=Failure)
    w: Rig = field(default_factory=load_rig)
    board: bool = True              # the Teensy sits in its adapter
    plug: bool = True               # the motor's plug is in

    def __post_init__(self) -> None:
        self.moved: set[str] = set()
        self.hands: set[str] = set()                    # what a person holds pressed
        self.blown: set[str] = set()
        self.over: dict[str, tuple[float, float]] = {}  # terminals of the Teensy that ever got too much: V, and A
        self.mode, self.faults, self.output, self.chatters = "SETUP", "", False, False
        self.opened = False                             # has_opened_: the board saw K1 open since it last withdrew
        self.wanted = False                             # its permit, or since its start. wanted: the last `willing`
        self.jammed = False                             # contactor_stuck_: K1 did not open when it had to
        self.breaks(self.failure)

    def breaks(self, failure: Failure) -> Machine:
        """This failure happens now."""
        self.failure = failure
        self.moved = (self.moved | set(failure.held)) - set(failure.dead)
        self.blown |= set(failure.blown)
        return self.settle()

    def twin(self) -> Machine:
        """The same rig in the same state. What happens to one of them does not touch the other."""
        other = copy(self)
        other.moved, other.hands, other.blown = set(self.moved), set(self.hands), set(self.blown)
        other.over = dict(self.over)
        return other

    # --- what the operator and the computer do -----------------------------------------------------------------------

    def press(self, button: str) -> Machine:
        self.moved.add(button)
        self.hands.add(button)
        return self.settle()

    def release(self, button: str) -> Machine:
        self.hands.discard(button)
        if button not in self.failure.held:
            self.moved.discard(button)
        return self.settle()

    def start(self) -> Machine:
        self.press("S2")
        return self.release("S2")

    def switch(self, output: bool) -> Machine:
        self.output = output
        return self.settle()

    def select(self) -> Machine:
        """The computer names the profile. Only then does the board give its permit, unless there is power already."""
        if self.mode == "SETUP" and self.talks:
            self.mode, self.faults = ("FAULT", "CONTACTOR_STUCK") if self.jammed else ("OFF", "")
        return self.settle()

    def deselect(self) -> Machine:
        """The computer chooses no profile. The board takes its permit back."""
        if self.mode == "OFF" and self.talks:
            self.mode = "SETUP"
        return self.settle()

    def clear(self) -> Machine:
        if self.mode == "FAULT" and self.talks and self.bus <= BUS["trip"] and not self.jammed:
            self.mode, self.faults = "OFF", ""
        return self.settle()

    def arm(self) -> Machine:
        if self.mode == "OFF" and self.talks and self.opened and not self.stop and self.closed \
                and BUS["min"] <= self.bus <= BUS["clamp"]:
            self.mode = "ACTIVE"
        return self.settle()

    # --- what can be seen --------------------------------------------------------------------------------------------

    @property
    def usb(self) -> bool:
        """The board has power and talks. It stays silent once a short has pulled its supply down."""
        return self.board and "USB" not in self.failure.off and "board off" not in self.moved

    @property
    def talks(self) -> bool:
        """The board hears from the computer: twice a second, whatever its program does. A frozen one says nothing."""
        return self.usb and "computer" not in self.failure.off

    @property
    def willing(self) -> bool:
        """Nothing stands against the permit. In controller.cpp `alone_` means that the computer is silent."""
        return self.mode not in ("SETUP", "FAULT") and (self.talks or self.mode != "OFF")

    @property
    def agrees(self) -> bool:
        """What the firmware wants at its permit pin."""
        return self.opened and self.willing

    @property
    def permit(self) -> bool | None:
        """The level at the permit pin. None: the board has no power."""
        if not self.usb:
            return None
        return self.agrees if self.failure.stuck is None else self.failure.stuck

    @property
    def stop(self) -> bool:
        """The board believes that somebody asks for a stop."""
        return self.usb and self.net.volt("TA.2", "TA.GND1") >= HIGH

    @property
    def closed(self) -> bool:
        """The board believes that the contactor is closed."""
        return self.usb and self.net.volt("TA.3", "TA.GND1") < HIGH

    @property
    def bus(self) -> float:
        """The bus voltage as the board reads it."""
        return self.net.volt("TA.14", "TA.GND1") * RATIO if self.usb else 0.0

    @property
    def live(self) -> bool:
        """The board believes that there is power behind a closed contactor."""
        return self.closed and self.bus > BUS["min"]

    @property
    def sensors(self) -> tuple:
        """Thermistors, as share of 3.3 V, and the load cell in mV per V, as the computer shows them. An input that
        hangs in the air shows anything. Here it shows what nobody notices: "none", or a load cell without load."""
        n = self.net
        rail = n.volt("TA.3V3a", "TA.GND1")
        warm = tuple(1.0 if n.floats(f"TA.{pin}") else round(n.volt(f"TA.{pin}", "TA.GND1") / rail, 2)
                     for pin in (24, 25, 26, 27))
        lines = [n.net(a) for a, _ in SPI]
        amplifier = all(n.net(a) == n.net(b) for a, b in SPI) \
            and len({*lines, *(n.net(f"TA.{x}") for x in ("GND1", "3V3a", "VIN", "14"))}) == len(SPI) + 4 \
            and min(n.volt("U5.DVDD", "U5.DGND"), n.volt("U5.AVDD", "U5.AGND")) > 3.0
        if not amplifier:
            return warm, None
        if n.floats("U5.AIN0") or n.floats("U5.AIN1"):
            return warm, 0
        cell = 1000 * n.volt("U5.AIN0", "U5.AIN1") / n.volt("U5.AVDD", "U5.AGND")
        return warm, round(cell) if abs(cell) < 7.8 else "out of range"

    @property
    def answers(self) -> bool:
        """The motor has power and answers on the CAN bus. (One missing end resistor does not show on 3 m of cable.)"""
        n = self.net
        ways = (("U3.H", "M1.CANH"), ("U3.L", "M1.CANL"), ("TA.22", "U3.TX"), ("TA.23", "U3.RX"))
        others = {n.net(e) for e in ("M1.VCC", "M1.GND", STAR, "FRAME.stud", "TA.GND1", "TA.3V3a", "TA.VIN")}
        lines = {n.net(a) for a, _ in ways}
        if n.ohms([("U3.H", "U3.L")])[0] < CAN_NEEDS:
            return False
        return self.usb and all(n.net(a) == n.net(b) for a, b in ways) and len(lines) == 4 and not lines & others \
            and n.volt("U3.5V", "U3.GND") > 4.0 and self.motor > 20.0

    def too_much(self) -> list[str]:
        """What was more than the Teensy stands, also for a moment only. A big resistor in front makes it harmless."""
        return [f"{volt:.0f} V at terminal {t} of the Teensy" for t, (volt, amps) in self.over.items()
                if amps > LEADS_AWAY]

    @property
    def voltmeter(self) -> float:
        return 0.0 if "H3" in self.failure.dead else self.net.volt("H3.+", "H3.-")

    @property
    def motor(self) -> float:
        return self.net.volt("M1.VCC", "M1.GND")

    @property
    def power(self) -> bool:
        """The motor has power, or could have it at the next moment."""
        return self.motor > LIT or self.chatters

    def seen(self) -> tuple:
        """What a person can see and hear without opening anything: the computer's screen, the voltmeter, the click."""
        said = ("no answer",)
        if self.talks:
            said = self.stop, self.closed, round(self.bus / 3), *self.sensors, self.answers
        return (*said, self.voltmeter > LIT and round(self.voltmeter / 3), "K1" in self.moved, self.chatters,
                "PS1" in self.net.limited)

    # --- how it settles ----------------------------------------------------------------------------------------------

    def settle(self) -> Machine:
        """Until nothing moves any more. If it goes around in a circle, the worst state of the circle counts."""
        self.chatters, seen = False, []
        for _ in range(60):
            self._solve()
            state = (frozenset(self.moved), frozenset(self.blown), self.mode, self.faults, self.opened, self.jammed)
            if state in seen:
                circle = seen[seen.index(state):]
                self.chatters = any("K1" in moved for moved, *_ in circle)
                break
            seen.append(state)
            if not any(step() for step in self._steps()):
                break
        return self

    def _steps(self) -> tuple[Callable[[], bool], ...]:
        """From fast to slow. The first one that changes something wins, then the voltages are worked out again."""
        return self._fuses, self._supply_of_board, self._relays, self._contactor, self._board, self._heat

    def _solve(self) -> None:
        f, w = self.failure, self.w
        closed = [(c.a, c.b) for c in w.contacts()
                  if (c.a, c.b) in f.closed or ((c.by in self.moved) != c.rest and (c.a, c.b) not in f.opened)]
        ohms = dict(f.ohms)
        parts = [p if p.name not in ohms else Part(p.kind, p.a, p.b, ohms[p.name], name=p.name)
                 for p in solve.passive(w) if p.name not in self.blown]
        load = solve.MOTOR_WORKS if self.mode == "ACTIVE" else solve.MOTOR_IDLE
        parts += solve.electronics(w, [m for m in self.moved if m.startswith("KR.")], load) + list(f.parts)
        if self.output and "PS1" not in f.off:
            parts.append(solve.supply(f.supply))
        if "PS2" not in f.off:
            parts.append(solve.adapter())
        if self.usb:
            parts += solve.teensy(w, self.permit)
        self.net = Network(w, closed, parts, f.cut, f.shorts, self.plug, self.board)
        self.net.solve()
        for t in w.terminals("TA") if self.usb else ():
            volt, most = self.net.volt(f"TA.{t}", "TA.GND1"), STANDS.get(t, 3.6)
            if volt > most + 1e-6 or volt < -0.3:
                pin, zero = (f"TA.{t}", "TA.GND1") if volt > 0 else ("TA.GND1", f"TA.{t}")
                clamp = Part("diode", pin, zero, 1.0, most if volt > 0 else 0.3, name="clamp")
                held = Network(w, closed, [*parts, clamp], f.cut, f.shorts, self.plug, self.board)
                held.solve()
                before = self.over.get(t, (0.0, 0.0))
                self.over[t] = max(before, (volt, held.amps["clamp"]), key=lambda x: abs(x[0]))

    def _set(self, name: str, on: bool) -> bool:
        if name in self.failure.held or name in self.failure.dead or name in self.hands or on == (name in self.moved):
            return False
        (self.moved.add if on else self.moved.discard)(name)
        return True

    def _fuses(self) -> bool:
        burnt = {d for d in ("F1", "F4") if d not in self.blown
                 and abs(self.net.amps.get(d, 0)) > calc.blow_current(self.w.devices[d]["amps"])}
        self.blown |= burnt
        return bool(burnt)

    def _supply_of_board(self) -> bool:
        low = self.usb and (self.net.volt("TA.VIN", "TA.GND1") < 4.0 or self.net.volt("TA.3V3a", "TA.GND1") < 3.0)
        return low and self._set("board off", True)

    def _relays(self) -> bool:
        works = self.net.volt("KR.V+", "KR.GND") >= RELAYS_WORK
        changed = False
        for n in "123":
            volt = self.net.volt(f"KR.IN{n}", "KR.GND")
            if not works or volt <= INPUT_OFF:
                changed |= self._set(f"KR.{n}", False)
            elif volt >= INPUT_ON:
                changed |= self._set(f"KR.{n}", True)
        return changed

    def _contactor(self) -> bool:
        volt = abs(self.net.volt("K1.A1", "K1.A2"))
        return self._set("K1", volt >= (DROP_OUT if "K1" in self.moved else PICK_UP))

    def _board(self) -> bool:
        """controller.cpp: over-voltage, and power that does not go without the permit or after a stop, in every state
        with a profile. The rest while a motor works. A fault stays until somebody clears it."""
        if not self.usb:                                # when its power comes back, it starts from the beginning
            self.mode, self.faults, self.opened, self.jammed, self.wanted = "SETUP", "", False, False, False
            return False
        before = self.opened, self.jammed, self.mode, self.faults
        self.opened &= self.willing or not self.wanted
        self.wanted = self.willing
        self.opened |= not self.closed
        self.jammed = self.closed and (self.jammed or self.live and (self.stop or not self.agrees))
        works = self.mode == "ACTIVE"
        reasons = {"BUS_OVERVOLTAGE": self.bus > BUS["trip"], "CONTACTOR_STUCK": self.jammed,
                   "HOST_TIMEOUT": works and not self.talks,
                   "STOP_REQUEST": works and self.stop, "CONTACTOR_OPEN": works and not self.closed,
                   "BUS_UNDERVOLTAGE": works and self.bus < BUS["min"], "DRIVES_LOST": works and not self.answers}
        if self.mode != "SETUP" and any(reasons.values()):
            self.mode, known = "FAULT", self.faults.split(", ")
            self.faults = ", ".join(name for name, there in reasons.items() if there or name in known)
        return before != (self.opened, self.jammed, self.mode, self.faults)

    def _heat(self) -> bool:
        return self.net.amps.get("R2", 0.0) ** 2 * 2.0 > TOO_HOT and self._set("TH1", True)
