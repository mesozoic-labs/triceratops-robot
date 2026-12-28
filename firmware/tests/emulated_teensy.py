# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""An emulated Teensy 4.1 that runs the finished image, trike.hex, instruction by instruction.

The processor comes from Unicorn (pip install unicorn). The rest of the chip is modeled below after NXP's i.MX RT1060
reference manual, only as far as this program and the Teensy core use it. The models answer at once where the chip would
take a moment. So this finds an image that does not start, that crashes, that waits for something for ever, or that uses
a peripheral in the wrong way. It proves nothing about electrical behavior, and its times are only estimates.
"""

from __future__ import annotations

import heapq
import itertools
import math
import struct
import subprocess
from pathlib import Path
from typing import Callable

from unicorn import (UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_INSN_INVALID, UC_HOOK_INTR, UC_HOOK_MEM_INVALID,
                     UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_MODE_THUMB, Uc, UcError)
from unicorn.arm_const import (UC_ARM_REG_C1_C0_2, UC_ARM_REG_CPSR, UC_ARM_REG_FPEXC, UC_ARM_REG_LR, UC_ARM_REG_PC,
                               UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_CPU_ARM_MAX)

FLASH, FLASH_SIZE = 0x60000000, 8 << 20
PERIPHERALS, PERIPHERALS_SIZE = 0x40000000, 0x02100000
CORE = 0xE0000000                 # interrupt controller, cycle counter and other parts of the processor
CAN_CLOCK = 0x400FC020            # CCM_CSCMR2
CPU_MHZ = 600
SLICE = 600                       # instructions between two looks at the peripherals: 1 us at one per clock
PATIENCE = 200.0                  # us: how far time may jump at once while the program only waits
RETURN = 0xFFFFFFF8               # an interrupt ends by jumping here


class Crash(Exception):
    """The program did something it must not do."""


class WatchdogReset(Exception):
    """The program did not feed the watchdog in time."""


def read_hex(path: Path) -> bytearray:
    """Intel hex, as the Teensy Loader reads it."""
    image, high = bytearray(b"\xff" * FLASH_SIZE), 0
    for line in path.read_text().split():
        raw = bytes.fromhex(line[1:])
        if sum(raw) & 0xFF:
            raise ValueError(f"{path}: wrong checksum in {line}")
        count, address, kind = raw[0], raw[1] << 8 | raw[2], raw[3]
        if kind == 0:
            at = high + address - FLASH
            image[at:at + count] = raw[4:4 + count]
        elif kind == 4:
            high = (raw[4] << 8 | raw[5]) << 16
    return image


class Can:
    """One FlexCAN controller. Frames that the program sends go to `on_frame(id, data)`."""

    FRAME_US = 125.0
    MAIN_AFTER_RESET = 0x5900000F

    def __init__(self, chip: Teensy, base: int, irq: int, pad: int) -> None:
        self.chip, self.base = chip, base
        self.wire = "transceiver"  # on its input. "open": nothing there. "low": it touches 0 V
        self._kept = False         # the level of an open input
        chip.on_write(pad, self._write_pad)
        self.on_frame: Callable[[int, bytes], None] = lambda identifier, data: None
        self.blocked = False       # every frame fails, and is tried again and again
        self.bus_off = False
        self.main, self.mask, self.flags = self.MAIN_AFTER_RESET, 0, 0
        self.fifo: list[tuple[int, bytes]] = []
        self.sending: int | None = None
        self.received = self.lost = 0
        chip.smart(base + 0x00, lambda: self.main, self._write_main)
        chip.smart(base + 0x20, lambda: 0x20 if self.bus_off else 0, lambda v: None)
        chip.smart(base + 0x28, lambda: self.mask, self._write_mask)
        chip.smart(base + 0x30, lambda: self.flags, self._clear)
        for box in range(8, 32):
            chip.on_write(base + 0x80 + 16 * box, lambda value: self.chip.soon(self._arbitrate))
        chip.line(irq, lambda: bool(self.flags & self.mask))

    def _write_pad(self, value: int) -> None:
        """A pull-up makes an open input high. Without one the pad only keeps the level that it had."""
        if value & 1 << 13:
            self._kept = bool(value >> 14 & 3)

    def _write_main(self, value: int) -> None:
        if value & 1 << 25:                                  # reset
            self.main = self.MAIN_AFTER_RESET
            self.mask = self.flags = 0
            self.bus_off, self.sending = False, None
            self.fifo.clear()
            return
        # Nobody knows whether a real controller halts while its input is low. This one never does, unless it is halted.
        low = self.wire == "low" or self.wire == "open" and not self._kept
        deaf = low and not self.main & 1 << 24
        halted = value & 1 << 28 and value & 1 << 30 and self.sending is None and not self.bus_off and not deaf
        self.main = value & ~(1 << 20 | 1 << 24 | 1 << 27) | (1 << 24 | 1 << 27 if halted else 0)
        if not halted:
            self.chip.soon(self._arbitrate)

    def _write_mask(self, value: int) -> None:
        self.mask = value

    def _clear(self, ones: int) -> None:
        self.flags &= ~ones
        if ones & 1 << 5 and self.fifo:
            self.fifo.pop(0)
            self._show()

    def _show(self) -> None:
        if self.fifo:
            identifier, data = self.fifo[0]
            words = struct.unpack(">2I", data)
            self.chip.put(self.base + 0x80, struct.pack("<4I", 8 << 16, identifier << 18, *words))
            self.flags |= 1 << 5

    def _arbitrate(self) -> None:
        if self.sending is not None or self.bus_off or self.main & (1 << 24 | 1 << 31):
            return
        boxes = self.chip.get(self.base + 0x80, 16 * 32)
        waiting = [box for box in range(8, 32) if boxes[16 * box + 3] & 0x0F == 0xC]
        if not waiting:
            return
        if self.chip.word(self.base + 0x04) & 1 << 4:         # CTRL1: the lowest mailbox first, or the lowest ID
            self.sending = min(waiting)
        else:
            self.sending = min(waiting, key=lambda box: self.chip.word(self.base + 0x84 + 16 * box))
        self.chip.after(self.FRAME_US, self._sent)

    def timing(self) -> tuple[float, float]:
        """Bits per second, and the point within a bit at which it is read, from 0 to 1."""
        select = self.chip.word(CAN_CLOCK)
        clock = {0: 60e6, 1: 24e6, 2: 80e6}[select >> 8 & 3] / ((select >> 2 & 63) + 1)
        control = self.chip.word(self.base + 0x04)
        before = 1 + (control & 7) + 1 + (control >> 19 & 7) + 1
        whole = before + (control >> 16 & 7) + 1
        return clock / ((control >> 24) + 1) / whole, before / whole

    def _sent(self) -> None:
        box, self.sending = self.sending, None
        if box is None or self.bus_off:
            return
        if not self.blocked:
            at = self.base + 0x80 + 16 * box
            control, identifier, *words = struct.unpack("<4I", self.chip.get(at, 16))
            self.chip.put(at, struct.pack("<I", 0x08000000))
            self.flags |= 1 << box
            self.on_frame(identifier >> 18, struct.pack(">2I", *words))
        if self.main & 1 << 28:
            self._write_main(self.main)                       # it was waiting to halt
        self._arbitrate()

    def receive(self, identifier: int, data: bytes) -> None:
        """A frame from another node."""
        if self.main & 1 << 24 or not self.main & 1 << 29:
            return
        if len(self.fifo) >= 6:
            self.lost += 1
            return
        self.received += 1
        self.fifo.append((identifier, data))
        if len(self.fifo) == 1:
            self._show()


class Usb:
    """The USB port and the computer at its other end."""

    def __init__(self, chip: Teensy) -> None:
        self.chip, base = chip, 0x402E0000
        self.reading = True
        self.output = bytearray()  # what the program has sent
        self.packet, self.rate = 512, 40.0
        self._sending = self._receiving = False
        self._status = self._setup = self._complete = self._primed = self._interrupts = 0
        self._next: dict[int, int] = {}
        self._input: list[bytes] = []
        self._timer = 0
        chip.on_read(base + 0x140, lambda v: v & ~2)
        chip.smart(base + 0x144, lambda: self._status, self._clear("_status"))
        chip.smart(base + 0x148, lambda: self._interrupts, lambda v: setattr(self, "_interrupts", v))
        chip.smart(base + 0x1AC, lambda: self._setup, self._clear("_setup"))
        chip.smart(base + 0x1B0, lambda: 0, self._prime)
        chip.smart(base + 0x1B4, lambda: 0, self._flush)
        chip.smart(base + 0x1B8, lambda: self._primed, lambda v: None)
        chip.smart(base + 0x1BC, lambda: self._complete, self._clear("_complete"))
        chip.on_write(base + 0x84, self._start_timer)
        chip.line(113, lambda: bool(self._status & self._interrupts))
        self.base = base

    def _clear(self, name: str) -> Callable[[int], None]:
        return lambda ones: setattr(self, name, getattr(self, name) & ~ones)

    def _start_timer(self, value: int) -> None:
        self._timer += 1
        if value >> 31:
            mine = self._timer
            length = self.chip.word(self.base + 0x80) + 1

            def ring() -> None:
                if mine == self._timer:
                    self._status |= 1 << 24
            self.chip.after(length, ring)

    def _head(self, endpoint: int, to_computer: bool) -> int:
        return self.chip.word(self.base + 0x158) + 64 * (2 * endpoint + to_computer)

    def _prime(self, mask: int) -> None:
        for bit in range(32):
            if mask >> bit & 1:
                self._next[bit] = self.chip.word(self._head(bit & 15, bit > 15) + 8)
                self._primed |= 1 << bit
        self.chip.soon(self._move)

    def _flush(self, mask: int) -> None:
        self._primed &= ~mask

    def _finish(self, bit: int, transfer: int, left: int) -> None:
        following, status = struct.unpack("<2I", self.chip.get(transfer, 8))
        self.chip.put(transfer + 4, struct.pack("<I", left << 16 | status & 0x8000))
        self._complete |= 1 << bit
        self._status |= 1
        if following & 1:
            self._primed &= ~(1 << bit)
        else:
            self._next[bit] = following

    def _move(self) -> None:
        """Carries out every transfer for which both sides are ready."""
        while self._primed >> 16 & 1:                                     # answers to control requests
            self._finish(16, self._next[16], 0)
        if self._primed >> 20 & 1 and self.reading and not self._sending:   # data to the computer
            transfer = self._next[20]
            _, status, pointer = struct.unpack("<3I", self.chip.get(transfer, 12))
            size = status >> 16 & 0x7FFF
            self._sending = True
            self.chip.after(size / self.rate, lambda: self._sent(transfer, pointer, size))
        while self._primed & 1:                                           # a control request
            self._take(0, self._control.pop(0) if self._control else b"")
        if self._primed >> 3 & 1 and self._input and not self._receiving:   # data from the computer
            self._receiving = True
            self.chip.after(len(self._input[0]) / self.rate, self._received)

    def _take(self, bit: int, data: bytes) -> None:
        transfer = self._next[bit]
        _, status, pointer = struct.unpack("<3I", self.chip.get(transfer, 12))
        self.chip.put(pointer, data) if data else None
        self._finish(bit, transfer, (status >> 16 & 0x7FFF) - len(data))

    def _received(self) -> None:
        self._receiving = False
        if self._primed >> 3 & 1:
            self._take(3, self._input.pop(0))
        self._move()

    def _sent(self, transfer: int, pointer: int, size: int) -> None:
        self._sending = False
        if self._primed >> 20 & 1:
            self.output += self.chip.get(pointer, size)
            self._finish(20, transfer, 0)
            self._move()

    def setup(self, kind: int, value: int = 0, data: bytes = b"") -> None:
        """One control request from the computer."""
        self._control = [data] if data else []
        self.chip.put(self._head(0, False) + 40, struct.pack("<4H", kind, value, 0, len(data)))
        self._setup |= 1
        self._status |= 1
        self.chip.run(200)

    _control: list[bytes] = []

    def plug_in(self, fast: bool = True) -> None:
        """Fast is 480 Mbit/s. An isolator in the cable lets only 12 Mbit/s through, in packets of 64 bytes."""
        self.packet, self.rate = (512, 40.0) if fast else (64, 1.0)     # bytes, and bytes per us, a careful guess
        self._status |= 1 << 6 | 1 << 2         # reset, and a new speed
        self.chip.put(self.base + 0x184, struct.pack("<I", fast << 9))
        self.chip.run(200)
        self.setup(0x0500, 5)                   # address
        self.setup(0x0900, 1)                   # configuration

    def open(self) -> None:
        self.setup(0x2021, 0, struct.pack("<I3B", 115200, 0, 0, 8))
        self.setup(0x2221, 3)

    def close(self) -> None:
        self.setup(0x2221, 0)

    def write(self, data: bytes) -> None:
        self._input += [data[i:i + self.packet] for i in range(0, len(data), self.packet)]
        self._move()

    def read(self, on: bool) -> None:
        """Off: the computer has the port open and does not read what comes, or the cable is out."""
        self.reading = on
        self._move()


class LoadCellAmplifier:
    """An ADS1220 on SPI: the commands of its datasheet, section 8.5.3, as far as the program uses them."""

    PERIOD_US = 2072 / 4.096

    def __init__(self, chip: Teensy) -> None:
        self.chip = chip
        self.connected = True
        self.code = 1_073_742         # 1 mV/V at a gain of 128
        self.registers = [0, 0, 0, 0]
        self._bytes: list[int] = []
        self._reply: list[int] = []
        self._run = 0
        chip.smart(0x403A0000 + 0x5C, lambda: 1 << 16, lambda v: None)
        chip.on_write(0x403A0000 + 0x64, self._transfer)

    def _transfer(self, value: int) -> None:
        reply = 0xFF
        if self.connected and not self.chip.level(10):
            self._bytes.append(value & 0xFF)
            reply = self._reply.pop(0) if self._reply else 0
            self._command()
        self.chip.put(0x403A0000 + 0x74, struct.pack("<I", reply))

    def _command(self) -> None:
        first = self._bytes[0]
        if first == 0x06:
            self.registers = [0, 0, 0, 0]
            self._run += 1
        elif first == 0x08:
            self._run += 1
            self.chip.after(self.PERIOD_US, lambda mine=self._run: self._sample(mine))
        elif first & 0xF0 == 0x40:
            if len(self._bytes) < 2 + (first & 3):
                return
            at = first >> 2 & 3
            self.registers[at:at + len(self._bytes) - 1] = self._bytes[1:]
        elif first & 0xF0 == 0x20:
            if len(self._bytes) == 1:
                self._reply = self.registers[first >> 2 & 3:][:1 + (first & 3)]
                return
            if self._reply:
                return
        self._bytes = []

    def _sample(self, mine: int) -> None:
        if mine != self._run or not self.connected:
            return
        self._reply = list((self.code & 0xFFFFFF).to_bytes(3, "big"))
        self._bytes = []
        self.chip.drive(9, True)
        self.chip.drive(9, False)
        self.chip.after(self.PERIOD_US, lambda: self._sample(mine))


class Teensy:
    # Teensy pin: port and bit. After the schematic of the Teensy 4.1, for the pins that robot.yaml uses.
    PINS = {2: (9, 4), 3: (9, 5), 4: (9, 6), 5: (9, 8), 6: (7, 10), 7: (7, 17), 8: (7, 16), 9: (7, 11), 10: (7, 0)}
    # Analog pin: converter and channel.
    ANALOG = {14: (0, 7), 15: (0, 8), 24: (0, 1), 25: (0, 2), 26: (1, 3), 27: (1, 4)}

    def __init__(self, folder: Path, flash: bytearray | None = None, reset_status: int = 1) -> None:
        listing = subprocess.run(["arm-none-eabi-nm", "-C", str(folder / "trike.elf")], check=True, capture_output=True,
                                 text=True).stdout
        self.symbols = {name: int(address, 16) for address, _, name in
                        (line.split(" ", 2) for line in listing.splitlines() if line[0] != " ")}
        self.now = 0.0             # us since the reset
        self.accesses = 0          # to peripherals
        self.volts = {pin: 0.0 for pin in self.ANALOG}
        self.levels: dict[int, bool] = {}
        self.on_output: Callable[[int, bool], None] = lambda pin, level: None
        self.wiring: Callable[[int, bool], None] = lambda pin, level: None     # what an output switches outside
        self.erased: list[int] = []
        self.on_erase: Callable[[], None] = lambda: None
        self.erase_time = 45_000.0           # us, typical. 400,000 at worst (maker of the flash memory)
        self._events: list = []
        self._order = itertools.count()
        self._soon: list[Callable[[], None]] = []
        self._read: dict[int, Callable[[], int]] = {}
        self._write: dict[int, Callable[[int], None]] = {}
        self._lines: dict[int, Callable[[], bool]] = {}
        self._enabled: set[int] = set()
        self._stack: list = []
        self._priority = 256
        self._tick_due = False
        self._problem: str | None = None
        self._returned = False
        self._deadline = math.inf  # of the watchdog

        self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        uc.ctl_set_cpu_model(UC_CPU_ARM_MAX)     # Unicorn's Cortex-M7 has no double precision
        uc.reg_write(UC_ARM_REG_C1_C0_2, uc.reg_read(UC_ARM_REG_C1_C0_2) | 0xF << 20)
        uc.reg_write(UC_ARM_REG_FPEXC, 1 << 30)
        for start, size in ((0, 512 << 10), (0x20000000, 512 << 10), (0x20200000, 512 << 10), (FLASH, FLASH_SIZE),
                            (PERIPHERALS, PERIPHERALS_SIZE), (CORE, 1 << 20), (RETURN & ~0xFFF, 0x1000)):
            uc.mem_map(start, size)
        self.put(FLASH, bytes(flash if flash is not None else read_hex(folder / "trike.hex")))

        uc.hook_add(UC_HOOK_MEM_WRITE, self._written, begin=PERIPHERALS, end=PERIPHERALS + PERIPHERALS_SIZE - 1)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._written, begin=CORE, end=CORE + 0xFFFFF)
        uc.hook_add(UC_HOOK_MEM_READ, self._reading, begin=PERIPHERALS, end=PERIPHERALS + PERIPHERALS_SIZE - 1)
        uc.hook_add(UC_HOOK_MEM_INVALID, self._invalid)
        for trap in (0, self.symbols["_ebss"]):              # the core sets these two in the memory protection unit
            uc.hook_add(UC_HOOK_MEM_READ | UC_HOOK_MEM_WRITE, self._trapped, begin=trap, end=trap + 31)
        uc.hook_add(UC_HOOK_CODE, self._back, begin=RETURN & ~0xFFF, end=0xFFFFFFFF)
        uc.hook_add(UC_HOOK_INTR, self._exception)
        uc.hook_add(UC_HOOK_INSN_INVALID, self._other_instruction)
        for name, action in (("eepromemu_flash_write", self._program), ("eepromemu_flash_erase_sector", self._erase)):
            uc.hook_add(UC_HOOK_CODE, action, begin=self.symbols[name], end=self.symbols[name] + 1)

        self._ports(reset_status)
        self.can = [Can(self, 0x401D0000, 36, 0x401F8310), Can(self, 0x401D4000, 37, 0x401F82B8),
                    Can(self, 0x401D8000, 154, 0x401F8298)]
        self.usb = Usb(self)
        self.amplifier = LoadCellAmplifier(self)
        for pin in self.PINS:
            self.drive(pin, True)                    # every input has a pull-up, inside or outside the chip
        # Where the program only waits, time may pass faster: in two loops of the core, and between two calls of wait().
        self._waits = [self._span(name) for name in ("ResetHandler2", "delay")]
        self._calls = 0
        wait = self.symbols["trike::teensy::TeensyBoard::wait()"] & ~1
        uc.hook_add(UC_HOOK_CODE, self._wait_called, begin=wait, end=wait + 1)
        uc.reg_write(UC_ARM_REG_CPSR, uc.reg_read(UC_ARM_REG_CPSR) & ~0x80)   # interrupts allowed
        uc.reg_write(UC_ARM_REG_SP, 0x20208000)
        uc.reg_write(UC_ARM_REG_PC, self.word(FLASH + 0x1004) | 1)

    # --- memory ---

    def get(self, address: int, size: int) -> bytes:
        return bytes(self.uc.mem_read(address, size))

    def put(self, address: int, data: bytes) -> None:
        self.uc.mem_write(address, data)

    def word(self, address: int) -> int:
        return int.from_bytes(self.uc.mem_read(address, 4), "little")

    def variable(self, name: str, size: int = 4) -> int:
        return int.from_bytes(self.get(self.symbols[name], size), "little")

    def smart(self, address: int, read: Callable[[], int], write: Callable[[int], None]) -> None:
        """A register that is more than memory."""
        self._read[address], self._write[address] = read, write

    def on_write(self, address: int, action: Callable[[int], None]) -> None:
        self._write[address] = action

    def on_read(self, address: int, fix: Callable[[int], int]) -> None:
        """A register that is memory, except for bits that the chip changes by itself."""
        self._read[address] = lambda: fix(self.word(address))

    def line(self, irq: int, active: Callable[[], bool]) -> None:
        self._lines[irq] = active

    def _written(self, uc, access, address, size, value, data) -> None:
        self.accesses += 1
        action = self._write.get(address)
        if action:
            action(value & (1 << 8 * size) - 1)

    def _reading(self, uc, access, address, size, value, data) -> None:
        self.accesses += 1
        read = self._read.get(address & ~3)
        if read:
            self.put(address & ~3, struct.pack("<I", read() & 0xFFFFFFFF))

    def hang(self, function: str) -> None:
        """From now on the program gets stuck when it calls this function."""
        at = self.symbols[function] & ~1
        self.patch(function, b"\xfe\xe7")               # an instruction that jumps to itself
        self._waits.append(range(at, at + 2))

    def patch(self, function: str, instructions: bytes) -> None:
        self.put(self.symbols[function] & ~1, instructions)
        self.uc.ctl_flush_tb()

    # --- what must not happen ---

    def where(self) -> str:
        pc = self.uc.reg_read(UC_ARM_REG_PC)
        name = max((a, n) for n, a in self.symbols.items() if a & ~1 <= pc)[1] if self.symbols else "?"
        return f"at 0x{pc:08X} in {name}"

    def _fail(self, problem: str) -> None:
        self._problem = self._problem or f"{problem} {self.where()} after {self.now / 1000:.1f} ms"
        self.uc.emu_stop()

    def _invalid(self, uc, access, address, size, value, data) -> bool:
        self._fail(f"access to 0x{address:08X}, where there is nothing,")
        return False

    def _trapped(self, uc, access, address, size, value, data) -> None:
        if self.word(0xE000ED94) & 1:                # the memory protection unit is on
            self._fail("null pointer or stack overflow")

    def _exception(self, uc, number, data) -> None:
        self._fail(f"exception {number}")

    def _other_instruction(self, uc, data) -> bool:
        """Reads of two special registers, which the processor model does not know."""
        pc = uc.reg_read(UC_ARM_REG_PC)
        first, second = struct.unpack("<2H", self.get(pc, 4))
        if first == 0xF3EF and second & 0xFF in (0x05, 0x10):
            value = (16 if self._stack else 0) if second & 0xFF == 0x05 else uc.reg_read(UC_ARM_REG_CPSR) >> 7 & 1
            uc.reg_write(UC_ARM_REG_R0 + (second >> 8 & 15), value)
            uc.reg_write(UC_ARM_REG_PC, pc + 4 | 1)
            return True
        self._fail(f"instruction {first:04X} {second:04X}")
        return False

    # --- time and interrupts ---

    def after(self, microseconds: float, action: Callable[[], None]) -> None:
        heapq.heappush(self._events, (self.now + microseconds, next(self._order), action))

    def soon(self, action: Callable[[], None]) -> None:
        """Between two slices, when the registers hold what the program has written."""
        self._soon.append(action)

    def run(self, microseconds: float, until: Callable[[], bool] = lambda: False) -> bool:
        end = self.now + microseconds
        while self.now < end:
            self.step(end)
            if until():
                return True
        return until()

    def step(self, end: float) -> None:
        """One slice of the program, then the time it took, then what the peripherals do."""
        uc = self.uc
        interrupted = self._interrupt()
        uc.mem_write(0xE0001004, struct.pack("<I", int(self.now * CPU_MHZ) & 0xFFFFFFFF))     # the cycle counter
        self._calls = 0
        pc = uc.reg_read(UC_ARM_REG_PC)
        waited = any(pc in span for span in self._waits)
        try:
            uc.emu_start(pc | 1, 0, count=SLICE)
        except UcError as error:
            self._fail(str(error))
        if self._problem:
            raise Crash(self._problem)
        while self._soon:
            self._soon.pop(0)()
        if self._returned:
            self._returned = False
            context, self._priority = self._stack.pop()
            uc.context_restore(context)
        self.now += SLICE / CPU_MHZ
        if self._calls > 1 or waited and not interrupted and any(uc.reg_read(UC_ARM_REG_PC) in w for w in self._waits):
            following = self._events[0][0] if self._events else end
            self.now = max(self.now, min(following, self.now + PATIENCE, end))
        while self._events and self._events[0][0] <= self.now:
            heapq.heappop(self._events)[2]()
        if self.now > self._deadline:
            raise WatchdogReset(f"after {self.now / 1000:.0f} ms")

    def _wait_called(self, uc, address, size, data) -> None:
        self._calls += 1
        if self._calls > 1 and not self._stack:         # nothing has happened since the first call
            uc.emu_stop()

    def _span(self, name: str) -> range:
        start = self.symbols[name] & ~1
        return range(start, min(a for a in self.symbols.values() if a > start + 1))

    def _interrupt(self) -> bool:
        waiting = [(self.get(0xE000E400 + irq, 1)[0], 16 + irq) for irq, active in self._lines.items()
                   if active() and irq in self._enabled]
        if self._tick_due:
            waiting.append((32, 15))
        uc = self.uc
        if not waiting or min(waiting)[0] >= self._priority or uc.reg_read(UC_ARM_REG_CPSR) & 0x80:
            return False
        priority, vector = min(waiting)
        if vector == 15:
            self._tick_due = False
        self._stack.append((uc.context_save(), self._priority))
        self._priority = priority
        uc.reg_write(UC_ARM_REG_SP, uc.reg_read(UC_ARM_REG_SP) - 0x80 & ~7)
        uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
        uc.reg_write(UC_ARM_REG_PC, self.word(self.word(0xE000ED08) + 4 * vector) | 1)
        return True

    def _back(self, uc, address, size, data) -> None:
        self._returned = True
        uc.emu_stop()

    # --- the simple peripherals ---

    def _ports(self, reset_status: int) -> None:
        # Clocks and USB transceiver have addresses that set, clear and toggle bits.
        for at in range(0x400D8000, 0x400DA000, 4):
            if at & 12:
                self.on_write(at, lambda v, at=at: self._change_bits(at, v))
        for at in (0x400D8000, 0x400D8010, 0x40080000):   # clock generators and voltage regulator: ready at once
            self.on_read(at, lambda v: v | 1 << 31)
        self.on_read(0x402A4000, lambda v: v & ~1)        # port for extra memory: resets and answers at once, and
        self.on_read(0x402A4014, lambda v: 1)             # there is none
        self.put(CAN_CLOCK, struct.pack("<I", 0x13192F06))    # after a reset it is switched off
        self._status_of_reset = reset_status
        self.smart(0x400F8008, lambda: self._status_of_reset,
                   lambda v: setattr(self, "_status_of_reset", self._status_of_reset & ~v))
        for irq_word in range(8):
            self.on_write(0xE000E100 + 4 * irq_word, lambda v, w=irq_word: self._enable(w, v, True))
            self.on_write(0xE000E180 + 4 * irq_word, lambda v, w=irq_word: self._enable(w, v, False))
        self.on_write(0xE000E010, lambda v: self.after(1000, self._tick) if v & 1 else None)
        # Watchdog: 16-bit registers.
        self.on_write(0x400B8000, self._start_watchdog)
        self.on_write(0x400B8002, self._feed_watchdog)
        # Timers of the IntervalTimer library.
        self._timers = [0, 0, 0, 0]
        self._rung = [0, 0, 0, 0]
        for n in range(4):
            at = 0x40084100 + 16 * n
            self.on_write(at + 8, lambda v, n=n: self._start_timer(n, v))
            self.smart(at + 12, lambda n=n: self._rung[n], lambda v, n=n: self._rung.__setitem__(n, 0))
        self.line(122, lambda: any(self._rung))
        # Analog converters: a result at once.
        for n, base in enumerate((0x400C4000, 0x400C8000)):
            self.on_write(base, lambda v, n=n, b=base: self._convert(n, b, v))
            self.smart(base + 0x20, lambda: 1, lambda v: None)
            self.on_read(base + 0x48, lambda v: v & ~0x80)          # its calibration is over
        # Digital pins.
        self._interrupt_flags = {port: 0 for port in (6, 7, 8, 9)}
        for port in (6, 7, 8, 9):
            base = 0x42000000 + 0x4000 * (port - 6)
            self.on_write(base + 0x84, lambda v, p=port: self._output(p, v, True))
            self.on_write(base + 0x88, lambda v, p=port: self._output(p, v, False))
            self.smart(base + 0x18, lambda p=port: self._interrupt_flags[p],
                       lambda v, p=port: self._interrupt_flags.__setitem__(p, self._interrupt_flags[p] & ~v))
        self.line(157, lambda: any(flags & self.word(0x42000014 + 0x4000 * (port - 6))
                                   for port, flags in self._interrupt_flags.items()))

    def _change_bits(self, address: int, bits: int) -> None:
        register = address & ~12
        old = self.word(register)
        self.put(register, struct.pack("<I", {4: old | bits, 8: old & ~bits, 12: old ^ bits}[address & 12]))

    def _enable(self, word: int, ones: int, on: bool) -> None:
        irqs = {32 * word + bit for bit in range(32) if ones >> bit & 1}
        self._enabled = self._enabled | irqs if on else self._enabled - irqs

    def _tick(self) -> None:
        self._tick_due = True
        self.after(1000, self._tick)

    def _start_timer(self, n: int, value: int) -> None:
        self._timers[n] += 1
        if value & 1:
            period = (self.word(0x40084100 + 16 * n) + 1) / 24.0
            self.after(period, lambda mine=self._timers[n]: self._ring(n, mine, period))

    def _ring(self, n: int, mine: int, period: float) -> None:
        if mine == self._timers[n]:
            self._rung[n] = 1
            self.after(period, lambda: self._ring(n, mine, period))

    def _start_watchdog(self, value: int) -> None:
        if value & 4:
            self._limit = ((value >> 8) + 1) * 0.5e6
            self._deadline = self.now + self._limit

    _half_fed = False

    def _feed_watchdog(self, value: int) -> None:
        if value == 0xAAAA and self._half_fed and self._deadline < math.inf:
            self._deadline = self.now + self._limit
        self._half_fed = value == 0x5555

    def _convert(self, n: int, base: int, channel: int) -> None:
        for pin, place in self.ANALOG.items():
            if place == (n, channel & 31):
                code = min(4095, max(0, int(self.volts[pin] / 3.3 * 4096)))
                self.put(base + 0x24, struct.pack("<I", code))

    def level(self, pin: int) -> bool:
        return self.levels[pin]

    def drive(self, pin: int, level: bool) -> None:
        """Somebody outside, or the program, puts a level on a pin."""
        port, bit = self.PINS[pin]
        fell = self.levels.get(pin, True) and not level
        self.levels[pin] = level
        base = 0x42000000 + 0x4000 * (port - 6)
        value = self.word(base + 8) & ~(1 << bit) | level << bit
        self.put(base + 8, struct.pack("<I", value))
        if fell:
            self._interrupt_flags[port] |= 1 << bit

    def _output(self, port: int, ones: int, level: bool) -> None:
        for pin, (p, bit) in self.PINS.items():
            if p == port and ones >> bit & 1:
                self.levels[pin] = level
                self.wiring(pin, level)
                self.on_output(pin, level)

    # --- the flash memory behind the EEPROM functions: a write can only turn ones into zeros, until an erase ---

    def _program(self, uc, address, size, data) -> None:
        to, source, count = (uc.reg_read(r) for r in (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2))
        old, new = self.get(to, count), self.get(source, count)
        self.put(to, bytes(a & b for a, b in zip(old, new)))
        self.soon(lambda: setattr(self, "now", self.now + 60.0))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _erase(self, uc, address, size, data) -> None:
        sector = uc.reg_read(UC_ARM_REG_R0) & ~0xFFF
        self.put(sector, b"\xff" * 4096)
        self.erased.append(sector)
        self.on_erase()
        self.soon(lambda: setattr(self, "now", self.now + self.erase_time))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))
