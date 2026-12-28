# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The finished image, trike.hex, in an emulated Teensy: does it start, does it keep people safe, does it talk?

    pip install unicorn pyyaml
    python3 firmware/tests/test_image.py firmware/build/teensy

cmake --workflow --preset teensy runs it after every build, if both packages are there. The core of the firmware is
tested far harder on the PC. This finds what only the image can show: start-up code, interrupts, registers, memory, and
what another version of the compiler made of it all.
"""

from __future__ import annotations

import math
import struct
import sys
import unittest
from pathlib import Path

try:
    import unicorn  # noqa: F401
    import yaml  # noqa: F401
except ImportError:
    print("SKIPPED: this test needs `pip install unicorn pyyaml`. The image is built, but nobody has watched it start.")
    sys.exit(77)

from emulated_teensy import Crash, Teensy, WatchdogReset
from python_host import Host, msg

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from robot.definition import load  # noqa: E402

FOLDER = Path()                  # with trike.hex and trike.elf, from the command line
WATCHDOG_RESET = 1 << 4          # in the chip's register for the reason of a reset

ROBOT = load()
PINS = ROBOT["controller"]["pins"]
STOP, CONTACTOR = PINS["stop_request_n"], PINS["contactor_feedback_n"]
HEARTBEAT, PERMIT = PINS["supervisor_heartbeat"], PINS["contactor_permit"]
RED, GREEN = PINS["status_red"], PINS["status_green"]
BUS_VOLTAGE, BUS_CURRENT, THERMISTOR = PINS["bus_voltage"], PINS["bus_current"], PINS["thermistor_1"]
DIVIDER = ROBOT["controller"]["bus_voltage_divider"]
TYPE = {j["node"]: j["drive"] for j in ROBOT["joints"]}
MODEL = {name: drive["sku"].removeprefix("RMD-") for name, drive in ROBOT["drives"].items()}


class Cable(Host):
    """USB, from the computer's side."""

    def __init__(self, chip: Teensy) -> None:
        self.chip = chip
        super().__init__()

    def write(self, data: bytes) -> None:
        self.chip.usb.write(data)

    def read(self) -> bytes:
        if not self.chip.usb.output:
            self.chip.run(1000)
        data = bytes(self.chip.usb.output)
        self.chip.usb.output.clear()
        return data

    def now(self) -> float:
        return self.chip.now * 1e-6


class Drives:
    """The drives on one bus. They answer as the maker's manual V4.4 says, and their outputs never move."""

    def __init__(self, chip: Teensy, bus: int, names: dict[int, str]) -> None:
        self.chip, self.can, self.names = chip, chip.can[bus], names
        self.heard: list[tuple[float, int, bytes]] = []
        self.free_at = 0.0
        self.can.on_frame = self.on_frame

    def on_frame(self, identifier: int, data: bytes) -> None:
        self.heard.append((self.chip.now, identifier, data))
        node = identifier & 0x3F
        if node not in self.names:
            return
        if identifier & 0x7C0 == 0x400:
            self.reply(0x500 + node, bytes([node, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 25, 0]))     # all zero
        elif identifier & 0x7C0 == 0x140:
            self.reply(0x240 + node, self.answer(node, data))

    def answer(self, node: int, data: bytes) -> bytes:
        kind = data[0]
        if kind == 0xB5:
            letters = self.names[node].encode().ljust(15, b"\0")[5 * (data[2] - 1):][:5]
            return bytes([kind, 1, data[2]]) + letters
        if kind == 0x9A:
            return struct.pack("<BbBBHH", kind, 25, 0, 1, 480, 0)
        if kind in (0x92, 0x9C, 0xA1, 0xA2, 0xA9):
            return bytes([kind, 25 if kind != 0x92 else 0, 0, 0, 0, 0, 0, 0])
        return data                  # 0x80, 0xB3

    def reply(self, identifier: int, data: bytes) -> None:
        self.free_at = max(self.free_at, self.chip.now) + self.can.FRAME_US
        self.chip.after(self.free_at - self.chip.now, lambda: self.can.receive(identifier, data))


class ImageTest(unittest.TestCase):
    def start(self, wired: bool = True, **options) -> Teensy:
        chip = Teensy(FOLDER, **options)
        if wired:
            chip.drive(STOP, False)
            chip.volts[BUS_CURRENT] = 1.65
            # Somebody presses START as soon as the board permits it. Without the permit the contactor opens.
            chip.wiring = lambda pin, level: self.contactor(chip, level) if pin == PERMIT else None
            self.contactor(chip, False)
        for can in chip.can:
            can.blocked = True       # nobody on the bus acknowledges
        return chip

    @staticmethod
    def contactor(chip: Teensy, closed: bool) -> None:
        """Its line to the board, and the 48 V behind it."""
        chip.drive(CONTACTOR, not closed)
        chip.volts[BUS_VOLTAGE] = 48.0 / DIVIDER if closed else 0.0

    def connect(self, chip: Teensy, fast: bool = True) -> Cable:
        chip.run(320_000)
        chip.usb.plug_in(fast)
        chip.usb.open()
        return Cable(chip)

    def bench(self, chip: Teensy, fast: bool = True) -> tuple[Cable, Drives]:
        chip.can[0].blocked = False
        drives = Drives(chip, 0, {1: MODEL["X4"], 2: MODEL["X6"]})
        c = self.connect(chip, fast)
        self.assertEqual(c.select("bench"), msg.Result.OK)
        self.assertTrue(c.run(1.0, c.ready), "the drives do not come up")
        return c, drives

    def activate(self, c: Cable) -> None:
        c.hold(kp=20.0, kd=0.5)
        self.assertEqual(c.request(msg.Action.ARM), msg.Result.OK)
        self.assertTrue(c.run(2.0, lambda: c.state == msg.State.ACTIVE))

    @staticmethod
    def calibration(slot: int, node: int, zero: float = 0.0, motion_mode: bool = True) -> msg.Calibration:
        flags = msg.SlotFlag.ZEROED | msg.SlotFlag.DIRECTION_CONFIRMED | msg.SlotFlag.TORQUE_CONFIRMED
        if motion_mode:
            flags |= msg.SlotFlag.MOTION_CONFIRMED
        full = ROBOT["control"]["motion_mode_nominal"]
        return msg.Calibration(slot=slot, node=node, direction=1, flags=flags, date=20260101, drive_zero=zero,
                               torque_per_amp=ROBOT["drives"][TYPE[node]]["torque_per_phase_arms"],
                               motion_position_range=full["position_range"],
                               motion_velocity_range=full["velocity_range"], motion_torque_range=24.0,
                               motion_kp_max=full["kp_max"], motion_kd_max=full["kd_max"],
                               config_hash=msg.CONFIG_HASH)

    def test_it_starts_with_everything_off(self) -> None:
        chip = self.start(wired=False)
        edges: list[tuple[float, int, bool]] = []
        chip.on_output = lambda pin, level: edges.append((chip.now, pin, level))
        chip.run(1_300_000)
        self.assertFalse([e for e in edges if e[1] in (PERMIT, RED) and e[2]])
        beats = [e for e in edges if e[1] == HEARTBEAT]
        first = next(i for i, e in enumerate(beats) if e[2])
        self.assertLess(beats[first][0], 400e3)
        self.assertEqual([e[2] for e in beats[first:first + 100]], [True, False] * 50)
        gaps = [b[0] - a[0] for a, b in zip(beats[first:], beats[first + 1:])]
        self.assertLess(max(abs(gap - 2000.0) for gap in gaps), 100.0)
        lit = [e[2] for e in edges if e[1] == GREEN]
        self.assertTrue(True in lit and False in lit[lit.index(True):], "the green light should blink")

    def test_the_can_controllers(self) -> None:
        chip = self.start()
        chip.run(320_000)
        for can in chip.can:
            rate, sample_point = can.timing()
            self.assertEqual(rate, 1e6)
            self.assertAlmostEqual(sample_point, 0.75, delta=0.05)

    def test_can_inputs_without_a_transceiver(self) -> None:
        """The motor rig uses one of the three. The library waits without a limit until a controller has halted."""
        for wire in ("open", "low"):
            chip = self.start()
            for can in chip.can[1:]:
                can.wire = wire
            c, _ = self.bench(chip)
            self.assertEqual(c.hello().reset_cause, msg.ResetCause.POWER)
            self.activate(c)
            for can in chip.can:
                self.assertEqual(can.timing()[0], 1e6)

    def test_it_says_who_it_is_and_what_it_sees(self) -> None:
        chip = self.start()
        chip.volts[THERMISTOR] = 1.65          # as large as its pull-up: 25 degrees
        chip.volts[BUS_CURRENT] = 1.65 + 0.045 * 10.0
        c = self.connect(chip)
        chip.wiring = lambda pin, level: None  # the contactor is closed, although nobody has permitted it
        self.contactor(chip, True)
        who = c.hello()
        self.assertEqual((who.config_hash, who.virtual_board, who.profile), (msg.CONFIG_HASH, 0, 0))
        self.assertEqual(who.reset_cause, msg.ResetCause.POWER)
        c.packets.clear()
        c.run(1.0)
        seen = c.all(msg.Status)
        self.assertAlmostEqual(len(seen), msg.LOOP_HZ, delta=2)
        self.assertEqual([s.loop_count for s in seen], list(range(seen[0].loop_count, seen[0].loop_count + len(seen))))
        self.assertEqual(c.decoder.dropped, 0)
        s = seen[-1]
        self.assertAlmostEqual(s.bus_voltage, 48.0, delta=0.5)
        self.assertAlmostEqual(s.bus_current, 10.0, delta=0.1)
        self.assertAlmostEqual(s.case_temperature[0], 25.0, delta=0.2)
        self.assertTrue(math.isnan(s.case_temperature[1]))      # nothing is connected there
        # No HEARTBEAT: with power that it has not permitted the board stops it, also in SETUP.
        self.assertEqual(msg.Input(s.inputs), msg.Input.CONTACTOR_CLOSED | msg.Input.LOADCELL_PRESENT)
        self.assertIn(msg.Input.HEARTBEAT, msg.Input(seen[0].inputs))
        cell = [v for s in seen for v in s.load_cell if not math.isnan(v)]
        self.assertAlmostEqual(len(cell), 1e6 / chip.amplifier.PERIOD_US, delta=8)
        self.assertAlmostEqual(cell[-1], 1.0, delta=1e-4)
        self.assertAlmostEqual(s.load_cell_period_us, chip.amplifier.PERIOD_US, delta=1.0)
        self.assertEqual(chip.amplifier.registers, [0x0E, 0xD4, 0xC0, 0x00])

    def test_a_session_with_a_stop(self) -> None:
        chip = self.start()
        chip.run(320_000)
        c, drives = self.bench(chip)
        self.activate(c)
        self.assertTrue(chip.level(PERMIT) and chip.level(RED) and chip.level(GREEN))
        drives.heard.clear()
        c.packets.clear()
        c.run(0.5)
        torques = [data for _, identifier, data in drives.heard if identifier == 0x141 and data[0] == 0xA1]
        self.assertAlmostEqual(len(torques), 250, delta=3)
        self.assertEqual(chip.can[0].lost, 0)
        self.assertEqual(c.status.warnings & ~(msg.Warning.GAINS_CLAMPED | msg.Warning.LOW_LIMITS), 0)
        self.assertEqual([s.missed for s in c.status.slots[:2]], [0, 0])

        chip.drive(STOP, True)
        self.assertTrue(c.run(0.1, lambda: c.state == msg.State.SITTING))
        self.assertTrue(c.run(1.5, lambda: c.state == msg.State.FAULT))
        self.assertEqual(c.status.faults, msg.Fault.STOP_REQUEST)
        self.assertFalse(chip.level(PERMIT))
        drives.heard.clear()
        c.run(0.2)
        self.assertFalse([d for _, _, d in drives.heard if d[0] in (0xA1, 0xA2, 0xA9)])

    def test_a_wire_leads_around_the_contactor(self) -> None:
        """The motors have power while it is open. No red button could cut that, so no motor may start."""
        chip = self.start()
        chip.wiring = lambda pin, level: chip.drive(CONTACTOR, not level) if pin == PERMIT else None
        chip.volts[BUS_VOLTAGE] = 48.0 / DIVIDER
        c, drives = self.bench(chip)
        c.hold(kp=20.0, kd=0.5)
        drives.heard.clear()
        ack = c.answer(msg.Request(action=msg.Action.ARM))
        self.assertEqual((ack.result, ack.detail), (msg.Result.NOT_READY, msg.Fault.CONTACTOR_STUCK))
        c.run(0.2)
        self.assertEqual((c.state, c.status.faults), (msg.State.OFF, 0))
        self.assertFalse([d for _, _, d in drives.heard if d[0] in (0xA1, 0xA2, 0xA9)])

    def test_twelve_drives(self) -> None:
        for motion_mode in (True, False):
            with self.subTest(motion_mode=motion_mode):
                chip = self.start()
                slots = msg.PROFILES["robot"][1]
                for bus in range(3):
                    chip.can[bus].blocked = False
                    Drives(chip, bus, {node: MODEL[TYPE[node]] for _, node, b in slots if b == bus})
                c = self.connect(chip)
                self.assertEqual(c.select("robot"), msg.Result.OK)
                for i, (_, node, _) in enumerate(slots):
                    ack = c.answer(self.calibration(i, node, motion_mode=motion_mode))
                    self.assertEqual(ack.result, msg.Result.OK)
                self.assertTrue(c.run(1.0, c.ready), "the drives do not come up")
                self.activate(c)
                c.packets.clear()
                c.run(0.3)
                self.assertEqual(c.state, msg.State.ACTIVE)
                self.assertEqual([s.missed for s in c.status.slots], [0] * 12)
                self.assertEqual([can.lost for can in chip.can], [0] * 3)
                longest = max(s.loop_time_us for s in c.all(msg.Status))
                print(f"\n12 drives, motion mode {'on' if motion_mode else 'off'}: at most {longest} us of computing "
                      f"in a cycle, at one instruction per clock. Load of the buses {list(c.status.can_load)[:3]} %")
                self.assertLess(longest, 250)

    def test_the_loop_stops_and_the_watchdog_restarts_the_chip(self) -> None:
        chip = self.start()
        c, drives = self.bench(chip)
        self.activate(c)
        beats: list[float] = []
        chip.on_output = lambda pin, level: beats.append(chip.now) if pin == HEARTBEAT else None
        chip.hang("trike::teensy::TeensyBoard::start_cycle()")
        begun = chip.now
        drives.heard.clear()
        with self.assertRaises(WatchdogReset):
            chip.run(3_000_000)
        self.assertAlmostEqual(chip.now - begun, 1e6, delta=5e3)
        self.assertLess(max([begun, *beats]) - begun, 2e3)        # the stop circuit opens the contactor
        self.assertLess(max([begun, *(when for when, _, _ in drives.heard)]) - begun, 4e3)     # and the drives give up

        again = self.start(reset_status=WATCHDOG_RESET)
        high: list[int] = []
        again.on_output = lambda pin, level: high.append(pin) if level else None
        who = self.connect(again).hello()
        self.assertEqual(who.reset_cause, msg.ResetCause.WATCHDOG)
        self.assertNotIn(PERMIT, high)

    def test_calibration_survives_restarts_and_a_full_memory(self) -> None:
        flash = None
        for zero in (0.1, 0.2, 0.3):
            chip = self.start(flash=flash)
            chip.erase_time = 400_000.0
            c = self.connect(chip)
            self.assertEqual(c.select("leg"), msg.Result.OK)
            self.assertFalse(c.saw(msg.Event.CALIBRATION_DAMAGED))
            for i, (_, node, _) in enumerate(msg.PROFILES["leg"][1]):
                if flash is not None:
                    c.packets.clear()
                    c.send(msg.ReadCalibration(slot=i))
                    self.assertTrue(c.run(0.5, lambda: bool(c.all(msg.Calibration))))
                    self.assertAlmostEqual(c.all(msg.Calibration)[0].drive_zero, zero - 0.1, places=6)
                self.assertEqual(c.answer(self.calibration(i, node, zero)).result, msg.Result.OK)
            self.assertEqual(c.answer(msg.Request(action=msg.Action.SAVE_CALIBRATION), 60.0).result, msg.Result.OK)
            self.assertEqual(bool(chip.erased), flash is not None)
            flash = self.worn(bytearray(chip.get(0x60000000, 8 << 20)))

    def zeros(self, chip: Teensy) -> list[float]:
        """What the board knows about the leg's joints after a start."""
        c = self.connect(chip)
        self.assertEqual(c.select("leg"), msg.Result.OK)
        found = []
        for i in range(3):
            c.packets.clear()
            c.send(msg.ReadCalibration(slot=i))
            self.assertTrue(c.run(0.5, lambda: bool(c.all(msg.Calibration))))
            found.append(round(c.all(msg.Calibration)[0].drive_zero, 4))
        return found

    def test_the_power_fails_while_a_full_memory_is_erased(self) -> None:
        """The worst moment: all bytes of a sector are gone. The other copy of the calibration has to be whole."""
        start, size = 0x7C0000, 63 * 4096
        flash = None
        cuts: list[bytes] = []
        for zero in (0.1, 0.2):
            chip = self.start(flash=flash)
            chip.on_erase = lambda chip=chip: cuts.append(chip.get(0x60000000 + start, size))
            c = self.connect(chip)
            self.assertEqual(c.select("leg"), msg.Result.OK)
            for i, (_, node, _) in enumerate(msg.PROFILES["leg"][1]):
                self.assertEqual(c.answer(self.calibration(i, node, zero)).result, msg.Result.OK)
            self.assertEqual(c.answer(msg.Request(action=msg.Action.SAVE_CALIBRATION), 60.0).result, msg.Result.OK)
            flash = self.worn(bytearray(chip.get(0x60000000, 8 << 20)))
        self.assertGreater(len(cuts), 6)
        seen = set()
        for at in range(0, len(cuts), max(1, len(cuts) // 6)):
            flash[start:start + size] = cuts[at]
            zeros = self.zeros(self.start(flash=flash))
            self.assertIn(zeros, ([0.1] * 3, [0.2] * 3))
            seen.add(zeros[0])
        self.assertEqual(seen, {0.1, 0.2})       # before the first copy was whole, and after

    @staticmethod
    def worn(flash: bytearray) -> bytearray:
        """As after years of saving. The core keeps its EEPROM in 63 pieces of flash memory. Every byte that changes
        adds two bytes to a piece, and a full piece is erased and begun again. Here all are full, but for one entry."""
        for piece in range(63):
            at = 0x7C0000 + 4096 * piece
            used = next((i for i in range(0, 4094, 2) if flash[at + i:at + i + 2] == b"\xff\xff"), 4094)
            flash[at + used:at + 4094] = b"\xfe\xff" * ((4094 - used) // 2)      # byte 254, which nobody uses: empty
        return flash

    def test_a_computer_that_does_not_read(self) -> None:
        chip = self.start()
        c = self.connect(chip)
        c.run(0.1)
        beats: list[float] = []
        chip.on_output = lambda pin, level: beats.append(chip.now) if pin == HEARTBEAT else None
        chip.usb.read(False)
        chip.run(500_000)
        self.assertAlmostEqual(len(beats), 250, delta=2)         # nothing waits for it
        self.assertLess(max(b - a for a, b in zip(beats, beats[1:])), 2.1e3)
        chip.usb.read(True)
        before = c.status.loop_count
        c.packets.clear()
        self.assertTrue(c.run(0.5, lambda: c.status.loop_count > before + 240))
        self.assertIsNotNone(c.hello())

    def test_a_usb_isolator_in_the_cable(self) -> None:
        """The box has one. It lets 12 Mbit/s through: enough for every Status and every Command?"""
        chip = self.start()
        c, _ = self.bench(chip, fast=False)
        self.activate(c)
        c.packets.clear()
        c.run(0.5)
        cycles = [s.loop_count for s in c.all(msg.Status)]
        self.assertGreater(len(cycles), 240)
        self.assertEqual(cycles, list(range(cycles[0], cycles[0] + len(cycles))), "a Status got lost")
        self.assertEqual(c.state, msg.State.ACTIVE)
        self.assertEqual(c.status.faults, 0)

    def test_a_bus_that_fails(self) -> None:
        chip = self.start()
        c, drives = self.bench(chip)
        self.activate(c)
        chip.can[0].bus_off = True
        self.assertTrue(c.run(0.2, lambda: c.state == msg.State.FAULT))
        self.assertIn(msg.Fault.CAN_ERROR, msg.Fault(c.status.faults))
        self.assertFalse(chip.level(PERMIT))
        c.run(0.01)
        self.assertFalse(chip.can[0].bus_off, "the controller has not been reset")

        c.stream = None
        self.assertEqual(c.request(msg.Action.CLEAR), msg.Result.OK)
        self.assertTrue(c.run(1.0, c.ready))
        chip.can[0].blocked = True                                 # the wire is cut
        self.activate_fails_or_faults(c)

    def activate_fails_or_faults(self, c: Cable) -> None:
        c.run(0.5)
        self.assertEqual(c.request(msg.Action.ARM), msg.Result.NOT_READY)

    def test_the_clock_starts_again_after_71_minutes(self) -> None:
        chip = self.start()
        chip.run(320_000)
        milliseconds = (1 << 32) // 1000 - 900
        chip.put(chip.symbols["systick_millis_count"], struct.pack("<I", milliseconds))
        c, _ = self.bench(chip)
        self.activate(c)
        c.run(1.0)
        self.assertEqual(c.state, msg.State.ACTIVE)
        self.assertEqual(c.status.faults, 0)

    def test_it_never_touches_what_is_not_there(self) -> None:
        """The emulator can tell: this one is here to show that it would."""
        chip = self.start()
        chip.run(320_000)
        chip.patch("trike::teensy::TeensyBoard::start_cycle()", bytes.fromhex("00200168"))    # reads address 0
        with self.assertRaises(Crash):
            chip.run(10_000)


if __name__ == "__main__":
    FOLDER = Path(sys.argv.pop(1)).resolve()
    unittest.main()
