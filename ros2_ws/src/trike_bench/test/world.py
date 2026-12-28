# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""The virtual board for the tests, built from firmware/sim: `World` runs inside this process, in its own time, as fast
as the computer can. `program()` is the same thing as a program with a port, in real time."""

from __future__ import annotations

import ctypes
import json
import math
import os
import subprocess
from functools import cache
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[2]
NAMES = ("profile", "bench", "dut", "load")
WHOLE = ("seed", "calibrated", "start_by_hand", "says_real", "missing")
NUMBERS = ("heat_speed", "arm_length", "disc_inertia", "brake", "plate")


class Setup(ctypes.Structure):
    """As in virtual/world_api.cpp."""

    _fields_ = ([(name, ctypes.c_char_p) for name in NAMES] + [("seed", ctypes.c_uint)]
                + [(name, ctypes.c_int) for name in WHOLE[1:]] + [(name, ctypes.c_double) for name in NUMBERS])


@cache
def built() -> Path:
    """The folder with the library and the program. Building them takes about a minute the first time."""
    folder = Path(os.environ.get("TRIKE_VIRTUAL_BUILD") or WORKSPACE / "build/trike_bench_virtual")
    for step in (["cmake", "-S", HERE / "virtual", "-B", folder, "-DCMAKE_BUILD_TYPE=Release"],
                 ["cmake", "--build", folder, "-j2"]):
        done = subprocess.run([str(s) for s in step], capture_output=True, text=True, check=False)
        if done.returncode:
            raise RuntimeError(f"{done.stdout}\n{done.stderr}")
    return folder


def program() -> Path:
    return built() / "trike_sim/virtual_board"


@cache
def library() -> ctypes.CDLL:
    lib = ctypes.CDLL(str(built() / "libtrike_world.so"))
    world, text, size = ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t
    for name, result, arguments in (
            ("new", world, [ctypes.POINTER(Setup), text, size]), ("free", None, [world]), ("cycle", None, [world]),
            ("now", ctypes.c_double, [world]), ("usb", ctypes.c_int, [world]), ("write", None, [world, text, size]),
            ("read", size, [world, text, size]), ("command", None, [world, text, text, size]),
            ("bar", None, [world, ctypes.c_double])):
        function = getattr(lib, f"world_{name}")
        function.restype, function.argtypes = result, arguments
    return lib


class World:
    """A Port (trike_bench.ports) whose other end is the simulated board. One read() is one cycle of the board, 2 ms.

    By default one motor on the motor rig, which nobody has calibrated. real: what else a real one has, such as play and
    sticking friction (firmware/sim/real.hpp, the command `set`). says_real: the board does not say that it is virtual.
    """

    name = "/dev/pts/in-this-process"

    def __init__(self, profile: str = "bench", bench: str = "free", dut: str = "x4", load: str = "x4", seed: int = 1,
                 calibrated: bool = False, start_by_hand: bool = False, missing: int | None = None,
                 real: dict[str, float] | None = None, says_real: bool = False, **numbers: float) -> None:
        missing = missing if missing is not None else 2 if profile == "bench" else 0
        setup = Setup(profile.encode(), bench.encode(), dut.encode(), load.encode(), seed, calibrated, start_by_hand,
                      says_real, missing, *(numbers.pop(name, math.nan) for name in NUMBERS))
        assert not numbers, numbers
        problem = ctypes.create_string_buffer(400)
        self._lib = library()
        self._world = self._lib.world_new(ctypes.byref(setup), problem, len(problem))
        if not self._world:
            raise ValueError(problem.value.decode())
        self._out = ctypes.create_string_buffer(1 << 16)
        self.at: list[tuple[float, str]] = []       # (time, command): what the person at the bench does, and when
        self.bar: float | None = None               # the ankle's x in the chassis frame that it cannot get past, m
        self.closed = False
        self.set(**(real or {}))

    def __del__(self) -> None:
        if getattr(self, "_world", None):
            self._lib.world_free(self._world)

    def _here(self) -> None:
        if self.closed or not self._lib.world_usb(self._world):
            raise OSError("the cable is out")

    def read(self) -> bytes:
        self._here()
        while self.at and self.now() >= self.at[0][0]:
            self.command(self.at.pop(0)[1])
        self._lib.world_cycle(self._world)
        if self.bar is not None:
            self._lib.world_bar(self._world, self.bar)
        self._here()
        size = self._lib.world_read(self._world, self._out, len(self._out))
        return ctypes.string_at(self._out, size)

    def write(self, data: bytes) -> None:
        self._here()
        self._lib.world_write(self._world, data, len(data))

    def now(self) -> float:
        return self._lib.world_now(self._world)

    def wait(self, seconds: float) -> None:
        """Here time passes only while somebody reads."""

    def close(self) -> None:
        self.closed = True

    def command(self, line: str) -> str:
        self._lib.world_command(self._world, line.encode(), self._out, len(self._out))
        return self._out.value.decode()

    def set(self, **real: float) -> None:
        for key, value in real.items():
            answer = self.command(f"set {key} {value:.12g}")
            assert not answer, answer

    @property
    def present(self) -> dict:
        """The first motor as it is now: its warmth, its torque, the load cell, the supply."""
        return json.loads(self.command("now"))

    def later(self, seconds: float, line: str) -> None:
        self.at.append((self.now() + seconds, line))
        self.at.sort()

    def run(self, seconds: float) -> None:
        """Time passes, and nobody listens."""
        for _ in range(round(seconds / 0.002)):
            self._lib.world_cycle(self._world)
        self._lib.world_read(self._world, self._out, len(self._out))

    @property
    def truth(self) -> dict:
        """Everything that a person would have to find out."""
        return json.loads(self.command("truth"))

    @property
    def status(self) -> str:
        return self.command("status")
