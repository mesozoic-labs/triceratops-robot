# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Builds the program for the controller and puts it into ready/, so that nobody else needs a compiler.

    python3 -m firmware.head.make_ready            build it, copy it, write its checksum and the notices
    python3 -m firmware.head.make_ready --check    was the file in ready/ made from the program as it stands here?

Building needs git, cmake and gcc-arm-none-eabi, see README.md. The same version of the compiler makes the same file,
byte for byte. The check needs nothing but Python.
"""

from __future__ import annotations

import argparse
import hashlib
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
READY, BUILD = HERE / "ready", HERE / "build/ready"
FILE, SUMS, NOTICES = READY / "trike-head.uf2", READY / "SHA256SUMS", READY / "NOTICES.txt"
COMMENT = {".cpp": r"//[^\n]*", ".hpp": r"//[^\n]*", ".pio": r"(//|;)[^\n]*", ".txt": r"#[^\n]*", ".cmake": r"#[^\n]*"}
FLASH, SETTINGS = 0x10000000, 0x10000000 + 4 * 2**20 - 3 * 4096  # pico/memory.cpp keeps the settings at the end
FAMILIES = {0xE48BFF59, 0xE48BFF57}  # RP2350 with ARM processors, and one page for its fault E10
DISPLAYS = '''Start values of the displays: GC9A01A Arduino Library

Library to provide GC9A01A display driver support in Adafruit_GFX.

Adafruit invests time and resources providing this open source code,
please support Adafruit and open-source hardware by purchasing
products from Adafruit!

Written by Limor Fried/Ladyada for Adafruit Industries.
GC9A01A adaptation by Phil "PaintYourDragon" Burgess.
BSD license, all text above must be included in any redistribution
'''


def sources() -> str:
    """A name for the program as it stands here. Comments, spaces and line breaks do not count."""
    files = [HERE / "core/CMakeLists.txt", *(HERE / "core").rglob("*.[ch]pp"), *(HERE / "pico").iterdir()]
    digest = hashlib.sha256()
    for file in sorted(files):
        text = re.sub(COMMENT[file.suffix], "", file.read_text(encoding="utf-8"))
        digest.update(f"{file.relative_to(HERE).as_posix()}\0{''.join(text.split())}\0".encode())
    return digest.hexdigest()[:8]


def memory(uf2: bytes) -> bytes:
    """What the file writes into the controller's memory, from its beginning on."""
    out = bytearray()
    for at in range(0, len(uf2), 512):
        first, second, _, address, size, _, _, family = struct.unpack_from("<8I", uf2, at)
        last = struct.unpack_from("<I", uf2, at + 508)[0]
        if (first, second, last) != (0x0A324655, 0x9E5D5157, 0x0AB16F30) or family not in FAMILIES:
            raise ValueError(f"block {at // 512} is not for this controller")
        if family == 0xE48BFF57:
            continue
        if address != FLASH + len(out) or address + size > SETTINGS:
            raise ValueError(f"block {at // 512} lies at {address:#x}")
        out += uf2[at + 32:at + 32 + size]
    return bytes(out)


def check() -> list[str]:
    if not FILE.exists():
        return [f"{FILE} is missing"]
    data, out = FILE.read_bytes(), []
    if SUMS.read_text() != f"{hashlib.sha256(data).hexdigest()}  {FILE.name}\n":
        out.append(f"{SUMS.name} does not fit")
    try:
        program = memory(data)
    except (ValueError, struct.error) as error:
        return [*out, str(error)]
    config = (HERE / "core/include/head/config.hpp").read_text(encoding="utf-8")
    for text in (re.search(r'kFingerprintText\[\] = "(.+?)"', config)[1], f"ready {sources()}"):
        if text.encode() + b"\0" not in program:
            out.append(f"{FILE.name} is older than the program: it does not say '{text}'. "
                       "Run  python3 -m firmware.head.make_ready")
    for private in (b"/home/", b"/tmp/", b"/Users/", str(Path.home()).encode()):
        if private in program:
            out.append(f"{FILE.name} contains a path of the computer that made it")
    return out


def make() -> None:
    subprocess.run(["cmake", "--preset", "pico", "-B", BUILD, f"-DHEAD_BUILD=ready {sources()}"], cwd=HERE, check=True)
    subprocess.run(["cmake", "--build", BUILD, "-j", "2"], cwd=HERE, check=True)
    READY.mkdir(exist_ok=True)
    shutil.copyfile(BUILD / FILE.name, FILE)
    SUMS.write_text(f"{hashlib.sha256(FILE.read_bytes()).hexdigest()}  {FILE.name}\n")
    kit = Path(re.search(r"^PICO_SDK_PATH:\w+=(.+)$", (BUILD / "CMakeCache.txt").read_text(), re.M)[1])
    line = "\n" + "-" * 80 + "\n"
    NOTICES.write_text(
        f"What {FILE.name} contains\n\n"
        "Triceratops robot by Michael Kudlaty, Mesozoic Labs, https://github.com/mesozoic-labs/triceratops-robot,\n"
        "Apache License 2.0, and parts of the following works:\n\n"
        "- Raspberry Pi Pico SDK, https://github.com/raspberrypi/pico-sdk. Its license is below.\n"
        "- TinyUSB, https://github.com/hathach/tinyusb. Its license is below.\n"
        "- newlib, the C library of the compiler: https://sourceware.org/newlib/COPYING.NEWLIB\n"
        "- The start values of the displays from https://github.com/adafruit/Adafruit_GC9A01A. Its notice is below.\n"
        f"{line}Raspberry Pi Pico SDK\n\n{(kit / 'LICENSE.TXT').read_text().strip()}\n"
        f"{line}TinyUSB\n\n{(kit / 'lib/tinyusb/LICENSE').read_text().strip()}\n"
        f"{line}{DISPLAYS}", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(prog="python3 -m firmware.head.make_ready", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true")
    if not parser.parse_args().check:
        make()
    problems = check()
    print("\n".join(problems) or f"{FILE.name} is made from this program")
    return bool(problems)


if __name__ == "__main__":
    sys.exit(main())
