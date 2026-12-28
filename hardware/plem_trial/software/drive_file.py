#!/usr/bin/env python3
"""Makes a drive file for PLEM out of the ones in ../drives, with another mode or for several drives on one line.

    python3 drive_file.py ../drives/rmd_x4.yaml --mode cst -o x4_cst.yaml
    python3 drive_file.py ../drives/rmd_x4.yaml ../drives/rmd_x6.yaml --bus rig_x4_x6 -o ../drives/rmd_x4_x6.yaml
    python3 drive_file.py ../drives/rmd_x4.yaml --stand-in 1 -o x4_simulated.yaml

It works on the text, so every comment with the source of a value stays where it was.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

MODES = ("csv", "csp", "cst")
STAND_IN = "# A made-up number for the simulated bus. Never use this file on a drive."


def with_mode(text: str, mode: str) -> str:
    """Of the three blocks marked [csv], [csp] and [cst], leaves only the wanted one without comment signs."""
    lines, block = [], None
    for line in text.splitlines():
        if marker := re.match(r"\s*# \[(csv|csp|cst)\]", line):
            block = marker[1]
        elif setting := re.match(r"(\s*)(?:# )?((?:mode|limits): .*)", line):
            if block:
                line = setting[1] + ("" if block == mode else "# ") + setting[2]
        lines.append(line)
    return "\n".join(lines) + "\n"


def with_bus(text: str, bus: str) -> str:
    return re.sub(r"^bus: \{ name: \w+", f"bus: {{ name: {bus}", text, flags=re.MULTILINE)


def with_stand_in(text: str, code: int) -> str:
    """Replaces product code 0, which PLEM 0.12.1 refuses. Only for tests without a drive."""
    changed, count = re.subn(r"product_code: 0x00000000 .*", f"product_code: 0x{code:08x}    {STAND_IN}", text)
    if count == 0:
        sys.exit("There is no product code 0 in this file.")
    return changed


def joined(texts: dict[str, str], bus: str) -> str:
    """One file for several drives, in the order of the cable: the first file is the drive next to the computer."""
    names = list(texts)
    slaves = []
    for position, text in enumerate(texts.values()):
        head, _, slave = text.partition("\nslaves:\n")
        slaves.append(re.sub(r"ring_position: \d+", f"ring_position: {position}", slave, count=1))
    head = next(iter(texts.values())).partition("\nslaves:\n")[0]
    legend = re.search(r"# Where a value comes from:\n(?:#.*\n)+", head)[0]
    legend = re.sub(r"(the maker's parameter sheet) .*", r"\1, named in the drive's own file", legend)
    settings = head[head.index("schema:"):]
    settings = with_bus(re.sub(r"model: \{ name: \w+ \}", f"model: {{ name: {bus} }}", settings), bus)
    license_line = head.splitlines()[0]
    return (
        f"{license_line}\n#\n"
        f"# Drive file for PLEM 0.12.1: {len(texts)} drives on one line, in the order of the cable from the computer.\n"
        f"# Made by software/drive_file.py from {' and '.join(names)}. Change those, not this.\n"
        "# It has never run on a drive. Read ../software/premises.md before the first start.\n#\n"
        "# All of them report the same identity, so PLEM cannot notice two swapped cables. First read 0x6075, the\n"
        "# rated current, of each place in the line. Then turn one drive alone, slowly. Which one moves? [P10]\n#\n"
        f"{legend}{settings}\nslaves:\n{''.join(slaves)}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="+", type=Path, help="one drive file, or several to put on one line")
    parser.add_argument("--mode", choices=MODES, help="csv: speed, csp: angle, cst: torque")
    parser.add_argument("--bus", help="another name for the bus. Several drives need one")
    parser.add_argument("--stand-in", type=lambda s: int(s, 0), metavar="CODE",
                        help="put this in place of product code 0, for tests without a drive")
    parser.add_argument("-o", "--output", type=Path, help="write to this file instead of the screen")
    args = parser.parse_args()

    if len(args.files) > 1:
        if not args.bus:
            parser.error("several drives need --bus NAME")
        text = joined({f.name: f.read_text(encoding="utf-8") for f in args.files}, args.bus)
    else:
        text = args.files[0].read_text(encoding="utf-8")
        text = with_bus(text, args.bus) if args.bus else text
    if args.mode:
        text = with_mode(text, args.mode)
    if args.stand_in is not None:
        text = with_stand_in(text, args.stand_in)
    if args.output:
        args.output.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)


if __name__ == "__main__":
    main()
