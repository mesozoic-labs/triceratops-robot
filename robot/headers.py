# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Every source file says at its top who made it and under which license, so that this survives when a file is copied alone.

    python robot/headers.py            add the three lines where they are missing
    python robot/headers.py --check    only say where they are missing (GitHub runs this)
    python robot/headers.py cad/rig    only this folder or file

Files made by a program get their lines from that program. Files that cannot hold a comment, documents, pictures and the
older studies in hardware/ are covered by REUSE.toml alone. robot/tests/test_headers.py compares the two.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CREDIT = "Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot"
HASH = (".py", ".sh", ".yaml", ".yml", ".toml", ".cmake")
SLASHES = (".cpp", ".hpp", ".c", ".h", ".ino", ".js")
XML = (".xacro", ".urdf", ".xml", ".launch")
SOFTWARE = ("firmware/", "ros2_ws/", "robot/", "simulation/", "calibration/", "docs/studio/", ".github/")
# Studies, training settings, license texts, measurements, and what goes to the main repository under its own license.
LEFT_OUT = ("hardware/", "configs/", "LICENSES/", "bench_data/", "measurements/", "simulation/to_main/")


def license_of(path: str) -> str:
    """Software may be used under Apache-2.0, designs under CERN-OHL-P-2.0."""
    return "Apache-2.0" if path.startswith(SOFTWARE) else "CERN-OHL-P-2.0"


def lines_for(path: str) -> list[str] | None:
    """The three lines as comments of this kind of file. None: the file cannot hold them or should not."""
    name = path.rsplit("/", 1)[-1]
    text = [CREDIT, "SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty", f"SPDX-License-Identifier: {license_of(path)}"]
    if path.startswith(LEFT_OUT) or name == "REUSE.toml":
        return None
    if name.endswith(HASH) or name == "CMakeLists.txt":
        return [f"# {t}" for t in text]
    if name.endswith(SLASHES):
        return [f"// {t}" for t in text]
    if name.endswith(XML):
        return [f"<!-- {text[0]}", *text[1:-1], f"{text[-1]} -->"]
    return None


def with_header(text: str, header: list[str] | None) -> str:
    """The text with the lines at the top, behind what has to come first: `#!`, or every `<?...?>` of an XML file. ROS
    does not read a package.xml in which a comment stands between two of those."""
    if header is None or "SPDX-License-Identifier" in text[:1500]:
        return text
    lines = text.splitlines(keepends=True)
    first = 1 if lines and lines[0].startswith("#!") else 0
    while first < len(lines) and lines[first].startswith("<?"):
        first += 1
    return "".join([*lines[:first], *(h + "\n" for h in header), "\n", *lines[first:]])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="change nothing, end with an error if lines are missing")
    parser.add_argument("where", nargs="*", help="folders or files, seen from the repository's root")
    args = parser.parse_args()
    files = subprocess.run(["git", "ls-files", *args.where], cwd=ROOT, check=True, capture_output=True, text=True).stdout
    missing = []
    for path in files.splitlines():
        header = lines_for(path)
        if header is None or not (ROOT / path).is_file():
            continue
        text = (ROOT / path).read_text(encoding="utf-8")
        if not text.strip() or "SPDX-License-Identifier" in text[:1500]:  # an empty file, or it has its lines
            continue
        missing.append(path)
        if not args.check:
            with (ROOT / path).open("w", encoding="utf-8", newline="") as out:
                out.write(with_header(text, header))
    for path in missing:
        print(f"{'missing in' if args.check else 'added to'}  {path}")
    if args.check and missing:
        print("\nRun `python robot/headers.py`. If a program makes the file, let the program write the lines.")
    return 1 if args.check and missing else 0


if __name__ == "__main__":
    sys.exit(main())
