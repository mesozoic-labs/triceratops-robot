# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Downloads MyActuator's drawings, 3D files and manuals into cad/maker/, which git ignores.

    python -m cad.common.fetch_maker_files

They are the maker's copyright, so they are not kept in this repository. You need them for `check_against_maker`, for the
motor tables and for the CAN manual that the firmware follows. If the maker moves a file, look for it on the drive's
page at https://www.myactuator.com and compare the SHA-256 below: a different sum means a newer file, so check what
changed before you order parts.
"""

from __future__ import annotations

import hashlib
import sys
import urllib.request
import zipfile
from pathlib import Path

TARGET = Path(__file__).resolve().parents[1] / "maker"
BASE = "https://www.myactuator.com/_files/archives/"
FILES = {
    "x4": ("cab28a_8106ede9e38f497b8c12545bab3f95d5.zip?dn=RMD-X4-P36-36-E-L%20261019.zip", "edd53c23671858c9"),
    "x6_60": ("cab28a_4231acdf891b41f3a56bb690f4c1d312.zip?dn=RMD-X6-P20-60%2020260920.zip", "187e10e14faff52a"),
    "x6_50": ("cab28a_395a011ea54e461ea4697ffc610bb76a.zip?dn=RMD-X6-P20-50-E-L%20%20260924.zip", "6f3698d9fde4e184"),
    "manual": ("cab28a_0316582549cf4af7942242e05309227c.zip?dn=%28X-V4.1%29%20Protocol%20and%20manual%20of%20V4-261103.zip",
               "27abdec59b2b076c"),
}


def main() -> int:
    TARGET.mkdir(exist_ok=True)
    changed = False
    for name, (path, expected) in FILES.items():
        archive = TARGET / f"{name}.zip"
        if not archive.exists():
            print(f"downloading {name}")
            request = urllib.request.Request(BASE + path, headers={"User-Agent": "Mozilla/5.0"})
            with urllib.request.urlopen(request, timeout=120) as reply:
                archive.write_bytes(reply.read())
        found = hashlib.sha256(archive.read_bytes()).hexdigest()
        if not found.startswith(expected):
            changed = True
            print(f"  {name}: NOT the file this design was made from (sha256 {found[:16]}, expected {expected})")
        folder = TARGET / name
        folder.mkdir(exist_ok=True)
        with zipfile.ZipFile(archive) as source:
            for member in source.infolist():
                if member.is_dir():
                    continue
                # Keep only the file name: an archive must not choose where its files go.
                (folder / Path(member.filename.replace("\\", "/")).name).write_bytes(source.read(member))
        print(f"  {name}: {len(list(folder.iterdir()))} files in cad/maker/{name}")
    return 1 if changed else 0


if __name__ == "__main__":
    sys.exit(main())
