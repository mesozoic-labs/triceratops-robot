"""The lines at the top of every source file: credit and license."""

from __future__ import annotations

import fnmatch
import subprocess
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
import headers  # noqa: E402

FILES = subprocess.run(["git", "ls-files"], cwd=ROOT, check=True, capture_output=True, text=True).stdout.splitlines()


def by_reuse(path: str) -> str:
    """The last rule of REUSE.toml that fits wins, as in the tool `reuse`."""
    found = ""
    for rule in tomllib.loads((ROOT / "REUSE.toml").read_text(encoding="utf-8"))["annotations"]:
        patterns = rule["path"] if isinstance(rule["path"], list) else [rule["path"]]
        if any(fnmatch.fnmatchcase(path, p.replace("**/*", "*").replace("**", "*")) for p in patterns):
            found = rule["SPDX-License-Identifier"]
    return found


def test_the_lines_name_the_license_of_reuse_toml():
    named = [f for f in FILES if headers.lines_for(f)]
    assert len(named) > 400
    assert not [f for f in named if headers.license_of(f) != by_reuse(f)]


def test_a_line_that_has_to_come_first_stays_first():
    lines = headers.lines_for("firmware/start.sh")
    assert headers.with_header("#!/bin/bash\necho\n", lines).startswith("#!/bin/bash\n# Triceratops robot by Michael Kudlaty")
    xml = headers.with_header('<?xml version="1.0"?>\n<robot/>\n', headers.lines_for("ros2_ws/a.urdf"))
    assert xml.startswith('<?xml version="1.0"?>\n<!-- Triceratops robot') and xml.endswith("-->\n\n<robot/>\n")
    # ROS does not start a package whose package.xml has a comment between two of these lines.
    both = '<?xml version="1.0"?>\n<?xml-model href="a"?>\n'
    assert headers.with_header(both + "<package/>\n", lines).startswith(both)
    for path in (f for f in FILES if f.endswith(headers.XML)):
        lines = (ROOT / path).read_text(encoding="utf-8").splitlines()
        first = [n for n, line in enumerate(lines) if line.startswith("<?")]
        assert first == list(range(len(first))), path


def test_what_gets_no_lines():
    for path in ("README.md", "cad/rig/picture.png", "parts/rig.csv", "hardware/study.py", "simulation/to_main/a.py", "REUSE.toml"):
        assert headers.lines_for(path) is None, path


def test_every_file_has_them():
    result = subprocess.run([sys.executable, "robot/headers.py", "--check"], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout
