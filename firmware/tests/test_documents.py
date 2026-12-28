# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Do the documents still quote robot.yaml correctly?

A number with its name behind it, as in "0.05 s (`drive_timeout`)" or "(`stop_request_n`, pin 2)", must be the number
that robot.yaml has under this name. The name is the end of the full path: `bus_voltage.min` or `gains.walk.kp`.
"""

import re
import sys
import unittest
from pathlib import Path

try:
    import yaml  # noqa: F401
except ImportError:
    print("SKIPPED: this test needs PyYAML (sudo apt install python3-yaml)")
    sys.exit(77)

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from robot.definition import load  # noqa: E402

DOCUMENTS = {"firmware/README.md": 20, "docs/guide/07-flash-the-teensy.md": 0}  # and the least number of quotes in it
QUOTE = re.compile(r"(-?\d+(?:\.\d+)?)(?: [^\s\d(]+)? \(`([a-z][\w.]+)`\)")
PIN = re.compile(r"\(`(\w+)`, pin (\d+)\)")


def flat(node, path: str = "") -> dict[str, float]:
    if isinstance(node, dict):
        return {k: v for key, below in node.items() for k, v in flat(below, f"{path}.{key}").items()}
    return {path: float(node)} if isinstance(node, (int, float)) else {}


class DocumentsTest(unittest.TestCase):
    def test_quoted_numbers(self) -> None:
        numbers = flat({k: v for k, v in load().items() if k != "joints"})
        for name, least in DOCUMENTS.items():
            text = (ROOT / name).read_text(encoding="utf-8")
            quotes = [(key, float(value)) for value, key in QUOTE.findall(text)]
            quotes += [(f"pins.{key}", float(value)) for key, value in PIN.findall(text)]
            self.assertGreaterEqual(len(quotes), least, f"{name}: has the way of quoting changed?")
            for key, value in quotes:
                with self.subTest(document=name, key=key):
                    found = [v for path, v in numbers.items() if path.endswith("." + key)]
                    self.assertEqual(found, [value], f"correct the text of {name}, or the way it quotes `{key}`")


if __name__ == "__main__":
    unittest.main()
