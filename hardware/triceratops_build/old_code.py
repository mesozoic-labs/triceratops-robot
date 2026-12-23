"""Results of the build's code as it was at an earlier commit, computed on this machine. For tests only.

The simulated walks are chaotic: a difference in the last bit can end in another gait 20 s later, and another processor
makes such differences. Where a stored episode does not come out exactly, a test runs the code that stored it here too
and asks for the same figures from today's code.
"""

import json
import subprocess
import sys
from pathlib import Path

import pytest

BUILD = Path(__file__).resolve().parent


def old_result(commit: str, files: tuple[str, ...], code: str, folder: Path):
    """What ``code`` prints as its last line, as JSON, run in ``folder`` beside ``files`` as they were at ``commit``.

    ``commit`` is an ID of mesozoic-labs, and ``files`` are paths in ``hardware/triceratops_build``.
    """
    for name in files:
        shown = subprocess.run(["git", "-C", str(BUILD), "show", f"{commit}:hardware/triceratops_build/{name}"],
                               capture_output=True)
        if shown.returncode:
            pytest.fail("An episode stored on another machine differs here, and the old code to compare with is "
                        "missing. Add the old commits as README.md describes, then run this again. "
                        + shown.stderr.decode().strip())
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        (folder / name).write_bytes(shown.stdout)
    ran = subprocess.run([sys.executable, "-c", code], cwd=folder, capture_output=True, text=True)
    assert ran.returncode == 0, ran.stderr
    return json.loads(ran.stdout.splitlines()[-1])
