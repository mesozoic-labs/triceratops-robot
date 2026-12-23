"""An earlier commit's ``trike_env.py``, run beside today's.

The recorded digests of the bit-identity tests hold only on the machine that recorded them: another processor or maths
library can change the last bits of the same calculation. Where a digest differs, the tests run the old code on this
machine too and compare with that.
"""

import subprocess
import sys
import types

import pytest
from conftest import REPO_ROOT, RL_DIR


def old_env(commit: str) -> types.ModuleType:
    """``trike_env.py`` as it was at ``commit`` (an ID of mesozoic-labs), reading today's models and presets."""
    name = f"trike_env_{commit}"
    if name in sys.modules:
        return sys.modules[name]
    path = RL_DIR / "trike_env.py"
    shown = subprocess.run(["git", "-C", str(REPO_ROOT), "show", f"{commit}:{path.relative_to(REPO_ROOT).as_posix()}"],
                           capture_output=True, text=True)
    if shown.returncode:
        pytest.fail("The digest recorded on another machine differs, and the old code to compare with is missing. Add "
                    f"the old commits as README.md describes, then run this again. {shown.stderr.strip()}")
    module = types.ModuleType(name)
    module.__file__ = str(path)  # the old code finds its models and presets from its own place
    sys.modules[name] = module  # dataclasses look their module up here
    exec(compile(shown.stdout, f"{commit}:{path.name}", "exec"), module.__dict__)
    return module
