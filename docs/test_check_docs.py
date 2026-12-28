# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Does check_docs.py find each kind of mistake, and leave what is right alone?

    python -m pytest -q docs
"""

from __future__ import annotations

import importlib.util
import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).with_name("check_docs.py")
spec = importlib.util.spec_from_file_location("check_docs", SCRIPT)
check_docs = importlib.util.module_from_spec(spec)
sys.modules["check_docs"] = check_docs
spec.loader.exec_module(check_docs)

GOOD = """# The page

A [link](other.md), [one with a place](other.md#48-v-and-never-above-55-v), [the same place again](#the-page),
[a file](../../cad/rig/check.py#L2), [a folder](../../cad/rig/), [the top](/README.md), [the web](https://a.example/x),
[a page of ours](https://github.com/mesozoic-labs/triceratops-robot/blob/main/README.md#front), [a picture that
is a link: ![small](picture.png)](picture.png "with a title"), <img src="picture.png" width="200">, and [one][below].
It costs [$1,048, or $9.50 a piece, or $7](other.md#twice).

[below]: other.md#twice-1

Not a link: `[text](nowhere.md)`. <!-- [neither](nowhere.md) --> Part TR-R-101 is held by `ISO4762-M3x12-12.9`.

```bash
cd cad
python -m cad.rig.check --fast          # from the top
python rig/check.py --fast
python -m trike_bench find --port /dev/x | tee log
python -m trike_bench \\
    --port /dev/x
python -m pip install -r cad/requirements.txt
python -m pytest -q cad/tests/test_rig.py::test_one --ignore=cad/rig
firmware/start.sh --any
cd firmware && cmake --workflow --preset host
ros2 run motion move
ros2 launch motion all.launch.py
python -m cad.<set>.check
```
"""


def write(root: Path, **pages: str) -> None:
    """A small repository with the same shape as this one. The names of the pages are those in `docs/guide/`."""
    rig = {"made": {"TR-R-101": 1}, "bought": {"ISO4762-M3x12-12.9": {"quantity": 4}}}
    files = {
        "README.md": "# Front\n",
        "docs/guide/other.md": "## `48 V`, and never above **55 V**\n## Twice\n$1,048.00, $9.50, $7\n## Twice\n"
                               "```\n# no heading\n```\n",
        "docs/guide/picture.png": "",
        "cad/rig/bill.json": json.dumps(rig),
        "cad/rig/check.py": '"--fast" in sys.argv\n\n',
        "cad/requirements.txt": "",
        "cad/tests/test_rig.py": "",
        "firmware/start.sh": 'exec board "$@"',
        "firmware/CMakePresets.json": json.dumps({"version": 6, "workflowPresets": [{"name": "host"}]}),
        "ros2_ws/src/bench/trike_bench/__main__.py": "",
        "ros2_ws/src/bench/trike_bench/cli.py": 'add_subparsers(); add_parser("find"); add_argument("--port")',
        "ros2_ws/src/motion/setup.py": 'entry_points={"console_scripts": ["move = motion.move:main"]}',
        "ros2_ws/src/motion/launch/all.launch.py": "",
    }
    for name, text in (files | {f"docs/guide/{k}.md": v for k, v in pages.items()}).items():
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text(text, encoding="utf-8")


def look(root: Path) -> check_docs.Documents:
    check_docs.anchors.cache_clear()
    documents = check_docs.Documents(root)
    documents.check()
    return documents


def test_nothing_is_wrong_with_a_good_page(tmp_path):
    write(tmp_path, page=GOOD)
    documents = look(tmp_path)
    assert documents.wrong == []
    assert documents.looked_at == {"links": 12, "part numbers": 2, "commands": 11}


@pytest.mark.parametrize("line, message", [
    ("[x](nowhere.md)", "nowhere.md leads nowhere"),
    ("[x](Other.md)", "Other.md leads nowhere"),
    ("![x](nowhere.png)", "nowhere.png leads nowhere"),
    ('<img width="9" src="nowhere.png">', "nowhere.png leads nowhere"),
    ("[one\ntwo](nowhere.md)", "nowhere.md leads nowhere"),
    ("[x]: nowhere.md", "nowhere.md leads nowhere"),
    ("[x](../../../else.md)", "../../../else.md leads out of the repository"),
    ("[x](other.md#twice-2)", "other.md#twice-2: no such heading"),
    ("[x](other.md#no-heading)", "other.md#no-heading: no such heading"),
    ("[x](#nothing)", "#nothing: no such heading"),
    ("[x](../../cad/rig/check.py#L40)", "../../cad/rig/check.py#L40: the file has fewer lines"),
    ("[x](https://github.com/mesozoic-labs/triceratops-robot/blob/main/GONE.md)", "/GONE.md leads nowhere"),
    ("[$1,049](other.md#twice)", "$1,049 does not stand in other.md"),
    ("[$48, or $9.50](other.md)", "$48 does not stand in other.md"),
    ("TR-R-999", "TR-R-999 stands in no bill"),
    ("`ISO4762-M3x99-12.9`", "ISO4762-M3x99-12.9 stands in no bill"),
    ("`python -m cad.rig.chek`", "there is no program cad.rig.chek"),
    ("`python -m cda.rig.check`", "there is no program cda.rig.check"),
    ("`python3 cad/rig/chek.py`", "there is no program cad/rig/chek.py"),
    ("`python -m cad.rig.check --fsat`", "cad/rig/check.py has no option --fsat"),
    ("`python -m trike_bench fnid`", "ros2_ws/src/bench/trike_bench/__main__.py has no command fnid"),
    ("`python -m pytest cad/tests/test_gone.py`", "cad/tests/test_gone.py is not there"),
    ("`pip install -r x; python -m pip install -r cad/gone.txt`", "cad/gone.txt is not there"),
    ("`firmware/gone.sh`", "there is no program firmware/gone.sh"),
    ("`cmake --workflow --preset hots`", "cmake knows no preset hots"),
    ("`ros2 run motion mvoe`", "there is no program ros2 run motion mvoe"),
    ("`ros2 launch motion gone.launch.py`", "there is no program ros2 launch motion gone.launch.py"),
])
def test_every_mistake_is_found_in_its_line(tmp_path, line, message):
    write(tmp_path, page=f"# Page\n\n{line}\n")
    number = 4 if "\n" in line else 3
    assert look(tmp_path).wrong == [f"docs/guide/page.md:{number}: {message}"]


def test_a_mistake_in_a_block_of_code_has_the_right_line(tmp_path):
    write(tmp_path, page="# Page\n\n```bash\npython cad/rig/check.py\n\npython -m trike_bench \\\n    fnid\n```\n")
    assert look(tmp_path).wrong == [
        "docs/guide/page.md:6: ros2_ws/src/bench/trike_bench/__main__.py has no command fnid"]


def test_the_older_studies_only_warn(tmp_path):
    write(tmp_path)
    (tmp_path / "hardware").mkdir()
    (tmp_path / "hardware/old.md").write_text("[x](nowhere.md)")
    documents = look(tmp_path)
    assert documents.wrong == [] and documents.warnings == ["hardware/old.md:1: nowhere.md leads nowhere"]


def test_the_forms_for_an_issue_are_looked_at(tmp_path):
    write(tmp_path)
    (tmp_path / ".github").mkdir()
    (tmp_path / ".github/form.yml").write_text(
        "a: 1\nb: see https://github.com/mesozoic-labs/triceratops-robot/blob/main/GONE.md\n")
    assert look(tmp_path).wrong == [".github/form.yml:2: /GONE.md leads nowhere"]


def test_a_page_that_is_announced_may_be_missing_but_not_stay_on_the_list(tmp_path, monkeypatch):
    monkeypatch.setattr(check_docs, "COMING", {"docs/guide/later.md"})
    write(tmp_path, page="[x](later.md#part-2)")
    documents = look(tmp_path)
    assert documents.wrong == [] and documents.unwritten == {"docs/guide/later.md": 1}
    write(tmp_path, later="# Written")
    assert look(tmp_path).wrong == ["docs/guide/page.md:1: later.md#part-2: no such heading",
                                    "docs/check_docs.py: docs/guide/later.md is written now. Take it out of COMING"]


def test_a_file_that_git_ignores_does_not_count(tmp_path):
    write(tmp_path, page="[x](secret.txt)")
    (tmp_path / "docs/guide/secret.txt").write_text("")
    assert look(tmp_path).wrong == []
    (tmp_path / ".gitignore").write_text("secret.txt\n")
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    assert look(tmp_path).wrong == [
        "docs/guide/page.md:1: secret.txt leads nowhere: git ignores it, or knows it with other capital letters"]


@pytest.mark.parametrize("heading, place", [
    ("48 V, and never above 55 V", "48-v-and-never-above-55-v"),
    ("Step 1: the board", "step-1-the-board"),
    ("If it doesn't work (yet)", "if-it-doesnt-work-yet"),
    ("Setup A – `hold` & [a link](x.md)", "setup-a--hold--a-link"),
    ("5 N·m, 20 °C, 2.5 mm²", "5-nm-20-c-25-mm"),
    ("Größe_1", "größe_1"),
])
def test_places_are_named_as_on_github(heading, place):
    assert check_docs.anchor(heading) == place


def test_the_tools_of_chapter_1_add_up():
    """Other pages quote this sum, and no program makes it."""
    page = SCRIPT.with_name("guide") / "01-before-you-start.md"
    tools = page.read_text(encoding="utf-8").split("\n## Tools\n")[1].split("\n### Small things\n")[0]
    rows = [line.split("|")[1:-1] for line in tools.splitlines() if line.startswith("|")]
    prices = [int(n) for row in rows if "*only if" not in row[1] for n in re.findall(r"\$(\d+)", row[-1])]
    assert len(prices) > 15 and f"All of it together: about ${round(sum(prices), -1)}," in tools


def test_it_sees_what_stands_in_this_repository():
    """A check that finds no links any more would find no mistakes either."""
    run = subprocess.run([sys.executable, str(SCRIPT)], capture_output=True, encoding="utf-8", check=False)
    assert run.returncode in (0, 1) and not run.stderr
    numbers = [int(word) for word in run.stdout.splitlines()[-1].replace(",", "").split("Looked at")[1].split()
               if word.isdigit()]
    assert numbers[0] > 1000 and numbers[1] > 200 and numbers[2] > 200
