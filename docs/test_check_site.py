# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Does check_site.py find each kind of mistake, and leave what is right alone?

    python -m pytest -q docs

The robot in these tests is invented. It has three stages and two legs, so that nothing counts on the Triceratops.
"""

from __future__ import annotations

import json
import struct
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_docs  # noqa: E402
import check_site  # noqa: E402

COST = {"low": "$10", "likely": "$20", "high": "$30"}
PNG = b"\x89PNG\r\n\x1a\n" + b"".join(                                           # one gray dot
    struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data)) for kind, data in (
        (b"IHDR", struct.pack(">IIBBBBB", 1, 1, 8, 0, 0, 0, 0)), (b"IDAT", zlib.compress(b"\0\x80")), (b"IEND", b"")))
FILES = {
    "docs/site.yaml": """# A comment about docs/stages.md
schema: mesozoic.guide/v1
robot: testosaurus
letters: TX
pages: {overview: docs/README.md, safety: SAFETY.md, stages: docs/stages.md, changes: docs/CHANGES.md}
stages:
  data: stages.json
  table: docs/README.md#the-stages
  path:
    - {number: 0, ready: true, begin: docs/README.md#look}
    - {number: 1, ready: true, block: motor-rig, from: owner/other-robot, before: docs/stages.md#before-1}
    - {number: 2, ready: true, block: two-legs, before: docs/stages.md#before-2}
blocks:
  two-legs:
    chapters:
      - {file: parts/list.md, as: legs-parts, list: parts/list.csv, workshop: [machine/legs], safety_first: true}
      - {file: docs/guide/10-build-the-legs.md, group: Build}
      - {coming: docs/guide/11-walk.md, name: 11. Walk}
help: {form: .github/form.yml, where: where, version: version, contribute: docs/guide/10-build-the-legs.md}
license: {credit: Testosaurus by a lab, page: LICENSE.md, downloads: [NOTICE]}
renamed: {build-the-legs#the-old-knee: build-the-legs#the-knee}
""",
    "docs/README.md": """# Testosaurus

![The robot stands on two legs](robot.png)

**What it is going to be:** a small one. **Status, December 2026: invented.** **You may build it.**

> [!CAUTION]
> Not a toy.

## The stages

<!-- made by a program -->
![The three stages in a row](robot.png)

| Stage | What you have at the end |
| --- | --- |
| **0. Look** | A picture |
| [1. Motor rig](stages.md) | Numbers |
| 2. Two `legs` | It stands |

## Look
""",
    "SAFETY.md": "# Safety\n\n- [ ] Read\n",
    "docs/stages.md": "# The stages\n\n## 1. Motor rig\n\n## 2. Two legs\n\n## Before 1\n\n## Before 2\n",
    "docs/CHANGES.md": """# What has changed

<!-- an example
## 1 Jan 2027: not an entry
- **Urgent?** If you like
-->

## 14 Mar 2027: the knee has one more hole

- **Concerns:** [the list](../parts/list.md),
  `two-legs`
- **Urgent?** Before you go on
- **Built in:** drill it
- **Why:** it was loose

## 24 Dec 2026: this list begins

Nothing before it.
""",
    "stages.json": json.dumps([
        {"number": i, "name": name, "brings": "x", "state": "y", "likely": dollars, "about": COST, "about_so_far": COST}
        for i, (name, dollars) in enumerate([("Look", 0), ("Motor rig", 20), ("Two legs", 40)])]),
    "parts/list.md": """# Everything to order

**Status, December 2026: nothing ordered.**

**What you will have at the end:** a box full of parts.

**Download:** all files stand in the folder.

## Screws

| Order | Part | Price |
| --- | --- | --- |
| **1** | `M3x8` Screw<br>**Must:** steel | $1 |
| **2** | `M4x8` 2 × Screw<br>`M4-NUT` 2 × Nut | $2 |

| Tool | Must |
| --- | --- |
| `HAMMER` | heavy |
""",
    "parts/list.csv": "id,date,order,must\nM3x8,2026-12-24,1,steel\nM4x8 + M4-NUT,2026-12-24,2,\n",
    "docs/guide/10-build-the-legs.md": """# 10. Build the legs

**Status, December 2026: drawn.** [The web](https://a.example/x), <https://a.example>, [a list](../../parts/list.md).

**What you will have at the end:** two legs. Write `<port>` where yours stands.

## Part A. Metal

### A1. The knee
**Right when** it bends.
![A knee with its hole](knee.svg)

> [!WARNING]
> Glass.

> [!CAUTION]
> Sharp.

| Hole | Screw |
| --- | --- |
| left \\| right | M3<br>M4 |

```bash
python -m knee  # <no-html>
```

### Step 02. The foot
**Right when** it stands.
> [!CAUTION]
> Heavy.

## Check before you go on

- [ ] It stands.
- [x] It does not fall.

Next: the rest.

## Later: another foot
""",
    "docs/guide/knee.svg": '<svg xmlns="http://www.w3.org/2000/svg" xmlns:s="http://www.w3.org/2000/svg" '
                           'xmlns:xlink="http://www.w3.org/1999/xlink" viewBox="0 0 700 300">'
                           '<text font-size="12">M3</text></svg>',
    "docs/guide/notes.svg": "<svg>",                                             # no whole drawing, and nobody shows it
    "LICENSE.md": "# License\n\n> Testosaurus by a lab\n", "NOTICE": "x\n",
    ".github/form.yml": "body: [{type: markdown}, {id: where}, {id: version}]\n",
    "machine/legs/manifest.json": json.dumps({"parts": {
        "TX-L-101": {"process": "cut", "files": ["TX-L-101.pdf"], "signature": "a", "shape": [100.0, 2.0]},
        "TX-L-102": {"process": "bend-by-hand", "files": [], "signature": "b", "shape": [5.0]}}}),
    "machine/legs/TX-L-101.pdf": "",
}


@pytest.fixture
def root(tmp_path, monkeypatch) -> Path:
    monkeypatch.setattr(check_site, "COMING", {"docs/guide/11-walk.md"})
    for name, text in FILES.items():
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_text(text, encoding="utf-8")
    (tmp_path / "docs/robot.png").write_bytes(PNG)
    return tmp_path


def change(root: Path, file: str, old: str, new: str) -> None:
    text = (root / file).read_text(encoding="utf-8")
    assert old in text, f"the test itself is wrong: {file} has no {old}"
    (root / file).write_text(text.replace(old, new), encoding="utf-8")


def look(root: Path, since: str = "HEAD") -> check_site.Site:
    check_docs.anchors.cache_clear()
    site = check_site.Site(root)
    site.said = site.check(since)
    return site


def test_nothing_is_wrong_with_a_good_robot(root):
    site = look(root)
    assert site.wrong == [] and site.warnings == []
    assert site.steps.keys() == {"build-the-legs#the-knee", "build-the-legs#the-foot"}
    assert site.said == "Compared with no older version: HEAD has no docs/site.yaml."


GUIDE, SITE = "docs/guide/10-build-the-legs.md", "docs/site.yaml"


@pytest.mark.parametrize("file, old, new, message", [
    # the manifest
    (SITE, "robot: testosaurus", "robot: [", f"{SITE}:1: cannot be read"),
    (SITE, "letters: TX", "letters: Tx", f"{SITE}:3: robot becomes an address"),
    (SITE, "guide/v1", "guide/v2", "this program knows only mesozoic.guide/v1"),
    (SITE, "letters: TX\n", "", "schema: letters is missing"),
    (SITE, "letters: TX", "letters: TX\ncolor: green", f"{SITE}:5: schema: nobody knows color"),
    (SITE, "ready: true, begin", "ready: 1, begin", f"{SITE}:10: path: ready has the wrong form"),
    (SITE, "safety: SAFETY.md", "safety: safety.md", f"{SITE}:5: safety.md leads nowhere"),
    (SITE, "safety: SAFETY.md", "safety: ../SAFETY.md", "a path from the root of the repository belongs here"),
    (SITE, "safety: SAFETY.md", "safety: docs", "docs is a folder"),
    (SITE, "README.md#look", "README.md#nothing", f"{SITE}:10: docs/README.md#nothing: no such heading"),
    (SITE, "begin: docs/README.md#look", "begin: LICENSE.md", "LICENSE.md is no page of the website"),
    (SITE, "as: legs-parts", "as: Parts", "Parts is taken, or no address"),
    (SITE, "as: legs-parts", "as: safety", "safety is taken, or no address"),
    (SITE, "as: legs-parts", "as: license", "license is taken, or no address"),
    (SITE, "guide/10-build-the-legs.md, group", "README.md, group", "README is taken, or no address"),
    (SITE, "guide/10-build-the-legs.md, group", "README.md, as: x, group", "docs/README.md stands here twice"),
    (SITE, "file: docs/guide/10-", "file: docs/guide/9-", "docs/guide/9-build-the-legs.md leads nowhere"),
    (SITE, ", safety_first: true", "", "people order from parts/list.md. Safety comes first"),
    (SITE, "2, ready: true", "2", "people order from the chapters of two-legs, and the stage is not `ready`"),
    (SITE, ", before: docs/stages.md#before-2", "", f"{SITE}:12: stage 2 costs money"),
    (SITE, "number: 2", "number: 3", "path has the stages [0, 1, 3], stages.json has others"),
    (SITE, "block: two-legs", "block: legs", "there is no block legs"),
    (SITE, "block: two-legs, ", "", f"{SITE}:14: no stage uses the block two-legs"),
    (SITE, "from: owner/other-robot", "from: https://a.example", "`from` is an owner/repository"),
    (SITE, "11-walk.md", "12-run.md", "docs/guide/12-run.md does not stand in COMING"),
    (SITE, "[machine/legs]", "[machine/arms]", "machine/arms/manifest.json leads nowhere"),
    (SITE, "where: where", "where: place", ".github/form.yml has no field place"),
    (SITE, "contribute: docs", "contribute: doc", f"{SITE}:19: doc/guide/10-build-the-legs.md leads nowhere"),
    (SITE, ", contribute: docs/guide/10-build-the-legs.md", "", None),
    (SITE, "[NOTICE]", "[NOTICES]", "NOTICES leads nowhere"),
    ("LICENSE.md", "by a lab", "by another lab", f"{SITE}:20: LICENSE.md gives the credit in other words"),
    ("parts/list.md", "**Download:**", "Download:", "needs one paragraph that begins with `**Download:**`"),
    (SITE, ": build-the-legs#the-knee", ": build-the-legs#knee", "build-the-legs#knee is neither a chapter nor a step"),
    ("stages.json", '"likely": 40', '"likely": "40"', "stages.json:1: has to be a list of stages"),
    ("stages.json", '"high"', '"dear"', "stages.json:1: has to be a list of stages"),
    ("machine/legs/manifest.json", "TX-L-102", "TR-L-102", "TR-L-102 does not begin with TX"),
    ("machine/legs/manifest.json", '["TX-L-101.pdf"]', '["TX-L-101.dxf"]', "TX-L-101.dxf of TX-L-101 is missing"),
    # the overview, the page of the stages, the order list
    ("docs/README.md", "![The robot stands on two legs](robot.png)", "", "needs a picture of the robot"),
    ("docs/README.md", "**What it is going to be:**", "It is", "needs a paragraph that begins with What it is going"),
    ("docs/README.md", "**You may build it.**", "", "needs a paragraph that begins with You may"),
    ("docs/README.md", "[!CAUTION]", "[!WARNING]", "docs/README.md:1: needs one red box"),
    ("docs/README.md", "| 2. Two `legs`", "| 2. Two arms", "README.md:15: this table and stages.json do not agree"),
    ("docs/README.md", "<!-- made by a program -->", "Three.", "docs/README.md:12: only a picture may stand between"),
    ("docs/README.md", "| It stands |", "| It [stands](../SAFETY.md) |", "README.md:19: the website shows `state`"),
    ("docs/README.md", "| ---", "| --", None),
    ("docs/stages.md", "## 2. Two legs", "## 2. Legs", "needs a heading `2. Two legs`"),
    ("parts/list.md", "`M3x8` Screw", "Screw M3x8", "parts/list.md:13: this row does not begin with an ID"),
    ("parts/list.md", "| **2** | `M4x8` 2", "| **2** | `M3x8` 2", "parts/list.md:14: M3x8 begins two rows"),
    ("parts/list.md", "<br>`M4-NUT` 2 × Nut", "", "these stand only in parts/list.csv: M4-NUT"),
    ("parts/list.md", "**What you will have at the end:** a", "A", "What you will have at the end: before its first"),
    ("parts/list.csv", "id,date", "id,day", "has no column date"),
    # the rules of a page
    (GUIDE, "# 10. Build", "## 10. Build", f"{GUIDE}:1: needs one title"),
    (GUIDE, "### A1.", "#### A1.", f"{GUIDE}:9: #### comes after ##: a level is left out"),
    (GUIDE, "### Step 02. The foot", "### Step 02. The foot\n### A1. The knee", "same words as the heading in line 9"),
    (GUIDE, "### Step 02. The foot", "### Step 02. The knee", f"{GUIDE}:27: two steps of this chapter have the same"),
    (GUIDE, "[a list]", "[This page]", f"{GUIDE}:3: [This page] does not say where the link leads"),
    (GUIDE, "https://a.example/x", "http://a.example/x", "http://a.example/x: only https:"),
    (GUIDE, "https://a.example/x", "javascript:x", "javascript:x: only https:"),
    (GUIDE, "../../parts/list.md", "/parts/list.md", "/parts/list.md: only https:"),
    (GUIDE, "Heavy.", '<b onclick="x">Heavy.</b>', f'{GUIDE}:30: HTML: <b onclick="x">'),
    (GUIDE, "`<port>`", "<port>", f"{GUIDE}:5: HTML: <port>"),
    (GUIDE, "Next: the rest.", "Next:<br>the rest.", f"{GUIDE}:37: <br> outside a table"),
    (GUIDE, "[!WARNING]", "[!NOTE]", f"{GUIDE}:13: a box [!NOTE]"),
    (GUIDE, "| Hole |", "> [!WARNING]\n> Hot.\n\n| Hole |", f"{GUIDE}:19: the third box in one section"),
    (GUIDE, "```bash", "```", f"{GUIDE}:23: a block of code without a language"),
    (GUIDE, "| Hole | Screw |", "| | Screw |", f"{GUIDE}:19: column 1 of this table has no name"),
    (GUIDE, "| Hole | Screw |\n| --- | --- |", "|a|b|c|d|e|f|\n|-|-|-|-|-|-|", f"{GUIDE}:19: a table with 6"),
    (GUIDE, "A knee with its hole", "Step 01", f"{GUIDE}:11: ![Step 01] does not tell"),
    (GUIDE, "(knee.svg)", "(knee.gif)", "knee.gif: only svg, png, jpg and webp"),
    (GUIDE, "(knee.svg)", "(https://a.example/knee.svg)", "a picture has to lie in this repository"),
    (GUIDE, "(knee.svg)", "(knee%.svg)", f"{GUIDE}:11: knee%.svg: a browser cannot read this address"),
    (GUIDE, "https://a.example/x", "https://a.example/%ff", "https://a.example/%ff: a browser cannot read this"),
    (GUIDE, "https://a.example/x", "https://a.example/%C2%B0%25", None),
    (GUIDE, "a list", "20 \ufffdC", f"{GUIDE}:3: a letter is broken"),
    # a drawing holds shapes and words, nothing else
    *[("docs/guide/knee.svg", "<text", f"{more}<text", f"{GUIDE}:11: knee.svg {message}") for more, message in (
        ("<script>1</script>", "holds <script>"),
        ("<s:script>1</s:script>", "holds <script>"),
        ("<SCRIPT>1</SCRIPT>", "holds <SCRIPT>"),
        ("<foreignObject/>", "holds <foreignObject>"),
        ("<style>@import 'x'</style>", "holds <style>"),
        ("<a href='https://a.example'>x</a>", "holds <a>"),
        ("<animate attributeName='href' to='javascript:1'/>", "holds <animate>"),
        ("<text xmlns='http://www.w3.org/1999/xhtml'/>", "holds <text>"),
        ("<g onclick='1'/>", "has onclick=... in <g>"),
        ("<g style='fill: red'/>", "has style=... in <g>"),
        ("<image href='https://a.example/x.png'/>", "takes something from another place: https://a.example/x.png"),
        ("<image href='data:image/svg+xml,x'/>", "takes something from another place: data:image/svg+xml,x"),
        ("<image xlink:href='//a.example/x.png'/>", "takes something from another place: //a.example/x.png"),
        ("<use href='other.svg#a'/>", "takes something from another place: other.svg#a"),
        ("<g fill='url(https://a.example/x)'/>", "takes something from another place: url(https://a.example/x)"),
        ("<g fill='URL(https://a.example/x)'/>", "takes something from another place: URL(https://a.example/x)"),
        ("<g fill='u\\72l(https://a.example/x)'/>", "takes something from another place: u\\72l(https://a.example/x)"),
        ("<g mask='image-set(\"//a.example/x\")'/>", "takes something from another place: image-set("),
        ("<?xml-stylesheet href='x.css'?>", "holds <?xml-stylesheet"),
        ("<![CDATA[x]]>", "holds <!"),
        ("<g>", "is no whole drawing: mismatched tag"),
    )],
    ("docs/guide/knee.svg", "<svg", "<!DOCTYPE svg [<!ENTITY a 'b'>]>\n<svg", "knee.svg holds <!DOCTYPE"),
    ("docs/guide/knee.svg", "<svg", "<?xml version='1.0'?>\n<!-- drawn by a program -->\n<svg", None),
    ("docs/guide/knee.svg", "<svg", "<?xml version='1.0' encoding='UTF-8'?>\n<svg", None),
    ("docs/guide/knee.svg", "<svg", "<?xml version='1.0' encoding='UTF-7'?>\n<svg", "has to be saved as UTF-8"),
    ("docs/guide/knee.svg", "<text", "<g transform='translate(1 2) rotate(3)' aria-label='M3 (left)'/><text", None),
    # a picture behind a link opens on the website too
    (GUIDE, "Next: the rest.", "Next: [the plate](notes.svg).", f"{GUIDE}:37: notes.svg is no whole drawing"),
    (GUIDE, "Next: the rest.", "Next: [the knee](knee.svg), [one](https://a.example/x.png), [none](gone.svg).", None),
    ("docs/guide/knee.svg", "<text", "<defs><marker id='a' refX='1'/></defs><use href='#a'/><g marker-end='url(#a)'/>"
                                     "<image xlink:href='data:image/png;base64,x'/><text xml:space='preserve'", None),
    # a warning that nobody would see
    *[(GUIDE, "> [!CAUTION]\n> Sharp.", wrong, f"{GUIDE}:{line}: looks like a box and becomes none")
      for line, wrong in ((16, "> [!CAUTION] Sharp."), (16, "> **[!CAUTION]**\n> Sharp."), (16, "> [CAUTION]\n> x."),
                          (16, "> [! Caution ]\n> Sharp."), (17, "> x.\n> [!CAUTION]"), (16, "> > [!CAUTION]\n> x."))],
    (GUIDE, "> [!CAUTION]\n> Sharp.", "[!CAUTION]\nSharp.", f"{GUIDE}:16: looks like a box and becomes none"),
    (GUIDE, "> Sharp.", "> [Caution](../../SAFETY.md): sharp.", None),
    (GUIDE, "> Sharp.", "> Sharp.\n\n[Note] `[!CAUTION]` begins a box.", None),
    # a step without a box
    *[(GUIDE, "### Step 02. The foot", f"### {words}", f"{GUIDE}:27: `{words}` gets no box to tick")
      for words in ("Step 02 The foot", "step 02. The foot", "Step 02.The foot", "Part B", "Later:Part B. The foot")],
    (GUIDE, "### Step 02. The foot", "### Part of the foot", None),
    # one more time
    (SITE, "  two-legs:\n", "  two-legs:\n    again: {what: leg, begin: docs/guide/10-build-the-legs.md#a1-the-knee, "
                            "chapters: [docs/guide/10-build-the-legs.md]}\n", None),
    (SITE, "  two-legs:\n", "  two-legs:\n    again: {what: leg, chapters: []}\n", "again: begin is missing"),
    (SITE, "  two-legs:\n", "  two-legs:\n    again: {what: leg, begin: docs/guide/10-build-the-legs.md#a9, "
                            "chapters: []}\n", "docs/guide/10-build-the-legs.md#a9: no such heading"),
    (SITE, "  two-legs:\n", "  two-legs:\n    again: {what: leg, begin: parts/list.md, chapters: [SAFETY.md]}\n",
     "SAFETY.md is in no chapter of two-legs"),
    *[(SITE, "  two-legs:\n", "  two-legs:\n    again: {what: leg, begin: parts/list.md, "
                              f"chapters: [docs/guide/10-build-the-legs.md#{place}]}}\n", message)
      for place, message in (("step-02-the-foot", None), ("part-a-metal", "#part-a-metal has no box to tick"),
                             ("later-another-foot", "#later-another-foot has no box to tick"))],
    (SITE, "{build-the-legs#the-old-knee: build-the-legs#the-knee}", "{build-the-legs: legs-parts}",
     f"{SITE}:21: renamed: build-the-legs is a chapter"),
    # what a search engine shows
    (SITE, "renamed:", "about: {stages: What each stage costs you., license: Who may use it and how.}\nrenamed:", None),
    (SITE, "renamed:", "about: {stage: What each stage costs you.}\nrenamed:", "about: this robot has no page stage"),
    (SITE, "renamed:", "about: {stages: What **each** stage costs you.}\nrenamed:", "about: stages needs one sentence"),
    (SITE, "renamed:", f"about: {{stages: {'What it costs ' * 12}.}}\nrenamed:", "about: stages needs one sentence"),
    # files for a workshop
    ("machine/legs/manifest.json", "TX-L-101.pdf", "TX-L-101.html", "TX-L-101.html of TX-L-101: a workshop opens"),
    ("machine/legs/manifest.json", "TX-L-101.pdf", "../TX-L-101.pdf", "../TX-L-101.pdf of TX-L-101: a workshop"),
    ("machine/legs/manifest.json", '"cut"', '"../../cut"', "TX-L-101 needs a process in small letters"),
    (GUIDE, "**Status, December 2026: drawn.**", "Drawn.", "needs a paragraph that begins with Status,"),
    (GUIDE, "- [ ] It stands.\n- [x] It does not fall.", "It stands.", f"{GUIDE}:32: this list has no boxes"),
    (GUIDE, "It does not fall.", "It `stands`.", "two lines of this list have the same words"),
    (GUIDE, "## Check before you go on", "## Check", "ends without `## Check before you go on`"),
    (GUIDE, "## Later: another foot", "## Another foot", f"{GUIDE}:39: Another foot comes after the check"),
    # the page of changes
    ("docs/CHANGES.md", "14 Mar 2027:", "March 2027:", "docs/CHANGES.md:8: an entry begins with its day"),
    ("docs/CHANGES.md", "14 Mar 2027:", "14 Mar 2026:", "needs its entries in order"),
    ("docs/CHANGES.md", "Before you go on", "Soon", "after **Urgent?** comes Stop, Before you go on or If you like"),
    ("docs/CHANGES.md", "`two-legs`", "legs", "**Concerns:** names no block: two-legs"),
    ("docs/CHANGES.md", "- **Why:** it was loose\n", "", "this entry does not say **Why:**"),
    ("docs/CHANGES.md", "**Built in:**", "Built in:", "this entry does not say **Not ordered yet:** or"),
    ("docs/CHANGES.md", "## 14 Mar", "### 14 Mar", "docs/CHANGES.md:12: this line belongs to no entry"),
    ("docs/CHANGES.md", "it was loose\n", "it was loose\n\n### 3 Mar 2027: news\n\n* **Urgent?** Stop\n",
     "docs/CHANGES.md:18: this line belongs to no entry"),
    ("docs/CHANGES.md", "Nothing before it.", "- **Urgent?** Stop", "CHANGES.md:18: this line belongs to no entry"),
    ("docs/CHANGES.md", "- **Built in:** drill it", "- **Built in:** drill it\n<!--\n- **Urgent?** Stop\n-->",
     "docs/CHANGES.md:15: this entry stands inside a comment"),
    ("docs/CHANGES.md", "If you like", "Stop", "docs/CHANGES.md:5: this entry stands inside a comment"),
])
def test_a_mistake_is_found(root, file, old, new, message):
    change(root, file, old, new)
    wrong = look(root).wrong
    assert any(message in text for text in wrong) if message else not wrong, wrong


def test_a_chapter_that_stands_nowhere(root):
    (root / "docs/guide/12-run.md").write_text("# 12. Run\n")
    assert look(root).wrong == ["docs/site.yaml:1: docs/guide/12-run.md looks like a chapter and stands in no block"]


def test_a_chapter_that_is_written_now(root):
    (root / "docs/guide/11-walk.md").write_text("# 11. Walk\n")
    assert "docs/guide/11-walk.md is written now" in look(root).wrong[0]


def test_steps_that_never_say_when_they_are_right(root):
    change(root, GUIDE, "**Right when** it bends.", "")
    assert look(root).warnings == [f"{GUIDE}: these steps do not say when they are right: A1"]


@pytest.mark.parametrize("name, data, right", [
    ("a.png", PNG, True), ("a.png", PNG[:-3], False), ("a.png", b"", False), ("a.png", b"<html>", False),
    ("a.png", b"\xff\xd8\xff\xe0 x \xff\xd9", False), ("a.jpg", b"\xff\xd8\xff\xe0 x \xff\xd9", True),
    ("a.jpg", b"\xff\xd8\xff\xe0 x", False), ("a.webp", b"RIFF\x06\0\0\0WEBPxx", True),
    ("a.webp", b"RIFF\x07\0\0\0WEBPxx", False),
])
def test_a_picture_is_whole(root, name, data, right):
    (root / "docs" / name).write_bytes(data)
    change(root, "docs/README.md", "robot.png", name)
    assert [f"docs/README.md:{line}: {name} is no whole picture, or of another kind than its name says"
            for line in (3, 13)] == look(root).wrong or right and not look(root).wrong


def test_a_step_for_another_day_can_be_ticked(root):
    change(root, GUIDE, "## Later: another foot", "## Later: Part C. Another foot\n\nIt is right at once.")
    assert look(root).wrong == [] and "build-the-legs#another-foot" in look(root).steps


def test_large_pictures_and_small_labels(root):
    change(root, "docs/guide/knee.svg", 'viewBox="0 0 700 300"', 'viewBox="0 0 1400 600"')
    (root / "docs/robot.png").write_bytes(PNG[:33] + b"x" * 500_001 + PNG[33:])
    site = look(root)
    assert site.warnings == [f"{GUIDE}: labels below 7 pixels, if the drawing is 700 pixels wide: knee.svg 6.0"]
    assert {text.split(": ", 1)[1] for text in site.wrong} == {"robot.png has 500 kB, the most is 500"}


# --- what has changed since the published version ---

def commit(root: Path) -> None:
    git = ["git", "-C", str(root), "-c", "user.name=x", "-c", "user.email=x@example.org"]
    for words in (["init", "-q"], ["add", "-A"], ["commit", "-q", "-m", "x"]):
        subprocess.run([*git, *words], check=True)


@pytest.fixture
def published(root) -> Path:
    commit(root)
    return root


def note(root: Path, words: str) -> None:
    change(root, "docs/CHANGES.md", "# What has changed\n", f"# What has changed\n\n<!-- {words} -->\n")


ENTRY = """## 2 Apr 2027: news

- **Concerns:** `two-legs`, WHAT
- **Urgent?** Stop
- **Ordered or on the table:** wait
- **Why:** it broke

## 14 Mar 2027"""


@pytest.mark.parametrize("file, old, new, name", [
    ("machine/legs/manifest.json", '"signature": "b"', '"signature": "c"', "TX-L-102"),         # a drawing
    ("machine/legs/manifest.json", "[100.0, 2.0]", "[100.0, 2.1]", "TX-L-101"),                 # a shape
    ("parts/list.csv", "24,1,steel", "24,2,steel", "M3x8"),
    ("parts/list.csv", "24,1,steel", "24,1,stainless", "M3x8"),
])
def test_what_has_changed_needs_an_entry(published, file, old, new, name):
    assert look(published).wrong == [] and look(published).said == "Compared with HEAD."
    change(published, file, old, new)
    assert [text for text in look(published).wrong if f"{name} has changed since HEAD. Add an entry" in text]
    change(published, "docs/CHANGES.md", "## 14 Mar 2027", ENTRY.replace("WHAT", f"`{name}`"))
    assert look(published).wrong == []
    change(published, "docs/CHANGES.md", f"`{name}`", f"`{name}-longer`")
    assert len(look(published).wrong) == 1
    note(published, f"{name}: only a note was reworded")
    assert look(published).wrong == []


def test_a_price_and_the_last_digit_need_no_entry(published):
    change(published, "machine/legs/manifest.json", "[100.0, 2.0]", "[100.004, 2.0]")
    change(published, "parts/list.csv", "M3x8,2026-12-24", "M3x8,2027-03-01")
    assert look(published).wrong == []


def test_an_old_note_does_not_hide_a_new_change(published):
    note(published, "M3x8: only a note was reworded")
    commit(published)
    change(published, "parts/list.csv", "24,1,steel", "24,1,brass")
    assert "M3x8 has changed since HEAD" in look(published).wrong[0]


def test_an_entry_stays(published):
    change(published, "docs/CHANGES.md", "one more hole", "a hole more")
    assert "the entry `14 Mar 2027: the knee has one more hole` is gone" in look(published).wrong[0]


def test_what_gets_worse_needs_an_entry_of_its_own(published):
    change(published, "docs/CHANGES.md", "Before you go on", "If you like")
    assert look(published).wrong == []
    change(published, "docs/CHANGES.md", "If you like\n- **Built", "Stop\n- **Built")
    assert "the entry `14 Mar 2027: the knee has one more hole` says `Stop` now" in look(published).wrong[0]


def test_ticks_are_not_lost(published):
    change(published, GUIDE, "### A1. The knee", "### A3. The knee")
    assert look(published).wrong == []                                                          # a number is no name
    change(published, GUIDE, "### Step 02. The foot", "### Step 02. The claw")
    assert "docs/site.yaml:21: build-the-legs#the-foot is gone" in look(published).wrong[0]
    change(published, SITE, "renamed: {", "renamed: {build-the-legs#the-foot: build-the-legs#the-claw, ")
    assert look(published).wrong == []
    change(published, SITE, "as: legs-parts", "as: parts-of-the-legs")
    assert "legs-parts is gone" in look(published).wrong[0]
    change(published, SITE, "renamed: {", "renamed: {legs-parts: null, ")
    assert look(published).wrong == []
