# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks the Markdown files: links, headings, pictures, prices, part numbers and the commands that they show.

    python docs/check_docs.py       a few seconds; prints what is wrong, or "Documents: nothing is wrong"

It needs git and Python 3.10 or newer, and nothing else. It opens no web page. In hardware/, the older studies, every
mistake is only a warning.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import unicodedata
from collections import Counter
from collections.abc import Iterable, Iterator
from functools import cached_property, lru_cache
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parent.parent
OLD = "hardware/"

# Pages that others link to already, and that nobody has written yet. Whoever writes one takes it out of here.
COMING = {
    "docs/guide/10-order-the-leg.md",
    "docs/guide/11-build-the-leg.md",
}
YOURS = {"first_part.py"}                                   # programs that a page asks its reader to write
ELSEWHERE = {"environments", "mujoco", "pip", "pytest", "reuse", "venv"}      # `environments`: from mesozoic-labs
PACKAGES = ("ros2_ws/src/*", "firmware/head/python")        # where programs lie that get installed before they run

WITH_PARTS = re.compile(r"docs/guide/.*|parts/.*|cad/\w+/(BUILD|ASSEMBLY)\.md|SAFETY\.md|CONTRIBUTING\.md")
NUMBER = re.compile(r"\bTR-[A-Z]+-\d+(?:-\d+)*\b")                              # TR-R-101: designed in this project
ORDER_ID = re.compile(r"[A-Z0-9]{2,}[A-Za-z0-9]*(?:[-.][A-Za-z0-9.]+)+")        # XT30-CAP, ISO4762-M3x12-12.9
NO_PART = re.compile(r"CERN-OHL-P-2\.0|Apache-2\.0|.*\.(csv|json|md|pdf|step|txt|yaml)")

START = r"(?:^|[\s;&|(])"
PYTHON = re.compile(START + r"(?:python3?(?:\.\d+)?|py)\s+(?:-[A-Za-ln-z]+\s+)*"        # python3 -u
                    r"(?:-m\s+([\w.]+)|([\w./\\-]+\.py)\b)(.*)")                        # -m cad.rig.check --fast
SHELL = re.compile(START + r"((?:[\w.-]+/)+[\w.-]+\.sh)\b(.*)")
ROS = re.compile(r"\bros2 (run|launch) ([\w-]+) ([\w.-]+)")
PRESET = re.compile(r"\bcmake\b.*?--preset[ =]([\w-]+)")
OPEN = re.compile(r"[<>*…{}$]|\.\.\.")                      # something that the reader has to fill in

PRICE = re.compile(r"\$\d+(?:,\d{3})*(?:\.\d+)?")
PRICED = re.compile(r"\[([^\[\]]*\$\d[^\[\]]*)\]\(\s*([^\s()<>#]+\.md)\b")            # [$2,783](../parts/rig.md#sums)

GITHUB = re.compile(r"https://github\.com/mesozoic-labs/triceratops-robot/(?:blob|tree)/main/([^\s)>\"']+)")
ON_GITHUB = re.compile(r"(\.\./)+(actions|blob|issues|pulls?|releases|tree|wiki)\b")    # beside the files of `main`


def all_files(root: Path) -> set[str]:
    """Every file that git knows or would add. Without git, as in a downloaded ZIP file, all that lie there."""
    if (root / ".git").exists():
        listed = subprocess.run(["git", "-C", str(root), "ls-files", "-z", "-c", "-o", "--exclude-standard"],
                                capture_output=True, encoding="utf-8", check=True).stdout
        return {f for f in listed.split("\0") if f and (root / f).is_file()}
    return {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()
            and not {".venv", "build", "__pycache__"} & set(p.relative_to(root).parts)}


def lines_of(text: str) -> Iterator[tuple[int, str, str]]:
    """(number, line, what it is): "text", "code", or one of the ``` lines around code, "open" and "close"."""
    fence = ""
    for number, line in enumerate(text.split("\n"), 1):
        mark = re.match(r"\s*(`{3,}(?=[^`]*$)|~{3,})", line)
        if not fence:
            fence = mark.group(1) if mark else ""
            yield number, line, "open" if mark else "text"
        elif mark and mark.group(1).startswith(fence):
            fence = ""
            yield number, line, "close"
        else:
            yield number, line, "code"


def split(text: str) -> tuple[str, list[list[tuple[int, str]]]]:
    """The text without its code, line for line, and the code: each block is a list of (line, one command)."""
    prose, blocks, goes_on = [], [], False
    for number, line, kind in lines_of(text):
        prose.append(line if kind == "text" else "")
        if kind == "open":
            blocks.append([])
        elif kind == "code":
            piece = line.strip().removesuffix("\\").rstrip()
            if goes_on:                                             # the line before ended in \
                number, before = blocks[-1].pop()
                piece = f"{before} {piece}"
            blocks[-1].append((number, piece))
        goes_on = kind == "code" and line.rstrip().endswith("\\")
    text = re.sub(r"<!--.*?-->", lambda m: "\n" * m.group().count("\n"), "\n".join(prose), flags=re.S)

    def take(m: re.Match) -> str:
        blocks.append([(text.count("\n", 0, m.start()) + 1, " ".join(m.group(2).split()))])
        return "\n" * m.group().count("\n")

    return re.sub(r"(?<!`)(`+)(?!`)((?:(?!\n\s*\n).)+?)(?<!`)\1(?!`)", take, text, flags=re.S), blocks


def anchor(heading: str) -> str:
    """What GitHub makes of a heading: lower case, only letters, digits, - and _, and a - for every space."""
    heading = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", heading)
    heading = re.sub(r"[`*]|<[^>]*>", "", heading).strip().lower()
    kinds = ((c, unicodedata.category(c)) for c in heading)
    return "".join(c for c, kind in kinds if kind[0] in "LM" or kind in ("Nd", "Pc") or c in " -").replace(" ", "-")


@lru_cache(maxsize=None)
def anchors(path: Path) -> frozenset[str]:
    """Every place in a page that a link can lead to."""
    text = path.read_text(encoding="utf-8", errors="replace")
    found, seen = set(re.findall(r"<a\s+(?:id|name)=\"([^\"]+)\"", text)), Counter()
    for _, line, kind in lines_of(text):
        if kind == "text" and (m := re.match(r" {0,3}#{1,6}\s+(.*?)(?:\s+#+)?\s*$", line)):
            name = anchor(m.group(1))
            found.add(f"{name}-{seen[name]}" if seen[name] else name)
            seen[name] += 1
    return frozenset(found)


def links(prose: str) -> Iterator[tuple[int, str]]:
    """Every link and every picture in a page: (line, where it leads)."""
    for form in (r"\]\(\s*<([^>\n]*)>", r"\]\(\s*([^\s()<>]+(?:\([^\s()]*\)[^\s()]*)*)",         # [text](target)
                 r"^ {0,3}\[(?!\^)[^\]\n]+\]:\s*<?([^\s>]+)",                                     # [text]: target
                 r"<(?:img|a)\s[^>]*?(?:src|href)=\"([^\"]+)\""):
        for m in re.finditer(form, prose, flags=re.M):
            yield prose.count("\n", 0, m.start(1)) + 1, m.group(1)


class Documents:
    def __init__(self, root: Path = ROOT):
        self.root, self.files = root, all_files(root)
        self.folders = {p.as_posix() for f in self.files for p in Path(f).parents}
        self.wrong: list[str] = []
        self.warnings: list[str] = []
        self.unwritten: Counter[str] = Counter()
        self.looked_at = Counter({"links": 0, "part numbers": 0, "commands": 0})

    def say(self, page: str, line: int, text: str) -> None:
        (self.warnings if page.startswith(OLD) else self.wrong).append(f"{page}:{line}: {text}")

    def read(self, file: str) -> str:
        return (self.root / file).read_text(encoding="utf-8", errors="replace")

    # --- links ---

    def link(self, page: str, line: int, target: str) -> None:
        if ours := GITHUB.match(target):
            target = "/" + ours.group(1)
        elif re.match(r"[A-Za-z][A-Za-z0-9+.-]*:|//", target):
            return                                                  # a web page
        self.looked_at["links"] += 1
        path, _, place = unquote(target).partition("#")
        path = path.partition("?")[0]
        base = "" if path.startswith("/") else os.path.dirname(page)
        goal = os.path.normpath(os.path.join(base, path.lstrip("/"))).replace("\\", "/") if path else page
        rows = re.fullmatch(r"L(\d+)(?:C\d+)?(?:-L(\d+)(?:C\d+)?)?", place)
        if goal in COMING and goal not in self.files:
            self.unwritten[goal] += 1
        elif goal.startswith(".."):
            if not ON_GITHUB.match(target):
                self.say(page, line, f"{target} leads out of the repository")
        elif goal not in self.files and goal not in self.folders:
            hidden = ": git ignores it, or knows it with other capital letters" if (self.root / goal).exists() else ""
            self.say(page, line, f"{target} leads nowhere{hidden}")
        elif rows:
            if goal in self.files and int(rows.group(2) or rows.group(1)) > self.read(goal).count("\n") + 1:
                self.say(page, line, f"{target}: the file has fewer lines")
        elif place and goal.endswith(".md") and place.lower() not in anchors(self.root / goal):
            self.say(page, line, f"{target}: no such heading")

    def price(self, page: str, line: int, words: str, target: str) -> None:
        """A price in the words of a link stands on the page behind the link, or one of the two is out of date."""
        goal = os.path.normpath(os.path.join(os.path.dirname(page), unquote(target))).replace("\\", "/")
        for price in PRICE.findall(words) if goal in self.files else ():
            if price.removesuffix(".00") not in {p.removesuffix(".00") for p in PRICE.findall(self.read(goal))}:
                self.say(page, line, f"{price} does not stand in {target}")

    # --- part numbers ---

    @cached_property
    def parts(self) -> set[str]:
        """Every number and ID in the bills and in the lists of what is made."""
        known = set()
        for file in self.files:
            if re.fullmatch(r"cad/\w+/bill\.json", file):
                bill = json.loads(self.read(file))
                known |= {*bill.get("made", {}), *bill.get("bought", {})}
            elif re.fullmatch(r"(machine|print)/\w+/manifest\.json", file):
                known |= set(json.loads(self.read(file)).get("parts", {}))
            elif re.fullmatch(r"electrical/(\w+/)?(bill|parts|wiring|boards)\.yaml", file):
                known |= {*re.findall(r"\bid:\s*[\"']?([\w./+-]+)", self.read(file)), *NUMBER.findall(self.read(file))}
        return known

    def part(self, page: str, line: int, name: str) -> None:
        self.looked_at["part numbers"] += 1
        if name not in self.parts and not NO_PART.fullmatch(name):
            self.say(page, line, f"{name} stands in no bill")

    # --- commands ---

    def find(self, path: str, bases: Iterable[str]) -> str | None:
        """The file or folder of this repository that a command means, if there is one."""
        for base in bases:
            goal = os.path.normpath(os.path.join(base, path.replace("\\", "/"))).replace("\\", "/")
            if goal in self.files or goal in self.folders:
                return goal
        return None

    def module(self, name: str, bases: Iterable[str]) -> str | None:
        """The file that `python -m name` starts."""
        installed = [f.relative_to(self.root).as_posix() for p in PACKAGES for f in self.root.glob(p)]
        path = name.replace(".", "/")
        return self.find(path + ".py", [*bases, *installed]) or self.find(path + "/__main__.py", [*bases, *installed])

    def program(self, page: str, line: int, file: str, rest: str) -> None:
        """Does the program know the options and the first word that the page gives it?"""
        near = {f for f in self.files if f.endswith(".py") and os.path.dirname(f) == os.path.dirname(file)}
        source = "\n".join(self.read(f) for f in sorted({file, *(near if file.endswith(".py") else ())}))
        words = re.split(r"\s#|[;&|)]|\s>", rest)[0].split()
        for option in (w.split("=")[0] for w in words if re.match(r"--[a-z]", w)):
            if option != "--help" and '"$@"' not in source and not re.search(re.escape(option) + r"(?![\w-])", source):
                self.say(page, line, f"{file} has no option {option}")
        if words and "add_subparsers" in source and re.fullmatch(r"[a-z][a-z_-]+", words[0]):
            if not re.search(rf"[\"']{re.escape(words[0])}[\"']", source):
                self.say(page, line, f"{file} has no command {words[0]}")

    def command(self, page: str, line: int, text: str, bases: list[str]) -> None:
        """One line of code. `bases` are the folders from which it may be meant."""
        for name, path, rest in PYTHON.findall(text):
            self.looked_at["commands"] += 1
            if OPEN.search((name or path) + rest[:1]) or path in YOURS:
                continue
            if name in ("pip", "pytest"):
                for word in re.findall(r"(?<!\S)(?:-r |-e |--ignore=)?((?:[\w.-]+/)+[\w.-]*)(?=::|\s|$)", rest):
                    if not self.find(word, bases):
                        self.say(page, line, f"{word} is not there")
            elif name.split(".")[0] in ELSEWHERE:
                continue
            elif file := self.module(name, bases) if name else self.find(path, bases):
                self.program(page, line, file, rest)
            else:
                self.say(page, line, f"there is no program {name or path}")
        for path, rest in SHELL.findall(text):
            self.looked_at["commands"] += 1
            if file := self.find(path, bases):
                self.program(page, line, file, rest)
            else:
                self.say(page, line, f"there is no program {path}")
        for what, package, name in ROS.findall(text):
            self.looked_at["commands"] += 1
            setup = f"ros2_ws/src/{package}/setup.py"
            if not (f"ros2_ws/src/{package}/launch/{name}" in self.files if what == "launch" else
                    setup in self.files and re.search(rf"[\"']{re.escape(name)}\s*=", self.read(setup))):
                self.say(page, line, f"there is no program ros2 {what} {package} {name}")
        for name in PRESET.findall(text):
            self.looked_at["commands"] += 1
            file = self.find("CMakePresets.json", bases) or self.find("firmware/CMakePresets.json", [""])
            presets = json.loads(self.read(file)) if file else {}
            if name not in {p["name"] for v in presets.values() if isinstance(v, list) for p in v}:
                self.say(page, line, f"cmake knows no preset {name}")

    # --- all of it ---

    def page(self, page: str) -> None:
        text = self.read(page)
        prose, blocks = split(text)
        for line, target in links(prose):
            self.link(page, line, target)
        for m in PRICED.finditer(prose):
            self.price(page, prose.count("\n", 0, m.start()) + 1, *m.groups())
        if WITH_PARTS.fullmatch(page):
            for number, line in enumerate(text.split("\n"), 1):
                for name in NUMBER.findall(line):
                    self.part(page, number, name)
            for line, piece in (p for block in blocks for p in block):
                if ORDER_ID.fullmatch(piece) and not NUMBER.fullmatch(piece):
                    self.part(page, line, piece)
        above = ["", *(f.as_posix() for f in Path(page).parents)]   # a command starts at the top, or beside its page
        for block in blocks:
            went: list[str] = []
            for line, piece in block:
                if m := re.match(r"(?:\$ )?cd ([\w./-]+)", piece):
                    went = [f] if (f := self.find(m.group(1), [*went, *above])) else went
                self.command(page, line, piece, [*went, *above])

    def check(self) -> None:
        for page in sorted(self.files):
            if page.endswith(".md"):
                self.page(page)
            elif re.fullmatch(r"\.github/.*\.ya?ml", page):         # the forms for a new issue link to pages, too
                for number, line in enumerate(self.read(page).split("\n"), 1):
                    for m in GITHUB.finditer(line):
                        self.link(page, number, m.group())
        for page in sorted(COMING & self.files):
            self.wrong.append(f"docs/check_docs.py: {page} is written now. Take it out of COMING")


def main() -> int:
    sys.stdout.reconfigure(errors="replace")                        # an old Windows window does not know every sign
    documents = Documents()
    documents.check()
    for text in documents.warnings:
        print("warning:", text)
    for page, count in sorted(documents.unwritten.items()):
        print(f"not written yet: {page}. Links that wait for it: {count}")
    for text in documents.wrong:
        print(text)
    looked = ", ".join(f"{n} {what}" for what, n in documents.looked_at.items())
    print(f"Documents: {len(documents.wrong) or 'nothing is'} wrong. Looked at {looked}.")
    return 1 if documents.wrong else 0


if __name__ == "__main__":
    sys.exit(main())
