# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Checks docs/site.yaml, from which mesozoiclabs.com makes the pages of this robot, and the rules that the pages keep.

    python docs/check_site.py                   a second; prints what is wrong, or "Site: nothing is wrong"
    python docs/check_site.py --since COMMIT    compare with this version instead of the published one

It needs git, Python 3.10 or newer and PyYAML. Links, prices, part numbers and commands of all pages are the work of
check_docs.py beside it. Nothing in here knows the Triceratops: another robot takes the file as it is.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import subprocess
import sys
from collections.abc import Iterator
from datetime import datetime
from pathlib import Path
from urllib.parse import unquote
from xml.etree import ElementTree

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_docs import COMING, ROOT, Documents, anchor, anchors, lines_of, links, split  # noqa: E402

MANIFEST = "docs/site.yaml"
SCHEMA = "mesozoic.guide/v1"
PUBLISHED = "origin/main"                           # the website takes its copy from there

# What has to stand in the manifest, and what may. Other names are typing mistakes.
FORM = {"schema": str, "robot": str, "letters": str, "pages": dict, "stages": dict, "blocks": dict, "help": dict,
        "license": dict}
PAGES = {"overview": str, "safety": str, "stages": str, "changes": str}
STAGE = {"ready": bool, "block": str, "from": str, "begin": str, "before": str}
CHAPTER = {"as": str, "group": str, "safety_first": bool, "list": str, "workshop": list}
AGAIN = {"what": str, "begin": str, "chapters": list}
DATA = {"number": int, "name": str, "brings": str, "state": str, "likely": int, "about": dict, "about_so_far": dict}
RANGE = {"low", "likely", "high"}                                               # of `about`: costs as words, "$2,800"
BOUGHT = ("maker and number", "must", "order", "needed")                        # columns that change what you buy

NAME = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")
TAKEN = {*PAGES, "license", "files", "parts"}                                   # addresses below every robot
STEP = re.compile(r"(?:Later: +)?(?:Step \d+[a-z]?|[A-Z]\d+|Part (?:[A-Z]|\d+))[.:] +(.+)")    # Step 5. A1. Part A.
NEARLY = re.compile(r"(?:Later: *)?(?:step|part) (?:\d|[a-z]\b(?! ))", re.I)    # meant as a step: "Step 5 Spacers"
BOX = re.compile(r"\s*>\s*\[!(\w+)\]")
ALMOST = re.compile(r"(?:\s*>[\s>*_]*\[!?|[\s*_]*\[!)\s*(?:caution|warning|note|tip|important)\s*\](?!\()",
                    re.I)                           # meant as a box
TICK = re.compile(r"\s*[-*+] \[[ xX]\] +(.+)")
RULER = re.compile(r"\s*\|?\s*:?-+:?\s*(\|\s*:?-+:?\s*)*\|?\s*")                  # | --- | --- |
WORDS = r"((?:[^\[\]]|\[[^\[\]]*\])*)"                                          # between the brackets of a link
EMPTY = {"above", "below", "here", "its own page", "its page", "link", "more", "this", "this file", "this is how",
         "this page", "this section", "this table"}
END, STATUS, WHAT = "**What you will have at the end:**", "**Status, ", "**What it is going to be:**"
MAY = "**You may "                                  # who may use it, and for what
URGENT = ("Stop", "Before you go on", "If you like")
ANSWERS = ("Not ordered yet", "Ordered or on the table", "Built in")
URGENTLY = re.compile(r"\s*[-*+]\s+\*\*Urgent")
MAKES = (".dxf", ".pdf", ".step", ".stp", ".stl", ".3mf")                       # what a workshop opens
# The words of a drawing. Whatever else stands in an SVG could be a program, or call one from another place.
DRAWS = set("""svg g defs symbol use marker clipPath mask pattern linearGradient radialGradient stop title desc
    path rect circle ellipse line polyline polygon text tspan textPath image""".split())
LOOKS = set("""id class viewBox preserveAspectRatio version width height x y x1 y1 x2 y2 dx dy cx cy r rx ry fx fy d
    points transform rotate textLength lengthAdjust startOffset offset href
    fill fill-rule fill-opacity stroke stroke-width stroke-linejoin stroke-linecap stroke-miterlimit stroke-dasharray
    stroke-dashoffset stroke-opacity opacity color paint-order vector-effect shape-rendering text-rendering display
    visibility overflow font-family font-size font-style font-weight letter-spacing word-spacing text-anchor
    text-decoration dominant-baseline alignment-baseline baseline-shift white-space
    marker-start marker-mid marker-end refX refY markerWidth markerHeight markerUnits orient
    clip-path clip-rule clipPathUnits mask maskUnits maskContentUnits patternUnits patternContentUnits patternTransform
    gradientUnits gradientTransform spreadMethod stop-color stop-opacity
    role lang aria-label aria-labelledby aria-describedby aria-hidden""".split())
# What may stand before a bracket in a value. url() leads to a place in the same drawing, and nothing else can load.
CALLS = set("matrix translate scale rotate skewX skewY rgb rgba hsl hsla url".split())
DESCRIPTION = 155                                   # characters that a search engine shows
LARGEST, LIMIT = 500_000, 25 * 2**20                # bytes: of a picture, and of any file on the website
LINKED = 2_000_000                                  # bytes: up to here a picture behind a link opens on the website
SMALLEST, WIDTH = 7, 700                            # pixels: a label can be read, in a picture as wide as this

Problems = Iterator[tuple[int, str]]                # line, what is wrong


def plain(words: str) -> str:
    """Without links, bold letters and code signs."""
    return re.sub(r"[*`]", "", re.sub(rf"!?\[{WORDS}\]\([^)]*\)", r"\1", words)).strip()


def unreadable(address: str) -> bool:
    """Does a browser stumble over a % in it?"""
    try:
        return bool(re.search(r"%(?![0-9A-Fa-f]{2})", address)) or not unquote(address, errors="strict")
    except UnicodeDecodeError:
        return True


def broken(name: str, data: bytes) -> str:
    """What is wrong with this picture? It may be cut off, no picture of its kind, or a drawing with a program in it."""
    if name.endswith(".png"):
        whole = data.startswith(b"\x89PNG\r\n\x1a\n") and data.endswith(b"IEND\xaeB`\x82")
    elif name.endswith((".jpg", ".jpeg")):
        whole = data.startswith(b"\xff\xd8\xff") and b"\xff\xd9" in data[-64:]
    elif name.endswith(".webp"):
        whole = data[:4] == b"RIFF" and data[8:12] == b"WEBP" and len(data) >= 8 + int.from_bytes(data[4:8], "little")
    else:
        return strange(data)
    return "" if whole else "is no whole picture, or of another kind than its name says"


def foreign(key: str, value: str) -> bool:
    """Does this value of a drawing take something from another place?"""
    if key == "href":
        return not re.match(r"#|data:image/(?:png|jpeg|webp);base64,", value)
    calls = re.findall(r"([\w-]+)\(\s*[\"']?(#?)", value)
    return key != "aria-label" and ("\\" in value or any(name not in CALLS or name == "url" and not here
                                                         for name, here in calls))


def strange(svg: bytes) -> str:
    """Is there more in a drawing than shapes and words?"""
    try:
        text = svg.decode()
    except UnicodeDecodeError:
        text = ""
    if not text or re.match(r"\s*<\?xml[^>]*\sencoding\s*=\s*[\"'](?!utf-8[\"'])", text, re.I):
        return "has to be saved as UTF-8"
    if m := re.search(r"<!(?!--)\w*|<\?(?!xml\s)[\w-]*", text):
        return f"holds {m.group()}: only shapes and words belong in a drawing"
    try:
        parts = [x for x in ElementTree.fromstring(svg).iter() if isinstance(x.tag, str)]
    except ElementTree.ParseError as error:
        return f"is no whole drawing: {error}"
    for part in parts:
        space, _, name = part.tag.rpartition("}")
        if space != "{http://www.w3.org/2000/svg" or name not in DRAWS:
            return f"holds <{name}>: only shapes and words belong in a drawing. DRAWS in check_site.py lists them"
        for key, value in part.items():
            key = re.sub(r"^\{http://www\.w3\.org/(?:1999/xlink|XML/1998/namespace)\}", "", key)
            if key not in LOOKS and key != "space":
                return f"has {key}=... in <{name}>: nobody knows it. LOOKS in check_site.py lists what a drawing needs"
            if foreign(key, value):
                return f"takes something from another place: {value[:60]}"
    return ""


class Page:
    """One Markdown file, taken apart. Its comments are left out, as a reader does not see them."""

    def __init__(self, text: str):
        rows = list(lines_of(text))
        shown = "\n".join(line if kind == "text" else "" for _, line, kind in rows)
        shown = re.sub(r"<!--.*?-->", lambda m: "\n" * m.group().count("\n"), shown, flags=re.S).split("\n")
        self.rows = [(n, words if kind == "text" else line, kind) for (n, line, kind), words in zip(rows, shown)]
        self.prose = split(text)[0]                                             # also without code
        self.headings: list[tuple[int, int, str]] = []                          # line, level, words
        self.tables: list[list[tuple[int, list[str]]]] = []                     # each row: line, cells
        table: list[tuple[int, str]] = []
        for number, line, kind in [*self.rows, (0, "", "end")]:
            if kind == "text" and (m := re.match(r" {0,3}(#{1,6})\s+(.*?)(?:\s+#+)?\s*$", line)):
                self.headings.append((number, len(m.group(1)), m.group(2)))
            if kind == "text" and line.lstrip().startswith("|"):
                table.append((number, line))
            elif table:
                if len(table) > 1 and RULER.fullmatch(table[1][1]):
                    self.tables.append([(n, [cell.strip() for cell in re.split(r"(?<!\\)\|", row.strip())[1:-1]])
                                        for n, row in (table[0], *table[2:])])
                table = []

    def text(self, start: int = 1, stop: int | None = None) -> str:
        """The words from one line up to the line before another."""
        return "\n".join(line if kind == "text" else "" for _, line, kind in self.rows[start - 1:stop and stop - 1])

    def section(self, name: str) -> tuple[int, int] | None:
        """The line below a heading, and the line after its last one."""
        for i, (number, level, words) in enumerate(self.headings):
            if anchor(words) == name:
                return number + 1, next((n for n, other, _ in self.headings[i + 1:] if other <= level),
                                        len(self.rows) + 1)
        return None

    def beginning(self) -> int:
        """The line of the first heading below the title."""
        return next((n for n, level, _ in self.headings if level > 1), len(self.rows) + 1)

    def steps(self) -> Iterator[tuple[int, str]]:
        """What gets a box to tick on the website: (line, name). A part that has steps of its own gets none."""
        for i, (number, level, words) in enumerate(self.headings):
            if m := STEP.fullmatch(words):
                below = self.headings[i + 1:]
                end = next((j for j, (_, other, _) in enumerate(below) if other <= level), len(below))
                if not any(STEP.fullmatch(inner) for _, _, inner in below[:end]):
                    yield number, anchor(m.group(1))

    def pictures(self) -> Iterator[tuple[int, str, str]]:
        """(line, what it shows in words, file)"""
        text = self.text()
        for m in re.finditer(rf"!\[{WORDS}\]\(\s*<?([^\s)>]+)", text):
            yield text.count("\n", 0, m.start()) + 1, m.group(1), m.group(2)

    def boxes(self) -> Iterator[tuple[int, str]]:
        for number, line, kind in self.rows:
            if kind == "text" and (m := BOX.match(line)):
                yield number, m.group(1)


# --- the rules that every page keeps ---------------------------------------------------------------------------------

def headings(page: Page) -> Problems:
    if [level for _, level, _ in page.headings].count(1) != 1 or page.headings[0][1] != 1:
        yield 1, "needs one title with a single #, at the top"
    seen, before = {}, 1
    for number, level, words in page.headings:
        if level > before + 1:
            yield number, f"{'#' * level} comes after {'#' * before}: a level is left out"
        if anchor(words) in seen:
            yield number, f"the same words as the heading in line {seen[anchor(words)]}"
        if NEARLY.match(words) and not STEP.fullmatch(words):
            yield number, f"`{words}` gets no box to tick. A step begins like `Step 5. Spacers` or `Part A. Try it`"
        seen.setdefault(anchor(words), number)
        before = level


def words(page: Page) -> Problems:
    """Links, HTML, boxes and code."""
    text, prose = page.text(), page.prose
    for m in re.finditer(rf"(?<!!)\[{WORDS}\]\(", text):
        if plain(m.group(1)).lower().strip(" .:,") in EMPTY:
            yield text.count("\n", 0, m.start()) + 1, f"[{m.group(1)}] does not say where the link leads"
    for number, target in links(prose):
        if re.match(r"(?!https:|mailto:)[A-Za-z][A-Za-z0-9+.-]*:|/", target):
            yield number, f"{target}: only https:, mailto: and paths without / in front can be used"
        elif unreadable(target):
            yield number, f"{target}: a browser cannot read this address. A percent sign is %25 there"
    for m in re.finditer(r"<(?!https:|mailto:)[A-Za-z/!?][^>]*>?", prose):
        number = prose.count("\n", 0, m.start()) + 1
        if not re.fullmatch(r"<br\s*/?>", m.group()):
            yield number, f"HTML: {' '.join(m.group().split())[:40]}. What the reader fills in is code"
        elif not page.rows[number - 1][1].lstrip().startswith("|"):
            yield number, "<br> outside a table"
    starts = [n for n, _, _ in page.headings]
    sections = [sum(n <= number for n in starts) for number, _ in page.boxes()]
    for i, (number, kind) in enumerate(page.boxes()):
        if kind not in ("CAUTION", "WARNING"):
            yield number, f"a box [!{kind}]. Only CAUTION (people) and WARNING (parts) are left"
        if sections[:i].count(sections[i]) == 2:
            yield number, "the third box in one section. Nobody reads three"
    for (_, above, _), (number, line, kind) in zip([(0, "", ""), *page.rows], page.rows):
        if kind == "text" and ALMOST.match(line) and (above.lstrip().startswith(">")
                                                      or not re.fullmatch(r" {0,3}> ?\[!\w+\] *", line)):
            yield number, ("looks like a box and becomes none, so nobody sees that it is a warning. A box is a quote "
                           "that begins with `> [!CAUTION]`, alone in its line")
    for number, line, kind in page.rows:
        if kind == "open" and not line.strip().strip("`~"):
            yield number, "a block of code without a language. What a computer answers is `text`"


def tables(page: Page) -> Problems:
    for (number, head), *_ in page.tables:
        if len(head) > 5:
            yield number, f"a table with {len(head)} columns. A phone has room for five"
        if empty := [str(i) for i, cell in enumerate(head, 1) if not plain(cell)]:
            yield number, f"column {' and '.join(empty)} of this table has no name"


def pictures(page: Page, folder: Path) -> Problems:
    for number, shows, file in page.pictures():
        if re.match(r"[A-Za-z][A-Za-z0-9+.-]*:|/", file):
            yield number, f"{file}: a picture has to lie in this repository"
        elif not file.endswith((".svg", ".png", ".jpg", ".jpeg", ".webp")):
            yield number, f"{file}: only svg, png, jpg and webp"
        elif unreadable(file):
            yield number, f"{file}: a browser cannot read this address. A percent sign is %25 there"
        elif (picture := folder / unquote(file)).is_file():             # if it is not there, check_docs.py says so
            if (size := picture.stat().st_size) > LARGEST:
                yield number, f"{file} has {size // 1000} kB, the most is {LARGEST // 1000}"
            if problem := broken(file, picture.read_bytes()):
                yield number, f"{file} {problem}"
        if len(shows.split()) < 3:
            yield number, f"![{shows}] does not tell whoever cannot see it what it shows"
    shown = {file for _, _, file in page.pictures()}
    for number, file in links(page.prose):                              # a picture behind a link opens on the website
        if file not in shown and re.fullmatch(r"(?!/|[A-Za-z][\w+.-]*:).*\.(?:svg|png|jpe?g|webp)", file):
            if (picture := folder / unquote(file)).is_file() and picture.stat().st_size <= LINKED:
                if problem := broken(file, picture.read_bytes()):
                    yield number, f"{file} {problem}"


def beginning(page: Page) -> Problems:
    for sign in (END, STATUS):
        if sign not in page.text(1, page.beginning()):
            yield 1, f"needs a paragraph that begins with {sign.strip('* ')} before its first section"


def ending(page: Page) -> Problems:
    start, stop = page.section("check-before-you-go-on") or (0, 0)
    if not start:
        yield len(page.rows), "ends without `## Check before you go on`"
        return
    boxes = [plain(m.group(1)) for line in page.text(start, stop).split("\n") if (m := TICK.match(line))]
    if not boxes:
        yield start - 1, "this list has no boxes: `- [ ]` and something that a person can answer with yes"
    if len(set(boxes)) < len(boxes):
        yield start - 1, "two lines of this list have the same words"
    for number, level, title in page.headings:
        if number >= stop and level <= 2 and not title.startswith("Later"):
            yield number, (f"{plain(title)} comes after the check, with which a chapter ends. If it is for another "
                           "day, begin its heading with `Later:`")


def small_labels(page: Page, folder: Path) -> dict[str, float]:
    """Drawings with labels that nobody can read when the picture is WIDTH pixels wide: name, pixels."""
    found = {}
    for path in (folder / file for _, _, file in page.pictures() if file.endswith(".svg")):
        svg = path.read_text(encoding="utf-8") if path.is_file() else ""
        wide = re.search(r'viewBox="[\d.-]+[\s,]+[\d.-]+[\s,]+([\d.]+)', svg)
        sizes = [float(x) for x in re.findall(r'font-size[=:]\s*"?([\d.]+)', svg)]
        if wide and sizes and (size := min(sizes) * WIDTH / float(wide.group(1))) < SMALLEST:
            found[path.name] = size
    return found


def silent_steps(page: Page) -> list[str]:
    """Steps that never say how a person sees that they are right: "Right when ...", or a table with such a column."""
    found = []
    for i, (number, level, words) in enumerate(page.headings):
        stop = next((n for n, other, _ in page.headings[i + 1:] if other <= level), None)
        if number in dict(page.steps()) and not re.search(r"\bRight\b", page.text(number + 1, stop)):
            found.append(re.split(r"[.:] ", words.removeprefix("Later: "))[0])
    return found


# --- this robot ------------------------------------------------------------------------------------------------------

def address(chapter: dict) -> str:
    """The file name without the number in front, or the name that the manifest gives."""
    return chapter.get("as") or re.sub(r"^\d+-|\.md$", "", chapter["file"].split("/")[-1])


def entries(text: str) -> dict[str, str]:
    """The entries of the page of changes: heading, text."""
    parts = re.split(r"(?m)^## +(.+?) *$", "\n".join(line for _, line, _ in Page(text).rows))
    return dict(zip(parts[1::2], parts[2::2]))


def same_part(old: dict, new: dict) -> bool:
    """The same rule as unchanged() in cad/common/export.py, which needs the CAD packages."""
    a, b = old.get("shape", []), new.get("shape", [])
    return old.get("signature") == new.get("signature") and len(a) == len(b) and all(
        abs(x - y) <= 0.006 + 1e-6 * abs(x) for x, y in zip(a, b))


class Site(Documents):
    def __init__(self, root: Path = ROOT):
        super().__init__(root)
        self.pages: dict[str, str] = {}             # file: one of PAGES, "chapter" or "list"
        self.chapters: dict[str, dict] = {}         # address: its entry in the manifest
        self.steps: dict[str, int] = {}             # chapter#step: line
        self.stages: list[dict] = []
        self.data: dict = {}

    def complain(self, word: object, text: str) -> None:
        """Something in the manifest is wrong. `word` stands in its line."""
        rows = enumerate(self.read(MANIFEST).split("\n"), 1)
        self.say(MANIFEST, next((n for n, x in rows if str(word) in x.partition("# ")[0]), 1), text)

    def fits(self, entry: object, name: str, must: dict[str, type], may: dict[str, type] = {}) -> bool:
        """Has this entry all values that it needs, and no others?"""
        if not isinstance(entry, dict):
            self.complain(name, f"{name}: here belong {', '.join(must)}")
            return False
        known, before = must | may, len(self.wrong)
        for key in must.keys() - entry.keys():
            self.complain(name, f"{name}: {key} is missing")
        for key, value in entry.items():
            if key not in known:
                self.complain(key, f"{name}: nobody knows {key}. Known here: {', '.join(known)}")
            elif type(value) is not known[key] or value == "":
                self.complain(key, f"{name}: {key} has the wrong form")
        return len(self.wrong) == before

    def place(self, word: object) -> bool:
        """Does `file#heading` exist?"""
        file, _, heading = str(word).partition("#")
        if re.search(r"^/|\\|:|(^|/)\.\.?(/|$)", file):
            self.complain(word, f"{word}: a path from the root of the repository belongs here")
        elif file not in self.files:
            self.complain(word, f"{file} {'is a folder' if file in self.folders else 'leads nowhere'}")
        elif heading and heading not in anchors(self.root / file):
            self.complain(word, f"{word}: no such heading")
        else:
            return True
        return False

    # --- the manifest ---

    def manifest(self) -> None:
        try:
            data = yaml.safe_load(self.read(MANIFEST))
        except (OSError, yaml.YAMLError) as error:
            self.say(MANIFEST, 1, f"cannot be read: {error}")
            return
        if not self.fits(data, "schema", FORM, {"about": dict, "renamed": dict}):
            return
        self.data = data
        if data["schema"] != SCHEMA:
            self.complain("schema", f"this program knows only {SCHEMA}")
        if not NAME.fullmatch(data["robot"]) or not re.fullmatch(r"[A-Z]{2}", data["letters"]):
            self.complain("robot", "robot becomes an address: small letters, digits, hyphens. letters are two capitals")
        if self.fits(data["pages"], "pages", PAGES):
            self.pages = {file: kind for kind, file in data["pages"].items() if self.place(file)}
        for name, block in data["blocks"].items():
            if not NAME.fullmatch(str(name)):
                self.complain(name, f"{name}: small letters, digits and hyphens only")
            if self.fits(block, name, {"chapters": list}, {"again": dict}):
                for chapter in block["chapters"]:
                    self.chapter(name, chapter)
                if "again" in block and self.fits(block["again"], "again", AGAIN):
                    ours = {x.get("file") for x in block["chapters"]}
                    for place in (block["again"]["begin"], *block["again"]["chapters"]):
                        file, _, heading = place.partition("#")
                        if self.place(place) and file not in ours:
                            self.complain(place, f"{place} is in no chapter of {name}")
                        elif heading and place in block["again"]["chapters"] and file in self.files:
                            page = Page(self.read(file))
                            boxes = {number for number, _ in page.steps()}
                            if not any(number in boxes and anchor(words) == heading and not words.startswith("Later")
                                       for number, _, words in page.headings):
                                self.complain(place, f"{place} has no box to tick on the first day")
        folders = {Path(file).parent for file in self.pages}
        for file in map(Path, sorted(self.files - self.pages.keys())):
            if file.parent in folders and re.fullmatch(r"\d+-.*\.md", file.name):
                self.say(MANIFEST, 1, f"{file.as_posix()} looks like a chapter and stands in no block")
        if self.fits(data["stages"], "stages", {"data": str, "table": str, "path": list}):
            self.path(**data["stages"])
        ask = data["help"]
        fine = self.fits(ask, "help", {"form": str, "where": str, "version": str}, {"contribute": str})
        if fine and all([self.place(ask[key]) for key in ("form", "contribute") if key in ask]):
            fields = {x.get("id") for x in yaml.safe_load(self.read(ask["form"]))["body"]}
            for field in sorted({ask["where"], ask["version"]} - fields):
                self.complain("help", f"{ask['form']} has no field {field}")
        give = data["license"]
        if self.fits(give, "license", {"credit": str, "page": str, "downloads": list}):
            if all([self.place(file) for file in (give["page"], *give["downloads"])]):
                if give["credit"] not in self.read(give["page"]):
                    self.complain("credit", f"{give['page']} gives the credit in other words")

        for name, words in data.get("about", {}).items():
            if name not in {*PAGES, "license", *self.chapters}:
                self.complain(f"{name}:", f"about: this robot has no page {name}")
            elif not isinstance(words, str) or not re.fullmatch(rf"[^\[\]*`<>]{{20,{DESCRIPTION}}}[.!?]", words):
                self.complain(f"{name}:", f"about: {name} needs one sentence of at most {DESCRIPTION} characters, "
                                          "without links and bold words. Search engines show it")

    def chapter(self, block: str, entry: object) -> None:
        if isinstance(entry, dict) and "coming" in entry:
            if self.fits(entry, block, {"coming": str, "name": str}, {"group": str}):
                if entry["coming"] in self.files:
                    self.complain(entry["coming"], f"{entry['coming']} is written now: make a `file` of it")
                elif entry["coming"] not in COMING:
                    self.complain(entry["coming"], f"{entry['coming']} does not stand in COMING in docs/check_docs.py")
        elif self.fits(entry, block, {"file": str}, CHAPTER):
            file, name = entry["file"], address(entry)
            if not NAME.fullmatch(name) or name in TAKEN or name in self.chapters:
                self.complain(file, f"{name} is taken, or no address: small letters, digits, hyphens. Add `as`")
            elif file in self.pages:
                self.complain(file, f"{file} stands here twice")
            elif self.place(file):
                self.pages[file], self.chapters[name] = "list" if "list" in entry else "chapter", entry
            if {"list", "workshop"} & entry.keys() and not entry.get("safety_first"):
                self.complain(file, f"people order from {file}. Safety comes first: add `safety_first: true`")
            if "list" in entry and self.place(entry["list"]) and file in self.files:
                self.order_list(file, entry["list"])
            for folder in entry.get("workshop", ()):
                self.workshop(folder)

    def path(self, data: str, table: str, path: list) -> None:
        if self.place(data):
            try:
                self.stages = json.loads(self.read(data))
                if not all(type(x[k]) is kind and (kind is not dict or x[k].keys() == RANGE)
                           for x in self.stages for k, kind in DATA.items()):
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                self.stages = []
                self.say(data, 1, f"has to be a list of stages, each with {', '.join(DATA)}")
        blocks, used = self.data["blocks"], set()
        for entry in path:
            if not self.fits(entry, "path", {"number": int}, STAGE):
                continue
            sign, block = f"number: {entry['number']},", entry.get("block")
            for word in (entry[k] for k in ("begin", "before") if k in entry):
                if self.place(word) and word.partition("#")[0] not in self.pages:
                    self.complain(word, f"{word} is no page of the website")
            if "before" not in entry and any(x["number"] == entry["number"] and x["likely"] for x in self.stages):
                self.complain(sign, f"stage {entry['number']} costs money. `before` has to say what must be true first")
            if "from" in entry:
                if not block or not re.fullmatch(r"[\w.-]+/[\w.-]+", entry["from"]):
                    self.complain(sign, "`from` is an owner/repository, and `block` has to stand beside it")
            elif block:
                used.add(block)
                if block not in blocks:
                    self.complain(sign, f"there is no block {block}")
                elif not entry.get("ready") and any({"list", "workshop"} & x.keys() for x in blocks[block]["chapters"]):
                    self.complain(sign, f"people order from the chapters of {block}, and the stage is not `ready`")
        if self.stages and [x["number"] for x in self.stages] != (numbers := [x.get("number") for x in path]):
            self.complain("path", f"path has the stages {numbers}, {data} has others")
        for name in blocks.keys() - used:
            self.complain(name, f"no stage uses the block {name}")

    def workshop(self, folder: object) -> None:
        """Every file of a set exists, and every part belongs to this robot."""
        file = f"{folder}/manifest.json"
        if file not in self.files:
            self.complain(folder, f"{file} leads nowhere. Without it there is no download")
            return
        for number, part in json.loads(self.read(file))["parts"].items():
            if not number.startswith(self.data["letters"] + "-"):
                self.say(file, 1, f"{number} does not begin with {self.data['letters']}")
            if not re.fullmatch(r"[a-z0-9-]+", part.get("process", "")):
                self.say(file, 1, f"{number} needs a process in small letters. The download has a folder for each")
            for name in part["files"]:
                if not re.fullmatch(r"[\w-][\w.-]*", name, re.A) or not name.lower().endswith(MAKES):
                    self.say(file, 1, f"{name} of {number}: a workshop opens {', '.join(MAKES)}, with plain letters in "
                                      "the name")
                elif f"{folder}/{name}" not in self.files:
                    self.say(file, 1, f"{name} of {number} is missing")
                elif (self.root / str(folder) / name).stat().st_size > LIMIT:
                    self.say(file, 1, f"{name} is larger than the website can hold")

    def rows(self, file: str) -> list[dict[str, str]]:
        return list(csv.DictReader(self.read(file).splitlines()))

    def order_list(self, page: str, file: str) -> None:
        """The website puts a box before each row, and remembers it under the first ID of the row."""
        if missing := {"id", "date"} - set((self.rows(file) or [{}])[0]):
            self.say(file, 1, f"has no column {' and no column '.join(sorted(missing))}")
            return
        known, seen = {name for row in self.rows(file) for name in row["id"].split(" + ")}, set()
        for table in Page(self.read(page)).tables:
            for number, row in table[1:] if table[0][1][0] == "Order" else ():
                ids = re.findall(r"(?:^|<br>)\s*`([^`]+)`", row[1])             # a row may hold two kinds of screws
                if not ids or ids[0] not in known:
                    self.say(page, number, f"this row does not begin with an ID of {file}")
                elif ids[0] in seen:
                    self.say(page, number, f"{ids[0]} begins two rows")
                seen |= {*ids}
        if known - seen:
            self.say(page, 1, f"these stand only in {file}: {', '.join(sorted(known - seen))}")

    # --- the pages ---

    def rules(self, file: str, kind: str) -> None:
        page, folder = Page(self.read(file)), (self.root / file).parent
        for number, line in enumerate(self.read(file).split("\n"), 1):
            if "\ufffd" in line:
                self.say(file, number, "a letter is broken. This file has to be saved as UTF-8")
        checks = [headings(page), words(page), tables(page), pictures(page, folder)]
        checks += [beginning(page)] if kind in ("chapter", "list") else []
        checks += [ending(page)] if kind == "chapter" else []
        for number, text in (problem for check in checks for problem in check):
            self.say(file, number, text)
        if small := small_labels(page, folder):
            self.warnings.append(f"{file}: labels below {SMALLEST} pixels, if the drawing is {WIDTH} pixels wide: "
                                 + ", ".join(f"{name} {size:.1f}" for name, size in small.items()))
        chapter = next((name for name, entry in self.chapters.items() if entry["file"] == file), "")
        places = len(re.findall(r"(?m)^\*\*Download:\*\*", page.text()))
        if "workshop" in self.chapters.get(chapter, {}) and places != 1:
            self.say(file, 1, "needs one paragraph that begins with `**Download:**`. The website puts its download of "
                              "all workshop files in the place of it")
        if kind == "chapter":
            for number, name in page.steps():
                if f"{chapter}#{name}" in self.steps:
                    self.say(file, number, "two steps of this chapter have the same name")
                self.steps[f"{chapter}#{name}"] = number
            if silent := silent_steps(page):
                self.warnings.append(f"{file}: these steps do not say when they are right: {', '.join(silent)}")

    def overview(self, file: str, table: str) -> None:
        """What the website needs for the list of all robots, and for the ladder that it makes of the table."""
        page = Page(self.read(file))
        if not any(number < page.beginning() for number, _, _ in page.pictures()):
            self.say(file, 1, "needs a picture of the robot before the first section")
        for sign in (WHAT, STATUS, MAY):
            if sign not in page.text():
                self.say(file, 1, f"needs a paragraph that begins with {sign.strip('* ')}")
        start, stop = page.section(table.partition("#")[2]) or (1, 1)
        rows = next((x for x in page.tables if start <= x[0][0] < stop), None)
        red = [number for number, kind in page.boxes() if kind == "CAUTION"]
        if not rows:
            self.complain(table, f"there is no table under {table}")
        elif len(red) != 1 or red[0] > rows[0][0]:
            self.say(file, red[0] if red else 1, "needs one red box that says who should not do this. It stands above "
                                                 "the table of the stages, because the costs begin there")
        if not rows:
            return
        names, wanted = [plain(row[0]) for _, row in rows[1:]], [f"{x['number']}. {x['name']}" for x in self.stages]
        if self.stages and names != wanted:
            odd = {*names} ^ {*wanted} or "the order"
            self.say(file, rows[0][0], f"this table and {self.data['stages']['data']} do not agree: {odd}")
        for stage, (number, row) in zip(self.stages, rows[1:]):
            for said in (plain(m.group(1)) for m in re.finditer(rf"(?<!!)\[{WORDS}\]\(", " ".join(row[1:]))):
                if said not in stage["state"]:
                    self.say(file, number, f"the website shows `state` from {self.data['stages']['data']}. `{said}` is "
                                           "not in it, so this link would be lost")
        for number, line, _ in page.rows[start - 1:rows[0][0] - 1]:
            if line.strip() and not re.fullmatch(rf"\s*!\[{WORDS}\]\([^)]*\)\s*", line):
                self.say(file, number, "only a picture may stand between this heading and its table: the website puts "
                                       "its ladder in the place of both")

    # --- what has changed ---

    def changes(self, file: str) -> None:
        page = Page(self.read(file))
        found, days = entries(self.read(file)), []
        lines = {title: number for number, _, title in page.headings}
        starts, there = [n for n, level, _ in page.headings if level == 2], set()
        for number, line, _ in page.rows:
            if URGENTLY.match(line):
                entry = max((n for n in starts if n < number), default=0)
                if entry in there | {0, starts[-1]}:
                    self.say(file, number, "this line belongs to no entry, so nobody would be told. An entry begins "
                                           "with its day: `## 14 Mar 2027: what has changed`")
                there.add(entry)
        hidden = [n for n, line in enumerate(self.read(file).split("\n"), 1)
                  if URGENTLY.match(line) and not page.rows[n - 1][1].strip()]
        for number in hidden:                                                   # one may stand there as an example
            if number != hidden[0] or "Stop" in self.read(file).split("\n")[number - 1]:
                self.say(file, number, "this entry stands inside a comment, so nobody would be told")
        for title, text in found.items():
            try:
                days.append(datetime.strptime(title.split(": ")[0], "%d %b %Y"))
            except ValueError:
                self.say(file, lines[title], "an entry begins with its day: `## 14 Mar 2027: what has changed`")
            if title == [*found][-1]:
                continue                                                        # the day on which the list began
            for signs in (("Concerns",), ANSWERS, ("Why",)):
                if not any(f"**{sign}:**" in text for sign in signs):
                    self.say(file, lines[title], f"this entry does not say **{':** or **'.join(signs)}:**")
            if not re.search(rf"\*\*Urgent\?\*\* (?:{'|'.join(URGENT)})\b", text):
                self.say(file, lines[title], f"after **Urgent?** comes {', '.join(URGENT[:2])} or {URGENT[2]}")
            concerns = re.search(r"\*\*Concerns:\*\*(.*?)(?=\n\s*[-*] |\Z)", text, flags=re.S)
            if concerns and not any(f"`{name}`" in concerns.group(1) for name in self.data["blocks"]):
                self.say(file, lines[title], f"**Concerns:** names no block: {', '.join(self.data['blocks'])}")
        if not found or days != sorted(days, reverse=True):
            self.say(file, 1, "needs its entries in order, the newest on top, and below them the day on which it began")

    def compare(self, since: str, changes: str) -> str:
        """Does the page of changes name everything that has changed since then? Says what it was compared with."""
        def old(file: str) -> str:
            got = subprocess.run(["git", "-C", str(self.root), "show", f"{since}:{file}"], capture_output=True)
            return got.stdout.decode("utf-8", "replace")

        if not old(MANIFEST):
            return f"Compared with no older version: {since} has no {MANIFEST}."
        notes = [x for x in re.findall(r"<!--.*?-->", self.read(changes), flags=re.S) if x not in old(changes)]
        known, now = entries(old(changes)), entries(self.read(changes))
        for title in known.keys() - now.keys():
            self.say(changes, 1, f"the entry `{title}` is gone or has another heading. Who has built something may not "
                                 "have read it yet, and the website remembers by its heading who has")
        for title in known.keys() & now.keys():
            before, after = (next((i for i, word in enumerate(URGENT) if f"**Urgent?** {word}" in text), len(URGENT))
                             for text in (known[title], now[title]))
            if after < before:
                self.say(changes, 1, f"the entry `{title}` says `{URGENT[after]}` now. Who has read it already would "
                                     "not look again. Leave it as it was, and write a new one with today's date on top")
        said = "\n".join([title + text for title, text in now.items() if known.get(title) != text] + notes)

        def named(was: dict, now: dict, same) -> None:
            for name in sorted(was.keys() | now.keys()) if was else ():
                if not (name in was and name in now and same(was[name], now[name])):
                    if not re.search(rf"(?<![\w-]){re.escape(name)}(?![\w-])", said):
                        how = "is new" if name not in was else "is gone" if name not in now else "has changed"
                        self.say(changes, 1, f"{name} {how} since {since}. Add an entry that names it. If nothing "
                                             f"changes for a builder, add <!-- {name}: only a note was reworded -->")

        for chapter in self.chapters.values():
            for file in (f"{folder}/manifest.json" for folder in chapter.get("workshop", ())):
                if file in self.files:
                    named(*(json.loads(x or '{"parts": {}}')["parts"] for x in (old(file), self.read(file))), same_part)
            if "list" in chapter:
                both = (old(chapter["list"]), self.read(chapter["list"]))
                named(*({row["id"]: [row.get(k) for k in BOUGHT] for row in csv.DictReader(x.splitlines())}
                        for x in both), list.__eq__)
        for block in yaml.safe_load(old(MANIFEST))["blocks"].values():
            for chapter in (x for x in block["chapters"] if "file" in x):
                name = address(chapter)
                ticked = [f"{name}#{step}" for _, step in Page(old(chapter["file"])).steps()]
                for place in [name] if name not in self.chapters else [x for x in ticked if x not in self.steps]:
                    if place not in self.data.get("renamed", {}):
                        self.complain("renamed", f"{place} is gone, and readers of {since} have ticked it. Say here "
                                                 "what it is called now, or null")
        return f"Compared with {since}."

    # --- all of it ---

    def check(self, since: str = PUBLISHED) -> str:
        self.manifest()
        for file, kind in self.pages.items():
            self.rules(file, kind)
        files = {kind: file for file, kind in self.pages.items()}
        if "overview" in files and self.place(self.data["stages"].get("table")):
            self.overview(files["overview"], self.data["stages"]["table"])
        if "stages" in files:
            there = [anchor(title) for _, _, title in Page(self.read(files["stages"])).headings]
            for name in (f"{x['number']}. {x['name']}" for x in self.stages if x["likely"]):
                if anchor(name) not in there:
                    self.say(files["stages"], 1, f"needs a heading `{name}`: what its sum consists of")
        for name, goal in self.data.get("renamed", {}).items():
            if name in self.chapters:
                self.complain(f"{name}:", f"renamed: {name} is a chapter. Its address cannot lead to another one")
            if goal and goal not in self.chapters and goal not in self.steps:
                self.complain(name, f"{goal} is neither a chapter nor a step")
        if "changes" not in files:
            return ""
        self.changes(files["changes"])
        return self.compare(since, files["changes"])


def main(arguments: list[str] | None = None) -> int:
    sys.stdout.reconfigure(errors="replace")
    ask = argparse.ArgumentParser(description="Checks docs/site.yaml and the pages that the website takes.")
    ask.add_argument("--since", metavar="COMMIT", default=PUBLISHED, help=f"compare with this version, not {PUBLISHED}")
    site = Site()
    compared = site.check(ask.parse_args(arguments).since)
    for text in site.warnings:
        print("warning:", text)
    wrong = sorted({*site.wrong}, key=lambda text: (text.split(":")[0], int(text.split(":")[1])))
    for text in wrong:
        print(text)
    print(f"Site: {len(wrong) or 'nothing is'} wrong. Looked at {len(site.pages)} pages with {len(site.steps)} steps "
          f"to tick, and {len(site.stages)} stages. {compared}")
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.exit(main())
