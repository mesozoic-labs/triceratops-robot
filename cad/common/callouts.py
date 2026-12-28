# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Labels beside a picture, each with a line to the thing it names."""

from __future__ import annotations

import re
from collections.abc import Callable
from pathlib import Path

from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

INK, LINE, DOT = (25, 28, 33), (90, 98, 110), (200, 60, 40)


def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    # DejaVu Sans comes with matplotlib, so every computer draws the same letters.
    return ImageFont.truetype(font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans",
                                                                                weight="bold" if bold else "normal")),
                                                                                size)


def _wrap(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.FreeTypeFont, width: float) -> list[str]:
    lines: list[str] = []
    # A number stays with its unit, and "40 × 40" in one piece.
    text = re.sub(r"(?<=\d) (?=×|mm\b|kg\b)|(?<=×) (?=\d)|(?<=\bM\d) (?=×)", "\u00a0", text)
    for paragraph in text.split("\n"):
        line = ""
        for word in paragraph.split(" "):
            longer = f"{line} {word}".strip()
            if line and draw.textlength(longer, font=font) > width:
                lines.append(line)
                line = word
            else:
                line = longer
        lines.append(line)
    return lines


def _spread(wanted: list[float], heights: list[float], low: float, high: float, gap: float) -> list[float]:
    """Upper edges of boxes that sit as near as they can to where they are wanted, without touching each other."""
    tops = [w - h / 2 for w, h in zip(wanted, heights)]
    for _ in range(200):
        moved = False
        for i in range(len(tops) - 1):
            clash = tops[i] + heights[i] + gap - tops[i + 1]
            if clash > 0.5:
                tops[i] -= clash / 2
                tops[i + 1] += clash / 2
                moved = True
        for i, h in enumerate(heights):
            inside = min(max(tops[i], low), high - h)
            moved = moved or abs(inside - tops[i]) > 0.5
            tops[i] = inside
        if not moved:
            break
    return tops


def annotate(path: str | Path, pixel: Callable, notes: list[tuple], *, margin: int = 250, size: int = 21,
             title: str = "", colours: int = 255) -> None:
    """Adds a margin on both sides of the picture and writes the notes there.

    notes: (text, point in the assembly) or (text, point, "left" or "right"). A note goes to the nearer side by itself.
    colours: the picture is stored with so many colours, which keeps the file small.
    """
    picture = Image.open(path).convert("RGB")
    head = 46 if title else 0
    width, height = picture.width + 2 * margin, picture.height + head
    # lines and letters are drawn three times as large and then reduced, which smooths them
    fine = 3
    ink = Image.new("RGBA", (fine * width, fine * height), (255, 255, 255, 0))
    draw = ImageDraw.Draw(ink)
    font = _font(fine * size)
    sides: dict[str, list] = {"left": [], "right": []}
    for text, point, *side in notes:
        x, y = pixel(point)
        sides[side[0] if side else "left" if x < picture.width / 2 else "right"].append((fine * (y + head),
                                                                                         fine * (x + margin), text))
    for side, found in sides.items():
        found.sort()
        blocks = [_wrap(draw, text, font, fine * (margin - 26)) for _, _, text in found]
        line_height = fine * size * 1.28
        heights = [line_height * len(b) for b in blocks]
        tops = _spread([y for y, _, _ in found], heights, fine * (head + 6), fine * (height - 6), fine * 14)
        for (y, x, _), lines, top, high in zip(found, blocks, tops, heights):
            widest = max(draw.textlength(line, font=font) for line in lines)
            left = fine * 10 if side == "left" else fine * (width - margin + 16)
            elbow = left + widest + fine * 7 if side == "left" else left - fine * 7
            draw.line([(elbow, top + high / 2), (x, y)], fill=LINE, width=5)
            draw.ellipse([x - 13, y - 13, x + 13, y + 13], fill=DOT, outline="white", width=3)
            for n, line in enumerate(lines):
                draw.text((left, top + n * line_height), line, font=font, fill=INK)
    if title:
        draw.text((fine * 14, fine * 10), title, font=_font(fine * (size + 5), bold=True), fill=INK)
    page = Image.new("RGB", (width, height), "white")
    page.paste(picture, (margin, head))
    ink = ink.resize((width, height), Image.Resampling.LANCZOS)
    page.paste(ink, (0, 0), ink)
    page.quantize(colours, method=Image.Quantize.MAXCOVERAGE, dither=Image.Dither.NONE).save(path, optimize=True)
