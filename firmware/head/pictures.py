# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Draws what the firmware does: the moods of the head as the simulated head lives them, with the painted eyes.

    cmake --workflow --preset host           builds the simulated head
    python3 -m firmware.head.pictures         writes moods.png, reactions.png and daylight.png into pictures/

It needs Pillow and numpy. The head around the eyes is a sketch and not its real skin. Angles and eyes are what the
firmware makes.
"""

from __future__ import annotations

import math
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from firmware.head.generate import load

HERE = Path(__file__).parent
SCALE = 2  # drawn larger, then made smaller: smooth edges
SKIN, SHADE, BONE, GROUND, INK = "#7c8a63", "#5f6b4a", "#e4dcc4", "#f4f3ee", "#26281f"
TILE = (300, 250)
# The display in daylight
WHITE = 300.0  # cd/m². Makers of such displays state 200 to 400
THROUGH = 0.9  # share that passes the lens (estimated)
BACK = 0.015  # share of the daylight that comes back from the dark display (estimated)
DAYLIGHT = {500: "in a bright room", 10000: "outside in the shade", 50000: "outside in the sun"}  # lux


def turn(points: list, middle: tuple, degrees: float) -> list:
    """Turns points on the picture, against the clock."""
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    x0, y0 = middle
    return [(x0 + (x - x0) * c + (y - y0) * s, y0 - (x - x0) * s + (y - y0) * c) for x, y in points]


def arc(x: float, y: float, r: float, start: float, end: float) -> list:
    return [(x + r * math.cos(math.radians(a)), y - r * math.sin(math.radians(a))) for a in np.linspace(start, end, 24)]


def eye(file: Path) -> Image.Image:
    """What one sees through the lens: the middle of the display, enlarged."""
    eyes = load()["head"]["eyes"]
    size, seen = eyes["size"], eyes["seen"] / 2 * eyes["dots_per_mm"]
    dots = np.frombuffer(file.read_bytes(), dtype=">u2").reshape(size, size).astype(int)
    window = slice(round(size / 2 - seen), round(size / 2 + seen))
    dots = dots[window, window]
    rgb = np.stack([(dots >> 11) * 255 // 31, ((dots >> 5) & 63) * 255 // 63, (dots & 31) * 255 // 31], -1)
    return Image.fromarray(rgb.astype("uint8"))


def lid_and_brow(picture: Image.Image, at: tuple, r: float, eye_file: Path, shut: float, brow: float, nose: int,
                 tilt: float) -> None:
    """One eye. nose: -1 if the nose is on the left of the picture. tilt: how far the head around it is turned."""
    size = int(2 * r)
    round_eye, mask = eye(eye_file).resize((size, size)), Image.new("L", (size, size), 0)
    draw = ImageDraw.Draw(mask)
    draw.ellipse((0, 0, size - 1, size - 1), fill=255)
    round_eye = round_eye.rotate(tilt, Image.BICUBIC)
    picture.paste(round_eye, (int(at[0] - r), int(at[1] - r)), mask)
    d = ImageDraw.Draw(picture)
    edge = math.sin(math.radians(64 - 124 * shut)) * r  # it runs over a ball, from 64 degrees above to 60 below
    half = math.sqrt(max(r * r - edge * edge, 0))
    start = math.degrees(math.atan2(edge, half))
    lid = arc(at[0], at[1], r + 1, start, 180 - start)
    d.polygon(turn(lid, at, tilt), fill=SHADE, outline=INK)
    bar = [(-1.15 * r, -1.35 * r), (1.15 * r, -1.35 * r), (1.0 * r, -1.75 * r), (-1.0 * r, -1.75 * r)]
    bar = [(at[0] + x, at[1] + y) for x, y in bar]
    bar = turn(bar, (at[0], at[1] - 1.55 * r), nose * brow)
    d.polygon(turn(bar, at, tilt), fill=BONE, outline=INK)


def from_the_side(picture: Image.Image, x: float, y: float, k: float, a: dict, file: Path) -> None:
    """Its left side: the nose is on the left. x, y: the neck's joint. k: size."""
    d, pitch = ImageDraw.Draw(picture), a["neck_pitch"]
    def put(points: list) -> list:
        return turn([(x + px * k, y + py * k) for px, py in points], (x, y), pitch)
    frill = [(10, -28), (42, -78), (66, -70), (72, -40), (60, -8), (30, 8)]
    skull = [(20, 6), (24, -30), (4, -44), (-34, -36), (-70, -16), (-98, 4), (-104, 24), (-92, 20), (-40, 16)]
    d.polygon(put(frill), fill=SHADE, outline=INK)
    hinge = put([(4, 12)])[0]
    jaw = [(10, 8), (-40, 15), (-90, 19), (-84, 30), (-40, 34), (0, 26)]
    d.polygon(turn(put(jaw), hinge, a["jaw"]), fill=SHADE, outline=INK)
    d.polygon(put(skull), fill=SKIN, outline=INK)
    d.polygon(put([(-6, -42), (-16, -40), (-58, -92)]), fill=BONE, outline=INK)
    d.polygon(put([(-74, -14), (-86, -5), (-96, -34)]), fill=BONE, outline=INK)
    at = put([(-18, -16)])[0]
    lid_and_brow(picture, at, 13 * k, file, a["left_shut"], a["left_brow"], -1, pitch)


def from_the_front(picture: Image.Image, x: float, y: float, k: float, a: dict, files: tuple[Path, Path]) -> None:
    """Its left eye is on the right. It looks to its left when it turns to the right of the picture."""
    d, roll, shift = ImageDraw.Draw(picture), a["neck_roll"], a["neck_yaw"] * 0.7
    def put(points: list, more: float = 0) -> list:
        moved = [(x + (px + more * shift) * k, y + (py + a["neck_pitch"] * 0.6) * k) for px, py in points]
        return turn(moved, (x, y), roll)
    d.polygon(put(arc(0, -14, 60, -15, 195)), fill=SHADE, outline=INK)
    drop = a["jaw"] * 0.9
    d.polygon(put([(-16, 30 + drop), (16, 30 + drop), (9, 48 + drop), (-9, 48 + drop)], 1), fill=SHADE, outline=INK)
    skull = [(-34, -34), (34, -34), (40, -8), (20, 30), (7, 46), (-7, 46), (-20, 30), (-40, -8)]
    d.polygon(put(skull, 0.6), fill=SKIN, outline=INK)
    for side in (-1, 1):
        d.polygon(put([(side * 14, -34), (side * 26, -34), (side * 40, -86)], 0.4), fill=BONE, outline=INK)
    d.polygon(put([(-6, 22), (6, 22), (0, 2)], 1), fill=BONE, outline=INK)
    left, right = put([(24, -8)], 0.7)[0], put([(-24, -8)], 0.7)[0]
    lid_and_brow(picture, left, 12 * k, files[0], a["left_shut"], a["left_brow"], -1, roll)
    lid_and_brow(picture, right, 12 * k, files[1], a["right_shut"], a["right_brow"], 1, roll)


def tile(row: dict, folder: Path, title: str) -> Image.Image:
    picture = Image.new("RGB", tuple(SCALE * v for v in TILE), GROUND)
    files = (folder / f"{row['number']}_left.rgb565", folder / f"{row['number']}_right.rgb565")
    from_the_side(picture, 118 * SCALE, 150 * SCALE, 1.0 * SCALE, row, files[0])
    from_the_front(picture, 240 * SCALE, 158 * SCALE, 0.78 * SCALE, row, files)
    picture = picture.resize(TILE, Image.LANCZOS)
    font = ImageFont.load_default(15)
    ImageDraw.Draw(picture).text((10, 6), title, fill=INK, font=font)
    return picture


def rows(folder: Path) -> list[dict]:
    joints = load()["joints"]
    out = []
    for line in (folder / "faces.txt").read_text().splitlines():
        number, what, time, *angles = line.split()
        row = {j["name"]: float(v) for j, v in zip(joints, angles)}
        for side, j in (("left", joints[4]), ("right", joints[5])):
            row[f"{side}_shut"] = min(max((row[j["name"]] - j["range"][0]) / (j["range"][1] - j["range"][0]), 0), 1)
        out.append({"number": number, "what": what, "time": float(time), **row})
    return out


def lit(row: dict, folder: Path, lux: float) -> dict:
    """The same face, its eyes as they look beside its skin in so much light. White paper stays white: one's own eyes
    get used to the light around."""
    number = f"{row['number']}_{lux}"
    for side in ("left", "right"):
        dots = np.frombuffer((folder / f"{row['number']}_{side}.rgb565").read_bytes(), dtype=">u2").astype(int)
        full = np.array([31, 63, 31])
        rgb = np.stack([dots >> 11, (dots >> 5) & 63, dots & 31], -1) / full
        seen = np.clip(WHITE * THROUGH * rgb ** 2.2 / (lux / math.pi) + BACK, 0, 1) ** (1 / 2.2)
        r, g, b = np.rint(seen * full).astype(int).T
        (folder / f"{number}_{side}.rgb565").write_bytes((r << 11 | g << 5 | b).astype(">u2").tobytes())
    return row | {"number": number}


def sheet(tiles: list[Image.Image], columns: int, file: Path) -> None:
    width, height = TILE
    out = Image.new("RGB", (columns * width, -(-len(tiles) // columns) * height), GROUND)
    for k, one in enumerate(tiles):
        out.paste(one, (k % columns * width, k // columns * height))
    file.parent.mkdir(exist_ok=True)
    out.quantize(128).save(file, optimize=True)
    print(file.relative_to(HERE.parents[1]))


def main() -> None:
    with tempfile.TemporaryDirectory() as name:
        folder = Path(name)
        subprocess.run([HERE / "build/host/tests/trike-head-tests", "--test-suite=faces", "--minimal"], check=True,
                       env={**os.environ, "HEAD_FACES": name})
        seen = rows(folder)
        moods = {}
        for row in seen:
            moods.setdefault(row["what"], []).append(row)
        chosen = [k for k in moods if k.isupper()]
        # Not while it blinks. And asleep only when it really sleeps: it dozes off slowly
        awake = [(max if k == "ASLEEP" else min)(moods[k], key=lambda row: row["left_shut"]) for k in chosen]
        sheet([tile(row, folder, row["what"]) for row in awake], 4, HERE / "pictures/moods.png")
        if os.environ.get("HEAD_ALL"):  # six moments of each mood, for whoever changes them
            sheet([tile(r, folder, f"{k} {r['time']:.1f} s") for k in chosen for r in moods[k]], 6,
                  Path(os.environ["HEAD_ALL"]))
        sheet([tile(r, folder, f"{k}, {r['time'] - moods[k][0]['time']:.1f} s") for k in ("touched", "noise")
               for r in moods[k]], 5, HERE / "pictures/reactions.png")
        faces = [row for row in awake if row["what"] in ("CALM", "CURIOUS", "WORRIED", "GRUMPY", "SURPRISED")]
        sheet([tile(lit(row, folder, lux), folder, f"{row['what'].lower()}, {where}") for lux, where in DAYLIGHT.items()
               for row in faces], 5, HERE / "pictures/daylight.png")


if __name__ == "__main__":
    main()
