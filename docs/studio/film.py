# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""film.py: puts the frames of `pictures.py film` or `pictures.py moods` together to a film that can run in a circle.

    python docs/studio/film.py FOLDER OUT.mp4 [--first 1.0] [--last 2.0]        needs ffmpeg
    python docs/studio/film.py FOLDER OUT.mp4 --moods

The first one: a second of the animal, then the change, two seconds of the machine, and back in half the time. The moods
run as moods.py says.
"""
import argparse
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image

import moods

FRAMES_A_SECOND = 30
BOX = 0.42, 0.06, 0.76, 0.90                    # the same as Becoming.BOX in pictures.py ...
FACE = 0.22, 0.06, 0.76, 0.95                   # ... and Moods.BOX
SOFT = 0.02                                     # how wide the frame's edge runs into the picture around it


def frames(folder, box=BOX):
    """The whole picture for every frame: what does not change comes from whole.png."""
    whole = np.asarray(Image.open(folder / "whole.png").convert("RGB"), float)
    high, wide = whole.shape[:2]
    for path in sorted(folder.glob("[0-9]*.png")):
        part = np.asarray(Image.open(path).convert("RGB"), float)
        top, left = round(box[1] * high), round(box[0] * wide)
        h, w = part.shape[:2]
        edge = SOFT * wide
        y, x = np.arange(h)[:, None], np.arange(w)[None]
        near = np.minimum(np.minimum(x, w - 1 - x), np.minimum(y, h - 1 - y)) / edge
        share = np.clip(near, 0, 1)[..., None]
        picture = whole.copy()
        picture[top:top + h, left:left + w] += share * (part - picture[top:top + h, left:left + w])
        yield picture.round().clip(0, 255).astype(np.uint8)


def order(count, first, last):
    """Which frame is shown when."""
    there = list(range(count))
    return ([0] * round(first * FRAMES_A_SECOND) + there + [count - 1] * round(last * FRAMES_A_SECOND) + there[::-2])


def faces(folder):
    """The moods: every picture, and which one is shown when."""
    different, shown = moods.frames()
    pictures = list(frames(folder, FACE))
    if len(pictures) != len(different):
        raise SystemExit(f"{folder} holds {len(pictures)} frames, the moods need {len(different)}")
    return pictures, shown


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder", type=Path)
    p.add_argument("out")
    p.add_argument("--first", type=float, default=1.0)
    p.add_argument("--last", type=float, default=2.0)
    p.add_argument("--moods", action="store_true")
    o = p.parse_args()
    if o.moods:
        rate, (pictures, shown) = moods.RATE, faces(o.folder)
    else:
        rate, pictures = FRAMES_A_SECOND, list(frames(o.folder))
        shown = order(len(pictures), o.first, o.last)
    high, wide = pictures[0].shape[:2]
    command = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{wide}x{high}",
               "-r", str(rate), "-i", "-", "-c:v", "libx264", "-crf", "17", "-preset", "veryslow",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", o.out]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as film:
        for n in shown:
            film.stdin.write(pictures[n].tobytes())
    if film.returncode:
        raise SystemExit(f"ffmpeg ended with {film.returncode}")


if __name__ == "__main__":
    main()
