# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""film.py: puts the frames of `pictures.py film` together to a film that can run in a circle.

    python docs/studio/film.py FOLDER OUT.mp4 [--first 1.0] [--last 2.0]        needs ffmpeg

One second of the animal, then the change, two seconds of the machine, and back in half the time.
"""
import argparse
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image

FRAMES_A_SECOND = 30
BOX = 0.42, 0.06, 0.76, 0.90                    # the same as Becoming.BOX in pictures.py
SOFT = 0.02                                     # how wide the frame's edge runs into the picture around it


def frames(folder):
    """The whole picture for every frame: what does not change comes from whole.png."""
    whole = np.asarray(Image.open(folder / "whole.png").convert("RGB"), float)
    high, wide = whole.shape[:2]
    for path in sorted(folder.glob("[0-9]*.png")):
        part = np.asarray(Image.open(path).convert("RGB"), float)
        top, left = round(BOX[1] * high), round(BOX[0] * wide)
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


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder", type=Path)
    p.add_argument("out")
    p.add_argument("--first", type=float, default=1.0)
    p.add_argument("--last", type=float, default=2.0)
    o = p.parse_args()
    pictures = list(frames(o.folder))
    high, wide = pictures[0].shape[:2]
    command = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{wide}x{high}",
               "-r", str(FRAMES_A_SECOND), "-i", "-", "-c:v", "libx264", "-crf", "17", "-preset", "veryslow",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", o.out]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as film:
        for n in order(len(pictures), o.first, o.last):
            film.stdin.write(pictures[n].tobytes())
    if film.returncode:
        raise SystemExit(f"ffmpeg ended with {film.returncode}")


if __name__ == "__main__":
    main()
