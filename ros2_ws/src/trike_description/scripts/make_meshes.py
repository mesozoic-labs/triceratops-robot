#!/usr/bin/env python3
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""make_meshes.py <simulation/meshes.json> <folder>: the robot's outlines as STL files, one for the left side and one
for the right. CMake calls this. The outlines are for the eye only, nothing is made from them."""

import json
import math
import struct
import sys
from pathlib import Path


def ball(rings=12, parts=24):
    """A ball with a radius of 1 m. The description stretches it to what it needs."""
    points = [(0.0, 0.0, 1.0)]
    for i in range(1, rings):
        z, r = math.cos(math.pi * i / rings), math.sin(math.pi * i / rings)
        points += [(r * math.cos(math.tau * j / parts), r * math.sin(math.tau * j / parts), z) for j in range(parts)]
    points.append((0.0, 0.0, -1.0))
    last, faces = len(points) - 1, []
    for j in range(parts):
        k = (j + 1) % parts
        faces.append((0, 1 + j, 1 + k))
        faces.append((last, last - parts + k, last - parts + j))
        for i in range(rings - 2):
            a, b = 1 + i * parts, 1 + (i + 1) * parts
            faces += [(a + j, b + j, b + k), (a + j, b + k, a + k)]
    return points, faces


def write_stl(path, points, faces):
    out = bytearray(b"made by make_meshes.py".ljust(80, b"\0") + struct.pack("<I", len(faces)))
    for face in faces:
        a, b, c = (points[i] for i in face)
        u, v = [q - p for p, q in zip(a, b)], [q - p for p, q in zip(a, c)]
        n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
        size = math.hypot(*n) or 1.0
        out += struct.pack("<12fH", *(x / size for x in n), *a, *b, *c, 0)
    path.write_bytes(out)


def main():
    source, folder = Path(sys.argv[1]), Path(sys.argv[2])
    folder.mkdir(parents=True, exist_ok=True)
    for name, mesh in json.loads(source.read_text(encoding="utf-8")).items():
        points, faces = mesh["points"], mesh["faces"]
        write_stl(folder / f"{name}.stl", points, faces)
        # In a mirror right-handed becomes left-handed. So each face is written the other way round.
        write_stl(folder / f"{name}_mirrored.stl", [(x, -y, z) for x, y, z in points], [f[::-1] for f in faces])
    write_stl(folder / "ball.stl", *ball())


if __name__ == "__main__":
    main()
