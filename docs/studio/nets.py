# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""nets.py: nets of triangles, with nothing but numpy. Reads the animal and the files of export.py, and cuts a net
exactly along a line."""
import json
import os
import struct
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BUILD = HERE / "build"                                                  # what export.py writes; git ignores it
SKINS = Path(os.environ.get("MESOZOIC_SKINS", ROOT.parent / "mesozoic-skins"))


def skin(path):
    """A skin as MuJoCo reads it: points, corners in the picture, triangles, and which points follow each bone."""
    raw = Path(path).read_bytes()
    if raw[:7] == b"version":
        raise SystemExit(f"{path} is only a pointer. Run in {SKINS}: "
                         "git lfs pull --include 'triceratops_horridus/demo_skin/*'")
    points, corners, triangles, bones = struct.unpack_from("4i", raw, 0)
    at = 16

    def take(kind, count):
        nonlocal at
        values = np.frombuffer(raw, kind, count, at).copy()
        at += 4 * count
        return values

    p, uv = take(np.float32, 3 * points).reshape(-1, 3), take(np.float32, 2 * corners).reshape(-1, 2)
    f, follows = take(np.int32, 3 * triangles).reshape(-1, 3), {}
    for _ in range(bones):
        name = raw[at:at + 40].split(b"\0")[0].decode()
        at += 40
        take(np.float32, 7)                                             # where the bone lies
        count = int(take(np.int32, 1)[0])
        follows[name] = take(np.int32, count), take(np.float32, count)
    if at != len(raw):
        raise ValueError(f"{path}: {len(raw) - at} bytes are left over")
    return p, uv, f, follows


def animal(kind="triceratops_horridus"):
    """The life-size animal of mesozoic-skins: {part: (points in meters, corners, triangles, bones, picture)}."""
    folder = SKINS / kind / "demo_skin"
    if not folder.exists():
        raise SystemExit(f"There is no {folder}. Clone https://github.com/mesozoic-labs/mesozoic-skins beside this "
                         "repository, or say with MESOZOIC_SKINS where it is.")
    parts = json.loads((folder / "skin.json").read_text())["skins"]
    return {s["name"]: (*skin(folder / s["file"]), folder / s["texture"]) for s in parts}


def drawn(name):
    """What export.py wrote: each part as (name, points in mm, triangles, material, group, points in its own frame)."""
    path = BUILD / f"{name}.npz"
    if not path.exists():
        raise SystemExit(f"There is no {path}. First run, with the CAD programs' Python: "
                         f"python docs/studio/export.py {name}")
    data, index = np.load(path), json.loads(path.with_suffix(".json").read_text())
    return [(part["name"], data[f"p{n}"], data[f"t{n}"], part["material"], part["group"], data.get(f"l{n}"))
            for n, part in enumerate(index)]


def places(points):
    """How many different places there are, and the place of each point: at the seams of the picture many share one."""
    _, first, same = np.unique(np.round(points, 5), axis=0, return_index=True, return_inverse=True)
    return len(first), same.ravel()


def normals(points, triangles):
    """What stands straight up on the net, at each of its points."""
    a, b, c = (points[triangles[:, i]].astype(float) for i in range(3))
    up, (count, same) = np.cross(b - a, c - a), places(points)
    corners = same[triangles].ravel()
    out = np.stack([np.bincount(corners, weights=np.repeat(up[:, i], 3), minlength=count) for i in range(3)], -1)
    return (out / np.linalg.norm(out, axis=1, keepdims=True).clip(1e-20))[same]


def even(values, points, triangles, rounds):
    """The same values, smoothed over the net."""
    count, same = places(points)
    v = np.zeros(count)
    np.maximum.at(v, same, values)
    edges = same[np.concatenate([triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]])]
    edges = np.concatenate([edges, edges[:, ::-1]])
    around = np.bincount(edges[:, 0], minlength=count).clip(1)
    for _ in range(rounds):
        v = 0.5 * v + 0.5 * np.bincount(edges[:, 0], weights=v[edges[:, 1]], minlength=count) / around
    return v[same]


def cut(points, uv, triangles, value, limit):
    """What lies below the limit, cut exactly along the line where the value reaches it. uv: anything that belongs to
    the points, such as their corners in the picture. Returns points, uv, triangles and the line as pairs of points."""
    keep = value < limit
    inside = keep[triangles]
    more, more_uv, made, new, line = [], [], {}, [], []

    def between(a, b):
        key = min(a, b), max(a, b)
        if key not in made:
            share = (limit - value[a]) / (value[b] - value[a])
            made[key] = len(points) + len(more)
            more.append(points[a] + share * (points[b] - points[a]))
            more_uv.append(uv[a] + share * (uv[b] - uv[a]))
        return made[key]

    for f in triangles[inside.any(axis=1) & ~inside.all(axis=1)]:
        two = keep[f].sum() == 2                                        # two corners stay, or only one
        i = next(i for i in range(3) if keep[f[i]] != two)              # the corner that is alone on its side
        a, b, c = f[i], f[(i + 1) % 3], f[(i + 2) % 3]
        p, q = between(b, a), between(c, a)
        new += [(b, c, q), (b, q, p)] if two else [(a, p, q)]
        line.append((p, q))
    return (np.concatenate([points, np.array(more, np.float32).reshape(-1, 3)]),
            np.concatenate([uv, np.array(more_uv, np.float32).reshape(-1, uv.shape[1])]),
            np.concatenate([triangles[inside.all(axis=1)], np.array(new, np.int32).reshape(-1, 3)]),
            np.array(line, np.int32).reshape(-1, 2))


def rim(points, up, line, thickness):
    """The edge of a skin that has been cut: a ribbon from the line to the inside. up: normals() of the same points."""
    used, ends = np.unique(line, return_inverse=True)
    a, b = ends.reshape(-1, 2).T
    n = len(used)
    return (np.concatenate([points[used], points[used] - thickness * up[used]]),
            np.concatenate([np.stack([a, b, b + n], -1), np.stack([a, b + n, a + n], -1)]))


def fine(points, triangles, longest):
    """The same net with no edge longer than this. The new points lie on the old triangles."""
    points = np.asarray(points, float)
    while True:
        sides = np.linalg.norm(points[triangles[:, [1, 2, 0]]] - points[triangles], axis=2)
        long = sides.max(1) > longest
        if not long.any():
            return points, triangles
        t = triangles[long]
        i, r = sides[long].argmax(1), np.arange(len(t))
        a, b, c = t[r, i], t[r, (i + 1) % 3], t[r, (i + 2) % 3]
        middle = len(points) + r
        points = np.concatenate([points, (points[a] + points[b]) / 2])
        triangles = np.concatenate([triangles[~long], np.stack([a, middle, c], -1), np.stack([middle, b, c], -1)])
