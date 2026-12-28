# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What the studio does without Blender: read and cut nets, put a film together. python -m pytest docs/studio"""
import json
import struct
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import moods  # noqa: E402
import nets  # noqa: E402


def ball(rings=24, around=48):
    """A closed ball of radius 1. Returns points, corners in the picture and triangles."""
    a, b = np.meshgrid(np.linspace(0, np.pi, rings + 1), np.linspace(0, 2 * np.pi, around + 1), indexing="ij")
    points = np.stack([np.sin(a) * np.cos(b), np.sin(a) * np.sin(b), np.cos(a)], -1).reshape(-1, 3).astype(np.float32)
    uv = np.stack([b / (2 * np.pi), a / np.pi], -1).reshape(-1, 2).astype(np.float32)
    n = np.arange(len(points)).reshape(rings + 1, around + 1)
    p, q, r, s = (x.ravel() for x in (n[:-1, :-1], n[1:, :-1], n[1:, 1:], n[:-1, 1:]))
    triangles = np.concatenate([np.stack([p, q, r], -1), np.stack([p, r, s], -1)]).astype(np.int32)
    return points, uv, triangles


def faces(points, triangles):
    a, b, c = (points[triangles[:, i]] for i in range(3))
    return np.cross(b - a, c - a) / 2


def test_two_halves_make_a_whole():
    points, uv, triangles = ball()
    value = points[:, 0] + 0.3 * points[:, 2]
    whole = faces(points, triangles)
    for limit in (-0.77, 0.0123, 0.5):
        low, high = nets.cut(points, uv, triangles, value, limit), nets.cut(points, uv, triangles, -value, -limit)
        area = [np.linalg.norm(faces(p, t), axis=1).sum() for p, _, t, _ in (low, high)]
        assert sum(area) == pytest.approx(np.linalg.norm(whole, axis=1).sum(), rel=1e-5) and min(area) > 0.1
        # no triangle turned over: both halves together still look outward everywhere, as the ball did
        assert np.allclose(sum(faces(p, t).sum(0) for p, _, t, _ in (low, high)), whole.sum(0), atol=1e-4)
        for p, _, t, _ in (low, high):
            middle = p[t].mean(1)
            size = np.linalg.norm(faces(p, t), axis=1) > 1e-7
            assert ((faces(p, t) * middle).sum(1)[size] > 0).all()


def test_the_cut_runs_exactly_along_the_line():
    points, uv, triangles = ball()
    value = points[:, 0].astype(float)
    p, corners, t, line = nets.cut(points, uv, triangles, value, 0.2)
    used = np.unique(t)
    assert p[used, 0].max() == pytest.approx(0.2, abs=1e-6) and len(corners) == len(p)
    new = p[len(points):]
    assert len(new) and np.allclose(new[:, 0], 0.2, atol=1e-6)
    # the line is a circle, and the ribbon along it goes straight to the middle of the ball
    long = np.linalg.norm(p[line[:, 0]] - p[line[:, 1]], axis=1).sum()
    assert long == pytest.approx(2 * np.pi * np.sqrt(1 - 0.2 ** 2), rel=0.01)
    ring, wall = nets.rim(p, nets.normals(p, t), line, 0.1)
    n = len(ring) // 2
    assert np.allclose(np.linalg.norm(ring[:n] - ring[n:], axis=1), 0.1) and len(wall) == 2 * len(line)
    everything, nothing = nets.cut(points, uv, triangles, value, 2.0), nets.cut(points, uv, triangles, value, -2.0)
    assert len(everything[2]) == len(triangles) and not len(nothing[2])


def test_even_smooths_across_the_seam():
    points, _, triangles = ball()
    assert np.allclose(nets.even(np.full(len(points), 0.4), points, triangles, 5), 0.4)
    step = (points[:, 2] > 0).astype(float)
    smooth = nets.even(step, points, triangles, 10)
    assert smooth.min() >= 0 and smooth.max() <= 1 and np.abs(smooth - step).max() > 0.2
    first = points.round(5).tolist()
    seam = [i for i, p in enumerate(first) if first.index(p) != i]              # the same place, twice in the net
    assert seam and all(smooth[i] == smooth[first.index(first[i])] for i in seam)


def test_normals_and_a_finer_net():
    points, _, triangles = ball()
    up = nets.normals(points, triangles)
    assert ((up * points).sum(1) > 0.99).all()                              # outward, also at the seam and at the poles
    p, t = nets.fine(points, triangles, 0.05)
    size = np.linalg.norm(p[t[:, [1, 2, 0]]] - p[t], axis=2)
    assert size.max() <= 0.05 and len(t) > len(triangles)
    assert np.linalg.norm(faces(p, t), axis=1).sum() == pytest.approx(
        np.linalg.norm(faces(points, triangles), axis=1).sum(), rel=1e-6)


def test_reads_an_animal(tmp_path, monkeypatch):
    points, uv, triangles = ball(4, 6)
    ids, weight = np.arange(5, dtype=np.int32), np.linspace(0, 1, 5, dtype=np.float32)
    raw = struct.pack("4i", len(points), len(uv), len(triangles), 1)
    raw += points.tobytes() + uv.tobytes() + triangles.tobytes()
    raw += b"left_toes".ljust(40, b"\0") + np.zeros(7, np.float32).tobytes()
    raw += struct.pack("i", 5) + ids.tobytes() + weight.tobytes()
    folder = tmp_path / "triceratops_horridus/demo_skin"
    folder.mkdir(parents=True)
    (folder / "body.skn").write_bytes(raw)
    index = {"skins": [{"name": "body", "file": "body.skn", "texture": "hide.png"}]}
    (folder / "skin.json").write_text(json.dumps(index))
    monkeypatch.setattr(nets, "SKINS", tmp_path)
    p, c, t, bones, picture = nets.animal()["body"]
    assert np.array_equal(p, points) and np.array_equal(c, uv) and np.array_equal(t, triangles)
    assert np.array_equal(bones["left_toes"][0], ids) and np.array_equal(bones["left_toes"][1], weight)
    assert picture == folder / "hide.png"
    (folder / "body.skn").write_bytes(b"version https://git-lfs.github.com/spec/v1\n")
    with pytest.raises(SystemExit, match="git lfs pull"):
        nets.animal()
    monkeypatch.setattr(nets, "SKINS", tmp_path / "nowhere")
    with pytest.raises(SystemExit, match="mesozoic-skins"):
        nets.animal()


def test_a_film_runs_in_a_circle(tmp_path):
    image = pytest.importorskip("PIL.Image")
    import film

    image.new("RGB", (200, 100), (10, 20, 30)).save(tmp_path / "whole.png")
    left, top, right, bottom = film.BOX
    for n in range(4):                                                      # as large as Blender crops them
        size = round(right * 200) - round(left * 200), round(bottom * 100) - round(top * 100)
        image.new("RGB", size, (10 + 50 * n, 20, 30)).save(tmp_path / f"{n:03d}.png")
    pictures = list(film.frames(tmp_path))
    assert [p.shape for p in pictures] == [(100, 200, 3)] * 4
    middle = round((top + bottom) * 50), round((left + right) * 100)
    assert [int(p[middle][0]) for p in pictures] == [10, 60, 110, 160]
    assert all((p[0, 0] == (10, 20, 30)).all() and (p[-1, -1] == (10, 20, 30)).all() for p in pictures)
    shown = film.order(4, 1.0, 2.0)
    assert shown[:30] == [0] * 30 and shown.count(3) >= 60 and shown[-1] <= 1
    assert all(abs(a - b) <= 2 for a, b in zip(shown, shown[1:] + shown[:1]))           # nothing jumps


def test_the_film_of_moods_shows_nothing_that_the_head_cannot_do():
    yaml = pytest.importorskip("yaml")
    plan = yaml.safe_load((Path(__file__).resolve().parents[2] / "robot/expression.yaml").read_text())
    joints, guard = plan["joints"], plan["guard"]
    beside = guard["with_half_the_turn"]
    different, order = moods.frames()
    for now in different:
        for joint in moods.NECK + moods.FACE[:4]:
            low, high = joints[joint]["range_deg"]
            assert low <= now[joint] <= high, (joint, now)
        down, up = max(now["neck_pitch"], 0), max(-now["neck_pitch"], 0)
        tilt, turn = abs(now["neck_roll"]), abs(now["neck_yaw"]) / 2
        assert down + now["jaw"] <= guard["nose_down_plus_jaw"], now
        assert 2 * up + tilt <= guard["twice_nose_up_plus_tilt"], now
        assert down + now["jaw"] + turn <= beside["nose_down_plus_jaw"] + 1e-6, now
        assert up + tilt + turn <= beside["nose_up_plus_tilt"], now
    film = [different[k] for k in order]
    for before, now in zip(film, film[1:] + film[:1]):                  # the last frame leads to the first one
        for joint in moods.NECK + moods.FACE[:4]:
            assert abs(now[joint] - before[joint]) * moods.RATE <= joints[joint]["speed"], (joint, now)
    assert sorted(set(order)) == list(range(len(different))) and len(order) == round(moods.seconds() * moods.RATE)
