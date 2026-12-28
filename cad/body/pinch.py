# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Where head, jaw and tail can pinch a finger, and how hard. For the table in docs/expression.md.

    python -m cad.body.pinch            half a minute

It looks for places that open wide enough for a finger and close again while a joint moves. The push there is what the
joint's clutch lets through, divided by the lever between joint and place. Simple shapes of room.py, no skin, no
padding, nothing measured. For the outside of the head that is still the shape of the training model. Everything is slow
here: the mass of a fast head comes on top.
"""

from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from scipy.spatial import cKDTree

from cad.body import room

E = room.E
JOINTS, CLUTCH = E["joints"], E["ports"]["clutch"]
FINGER = {"from 3 years on": 8.6, "younger": 5.6}       # mm thick: test probes 18 and 19 of IEC 61032, sellers' data
CLOSED, OPENS, NEAR, SHORTEST = 8.0, 6.0, 25.0, 5.0     # mm: a pinch gets this narrow, was this much wider before,
#                                                         both sides this near, and no lever counts as shorter than this


def points(solid, step: float = 4.0) -> np.ndarray:
    return np.array(solid.refine_to_length(step).to_mesh().vert_properties[:, :3], float)


@lru_cache
def ribs() -> np.ndarray:
    """The front of the body's outline that the head passes."""
    return points(room.union(s for name, s in room.trunk().items() if "rib" in name or "seam" in name))


def lever(joint: str, before: np.ndarray, at: np.ndarray, along: np.ndarray) -> np.ndarray:
    """Millimeters between the joint's axis and a push along a line. before: the turns between trunk and joint."""
    axis = before[:3, :3] @ np.array(JOINTS[joint]["axis"], float)
    middle = before[:3, :3] @ np.array(JOINTS[joint]["at"], float) + before[:3, 3]
    return np.abs(np.einsum("ij,ij->i", np.cross(axis, at - middle), along))


def head_ways():
    """Every allowed position of the head on a grid: its move, and for each joint the turns that come before it."""
    for pitch in np.linspace(*JOINTS["neck_pitch"]["range_deg"], 8):
        for yaw in np.linspace(*JOINTS["neck_yaw"]["range_deg"], 7):
            for roll in np.linspace(*JOINTS["neck_roll"]["range_deg"], 5):
                if room.head_allowed(pitch, roll):
                    first = room.turn("neck_pitch", pitch)
                    yield room.head_move(pitch, yaw, roll), {
                        "neck_pitch": np.eye(4), "neck_yaw": first, "neck_roll": first @ room.turn("neck_yaw", yaw)}


def tail_ways():
    for yaw, pitch in room.tail_positions((9, 9)):
        yield room.tail_move(yaw, pitch), {"tail_yaw": np.eye(4), "tail_pitch": room.turn("tail_yaw", yaw)}


def closing(moving: np.ndarray, fixed: np.ndarray, ways) -> dict | None:
    """Least gap where something closes, and the push there in newtons: usual one, and the strongest at short levers."""
    tree, count = cKDTree(fixed), len(moving)
    least, widest, push = np.full(count, np.inf), np.zeros(count), np.zeros(count)
    for move, joints in ways:
        here = moving @ move[:3, :3].T + move[:3, 3]
        gap, partner = tree.query(here, distance_upper_bound=NEAR)          # infinite where nothing is that near
        widest = np.maximum(widest, gap)
        near = np.flatnonzero(np.isfinite(gap) & (gap <= least))
        least = np.minimum(least, gap)
        if not len(near):
            continue
        along = (here[near] - fixed[partner[near]]) / np.maximum(gap[near], 1e-6)[:, None]
        for joint, before in joints.items():
            arm = lever(joint, before, here[near], along)
            low, high = JOINTS[joint]["range_deg"]
            closes = arm * math.radians(high - low) > CLOSED                # else this joint cannot close the gap
            force = np.where(closes, 1000 * CLUTCH[joint] / np.maximum(arm, SHORTEST), 0.0)
            push[near] = np.maximum(push[near], force)
    pinched = (least < CLOSED) & (widest > least + OPENS) & (push > 0)
    if not pinched.any():
        return None
    return {"gap_mm": round(float(least[pinched].min()), 1), "usual_N": round(float(np.median(push[pinched]))),
            "most_N": round(float(push[pinched].max()))}


def jaw() -> dict:
    """A finger slides toward the hinge until the beaks touch it on both sides. There the lever is shortest."""
    half = math.sin(math.radians(JOINTS["jaw"]["range_deg"][1] / 2))
    out = {f"{at} mm from the hinge": {"opens_mm": round(2 * at * half, 1), "push_N": round(1000 * CLUTCH["jaw"] / at)}
           for at in (30, 150)}
    for who, thick in FINGER.items():
        at = thick / 2 / half
        out[f"finger of a child, {who}"] = {"reaches_mm": round(at), "push_N": round(1000 * CLUTCH["jaw"] / at)}
    return out


def record() -> dict:
    head, tail = points(room.head_outline()), points(room.shapes("tail")["tail"])
    foot = room.union(room.box(room.ROOM[name]["box"]) for name in ("tail_port", "tail_base", "tail_servo"))
    return {"skull and frill, front hips": closing(head, points(room.legs_near("fore")), head_ways()),
            "skull and frill, front of the body": closing(head, ribs(), head_ways()),
            "neck opening, neck": closing(points(room.head_shell()), points(room.neck(), 3.0), head_ways()),
            "tail, hind hips": closing(tail, points(room.legs_near("hind")), tail_ways()),
            "tail, its foot": closing(tail, points(foot, 3.0), tail_ways()), "jaw": jaw()}


if __name__ == "__main__":
    for place, found in record().items():
        print(place, found or "nothing closes")
