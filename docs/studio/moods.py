# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""moods.py: what the robot's head does in the film of its moods: when, how far and how fast.

Angles in degrees, joints and signs as in robot/expression.yaml. The head never goes beyond the range of a joint or the
guard, and never moves faster than its servos can: test_studio.py compares every frame with that file.
"""
RATE = 24                                       # frames a second
NECK = "neck_pitch", "neck_yaw", "neck_roll", "jaw"
FACE = "left_lid", "right_lid", "left_brow", "right_brow", "look_left", "look_up", "pupil"
LATER = 0.08                                    # seconds that the neck begins after the eyes
SHUT = 122.0                                    # a lid that is shut


def mood(pitch, yaw, roll, jaw, lids, brows, look):
    """lids and brows: left, right. look: how far the eyes look to its left and up, and half the angle of the pupil."""
    return dict(zip(NECK + FACE, (pitch, yaw, roll, jaw, *lids, *brows, *look)))


# Name, seconds for the neck and for the face to get there, seconds it stays, and the mood
MOODS = [
    ("asleep", 1.3, 1.1, 1.2, mood(24, -8, -12, 0, (122, 122), (4, 4), (-20, -6, 21))),
    ("one eye", 0, 0.35, 0.6, mood(24, -8, -12, 0, (122, 62), (4, 16), (-26, 16, 23))),
    ("awake", 0.8, 0.45, 0.4, mood(2, -16, 0, 0, (24, 24), (8, 8), (-16, 4, 21))),
    ("curious", 0.5, 0.25, 1.0, mood(-6, -26, 20, 0, (2, 2), (-4, 22), (-8, 4, 28))),
    ("from the other side", 0.55, 0.3, 0.7, mood(-5, -24, -18, 0, (2, 2), (22, -4), (-8, 4, 28))),
    ("startled", 0.3, 0.15, 0.6, mood(-20, -12, 0, 12, (0, 0), (22, 22), (-16, -8, 13))),
    ("it is you", 0.7, 0.45, 0.8, mood(4, -28, 10, 5, (34, 34), (12, 12), (-8, 4, 28))),
]
BLINKS = [(2.62, 0.38), (4.35, 0.36), (8.25, 0.55)]             # when, and how long from open to open


def smooth(share):
    share = min(max(share, 0.0), 1.0)
    return share * share * (3 - 2 * share)


def at(time):
    """The mood at a time. The film runs in a circle: after the last mood it falls asleep again."""
    begin = MOODS[0][3]
    if time <= begin:
        return dict(MOODS[0][4])
    for n in range(1, len(MOODS) + 1):
        old, (_, neck, face, stay, new) = MOODS[n - 1][4], MOODS[n % len(MOODS)]
        way = max(neck + LATER, face)
        if n == len(MOODS) or time <= begin + way + stay:
            now = {}
            for joint in old:
                late, long = (LATER, neck) if joint in NECK else (0.0, face)
                share = smooth((time - begin - late) / long) if long else 1.0
                now[joint] = old[joint] + share * (new[joint] - old[joint])
            for start, long in BLINKS:
                share = 1 - abs(2 * (time - start) / long - 1)
                if share > 0:
                    for lid in ("left_lid", "right_lid"):
                        now[lid] += (SHUT - now[lid]) * smooth(share)
            return now
        begin += way + stay


def seconds():
    ways = [max(neck + LATER, face) for _, neck, face, _, _ in MOODS]
    return sum(ways) + sum(stay for _, _, _, stay, _ in MOODS)


def frames():
    """Every frame once, and which one is shown when: while the head keeps still, one picture is enough."""
    different, order = [], []
    for n in range(round(seconds() * RATE)):
        now = {joint: round(angle, 3) for joint, angle in at(n / RATE).items()}
        if now not in different:
            different.append(now)
        order.append(different.index(now))
    return different, order


if __name__ == "__main__":
    different, order = frames()
    print(f"{seconds():.1f} s, {len(order)} frames, {len(different)} different ones")
