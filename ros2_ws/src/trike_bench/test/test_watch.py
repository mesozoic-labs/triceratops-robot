# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""A wire that leads around the contactor: no red button cuts the power any more, although everything clicks as always."""

import pytest
from world import World

from trike_bench import watch
from trike_bench.board import Board, Trouble

PROFILES = ["bench", "leg"]


def watched(profile, deeds, seconds, **real):
    """What `watch` says in this time. deeds: commands for the virtual board, by the second in which they come."""
    world, said = World(profile, calibrated=profile != "bench", start_by_hand=True, real=real), []
    deeds = dict(sorted(deeds.items()))

    def end():
        while deeds and world.now() >= min(deeds):
            answer = world.command(deeds.pop(min(deeds)))
            assert not answer, answer
        return world.now() >= seconds

    try:
        watch.hold(Board(world), said.append, profile, end)
    finally:
        world.close()
    return "\n".join(said)


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("deeds", [{0: "bypass on"}, {2: "start", 5: "bypass on", 7: "stop"}])
def test_watch_sees_power_behind_an_open_contactor(profile, deeds):
    text = watched(profile, deeds, 12)
    assert text.count("THE CONTACTOR SAYS THAT IT IS OPEN, BUT THE MOTORS HAVE POWER") == 1, text
    assert ("chapter 5 " if profile == "bench" else "chapter 12 ") in text


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("clamp", [0.0, 1.0])
def test_watch_is_silent_after_an_ordinary_stop(profile, clamp):
    """Also with a dead clamp, when the bus falls slowly."""
    text = watched(profile, {2: "start", 5: "stop", 9: "release", 10: "start"}, 14, clamp=clamp)
    assert text.count("contactor CLOSED") >= 4 and "BUT THE MOTORS HAVE POWER" not in text, text


@pytest.mark.parametrize("profile", PROFILES)
def test_no_program_starts_a_motor_then(profile):
    """START has closed the contactor, so all looks well. The board remembers that the bus had power before."""
    world = World(profile, calibrated=profile != "bench", start_by_hand=True)
    try:
        board = Board(world)
        board.begin()
        board.choose(profile)
        world.command("bypass on")
        board.run(3.0)
        world.command("start")
        assert board.run(3.0, board.ready if profile == "leg" else lambda: board.ready([0]))
        board.run(0.5)
        with pytest.raises(Trouble, match="THE POWER DID NOT GO WHEN THE CONTACTOR HAD TO BE OPEN"):
            board.arm()
    finally:
        world.close()
