# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What both end-to-end tests ask of a board, on top of the small Computer in check_board.py."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from check_board import Computer, SerialPort, msg  # noqa: E402, F401


class Host(Computer):
    def wait(self, seconds: float) -> None:
        """By the board's own clock. On a busy computer the virtual board is slower than the clock on the wall."""
        self.run(0.05)
        begun = self.clock
        self.run(10.0 + 20.0 * seconds, lambda: (self.clock - begun) % (1 << 32) >= 1e6 * seconds)

    def request(self, action: msg.Action, argument: int = 0) -> msg.Result:
        return msg.Result(self.answer(msg.Request(action=action, argument=argument)).result)

    def select(self, profile: str, silence: int = 0) -> msg.Result:
        """"" chooses none, and so takes the permit back."""
        number = msg.PROFILES[profile][0] if profile else 0
        message = msg.SelectProfile(config_hash=msg.CONFIG_HASH, profile=number, silence=silence)
        return msg.Result(self.answer(message).result)

    @property
    def state(self) -> msg.State:
        return msg.State(self.status.state)

    def saw(self, event: msg.Event, value: float | None = None) -> bool:
        return any(n.event == event and value in (None, n.value) for n in self.all(msg.Notice))

    def ready(self) -> bool:
        s = self.status
        inputs = msg.Input(s.inputs)
        good = msg.SlotFlag.ONLINE | msg.SlotFlag.MODEL_MATCHES
        return (msg.Input.CONTACTOR_CLOSED in inputs and msg.Input.STOP_REQUESTED not in inputs
                and all(msg.SlotFlag(s.slots[i].flags) & good == good for i in range(s.slot_count)))

    def hold(self, kp: float = 100.0, kd: float = 2.0, targets: dict[int, float] | None = None):
        """From now on a stream of commands that keep every joint where it is now, except for the targets given.

        A leg that hangs rests on its roll stop, two degrees outside the range for commands. The board draws it in.
        """
        here = [self.status.slots[i].position for i in range(self.status.slot_count)]

        def command() -> msg.Command:
            c = msg.Command()
            for i, position in enumerate(here):
                c.slots[i] = msg.SlotCommand(position=(targets or {}).get(i, position), kp=kp, kd=kd,
                                             mode=msg.Mode.IMPEDANCE)
            return c

        self.stream = command
