# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Look at the robot, move its joints, and let it do something.

    python -m simulation.view                           a window. Type a name into the terminal and press Enter
    python -m simulation.view bow                       the same, and it starts with a bow
    python -m simulation.view --list                    every name
    python -m simulation.view --mass planned            with the planned parts for the expression. Or: reserve, for all
                                                        that head, front, back and tail may ever add
    python -m simulation.view --picture robot.png bow tilt      no window, one picture of each

In the window: turn with the left mouse button, move with the right one, zoom with the wheel. "Control" on the right
side has a slider for every joint. Space stops the time, Backspace starts again. To end it, close the window, or type
quit into the terminal.
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import threading
from pathlib import Path

import mujoco as mj
import numpy as np

from simulation.poses import GESTURES, Player, duration, load_model, planned, seconds, way, whole_reserve
from simulation.poses import STAND, Pose

MASSES = {"empty": dict, "planned": planned, "reserve": whole_reserve}


def leave() -> None:
    """Ends the program at once. An ordinary end would wait until somebody presses Enter in the terminal once more."""
    sys.stdout.flush()
    os._exit(0)


def ask(player: Player) -> None:
    """Reads names from the terminal while the window is open."""
    print("Type a name and press Enter:", ", ".join(GESTURES))
    print("To end it, close the window, or type quit.")
    while True:
        try:
            name = input("> ").strip().lower().replace(" ", "_")
            if name in ("quit", "exit", "q"):
                leave()
            elif name:
                player.play(name)
        except KeyError as e:
            print(e.args[0])
        except EOFError:
            return


def window(model: mj.MjModel, name: str | None) -> None:
    if sys.platform == "linux" and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise SystemExit("This computer has no screen for the window. --picture robot.png writes a picture instead.")
    import mujoco.viewer
    player = Player(model)
    if name:
        player.play(name)
    # The window's own loop never looks at Python's signals. So Ctrl+C ends the program without asking Python.
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    threading.Thread(target=ask, args=(player,), daemon=True).start()
    mj.set_mjcb_control(player)
    try:
        mujoco.viewer.launch(model, mj.MjData(model), show_left_ui=False)
    finally:
        mj.set_mjcb_control(None)
    leave()


def held(model: mj.MjModel, name: str) -> mj.MjData:
    """The robot in the first pose of a gesture."""
    data, player = mj.MjData(model), Player(model)
    if name == "sit":
        wait = duration(name) + 0.5
    else:
        steps = way(GESTURES[name][1])
        first = next((i for i, p in enumerate(steps) if p.hold > 0.3), 0)
        before: list[Pose] = [STAND, *steps]
        wait = sum(seconds(a, b) + (b.hold if i < first else 0.3)
                   for i, (a, b) in enumerate(zip(before, steps[:first + 1])))
    for _ in range(300):
        mj.mj_step(model, data)
    player.play(name)
    for _ in range(int(wait / model.opt.timestep)):
        player(model, data)
        mj.mj_step(model, data)
    return data


def picture(kg: dict[str, float], names: list[str], size: tuple[int, int] = (800, 560)) -> np.ndarray:
    """One picture of each name, side by side, two in a row. kg: what is in the places of the mass reserve."""
    camera = mj.MjvCamera()
    camera.lookat[:], camera.azimuth, camera.elevation, camera.distance = (0.08, 0, 0.25), 142, -12, 1.18
    tiles = []
    with mj.Renderer(load_model(), size[1], size[0]) as renderer:
        for name in names:
            renderer.update_scene(held(load_model(**kg), name), camera)
            tiles.append(renderer.render().copy())
    across = min(len(tiles), 2)
    tiles += [np.full_like(tiles[0], 255)] * (-len(tiles) % across)
    return np.vstack([np.hstack(tiles[i:i + across]) for i in range(0, len(tiles), across)])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("name", nargs="*", choices=[[], *GESTURES], help="a pose or gesture, see --list")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--mass", choices=MASSES, default="empty")
    parser.add_argument("--picture", type=Path, metavar="FILE")
    args = parser.parse_args()
    if args.list:
        print("\n".join(f"{name:14s} {text}" for name, (text, _) in GESTURES.items()))
        return
    kg = MASSES[args.mass]()
    model = load_model(**kg)
    print(f"The robot weighs {model.body_subtreemass[1]:.1f} kg in this simulation. Not counted yet: heavier electric "
          "parts, see simulation/CHANGES.md.")
    if args.picture:
        from PIL import Image
        Image.fromarray(picture(kg, args.name or ["stand"])).save(args.picture)
        print(f"wrote {args.picture}")
    else:
        window(model, args.name[0] if args.name else None)


if __name__ == "__main__":
    main()
