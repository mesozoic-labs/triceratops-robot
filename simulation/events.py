# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""What the legs bear when the robot does not walk: standing, gestures, sitting down, a hard landing, a power failure.

    python -m simulation.events                     with the planned parts for the expression
    python -m simulation.events --mass reserve "new, trunk with today's electric parts, X4 at the front elbows"

The second line has everything on board and other parts. Such names come from to_main/measure/causes.py: "new" is the robot
as it is, and after a comma stands what differs.

One row for each event, and the hardest of all twelve drives, stops and four feet:

- Load: torque of a drive over the whole event, as a root mean square and as a share of what it can give for long
  (`torque_rms` in robot.yaml). The load of a walk is counted the same way, and heat grows with its square. For a pose
  of expression.yaml it is the load while the robot holds it.
- Drive, stop, foot: the most that they get for a moment. A stop is the rubber at the end of a joint's range, with the
  metal behind it.

The gears are stiff here. Walks and bars that the robot trips over are measured in to_main/measure/, with causes.py and
stumbles.py.
"""

from __future__ import annotations

import argparse
import sys
from copy import copy
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from simulation.poses import GESTURES, JOINTS, LEGS, NAMED, STAND, Player, duration, load_model, seconds, way
from simulation.view import MASSES

MEASURE = Path(__file__).with_name("to_main") / "measure"
SETTLE = 1.5                                        # seconds until the robot stands still
SAFE = 0.24                                         # m: a trunk that is lower while it should stand has fallen
WORDS = {"roll": "hip roll", "pitch": "hip pitch", "flexion": "knee"}


class Watch:
    """Steps the simulation and keeps what the twelve drives, their stops and the feet get. `lasting` is the torque that
    each drive can give for long."""

    def __init__(self, model: mj.MjModel, lasting: np.ndarray, up: float = 0.0):
        self.model, self.data, self.player = model, mj.MjData(model), Player(model)
        self.data.qpos[2] += up
        self.drives = [model.actuator(name).id for name in JOINTS]
        self.stops = {model.joint(name).id: i for i, name in enumerate(JOINTS)}
        self.lasting = lasting
        self.start()

    def start(self) -> None:
        self.ms, self.squares, self.drive, self.stop, self.foot = 0, np.zeros(12), np.zeros(12), np.zeros(12), np.zeros(4)

    def run(self, seconds: float) -> None:
        model, data = self.model, self.data
        for _ in range(round(seconds / model.opt.timestep)):
            self.player(model, data)
            mj.mj_step(model, data)
            pull = np.abs(data.actuator_force[self.drives])
            self.ms, self.squares, self.drive = self.ms + 1, self.squares + pull ** 2, np.maximum(self.drive, pull)
            for row in np.flatnonzero(data.efc_type == mj.mjtConstraint.mjCNSTR_LIMIT_JOINT):
                joint = self.stops.get(int(data.efc_id[row]))
                if joint is not None:
                    self.stop[joint] = max(self.stop[joint], abs(float(data.efc_force[row])))
            self.foot = np.maximum(self.foot, [data.sensor(f"{leg}_normal_load").data[0] for leg in LEGS])

    def cut(self) -> None:
        """The drives lose their power. Only the friction of their gears is left."""
        self.player.playing = self.player.asked = None
        self.model.actuator_gainprm[self.drives, 0] = 0
        self.model.actuator_biasprm[self.drives, 1:3] = 0

    def hardest(self) -> dict:
        def most(values: np.ndarray) -> tuple[float, str]:
            leg, kind = list(JOINTS)[int(values.argmax())].split("_")
            return float(values.max()), f"{'hind' if leg[0] == 'r' else 'front'} {WORDS[kind]}"
        loads = np.sqrt(self.squares / self.ms) / self.lasting
        return {"loads": loads, "load": most(loads), "drive": most(self.drive),
                "stop": most(self.stop), "foot": (float(self.foot.max()), "hind" if self.foot.argmax() > 1 else "front"),
                "height": float(self.data.qpos[2])}


def robot(kg: dict[str, float], name: str = "new") -> tuple[mj.MjModel, np.ndarray]:
    """A robot by its name in causes.py, with so much in the places of the mass reserve, and what its drives can give for
    long, in N·m."""
    if str(MEASURE) not in sys.path:
        sys.path.append(str(MEASURE))
    import causes

    model, lasting = load_model(**kg), {joint: row["torque_rms"] for joint, row in JOINTS.items()}
    if change := causes.variant(name)[1]:
        change(SimpleNamespace(model=model), SimpleNamespace(tree=None, old=None))
        mj.mj_setConst(model, mj.MjData(model))
    small, large = lasting["rl_flexion"], lasting["fl_flexion"]
    lasting |= dict.fromkeys(("rl_flexion", "rr_flexion"), large) if "X6 at the hind knees" in name else {}
    lasting |= dict.fromkeys(("fl_flexion", "fr_flexion"), small) if "X4 at the front elbows" in name else {}
    return model, np.array(list(lasting.values()))


def arrival(gesture: str) -> float:
    """Seconds from the first move until the robot has taken its pose."""
    steps = way(GESTURES[gesture][1])
    there = steps.index(NAMED[gesture])
    return sum(seconds(a, b) + b.hold for a, b in zip([STAND, *steps], steps[:there + 1])) - steps[there].hold


def measure(kg: dict[str, float], name: str = "new") -> dict[str, dict]:
    """Every event by name, and what the hardest drive, stop and foot get in it."""
    out = {}

    def note(event: str, watch: Watch, stands: bool = True) -> None:
        out[event] = watch.hardest()
        if stands and out[event]["height"] < SAFE:
            raise SystemExit(f"The robot has fallen: {event}")
        watch.start()
    model, lasting = robot(kg, name)

    def fresh(up: float = 0.0) -> Watch:
        watch = Watch(copy(model), lasting, up)
        watch.run(SETTLE)
        if not up:
            watch.start()
        return watch
    for gesture in GESTURES:
        watch = fresh()
        watch.player.play(gesture)
        watch.run(5 if gesture == "stand" else duration(gesture) + 0.5)
        if gesture == "sit":
            watch.run(2)
        note(gesture, watch, stands=gesture != "sit")
        if gesture in NAMED:
            watch = fresh()
            watch.player.play(gesture)
            watch.run(arrival(gesture) + 0.5)
            watch.start()
            watch.run(NAMED[gesture].hold - 0.5)
            out[gesture] |= {key: watch.hardest()[key] for key in ("load", "loads")}
        if gesture == "sit":
            watch.player.play("stand")
            watch.run(2.5)
            note("stand up", watch)
    for mm in (30, 60):
        note(f"let go {mm} mm above the floor", fresh(up=mm / 1000))
    for pose, words in (("stand", "power fails"), ("proud", "power fails while it stands tall")):
        watch = fresh()
        watch.player.play(pose)
        watch.run(1.2)
        watch.start()
        watch.cut()
        watch.run(2)
        note(words, watch, stands=False)
    return out


def table(events: dict[str, dict]) -> str:
    rows = [["Event", "Load", "Hardest drive", "Hardest stop", "Hardest foot"], ["---"] * 5]
    for name, row in events.items():
        stop = f"{row['stop'][0]:.0f} N·m, {row['stop'][1]}" if row["stop"][0] >= 0.5 else "none"
        rows.append([name.replace("_", " "), "{:.2f}, {}".format(*row["load"]), "{:.0f} N·m, {}".format(*row["drive"]), stop,
                     "{:.0f} N, {}".format(*row["foot"])])
    return "\n".join("| " + " | ".join(row) + " |" for row in rows)


def main() -> int:
    ask = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ask.add_argument("--mass", choices=MASSES, default="planned", help="how full the mass reserve is")
    ask.add_argument("name", nargs="?", default="new", help="another robot, see above")
    wanted = ask.parse_args()
    kg = MASSES[wanted.mass]()
    print(f"The robot weighs {robot(kg, wanted.name)[0].body_mass.sum():.1f} kg.\n\n{table(measure(kg, wanted.name))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
