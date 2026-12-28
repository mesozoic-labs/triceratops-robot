"""What the legs bear when the robot does not walk: standing, gestures, sitting down, a hard landing, a power failure.

    python -m simulation.events                                 with the planned parts for the expression
    python -m simulation.events --mass reserve --more 1.95      everything on board, and 1.95 kg more in the trunk

One row for each event, and the hardest of all twelve drives, stops and four feet:

- Load: torque of a drive over the whole event, as a root mean square and as a share of what it can give for long
  (`torque_rms` in robot.yaml). The load of a walk is counted the same way, and heat grows with its square.
- Drive, stop, foot: the most that they get for a moment. A stop is the rubber at the end of a joint's range, with the
  metal behind it.

The gears are stiff here. Walks and bars that the robot trips over are measured in to_main/measure/, with causes.py and
stumbles.py.
"""

from __future__ import annotations

import argparse
import sys
from copy import copy

import mujoco as mj
import numpy as np

from simulation.poses import GESTURES, JOINTS, LEGS, Player, duration, load_model
from simulation.view import MASSES

SETTLE = 1.5                                        # seconds until the robot stands still
SAFE = 0.24                                         # m: a trunk that is lower while it should stand has fallen
WORDS = {"roll": "hip roll", "pitch": "hip pitch", "flexion": "knee"}


class Watch:
    """Steps the simulation and keeps what the twelve drives, their stops and the feet get."""

    def __init__(self, model: mj.MjModel, up: float = 0.0):
        self.model, self.data, self.player = model, mj.MjData(model), Player(model)
        self.data.qpos[2] += up
        self.drives = [model.actuator(name).id for name in JOINTS]
        self.stops = {model.joint(name).id: i for i, name in enumerate(JOINTS)}
        self.lasting = np.array([joint["torque_rms"] for joint in JOINTS.values()])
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
        return {"load": most(np.sqrt(self.squares / self.ms) / self.lasting), "drive": most(self.drive),
                "stop": most(self.stop), "foot": (float(self.foot.max()), "hind" if self.foot.argmax() > 1 else "front"),
                "height": float(self.data.qpos[2])}


def robot(kg: dict[str, float], more: float = 0.0) -> mj.MjModel:
    """With so much in the places of the mass reserve, and so many kilograms more in the trunk."""
    model = load_model(**kg)
    torso = model.body("torso").id
    model.body_inertia[torso] *= 1 + more / model.body_mass[torso]
    model.body_mass[torso] += more
    mj.mj_setConst(model, mj.MjData(model))
    return model


def measure(kg: dict[str, float], more: float = 0.0) -> dict[str, dict]:
    """Every event by name, and what the hardest drive, stop and foot get in it."""
    out = {}

    def note(name: str, watch: Watch, stands: bool = True) -> None:
        out[name] = watch.hardest()
        if stands and out[name]["height"] < SAFE:
            raise SystemExit(f"The robot has fallen: {name}")
        watch.start()
    model = robot(kg, more)

    def fresh(up: float = 0.0) -> Watch:
        watch = Watch(copy(model), up)
        watch.run(SETTLE)
        if not up:
            watch.start()
        return watch
    for name in GESTURES:
        watch = fresh()
        watch.player.play(name)
        watch.run(5 if name == "stand" else duration(name) + 0.5)
        if name == "sit":
            watch.run(2)
        note(name, watch, stands=name != "sit")
        if name == "sit":
            watch.player.play("stand")
            watch.run(2.5)
            note("stand up", watch)
    for mm in (30, 60):
        note(f"let go {mm} mm above the floor", fresh(up=mm / 1000))
    for name, words in (("stand", "power fails"), ("proud", "power fails while it stands tall")):
        watch = fresh()
        watch.player.play(name)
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
    ask.add_argument("--more", type=float, default=0.0, metavar="KG", help="more weight in the trunk")
    wanted = ask.parse_args()
    kg = MASSES[wanted.mass]()
    print(f"The robot weighs {robot(kg, wanted.more).body_mass.sum():.1f} kg.\n\n{table(measure(kg, wanted.more))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
