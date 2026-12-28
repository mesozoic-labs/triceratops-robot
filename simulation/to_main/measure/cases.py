"""What is changed on the robot before a panel: how the mass reserve is filled, extra load, rotor inertia, gestures."""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

#: How full each place of the mass reserve is: nothing, what is planned for it, or the most the design allows.
PLACES = ("head", "front", "back", "tail")
MASS_CASES = {
    "empty": dict.fromkeys(PLACES, "empty"),
    "planned": dict.fromkeys(PLACES, "planned"),
    "full": dict.fromkeys(PLACES, "most"),
    "tail-and-back": {"head": "empty", "front": "empty", "back": "most", "tail": "most"},
    "head-only": {"head": "most", "front": "empty", "back": "empty", "tail": "empty"},
}


def refresh(model: mujoco.MjModel) -> None:
    """Derived constants after a change of mass or inertia, without touching the live state."""
    keep = {name: np.array(getattr(model.stat, name), dtype=float) for name in ("center", "extent", "meansize")}
    mujoco.mj_setConst(model, mujoco.MjData(model))
    model.stat.center[:] = keep["center"]
    model.stat.extent, model.stat.meansize = float(keep["extent"]), float(keep["meansize"])


def has_reserve(model: mujoco.MjModel) -> bool:
    """Whether this model of the robot has the four places."""
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "reserve_head") >= 0


def fill(env, case: str) -> None:
    """Set the four places of the mass reserve, if this robot has them. "as-is" leaves the training's model as it is."""
    if case == "as-is" or not has_reserve(env.model):
        return
    model, changed = env.model, False
    for place, kind in MASS_CASES[case].items():
        body, (planned, most) = model.body(f"reserve_{place}").id, model.numeric(f"reserve_{place}_kg").data
        mass = {"empty": 0.0, "planned": planned, "most": most}[kind]
        if mass != model.body_mass[body]:
            model.body_inertia[body] *= mass / model.body_mass[body]
            model.body_mass[body], changed = mass, True
    if changed:
        refresh(model)
    # Here the places are as full as the case says, in every episode.
    env._randomized_mass_ranges = lambda: {
        model.body(f"reserve_{place}").id: (1.0, 1.0) for place, kind in MASS_CASES[case].items() if kind != "empty"
    }


def disturb(env, *, payload: float, inertia: float) -> None:
    """A load that sits like the trunk's own mass, and heavier rotors in every leg drive of the kind that turns the
    hips: in all but the front knees, which have a larger one."""
    model = env.model
    if payload:
        torso = model.body("torso").id
        factor = (model.body_mass[torso] + payload) / model.body_mass[torso]
        model.body_mass[torso] *= factor
        model.body_inertia[torso] *= factor
    if inertia != 1.0:
        joints = [model.jnt_dofadr[model.actuator_trnid[i, 0]] for i in range(model.nu)]
        same = model.dof_armature[joints] == model.joint("fl_roll").armature[0]
        model.dof_armature[np.array(joints)[same]] *= inertia
    if payload or inertia != 1.0:
        refresh(model)


def expression(robot_repo: Path) -> dict:
    """The joints of head and tail, their ranges and fastest gestures, from a checkout of the robot's repository."""
    import yaml

    return yaml.safe_load((robot_repo / "robot" / "expression.yaml").read_text(encoding="utf-8"))


class Gesture:
    """Head and tail do their fastest planned gestures without a pause, all joints at once.

    Each joint goes from the middle to one side, back, to the other side and back, every leg of it as large and as quick
    as the "fastest" gesture in robot/expression.yaml. Where the range has no room for that, it goes to and fro between
    the ends. Each seed starts the joints at other moments.
    """

    def __init__(self, env, seed: int, robot_repo: Path):
        model = env.model
        joints = {n: j for n, j in expression(robot_repo)["joints"].items() if n.startswith(("neck", "tail"))}
        names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(model.njnt)]
        joints = {n: j for n, j in joints.items() if n in names}
        self.names = list(joints)
        self.address = np.array([model.joint(n).qposadr[0] for n in joints])
        self.model = model
        self.rest = model.qpos_spring[self.address].copy()
        steps = round(env.max_episode_steps * env.dt * 1000) + 1
        rng = np.random.default_rng([seed, 0x47455354])
        t = np.arange(steps) / 1000
        self.table = np.zeros((steps, len(joints)))
        for k, (name, joint) in enumerate(joints.items()):
            size, time = joint["fastest"]
            low, high = joint["range_deg"]
            ends = np.degrees(model.joint(name).range)
            low, high = max(low, ends[0] + 1), min(high, ends[1] - 1)  # the old model's stops are closer
            stops = [0.0, min(size, high), 0.0, -min(size, -low)] if size <= max(high, -low) else [low, high]
            leg = (t + rng.uniform(0, len(stops) * time)) / time
            a, u = np.floor(leg).astype(int) % len(stops), leg % 1.0
            start, end = np.array(stops)[a], np.array(stops)[(a + 1) % len(stops)]
            self.table[:, k] = np.radians(start + (end - start) * u**3 * (10 - 15 * u + 6 * u * u))
        # The robot starts still: the first half second blends the gestures in.
        self.table *= np.clip(t / 0.5, 0, 1)[:, None]

    def __call__(self, time_s: float) -> None:
        self.model.qpos_spring[self.address] = self.rest + self.table[round(time_s * 1000)]

    def block(self, time_s: float, steps: int) -> tuple[np.ndarray, np.ndarray]:
        """The same for several physics steps at once: addresses, and one row of angles per step."""
        first = round(time_s * 1000)
        return self.address, self.rest + self.table[first : first + steps]

    def stop(self) -> None:
        self.model.qpos_spring[self.address] = self.rest
