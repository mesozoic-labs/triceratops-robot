"""How hard is a leg hit when the robot stumbles? It walks straight ahead over bars that lie across its path.

    python stumbles.py --tree WORK/trees/ID --old WORK/old --out WORK/results/ID/stumbles [variant…]

The names are those of causes.py: "new", "new, hard soles" and so on, and --mass is the filling of the reserve. Every
variant crosses four bars of 30 mm and, in another walk, four of 45 mm, both on the same few seeds.

The gears give here. In the training model a rotor sits stiffly on its joint, and in a stumble it hits the leg with all
of its inertia at once. Here every drive of a leg has a rotor of its own, and a spring between it and the joint. How
stiff a real gear is nobody has measured yet: 8,600 N·m/rad at the output of an X4 is an estimate, and an X6 counts
twice as much. --gear takes another number.

Every walk is one line in the file: the hardest pull at each of the twelve gears in N·m, the hardest push on each foot
in N, what else has touched the floor or a bar, and when the robot fell, if it did. The last line of a variant names the
mean over its walks and the hardest hit of them all. So few walks do not tell the hardest hit that a year brings.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

LEGS = ("fl", "fr", "rl", "rr")
DRIVES = [f"{leg}_{kind}" for leg in LEGS for kind in ("roll", "pitch", "flexion")]
WORDS = {"flexion": "knee", "pitch": "hip pitch", "roll": "hip roll"}
GEAR = 8600.0  # N·m/rad at the output of an X4, estimated
X6_FACTOR, X6_FROM = 2.0, 30.0  # an X6's gear against an X4's, estimated. A drive that may give more N·m is an X6
OUTPUT = 0.0004  # kg·m² that stays on the leg's side of the gear, estimated
LOSS, LINK = (
    0.05,
    0.01,
)  # damping of the gear as a share of the critical one, against a link of so many kg·m², estimated
FINE = 4  # physics steps in a millisecond: such gears swing too fast for one
BARS_AT = (0.62, 1.10, 1.75, 2.40)  # m, ahead of where the robot starts
BAR_DEPTH = 0.03  # m
SPEED, STEPS = 0.275, 700  # m/s, the top of main's range, and control steps: far enough for all four bars
TILTED = math.cos(math.radians(35))  # a trunk that leans more has fallen


def with_bars(tree: ET.ElementTree, height: float) -> list[str]:
    """Bars of this height (m) on the floor. Returns their names."""
    world, names = tree.getroot().find("worldbody"), [f"bar_{n}" for n in range(len(BARS_AT))]
    for name, x in zip(names, BARS_AT, strict=True):
        ET.SubElement(
            world,
            "geom",
            name=name,
            type="box",
            size=f"{BAR_DEPTH / 2} 1.5 {height / 2}",
            pos=f"{x} 0 {height / 2}",
            contype="1",
            conaffinity="62",
            friction="0.85 .012 .001",
        )
    return names


def with_rotors(tree: ET.ElementTree) -> None:
    """A rotor for each drive of the legs, tied to its joint. ``soften`` gives the rotor its inertia and the tie its
    stiffness, after everything else in the model has been changed."""
    root = tree.getroot()
    world, trunk = root.find("worldbody"), root.find("worldbody/body[@name='torso']")
    plain = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    at = [int(plain.joint(name).qposadr[0]) for name in DRIVES]
    for key in root.iter("key"):
        if key.get("qpos"):  # the rotors come last, and turn with their joints
            angles = key.get("qpos").split()
            key.set("qpos", " ".join([*angles, *(angles[i] for i in at)]))
    ties = root.find("tendon")
    if ties is None:
        ties = ET.Element("tendon")
        root.insert(list(root).index(world) + 1, ties)
    for name in DRIVES:
        body = ET.SubElement(trunk, "body", name=f"{name}_rotor_body")
        ET.SubElement(body, "inertial", pos="0 0 0", mass="1e-6", diaginertia="1e-9 1e-9 1e-9")
        ET.SubElement(body, "joint", name=f"{name}_rotor", type="hinge", axis="0 0 1", limited="false", armature="1")
        tie = ET.SubElement(ties, "fixed", name=f"{name}_gear", stiffness="1", damping="1", springlength="0")
        ET.SubElement(tie, "joint", joint=name, coef="1")
        ET.SubElement(tie, "joint", joint=f"{name}_rotor", coef="-1")
    for motor in root.find("actuator"):
        if motor.get("joint") in DRIVES:
            motor.set("joint", f"{motor.get('joint')}_rotor")


def soften(model: mujoco.MjModel, gear: float) -> None:
    """Inertia, friction and damping of every drive go over to its rotor, with a spring in between."""
    for name in DRIVES:
        joint, rotor = (int(model.joint(n).dofadr[0]) for n in (name, f"{name}_rotor"))
        for field, left in (("dof_armature", OUTPUT), ("dof_frictionloss", 0.0), ("dof_damping", 0.01)):
            values = getattr(model, field)
            values[rotor], values[joint] = values[joint], left
        stiff = gear * (X6_FACTOR if model.actuator(name).forcerange[1] > X6_FROM else 1.0)
        tie = model.tendon(f"{name}_gear").id
        model.tendon_stiffness[tie] = stiff
        model.tendon_damping[tie] = 2 * LOSS * math.sqrt(stiff * LINK)


def unwind(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Every rotor to where its joint is, so that no gear is under load at the start."""
    for name in DRIVES:
        joint, rotor = model.joint(name), model.joint(f"{name}_rotor")
        data.qpos[rotor.qposadr[0]] = data.qpos[joint.qposadr[0]]
        data.qvel[rotor.dofadr[0]] = data.qvel[joint.dofadr[0]]
    mujoco.mj_forward(model, data)


class Hits:
    """Steps the physics finely and keeps the hardest hit at every gear, at every foot, and at anything else."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, ground: list[str]):
        self.model, self.data = model, data
        self.ground = {model.geom(name).id for name in ground}
        self.ties = np.array([model.tendon(f"{name}_gear").id for name in DRIVES])
        self.feet = {model.body(f"{leg}_foot").id: k for k, leg in enumerate(LEGS)}
        self.start()

    def start(self) -> None:
        self.gear, self.foot, self.others, self.fell = np.zeros(len(DRIVES)), np.zeros(len(LEGS)), {}, None
        self.ms = 0

    def step(self) -> None:
        """One physics step."""
        model, data, ties = self.model, self.data, self.ties
        mujoco.mj_step(model, data)
        pull = (
            model.tendon_stiffness[ties] * data.ten_length[ties] + model.tendon_damping[ties] * data.ten_velocity[ties]
        )
        np.maximum(self.gear, np.abs(pull), out=self.gear)
        if not data.ncon:
            return
        pushes, force = {}, np.zeros(6)
        for c, (a, b) in enumerate(data.contact.geom.tolist()):
            if (a in self.ground) == (b in self.ground) or data.contact.efc_address[c] < 0:
                continue
            body = int(model.geom_bodyid[b if a in self.ground else a])
            mujoco.mj_contactForce(model, data, c, force)
            pushes[body] = pushes.get(body, 0) + data.contact.frame[c].reshape(3, 3).T @ force[:3]
        for body, push in pushes.items():
            most = float(np.linalg.norm(push))
            if body in self.feet:
                self.foot[self.feet[body]] = max(self.foot[self.feet[body]], most)
            else:
                name = self.model.body(body).name
                self.others[name] = max(self.others.get(name, 0.0), most)

    def millisecond(self, ctrl: np.ndarray) -> None:
        self.ms += 1
        if self.fell is not None:
            return
        self.data.ctrl[:] = ctrl
        self.model.opt.timestep /= FINE
        for _ in range(FINE):
            self.step()
        self.model.opt.timestep *= FINE
        x, y = self.data.qpos[4:6]
        if 1 - 2 * (x * x + y * y) < TILTED:
            self.fell = self.ms / 1000


def summary(walks: list[dict]) -> str:
    gear, foot = np.array([w["gear_nm"] for w in walks]), np.array([w["foot_n"] for w in walks])
    says = []
    for end, legs in (("hind", (2, 3)), ("front", (0, 1))):
        for k, kind in reversed(list(enumerate(("roll", "pitch", "flexion")))):
            hits = gear[:, [3 * leg + k for leg in legs]].max(axis=1)
            says.append(f"{end} {WORDS[kind]} {hits.mean():.0f} and {hits.max():.0f} N·m")
        hits = foot[:, legs].max(axis=1)
        says.append(f"{end} foot {hits.mean():.0f} and {hits.max():.0f} N")
    fell = sum(w["fell_s"] is not None for w in walks)
    return f"{len(walks)} walks, {fell} fall. Hardest hit, on average and of all: {', '.join(says)}"


def main() -> int:
    import causes
    from model_id import ASSET, asset_id

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--old", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--mass", default="full", help="how full the mass reserve is, see cases.py")
    parser.add_argument("--bars", default="30,45", help="heights in mm")
    parser.add_argument("--seeds", type=int, default=3)
    parser.add_argument("--gear", type=float, default=GEAR, help="N·m/rad at the output of an X4")
    parser.add_argument("variants", nargs="*", default=["new"])
    args = parser.parse_args()
    if len(args.variants) > 1:  # each in its own process: the guide's numbers are module globals
        import subprocess

        for name in args.variants:
            subprocess.run(
                [sys.executable, __file__, *sys.argv[1 : len(sys.argv) - len(args.variants)], name], check=True
            )
        return 0
    name = args.variants[0]
    which, change = causes.variant(name)
    if which != "new":
        raise SystemExit("stumbles.py lets only the new robot stumble")
    sys.path[:0] = [str(args.tree.resolve())]
    from environments.shared.config import load_all_stages
    from environments.shared.model_id import ModelId
    from environments.shared.robot_hardware import current_hardware

    import cases
    import lean

    robot = ModelId("triceratops_horridus", "robot")
    stage, model_id = load_all_stages(robot)["follow_direction"], asset_id(args.tree)
    straight = replace(
        stage["env_kwargs"]["command_config"],
        speed_range=(SPEED, SPEED),
        stop_probability=0.0,
        initial_heading_offset_max=0.0,
        straight_probability=1.0,
        turn_increment_max=0.0,
    )
    label = "" if args.gear == GEAR else f", gears of {args.gear:g}"
    path = args.out / f"{name}{label}{'' if args.mass == 'planned' else f' [{args.mass}]'}.jsonl"
    args.out.mkdir(parents=True, exist_ok=True)
    done = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    if any(w["model"] != model_id for w in done):
        raise SystemExit(f"{path} was measured on another model. Move it away first.")
    built: dict[str, float] = {}

    def prepare(env):
        if cases.has_reserve(env.model):
            cases.fill(env, args.mass)
        if change is not None:
            change(env, args)
        built.update(kg=float(env.model.body_mass.sum()), ahead_mm=round(causes.center(env.model), 2))
        soften(env.model, args.gear)
        cases.refresh(env.model)

    for bars in (int(mm) for mm in args.bars.split(",")):
        with tempfile.TemporaryDirectory() as folder:
            tree = ET.parse(args.tree / ASSET)
            ground = ["floor", *with_bars(tree, bars / 1000)]
            with_rotors(tree)
            file = Path(folder) / "robot.xml"
            tree.write(file)
            stumbling = type("StumblingRobot", (lean.LeanRobot,), {"MODEL_PATH": file})
            over = {"command_config": straight, "max_episode_steps": STEPS}
            bench = lean.Bench(stage, current_hardware(robot), prepare=prepare, robot=stumbling, **over)
        env, probe, hits = bench.env, bench.probe, Hits(bench.env.model, bench.env.data, ground)

        def many(ctrl, springs, probe=probe, env=env, hits=hits):
            if springs is not None:
                raise SystemExit("no gestures here")
            if probe.i == 0:
                probe.spawn_root = env.data.xpos[probe.torso].copy()
                probe.spawn_feet = env.data.site_xpos[probe.sites].copy()
            for row in ctrl:
                hits.millisecond(row)
            probe.ncon[probe.i : probe.i + len(ctrl)] = 0  # what main ends a walk for does not end this one
            probe.i += len(ctrl)

        probe.many = many
        for seed in range(85000, 85000 + args.seeds):
            if any(w["bars_mm"] == bars and w["seed"] == seed for w in done):
                continue
            env.zero_error = env.gesture = None
            env.reset(seed=seed)
            unwind(env.model, env.data)
            probe.start()
            hits.start()
            begin = env.data.qpos[:2].copy()
            for _ in range(STEPS):
                env.step(bench.bias.copy())
                if hits.fell is not None:
                    break
            walk = {
                "variant": name,
                "mass": args.mass,
                "model": model_id,
                **built,
                "bars_mm": bars,
                "seed": seed,
                "gear": args.gear,
                "fell_s": hits.fell,
                "travel": round(float(np.linalg.norm(env.data.qpos[:2] - begin)), 3),
                "gear_nm": hits.gear.round(2).tolist(),
                "foot_n": hits.foot.round(1).tolist(),
                "others_n": {k: round(v, 1) for k, v in hits.others.items()},
            }
            with path.open("a") as out:
                out.write(json.dumps(walk) + "\n")
            done.append(walk)
    print(f"done {path.stem}, {built.get('kg', done[0]['kg']):.2f} kg: {summary(done)}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
