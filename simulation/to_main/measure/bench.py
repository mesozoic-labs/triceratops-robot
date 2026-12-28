"""Roll panels of the guided walk and write one line per episode.

    python bench.py --tree WORK/repo --out WORK/results/trial --mass planned follow locomote wide

Episodes that are already in the output file are not rolled again, so an interrupted run goes on where it stopped.
Every line records the checksum of the model it was measured on. A file made with another model is refused.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import numpy as np

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--tree", type=Path, required=True, help="checkout of the main repository to measure")
parser.add_argument("--out", type=Path, required=True, help="folder for <panel>.jsonl")
parser.add_argument("--mass", default="as-is", help="mass case, see cases.py")
parser.add_argument("--shard", default="0/1", help="k/n: only every n-th seed, starting with the k-th")
parser.add_argument("--walk-kp", type=float, help="another stiffness of the drives while walking, N·m/rad: a study")
parser.add_argument("--limit", type=int, help="only the first N seeds of each panel")
parser.add_argument("--draw", type=int, default=0, help="another draw of the wrong joint zeros for the same episodes")
parser.add_argument(
    "--robot-repo", type=Path, default=Path(__file__).resolve().parents[3], help="clone of the robot's repository"
)
parser.add_argument("panels", nargs="+")

FOLLOW, WALK = "follow_direction", 2
#: BENCH_FIRST=2 cuts every panel to its first two episodes: enough to see that everything goes through, no more.
FIRST = int(os.environ.get("BENCH_FIRST", 1000))
#: panel name -> stage, seeds, options. The seeds are the ones ROBOT_PILOT.md publishes.
TWELVE, DOZENS = range(83000, 83012), range(80000, 80024)
PANELS: dict[str, tuple] = {
    "follow": (FOLLOW, range(3042, 3062), {}),
    "locomote": (WALK, range(3042, 3076), {}),
    "wide": (FOLLOW, range(80000, 80080), {}),
    "zero-0.25": (FOLLOW, DOZENS, {"zero": 0.25}),
    "zero-0.5": (FOLLOW, DOZENS, {"zero": 0.5}),
    "zero-1": (FOLLOW, DOZENS, {"zero": 1.0}),
    "normal": (FOLLOW, TWELVE, {}),
    "friction-0.25": (FOLLOW, TWELVE, {"env": {"randomize_friction": (0.25, 0.25)}}),
    "friction-0.4": (FOLLOW, TWELVE, {"env": {"randomize_friction": (0.4, 0.4)}}),
    "friction-1.2": (FOLLOW, TWELVE, {"env": {"randomize_friction": (1.2, 1.2)}}),
    "delay-30ms": (FOLLOW, TWELVE, {"env": {"actuation_delay_eval_s": 0.03}}),
    "delay-50ms": (FOLLOW, TWELVE, {"env": {"actuation_delay_eval_s": 0.05}}),
    "force-70": (FOLLOW, TWELVE, {"env": {"randomize_actuator_force_limit_scale": (0.7, 0.7)}}),
    "stiffness-60": (FOLLOW, TWELVE, {"env": {"randomize_actuator_kp_scale": (0.6, 0.6)}}),
    "payload-2kg": (FOLLOW, TWELVE, {"payload": 2.0}),
    "inertia-2.7": (FOLLOW, TWELVE, {"inertia": 2.7}),
    "bad-build": (FOLLOW, TWELVE, {"inertia": 2.7, "zero": 1.0, "env": {"randomize_friction": (1.2, 1.2)}}),
    "push-0.5": (
        FOLLOW,
        TWELVE,
        {"env": {"perturbation_capture_velocity_multiple": 0.5, "perturbation_interval": 5.0}},
    ),
    "push-1": (FOLLOW, TWELVE, {"env": {"perturbation_capture_velocity_multiple": 1.0, "perturbation_interval": 5.0}}),
    # The same, but the drives give no more torque than the robot's own controller allows at that speed.
    "push-1-by-speed": (
        FOLLOW,
        TWELVE,
        {"by_speed": True, "env": {"perturbation_capture_velocity_multiple": 1.0, "perturbation_interval": 5.0}},
    ),
    "board-control": (FOLLOW, TWELVE, {"board": (150.0, 2.0)}),
    "gestures": (FOLLOW, DOZENS, {"gesture": True}),
    "gestures-standing": ("stand", range(3042, 3054), {"gesture": True}),
    "top-speed": ("straight", range(84200, 84220), {"seconds": 20.0}),
}
for _bump in (5, 10, 20):
    PANELS[f"bumps-{_bump}mm"] = ("straight", range(85000, 85012), {"floor": ("bumps", _bump / 1000), "seconds": 12.0})
for _slope in (3, 6):
    PANELS[f"rolling-{_slope}deg"] = ("straight", range(85000, 85012), {"floor": ("rolling", _slope), "seconds": 12.0})
GROUPS = {
    "official": ["follow", "locomote"],
    "zeros": ["zero-0.25", "zero-0.5", "zero-1"],
    "conditions": [name for name, spec in PANELS.items() if spec[1] == TWELVE],
    "floors": [name for name in PANELS if name.startswith(("bumps", "rolling"))],
}
PANELS = {name: (stage, seeds[:FIRST], options) for name, (stage, seeds, options) in PANELS.items()}


def floor_config(kind: str, size: float):
    from environments.shared.terrain import TerrainConfig

    same = dict(extent=6.0, nrow=241, ncol=241, apron_radius=0.8, max_height=0.4, blend_width=0.5)
    if kind == "bumps":
        return TerrainConfig(
            **same,
            template="bumps",
            feature_height=size,
            feature_radius_min=0.16,
            feature_radius_max=0.30,
            feature_density=6.0,
            max_slope_degrees=30.0,
        )
    # Gently rolling: the steepest spot of the whole floor has the slope asked for.
    return TerrainConfig(
        **same,
        template="sloped",
        roughness_amplitude=0.4,
        wavelength_min=1.5,
        wavelength_max=4.0,
        max_slope_degrees=size,
        episode_variation=0.15,
    )


def with_heightfield(source: Path, config, folder: Path) -> Path:
    """The robot's own file, with a heightfield in place of the flat floor."""
    tree = ET.parse(source)
    root = tree.getroot()
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    size = f"{config.extent} {config.extent} {2 * config.max_height} {config.base_thickness}"
    ET.SubElement(asset, "hfield", name="behavior_terrain", nrow=str(config.nrow), ncol=str(config.ncol), size=size)
    floor = root.find("worldbody/geom[@name='floor']")
    floor.set("type", "hfield")
    floor.set("hfield", "behavior_terrain")
    floor.set("pos", f"0 0 {-config.max_height}")
    floor.attrib.pop("size", None)
    path = folder / "robot_on_floor.xml"
    tree.write(path)
    return path


def board_limits(robot_repo: Path) -> dict[str, dict[str, float]]:
    """Limits that the robot's own controller keeps, by drive, from the robot's definition and its firmware."""
    sys.path.append(str(robot_repo))
    from robot.definition import load

    from limits import constant

    definition = load()
    try:
        near = {"braking": constant(robot_repo, "kBraking")}  # rad/s²: near a soft limit only as fast as it can brake
    except LookupError as missing:  # a copy with the design alone
        print(f"braking near the soft limits is not checked: {missing}", file=sys.stderr)
        near = {}
    if rule := definition["control"].get("blocked_joint"):  # a joint that does not follow: the robot sits down
        near["blocked"] = rule
    return {
        joint["name"]: {
            "torque_limit": joint["torque_limit"],
            "speed_limit_rpm": definition["drives"][joint["drive"]]["speed_limit_rpm"],
            "soft_deg": joint["soft_deg"],
            **near,
        }
        for joint in definition["joints"]
    }


def make(panel: str, args, change=None, limits=None):
    """The bench for one panel and a function that rolls one seed on it. causes.py makes another robot of the one in the
    tree with change(env), and hands over what the controller allows the drives of that one."""
    from environments.shared.config import load_all_stages
    from environments.shared.model_id import ModelId
    from environments.shared.robot_hardware import current_hardware

    from environments.triceratops_horridus.robot import reference

    import cases
    import lean

    robot = ModelId("triceratops_horridus", "robot")
    stage_name, _, options = PANELS[panel]
    stages = load_all_stages(robot)
    stage = stages[WALK if stage_name in ("straight", "stand") else stage_name]
    overrides = dict(options.get("env", {}))
    command = stage["env_kwargs"]["command_config"]
    if stage_name == "straight":
        top = max(command.speed_range)
        overrides["command_config"] = replace(
            command, speed_range=(top, top), stop_probability=0.0, initial_heading_offset_max=0.0
        )
        overrides["max_episode_steps"] = round(options["seconds"] / 0.02)
    if stage_name == "stand":
        overrides["command_config"] = replace(command, stop_probability=1.0)

    def prepare(env):
        cases.fill(env, args.mass)
        if change is not None:
            change(env)
        cases.disturb(env, payload=options.get("payload", 0.0), inertia=options.get("inertia", 1.0))
        # A drive that leaves the sums to the board takes at most this stiffness: no extra for the walk. The number
        # belongs to a module, so every panel sets it: otherwise it would stay for the panels that follow.
        env.board = options.get("board")
        if options.get("by_speed"):
            top = [overrides["firmware"][env.model.actuator(i).name]["speed_limit_rpm"] for i in range(env.model.nu)]
            env.top_speed = np.array(top) * math.pi / 30
        sys.modules[type(env).__mro__[1].__module__].WALK_KP = env.board[0] if env.board else reference.WALK_KP

    overrides["firmware"] = limits or board_limits(args.robot_repo)
    floor = options.get("floor")
    if floor:
        config = floor_config(*floor)
        folder = tempfile.TemporaryDirectory(prefix="floor-", dir=args.out)
        path = with_heightfield(lean.LeanRobot.MODEL_PATH, config, Path(folder.name))
        bench = lean.FloorBench(stage, current_hardware(robot), path, config, prepare=prepare, **overrides)
        bench.folder = folder
    else:
        bench = lean.Bench(stage, current_hardware(robot), prepare=prepare, **overrides)

    def roll(seed: int) -> dict:
        extra = {}
        if options.get("zero"):
            limit = math.radians(options["zero"])
            extra["zero_error"] = np.random.default_rng([seed, 0x5A45524F + args.draw]).uniform(
                -limit, limit, bench.env.model.nu
            )
        if options.get("gesture"):
            extra["gesture"] = cases.Gesture(bench.env, seed, args.robot_repo)
        return bench.run(seed, **extra)

    return bench, roll


def model_ids(path: Path) -> tuple[str, str]:
    """Checksums of a model file: without its first line, which only names the source, and of the whole file."""
    data = path.read_bytes()
    first, _, rest = data.partition(b"\n")
    body = rest if first.lstrip().startswith(b"<!--") and first.rstrip().endswith(b"-->") else data
    return hashlib.sha256(body).hexdigest()[:16], hashlib.sha256(data).hexdigest()[:16]


def main() -> int:
    args = parser.parse_args()
    sys.path[:0] = [str(args.tree.resolve())]
    names = [name for item in args.panels for name in GROUPS.get(item, [item])]
    if unknown := [name for name in names if name not in PANELS]:
        parser.error(f"unknown panel {unknown}; known: {', '.join([*GROUPS, *PANELS])}")
    from environments.triceratops_horridus.robot.env import TriceratopsHorridusRobotEnv

    args.out.mkdir(parents=True, exist_ok=True)
    model, whole_file = model_ids(Path(TriceratopsHorridusRobotEnv.MODEL_PATH))
    guide = TriceratopsHorridusRobotEnv.GUIDE_IMPLEMENTATION
    if args.walk_kp:
        from environments.triceratops_horridus.robot import reference

        reference.WALK_KP = args.walk_kp  # make() hands it to the robot
        guide += f", walking stiffness {args.walk_kp:g}"
    k, n = (int(part) for part in args.shard.split("/"))
    for name in names:
        path = args.out / f"{name}.jsonl"
        done = {}
        if path.exists():
            for line in path.read_text().splitlines():
                record = json.loads(line)
                if record["model"] not in (model, whole_file) or (record["mass"], record["guide"]) != (
                    args.mass,
                    guide,
                ):
                    raise SystemExit(f"{path} was measured on another model, mass case or guide. Move it away first.")
                done[record["seed"]] = record
        seeds = [seed for seed in list(PANELS[name][1])[: args.limit][k::n] if seed not in done]
        if not seeds:
            continue
        bench, roll = make(name, args)
        for seed in seeds:
            started = time.time()
            record = {"panel": name, "mass": args.mass, "model": model, "guide": guide, **roll(seed)}
            record["seconds"] = round(time.time() - started, 1)
            with path.open("a") as file:
                file.write(json.dumps(record, allow_nan=True) + "\n")
        print(f"{time.strftime('%H:%M:%S')} {args.out.name}/{name}: {len(seeds)} episodes", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
