"""What the robot's own controller limits, what the training model allows, and how near the guided walk comes.

    python limits.py --tree WORK/repo --results WORK/results/ID/planned [--results more] [--json out.json]

Reads the robot's definition, the model of the tree and the finished panels. Prints three tables in Markdown: what each
limit means for the training, then angles and torques of every kind of joint. report.py uses the first as "limits".
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

from reach_guard import nearest

#: Panels in which nothing disturbs the robot: flat floor, no pushes, no wrong zeros.
CALM = ("follow", "locomote", "wide", "top-speed")
#: The names of the panels for people. report.py fills this in, so that both speak of the same thing.
CALLED: dict[str, str] = {}


def walk(folders: list[Path], panels: tuple[str, ...] | None = CALM) -> list[dict]:
    """The episodes of the walk on a flat floor without disturbances, or of the named panels, or of all."""
    return [
        json.loads(line)
        for folder in folders
        for path in sorted(folder.glob("*.jsonl"))
        if panels is None or path.stem in panels
        for line in path.read_text().splitlines()
    ]


NAMES = {"roll": "hip roll", "pitch": "hip pitch", "flexion": "knee"}


def called(joint: str) -> str:
    """ "flexion, hind" or "rl_flexion": hind knee."""
    if "," in joint:
        kind, end = joint.split(", ")
    else:
        leg, kind = joint.split("_")
        end = "front" if leg[0] == "f" else "hind"
    return f"{end} {NAMES[kind]}"


def where(episodes: list[dict], beyond) -> str:
    """The conditions in which a walk goes beyond a limit, by name. Empty if none does."""
    panels = sorted({e["panel"] for e in episodes if beyond(e)})
    if not panels:
        return ""
    walks = [bool(beyond(e)) for e in episodes if e["panel"] in panels]
    if len(panels) > 2:
        return f". That happens in {sum(walks)} walks with {len(panels)} different disturbances"
    names = " or ".join(f'"{CALLED.get(panel, panel)}"' for panel in panels)
    return f". Only with {names}, in {sum(walks)} of {len(walks)} walks"


def constant(robot_repo: Path, name: str) -> float:
    """A number that stands only in the firmware's source."""
    source = robot_repo / "firmware/core"
    if not source.is_dir():
        raise LookupError(f"{robot_repo} has no firmware/core, which holds {name}")
    found = {
        match[1]
        for path in sorted(source.rglob("*.[ch]pp"))
        for match in re.finditer(rf"constexpr float {name} = ([\d.]+)F;", path.read_text(encoding="utf-8"))
    }
    if len(found) != 1:
        raise SystemExit(f"the firmware should define {name} once, found {sorted(found)}")
    return float(found.pop())


def held_up(
    ends: np.ndarray,
    angle: np.ndarray,
    velocity: np.ndarray,
    force: np.ndarray,
    limit: np.ndarray,
    rule: dict[str, float],
    dt: float,
) -> np.ndarray:
    """How many seconds in a row each joint does not follow, at most: far from its target, no nearer, and pushed hard.

    The firmware's follows() in controller_drives.cpp, with `blocked_joint` of robot.yaml as the rule. There a torque
    that the board holds back counts as pushing hard too. In a walk that is only the torque limit itself, so it needs no
    line here. ends: the targets at the end of each control step. The rest: one row for each physics step. In rad, rad/s
    and N·m.
    """
    before = np.vstack([ends[:1], ends[:-1]])
    part = np.linspace(0, 1, len(angle) // len(ends) + 1)[1:, None]
    way = (before[:, None] + (ends - before)[:, None] * part).reshape(angle.shape) - angle
    stays = (np.abs(way) >= rule["angle"]) & (way * force > 0) & (np.abs(force) >= rule["torque"] * limit)
    stays &= np.sign(way) * velocity <= rule["angle"] / rule["time"]
    step = np.arange(1, len(way) + 1)[:, None]
    followed = np.maximum.accumulate(np.where(stays, 0, step), axis=0)
    return (step - followed).max(axis=0) * dt


def nearness(definition: dict, model: mujoco.MjModel, episodes: list[dict], robot_repo: Path) -> dict[str, str]:
    """How near these walks came to each limit, in words."""
    _, rows = table(definition, model, episodes)
    factor = constant(robot_repo, "kOverspeedFactor")
    speed = {j["name"]: definition["drives"][j["drive"]]["speed_limit_rpm"] for j in definition["joints"]}
    drives = [model.actuator(i).name for i in range(model.nu)]

    def to_stop(r):
        return min(r["walk_deg"][0] - r["stop_deg"][0], r["stop_deg"][1] - r["walk_deg"][1])

    def away(degrees):
        return f"{degrees:.1f}° away" if degrees >= 0 else f"**{-degrees:.1f}° beyond**"

    room, stop = min(rows, key=lambda r: r["room_to_soft_deg"]), min(rows, key=to_stop)
    brake = max(rows, key=lambda r: r["brake_use"])
    peak = max(rows, key=lambda r: r["walk_torque"] / r["torque_limit"])
    fast = max(rows, key=lambda r: r["walk_rpm"] / r["speed_limit_rpm"])
    used = max(rows, key=lambda r: r["board_use"])
    cuts = max(rows, key=lambda r: r["board_cuts"])
    hot = max(episodes, key=lambda e: e["hottest_load"])
    stuck = max(rows, key=lambda r: r["stuck_s"])
    patience = definition["control"].get("blocked_joint", {}).get("time", math.inf)
    off = sum(any(rpm > factor * speed[name] for name, rpm in zip(drives, e["peak_rpm"])) for e in episodes)
    return {
        "soft": f"{away(room['room_to_soft_deg'])}, {called(room['joint'])}",
        "brake": "not measured"
        if math.isnan(brake["brake_use"])
        else f"{100 * brake['brake_use']:.0f} % of that speed, {called(brake['joint'])}"
        + where(episodes, lambda e: max(e.get("brake_use", [0])) > 1),
        "stop": f"{away(to_stop(stop))}, {called(stop['joint'])}",
        "guard": f"{min(e['guard_mm'] for e in episodes):.0f} mm",
        "torque": f"{100 * peak['walk_torque'] / peak['torque_limit']:.0f} % of it, {called(peak['joint'])}",
        "slope": f"more than allowed for {100 * cuts['board_cuts']:.2g} % of the time in the worst walk, "
        f"{called(cuts['joint'])}" + where(episodes, lambda e: any(e["board_cuts"]))
        if cuts["board_cuts"]
        else f"{100 * used['board_use']:.0f} % of what is allowed, {called(used['joint'])}",
        "cut": f"{fast['walk_rpm']:.0f} rpm, {called(fast['joint'])}. Power off at {factor * fast['speed_limit_rpm']:g}"
        + (f". **It would have switched off in {off} of {len(episodes)} walks**" if off else ""),
        "long": f"{hot['hottest_load']:.2f} of it in the worst episode, {called(hot['hottest'])}",
        "stuck": "not measured"
        if math.isnan(stuck["stuck_s"])
        else f"{stuck['stuck_s']:.2f} s at most, {called(stuck['joint'])}"
        + where(episodes, lambda e: max(e.get("stuck_s", [0])) > patience)
        if stuck["stuck_s"]
        else "never",
    }


def verdicts(
    definition: dict, model: mujoco.MjModel, calm: list[dict], rough: list[dict], stage: dict, robot_repo: Path
) -> str:
    """One row for each limit of the robot's own controller: does the training allow more, does the walk need it?"""
    from environments.triceratops_horridus.robot.reference import WALK_KP

    control, gains = definition["control"], definition["control"]["gains"]
    _, rows = table(definition, model, calm)
    flat, worse = nearness(definition, model, calm, robot_repo), nearness(definition, model, calm + rough, robot_repo)
    guard = 1000 * definition["leg_clash_guard"]["min_distance"]
    closest = 1000 * nearest(model)[0]
    inside = min(
        min(r["model_target_deg"][0] - r["soft_deg"][0], r["soft_deg"][1] - r["model_target_deg"][1]) for r in rows
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    first = max(
        abs(float(data.qpos[model.jnt_qposadr[model.actuator_trnid[i, 0]]] - data.ctrl[i])) for i in range(model.nu)
    )
    kp, kd = float(model.actuator_gainprm[0, 0]), float(-model.actuator_biasprm[0, 2])
    softer = f"{constant(robot_repo, 'kBoardKdMax'):g}"
    delay = [1000 * x for x in stage["env_kwargs"]["actuation_delay_range_s"]]
    step = 1000 * float(model.opt.timestep) * stage["env_kwargs"].get("frame_skip", 20)
    volts, warm = definition["bus_voltage"], definition["temperature_c"]
    speeds = " or ".join(f"{r:g}" for r in sorted({r["speed_limit_rpm"] for r in rows}))
    unknown, nothing, second = "does not know it", "nothing", "second bundle, with measured motor data"
    same_stops = all(r["stop_deg"] == r["model_range_deg"] for r in rows)
    same_torque = all(r["torque_limit"] == r["model_torque"] for r in rows)
    blocked = []
    if rule := control.get("blocked_joint"):  # older definitions of the robot do not have it
        follows = nothing
        if "walks" in worse["stuck"]:
            follows = "after such a disturbance the robot sits down, and the model does not show that"
        if "walks" in flat["stuck"]:
            follows = "the controller stops this walk: change the walk, or the rule"
        blocked = [
            (
                f"Sits down when a joint stays {rule['angle']:g} rad from its target for {rule['time']:g} s and comes "
                f"no nearer, although its motor gives {100 * rule['torque']:g} % of its torque",
                unknown,
                flat["stuck"],
                worse["stuck"],
                follows,
            )
        ]
    lines = [
        (
            "Targets stay inside the soft limits of the joints",
            f"its targets end at least {inside:.1f}° inside them",
            flat["soft"],
            worse["soft"],
            nothing if inside >= 0 else "smaller reach",
        ),
        (
            "Close to them, a joint may only be as fast as it can still brake",
            unknown,
            flat["brake"],
            worse["brake"],
            "after a hard push the controller holds the joint back, and the model does not show that"
            if "Only with" in worse["brake"] or "That happens" in worse["brake"]
            else nothing,
        ),
        (
            "Past an end stop, the robot sits down",
            "the same stops" if same_stops else "OTHER stops",
            flat["stop"],
            worse["stop"],
            nothing if same_stops else "derive the model again",
        ),
        *blocked,
        (
            f"Front and hind lower leg stay {guard:g} mm apart",
            f"{unknown}, but its targets cannot bring them closer than {closest:.0f} mm",
            flat["guard"],
            worse["guard"],
            nothing if closest > guard else "a smaller reach",
        ),
        (
            "Greatest torque of each joint",
            "the same" if same_torque else "ANOTHER one",
            flat["torque"],
            worse["torque"],
            nothing if same_torque else "derive the model again",
        ),
        (
            f"Less torque above half the top speed of {speeds} rpm, none at that speed",
            f"{unknown}: full torque at any speed",
            flat["slope"],
            worse["slope"],
            second,
        ),
        (
            "Power off when a joint turns {:g} times as fast as that".format(constant(robot_repo, "kOverspeedFactor")),
            unknown,
            flat["cut"],
            worse["cut"],
            second,
        ),
        (
            "Torque that a drive can hold for long. Only a number of the design, the controller does not enforce it",
            unknown,
            flat["long"],
            worse["long"],
            "proposal: every evaluation reports it",
        ),
        (f"Sits down when a drive reaches {warm['limit']:g} °C", unknown, "not simulated", "not simulated", second),
        (
            f"Stiffness of {gains['walk']['kp']:g} N·m/rad and damping of {gains['walk']['kd']:g} at most",
            f"stands with {kp:g} and {kd:g}, walks with {WALK_KP:g} and {kd:g}",
            "the same",
            "the same",
            nothing,
        ),
        (
            f"Until the motor rig has proven the drives' motion mode: {gains['stand']['kp']:g} and {softer} at most, "
            "3 ms late",
            unknown,
            "",
            "tried on its own, last row of the conditions",
            "nothing if the mode is proven, otherwise train with it",
        ),
        (
            f"A torque every {1000 / control['loop_hz']:g} ms, "
            f"a new target every {1000 / control['host_hz']:g} ms at most",
            f"a new target every {step:g} ms, {delay[0]:g} to {delay[1]:g} ms late",
            "10 ms late",
            "up to 50 ms late",
            nothing,
        ),
        (
            "Starts only when the first targets are within {:g} rad of the joints".format(
                constant(robot_repo, "kFirstTarget")
            ),
            f"starts within {first:.2f} rad",
            "",
            "",
            nothing,
        ),
        (
            f"Sits down when the computer is silent for {control['host_timeout']:g} s, a drive fails "
            "or somebody presses stop",
            "none of it happens",
            "",
            "",
            nothing,
        ),
        (
            f"Runs on {volts['min']:g} to {volts['trip']:g} V. A lower voltage gives less speed",
            unknown,
            "not simulated",
            "not simulated",
            second,
        ),
    ]
    # Walks that an older version of these tools has simulated lack a number.
    lines = [(*row[:4], "unknown until these walks are repeated") if "not measured" in row else row for row in lines]
    head = [
        "The robot's controller",
        "The training model",
        "The walk on a flat floor",
        "With every disturbance above, the worst",
        "What follows",
    ]
    return "\n".join("| " + " | ".join(row) + " |" for row in [head, ["---"] * 5, *lines])


def groups(definition: dict) -> dict[str, list[str]]:
    """Joints with the same numbers, under a name for people."""
    out: dict[str, list[str]] = {}
    for joint in definition["joints"]:
        end = "front" if joint["leg"].startswith("f") else "hind"
        out.setdefault(f"{joint['kind']}, {end}", []).append(joint["name"])
    return out


def table(definition: dict, model: mujoco.MjModel, episodes: list[dict]) -> tuple[str, list[dict]]:
    joints = {j["name"]: j for j in definition["joints"]}
    drives = [model.actuator(i).name for i in range(model.nu)]
    rows = []
    for name, members in groups(definition).items():
        at = [drives.index(m) for m in members]
        first = joints[members[0]]
        joint = model.joint(members[0])
        actuator = drives.index(members[0])
        speed = definition["drives"][first["drive"]]["speed_limit_rpm"]
        low = min(min(e["angle_min"][i] for i in at) for e in episodes)
        high = max(max(e["angle_max"][i] for i in at) for e in episodes)
        rows.append(
            {
                "joint": name,
                "soft_deg": first["soft_deg"],
                "stop_deg": first["stop_deg"],
                "hard_deg": first["hard_deg"],
                "model_range_deg": [round(float(x), 2) for x in np.degrees(joint.range)],
                "model_target_deg": [round(float(x), 1) for x in np.degrees(model.actuator_ctrlrange[actuator])],
                "walk_deg": [round(low, 1), round(high, 1)],
                "room_to_soft_deg": round(min(low - first["soft_deg"][0], first["soft_deg"][1] - high), 1),
                "torque_limit": first["torque_limit"],
                "model_torque": float(model.actuator_forcerange[actuator, 1]),
                "walk_torque": round(max(max(e["peak_nm"][i] for i in at) for e in episodes), 1),
                "speed_limit_rpm": speed,
                "walk_rpm": round(max(max(e["peak_rpm"][i] for i in at) for e in episodes), 1),
                "board_use": round(max(max(e["board_use"][i] for i in at) for e in episodes), 3),
                "board_cuts": max(max(e["board_cuts"][i] for i in at) for e in episodes),
                "brake_use": max(
                    (max(e["brake_use"][i] for i in at) for e in episodes if "brake_use" in e), default=float("nan")
                ),
                "stuck_s": max(
                    (max(e["stuck_s"][i] for i in at) for e in episodes if "stuck_s" in e), default=float("nan")
                ),
            }
        )
    lines = [
        "| Joint | Robot's soft limits | Robot's stops | Model's range | Model's targets | The walk used | Room left |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]

    def span(pair):
        return f"{pair[0]:g}° to {pair[1]:g}°"

    for r in rows:
        lines.append(
            f"| {r['joint']} | {span(r['soft_deg'])} | {span(r['stop_deg'])} | {span(r['model_range_deg'])} | "
            f"{span(r['model_target_deg'])} | {span(r['walk_deg'])} | {r['room_to_soft_deg']:g}° |"
        )
    lines += [
        "",
        "| Joint | Torque limit, robot and model | The walk's peak | Speed limit, robot only | The walk's peak | "
        "Most of the allowed torque used | Time above it |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for r in rows:
        torque = (
            f"{r['torque_limit']:g} N·m"
            if r["torque_limit"] == r["model_torque"]
            else f"{r['torque_limit']:g} and {r['model_torque']:g} N·m"
        )
        cuts = "never" if r["board_cuts"] == 0 else f"{100 * r['board_cuts']:.2g} % in the worst episode"
        lines.append(
            f"| {r['joint']} | {torque} | {r['walk_torque']:g} N·m | {r['speed_limit_rpm']:g} rpm | "
            f"{r['walk_rpm']:g} rpm | {100 * r['board_use']:.0f} % | {cuts} |"
        )
    nearest = min(e["guard_mm"] for e in episodes)
    kp = max(float(k) for k in model.actuator_gainprm[:, 0])
    kd = max(float(-k) for k in model.actuator_biasprm[:, 2])
    gains, guard = definition["control"]["gains"], 1000 * definition["leg_clash_guard"]["min_distance"]
    lines += [
        "",
        f"Lower legs of one side: the robot refuses less than {guard:g} mm, the model does not know that rule. "
        f"The walk came no closer than {nearest:.0f} mm.",
        f"Stiffness: the robot takes up to {gains['walk']['kp']:g} N·m/rad with damping {gains['walk']['kd']:g}. "
        f"The model stands with {kp:g} and {kd:g}.",
        f"Episodes: {len(episodes)}.",
    ]
    return "\n".join(lines), rows


def everything(tree: Path, robot_repo: Path, folders: list[Path]) -> tuple[str, str, list[dict]]:
    """The table of verdicts, the two tables of joints, and their rows as data."""
    sys.path[:0] = [str(tree.resolve()), str(robot_repo.resolve())]
    from robot.definition import load
    from environments.shared.config import load_all_stages
    from environments.shared.model_id import ModelId
    from environments.triceratops_horridus.robot.env import TriceratopsHorridusRobotEnv

    model = mujoco.MjModel.from_xml_path(str(TriceratopsHorridusRobotEnv.MODEL_PATH))
    definition, episodes = load(), walk(folders)
    # "by-speed": there the drives already keep the controller's rule, so these walks say nothing about it.
    rough = [e for e in walk(folders, None) if e["panel"] not in CALM and not e["panel"].endswith("by-speed")]
    if not episodes:
        raise SystemExit(f"no finished walks in {', '.join(map(str, folders))}")
    text, rows = table(definition, model, episodes)
    stage = load_all_stages(ModelId("triceratops_horridus", "robot"))[2]
    return verdicts(definition, model, episodes, rough, stage, robot_repo), text, rows


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--results", type=Path, action="append", required=True, help="folder with <panel>.jsonl")
    parser.add_argument("--robot-repo", type=Path, default=Path(__file__).resolve().parents[3])
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    first, text, rows = everything(args.tree, args.robot_repo, args.results)
    print(first + "\n\n" + text)
    if args.json:
        args.json.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
