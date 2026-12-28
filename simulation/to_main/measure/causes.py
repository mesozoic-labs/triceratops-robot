"""Which number makes the hind knees hot, and what would cool them? A few episodes for each variant of the new robot.

    python causes.py --tree WORK/trees/ID --old WORK/old --out WORK/results/ID/causes [variant…]

Every variant changes one thing in memory. The panel is small on purpose: the first 8 Follow episodes and the first 8
cruises of Locomote. ``report.py`` puts the results side by side. No name holds a weight of today's robot, so that they
stay true when the design changes.

Besides the names of --list you can make your own: "new" and any of these, with commas between them. N is any number.

    center of mass N mm back | center of mass N mm forward     things in the trunk move, for example the battery
    center of mass N mm ahead                                  of the middle between the hips, whatever else changes
    walking stiffness N                                        of the drives, in N·m/rad
    front end N mm higher | lower, hind end N mm higher | lower
    X6 at the hind knees | X4 at the front elbows, or both
    trunk with ...                                             another trunk, by its name in trunks.yaml
    hard soles                                                 the contact of the training model of December 2026
    printed soles                                              from TPU, 45 times as stiff as the cast rubber
    heavy rotors                                               in every X4: the most that the motor rig may find

    python causes.py ... "new, trunk with today's electric parts, X6 at the hind knees, center of mass 24 mm ahead"

Each variant ends with a line that says how many walks pass, how warm the hottest drive gets and how even the steps are.
With another --mass the same variants walk with another filling of the mass reserve. --official takes main's whole
panels, 54 walks: use it when a single worst walk decides something. --under lets them walk with errors and disturbances
instead, by their names in bench.py:

    python causes.py ... --under push-1,bumps-10mm --seeds 24 "new, X4 at the front elbows"
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from pathlib import Path

import numpy as np

import sources
from model_id import ASSET, asset_id

FIRST = 3042  # main's first episode
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--tree", type=Path, required=True)
parser.add_argument("--old", type=Path, required=True)
parser.add_argument("--out", type=Path, required=True)
parser.add_argument("--seeds", type=int, default=min(8, int(os.environ.get("BENCH_FIRST", 8))), help="see bench.py")
parser.add_argument("--official", action="store_true", help="20 Follow and 34 Locomote episodes, as main counts them")
parser.add_argument(
    "--first", type=int, default=FIRST, help="number of the first episode. Another one gives other walks"
)
parser.add_argument("--under", metavar="NAME,NAME", help="walks with these errors or disturbances, --seeds for each")
parser.add_argument("--robot-repo", type=Path, default=Path(__file__).resolve().parents[3], help="see bench.py")
parser.add_argument("--mass", default="planned", help="how full the mass reserve is, see cases.py")
parser.add_argument("--list", action="store_true")
parser.add_argument("variants", nargs="*")
LEG_PARTS = ("roll_yoke", "upper_link", "lower_link", "foot")
LEGS = ("fl", "fr", "rl", "rr")
TRUNKS = Path(__file__).with_name("trunks.yaml")
#: How many episodes main counts in each of its two panels, see bench.py.
OFFICIAL = {"follow": 20, "locomote": 34}


def scale_mass(env, factor):
    """Every body heavier or lighter by one factor: the whole robot, with its mass where it is."""
    env.model.body_mass[:] *= factor
    env.model.body_inertia[:] *= factor


def to_total(env, kg):
    scale_mass(env, kg / env.model.body_subtreemass[env.model.body("torso").id])


def legs_from(env, old):
    """The legs of the old model: mass, center and inertia of the sixteen bodies."""
    import mujoco

    source, model = mujoco.MjModel.from_xml_path(str(old / ASSET)), env.model
    for leg in LEGS:
        for part in LEG_PARTS:
            a, b = source.body(f"{leg}_{part}").id, model.body(f"{leg}_{part}").id
            for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat"):
                getattr(model, field)[b] = getattr(source, field)[a]


def summed(parts):
    kg = sum(p["kg"] for p in parts)
    center = sum(p["kg"] * np.array(p["at"]) for p in parts) / kg
    inertia = np.zeros((3, 3))
    for p in parts:
        xx, yy, zz, xy, xz, yz = p["inertia"]
        r = np.array(p["at"]) - center
        inertia += np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) + p["kg"] * (r @ r * np.eye(3) - np.outer(r, r))
    return kg, center, inertia


def set_body(model, name, parts):
    import mujoco

    body = model.body(name).id
    kg, center, inertia = summed(parts)
    values, axes = np.linalg.eigh(inertia)
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, axes.flatten())
    model.body_mass[body], model.body_ipos[body] = kg, center
    model.body_inertia[body], model.body_iquat[body] = values, quat


def leg_parts(tree):
    import yaml

    bodies = yaml.safe_load(sources.read(tree, "robot/bodies.yaml"))["bodies"]
    return {f"{leg}_{part}": bodies[f"{leg}_{part}"]["parts"] for leg in LEGS for part in LEG_PARTS}


def lighter_legs(env, tree, share):
    """Everything in the legs but the drives weighs this share of what it weighs now."""
    for name, parts in leg_parts(tree).items():
        set_body(
            env.model,
            name,
            [
                p
                if p.get("id") in ("X4", "X6")
                else {**p, "kg": p["kg"] * share, "inertia": [share * i for i in p["inertia"]]}
                for p in parts
            ],
        )


def other_trunk(env, tree, name):
    """The trunk with the masses that trunks.yaml has under this name. Everything stays in its place."""
    import yaml

    other = yaml.safe_load(TRUNKS.read_text(encoding="utf-8"))
    if name not in other:
        raise SystemExit(f"trunks.yaml has no trunk {name!r}. It has: {', '.join(other)}")
    rows, parts = other[name], yaml.safe_load(sources.read(tree, "robot/bodies.yaml"))["bodies"]["torso"]["parts"]
    if missing := set(rows) - {p["name"] for p in parts if p["budget"] == "aim"}:
        raise SystemExit(f"this robot's trunk has no aim called {', '.join(sorted(missing))}")
    kg = {p["name"]: rows.get(p["name"], p["kg"]) for p in parts}
    set_body(
        env.model,
        "torso",
        [{**p, "kg": kg[p["name"]], "inertia": [i * kg[p["name"]] / p["kg"] for i in p["inertia"]]} for p in parts],
    )


def forward(env, meters):
    """Things in the trunk sit further forward, until the whole robot's center of mass has moved by this much."""
    model = env.model
    torso = model.body("torso").id
    model.body_ipos[torso, 0] += meters * model.body_mass.sum() / model.body_mass[torso]


#: time constant (s) and solimp of a sole harder than the cast one of cad/leg: the training model's of December 2026, about
#: 410 N/mm, and one printed from TPU, 45 times as stiff as the cast rubber. That one needs the short steps of stumbles.py.
HARD_SOLES = {"hard": (0.006, (0.93, 0.99, 0.002)), "printed": (0.0016, (0.93, 0.99, 0.002))}


def other_soles(env, which):
    """Another contact between feet and floor, with the creep of December's model."""
    time, solimp = HARD_SOLES[which]
    for leg in LEGS:
        sole = env.model.geom(f"{leg}_sole").id
        env.model.geom_solref[sole], env.model.geom_solimp[sole, :3] = (time, 1), solimp
    env.model.opt.impratio = 10


#: kg·m² at the output of an X4. The model has 0.039, from the maker's data. The rig will measure it (cad/rig), and until
#: then this is the other end of what is possible.
HEAVY_ROTOR = 0.106


def heavy_rotors(env, args):
    """Every joint that turns the same kind of drive as the hip's roll joint, an X4, gets the heavy rotor."""
    model = env.model
    joints = [model.joint(f"{leg}_{kind}").dofadr[0] for leg in LEGS for kind in ("roll", "pitch", "flexion")]
    light = model.dof_armature[joints[0]]
    for joint in joints:
        if model.dof_armature[joint] == light:
            model.dof_armature[joint] = HEAVY_ROTOR


#: What cad/leg says of a hind leg with an X6 at the knee: kg of crank, plate and bumper beyond those for an X4, all of it
#: around the drive, and the torque in N·m that the leg may be asked for.
X6_METAL, X6_MOST = 0.039, 36.0


def swap_drive(env, tree, legs, other, metal, share=1.0):
    """The knees of these legs get the drive that the other pair has: its weight, its torque and its rotor. The plates
    around it gain so many kilograms."""
    model = env.model
    # What the knees had before the first swap: the other pair may have another drive by now.
    knees = vars(env).setdefault(
        "knees",
        {
            leg: (
                model.actuator_forcerange[model.actuator(f"{leg}_flexion").id].copy(),
                float(model.dof_armature[model.joint(f"{leg}_flexion").dofadr[0]]),
            )
            for leg in LEGS
        },
    )
    parts = {
        name: [
            p
            if p.get("id") in ("X4", "X6")
            else {**p, "kg": p["kg"] * share, "inertia": [share * i for i in p["inertia"]]}
            for p in group
        ]
        for name, group in leg_parts(tree).items()
    }

    def drive(leg):
        (found,) = (p for p in parts[f"{leg}_upper_link"] if p.get("id") in ("X4", "X6"))
        return found

    new, (torque, rotor) = drive(other), knees[other]
    if new["id"] == drive(legs[0])["id"]:
        raise SystemExit(f"this robot has the {new['id']} at all knees already")
    kg = new["kg"] + metal
    for leg in legs:
        name, old = f"{leg}_upper_link", drive(leg)
        set_body(
            model,
            name,
            [p for p in parts[name] if p is not old]
            + [{**old, "kg": kg, "inertia": [i * kg / new["kg"] for i in new["inertia"]]}],
        )
        model.actuator_forcerange[model.actuator(f"{leg}_flexion").id] = np.clip(torque, -X6_MOST, X6_MOST)
        model.dof_armature[model.joint(f"{leg}_flexion").dofadr[0]] = rotor


def hind_x6(env, tree, share=1.0):
    """An X6 in place of the X4 at the hind knees: heavier, stronger, with the rotor of the front ones."""
    swap_drive(env, tree, ("rl", "rr"), "fl", X6_METAL, share)


def front_x4(env, tree):
    """An X4 in place of the X6 at the front knees, the elbows: twelve drives of one kind."""
    swap_drive(env, tree, ("fl", "fr"), "rl", -X6_METAL)


#: Words of a name -> the knees that have another drive then, and a leg that has the same drive at its knee today.
SWAPS = {"X6 at the hind knees": (("rl", "rr"), "fl"), "X4 at the front": (("fl", "fr"), "rl")}


def swapped(name: str) -> dict[str, str]:
    """The knees of a robot of this name that have another drive -> a joint that has the same drive today."""
    return {f"{leg}_flexion": f"{other}_flexion" for w, (legs, other) in SWAPS.items() if w in name for leg in legs}


def ankle(env, value):
    for leg in LEGS:
        env.model.dof_damping[env.model.joint(f"{leg}_ankle").dofadr[0]] = value


#: What robot/reference.py had before the first change. A change is made once for each panel, and must not add up.
PLAIN: dict = {}


def plain(name):
    from environments.triceratops_horridus.robot import reference

    return PLAIN.setdefault(name, getattr(reference, name))


def guide(**constants):
    """Other numbers in robot/reference.py."""

    def change(env, args):
        from environments.triceratops_horridus.robot import env as robot_env
        from environments.triceratops_horridus.robot import reference

        for name, value in constants.items():
            if not hasattr(reference, name):
                raise SystemExit(f"reference.py has no {name}")
            setattr(reference, name, value)
            if hasattr(robot_env, name):  # imported there by name
                setattr(robot_env, name, value)

    return change


def trim(front=0, hind=0, back=0, hind_forward=0):
    """The walk carries the front or the hind end of the robot higher (mm), or sets all feet further back, or the hind
    feet further forward. Counted from the guide's own numbers, whatever they are."""

    def change(env, args):
        (fore, rear), (one, two) = plain("DROP"), plain("SHIFT")
        guide(
            DROP=(fore + front / 1000, rear + hind / 1000),
            SHIFT=(one - back / 1000, two + (hind_forward - back) / 1000),
        )(env, args)

    return change


def pressed(fore, hind, ease=0.2):
    """While a foot stands, its target moves away from the other end by this much (mm): front feet press forward, hind
    feet backward. The floor pushes back, which takes load off the knees and puts it on the hip pitch drives."""

    def change(env, args):
        from environments.triceratops_horridus.robot import reference

        original = plain("stride")

        def stride(phase, speed, yaw_rate, square=0.0, offsets=None):
            offsets = np.zeros((4, 2)) if offsets is None else np.array(offsets, dtype=float)
            for leg in range(4):
                u, swing = reference._swing(leg, phase)
                if swing >= 1.0:
                    since = (u - (1 - reference.DUTY)) / reference.DUTY  # 0 at touchdown, 1 at liftoff
                    share = reference._smooth(since / ease) * reference._smooth((1 - since) / ease)
                    offsets[leg, 0] += (fore if leg < 2 else -hind) / 1000 * share * (1 - square)
            return original(phase, speed, yaw_rate, square, offsets)

        reference.stride = stride

    return change


def both(*changes):
    def change(env, args):
        for one in changes:
            one(env, args)

    return change


X6_KNEES = lambda env, args: hind_x6(env, args.tree)
X4_ELBOWS = lambda env, args: front_x4(env, args.tree)
#: name -> (which tree, change)
VARIANTS = {
    "old": ("old", None),
    "new": ("new", None),
    "old, scaled to the new weight": ("old", lambda env, args: to_total(env, args.new_kg)),
    "new, scaled to the old weight": ("new", lambda env, args: to_total(env, args.old_kg)),
    "new, scaled to 17 kg": ("new", lambda env, args: to_total(env, 17.0)),
    "new, scaled to 18.5 kg": ("new", lambda env, args: to_total(env, 18.5)),
    "new, legs as in the old model": ("new", lambda env, args: legs_from(env, args.old)),
    "new, ankle damping as before": ("new", lambda env, args: ankle(env, 0.0909)),
    "new, X6 at the hind knees": ("new", X6_KNEES),
}
for _less in (15, 30, 45):
    VARIANTS[f"new, leg parts {_less} % lighter"] = (
        "new",
        lambda env, args, share=1 - _less / 100: lighter_legs(env, args.tree, share),
    )
for _mm in (10, 20, 30):
    VARIANTS[f"new, center of mass {_mm} mm forward"] = ("new", lambda env, args, m=_mm / 1000: forward(env, m))
VARIANTS["new, leg parts 30 % lighter, X6 at the hind knees"] = (
    "new",
    lambda env, args: (lighter_legs(env, args.tree, 0.70), hind_x6(env, args.tree, 0.70)),
)
for _mm in (8, 16, 24):
    VARIANTS[f"new, hind end {_mm} mm higher"] = ("new", trim(hind=_mm))
    VARIANTS[f"new, both ends {_mm} mm higher"] = ("new", trim(front=_mm, hind=_mm))
for _mm in (10, 20, 30):
    VARIANTS[f"new, hind feet {_mm} mm forward"] = ("new", trim(hind_forward=_mm))
for _mm in (4, 8, 12, 16):
    VARIANTS[f"new, feet pressed apart by {_mm} mm"] = ("new", pressed(_mm, _mm))
VARIANTS["new, hind feet pressed back by 8 mm"] = ("new", pressed(0, 8))
for _mm in (-8, -4, 4, 8, 12):
    VARIANTS[f"new, front end {_mm} mm higher"] = ("new", trim(front=_mm))
for _front, _all, _back in ((8, 8, 0), (8, 0, 5), (4, 8, 0), (4, 0, 5), (6, 0, 0)):
    _parts = [f"front end {_front} mm higher"] + [f"both ends {_all} mm higher"] * bool(_all)
    _parts += [f"all feet {_back} mm back"] * bool(_back)
    VARIANTS["new, " + ", ".join(_parts)] = ("new", trim(front=_front + _all, hind=_all, back=_back))


def stiffer(env, args):
    """The walk's stiffness, raised by the same share as the weight."""
    from environments.triceratops_horridus.robot import reference

    if not hasattr(args, "stiffness"):  # once: every new bench calls this again
        args.stiffness = float(round(reference.WALK_KP * args.new_kg / args.old_kg))
    guide(WALK_KP=args.stiffness)(env, args)


VARIANTS["new, stiffer by its extra weight"] = ("new", stiffer)
for _kp in (280, 313, 360):
    VARIANTS[f"new, walking stiffness {_kp}"] = ("new", guide(WALK_KP=float(_kp)))
    VARIANTS[f"new, walking stiffness {_kp}, front end 4 mm higher"] = (
        "new",
        both(guide(WALK_KP=float(_kp)), trim(front=4)),
    )
#: Would a trim that helps today do harm on a lighter robot that carries its weight further forward?
LIGHT, FORWARD = "leg parts 30 % lighter", "center of mass 10 mm forward"
for _name, _weight in {
    FORWARD: lambda env, args: forward(env, 0.010),
    LIGHT: lambda env, args: lighter_legs(env, args.tree, 0.70),
    f"{LIGHT}, {FORWARD}": lambda env, args: (lighter_legs(env, args.tree, 0.70), forward(env, 0.010)),
}.items():
    VARIANTS.setdefault(f"new, {_name}", ("new", _weight))
    VARIANTS[f"new, {_name}, front end 4 mm higher"] = ("new", both(_weight, trim(front=4)))
VARIANTS["new, hind end 4 mm lower"] = ("new", trim(hind=-4))
VARIANTS["new, hind end 8 mm lower"] = ("new", trim(hind=-8))
for _back in (5, 10, 15):
    VARIANTS[f"new, all feet {_back} mm back"] = ("new", trim(back=_back))
    for _mm in (8, 16):
        VARIANTS[f"new, all feet {_back} mm back, both ends {_mm} mm higher"] = (
            "new",
            trim(front=_mm, hind=_mm, back=_back),
        )
for _name, _constants in {
    "feet down for 66 % of the stride": dict(DUTY=0.66),
    "feet down for 70 % of the stride": dict(DUTY=0.70),
    "stride of 0.8 s": dict(PERIOD=0.80),
    "stride of 1.0 s": dict(PERIOD=1.00),
    "less sway, 10 mm": dict(SWAY=0.010),
    "more sway, 18 mm": dict(SWAY=0.018),
    "feet 10 mm closer": dict(TRACK=0.1297),
    "feet 10 mm wider": dict(TRACK=0.1497),
}.items():
    VARIANTS[f"new, {_name}"] = ("new", guide(**_constants))


#: What a name may be put together from, in the order in which the changes are made: where the center of mass comes to lie
#: depends on all masses. pattern -> change, made from what the pattern has found.
PIECES = [
    (r"trunk (with .+)", lambda name: lambda env, args: other_trunk(env, args.tree, name)),
    (r"X6 at the hind knees", lambda: X6_KNEES),
    (r"X4 at the front elbows", lambda: X4_ELBOWS),
    (r"(hard|printed) soles", lambda which: lambda env, args: other_soles(env, which)),
    (r"(heavy) rotors", lambda _: heavy_rotors),
    (
        r"center of mass ([\d.]+) mm (forward|back|ahead)",
        lambda mm, way: (
            lambda env, args: forward(
                env, {"forward": float(mm), "back": -float(mm), "ahead": float(mm) - center(env.model)}[way] / 1000
            )
        ),
    ),
    (r"walking stiffness ([\d.]+)", lambda kp: guide(WALK_KP=float(kp))),
]
ENDS = r"(front|hind) end ([\d.]+) mm (higher|lower)"


def variant(name: str) -> tuple:
    """One of VARIANTS, or a robot put together from PIECES."""
    if name in VARIANTS:
        return VARIANTS[name]
    robot, *pieces = name.split(", ")
    changes, ends = {}, {}
    for piece in pieces:
        if found := re.fullmatch(ENDS, piece):
            ends[found[1]] = float(found[2]) * (1 if found[3] == "higher" else -1)
            continue
        fits = [
            (k, make(*found.groups()))
            for k, (pattern, make) in enumerate(PIECES)
            if (found := re.fullmatch(pattern, piece))
        ]
        if not fits:
            raise SystemExit(f"no variant is called {name!r}, and {piece!r} says nothing here. --list shows names")
        changes.update(fits)
    if robot != "new" or len(changes) + len(ends) != len(pieces) or not pieces:
        raise SystemExit(f"no variant is called {name!r}. --list shows names")
    return "new", both(*(changes[k] for k in sorted(changes)), *([trim(**ends)] if ends else []))


def center(model) -> float:
    """How many millimeters the robot's center of mass lies ahead of the middle between its hips, all joints at zero."""
    import mujoco

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    hips = np.mean([data.xpos[model.body(f"{leg}_roll_yoke").id] for leg in LEGS], axis=0)
    # Not data.subtree_com: MuJoCo divides that by the weight the robot had when the model was read.
    mean = model.body_mass @ data.xipos / model.body_mass.sum()
    return 1000 * float((mean - hips) @ data.xmat[model.body("torso").id].reshape(3, 3)[:, 0])


def summary(walks: list[dict], robot: dict[str, float]) -> str:
    load = [w["hottest_load"] for w in walks]
    even = [w["alternation"] for w in walks if w["alternation"] is not None and not np.isnan(w["alternation"])]
    steps = f"{np.mean(even):.2f} and {min(even):.2f}" if even else "not measured, no walk was long enough"
    return (
        f"{sum(w['passed'] for w in walks)} of {len(walks)} pass, {sum(not w['survived'] for w in walks)} fall, "
        f"load {np.mean(load):.2f} on average and {max(load):.2f} at worst, "
        f"evenness of the steps {steps}, "
        f"{robot['kg']:.2f} kg, center of mass {robot['ahead_mm']:.1f} mm ahead of the middle between the hips"
    )


def main() -> int:
    args = parser.parse_args()
    if args.list:
        print("\n".join(VARIANTS))
        return 0
    names = args.variants or list(VARIANTS)
    if len(names) > 1:  # each in its own process: the guide's numbers are module globals
        import subprocess

        for name in names:
            subprocess.run(
                [sys.executable, __file__, *sys.argv[1 : len(sys.argv) - len(args.variants)], name], check=True
            )
        return 0
    name = names[0]
    which, change = variant(name)
    tree = args.old if which == "old" else args.tree
    model = asset_id(args.tree)
    sys.path[:0] = [str(tree.resolve())]
    import mujoco
    from environments.shared.config import load_all_stages
    from environments.shared.model_id import ModelId
    from environments.shared.robot_hardware import current_hardware

    import cases
    import lean

    def weight(checkout):
        fresh = mujoco.MjModel.from_xml_path(str(checkout / ASSET))
        return float(fresh.body_subtreemass[fresh.body("torso").id])

    args.new_kg, args.old_kg = weight(args.tree), weight(args.old)
    robot = ModelId("triceratops_horridus", "robot")
    stages = load_all_stages(robot)
    args.out.mkdir(parents=True, exist_ok=True)
    built: dict[str, float] = {}  # the robot as it is meant. Each episode then draws its masses a little differently

    def other(env):
        if change is not None:
            change(env, args)
            cases.refresh(env.model)
        built.update(kg=float(env.model.body_subtreemass[1]), ahead_mm=round(center(env.model), 2))

    def prepare(env):
        cases.fill(env, args.mass)
        other(env)

    def benches():
        """What a file is called, and in it for each panel: the bench, what rolls a walk on it, and which walks."""
        if not args.under:
            panels = {}
            for panel, stage in (("follow", "follow_direction"), ("locomote", 2)):
                bench = lean.Bench(stages[stage], current_hardware(robot), prepare=prepare)
                last = args.first + (OFFICIAL[panel] if args.official else args.seeds)
                panels[panel] = bench, bench.run, range(args.first, last)
            return {name if args.first == FIRST else f"{name}, from {args.first}": panels}
        import bench as conditions

        args.draw, limits = 0, conditions.board_limits(args.robot_repo)
        keep = ("torque_limit", "speed_limit_rpm")
        limits |= {k: limits[k] | {key: limits[same][key] for key in keep} for k, same in swapped(name).items()}
        files = {}
        for panel in args.under.split(","):
            first = conditions.PANELS[panel][1][0]
            made = conditions.make(panel, args, change=other, limits=limits)
            files[f"{panel}, {name}"] = {panel: (*made, range(first, first + args.seeds))}
        return files

    for label, panels in benches().items():
        path = args.out / (f"{label}.jsonl" if args.mass == "planned" else f"{label} [{args.mass}].jsonl")
        done = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
        if any(r["model"] != model for r in done):
            raise SystemExit(f"{path} was measured on another model. Move it away first.")
        for panel, (bench, roll, seeds) in panels.items():
            rating = dict(zip(bench.drives, bench.rating, strict=True))
            bench.rating[:] = [rating[swapped(name).get(drive, drive)] for drive in bench.drives]
            have = {r["seed"] for r in done if r["panel"] == panel}
            for seed in seeds:
                if seed in have:
                    continue
                walk = roll(seed)  # and then the model is still the one that main drew for this walk
                drawn = {"drawn_kg": float(bench.env.model.body_mass.sum()), "drawn_mm": center(bench.env.model)}
                record = {
                    "panel": panel,
                    "variant": name,
                    "mass": args.mass,
                    "model": model,
                    **built,
                    **{key: round(value, 2) for key, value in drawn.items()},
                    **walk,
                }
                with path.open("a") as file:
                    file.write(json.dumps(record) + "\n")
                done.append(record)
        print(f"done {path.stem}: {summary(done, built)}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
