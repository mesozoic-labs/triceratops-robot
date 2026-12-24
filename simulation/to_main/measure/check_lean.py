"""Does the fast stepper see exactly what the official panel sees? Usage: check_lean.py TREE [follow|walk] SEED..."""

import math
import sys
import time

sys.path[:0] = [sys.argv[1]]

from environments.shared.command_tracking_panel import CommandPanelPlan, reset_command_family, roll_command_panel
from environments.shared.config import load_all_stages
from environments.shared.curriculum.command_tracking_gate import thresholds_from_curriculum
from environments.shared.model_id import ModelId
from environments.shared.robot_hardware import current_hardware
from lean import Bench

ROBOT = ModelId("triceratops_horridus", "robot")


def main() -> int:
    stage = load_all_stages(ROBOT)[{"follow": "follow_direction", "walk": 2}[sys.argv[2]]]
    seeds = tuple(int(s) for s in sys.argv[3:])
    command = stage["env_kwargs"]["command_config"]
    thresholds = thresholds_from_curriculum(stage["curriculum_kwargs"])
    bench = Bench(stage, current_hardware(ROBOT))
    plan = CommandPanelPlan(
        profile=thresholds.profile,
        seed_start=seeds[0],
        seeds=seeds,
        families=tuple(reset_command_family(command, s) for s in seeds),
        scanned=len(seeds),
    )
    t = time.process_time()
    official = roll_command_panel(ROBOT, stage, predict=lambda obs: bench.bias.copy(), plan=plan)
    slow = time.process_time() - t
    worst, fast = 0.0, 0.0
    names = {
        "slip": None,
        "site_slip": "stance_slip_speed_mps",
        "alternation": "pair_alternation_index",
        "lead_swaps": "lead_swaps_per_stride",
        "flight": "flight_fraction",
        "min_duty": "min_limb_duty",
        "legs_touch": "foot_contact_fraction",
    }
    for episode in official.episodes:
        t = time.process_time()
        mine = bench.run(episode.seed)
        fast += time.process_time() - t
        gait = dict(episode.gait_metrics)
        pairs = [
            ("speed_along", mine["speed_along"], episode.mean_speed_along_heading_mps),
            ("tracking", mine["tracking"], episode.tracking_fraction),
            ("tracking_after", mine["tracking_after"], episode.tracking_fraction_after_settle),
            ("settled", mine["settled"][0], episode.settled_events),
            ("turns", mine["turns"][0], episode.settled_turns),
            ("stops", mine["stops"][0], episode.settled_stops),
        ] + [(k, mine[k], gait[v]) for k, v in names.items() if v]
        for name, a, b in pairs:
            both_missing = (a is None or math.isnan(a)) and (b is None or math.isnan(b))
            gap = 0.0 if both_missing else abs(a - b)
            if not gap <= 1e-12:
                print(f"seed {episode.seed}: {name} differs: fast {a!r}, official {b!r}")
            worst = max(worst, gap)
    print(f"{len(seeds)} episodes, largest difference {worst:.3g}. CPU: official {slow:.1f} s, fast {fast:.1f} s")
    return int(not worst <= 1e-12)


if __name__ == "__main__":
    raise SystemExit(main())
