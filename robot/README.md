# The robot, described once

Every number that more than one part of the project needs stands here, once.

| File | What it holds |
| --- | --- |
| [`robot.yaml`](robot.yaml) | The robot: joints, signs, limits, leg geometry, drives, CAN numbers, gains, voltages, Teensy pins |
| [`link.yaml`](link.yaml) | The messages between the computer and the Teensy |
| [`expression.yaml`](expression.yaml) | Head, neck and tail: joints, servos, plugs, room, mass and named poses. [What it is for](../docs/expression.md) |
| [`bodies.yaml`](bodies.yaml) | What every moving part weighs, where its center is, and where each number comes from. A program writes it: never edit it by hand |
| [`definition.py`](definition.py), [`link.py`](link.py) | Load both files and refuse values that cannot be true |
| [`generate.py`](generate.py) | Writes the files that are derived from them |
| [`generators/`](generators/) | One small program per derived file |
| [`tests/`](tests/) | Refuse impossible values, and check that no two feet can meet inside the limits |

## Change something

1. Edit `robot.yaml`, `link.yaml` or `expression.yaml`.
2. Run `python3 robot/generate.py` from the root of the repository. It needs Python 3.10 or newer and PyYAML. On Ubuntu:

   ```bash
   sudo apt update
   sudo apt install python3-yaml
   python3 robot/generate.py
   ```

3. Commit the YAML file and the generated files together. `python3 robot/generate.py --check` says if they do not match.

If drives, leg geometry, stops, places of parts or the CAD have changed, the robot also has to be weighed again:
`python -m simulation.refresh` does that, writes the [simulated robot](../simulation/README.md) and runs its tests.

`robot.yaml` and `link.yaml` together have a fingerprint. It is built into the firmware and into the ROS 2 driver, and
the Teensy refuses to move anything if the two differ. **So after a change here, flash the Teensy again.** Only `status`
and `measured` do not count.

Values that belong to one built robot, such as joint zeros and serial numbers, do not belong here. They go in
`calibration/`, a folder that comes with the tools that fill it.

## Where the numbers come from

The leg geometry, the joint axes and their signs are those of the training model `triceratops_horridus/robot` in
[mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs), so a policy trained there means the same joint angles
here. The ranges are the same as well, except that the legs swing less far inward here, so that no two feet can meet.
That model gets the new limits with the next bundle of changes (D81).

Drive data are the maker's. Limits, gains and voltages come from the
[build review of December 2026](https://github.com/mesozoic-labs/mesozoic-labs/blob/main/docs/reviews/TRICERATOPS_60CM_BUILD_REVIEW_2026_12.md)
and the [decision log](../hardware/triceratops_build/DECISION_LOG.md). None of them has been measured on hardware yet.
