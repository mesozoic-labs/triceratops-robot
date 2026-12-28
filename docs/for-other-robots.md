# Build another dinosaur from this

What a second robot can take from this repository, and what ties each piece to the Triceratops today. Checked in the
files on 24 December 2026. Nothing has been built yet, and nothing has been moved or renamed for this. All of it may be
used, also to sell a robot, if [the credit](../LICENSE.md#how-to-give-credit) goes along.

"This family" are the drives RMD-X4 and RMD-X6 of MyActuator with a CAN cable. With other motors begin at the motor rig.

## Take it as it is

| Piece | Where | What ties it to the Triceratops |
| --- | --- | --- |
| Motor rig: frame, plates, order list, [chapters 1 to 9](guide/README.md) | [`cad/rig/`](../cad/rig/README.md), [`machine/rig/`](../machine/README.md), [`parts/rig.md`](../parts/rig.md) | It tests up to the torque that `robot.yaml` allows this robot's joints. The table that says which motors to buy is worked out from its legs and its weight (`cad/rig/calc.py`) |
| Box and red button of the rig | [`electrical/rig/`](../electrical/rig/README.md) | One motor, 48 V. Its check compares every pin with `robot.yaml` |
| Box and stop circuit for up to three drives | [`electrical/`](../electrical/README.md), [`stop_circuit.md`](../electrical/stop_circuit.md) | Fuses, wires and brake resistor are worked out for one leg of this robot. On the whole robot a stop waits 1.5 s, so that it can sit down on four legs |
| Circuit board: controller and supervisor | [`electrical/pcb/`](../electrical/pcb/README.md) | Three CAN lines, a Teensy 4.1. Its check compares every pin with `robot.yaml` |
| Measuring programs for one motor | [`trike_bench`](../ros2_ws/src/trike_bench) | `robot.py` in it is written from `robot.yaml`, the rig and the stand. The commands for a leg know this leg only |
| Messages between computer and Teensy | [`robot/link.yaml`](../robot/link.yaml), [`firmware/LINK.md`](../firmware/LINK.md) | Room for 12 drives in each message. A second robot with more needs a new version |
| Forms for what was measured | [`calibration/`](../calibration/README.md), [`bench_data/`](../bench_data/README.md), [`measurements/`](../measurements/README.md) | Nothing. Each machine has its own file and its own folder |
| Programs that draw parts and write the files for a workshop | `cad/common/` | `credit.py` writes the credit of this robot into every file, `export.py` takes the version from `robot.yaml` |
| Rules for people, tests and pages | [`SAFETY.md`](../SAFETY.md), [`CONTRIBUTING.md`](../CONTRIBUTING.md), `docs/check_docs.py`, `docs/check_site.py` | SAFETY.md has a section for each stage of this robot. `check_docs.py` names this repository and two of its chapters |

## Take it with other numbers

| Piece | Where | What has to change |
| --- | --- | --- |
| Joints, limits, pins, CAN numbers | [`robot/robot.yaml`](../robot/README.md) | `robot/definition.py` asks for exactly twelve joints, four on each CAN line, named after leg and joint, on legs that are `fore` or `hind`. A robot on two legs needs another check there |
| Program of the Teensy | [`firmware/`](../firmware/README.md) | 12 places for drives (`kMaxSlots`), four legs with three joints each (`kLegs`), and a guard that knows how these legs reach the ground (`guard_legs`) |
| Programs in ROS 2 | [`ros2_ws/`](../ros2_ws/README.md) | `trike_description` is written from `robot.yaml` and the simulated bodies. `trike_motion` has the motions of one hind leg |
| Stand for a leg | [`cad/stand/`](../cad/stand/README.md) | Made from the parts of the motor rig, for the hind leg in `cad/leg`: heights, load plate, extra weight |
| The plan in stages with its sums | [`docs/steps.md`](steps.md), `parts/steps.py` | `parts/steps.yaml` is this robot. Two pieces of `parts/steps.py` count its motors and its legs (`check_motors`, `legs_one_by_one`) |

## Only for the Triceratops

Legs, trunk, head and tail ([`cad/`](../cad/README.md)), its moods ([`docs/expression.md`](expression.md),
`robot/expression.yaml`), the electronics of its head (`electrical/head`, `firmware/head`), its simulated body
([`simulation/`](../simulation/README.md)) and all studies in `hardware/`.

## Show it on the website

Write [`docs/site.yaml`](site.yaml) for the new robot: its pages, stages and chapters. For the motor rig one line is
enough: `block: motor-rig, from: mesozoic-labs/triceratops-robot`. Give it two letters of its own for the part numbers.
TR is the Triceratops. Give each new block a name that no other robot has: a reader's ticks are kept under this name.
`python docs/check_site.py` says what is missing. Then the website needs one entry in its list,
as its own README says under "Add a robot to Build".
