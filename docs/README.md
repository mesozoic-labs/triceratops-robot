# Documentation

| You want to | Read |
| --- | --- |
| **build the robot, or just look at it on your computer** | [the guide](guide/README.md): where to begin, the stages, all chapters |
| know what each stage costs and how far it is | [the stages](steps.md) |
| know what can hurt you | [Safety](../SAFETY.md) |
| know whether a change concerns what you have already ordered or built | [What has changed](CHANGES.md) |
| order everything for the motor rig | [the order list](../parts/rig.md), and [the files for the workshop](../machine/README.md) |
| see how the robot shows a mood, or add something of your own | [Expression](expression.md) |
| help, send in measurements, change a part | [Contributing](../CONTRIBUTING.md) |
| use a clean picture of the robot, or make a new one | [the picture studio](studio/README.md) |
| build another dinosaur from this | [what a second robot can take over](for-other-robots.md) |

**Why is it built like this?** Each part has a page that says what it can take, what was calculated and what is still
open:

| Part | Page |
| --- | --- |
| Motor rig | [its frame](../cad/rig/README.md), [its wiring and stop circuit](../electrical/rig/README.md) |
| First leg | [the leg](../cad/leg/README.md), [its stand](../cad/stand/README.md), [its wiring](../electrical/README.md), [its stop circuit](../electrical/stop_circuit.md), [its circuit board](../electrical/pcb/README.md) |
| Head | [neck, skull, eyes, stand](../cad/head/README.md) |
| Programs | [on the controller](../firmware/README.md), [on the computer](../ros2_ws/README.md), [the simulated robot](../simulation/README.md) |
| Numbers that all of them share | [the definition in `robot/`](../robot/README.md) |
| What was decided, and why | [decision log](../hardware/triceratops_build/DECISION_LOG.md) |

`python docs/check_docs.py` finds links that lead nowhere, prices that are out of date, part numbers that stand in no
bill, and commands that do not exist, in all pages of the repository. `python docs/check_site.py` looks at the pages
that [`site.yaml`](site.yaml) names for the website: whether a phone can show them, and whether each step can be ticked.
