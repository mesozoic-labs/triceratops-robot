# Triceratops robot

The build repository of the 60 cm Triceratops: a four-legged walking robot for education, interaction and entertainment.
It is 60 cm tall at the top of the frill and 1.2 m long.

![A Triceratops with scaly brown skin, seen from the side. Where its left hind leg should be, the skin is open, and the robot's leg of bare aluminium stands on the floor](docs/images/robot/becoming.jpg)

**A dinosaur becomes a robot.** The leg is exactly as it is drawn. Whatever is not drawn yet still wears the skin of the
living animal. [How this picture is made](docs/studio/README.md).

**Nothing has been bought, built or measured yet.** Everything here is simulation, desk work and plans. Only the first
stage is ready to be ordered and built: the motor rig, a stand on a table that tests one motor. The first leg is drawn
and checked on the computer. Its order list comes next, so please order nothing for it yet.
[Where it stands](hardware/triceratops_build/PAUSED.md).

**It should do more than walk.** It will tilt its head at a stranger, bow, flinch at a noise and fall asleep.
[Expression](docs/expression.md) shows the poses, says how much room, weight and power is kept for them, and how you add
something of your own. [Ten seconds of its moods, as a film](docs/images/robot/moods.mp4).

**[Build your own](docs/guide/README.md):** what you can try today without spending anything, the stages to the finished
robot, and every chapter. [What each stage costs](docs/steps.md) stands beside it:
[about $2,800](docs/steps.md#1-motor-rig) for the motor rig, [about $26,600](docs/steps.md) for all of them. Read
[Safety](SAFETY.md) before you buy anything.

**Something does not work, or you want to help?** [Contributing](CONTRIBUTING.md) says how.

Why the robot is built like this: [each part has its page](docs/README.md),
[decision log](hardware/triceratops_build/DECISION_LOG.md).

## What is here

| Folder | What it holds |
| --- | --- |
| [`docs/`](docs/README.md) | The build guide, [from the first look](docs/guide/README.md) to the measured motors, [what each stage costs](docs/steps.md), how the robot [shows its moods](docs/expression.md), and the [studio](docs/studio/README.md) for pictures of it |
| [`parts/`](parts/README.md) | What to order: [the list for the motor rig](parts/rig.md), with prices, links and what may take the place of a part |
| [`cad/`](cad/), [`machine/`](machine/), [`print/`](print/) | The parts as programs, and the drawings and files for the workshop and the print service |
| [`electrical/`](electrical/) | Wiring and stop circuits, what happens when something fails, and the [circuit board](electrical/pcb/README.md) for leg and robot with the files to order it |
| [`firmware/`](firmware/) | The program that moves the motors and stops them when something goes wrong. It comes with a virtual board, so you can try it without any hardware |
| [`ros2_ws/`](ros2_ws/) | The programs on the computer's side. They measure the motors, move the leg and connect the robot to ROS 2, the common software for robots. They run with the virtual board too |
| [`calibration/`](calibration/), [`bench_data/`](bench_data/), [`measurements/`](measurements/) | Where the measured values of your robot and your raw recordings go. They stay on your computer. The third folder waits for what builders send |
| [`robot/`](robot/) | The definition of the robot that CAD, firmware and ROS 2 share |
| [`simulation/`](simulation/) | The robot as designed today in MuJoCo, a free simulator. Look at it, let it bow, see what it weighs |
| [`cad/head/`](cad/head/), [`electrical/head/`](electrical/head/), [`firmware/head/`](firmware/head/) | The head without its skin, drawn and not built: it is meant to nod, turn, tilt, open its mouth, blink and move its brows. It rests until the robot walks, and only its authors have checked it |
| [`hardware/triceratops_build/`](hardware/triceratops_build/) | The build: decisions, parts, budget, bench plan, simulations, reviews and renders |
| [`hardware/plem_trial/`](hardware/plem_trial/) | The plan for a small trial of PLEM, another way to move the motors. The robot does not wait for it |
| [`hardware/triceratops_kickoff/`](hardware/triceratops_kickoff/) | The first parts list and plan |
| [`hardware/triceratops_design_study/`](hardware/triceratops_design_study/) | The 75 cm concept that came before |
| `configs/triceratops_horridus/robot/` | The training settings that the build's tests read |
| `hardware/trex_form_study/designlab/data/` | Motor data from the T. rex study, used by the design scripts |

Films of the walking simulations are on the [`clips`](../../tree/clips) branch, which shares no history with `main`.

## What goes where

- **Here:** CAD, wiring, parts, bench data, firmware, ROS 2 packages and the setup of the onboard computer. The design
  studies here have their own simulation models, such as the candidate forelegs.
- **In [mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs):** the MuJoCo model that the robot is trained on
  (`triceratops_horridus/robot`), its training code and its Colab notebooks. The robot itself is designed here. What
  changes how it moves, such as joint limits, weights and motor data, goes back to that model in bundles, because every
  change means training again (D81 in the [decision log](hardware/triceratops_build/DECISION_LOG.md)).
  [How a bundle is made](simulation/SEND_TO_MAIN.md).
- **In [mesozoic-skins](https://github.com/mesozoic-labs/mesozoic-skins):** Blender sources and detailed skins.
- **In [website](https://github.com/mesozoic-labs/website):** the source of [mesozoiclabs.com](https://mesozoiclabs.com).

Git skips `.zip`, `.npz` and `.pkl` files inside `hardware/triceratops_build/`, because the training scripts write them.

## Run the simulations and tests

You need Python 3.12 or 3.13. The code uses the `mesozoic-labs` package at the version in `requirements.txt`, so give it
an environment of its own:

```bash
python3 -m venv .venv              # Windows: py -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
python -m pip install torch --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r requirements.txt
python -m pytest hardware/triceratops_build/sim/tests
```

Run commands from the root of this repository. The other tests are in the `tests` folders of `design/`, `walk/`, `rl/`,
`rl/analytics/` and `rl/robustness/`, and in `validation60/`. GitHub runs all of them for each pull request.

## Commit IDs from before December 2026

This repository was split out of `mesozoic-labs` in December 2026 with its history, which gave every commit a new ID.
**A commit ID, branch or pull request number in an older document belongs to `mesozoic-labs`.** Links to them still work.

A few scripts and tests read files from those old commits. Tests skip that part if the commits are missing, or ask for
them where a stored walk comes out differently on your processor. To add them, which takes about 6 MB:

```bash
git remote add --no-tags -t main labs https://github.com/mesozoic-labs/mesozoic-labs.git
git fetch --filter=blob:none labs main claude/pensive-pasteur-o3bqtv pull/669/head pull/697/head pull/728/head
```

`hardware/triceratops_build/rl/trike60_training.ipynb` repeats an old training run from its old commit. New training
happens in `mesozoic-labs`.

## License and credit

Triceratops robot by **Michael Kudlaty, Mesozoic Labs**. You may build, use, change and sell it, as long as you pass on
that credit. The robot's own programs are under Apache 2.0. Everything that describes the machine, with the programs
that draw and calculate it, is under CERN-OHL-P 2.0. What that means for you is in [LICENSE.md](LICENSE.md).
