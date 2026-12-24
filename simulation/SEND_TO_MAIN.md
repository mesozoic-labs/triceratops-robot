# Send a change of the robot to mesozoic-labs

The robot is designed here. Its walks are trained in [mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs)
("main" on this page). When enough has changed, one pull request brings main up to date. That is a bundle (decision
D81 in the [decision log](../hardware/triceratops_build/DECISION_LOG.md)).

**A bundle makes every trained walk of the robot useless.** Whoever trains has to start again with standing. So collect
changes, and send them before a long training, not after it.

| Belongs in a bundle | Stays here |
| --- | --- |
| Masses and where they sit | Parts, prices, drawings, wiring |
| Joints, their stops and the torque limits | Firmware and ROS 2 |
| Motor data, once they are measured: rotor inertia, delay, speed and torque | Face, skin and what the robot expresses |

The living *Triceratops* in main, `anatomical`, is another model. Never touch it.

## Before you start

- Linux, Python 3.12 or 3.13, git and 3 GB of space.
- Time: about 5 hours of processor time for the simulated walks, and an hour of your own.
- To send: write access to mesozoic-labs, or a fork of it.

The programs that do the work are in [`to_main/`](to_main/). They write into a folder of your choice, here `~/bundle`.

## 1. Bring the model here up to date

```bash
python -m simulation.refresh
```

Read [CHANGES.md](CHANGES.md): it says what is different and why. The virtual board of the firmware gets its legs from
the same masses, so run the firmware's tests too: `cmake --workflow --preset host` in `firmware/`.

Then commit, and merge into the main branch of this repository. The training model will name the commit that it comes
from, so that commit has to stay: do not squash it away afterwards.

## 2. Make the folder for the bundle

```bash
simulation/to_main/setup.sh ~/bundle
```

This clones main twice: `~/bundle/repo` with a new branch for your changes, and `~/bundle/old` as it is, to compare
with. It also installs what main needs, in `~/bundle/env`. To work with your fork, put its address behind `~/bundle`.

While the pull request of the first bundle is open, start from its branch:

```bash
simulation/to_main/setup.sh ~/bundle https://github.com/mesozoic-labs/mesozoic-labs triceratops-robot/first-bundle
```

## 3. Raise the counters

The robot's counters stand in `~/bundle/repo/configs/plant_versions.toml` under
`[plants.triceratops_horridus.robot]`. Raise each one that the table names, **once for the whole bundle**. Above that
line in brackets, add a note with the next number and the reasons.

| Counter | Raise it when |
| --- | --- |
| `physics_revision` | masses, joints, stops, limits, springs or shapes that touch changed |
| `policy_interface_revision` | a joint came or went, or an input or a command means something else |
| `visual_revision` | anything that you can see changed |

## 4. Take over the robot and let it walk

```bash
simulation/to_main/refresh.sh --work ~/bundle --try               # do all steps go through?
simulation/to_main/refresh.sh --work ~/bundle --commit HEAD       # the real thing
```

You may stop the second command and start it again at any time: it goes on where it was. It does five things:

1. **Model.** It takes [`triceratops60.xml`](triceratops60.xml) at that commit and makes the few changes that training
   needs: head and tail are held still, the face keeps its place, the planned parts of the mass reserve are on board,
   and the robot starts from the pose in which it comes to rest.
2. **Numbers, manifests and checksums** in main that follow from the model are measured again and written.
3. **Walks.** The robot stands and walks without a trained policy: with every filling of its mass reserve, and with
   wrong joint zeros, slippery floors, late commands, pushes and bumps. The robot that main has today does the same.
4. **Tables.** `~/bundle/PULL_REQUEST.md` and main's `ROBOT_PILOT.md` get their numbers, old beside new.
5. **Tests** about the robot, and main's linters.

It stops and says why if you forgot a counter, if the robot has a new joint that nobody has decided about, if the robot
falls while it only stands, or if the checksum of another animal moves.

Four things it cannot do:

- Compare the drives in `configs/triceratops_horridus/robot/hardware.toml` with [robot.yaml](../robot/robot.yaml).
- Search main for old numbers in texts: stops, number of joints and inputs. Reports of earlier revisions keep theirs.
- Give the new revision a section of its own in `ROBOT_PILOT.md`: leave a copy of the old table in the old section, and
  move the marks.
- Tell main's training plan, `docs/NEXT_STEPS.md`, that the robot has a new body and starts again with standing.

## 5. Read what came out

**Read the loads, not only "passed".** Main's test looks at speed, steps and falls. It does not notice that a drive
gets too hot. A load of 1.0 is what a drive can give for as long as you like, and heat grows with the square of it.

If a drive is above its rating, or warmer than in the last bundle, find the cause before you send anything. The table
"What makes the drives warm" is made for that.

**The test of standing still is strict:** the trunk may drift by 0.8 mm in 20 seconds, and 37 of 40 trials have to pass.
If the robot fails it, look at the feet first. In the simulator a softer sole creeps faster under a sideways load, and
no real sole does that. `impratio` of `SOLE` in [`bodies.py`](bodies.py) corrects it.

A test may still hold a number that belongs to the old robot. Look at the new one and ask yourself whether it makes
sense. If it does, let the test read it from the model or from `robot_model_provenance.json`, so that nobody has to
touch it again. At last run all of main's tests. That takes hours, and you can stop it and go on:

```bash
source ~/bundle/env/bin/activate
simulation/to_main/measure/suite.sh ~/bundle/repo ~/bundle/logs/suite
```

## 6. Commit, and catch up with main

Commit your changes in `~/bundle/repo`. Others have gone on working in main meanwhile, so put your commits on its newest
state:

```bash
cd ~/bundle/repo
git fetch origin
git rebase origin/main
git -C ../old checkout --detach origin/main
```

Git stops where both sides have changed the same lines:

- **The number of your note** in `configs/plant_versions.toml` may be taken now. Take the next free one, also in the
  texts and tests that name it: `git grep -E "notes? .*33"` if it was 33.
- **Files that a program writes**, such as `configs/digest_snapshot.generated.txt` and the two plant manifests: take
  main's version. The next command writes the robot's lines again.
- **Texts and tests:** keep both changes.

```bash
simulation/to_main/refresh.sh --work ~/bundle --only files,snapshot,report,checks
```

The walks stay valid as long as nothing in main has changed how the robot walks. The step `report` makes sure: it
repeats one walk of each kind and compares. If they differ, delete `~/bundle/results` and start again with step 4.

## 7. Pull request

`~/bundle/PULL_REQUEST.md` is its text. Every table is filled. Write what stands between the marks `BY HAND`, for
somebody who trains walks and does not know the design:

1. What changes, and why.
2. What was not final when you sent it, which weights are only an aim, and what nobody has measured yet.
3. What a reviewer has to look at: the counters, and code that other animals share.

Then push the branch and open the pull request. Nothing has left your computer before that.
