# Tools for a bundle

A bundle brings the training model in [mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs) ("main" on this
page) up to date with the robot. [SEND_TO_MAIN.md](../SEND_TO_MAIN.md) says when to send one and what belongs in it.
These programs do the work: they take over the model, let it stand and walk in simulation with every filling of its mass
reserve and with the errors that a real robot has, compare it with the robot that main has today, and write the tables
of the pull request.

**None of them sends anything.** They write into the folder that you name, not into this repository.

**The first bundle is made and tested, but not sent** (28 December 2026). So mesozoic-labs still trains the robot from
before the lighter legs. Two choices would change the model once more, and make every walk trained until then useless:
the motors at the front knees, and what the trunk may weigh. The
[page about weight](../../hardware/triceratops_build/LOADS_AND_WEIGHT.md) explains both. Settle them first, then make
the bundle again as below.

```bash
simulation/to_main/setup.sh ~/bundle                          # makes the folder, 2.6 GB
simulation/to_main/refresh.sh --work ~/bundle --try           # does it all go through? Its numbers say nothing
simulation/to_main/refresh.sh --work ~/bundle --commit HEAD
```

The last one simulates about 2,800 walks, which takes about 5 hours of processor time. You can stop it and call it again
at any time. While the design still changes, `--short` is enough: it leaves out a third of the walks. `refresh.sh`
without anything lists its steps and options.

You need Linux, Python 3.12 or 3.13 and git. A C compiler makes the walks faster. The programs know main's inner
structure. When main has changed so much that one of them stops, main is right.

| File | What it does |
| --- | --- |
| [`setup.sh`](setup.sh) | Makes the folder: main as it is, main with your changes, and an environment |
| [`refresh.sh`](refresh.sh) | Everything from the robot's file to the finished tables, in steps that you can also call one by one |
| [`pull_request.md`](pull_request.md) | The text to start from. `refresh.sh` puts a copy into your folder and fills its tables |
| [`measure/all_panels.py`](measure/all_panels.py) | The plan: which walks and stands are simulated, and with which filling of the reserve |
| [`measure/bench.py`](measure/bench.py) | Lets the robot walk without a trained policy, scores it like main does, and measures the load of every drive |
| [`measure/cases.py`](measure/cases.py) | The fillings, errors and disturbances: wrong zeros, floors, delays, pushes, bumps, moving head and tail |
| [`measure/causes.py`](measure/causes.py) | What makes the drives warm: walks with one thing changed at a time, or several. It also moves the center of mass by any distance, to find out where the battery may stand. `--under` lets such a robot walk with the errors and disturbances of `bench.py` |
| [`measure/trunks.yaml`](measure/trunks.yaml) | Other trunks for `causes.py`: with the electric parts chosen so far, and with lighter ones |
| [`measure/stumbles.py`](measure/stumbles.py) | How hard bars on the floor hit the legs, with gears that give. For the strength of a leg, not for the bundle |
| [`measure/hold.py`](measure/hold.py) | Main's test for standing, with a filling of the reserve |
| [`measure/lean.py`](measure/lean.py), [`inner.c`](measure/inner.c) | The same physics as main's with less around it, so that a walk takes about 5 seconds |
| [`measure/limits.py`](measure/limits.py) | What the robot's own controller allows, beside what the walks ask for |
| [`measure/report.py`](measure/report.py) | All tables and the sentences with numbers in them |
| [`measure/guide_data.py`](measure/guide_data.py) | The same numbers for the file that main keeps, checked with main's own program |
| [`measure/model_id.py`](measure/model_id.py), [`sources.py`](measure/sources.py) | Which walks belong to which model, and what that model was made from |
| [`measure/count.py`](measure/count.py), [`reach_guard.py`](measure/reach_guard.py) | How much is left to simulate. How close the feet of one side come to each other |
| [`measure/check_lean.py`](measure/check_lean.py), [`check_inner.py`](measure/check_inner.py), [`check_guide_panels.py`](measure/check_guide_panels.py) | Do the fast programs give the same numbers as main's own? |
| [`measure/suite.sh`](measure/suite.sh), [`wheel.sh`](measure/wheel.sh) | Main's whole test suite, one file at a time, and its check of the package |
| [`first_bundle/`](first_bundle/) | Only for the first bundle: its five commits. Delete it when that one has been merged |

The results of every model stand in a folder of their own, named after the checksum of the model. So walks of two
designs never mix, and a walk is never simulated twice.
