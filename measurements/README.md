# Measurements that builders have sent

**Nobody has sent any yet.** You can be the first.

Each folder here holds what one builder has measured on one motor rig or on one leg. **These numbers belong to somebody
else's motors.** No program reads them, unless you type the path of a folder. Never copy a file from here into
[`calibration/`](../calibration/README.md): with the direction or the zero of another motor a leg runs into its stops
with full force.

## What is in a folder

```text
measurements/<name of the rig>/
    <name of the rig>.yaml      the calibration file: what belongs to the motors
    report.md                   everything on one page
    <date>_<time>_<command>/    one folder for each run, with its packed recording
```

[`bench_data/README.md`](../bench_data/README.md) explains the files of a run. To work out somebody's recording again:

```bash
python -m trike_bench analyze measurements/NAME/FOLDER
```

## Send yours

```bash
python -m trike_bench share --robot rig-blue
```

This copies your calibration file, your report and your recordings into `measurements/rig-blue/`. It takes nothing away
from you, and it says how to send the folder, with Git and without. If your rig has a name that others may have as well,
give it another one here: `python -m trike_bench share --robot rig --as rig-blue`.
[What else helps us](../CONTRIBUTING.md#send-in-measurements)
