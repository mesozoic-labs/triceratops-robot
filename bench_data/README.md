# Bench data: what the tools recorded

Every measuring command of [`trike_bench`](../ros2_ws/src/trike_bench) leaves a folder here:

```text
bench_data/<robot>/<date>_<time>_<command>/
    run.yaml        who, when, with which motor, setup, settings, version of the program on the board, and what was
                    known about the motor by then (torque per ampere, friction)
    samples.csv     what the board saw, 500 times a second for each motor (a mean of 50 in tests that take an hour)
    events.csv      what happened: states, faults, buttons, and the marks that the analysis looks for
    result.yaml     the numbers that follow, and whether they are good enough
bench_data/<robot>/report.md        everything on one page: python -m trike_bench report --robot NAME
```

The report shows of each test the run whose numbers count, and before it a newer one that went wrong. For a motor that
has moved from the rig into a leg it finds the runs of the rig too.

Your recordings stay on your computer: git leaves them alone. `python -m trike_bench share` packs a copy of them into
[`measurements/`](../measurements/README.md), ready to be sent.

**Nothing here was measured on a real motor yet.** [`example-virtual`](example-virtual) comes from the virtual board
and only shows what the files look like. Such runs say `synthetic: true` in `run.yaml`.

Measuring and working out are two steps. If you find a mistake in an analysis, repair the program and work out the old
recording again. The motor does not have to run for that:

```bash
python -m trike_bench analyze bench_data/my-rig/2027-01-04_140000_hold
```

Add `--keep` to write the new result into [`calibration/`](../calibration) as well. A test that was stopped before its
end shows its numbers, but they never count as good.

**Size:** about 3.5 MB per minute and motor. Pack large files before you commit them. The tools read them packed as
well.

```bash
gzip bench_data/my-rig/*/samples.csv
```

A bad run is worth keeping too, if you write into `run.yaml` under `note` what went wrong.

## Columns of `samples.csv`

One row for each motor and each message of the board. An empty cell means that nobody measured it. The first twenty
columns are those of the [bench plan](../hardware/triceratops_build/bench/BENCH_PLAN_FORELEG.md).

| Column | What it is |
| --- | --- |
| `t_us` | The time of this row on the board's clock, in µs. Use this one. It does not jump and does not run over |
| `seq` | Number of the last command from the computer that the board had when it wrote this |
| `bus`, `node`, `joint` | CAN bus (0, 1, 2), CAN number and name of the motor. `dut` is the motor on the rig |
| `tick_us` | The start of the board's cycle of 2 ms, on its own clock |
| `tx_us`, `rx_us` | When the last command had gone out on the CAN bus, and when the answer had come in, on the clock of the board. They run over after 71 minutes |
| `feedback_sample_us` | Always empty: the motors do not tell when they took a reading. It is between the `tx_us` of the command before and the `rx_us` of this row |
| `cmd_pos_rad`, `actual_pos_rad` | Commanded and measured angle of the joint. Commanded only when a position was commanded |
| `actual_speed_rad_s` | Speed of the joint |
| `current_A` | Current in the motor's windings as the motor reports it, with its own sign: a motor whose [`direction`](../calibration/README.md#direction) is −1 shows minus when it pushes the joint to plus. Some motors count peak amperes, others rms: `torque-constant` shows which. In a leg this is `torque_drive_Nm` divided by the torque per ampere in the calibration file, so it is only as good as that number |
| `torque_measured_Nm` | Torque at the output from the load cell, in setups A and C of the rig: behind the gear, so without its friction. Else empty |
| `bus_V`, `bus_signed_A` | Voltage of the 48 V line at the board. Current from the supply. The rig has no sensor for it, so there it is empty. The leg's sensor sees only what flows toward the motors |
| `case_C`, `drive_temp_C` | Thermistor on the motor's housing (rig only), and the sensor inside the motor |
| `status` | State of the board: `SETUP`, `OFF`, `ARMING`, `ACTIVE`, `SITTING`, `FAULT` |
| `drop_count` | Answers of this motor that are missing since the board started |
| `cmd_torque_Nm` | Torque that the board asked for after its own limits |
| `torque_drive_Nm` | Current × torque per ampere: what the robot will know about its torque |
| `load_cell_mV_per_V` | The load cell as it is, before any calibration |
| `plate_C`, `room_C` | Thermistors on the plate that holds the motor, and in the air |

`events.csv` has `t_us`, who told it (`board` or `program`), the event, the state, the number of the last command, and
details. The marks of the program (`TURN`, `HOLD`, `STEP`, …) come in pairs with `_END` where a piece of a run belongs
together.

## A file for the training project

The simulation in which the robot learns to walk needs the losses and the warming of real motors.
[Its project](https://github.com/mesozoic-labs/mesozoic-labs) takes them in the format `mesozoic.robot-bench/v1`. You
say in a plan which runs count for what, and the exporter puts them together:

```bash
python -m trike_bench export PLAN
```

`PLAN` is a file `export.yaml` in the folder of your robot. The numbers and names in this example are invented:

```yaml
species: triceratops_horridus
embodiment: robot
physics_revision: 1             # of the training model that you compare with
hardware_digest: "…"            # that project prints it: python -m environments.shared.scripts.validate_robot_hardware
hardware_id: my-leg
ambient_c: 22.5                 # °C of the room. The same for all runs in one file
soc: 1.0                        # charge of the battery. A supply counts as a full one
dt_s: 0.02                      # one step of the file, in seconds
excluded_loads: [computer, controller]
groups:
  - id: X4-hind-knee
    component: X4               # X4 or X6-60
    actuators: [rl_flexion, rr_flexion]
    mount: hind leg             # how the motor sat, in words
    enclosure: open
    source: my-leg, January 2027
    tolerances: {phase_a: 1.0, bus_a: 0.5, loss_w: 10.0, case_c: 5.0, winding_c: 5.0}
    limits_c: {case: 85.0, winding: 85.0}
    fit:                        # at least one run of each kind
      - {run: 2027-01-21_100000_swing, joint: rl_flexion, kind: acceleration, others_a: 0.6}
      - {run: 2027-01-21_100000_swing, joint: rl_flexion, kind: braking, others_a: 0.6}
      - {run: 2027-01-22_090000_warm, joint: rl_flexion, kind: hold, others_a: 0.9}
    validation:                 # other runs of the same kinds. Never the same run twice
      - {run: 2027-01-23_100000_swing, joint: rl_flexion, kind: acceleration, others_a: 0.6}
      - {run: 2027-01-23_100000_swing, joint: rl_flexion, kind: braking, others_a: 0.6}
      - {run: 2027-01-23_140000_warm, joint: rl_flexion, kind: hold, others_a: 0.9}
```

- **Torque and current** go into the file as the training project wants them: the torque at the output behind the gear,
  and the current in the windings in amperes rms. From setup A the load cell tells the torque. Everywhere else the
  exporter takes the friction of the gear off what the motor tells. `torque-constant` has found that friction. If nobody
  has, write it into the plan at that run, in N·m: `friction_nm: 0.3`. Each trial says what its numbers rest on:
  `torque_from` and `phase_from`, and in `torque_error_nm` how far off the torque may be. That holds the friction, the
  load cell and the torque per ampere.
- `others_a` is the current in ampere that the other motors and the board took meanwhile. The leg's sensor sees only
  the sum, so let one joint move alone while the others hold still.
- The motor rig has no sensor for the supply's current. From there only `hold` can be used, with `supply_a`: what the
  supply showed for this motor alone, as the command `hold` asks for it. Name such a run as `../my-rig/FOLDER`.
- **Not possible yet: `braking`.** The training project asks for it in every file. The leg's sensor sits in front of
  the clamp's diode, so it does not see the current that a braking motor gives back. It takes a sensor in the lead of
  the motor itself. The exporter refuses such a run instead of writing a loss that nobody measured.
- The exporter fills in nothing that nobody measured. It marks a file as `synthetic` as soon as one run came from the
  virtual board, and the training project refuses such a file as evidence.
