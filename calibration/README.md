# Calibration: what was measured on one real machine

One file for each robot, each leg on a stand and each motor rig: `calibration/NAME.yaml`. It holds what no drawing and
no data sheet can tell: which way each motor counts, how much torque an ampere makes, where a joint's zero is.

**Never use the file of another robot.** With a wrong direction or zero a leg runs into its stops with full force.

So your own files stay on your computer: git leaves them alone, and a download never brings a file of somebody else into
this folder. What builders have sent lies in [`measurements/`](../measurements/README.md). `python -m trike_bench share`
puts a copy of yours there. [`template.yaml`](template.yaml) shows the form with invented numbers.

## How a file is made

The tools of [`trike_bench`](../ros2_ws/src/trike_bench) write it. You never type a number into it. If somebody has
changed one by hand all the same, every tool stops before it moves anything and names the line: when a number cannot be
right, and when it differs from the recording that it names.

```bash
export TRIKE_ROBOT=my-rig                 # a name of your own. Without it, add --robot my-rig to every command
python -m trike_bench setup-drive         # begins calibration/my-rig.yaml
```

[Chapter 8](../docs/guide/08-set-up-the-drives.md) and [chapter 9](../docs/guide/09-test-the-motors.md) fill the part
about the motors, [chapter 13](../docs/guide/13-zero-and-test-the-leg.md) the part about the joints. What a line rests
on is always in it: the date, and as `run` the folder in [`bench_data/`](../bench_data) with the recording.

A result that is not good is shown to you, but not written here. Numbers with an `error` lie within it in 95 of 100
cases.

**A new result does not always replace the old one.** The program says so in one line, and the file stays as it was:

- when an old recording that you [work out again](../bench_data/README.md) is older than what stands in the file, or
  older than the run that has taken such a result back,
- when it was made with another program inside the motor,
- when the two contradict each other, so that not even their errors meet. Then something was different: the hole of the
  load line, a screw, the disc, the load cell. Take the test again. It asks what you have changed, and with your answer
  the new number counts.

**What once went wrong stays here** (`troubles`): a motor that did not let go, a clamp that burned nothing, power that did
not go away. Something that works only sometimes is worse than something that is broken. So the next run asks what you
have changed since then. A good run after your answer closes the trouble. A good run without an answer changes nothing:
the motor keeps its first limits, or no fast test begins. `python -m trike_bench report` shows open and closed ones.

**Whose file is it?** Each computer writes a random number of its own into its files and recordings (`made_on`). It
keeps that number in `.this-computer`, beside the files. A file with another number is asked for once, by its name and
its date. Say `y` only if you made it yourself, on another computer, with the very same rig and motors.

**From the rig into the leg:** nothing to copy. When a motor sits in a leg, `direction` and `zero` look for its serial
number in the file of the rig (`motors_from`), take over the newest result of each test, and tell you from which file.
What the rig has taken back since then does not count in the leg any more either, and an open trouble comes along. So
keep the files of the rig and of the leg side by side.

## How it gets onto the board

| | Motor rig | Leg and robot |
| --- | --- | --- |
| Who sends it | every command, as soon as the motor has power | `zero` at its end, and `load` whenever you want |
| How long the board keeps it | until the motor loses its power | in its memory, also without power |
| After flashing the board | nothing to do | `python -m trike_bench load --profile leg`. The board may have forgotten everything |

The board opens a motor's full torque and speed only when its direction, its torque per ampere, the numbers of its
motion mode and, in a leg, its zero are confirmed, and no trouble of this motor is open. Until then every motor turns
with 20 rpm at most. On the rig the board holds an X4 to 3 N·m and an X6 to 6 N·m, in a leg every motor to 3 N·m. A
motor whose name the board does not know counts as an X4, whatever its label says. The tools confirm none of that before
`first_motion` stands in the file.

## What stands in the file

| Part | What it belongs to | When you take it again |
| --- | --- | --- |
| `drives` | one motor, by its serial number. It goes with the motor from the rig into the leg | after a new program inside the motor, or a repair |
| `joints` | one place in the robot, with the motor that sits there | after every change of a motor, a link or a mount, and after a new CAN number |
| `load_cell` | the load cell of the rig | after an overload, or once a year |
| `disc`, `foot_plate` | the steel disc of the rig, the plate under the foot | when somebody changed or moved them |
| `troubles` | what once went wrong with the rig, or, below a motor, with this motor | the programs write it and close it |

After you put another motor into a leg, take `direction` and `zero` again. The board cannot see that a motor was
exchanged: a motor does not tell its serial number.

`synthetic: true` marks a file from the virtual board. A real board refuses it, and the virtual one refuses a real
file, so invented numbers can never reach a motor.

## `direction`

Two signs decide which way a joint moves.

- **`sign`** comes from the design. It is +1 if the motor's output turns with the joint, and −1 if it turns against it,
  because a motor may sit on the left or on the right of its joint. `robot/definition.py` works it out from
  `robot/robot.yaml`. Nobody measures it.
- **`direction`** comes from the motor. It is +1 if the number that the motor reports goes **up** when its output turns
  **anticlockwise**, seen from the output side (the side with the face plate). It is −1 if the number goes down. The
  maker does not say which it is, so we measure it, for every single motor.

Together with the zero they give the joint's angle:

    joint angle = sign × direction × (number from the motor − zero)

It is measured twice:

1. **On the rig**, `python -m trike_bench direction`: the bare motor makes five short turns, in an order that you do
   not know. After each one you say which way it went. One wrong answer and the result does not count. The locked arm
   checks it again: `torque-constant` stops if the arm goes down where it should go up.
2. **In the leg**, `python -m trike_bench direction --profile leg`: the motors stay without torque, and you move each
   joint by hand. This also finds a motor that sits in the wrong place or on the wrong cable.

If the two do not agree, stop. Something is mounted other than the drawing says, or a motor has another serial number
than you think.
