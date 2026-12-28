# How long from a command to the torque?

The robot's own way is computer, USB, Teensy, CAN, drive. PLEM's way is computer, EtherCAT, drive. This page says how to
measure both with the same motor, the same load cell and the same rules. **Nothing has been measured yet.** The program
for PLEM's side is there and has run [against a simulated motor](#tried-with-a-simulated-motor). The one for the CAN
side [belongs to the motor rig](#what-the-can-side-records) and has run against the virtual board.

## The idea

The output is locked on the lever arm of the [motor rig](../../../cad/rig/README.md). A program asks for a small step of
torque, 200 times. The load cell shows when the force arrives.

The difficulty is the clocks: the command is given on the computer, but the load cell hangs on the Teensy. It needs no
wire and no new firmware. While the test runs, the computer asks the Teensy about 50 times a second what time it is. The
Teensy read its clock after the question left and before the answer came. So every question gives a lower and an upper
bound for the difference between the clocks, and thousands of them together a narrow one. The result says how narrow.
[delay.py](delay.py) does this for both ways.

A wire that the computer switches and a free pin of the Teensy reads would not be simpler. An office PC has no such
output. An adapter on USB has a delay of its own that nobody knows, and the Teensy would need new firmware. As a check
of the method it can still be done: the free pins are `teensy_spare` in
[expression.yaml](../../../robot/expression.yaml).

## Do it

You need the rig with the [locked arm](../../../cad/rig/README.md), PLEM on a computer that can keep 1 kHz
([computers.md](computers.md)), and the Teensy on the same computer by USB.

1. Take the two CAN wires of the motor lead off, 713 and 714. The Teensy tells a drive that it does not use to switch
   off, again and again.
2. Limit the torque in the drive by hand, after every power-on:
   [P12](premises.md#p12-nothing-limits-the-torque-in-csv-and-csp).
3. Start the recording. It asks for the rest: START, OUTPUT, and then PLEM.

   ```bash
   python3 record_delay.py rig_x4 x4 -o recording/
   ```

4. When it asks for PLEM, start that in a second terminal, by torque:

   ```bash
   python3 drive_file.py ../drives/rmd_x4.yaml --mode cst -o /tmp/x4_cst.yaml
   plem-drive run /tmp/x4_cst.yaml --unapproved
   ```

5. Do the same over CAN, with the same two torques, on the same computer and the same day.

| Motor | Torques | Why |
| --- | --- | --- |
| X4 | 0.4 and 1.4 N·m, the default | both above the motor's own friction, 0.2 N·m, and inside the drive file's limit of 2 |
| X6 | `--low 2 --high 3` | the same: friction 1.6 N·m, limit 4 |

The motor always pushes the same way, so the play in the joints stays closed. The rig's page asks for 2 N·m or more for
that, which the X4's drive file does not allow. So compare how fast the arm swings after a step in both recordings: if
it is the same, the play does not matter. If the red button is pressed, the contactor opens or a housing gets warmer
than 50 °C, the program stops the motor. `python3 delay.py recording/` shows the result again.

## Read the result

| Row | PLEM | CAN |
| --- | --- | --- |
| program to cable | ROS 2, then the wait for the next bus cycle: 0 to 1 ms, on average 0.5 | USB, then the wait for the Teensy's next cycle: 0 to 2 ms, on average 1 |
| cable to the drive's own report | The drive takes the torque at its next pulse, 0.4 ms after PLEM's cycle begins. Then it regulates. PLEM reads the report in the next cycle | The drive answers each order. The Teensy reads the answer in the same or the next cycle |
| cable to load cell, 10 % | the same, without the wait for the report, until the torque begins | the order needs about 0.1 ms on the cable |
| cable to load cell, 50 % | also how fast the torque rises | the same |
| **program to load cell** | **everything. Compare this row** | **everything** |

What of it is what:

- **ROS 2** is "program to cable" less the wait of 0.5 ms.
- **PLEM's own loop** needs about 12 µs from its wake-up to the frame, measured by WIM on the AGX Orin
  ([hardware-evidence.md][evidence]). Here the wake-up counts as the moment of sending.
- **The bus** is negligible: the frame for two drives is on the cable for less than 0.02 ms (calculated).
- **The drive** is the rest of "cable to load cell".
- **The rig** is in it too, on both ways alike. The arm gives way: 0.072 ÷ f until 10 % have arrived, where f is the
  frequency at which it swings, 0.4 to 1.8 ms ([rig](../../../cad/rig/README.md#delay)). The load cell's converter
  averages over 0.5 ms, which adds about 0.25 ms.

Differences below about 0.3 ms cannot be seen: that is what the rig allows (estimated on its page). The program also
says how well the clocks were known. On the busy computer used here it was 0.25 to 0.45 ms, at worst. A step without
samples of the load cell where the force rises is left out, and the program says how many those were.

[evidence]: https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/hardware-evidence.md

## Tried with a simulated motor

200 steps, with PLEM on the [simulated line](README.md) and a simulated Teensy, on a computer that was busy with other
work and had no real-time kernel. **These times say nothing about a motor.** They show that the method finds what was
built in, in ms:

| | Built in | Found: middle (5 % to 95 %) |
| --- | --- | --- |
| cable to load cell, 10 % | 0.75 | 0.66 (0.36 to 1.54) |
| cable to load cell, 50 % | 1.05 | 1.11 (0.82 to 1.94) |
| program to cable | nothing: this is ROS 2 and PLEM on that computer | 4.2 (1.4 to 17.9) |

Every step could be read, and the recording holds every bus cycle. The clocks were known within 0.25 ms, although the
simulated Teensy's clock runs fast and jumps to 0 in the middle.

The last row is a warning: on a busy computer most of the delay comes before the cable, and it varies most there. So
measure on the computer that is meant for the work, and write down its kernel and what else ran on it.

To repeat it, see [README.md](README.md#try-it). [test_software.py](test_software.py) does it with 60 steps.

## What the CAN side records

The Teensy must drive the motor for it, armed, with its own limits. So that program belongs to the rig: `python -m
trike_bench delay`, in [chapter 9](../../../docs/guide/09-test-the-motors.md#how-long-until-the-torque-arrives). It
writes the same four tables, so [delay.py](delay.py) can judge its recording as it is:

| Table | What goes in | Where it comes from ([LINK.md](../../../firmware/LINK.md)) |
| --- | --- | --- |
| `steps.csv` | the time just before the new torque goes to the USB port, the old and the new torque | the program itself, `time.monotonic_ns()` |
| `frames.csv` | one row for each `Status`: when the last command left, its torque, the torque last reported | `sent_us`, `target_torque` and `torque` of the motor's slot. `BoardClock` turns the time into the computer's |
| `cell.csv` | every sample of the load cell with the board's time | `load_cell`, `load_cell_us`, `load_cell_period_us`, as in [rig_board.py](rig_board.py) |
| `clock.csv` | question sent, board's time, answer received, about 50 times a second | `Hello` and `Identity`, as in rig_board.py |
