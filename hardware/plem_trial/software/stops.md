# What the motor gets when something stops

**After every stop the shaft is free.** PLEM ends each stop by switching the drive off, and counts on a brake in the
motor to hold the load. These motors have none.

**In four cases PLEM cannot stop the motor:** its program is killed, the computer freezes, the network cable is out, or
the drive itself has a fault. Then only the drive decides when the torque goes. Its maker has not written that down.
Until the tests at the end of this page have shown it, count on a motor that goes on turning, and keep a hand at the red
button. Only a frozen computer opens the contactor too, and that takes 2 seconds.

**In one case nothing stops although you may expect it:** by angle, PLEM knows the whole move. If the program that asked
for it dies, the motor finishes the move and goes on holding.

Everything here was read in the code of PLEM 0.12.1 or tried on the [simulated line](README.md). No motor has been
connected.

## The two words

PLEM sends each drive a control word in every frame, once a millisecond. While the motor works it is `0x000F`. A stop is
two others: `0x0007` switches the motor off, and once the drive has answered, `0x0006` takes the power stage off too.
What the drive does with `0x0007` is its own setting, object 0x605C: let go at once, or brake first. Our drives come
with 0x10 there, a value that the standard does not have
([P15](premises.md#p15-how-the-drive-brakes-when-it-is-switched-off)). In PLEM's own words: "On that path PLEM does not
slow a moving axis down before the disable. The drive decides how it stops" ([getting-started.md][started], line 474).

[started]: https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/getting-started.md

## Case by case

Each stop goes to **all** motors on the line, whichever of them caused it.

| What happens | What the motor receives, step by step | When `0x0007` goes out | Who ends the torque |
| --- | --- | --- | --- |
| The program asks for a stop, or Ctrl-C in PLEM's terminal | By speed or angle: PLEM slows down at 10 rad/s², waits until the shaft rests, then sends the two words. By torque: the two words at once, out of full torque | when the shaft rests. By torque in the next cycle | PLEM |
| Our program dies, or its commands stay away | By speed or torque: the last command goes on for 50 ms, until PLEM's controller calls it old. After 50 ms more PLEM's loop does the same and sends the words. A shorter gap changes nothing. By angle: the move goes on to its end | after 0.1 s. By angle never | PLEM. By angle nobody |
| A command over the limit | It never reaches the motor. By speed: one frame with 0 rad/s, then the words. By angle: the old target once more, then the words. By torque PLEM cuts it down to the limit and goes on | one cycle after the command | PLEM |
| The motor turns faster than its limit | The words, with a target of 0 | in the cycle that reads it | PLEM |
| Frames get lost for less than 5 ms | Nothing new. The drive keeps its last target, and PLEM does not react. The drive may give up first: to it, 4 missed cycles are an error (its description) | never | nobody, or the drive |
| Frames get lost for longer | Nothing. PLEM decides after 5 ms, but its word needs a frame that arrives | with the first frame that arrives after about 6 ms | the drive, as long as none arrives |
| The network cable is pulled | Drives behind the break: nothing at all. Drives before it: the words | after about 6 ms, before the break only | **the drive** behind the break |
| PLEM is killed | The last target, then no more. The EtherCAT master in the kernel notices the dead program and asks the drives to leave operation | never | **the drive** |
| The computer freezes | The last target, then nothing at all | when it is back: too late | **the drive**, or 2 s later the contactor |
| A drive reports a fault | It has already stopped itself. PLEM leaves it alone: it goes on receiving `0x000F` and, by torque, its last torque. By the standard it ignores both. The other drives get the words | to the others after about 4 ms | **that drive**. PLEM for the others |
| The red button | No word, but no more power for all motors. What is left in the capacitors can last 0.25 s for a motor that only pushes (calculated) | not needed | the contactor |

What each row rests on:

- One cycle: wake up, read the last frame, check, send. A stop that is found goes out in the same or the next frame.
  `drive_loop.cpp:773-949`
- A stop by itself switches every motor off, in the frame that also carries 0 N·m, 0 rad/s or the present angle.
  `brake_logic.hpp:229-238`
- Asked to stop: `drive_host.cpp:136-164`, `drive_loop.cpp:292-362`. If the shaft does not rest within the planned time
  plus 0.5 s, PLEM sends the drive's own quick stop, `0x0002`, and 2 s later takes the voltage away. WIM lists this as
  not seen on hardware yet (`docs/hardware-evidence.md:332`).
- Commands: 50 ms in the controller (`stream_controller.hpp:36-44`) and 50 ms in the loop (`drive_host.hpp:54`).
- Limits: `drive_safety.hpp:51-92`, `drive_loop.cpp:526-567`.
- Lost frames: 5 ms, `drive_loop.hpp:717`.
- A killed program: the kernel closes its files, and the master takes the drives back to its idle state. In IgH 1.6.13:
  `master/cdev.c:167`, `master/module.c:621`, `master/master.c:776`.
- A drive that leaves operation: `drive_loop.cpp:1280-1332`. In a fault its torque target is not renewed:
  `drive_loop.cpp:586-590`, `brake_logic.hpp:395-397`.

## Tried on the simulated line

Milliseconds from the event until `0x0007` was in a frame, for one X4: the middle of five tries, the shortest and the
longest. **They show PLEM and the busy computer used here, not a motor.**

| What was done | By speed, 0.5 rad/s | By angle, 0.1 rad/s | By torque, 1 N·m |
| --- | --- | --- | --- |
| The program asks for a stop | 78 (63 to 82) | 20 (16 to 26) | 2 (1 to 2) |
| Ctrl-C in PLEM's terminal | 68 (64 to 69) | 22 (17 to 25) | 5 (2 to 8) |
| Commands stay away | 98 (96 to 104) | | 98 (94 to 108) |
| No commands for 60 ms | none: it went on working | | none: it went on working |
| Our program is killed during a move | | none: the motor finished the move and held | |
| A command of 3 rad/s, limit 2 | 11 (8 to 24) | | |
| 1 N·m on a free output, limit 2 rad/s | | | 290 (283 to 294) |
| No frames for 20 ms | 22 (21 to 28) | 24 (22 to 29) | 23 (21 to 44) |
| The drive reports a fault | no word to it | no word to it | no word to it |
| PLEM is killed | none | none | none |
| The computer stands still for 0.3 s | after it was back | after it was back | after it was back |

- An empty field was not tried. "Killed during a move" had three tries.
- `0x0006` followed about 3 ms after `0x0007`, now and then 8 ms.
- X4 and X6 on one line gave about the same times, and both got the words in the same frame. With the cable to the X6
  cut, the X4 got them after 6 to 22 ms and the X6 none. With a fault in the X4, the X6 got them after 3 to 4 ms.
- On a free output an X6 is faster than an X4: with 3 N·m it was over the limit after 45 ms (44 to 47). The X4 may be
  faster than shown: the maker's figure for its inertia can be read in two ways, ten times apart.
- In the standstill the simulated drive gave up by itself after the 0.2 s that it was set to. It did not start again
  when PLEM was back.
- After a fault, PLEM needs two resets if the drive restarts: [P11](premises.md#p11-a-fault-reset-restarts-the-drive).
- The simulated drive lets go of the torque in the cycle that brings `0x0007`. That is assumed. It is also part of
  PLEM's process, so it dies with it: "PLEM is killed" shows only that no other word comes.

[stop_times.py](stop_times.py) makes this table again.

## When something else decides

- **The drive's own supervision** decides in the four cases above. What is known: the watchdog is switched on without a
  time, which means 100 ms, and the drive calls 4 missed cycles an error. In the maker's own logs the drives leave
  operation 3 to 4 ms after the program has let go. What the shaft does is not in them
  ([P7](premises.md#p7-the-drive-must-stop-by-itself-when-the-computer-falls-silent)).
- **Another drive** decides when it fails or drops out: then all stop.
- **Friction** decides how long a shaft without torque turns. Calculated for the rig: from 0.5 rad/s an X4 runs on for
  at most about 0.3 s and 0.07 rad, from 2 rad/s for 1.1 s and 1.1 rad. An X6 stops in less than 0.1 s.
- **The time limit from CAN** may decide: our own firmware has written 50 ms into drives that were on the rig
  ([P17](premises.md#p17-our-own-firmware-leaves-a-time-limit-in-the-drive)).
- **The power** ends everything. The contactor opens with the red button, and when the Teensy hangs or loses its USB
  power. A frozen PC is silent to the Teensy too, so the contactor opens 2 seconds later. When only PLEM fails,
  `watch.py` or our program goes on talking, and the contactor stays closed: nothing on the rig knows PLEM.
- **One safety net is missing** compared with CAN. There the Teensy also takes the torque away when somebody presses the
  red button, which helps if the contactor sticks
  ([rig](../../../electrical/rig/README.md#one-contactor-and-what-that-means)). Here it cannot. So look at the voltmeter
  in the door after each stop. If it stays lit, switch OUTPUT of the 48 V supply off.

## Could our own program sit the robot down first?

Only in part. PLEM has a second role for its loop, `Command`, in which another program owns limits, resets and stops
(`drive_loop_config.hpp:91-114`). It checks targets by angle and speed. A program that commands torque leaves the role
empty, and then PLEM checks no limit at all (`drive_loop_config.hpp:70` and `116-119`).

| Cause | As it is, role `Drive` | With `Command` and our own program |
| --- | --- | --- |
| Our program wants to stop | it can move the robot down first and then ask for the stop | the same |
| The commands from above stay away | off after 0.1 s | our program notices and sits down |
| A joint passes its limit, or turns too fast | off at once | our program notices and sits down |
| Our program sends a wrong target | off at once | off at once |
| 5 ms without frames | off | off |
| One drive fails or leaves operation | all off | all off |
| The program or the computer dies | the drives decide | the drives decide |

So a leg that loses one cable, or a robot whose computer hangs, would still fall. Our Teensy sits down in both cases:
when one drive is silent it keeps the other joints damped, and it is another computer than the one that hangs ([its
table](../../../firmware/README.md#what-ends-a-run)). It lets go at once when two drives are silent, when the contactor
opens, when a joint runs away, and when its own program fails.

**How much code.** The role cannot be chosen in a drive file, nor from Python or `plem drive run`: these always take
`Drive` (`drive_host.cpp:86-97`). It needs an own C++ program with its own real-time thread at 1 kHz: bus set-up, watch
over the commands, limits, reset, the sit-down itself, a door to ROS 2. PLEM's own host for the simpler role has 553
lines, its connection to ROS 2 about 1,600, and the tests of the host 1,467. We expect 800 to 1,500 lines and as many of
tests (estimated from that). WIM describes this role as made for its own unpublished robot software
([api-scope.md][scope], line 29): it is tested there, but PLEM's own host does not use it.

[scope]: https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/api-scope.md

## What the tests with a motor must show

First with a free shaft, `csv` at 0.5 rad/s, hand at the red button: `python3 turn.py rig_x4 x4=0.5`. Tape a strip of
paper to the output, 100 mm long, and film it at 240 pictures a second, with the plug or the keyboard in the picture.
Played at 30 a second, 0.12 s take one second and 0.5 s take four. **Judge by the film, not by the screen.** While the
cable is out or PLEM is dead, the numbers on the screen are the last ones that arrived. [turn.py](turn.py) marks them as
old. If only one of two motors is missing, the angle of the other one is old too: PLEM takes angles only from a frame
that all motors have answered (`servo/device.cpp:247-252`). After a stop turn.py goes on sending, so nothing but PLEM
and the drive keeps the motor still.

| | Do this | Good | Stop the trial if |
| --- | --- | --- | --- |
| 1 | Kill the program that sends the speed: `pkill -9 -f turn.py`. Ctrl-C is another case, because it asks PLEM for a stop | slower from 0.1 s on. X4 at rest after 0.5 s at most | it goes on |
| 2 | Pull the network plug out of the adapter plate, outside the yellow tape | it keeps its speed for 0.12 s at most. X4 at rest after 0.5 s at most | it goes on for longer |
| 3 | Plug it in again | nothing moves until reset and release | it starts by itself |
| 4 | `pkill -9 ros2_control` | as 2 | as 2 |
| 5 | `pkill -STOP ros2_control`, a second later `pkill -CONT ros2_control` | as 2 and 3 | as 2 and 3 |
| 6 | X4 and X6 on one line: pull the cable between them | both stop | one goes on |

Then with the output locked on the load cell and 1 N·m, for the X6 `--torque 3`. [record_stop.py](record_stop.py) does
it and says how long the force lasts. It opens the contactor if the force is still there after a second. If samples of
the load cell are missing, it counts the gap as force and says so. The set-up is that of
[measure-delay.md](measure-delay.md).

```bash
python3 record_stop.py rig_x4 x4 cable -o cable/       # it tells you when to pull and when to plug in
python3 record_stop.py rig_x4 x4 kill -o kill/
python3 record_stop.py rig_x4 x4 freeze -o freeze/
```

**The force has to be gone within 0.12 s and must not come back**, else the trial ends here. That is our limit. 0.1 s of
it is the watchdog's own time, and as long as our Teensy waits for a silent computer before it sits down. The rest is
for the drive to react and for the arm: it swings, so the load cell shows the end of the force up to 6 ms late
(calculated).
