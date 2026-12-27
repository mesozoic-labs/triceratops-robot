# Firmware

The program for the Teensy 4.1 that sits between the computer and the motors. 500 times a second it tells 1 to 12 drives
what to do, reads what they did, and makes sure that a mistake, a broken wire or a crash ends with a robot that sits
down.

**It has run on PCs and in an emulated chip only, never on a real Teensy and never with a real drive.** The last
chapter says [what is tested and what is not](#tested-and-not-tested).

| Here | What it is |
| --- | --- |
| [`core/`](core/) | Every decision: the drives' protocol, states, checks, limits, faults, calibration, geometry of the legs. Plain C++17, so the same code runs on the Teensy, in the virtual board and in the tests |
| [`teensy/`](teensy/) | What only the chip can do: three CAN buses, USB, sensors, memory, watchdog |
| [`sim/`](sim/) | The virtual board: drives, legs and a power supply that exist only in a PC, around the real `core/` |
| [`tests/`](tests/) | The tests, for the PC and for the finished image |
| [`check_board.py`](check_board.py) | Asks a board how it is, what it sees and which drives answer. Nothing moves |
| [`LINK.md`](LINK.md) | Every message between the computer and the board |
| [`head/`](head/) | Another program with a build of its own, for the board in the robot's head. This page is not about it |

To put it on a Teensy, follow [chapter 7 of the guide](../docs/guide/07-flash-the-teensy.md).

## Try it without any hardware

The virtual board behaves like a Teensy with motors on it. It needs Linux or macOS, CMake and a C++ compiler. On Windows
use WSL.

```bash
firmware/start_virtual_board.sh --profile leg
```

The first start takes about half a minute, because it builds the program. Then open a second terminal:

```bash
python3 firmware/check_board.py
```

```text
Port             VIRTUAL board at /tmp/trike_board
Board            VIRTUAL board, firmware virtual board
Configuration    0x12345678, the same as here
Running for      25 s, started by POWER
Control cycles   500 per second, the longest took 0 us
State            SETUP
Warnings         none
Stop requested   yes
Contactor        open, permit no
...
```

"The same as here" is what counts. The number itself is a fingerprint of `robot.yaml` and `link.yaml`: it changes with
every edit of them, as soon as `python3 robot/generate.py` has run. Without that no build starts.

Everything that talks to the real board talks to this one in the same way: it opens `/tmp/trike_board` instead of
`/dev/ttyACM0`. [More about the virtual board](#the-virtual-board).

## What it does

The computer sends a target for every joint, normally 100 times a second. The board draws a line from one target to the
next, keeps it inside the limits, and gives every drive a new order 500 times a second. After each cycle it sends the
computer a `Status`: angles, speeds, torques, temperatures, sensors, faults, the time of every order and every answer,
the missed answers of each drive and the load of each bus.

```mermaid
stateDiagram-v2
    [*] --> SETUP : power on, reset
    SETUP --> OFF : SelectProfile
    OFF --> ARMING : ARM, all checks passed
    OFF --> FAULT : hard fault
    ARMING --> ACTIVE : stiff, quiet commands arrive
    ARMING --> SITTING : SIT, gentle fault
    ACTIVE --> SITTING : SIT, gentle fault
    ACTIVE --> FAULT : hard fault
    SITTING --> FAULT : 1 s after a fault
    SITTING --> OFF : 1 s after SIT
    FAULT --> OFF : CLEAR
```

| State | The drives | Permit for the contactor | Lights |
| --- | --- | --- | --- |
| SETUP | get nothing at all | no | green blinks |
| OFF | limp. The board asks for their angle 94 times and for their condition 16 times a second | yes, as long as the computer says something now and then. After a start, a fault or a silence first the contactor must have been seen open, and 0.3 s must have passed | green |
| ARMING | hold their place, while the stiffness grows from zero | yes | red |
| ACTIVE | follow the computer | yes | red and green |
| SITTING | brake softly, like a door closer. The robot sinks | yes | red |
| FAULT | limp | no, so the contactor opens | red blinks |

A hard fault leads to FAULT from every state but SETUP. `LIMP` leads from every armed state straight to OFF, or to FAULT
if something was wrong: the drives go limp and the robot drops. Calibration, `DriveAccess` and saving work in OFF only,
and only when every drive has confirmed that it let go.

**After a stop or a fault nothing starts by itself.** Somebody has to release the stop, send `CLEAR`, press START and
send `ARM`. Then every joint holds the place where it is. No program can do without the hand at START: once the board
has taken its permit back, it gives it again only after the contactor has been open for 20 ms, and never within 0.3 s.

### What ARM checks

ARM is refused, with the reason, unless all of this is true:

- The computer and the board were built from the same `robot.yaml` and `link.yaml`. This is checked before, with
  `SelectProfile`. Nothing can be built after an edit of these files until `robot/generate.py` has run.
- Nobody asks for a stop, and the contactor is closed. Somebody has pressed START since the board last took its permit
  back.
- The power went when the contactor opened for the last time: the bus fell below 40.0 V (`bus_voltage.min`). And while
  the contactor was open, the bus never had more than that for 2 s. Otherwise a wire leads around the contactor, no
  stop button can cut the power, and the reason is `CONTACTOR_STUCK`. The board cannot cut this power either.
- The bus has 40.0 V (`bus_voltage.min`) to 52.5 V (`bus_voltage.clamp`), and every drive measures the same within 4 V.
- Every drive of the profile answers, is the right model, reports no error and is colder than 85 °C
  (`temperature_c.limit`).
- No two motors have the same CAN ID. Two answers to one question, several times in a row, show it (`SAME_ID`). On a
  real line two equal IDs can also disturb each other so much that nobody understands anything. So connect a new motor
  alone until it has its own ID: they all come with 1.
- On the leg and the robot: every joint has a zero and a confirmed direction and is not past its stops (`hard_deg`),
  and no front leg lies against a hind leg.
- Every drive has confirmed that it will switch itself off 0.05 s (`drive_timeout`) after the last command. The board
  tells it so once each time it gets power, but not in its first half second. A drive writes this into its ROM and may
  be deaf meanwhile, so the board waits up to 0.3 s until it answers again.
- Where the drive's motion mode is in use, both ways in which a drive reports its angle agree, and the drive's own zero
  is less than about 10.5 rad away from the joint's. The motion mode reaches only two turns either way.

Then the board holds every joint and raises the stiffness over 0.5 s (`gain_ramp_time`). It becomes ACTIVE only if the
first command is quiet, because somebody may still have a hand at the joint. For every drive that means:

- the target is within 0.15 rad of the joint, and the speed is at most 20 rpm (`bringup_limits.speed_rpm`);
- the torque is at most 3.0 N·m (`bringup_limits.torque`), and for an X6 on the motor rig 6.0 N·m
  (`limits.first_torque.X6`). In SPEED and POSITION this is the torque that the command allows. 0 allows everything, so
  it is not quiet.

A louder first command is a gentle fault, `BAD_COMMAND`. The following ones may be as loud as the limits allow.

## Safety

### What ends a run

After a gentle fault the board **sits**: SITTING for 1.0 s (`sit_time`), then FAULT. After a hard fault it **cuts**:
limp drives and FAULT at once.

| What happens | The board | It notices after |
| --- | --- | --- |
| Somebody presses a stop, or a wire of the stop line breaks | sits | 4 ms |
| The computer is silent | sits | 0.1 s (`host_timeout`) |
| The computer has said nothing at all while the drives are off: it hangs, or its program was killed | takes its permit back, so the contactor opens. This is no fault. The next message gives the permit back, and a person presses START | what the program asked for as `silence`, 10 s (`host_gone`) at most |
| A command contains no number, nonsense or a torque limit below zero, or the first one after ARM is not [quiet](#what-arm-checks) | sits, and does not follow it | at once |
| One drive does not answer, or it answers questions but takes no orders, and others are left to sit down with | sits with the others. A drive that takes no orders goes on with its last one, so it is told to let go (0x80) | 0.02 s (`drive_stale`) |
| Two or more drives do not answer, or the only one that works. **On the motor rig that is every lost drive.** | cuts, so the contactor opens. Nobody else could brake that motor | 0.02 s (`drive_stale`) |
| A drive obeys, but no longer tells its angle | sits | 0.02 s (`drive_stale`) |
| An angle does not change as fast as the drive says that it turns: it is frozen, or this firmware reads the scale or the sign of the speed wrongly | sits, but lets this drive go: braking by a wrong speed is pushing. In the simulation an X4 on the motor rig then ran on for up to 5 rad. **If that comes as soon as the first real motor turns, our idea of its speed is wrong, not the motor.** With a wrong sign it can also be `OVERSPEED` | after 0.1 to 0.5 rad on the wrong way |
| A drive goes on answering, but does not confirm that it let go (0x80): in OFF, or after it has taken no orders. It may still push | cuts, in OFF too | 0.1 s |
| A drive reports an error or 85 °C (`temperature_c.limit`) | sits | 0.16 s at most |
| The bus falls below 40.0 V (`bus_voltage.min`) | sits | 20 ms |
| The bus rises above 54.0 V (`bus_voltage.trip`) | cuts, in OFF too | 4 ms |
| The contactor opens | cuts | 4 ms |
| The contactor still reads as closed after a stop. The line of the motor rig reads "closed" without its 24 V too, so there the bus must also have more than 40.0 V (`bus_voltage.min`) | cuts, takes its permit back and stops its heartbeat. `CLEAR` is refused until the contactor has opened. The stop circuit, the contactor or its feedback is broken, so switch the supply off and find out | 2 s |
| The same after the board has taken its permit back, or after it has started | the same | 0.3 s |
| Leg and robot, with a complete calibration: a stiff joint stays more than 0.15 rad (`blocked_joint.angle`) from its target and comes no nearer, although its motor gives half of its torque limit or more. Something holds it, it carries too much, or its zero belongs to another drive. A proposal, not tried on hardware | sits | 0.5 s (`blocked_joint.time`) |
| A joint passes its `stop_deg`, or two legs come closer than 95 mm | sits | 2 ms |
| A joint turns 1.5 times as fast as allowed | cuts | 4 ms |
| An angle jumps, a sensor contradicts the drives, or a drive no longer tells how warm it is | sits | 2 ms, 0.5 s, 1 s |
| A CAN controller switches itself off, after a short on the bus | cuts | 2 ms |
| Five control cycles are missed within about 0.1 s | cuts | at the fifth |
| The board finds an order of its own that breaks a limit | cuts, before the order is sent | at once |

**What the blocked joint does not show:** a wrong zero that keeps the joint less than 0.15 rad from its target, or that
costs less than half of the torque. In our simulation of a leg with another drive's zero, 19 of 87 armed runs pressed a
joint into its stop, 15 of them unnoticed, with up to 12.7 N·m. So look at every joint before its first move: does it
stand where the computer says?

**What nobody notices on the motor rig:** a drive that obeys, but answers for ever with the same angle and the speed
zero. A locked arm looks just like that, so the board cannot tell. A free motor then turns on until somebody presses
the stop button. Keep a hand at it. A calibrated leg stops, in the simulation within 0.8 s, because the joint does not
follow. A leg that is not calibrated yet does not notice it either: it can press that joint into its stop with
3.0 N·m (`bringup_limits.torque`).

### How the robot sits down

SITTING only brakes. Every joint gets a damping of 2.0 N·m·s/rad (`gains.damp.kd`) and no target. After 1.0 s
(`sit_time`) the motors let go, whether the robot is down or not. In a physics simulation of a robot of 21 kg, with a
stiff trunk and the legs of [`robot/bodies.yaml`](../robot/bodies.yaml), somebody pressed the stop 74 times while it
stood in a stance drawn at random. The normal height of the body is 0.32 m (`chassis.origin_height`).

| Height before | Runs | Not down yet when the motors let go | What was left to fall: middle, most | Fastest in that rest |
| --- | --- | --- | --- | --- |
| below 0.31 m | 40 | 6 | 4 mm, 17 mm | 0.12 m/s |
| 0.31 to 0.34 m | 15 | 4 | 6 mm, 23 mm | 0.20 m/s |
| above 0.34 m | 19 | 15 | 27 mm, 75 mm | 0.51 m/s |

So it is soft from a normal stance. From a high or an odd one, **the last piece is a drop of some centimeters,** and
joints reach their rubber stops with up to 7 rad/s. [What a better way of sitting needs](#open-points) comes with the
design of the trunk.

### If the board itself fails

None of this needs a working program. The hardware stop chain of the leg and the robot is described in
[`electrical/stop_circuit.md`](../electrical/stop_circuit.md). The motor rig has no supervisor board: if the program
hangs there, the drives switch themselves off, and the contactor opens when the watchdog restarts the chip.

| What fails | What happens |
| --- | --- |
| The control loop hangs | The drives get no commands and switch themselves off after 0.05 s (`drive_timeout`). The heartbeat stops, so the supervisor board opens the contactor within 0.23 s. After 1 s the chip's watchdog restarts the board |
| The program crashes | the same |
| The board restarts, or its supply dips | Its outputs fall at once, so the permit is gone. The drives switch themselves off. The board starts in SETUP and sends nothing |
| The USB cable comes off, or the computer hangs | The board sits down, as for a silent computer, and the contactor opens. If the drives were off already, it opens after 10 s (`host_gone`) at most. The board of the motor rig gets its power over this cable: when it comes off, the board goes dark and the contactor opens at once |
| The power stays on although the board has taken its permit back: a wire touches 5 V, or a relay sticks | The board notices after 0.3 s and stops its heartbeat as well. The supervisor board needs both signals. If that does not help either, and on the motor rig, which has no supervisor board, the stop button and the supply's switch are left |
| The CAN cable comes off | The drives switch themselves off. The board notices, cuts and takes the permit back |
| The brake clamp of the motor rig is dead | **This program cannot save the motor.** A motor that brakes lifts the bus from 48 V to 55 V within a few milliseconds, because the rig stores little energy (0.83 mF). `BUS_OVERVOLTAGE` at 54 V then comes too late: in the simulation the bus reached 63 V. Only [the first braking](../electrical/rig/README.md#the-first-braking), in small steps, shows that the clamp works |
| A CAN bus is blocked for a moment | Orders that could not leave in time are thrown away. An old order never reaches a drive later |
| The board's microsecond clock starts again at zero, every 71 minutes | Nothing. Tested |

**The one thing nobody has seen yet is a real drive that switches itself off.** The maker's manual promises it.
`TEST_TIMEOUT` on the motor rig proves it, before a drive goes into a leg. Do not skip it.

### If a signal is not wired

| Not connected | What the board does |
| --- | --- |
| Stop line (`stop_request_n`, pin 2) or contactor feedback (`contactor_feedback_n`, pin 3) | reads "stop" or "contactor open". ARM is refused |
| Bus voltage (`bus_voltage`, pin 14) | reads 0 V, or nonsense that does not fit what the drives measure. ARM is refused |
| Bus current (`bus_current`, pin 15) | Only reports it, nothing depends on it. If the pin is tied to 0 V, the value is "none" (NaN) |
| Heartbeat (`supervisor_heartbeat`, pin 4) | Nothing. But a program that hangs then loses its permit only when the watchdog restarts the chip, after 1 s. Until then only the drives' own timeout protects you |
| Permit (`contactor_permit`, pin 5) | Nothing. The contactor cannot close, or, if the circuit has no input for it, a fault no longer opens it |
| Load cell or thermistors | "none" (NaN). An open thermistor input must be tied to 3.3 V, or it shows random values |
| Fan and lights | Nothing |
| A drive | It never comes online. ARM is refused, except for the second drive of the profile `bench` |

## Limits

Whatever the computer sends, no order to a drive goes beyond these. The board decodes each frame again before it leaves
and compares.

| Limit | How |
| --- | --- |
| Place | Targets stay inside `soft_deg`. Close to it a joint may only be as fast as it can still brake with 50 rad/s² |
| Speed | `speed_limit_rpm` of the drive. From half of that on, less and less torque is allowed along the motion, and none at the limit. A joint of a leg that goes faster all the same, because the leg falls, is braked |
| Torque | `torque_limit` of the joint |
| Torque on the motor rig | What the rig's parts were calculated for: 21.0 N·m (`limits.torque.X4`) and 37.8 N·m (`limits.torque.X6`). It may jump by 8.0 N·m (`limits.jump.X4`) or 15.0 N·m (`limits.jump.X6`). Beyond that it grows only so fast that zero to full takes 0.2 s (`limits.rise_time`). It may always fall at once |
| New drives | Until zero, direction, torque scale and motion mode are all confirmed, a drive gets 3.0 N·m (`bringup_limits.torque`) and 20 rpm (`bringup_limits.speed_rpm`) at most. On the motor rig an X6 gets 6.0 N·m (`limits.first_torque.X6`), because it may need 2 N·m only to turn its own gear. An X4 gets 3.0 N·m (`limits.first_torque.X4`) there too, and so does a model that the board does not know |
| Stiffness | kp 500 (`gains.walk.kp`), kd 5 (`gains.walk.kd`). While the motion mode is locked: kp 150 (`gains.stand.kp`), kd 2, because then every correction takes about 3 ms |
| Legs | Targets never bring a front and a hind leg closer than 0.11 m (`leg_clash_guard.min_distance`), measured from the side between the lines from knee to ankle. They approach that only as fast as the legs can still brake. Closer than that, torque and speed commands fade away and damping takes over |
| Kinds of command | The leg and the robot take only IDLE and IMPEDANCE. TORQUE, SPEED and POSITION exist in the profile `bench` |

When the board had to change something, a warning in `Status` names it: `POSITION_CLAMPED`, `SPEED_CLAMPED`,
`TORQUE_CLAMPED`, `GAINS_CLAMPED`, `LEG_GUARD`, `LOW_LIMITS`.

How well the limits hold, from the simulation:

- **Joints with stiffness stay off their stops, and legs off each other.** The targets of all twelve joints were thrown
  from end to end, two to ten times a second, with kp 300 and 500. In 1,800 runs of 6 s no joint passed its stop and no
  legs touched. The closest that two legs came was 108 mm. They touch at 95 mm.
- **Joints without stiffness can pass their stop,** and then the robot sits down. A torque alone goes on pushing, and so
  does the weight of the leg. The board brakes when a joint would pass its soft limit within 0.07 s. So after a push of
  10 N·m it arrives there with 2.2 rad/s at most, not with 8 to 9 rad/s. After 21 N·m, the full torque, it is 4.4 rad/s,
  and 6.1 rad/s if the command asks for a speed in the same direction too. In 1,200 runs with random torques and speeds
  no legs touched, but every run ended on a stop.
- **For 2 ms a joint can get up to 1.5 times its torque limit.** In the motion mode a drive goes on by itself between
  two orders, and its damping works on the speed of the moment. It takes a blow, or a computer that throws a light joint
  back and forth.
- **While the robot sits down, the leg guard is off.** The legs are only damped then, so a hand between them can push
  them apart.
- **On the motor rig the arm feels a little more than the motor gives,** because it swings on after every change. With
  the hardest commands of our tests the X4's arm felt 24.5 N·m and the X6's 47.9 N·m. Their parts were calculated for
  twice the allowed torque, so 42 and 75.6 N·m. **What the board cannot prevent is shaking:** a program that turns the
  torque round in step with the arm's own swing builds it up, although each blow is small. In the simulation 8 N·m
  became 28 N·m, 57 times a second, and 15 N·m became 65 N·m, 45 times a second. How long the real arm swings on is not
  known before the test `delay` of [chapter 9](../docs/guide/09-test-the-motors.md) has measured it. Until then no
  program may turn the torque round more often than every 0.3 s while the arm is locked. In the motion mode the drive
  also goes on by itself between two orders, as on the leg.

## How a joint gets its torque

A target is a place, a speed, a torque and two gains: torque = kp × (place − actual) + kd × (speed − actual) + torque.
There are two ways to compute it.

1. **In the drive.** Its "motion mode" does it thousands of times a second. The manual gives two different scalings for
   the numbers in these messages, so with the wrong one a gentle motion could become a violent one. The mode stays
   locked until the motor rig has measured which scaling is true and the calibration says so (`MOTION_CONFIRMED`).
2. **On the board,** until then. The board asks the drive for its angle (0x92), computes the torque and sends it as a
   current (0xA1).

| Drives on one bus | Torque orders | Angles | The bus is busy |
| --- | --- | --- | --- |
| 1, on the board | 500 per second | 500 per second | 27 % |
| 2, on the board | 500 per second | 500 per second | 50 % |
| 3, on the board: the leg | 500 per second | 250 per second | 56 % |
| 4, on the board: each bus of the robot | 500 per second | 250 per second | 74 % |
| 1, in the drive | 500 per second | 500 per second | 15 % |
| 2, in the drive | 500 per second | 500 per second | 25 % |
| 3, in the drive: the leg | 500 per second | 500 per second | 37 % |
| 4, in the drive: each bus of the robot | 500 per second | 500 per second | 49 % |

The numbers come from a simulation that counts every bit of every frame. A real drive takes a moment to answer. How long
is not in the manual: the motor rig will show it.

## The virtual board

```bash
firmware/start_virtual_board.sh --help                          # every option
firmware/start_virtual_board.sh --profile leg --calibrated      # a leg that is ready to arm
firmware/start_virtual_board.sh --profile bench --setup arm     # a motor pushes against a load cell
firmware/start_virtual_board.sh --profile robot --seed 7        # another robot: other zeros and directions
```

It runs the real `Controller` from `core/` in real time. Around it are:

- **Virtual drives** that speak the maker's protocol byte by byte, with its quirks: silent without power, limp after the
  timeout, errors that stay until a restart, a temperature that rises, an angle that forgets whole turns, coarse
  1-degree angles in some answers, deaf for a moment while it writes its ROM. Zero, direction, scaling of the motion
  mode, inertia, friction and the way in which it tells its name are drawn at random. `--seed` draws others.
- **Joints** with inertia, friction, gravity, rubber stops and a plate under the foot, or the setups of the motor rig: a
  locked arm on the load cell (`--setup arm`), a disc (`disc`), a brake on the load cell (`brake`) and a free output
  (`free`). Two drives face to face are `coupled`. The legs weigh what [`robot/bodies.yaml`](../robot/bodies.yaml) says.
- **The electrical box:** contactor, START, emergency stop, supply, brake resistor. The profiles `leg` and `robot` have
  the box of the leg: a supervisor board that watches the heartbeat, and a stop relay. After a red button it cuts the
  power at once for `leg`, as on the leg's stand, and 1.5 s later for `robot`, which sits down first (`--stop-delay`
  sets another time). The profile `bench` has the box of the motor rig, without both. Rig and leg have a load cell and
  thermistors, leg and robot a sensor for the bus current.

A virtual person presses START whenever that is possible. To do it yourself, use `--start-by-hand`.

Type a command into its terminal, or send it from another one: `echo stop > /tmp/trike_board.control`

| Command | What happens |
| --- | --- |
| `stop`, `release` | somebody presses the emergency stop, and pulls it out again |
| `start` | somebody presses START |
| `guard open`, `guard close` | the same with the door of the guard |
| `contactor open`, `contactor weld`, `contactor free` | the contactor falls off, its contacts are welded, it works again |
| `bypass on`, `bypass off` | a wire leads around the contactor, so no stop button cuts the power |
| `relay 1.5` | the stop relay of leg or robot now waits 1.5 s after a red button. `relay 0`: it does not wait |
| `supply off`, `supply on` | the switch OUTPUT of the 48 V supply |
| `adapter off`, `adapter on` | the 24 V adapter of the motor rig. Without it the board reads "stop" and "closed", because two relays turn these signals round |
| `permit stuck`, `permit free` | the permit's wire touches 5 V, so the board can no longer take the permit back |
| `unplug 8`, `plug 8` | the plug of the drive with CAN ID 8 |
| `mute 8`, `unmute 8` | only the CAN wire of drive 8: it has power, but hears nothing and says nothing |
| `heat 7 90` | drive 7 is 90 °C hot |
| `error 9 2` | drive 9 reports the error bits 0x2, a stall |
| `timeout 9 fails` | drive 9 does not switch itself off when the commands stop |
| `id 1 7` | drive 1 now has the CAN ID 7. A new drive has ID 1 |
| `voltage 54.5`, `voltage normal` | the bus |
| `sensor 30`, `sensor nan`, `sensor normal` | what the board measures of it |
| `loss 0.05` | 5 % of the drives' answers get lost |
| `bus 0 off`, `bus 0 on` | the CAN controller of bus 0 gives up |
| `hang 0.5` | the control loop stops for 0.5 s |
| `reboot` | the board restarts |
| `usb out`, `usb in` | the USB cable. The board of the motor rig gets its power from it and goes dark |
| `hand rl_pitch 20`, `hand rl_pitch off` | a hand pulls the joint to 20 degrees |
| `pin rl_pitch in`, `pin all out` | a pin blocks the joint |
| `plate -0.31`, `plate none` | a plate under the foot, 0.31 m below the chassis origin. The floor would be 0.32 m (`chassis.origin_height`) below it. The load cell carries the plate |
| `brake 8` | the brake of `--setup brake` holds with 8 N·m |
| `truth` | what the drives are really like, for checking an analysis |
| `status`, `help`, `quit` | one line about now, the list of commands, the end |

**Practice the motor rig's test of the day** ([chapter 5](../docs/guide/05-wire-the-rig.md)): start the board with
`--profile bench --setup arm --missing 2 --start-by-hand`, and run this in a second terminal:

```bash
python3 electrical/rig/watch.py test /tmp/trike_board
```

Its first line must say `VIRTUAL board`. The port behind the command makes sure of that even if the real board is
plugged in. Whatever the program asks your hands to do, type into the first terminal: `supply off`, `start`,
`supply on`, `stop`, `release`.

It cannot show what the real drives do beyond their manual. Times to start, to answer and to write the ROM, warming up,
friction and inertias are estimates.

## Build and test

All commands run in this folder, `firmware/`. They need CMake 3.25 or newer. Ubuntu 24.04 has everything. The first line
fetches the list of packages, which a new Ubuntu does not have:

```bash
sudo apt update
# for the PC
sudo apt install build-essential cmake git python3
# for the Teensy as well
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib teensy-loader-cli
```

| Command | What it does |
| --- | --- |
| `cmake --workflow --preset host` | builds the library, the virtual board and the tests, and runs the tests. A good minute after the first time |
| `cmake --workflow --preset sanitize` | the same with every memory access and every calculation checked |
| `cmake --workflow --preset teensy` | builds `build/teensy/trike.hex`, reports its size, and starts it in an emulated Teensy |
| `cmake --build --preset flash` | writes it into the Teensy. On Windows use the [Teensy Loader](../docs/guide/07-flash-the-teensy.md#other-computers) |

The first build for the Teensy fetches the Teensy's own libraries from GitHub, at fixed commits. The test in the
emulated Teensy needs two Python packages. Without them it says `Skipped`:

```bash
sudo apt install python3-venv
python3 -m venv ~/teensy-test && source ~/teensy-test/bin/activate
pip install unicorn pyyaml
cmake --fresh --preset teensy && cmake --workflow --preset teensy
```

Warnings count as errors. If a newer compiler than ours warns of something, this builds anyway:

```bash
cmake --preset host -DCMAKE_COMPILE_WARNING_AS_ERROR=OFF && cmake --build --preset host && ctest --preset host
```

The tests also run one by one: `build/host/tests/trike_tests --list-test-cases`, then `-tc="*clock*"`. The search for a
command that breaks a limit takes other random numbers with `TRIKE_SEED=5` in front.

### Size and speed of the image

| | Used | There is |
| --- | --- | --- |
| Flash memory | 92 KB | 7,936 KB |
| Fast memory (RAM1): program and variables | 129 KB, plus the stack | 512 KB |
| Slow memory (RAM2) | 12 KB | 512 KB |
| Computing time of one cycle with 12 drives | 0.45 ms at most, calculated | 2 ms |

The computing time is calculated, not measured: the emulated chip counted 107,000 instructions and 229 accesses to slow
registers in the longest cycle. With a cautious 2 clocks for each instruction, up to 28 for a division and 50 for each
access that is 0.39 ms at 600 MHz, plus 0.06 ms for the analog inputs. A real board measures its own time. `Status`
holds two parts of it: how late the work of a cycle began, because USB and CAN are read first (`loop_late_us`), and how
long it took (`loop_time_us`). Only the sum counts, and `check_board.py` shows the largest.

## Change something

| To change | Do this |
| --- | --- |
| A limit, a gain, a time, a CAN ID, a pin | Edit [`robot/robot.yaml`](../robot/robot.yaml), run `python3 robot/generate.py`, run the tests, build, flash. It needs `sudo apt install python3-yaml`. If you forget it, the build stops and says so. The tests take their numbers from there too. They fail if the new ones do not fit together, and `documents` names every text that still says the old number. The computer needs the same version: a board with another configuration refuses every profile |
| A message, a fault, a warning | Edit [`robot/link.yaml`](../robot/link.yaml), then the same |
| Behavior | Edit `core/`. Write the test first: the files in `tests/` read like a list of what the board promises. Then run all three workflows |
| How a virtual drive behaves, after a real one did something else | Edit `sim/virtual_drive.cpp`, and add the observation to `tests/test_sim.cpp` |
| What the virtual legs weigh, after a new design | Nothing to write: `python3 robot/generate.py` takes the masses from [`robot/bodies.yaml`](../robot/bodies.yaml). Then run the tests |
| The format of the code | `clang-format -i <the files you changed>`, version 18 |

Rules of `core/`: no Arduino, no memory from the heap after the start, no exceptions, no waiting. Everything outside
comes in through `Inputs` and goes out through `Board` ([`board.hpp`](core/include/trike/board.hpp)).

To use the link in another C++ program, as the ROS 2 driver does:

```cmake
add_subdirectory(<repository>/firmware/core trike_core)
target_link_libraries(my_program PRIVATE trike_core)
```

In Python, [`check_board.py`](check_board.py) is the smallest program that talks to the board, and
[`tests/python_host.py`](tests/python_host.py) arms it and streams commands. [`LINK.md`](LINK.md) describes every
message. What such a program does, in this order:

1. Open the port for itself alone, in raw mode, and write one zero byte. The byte ends what another program may have
   left unfinished. Two programs on one port would steer the motor in turns, and the board cannot tell them apart. Our
   tools lock it with `flock`, as pyserial does with `exclusive=True`, and say so if somebody else has it.
2. Send `Hello`, and ignore everything until the `Identity` comes. What arrives before it may be old.
3. Compare `config_hash` and send `SelectProfile`. Set its `silence` to 20, and from then on say something at least
   twice a second, also while you wait for a person. `Hello` will do. If the program dies or the computer freezes while
   the drives are off, the board takes its permit back 2 s later. A program that does not ask gets 10 s (`host_gone`).
   The answer `WRONG_STATE` shortly after a run means that a drive has not confirmed yet that it let go. Ask again.
   After 0.1 s the board knows whether it does.
4. Ask a person to press START, wait until the contactor is closed, nobody requests a stop, and every drive is `ONLINE`
   and `MODEL_MATCHES`. START does nothing in the first 0.3 s after the board has started or has taken its permit back.
5. Send `ARM`. When the state becomes `ARMING`, start a stream of `Command` at 100 Hz (`host_hz`) whose first targets
   are the angles of that moment. The first one that counts must be [quiet](#what-arm-checks). In `ACTIVE` the board
   follows the stream. It draws a line over the time from one command to the next, so a stream that is much faster than
   100 Hz makes a joint lag, and at 500 Hz it stands still.
6. If a message gets no `Ack`, send it again. An `Ack` can take 1 s, for `SAVE_CALIBRATION` 3 s. The board sends each
   one only once, and it is lost if the computer has not read the port for a while.
7. After a fault read `Status.faults` and show them **before** sending `CLEAR`, which deletes them. Then go back to
   step 4: only START brings the power back.

## Tested, and not tested

| Tested on a PC | How |
| --- | --- |
| Every message to and from the drives | against the worked examples in the maker's manual |
| Every state, every refusal, every fault | each in a test of its own, with virtual drives |
| The limits | random and hostile commands for 90 s of simulated armed time, judged by a second program that reads the bus |
| The tests themselves | more than 600 small faults put into the code, one by one. Where no test noticed one, we wrote a test, or found that the fault changes nothing that matters |
| A stop at every moment of a session | from before the first message to after the last |
| Silence of the computer, lost drives, a hung loop, a restart in motion, a brown-out, a blocked bus, a bus-off, the clock's wrap | on the virtual board |
| Calibration in damaged memory, and a power cut at every byte of a write, also twice in a row | with a memory that breaks on demand |
| The rig's table of failures: every broken wire and stuck contact, one at a time | [`electrical/rig/`](../electrical/rig/README.md) |
| The virtual board as a program | through its port, in real time, from Python |
| The image for the Teensy: start, watchdog, CAN with all twelve drives, USB, analog inputs, load cell, memory, a full session with a stop | in an emulated Teensy whose CAN, USB and memory are our own models of the chip's manual |

| Waits for hardware | Where |
| --- | --- |
| Anything on a real Teensy: timing, USB, noise on the inputs, a week without a restart | [chapter 7](../docs/guide/07-flash-the-teensy.md) |
| That the board starts and stays awake although a CAN input hangs at 0 V, as it does without a transceiver. The emulated chip does | see below |
| The first run of a real motor. It has to show three things before anybody raises a limit | see below |
| The scaling of the motion mode, the torque per amp, the inertia, how fast a drive answers and starts | motor rig |
| That a drive's speed fits its angle, within 10 % and 0.01 s. Both are estimates. If they are too small, the board stops an honest motor with `SENSOR_LOST` | motor rig |
| How long the arm on the load cell swings on after a push | motor rig, `delay` |
| The names that real drives give in answer to 0xB5. Until they are known, a person confirms the label | motor rig |
| That a drive accepts an order and a question only 0.12 ms apart | motor rig |
| Bus load and lost frames with real cables | motor rig, then the leg |
| Values of the current sensor and the thermistors. The bus voltage is right to about 1 % at best, because it is measured against the Teensy's 3.3 V | electrical box |
| The motion sensor of the robot (BNO085) | **not written yet.** The board reports that there is none. Only the profile `robot` needs it |

**The first run of a real motor.** The board holds an X4 to 3.0 N·m (`limits.first_torque.X4`), an X6 to 6.0 N·m
(`limits.first_torque.X6`), and both to 20 rpm (`bringup_limits.speed_rpm`). The clear sheet is in its place, and one
hand lies on the stop button. It has to show, on paper:

| | What this drive must do | If it does not |
| --- | --- | --- |
| a | tell its angle (0x92) while it gets torque orders (0xA1) | the board would steer it blind |
| b | really let go after 0x80, also out of the motion mode. It must stop pulling, not only answer. **Look at the shaft and at the amperes:** the board believes the answer | neither `LIMP` nor a fault stops it. Only the contactor does |
| c | pass `TEST_TIMEOUT`: switch itself off when nobody talks to it | nothing stops it when the board or the CAN cable fails |

**Before all three are written down, nobody raises the limits,** and no leg gets this motor. `first-motion` in
[chapter 9](../docs/guide/09-test-the-motors.md) does all three and keeps the paper.

**A CAN input at 0 V.** Pull the USB cable out of the new board, with nothing else connected to it. Join pin 0 to GND
through 1 kilohm, plug the cable in, and run `check_board.py` twice. Then the same with pin 30. "Running for" must go on
counting, and "started by" must not say `WATCHDOG`. On the motor rig pin 30 is always open, so this is not a rare case.

## Open points

- **Sitting down.** A brake alone cannot do it well for every stance: more damping is still not down after 1 s, less
  damping falls faster. A better way leads each foot along a planned path until the belly rests on the ground, and only
  then lets go. It needs from the design of the trunk: where the robot may rest, how high that is, and what it stands
  on. And it needs an answer for each fault: what if one drive is missing, or a leg does not know its angle?
- **A drive that says it let go, and still pulls.** The board sees no difference in OFF. It could ask for the current
  (0x9C) there. Whether that is worth it, (b) above will show.
- **Shaking the arm of the motor rig.** The load cell feels it. The board could cut when the cell shows more than the
  parts were calculated for. For that it needs the cell's scale, which the board does not know today.
- **A wrong zero that keeps a joint close to its target** is not noticed, see [above](#what-ends-a-run). The feet could
  tell it: do all four stand on the same floor?

## Choices that may surprise you

- **After a fault nothing but START brings the power back,** although a fault can be gone in a moment. The board gives
  its permit again only when the contactor has been open. So `CLEAR` right after a fault moves nothing.
- **CLEAR works while a stop is still pressed.** The stop relay needs the board's permit before START can pull it in,
  and in FAULT there is no permit. ARM stays refused until the stop is released and the contactor closed.
- **In OFF the permit stays on** while a stop is pressed, for the same reason.
- **The board takes orders for the motors only when every drive has confirmed that it let go.** `SelectProfile`,
  calibration and saving are refused with `WRONG_STATE` for that moment, and `DriveAccess` waits by itself.
- **The calibration of the profile `bench` is not saved.** It belongs to the drive that is mounted now. When that drive
  is gone for half a second, it is forgotten.
- **A calibration belongs to a CAN ID, not to a drive.** The protocol has no serial number, so the board cannot see that
  somebody has put another drive in the old one's place. After such an exchange send `ERASE_CALIBRATION` for that slot,
  then find the zero and the direction again. There is one exception: if this board itself passes on a command that
  moves a drive's own zero, or that gives a CAN ID to another drive, it forgets what it knew. It does so before it sends
  the command, in its permanent memory too.
- **A joint that rests on its rubber stop is drawn 2 degrees inward** while the board arms, to its soft limit. In the
  simulation a limp leg always rests on its roll stop, so expect this small motion each time.
- **The calibration of all drives is stored twice, each time as a whole.** A power cut while it is written leaves the
  whole old set or the whole new one, never a mixture. `CALIBRATION_DAMAGED` says that one copy was lost. Then compare
  the zeros with your notes.
- **SAVE_CALIBRATION may stop the board for up to 0.4 s,** about once in a hundred times, while the chip erases a piece
  of its flash memory. The heartbeat stops for that long, and the supervisor board waits only 0.05 to 0.2 s, so the
  contactors may open. Nothing is lost: the calibration is saved. **Press START again.** That is why it works in OFF
  only. The first save writes everything and takes about 2 s, the later ones less.
- **Our own code sends the CAN frames,** although the FlexCAN_T4 library sets up the controllers. The library would keep
  an order until the bus is free again and send it late. This code throws it away, and works around three known faults
  of the chip (`teensy/can_port.cpp` names them).
- **The first ARM after switching on takes up to a second longer.** The board sets the drives' timeout then. A drive
  keeps it in its permanent memory, but no command reads it back. So the board writes it again each time a drive gets
  power: once, and only when somebody arms. In its first half second a drive must not be written to (manual 2.32,
  Chinese text). The board never writes 0, which would switch the protection off.

Where the maker's manual (V4.4) contradicts itself:

| The manual says | We do |
| --- | --- |
| Motion mode, position: ±12.5 rad in one place, ±12.566 rad (4π) in another. kp up to 500 or 1,000, kd up to 5 or 50 | The calibration holds the true values. Until they are measured, the mode is locked |
| 0xB3: the answer "is the same as the command", but the example shows zeros | On the leg and the robot an answer of zeros counts only if `TEST_TIMEOUT` has shown that the drive really switches itself off |
| 0xB5: the number of the name's part is DATA[2] in the layout, but the text beside it says DATA[1]. Before V4.4 there was no such number, and seven letters came at once | We follow the layout, and understand the older answer too. If a drive tells no name after 20 questions, a person confirms its label |
