# A small trial of PLEM

**Status, 24 December 2026.** Step 0, on a computer alone, is done. No motor has been connected, nothing bought, nobody
outside asked. Steps 1 to 3 cost about $110 with a desktop PC that has a free card slot, about $380 without, and at most
22 hours of the owner's time. **By 28 February 2027 the owner decides whether to go on.** The robot does not wait.

## What PLEM is, and what we want to learn

PLEM is open software (Apache 2.0) from the company WIM that moves motors from a Linux computer. This page is about
[release 0.12.1][release] of 2 December 2026.

- **EtherCAT**: one network cable from motor to motor. A thousand times a second one message runs through all of them.
- **CiA 402**: the standard words that tell such a motor to work or to stop, and with which it reports a fault.

Our robot uses CAN instead: a small computer board, the Teensy 4.1, sends each of its twelve motors an order 500 times a
second over three slower lines. Our X4 and X6 from MyActuator are motor, gear and electronics in one housing, with plugs
for both ways. So the [motor rig](../../cad/rig/README.md), a table-top stand for one motor, can compare them.

The trial asks: Does PLEM run our motors at all? What does a motor without a brake do when the computer hangs or the
cable breaks? Does the torque arrive sooner than over CAN? Do two motors on one cable run steadily?

## The answer so far

**PLEM runs on a PC, so far with simulated motors. As released it refuses ours, and after a stop nothing holds a leg.**

| | What step 0 showed | More |
| --- | --- | --- |
| Works | PLEM builds unchanged on an ordinary PC. Of its own 1,560 tests 1,548 pass, 11 are skipped, and 1 wants a file from the network | [software](software/README.md) |
| Works after a change of ours | By the maker's files our motors report product code 0, and PLEM refuses this number. With three changed lines it ran an X4 and an X6 on a simulated line, by angle, by speed and by torque. WIM has not seen the change | [P10](software/premises.md#p10-identity-plem-refuses-product-code-0) |
| Does not fit | When PLEM moves a motor by speed or by angle, it does not limit the torque. We have to set a limit in the motor by hand | [P12](software/premises.md#p12-nothing-limits-the-torque-in-csv-and-csp) |
| Does not fit | PLEM is made for motors with a holding brake. Of others it says "Do not use such a drive". Each stop ends with a motor that is switched off. Ours is limp then | [P13](software/premises.md#p13-a-drive-without-a-brake-is-not-supported) |
| Nobody knows | What a motor does when PLEM is killed, the computer freezes or the cable is out. PLEM cannot stop it then, and we found nothing about it from the motor's maker | [stops](software/stops.md#case-by-case) |

WIM has shown PLEM with [two industrial motors with brakes][evidence], on the only computer that it supports, NVIDIA's
Jetson AGX Orin Developer Kit. We have found nobody who has run it with motors like ours. **Our reading:** a free motor
on the rig is a fair test of PLEM. A leg is not, as long as nothing holds it after a stop.

## The steps

| Step | Purpose: it answers | Cost | Hours at most | Earliest |
| --- | --- | --- | --- | --- |
| 0. On a computer only | Does PLEM build, and what does it take for granted? | $0 | none | done. [Repeat it](software/README.md#set-it-up) |
| 1a. One X4, nothing turns | Does the motor answer, and is it the one that our drive file describes? | $11 | 4 | end of February |
| 1b. The same X4 turns | Does PLEM turn it as asked, and what does it do at every kind of stop? | $55, or $324 with a used PC | 8 | March |
| 2. The rig's own tests again | Is the torque right, how fast does it go after a failure, and does it come sooner than over CAN? | $0 | 6 | March |
| 3. Two motors on one cable | Do they run steadily together, and does each stop with the other? | $42 | 4 | April |
| 4. A leg on its stand | Can PLEM set down a leg without brakes before the torque goes? | a loan, or $3,369 | its own plan | a new decision |

The hours are the owner's. They are a limit, not a forecast: when they are used up, the work stops and the owner is
asked. The pass values below were written before any test, and none is changed afterwards without a new decision.

- **No motor in this trial carries weight or has an arm that can fall.** With PLEM a stop means a limp motor.
- The rig's own tests come first, [the first braking](../../electrical/rig/README.md#the-first-braking) among them.
  [Its rules](../../docs/guide/04-build-the-rig.md#safety) hold: the clear sheet stands, one adult sits in front with a
  hand free for the red button, no hand goes past the yellow tape. Somebody else is within earshot.
- One computer commands the motor, never two. Nothing is stored in the motor, so it goes back to CAN as it was.

### What protects you

| | Step 1: one free shaft | Step 2: locked arm | Step 3: two free shafts |
| --- | --- | --- | --- |
| Red button | Cuts the 48 V. It does not brake: at 0.5 rad/s the X4 needs about half a second to come to rest | Cuts the 48 V. What is left in the capacitors can push for some tenths of a second | Cuts the 48 V of both |
| 48 V supply, set to 1 A | Does **not** stop a motor that runs too fast. That takes less than 1 A | After a first jolt it holds the X4 to about 16 N·m if every other limit fails. The rig is made for 21 | As in step 1 |
| Clear sheet, yellow tape | Keep fingers away from the turning plate. In 1a nothing turns | Keep fingers away from the arm | The X6 stands outside the sheet. So a clear box covers its bare output, with tape around it |

All of this is calculated. **A motor that brakes lifts the 48 V, and above 55 V it can break.** From 0.5 rad/s it gets
to 49 V at most, even if the rig's clamp, which burns such energy, is dead. From 2 rad/s, the most that our files allow,
an X4 needs the clamp. The rig's first braking shows that it works, so that comes before this trial.

**With PLEM one protection is missing.** Over CAN the Teensy also takes the torque away when somebody presses the
button. Here it only gives its permit for the contactor and watches the 48 V. It sees neither PLEM nor the speed. If the
computer freezes, the Teensy opens the contactor 2 seconds later. If the contactor sticks, only OUTPUT helps.

### At the rig

1. **Once:** read [what cuts the power](../../docs/guide/05-wire-the-rig.md#what-cuts-the-power): START, OUTPUT,
   contactor and voltmeter. Everything off, voltmeter dark. Move the CAN wires 713 and 714 of the motor lead from the
   connectors WH and WL into a spare lever connector each. Turn the 48 V supply's current limit from 10 A down to 1 A.
2. **Once:** lead the motor's thin EtherCAT cable from its plug IN to the maker's adapter plate, a small board with a
   network socket, and an unshielded network cable from there to the computer. Tie both down. Stick the plate **on the
   yellow tape at the left edge of the board**, socket facing out: there you can pull the network plug from outside.
3. **Each day:** does the supply still say 48.0 V and 1 A? Some forget it. With a cold motor, do
   [the test of the day](../../docs/guide/05-wire-the-rig.md#f3-the-test-of-the-day). Answer "n" to the question for a
   motor: without its CAN wires it cannot answer.
4. **Each start:** `python3 electrical/rig/watch.py permit` in a terminal of its own, START, then OUTPUT on. From step
   1b on, set the [torque limit in the motor](software/premises.md#p12-nothing-limits-the-torque-in-csv-and-csp) and
   read it back. Then start PLEM, one hand at the red button until the motor is off again. **After each stop that was
   not Ctrl-C: OUTPUT off, end PLEM, and begin here again.** A power-off or a reset may have deleted the limit, and PLEM
   looks at it only when it starts.
5. **After the red button** look at the voltmeter. Dark: OUTPUT off, end PLEM, button back. Still lit: OUTPUT off at
   once, then [the guide](../../docs/guide/05-wire-the-rig.md#if-the-power-does-not-go). Other stops leave the 48 V on.
6. **At the end:** CAN wires back, limit back to 10 A, the test of the day with "y" for the motor.

### Step 1a. First look: nothing turns

**Needs:** the rig in its setup "free" with the X4, and any PC with Ubuntu 24.04 and a network port. Set it up with
points 1, 4, 5, 6 and 8 of [computers.md](software/computers.md#by-hand-on-a-pc) and the driver `generic`. PLEM can
wait. The command `sudo ethercat upload -p 0 -t uint32 0x6065 0` reads one value; 0x6064 and 0x6075 are of the type
`int32`. Write down [the others](software/premises.md#in-which-order-to-find-out) too.

| Read | Pass | If not |
| --- | --- | --- |
| Who is on the line: `sudo ethercat slaves -v` | One motor, vendor 0x00202008 | Is it the plug IN? Another cable, the maker's help. **After four hours the trial ends here** |
| Its product code | Any. Write it down | 0: PLEM needs [our change](software/product_code_zero.patch). Another number: copy it into the drive file |
| 0x6065. By the maker's files only the newer firmware, 26042402, has it | A number. The manual says 131072 | "This object does not exist": the firmware is too old for our drive file, and nothing would limit the torque ([P14](software/premises.md#p14-the-list-of-values-in-each-frame)). Ask the maker for an update before step 1b. After it the rig's tests over CAN have to be repeated |
| 0x6075, its rated current | 6100 mA | Another number: the torque has another scale, correct the file ([P2](software/premises.md#p2-unit-of-the-torque)). 0: step 2 measures the scale |
| 0x6064, its angle, before and after a quarter turn by hand. In between: red button, voltmeter dark, OUTPUT off, sheet out, turn, sheet in, power on | 32,768 counts apart, give or take 500 | Write it down. Step 1b shows what the counts mean ([P1](software/premises.md#p1-counts-per-turn)) |

### Step 1b. One free shaft: it turns, and it stops

**Needs:** a PC with an Intel I210 card and a real-time kernel ([all points](software/computers.md#by-hand-on-a-pc)), a
phone that films 240 pictures a second, and a strip of paper that stands 100 mm out from the axis of the face plate.

```bash
plem-drive run drives/rmd_x4.yaml --unapproved      # starts PLEM in this folder, by speed
python3 software/turn.py rig_x4 x4=0.02             # in a second terminal: turns the X4 at 0.02 rad/s
```

`turn.py` asks before it switches the motor on, and Ctrl-C ends it. After any other stop it goes on sending, so that a
motor which starts by itself shows itself. Do each stop three times from 0.5 rad/s, 5 turns a minute. Film the paper
strip, with plug or keyboard in view. Played at 30 pictures a second, 0.12 s take one second and 0.5 s take four. The
numbers on the screen can be old.
[Why "unapproved"](software/premises.md#p16-plems-own-approval-test-would-refuse-them-too).

| Do | Pass | If not |
| --- | --- | --- |
| Turn at 0.02 rad/s for ten seconds | The strip creeps: its tip moves 20 mm | **Faster: red button at once.** Then the motor counts its speed in another unit, and PLEM cannot notice that. Go on only when the maker has named the unit |
| Turn at 0.2 rad/s | One turn takes 31 s, and plus is the same direction as over CAN | 19 minutes: the counts belong to the motor side. Correct the file ([P1](software/premises.md#p1-counts-per-turn)), try again. It stops by itself: perhaps our own firmware's time limit, which the motor keeps ([P17](software/premises.md#p17-our-own-firmware-leaves-a-time-limit-in-the-drive)). Then wait for the maker's answer to message M2 |
| Press the red button | At rest within 2 s, voltmeter dark, and nothing turns when the power is back | **End of the trial** |
| End `turn.py`: once with Ctrl-C, twice with `pkill -9 -f turn.py` | Slower at once, or 0.1 s after the kill. At rest after 0.5 s at most | **End** if it goes on |
| Pull the network plug out of the plate | It keeps its speed for 0.12 s at most and rests after 0.5 s at most | **End** if it goes on for longer |
| Plug it in again and wait 10 s | Nothing turns | **End** if it starts by itself |
| Kill PLEM with `pkill -9 ros2_control`. Freeze it with `pkill -STOP ros2_control` and, a second later, `pkill -CONT ros2_control` | As with the plug, and nothing turns afterwards | As with the plug |
| Ten minutes at 0.5 rad/s | PLEM does not stop, and `ethercat master` counts no new "Lost frames" | The PC is not steady enough: kernel, free core, other programs. If that does not help, **end** |

### Step 2. The rig's own tests again

**Needs:** the X4 with the [arm locked on the load cell][arm], the Teensy's USB cable in the PC that runs PLEM, and the
same torques measured over CAN. The rig's program that records the delay over CAN
[is not written yet](software/measure-delay.md#what-the-can-side-has-to-record), and the last row waits for it.

PLEM runs by torque, at most 2 N·m ([how](software/measure-delay.md#do-it)), and `turn.py rig_x4 x4=1` then holds 1 N·m.
Only the second row runs by speed again. In both, `watch.py permit` shows the load cell: 1 N·m is 0.037 mV/V. The last
two rows run without it, because their programs give the permit themselves.

| Do | Pass | If not |
| --- | --- | --- |
| 1 and 2 N·m, both ways, each time from 0 | The load cell shows the same as over CAN, within 0.2 N·m | Correct the scale in the file once. Still not: **end** |
| Set the motor's own limit, 0x6072, to 91, which is 1 N·m. Then turn at 0.1 rad/s against the arm. Afterwards 273 again | The load cell stays below 1.2 N·m, 0.045 mV/V. If it climbs higher, press the red button | Read 0x6072 again. Still 91: we cannot limit this motor. A free shaft may go on in step 3, a leg may not |
| Cable, kill and freeze, three times each, with [`record_stop.py`](software/stops.md#what-the-tests-with-a-motor-must-show) | The force is gone within 0.12 s and does not come back | **End of the trial** |
| 200 steps of torque with `record_delay.py`, and the same over CAN on the same day | No pass or fail: this is the result. Compare ["program to load cell"](software/measure-delay.md#read-the-result) | Differences below 0.3 ms count as none. The rig cannot see them |

### Step 3. Two motors on one cable

**Needs:** the X4 without its arm, the X6, the [parts](parts.yaml) for step 3. "One motor at a time" is a rule for CAN.

1. Lay the X6 on its drive plate over two blocks of wood, output up, at the front edge of the table, left of the rig.
   The computer makes room for it. The rig's two clamps hold it, or better two others: with free shafts the rig stands
   by its own weight. Stick a paper strip on the output. Tape a clear food box over it, because no motor runs without a
   sheet, and put yellow tape 100 mm around it. When you reach for the red button, your arm must not cross it.
2. Its 48 V come from the free plug of the X4. Measure without power that the X4's two plugs are joined, plus to plus
   and minus to minus. The cables from the motors' boxes are too short: put 0.3 m of the rig's 14 AWG wire between them,
   red to red and black to black, with its four spare lever connectors. Put tape on the ends of the motors' CAN wires.
3. The data go from OUT of the X4 to IN of the X6, over two adapter plates and a short network cable. The X4's second
   plate sits beside the first. PLEM runs with `drives/rmd_x4_x6.yaml`, and both motors get a torque limit.
   `turn.py rig_x4_x6 x4=0.2` turns the X4 alone, `x6=0.2` the X6, and both words together turn both.

| Do | Pass | If not |
| --- | --- | --- |
| Read 0x6075 of both. Then turn `x4` alone and `x6` alone, at 0.02 rad/s first, then at 0.2 | 6100 for the first, 9500 for the second, and the right one turns | The cables are swapped. PLEM does not notice that |
| Both at 0.5 rad/s: pull the cable between them, then the one to the PC, then kill PLEM | Both rest after 0.5 s at most, and neither starts by itself | **End** if one goes on or starts |
| Both for 30 minutes | PLEM does not stop, and `ethercat master` counts no new "Lost frames" | **End:** not steady on an ordinary PC |

### Step 4. A leg on its stand

**Needs:** steps 1 to 3 passed, a stop for motors without brakes that WIM names, the supported computer on loan before
anybody thinks of buying one, a leg that has passed its own tests, a new decision and a new plan. The leg would hang
straight down, so that limp motors leave it where it is. Its own stop circuit, supply limit and stand would replace red
button, 1 A and clear sheet. **Pass:** ten stops of each kind, also with a motor's cable out or a frozen computer. Each
time the leg rests within 1 s while its motors still have torque. **One failure ends it** for robots without brakes.

## The budget

US dollars, rounded, before sales tax, about 8 %, and shipping, about $40 to $60 (both estimated).
[parts.yaml](parts.yaml) has the parts with price, link and date. Nothing in it is approved for purchase. The card for
step 1b is bought only after the motor has answered in step 1a.

| | Low | Likely | High |
| --- | --- | --- | --- |
| 1a: a network cable. The maker's cables and one adapter plate come with the rig's motors, if their order asks for them | 0 | 11 | 57 |
| 1b: a network card for a PC with a free slot. A second disk for that PC would cost 55 more | 28 | 55 | 90 |
| 1b: the card and a used PC, if there is none with a slot | 218 | 324 | 427 |
| 3: two adapter plates and a short network cable | 0 | 42 | 125 |
| **1 to 3 together, a PC with a slot is there** | **28** | **108** | **272** |
| **1 to 3 together, with a used PC** | **218** | **377** | **609** |
| 4: the AGX Orin kit, if nobody lends one | 2,450 | 3,369 | 3,499 |

### The calendar and the decision

| When | What |
| --- | --- |
| January 2027 | The owner sends [the messages](../triceratops_build/outreach/QUESTIONS_WIM_MYACTUATOR_DRAFT.md), and asks again after two weeks without an answer. The rig is ordered at the earliest. Its motor order also asks for the adapter plates |
| February | The rig is built, wired and does its own tests. Step 1a fits into the last week at best, with a network cable that is there: nothing is bought before the decision |
| **28 February** | **The owner decides** about steps 1b to 3: about $100 more, or $370 with a used PC, and up to 18 hours. On the table: step 0, the answers of WIM and MyActuator as far as they have come, that week's prices, and at best step 1a |
| March and April | Steps 1b and 2, then 3. On 30 April the trial ends, whatever is still open, and this page gets the results |

No decision means no, and nothing is spent. We propose to **go on** if WIM sees a way to set a robot without brakes
down, or if the owner wants to know it for a later robot. If WIM has not answered, **wait** until 31 March: that costs
nothing. **Stop** if WIM rules out motors without brakes and no later robot of ours is to use EtherCAT.

## What would make us use it, and for what

**As a second way to measure on the rig:** steps 1 and 2 are enough. **As the controller of a robot:** every row has to
be true, for the Triceratops by 30 April 2027. The numbers are our choice, made before any test. **For the Triceratops
we do not expect it** (our reading): four rows would have to change in four months, and step 4 needs a finished leg.

| Condition | Triceratops of 2027 | A later robot | Today, and who answers |
| --- | --- | --- | --- |
| A failure ends the torque | Within 0.12 s in every try, and nothing starts by itself | The same | Open. Steps 1b, 2, 3 |
| A stop does not drop the robot | It is set down within 1 s before the torque goes, also when one motor or the computer fails | The same, or its motors have brakes | **Not met.** WIM, then step 4 |
| The torque has a limit in every mode | A limit of 1 N·m holds within 0.2 N·m | The same, set by PLEM itself | By hand only. Step 2, WIM |
| It is sooner | Over CAN more than 5 of 100 steps take longer than 10 ms ([D9](../triceratops_build/DECISION_LOG.md)), and with PLEM fewer do | At least 1 ms sooner in 95 of 100 steps | Open. Step 2 |
| It is steady | Two motors, 30 minutes, no stop, no lost frame | All its motors | Open. Step 3 |
| It carries all motors | Twelve in one clock, shown with real motors | All its motors | **Not met,** 8 on a line. WIM |
| The released PLEM takes our motors | Without a change of ours | The same | **Not met.** WIM |
| The computer fits | Supported by WIM, at most $1,000 and 0.5 kg more than the robot's own | Decided with that robot | **Not met.** WIM |

### What each way brings

**PLEM** brings orders at twice the rate, in one clock for all motors, and a company that looks after the software.
**The Teensy** brings a robot that sits down before its motors go limp, also when the computer hangs.

| | PLEM | Teensy over CAN |
| --- | --- | --- |
| Orders to each motor | 1,000 a second, all in one message and one clock | 500 a second on three lines. 1,000 do not fit |
| Twelve motors | 8 on a line at most. Shown with two so far, and never with two lines at once | Made for it, with 44 to 54 % of three lines in use (calculated) |
| At a stop | The motors go limp. Brakes are meant to hold | The robot sits down for a second, then goes limp |
| The computer hangs | Each motor decides alone | The Teensy is another computer. It notices after 0.1 s and sits the robot down |
| One motor falls silent | All go limp | The others sit the robot down |
| It watches | Commands, angle, speed, lost frames, faults of the motors | The same, and torque, temperature, voltage and legs that come too close |
| Which motors | Any with EtherCAT, CiA 402 and a brake, described in one checked file | MyActuator's only |
| Who looks after it | WIM, which has shown it with two real motors | We do, alone, every line of it. So far with simulated motors only |
| Computer | The AGX Orin kit, $3,369 | A board for $36, next to the robot's own computer |

## What stays as it is, whatever happens

The robot's controller is the Teensy 4.1 over three CAN lines. Its firmware, the leg, the guide and the demos of July to
September 2027 wait for nothing on this page. If the leg or the robot needs the rig's motors or its load cell first, the
trial waits or ends. No motor is bought for it. No contact of the rig's stop circuit is ever bridged for PLEM. The T.
rex stays in simulation until the demos are over ([D6](../triceratops_build/DECISION_LOG.md)).

## Risks and safety

| What can go wrong | What we do about it | What is left |
| --- | --- | --- |
| The motor goes on after PLEM, the PC or the cable has failed | Free shaft at 0.5 rad/s, or locked arm at 2 N·m, and a hand at the red button | It turns or pushes behind the sheet until you press |
| Another program moves the motor | ROS 2, the robot software that carries orders to PLEM, stays [on this PC](software/computers.md#by-hand-on-a-pc) | Programs on the same PC |
| Our change to PLEM hides a fault | Three lines in [one file](software/product_code_zero.patch), for this trial only | A fault in a changed copy is ours to find |
| A motor starts by itself, after a fault or when its cable is back | Nobody reaches past the tape before OUTPUT is off. One such start ends the trial | It turns behind the sheet until you press |
| The trial eats time that the robot needs | 22 hours, 30 April | The hours spent until then |

## Questions that only WIM and the maker can answer

[The messages](../triceratops_build/outreach/QUESTIONS_WIM_MYACTUATOR_DRAFT.md) are ready to send. Steps 1 to 3 do not
wait for the answers, the decision does. **WIM:** product code 0; a torque limit in every mode; a stop that sets a robot
without brakes down; more than eight motors in one clock; a smaller computer; the delay that WIM has measured; what a
loan or a joint test would take. **MyActuator:** whether a motor gets a product code of its own; what its counts mean;
the firmware that ships; what the shaft does when the messages stop.

[release]: https://github.com/WIM-Corporation/plem/tree/445a22d7fa4b1204358dae403b508a227763fd1a
[evidence]: https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/hardware-evidence.md
[arm]: ../../docs/guide/04-build-the-rig.md#step-10-the-lever-arm-and-the-load-cell-setup-a
