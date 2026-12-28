# Stop circuit

What a stop does, how the circuit reaches it, what happens when any one part fails, and which tests to repeat. The
circuit is data in [`wiring.yaml`](wiring.yaml). [`stop_model.py`](stop_model.py) breaks every wire, contact and board
in it, one at a time, and tries each stop again.

**This is not a certified safety function.** The stop relay is certified, the rest is not, and nobody has worked out a
performance level. It is made for a leg that trained adults watch. It does not replace the distance, the yellow tape
around the stand and the rules in the [README](README.md#rules-for-everyone-who-works-on-it).

## What it must do

- Each of the two stop buttons cuts the 48 V in hardware. No program can prevent it.
- After a stop nothing starts again by itself. Somebody has to press START.
- No single failure leaves a stop button without effect.
- A Teensy that hangs, or finds a fault, cuts the power.
- On the stand a stop button cuts the power at once. On the robot the Teensy gets a moment to sit it down first. The
  power then goes, whatever the Teensy does.

## How it works

![Stop circuit: the two channels run from the stop relay through both stop buttons and the relay K3 and back, START and the feedback loop below them, and the two coil lines of the contactors on the right](../docs/guide/images/wiring/circuit-stop.svg)

1. **Ready.** 24 V is on. The stop relay KS watches two channels. Each runs from KS through the first stop button S0,
   the second one S1 and a contact of relay K3, and back to KS. Both must be closed. Both buttons have two contacts that
   are forced open.
2. **K3** is the supervisor's relay. It is on only while the Teensy sends a heartbeat and gives its permit, the voltage
   is below the trip, and the resistor plate is cool.
3. **START.** You press the button and let it go. KS acts on the letting go, so a stuck button starts nothing. That is
   one of several kinds of start, and a switch on the relay chooses it. The START line runs through the feedback
   contacts of K1, K2 and K5. If one of the three is stuck closed, the line is open and KS does not start.
4. **Two clicks.** KS closes contact 37-38 for K1 and contact 47-48 for K2 and K5. K1 and K5 close at once and the bus
   fills through R1. About 0.4 s later the bus is charged and the supervisor lets K2 close.
5. **Stop.** One open channel is enough. KS opens its contacts. K1 and K2 are in series, and each has its own contact
   and its own wires, so one of them may fail.

If K3 drops out, both channels open, and K3's other two contacts also open the coil lines directly.

**K5 holds itself.** KS 23-24 lets K5 pull in after START, and from then on K5's own contact 31-34 carries the line of
K2 and K5. This matters on the robot. There KS keeps 37-38 and 47-48 closed for 1.5 s after a stop. If K3 dropped out
for half a second only, both contactors would close again by themselves until the 1.5 s are over. With the holding
contact the line stays dead until the next START. One gap is left: if K3 is off for only about 0.03 s, which is shorter
than the stop relay needs to react, the contactors can bounce once. KS has then seen the stop and cuts the power after
its delay.

## At once on the stand, after 1.5 s on the robot

The stop relay opens the contactors after a delay that you set on its front. **On the stand it is 0 s, on the robot 1.5
s.** The rest of the circuit is the same.

<!-- table: stop-times -->
| What asks for the stop | On the stand, relay at 0 s | On the robot, relay at 1.5 s, drives working | The same, drives without a command |
| --- | --- | --- | --- |
| First stop button | 0.07 s | 1.29 s | 1.78 s |
| Second stop button | 0.07 s | 1.29 s | 1.78 s |
| Teensy hangs | 0.23 s | 0.23 s | 0.23 s |
| Teensy withdraws its permit | 0.23 s | 0.23 s | 0.23 s |
| Over-voltage | 0.23 s | 0.23 s | 0.23 s |
| Resistor plate too hot | 0.03 s | 0.03 s | 0.03 s |
<!-- end -->

These times come from the model, with the slowest values that the makers allow. With the delay the Teensy sits the robot
down in the time `sit_time` of `robot.yaml` and then withdraws its permit. That is why the power goes before the relay's
delay is over.

**Why at once on the stand?** Think of a hand that is caught 30 mm from the knee joint, while the hip slides (setup C of
the stand). All numbers are calculated:

| When you press the red button | Power off at once | Power off after 1.5 s |
| --- | --- | --- |
| Program and Teensy work | the motors stop pushing. The leg presses with its weight, 137 to 184 N, with the steel disc of setup C 290 to 390 N | the same force |
| One of them has gone wrong | the knee pushes with up to 630 N, or 1,200 N if its torque limit fails too. After 0.2 s at the latest only the weight is left | the same push for up to 1.8 s |
| Getting the hand out | the leg is limp, you can lift it off: 4 kg, with the disc 7 kg | as long as the program works, the leg resists slow and soft like a damper |

- **The 0.2 s:** the contactors are open after 0.075 s. What the capacitors still hold, 5 to 8 J, lasts a knee at its
  torque limit for another 0.1 s. A weaker push lasts longer, but it is no stronger than the weight of the leg.
- **What speaks against it:** a limp leg drops a little faster than one that sits down. That matters for a hand that is
  in the gap and not caught yet. In setup C nobody is inside the yellow tape while OUTPUT is on. In the setups A, B and
  D the hip is locked, and only the leg's own links can fall.
- **The robot is different.** Without power on all four legs at once it falls, on whoever is near it. So there the
  Teensy gets 1.0 s to sit it down.

**With 0 s one alarm is missing.** A K3 that is stuck on shows itself on the robot at the next stop: the Teensy
withdraws its permit, sees that the contactors stay closed and reports `CONTACTOR_STUCK`. On the stand the stop relay
has opened them long before. The first test before each session finds such a K3: START without a program must do
nothing.

**The delay is tried twice before the robot needs it:** once without a motor in [chapter
12](../docs/guide/12-wire-the-leg.md#e5-the-delay-once), once with the standing leg in [part G of chapter
13](../docs/guide/13-zero-and-test-the-leg.md#part-g-stand-squat-and-sit). After each of the two it goes back to 0 s.

**When to buy the relay:** with the leg. The motor rig has one motor in a cage, and its stop button opens the contactor
directly. Turn the relay's switches only while 24 V is off.

## The supervisor board

It is the left half of the circuit board TR-E-101-102.

![Circuit of the supervisor: the watchdog with its charge pump, the two comparators for the voltage, and the drivers for K2 and K3](../docs/guide/images/boards/circuit-supervisor.svg)

**Watchdog.** The Teensy changes the heartbeat pin once in every pass of its control loop. Each change pushes a little
charge through C201 into C202, and that charge holds K3. A pin that stands still, high or low, passes nothing through a
capacitor. K3 lets go 0.05 to 0.2 s after the last change.

**Permit.** A second pin switches the pump on. The Teensy takes it away when it finds a fault, after it has sat the
robot down, and when the computer falls silent while no drive works.

**Over-voltage.** Two comparators watch the supply side and the bus against a 0.5 % reference. Above the trip voltage
they take the permit away, whatever the Teensy says.

**Release of K2.** Two more comparators let K2 close only when the bus has 80 % of the supply voltage and the supply has
more than about 37 V.

## What the firmware has to do

| Signal | From, to | Meaning | If the wire breaks |
| --- | --- | --- | --- |
| stop request | KS to Teensy | 24 V on the wire, pin low: go on. No voltage, pin high: a stop has begun. Sit down, then withdraw the permit | reads "stop" |
| contactor feedback | K1 and K2 to Teensy | 24 V on the wire, pin low: both contactors are closed. No voltage, pin high: at least one is open | reads "open" |
| heartbeat | Teensy to supervisor | changes in every pass of the loop, in every state. It stands still only while the contactors do not open although they have to (`CONTACTOR_STUCK`): then it is the second way to open them. Never from an interrupt that goes on when the loop hangs | power goes off |
| permit | Teensy to supervisor | high: power allowed. Low in SETUP, after a fault, and while the computer says nothing and no drive works. Once it was low, it goes up again only when the Teensy has seen a contactor open, and after 0.3 s at the earliest. So power never comes back without START | power goes off |

The pins stand in the [README](README.md#teensy-pins).

## Every single failure

The model breaks each wire, each contact and each part of the boards that matters, and joins each pair of neighboring
terminals on contactors, relays and the strip of the stop cables. That makes 269 failures for each of the two settings,
one at a time. Then it asks for a stop in six ways: both stop buttons, a Teensy that hangs, a withdrawn permit,
over-voltage, and a hot resistor plate. It asks once for long and once for 0.4 s. A row stands for all failures that
behave alike. `generate.py` refuses to write the table if the model contradicts a row.

The box of the first leg has been tried once more with a second model. It was written separately from the same list of
wires, and it reckons with voltages and currents, not only with open and closed: 166 cut wires, 68 contacts and relays
that fail, 2,529 joined pairs of neighbors, 2,491 wire ends one terminal too far and 2,158 pairs of swapped wires. In
all 7,412 cases a red button cuts the 48 V after 0.075 s at the latest. What beats both buttons stands below: a wire
around both contactors.

<!-- table: failures -->
| What breaks | What happens | Power off after a stop button, with a delay of 0 s (stand), 1.5 s (robot) | How you notice |
| --- | --- | --- | --- |
| A wire or contact of a stop button or of K3's two channel contacts is open | Power goes off | already off | At once |
| One contact of a stop button does not open, or its two wires touch | Nothing. The other channel cuts the power | 0.07 s, 1.29 s | Test before each session: both input lamps of the stop relay must go out |
| Wires of different channels touch, or one touches the frame | The stop relay sees the short: power goes off | already off | At once |
| START or the feedback loop is open | Nothing | 0.07 s, 1.29 s | Next start: it does not start |
| START is stuck closed | Nothing. The relay waits for the button to be let go | 0.07 s, 1.29 s | Next start: it does not start |
| A feedback contact is stuck closed | Nothing. The other contactor cuts the power | 0.07 s, 1.29 s | Monthly test: 21-22 must open when the contactor pulls in |
| K1 or K2 is welded or stays on | Nothing. The other contactor cuts the power | 0.07 s, 1.29 s | Next start: it does not start |
| A contact of the stop relay is welded | Nothing. The other contactor cuts the power | 0.07 s, 1.29 s | Next start: the stop relay checks its own contacts and does not start |
| A wire, contact or coil in the coil lines is open | Power goes off | already off | At once |
| The way around the holding contact of K5 is open | Nothing | 0.07 s, 1.29 s | Next start: one click, and the bus stays empty |
| The holding contact of K5 does not close | Nothing. With the delay set, a stop comes without it | 0.07 s, 0.08 s | With the delay set, at the next stop: the contactors open at once. Without it, by the monthly test of K5 |
| The holding contact of K5 is stuck closed | Nothing. With the delay set, the power can come back until the delay is over if K3 drops out for a moment only | 0.07 s, 1.29 s | Monthly test of K5's contacts |
| One contact of K3 is welded | Nothing. K3's other contacts cut the power. With 41-44 welded, everything is as in the row above | 0.07 s, 1.29 s | Monthly test of K3's contacts |
| K3 stays on, or its driver is shorted | Nothing. Both stop buttons work, **the watchdog and the permit do not** | 0.07 s, 1.78 s | Test before each session: START before the profile is chosen must do nothing. With the delay set, also the next stop with working drives: the Teensy reports `CONTACTOR_STUCK` |
| C201 is shorted | Nothing. Both stop buttons and the permit work, **the watchdog does not**: when the Teensy hangs, power stays on until the watchdog of its own chip restarts it | 0.07 s, 1.29 s | Monthly test: heartbeat held at 5 V |
| The Teensy hangs | K3 drops out within 0.2 s, the drives stop by themselves after 0.05 s | already off | At once |
| The permit is stuck high | Nothing. When the Teensy wants the power off, it stops its heartbeat too, 0.3 s later. Both stop buttons work | 0.07 s, 1.59 s | Test before each session: START before the profile is chosen must do nothing. With the delay set, also the next stop with working drives: the Teensy reports `CONTACTOR_STUCK` |
| A wire between the Teensy and the supervisor board is broken, or the permit is stuck low | K3 drops out, power goes off | already off | At once |
| The stop request to the Teensy is broken | The Teensy reads "stop": it sits the leg down and power goes off. While no drive works, power goes after 2 s | already off | At once |
| The stop request reads "go on" for ever | Nothing. With the delay set, the leg is not sat down at a stop: power goes when the delay is over | 0.07 s, 1.78 s | Next stop: the Teensy reports open contactors and no stop request |
| The contactor feedback to the Teensy is broken | The Teensy reads "open": **it takes torque and power away at once, and the leg falls.** While no drive works, nothing happens, and ARM is refused | already off | At once, or at the next ARM |
| The contactor feedback reads "closed" for ever | Nothing until the next stop | 0.07 s, 1.29 s | Next stop or fault: the Teensy reports `CONTACTOR_STUCK`. After a restart it gives no permit |
| 24 V or 5 V is lost, or a wire that brings it is broken | Every coil drops out, power goes off | already off | At once |
| One of the wires that join the 0 V sides is broken | Nothing. A second way carries on | 0.07 s, 1.29 s | Yearly check of all terminals |
| 48 V is lost, or a wire of the main path is broken | Power is gone | already off | At once |
| K2 or one of its poles does not close | The bus hangs on the 22 ohm resistor and sags when a drive works. Power goes off | already off | At once |
| The precharge path or the coil of K5 is open | Nothing | 0.07 s, 1.29 s | Next start: the bus stays empty and K2 stays open |
| A contact of K5 is welded, or K5 stays on | Nothing. Its two contacts are in series, and K1 cuts both paths | 0.07 s, 1.29 s | Next start if K5 as a whole stays on, otherwise the monthly test |
| K2's driver is shorted | Nothing. K2 closes without waiting for the bus | 0.07 s, 1.29 s | Next start: one click instead of two |
| A sense wire is broken | The board that needs it reads 0 V and power goes off | already off | At once |
| The over-voltage comparators are dead | Nothing. The Teensy watches the same limit, and the clamp and the supply's own limit still hold the voltage | 0.07 s, 1.29 s | Half-yearly test: turn the supply up without drives. It passes while one of the two comparators still works |
| The thermal switch does not open | Nothing | 0.07 s, 1.29 s | Half-yearly test with hot air |
| A wire of the clamp, the brake resistor, a bleeder or C1 is broken | Nothing. The clamp may be weak or dead, the over-voltage trip remains | 0.07 s, 1.29 s | Test before each session, without drives: 2 s after the click BUS LIVE shows less than 10 V. If it still shows 20 V or more, the clamp does not work |
| The voltmeter BUS LIVE or one of its two wires is broken | Nothing. **It stays dark although the bus has 48 V** | 0.07 s, 1.29 s | Next start: it must light up. So nobody reaches in before it was lit, went dark, and OUTPUT is off |
| The wire of the diode against a swapped supply to 0 V is broken | Nothing | 0.07 s, 1.29 s | Yearly check of all terminals |
| An earth wire is broken | Nothing | 0.07 s, 1.29 s | Yearly check of all terminals |
| A wire to the drives, a lamp or the fan is broken | The drives, the lamp or the fan go dark | 0.07 s, 1.29 s | At once |
| Two neighboring terminals of K1, K2, K3, K5 or KS touch | Depends on the pair: power goes off, or nothing changes | 0.07 s, 1.78 s | At once, at the next start, or not at all. A ferrule on every wire end prevents it |
<!-- end -->

What the table says in short:

- **Both stop buttons survive every single failure.** Most failures cut the power by themselves, or the next start
  fails.
- **K3 and its electronics have one channel.** If K3 sticks, a hanging Teensy no longer cuts the power. The drives then
  still stop by themselves, because they hear no commands any more (`drive_timeout` in `robot.yaml`), and the stop
  buttons work. The tests below find such a failure.
- **Power never returns by itself once a stop is over.** On the robot a welded K5 31-34 or K3 41-44, or two terminals
  that touch, can let it return for the rest of the delay, if K3 drops out for less than half a second in addition. On
  the stand there is no delay in which it could.

**What the table does not cover:**

- **Failures inside the stop relay** other than a welded contact. The relay checks itself, that is what its certificate
  is for.
- **Shorts on the circuit board,** its terminals included. `python -m electrical.pcb.shorts` tries them. No short there
  keeps a stop from cutting the power. [`boards.md`](boards.md#when-something-breaks-on-the-board) lists what else they
  do.
- **What 48 V does to the 24 V side.** If the two touch, the model lets every part live on, because a dead relay is the
  better case for a stop. In truth 48 V can destroy the stop relay, which is made for 24 V + 20 %. Ferrules, a tug at
  every wire and the measurements before the first power keep the two apart. If they touch all the same, the thyristor
  Q201 on the [circuit board](boards.md) shorts the 24 V side above 27.5 V, so that every coil drops.
- **A wire around both contactors.** If 48 V get from wire 101 or 106 straight to K2: 6, to K5: 24 or to anything behind
  them, both red buttons are useless: only OUTPUT or the switch of the strip ends it. That is why these two wires have a
  [second insulation](power.md#the-two-wires-that-have-48-v-before-start). Tests C11 and C12 find such a wire before the
  first power. If an insulation wears through later, BUS LIVE is lit before START. The first test before each session
  looks at that. The Teensy sees it too, as a bus that keeps its voltage for 2 s while the contactors are open: `watch`
  says so, and the board starts no motor before it has seen the bus go dark ([what ARM
  checks](../firmware/README.md#what-arm-checks)). But no program can cut this power.
- **A touch that comes and goes.** The stop relay starts when START lets go. A wire with 24 V that touches the START
  line and lets go again looks the same to it: in the model the contactors then close without START. It can happen at
  K1, where the terminals 13 and 21 lie side by side, at S34 of the stop relay, and at the START button. The contactors
  stay open as long as a red button is pressed. That is why a red button stays pressed and OUTPUT stays off while a
  hand is in the box.
- **Two failures at once.** The tests below find the hidden ones before a second one comes.

## Tests to repeat

A failure that nobody sees waits for a second one. These tests find it. Print this list and hang it beside the box.

**Before each session,** four tests without the drives, because only then you see whether the clamp works. Everything is
off when you begin, and both red buttons are turned back. Pull the plug P23 of the leg.

| Test | Do | Right |
| --- | --- | --- |
| 1 | Strip and OUTPUT on, no program runs. **Look at BUS LIVE.** Then press START | **BUS LIVE is dark.** No click, In1 and In2 on the stop relay stay dark |
| 2 | Start `python -m trike_bench watch --profile leg`, press START, then the first red button | In1 and In2 both go out, both contactors click at once. 2 seconds later BUS LIVE shows less than 10 V, or nothing |
| 3 | Turn the button back, wait 5 s, press START | nothing starts before START. Then two clicks, BUS LIVE lights |
| 4 | Press the second red button | the same as in test 2 |

**BUS LIVE is lit in test 1?** Switch OUTPUT off at once. A wire goes around both contactors, and no red button can cut
the power. [Part D of chapter 12](../docs/guide/12-wire-the-leg.md#part-d-tests-without-power) finds it in rows C9 to
C13.

If BUS LIVE still shows 20 V or more 2 seconds after the click, the clamp does not work. It is dark after about 4
seconds at the latest. Leave the red button pressed after test 4. When BUS LIVE is dark, switch OUTPUT off and plug P23
in again.

On the robot, with its delay, the click comes when the leg has sat down, or after 1.8 s at the latest.

**Every month,** no drive plugged in:

| Test | Do | Right |
| --- | --- | --- |
| Hanging Teensy | Power on. Press the small button on the Teensy: its program stops | both contactors open within 0.3 s. Then pull the 24 V adapter once: the Teensy starts anew |
| Stuck beat | Everything off. Take wire 410 out of terminal HB of the supervisor, put a short wire from HB to terminal 5V. 24 V on, start the program | K3 stays off, In1 and In2 dark. Everything off, wire 410 back |
| Contacts of K3 | Power off. Pull K3 out of its socket, meter on its contacts 11-14, 21-24, 31-34 and 41-44 | all four open |
| Contacts of K5 | The same with K5, contacts 11-14, 21-24 and 31-34. **Do not swap the two relays** when you put them back | all three open |
| Feedback | Push K1 in by hand with a screwdriver, then K2, meter on 21-22 | 21-22 opens each time |

**Every half year,** no drive plugged in:

| Test | Do | Right |
| --- | --- | --- |
| Too much voltage | [E8 of chapter 12](../docs/guide/12-wire-the-leg.md#e8-too-much-voltage) | power goes off between 52.9 and 53.9 V. Set 48 V and 52 V again |
| Hot plate | [E7 of chapter 12](../docs/guide/12-wire-the-leg.md#e7-a-hot-plate) | In1 and In2 go dark between 80 and 90 °C |

The first of the two passes while only one of the two comparators works. The columns D and E in [step 3 of the board's
own test](pcb/README.md#step-3-the-supervisor-on-its-own) show both. Do that test again whenever the board is out of the
box.

**Every year,** all plugs out: tug at every wire, and measure the earth wires and the links between the 0 V blocks.
Nothing moves, each shows less than 0.5 Ω.

[Chapter 12](../docs/guide/12-wire-the-leg.md#e4-every-stop) describes the tests with power on step by step, in E4 to
E8.

## Parts that can take the relay's place

A substitute must watch two channels and shorts between them, start on the falling edge with a feedback loop, have two
contacts that open at once and two that open after a set delay of 0 to 1.5 s, and be certified to EN ISO 13849-1.
Omron's G9SE-221-T05 comes nearest. Its contacts have the same numbers as here, its inputs others: T11, T12, T21, T22
and T31 to T33 (search result, nobody has checked its sheet for this page).

**[Chapter 12](../docs/guide/12-wire-the-leg.md) is written for the Pilz.** So settle this before you order another one:

1. Read in its sheet how START and the feedback loop are joined to it. That can differ in more than the names: here
   START gets its 24 V from the first channel, behind the red buttons.
2. Change the names in `wiring.yaml`, `tests.yaml`, `stop_model.py`, `check.py`, `pictures/circuit.py` and in the words
   of chapter 12. `python -m electrical.check --fast` stops at a name that you have forgotten. After that
   `python -m electrical.generate --full` makes tables and pictures.
3. If its terminal blocks cannot be pulled off, take its wires out for the tests before power.
