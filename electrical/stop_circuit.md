# Stop circuit

What a stop does, how the circuit reaches it, what happens when any one part fails, and which tests to repeat. The
circuit is data in [`wiring.yaml`](wiring.yaml). [`stop_model.py`](stop_model.py) breaks every wire, contact and board
in it, one at a time, and tries each stop again.

**This is not a certified safety function.** The stop relay is certified, the rest is not, and nobody has worked out a
performance level. It is made for a leg or a bench that trained adults watch. It does not replace the distance, the
hood of the bench and the rules in the [README](README.md).

**Second stop switch:** on the leg it is a second emergency stop, on the bench the guard switch of the hood. Both have
two contacts that are forced open.

## What it must do

- The emergency stop and the second stop switch cut the 48 V in hardware. No program can prevent it.
- After a stop nothing starts again by itself. Somebody has to press START.
- No single failure leaves the emergency stop or the second stop switch without effect.
- A Teensy that hangs, or finds a fault, cuts the power.
- On the leg the Teensy gets a moment to sit the leg down first. The power then goes, whatever the Teensy does.

## How it works

![Stop circuit](../docs/guide/images/wiring/circuit-stop.svg)

1. **Ready.** 24 V is on. The stop relay KS watches two channels. Each runs from KS through the emergency stop S0, the
   second stop switch S1 and a contact of relay K3, and back to KS. Both must be closed.
2. **K3** is the supervisor's relay. It is on only while the Teensy sends a heartbeat and gives its permit, the
   voltage is below the trip, and the resistor plate is cool.
3. **START.** You press the button and let it go. KS acts on the letting go, so a stuck button starts nothing. That is
   one of several kinds of start, and a switch on the relay chooses it. The START line runs through the feedback
   contacts of K1, K2 and K5. If one of the three is stuck closed, the line is open and KS does not start.
4. **Two clicks.** KS closes contact 37-38 for K1 and contact 47-48 for K2 and K5. K1 and K5 close at once and the bus
   fills through R1. About 0.4 s later the bus is charged and the supervisor board lets K2 close.
5. **Stop.** One open channel is enough. KS opens its contacts. K1 and K2 are in series, and each has its own contact
   and its own wires, so one of them may fail.

If K3 drops out, both channels open, and K3's other two contacts also open the coil lines directly.

**K5 holds itself.** KS 23-24 lets K5 pull in after START, and from then on K5's own contact 31-34 carries the line of
K2 and K5. This matters on the leg. There KS keeps 37-38 and 47-48 closed for 1.5 s after a stop. If K3 dropped out
for half a second only, both contactors would close again by themselves until the 1.5 s are over. With the holding
contact the line stays dead until the next START. One gap is left: if K3 is off for only about 0.03 s, which is
shorter than the stop relay needs to react, the contactors can bounce once. KS has then seen the stop and cuts the
power after its delay.

## Leg and bench

On the leg the stop relay is set to a delay of 1.5 s, on the bench to 0 s. The rest of the circuit is the same.

<!-- table: stop-times -->
| What asks for the stop | Leg, drives working | Leg, drives without a command | Bench |
| --- | --- | --- | --- |
| Emergency stop | 1.29 s | 1.78 s | 0.07 s |
| Second switch opened | 1.29 s | 1.78 s | 0.07 s |
| Teensy hangs | 0.23 s | 0.23 s | 0.23 s |
| Teensy withdraws its permit | 0.23 s | 0.23 s | 0.23 s |
| Over-voltage | 0.23 s | 0.23 s | 0.23 s |
| Resistor plate too hot | 0.03 s | 0.03 s | 0.03 s |
<!-- end -->

These times come from the model, with the slowest values that the makers allow. On the leg the Teensy sits the leg
down in the time `sit_time` of `robot.yaml` and then withdraws its permit, which is why power goes before the relay's
delay is over.

**When to buy the relay:** with the leg. The motor rig has no leg that could fall, so its stop button opens the
contactor directly. Three small switches on the relay's front set the kind of start, the detection of shorts between
the channels and the delay. So the same relay also serves the full bench. Turn them only while 24 V is off.

## The supervisor board

![Circuit of the supervisor board](../docs/guide/images/boards/circuit-supervisor.svg)

**Watchdog.** The Teensy changes the heartbeat pin once in every pass of its control loop. Each change pushes a little
charge through C201 into C202, and that charge holds K3. A pin that stands still, high or low, passes nothing through
a capacitor. K3 lets go 0.05 to 0.2 s after the last change.

**Permit.** A second pin switches the pump on. The Teensy takes it away when it finds a fault, after it has sat the leg
down, and when the computer falls silent while no drive works.

**Over-voltage.** Two comparators watch the supply side and the bus against a 0.5 % reference. Above the trip voltage
they take the permit away, whatever the Teensy says.

**Release of K2.** Two more comparators let K2 close only when the bus has 80 % of the supply voltage and the supply
has more than about 37 V.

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
terminals on contactors, relays and the strip of the stop cables. That makes 273 failures for each setup, one at a
time. Then it asks for a stop in six ways: both stop switches, a Teensy that hangs, a withdrawn permit, over-voltage,
and a hot resistor plate. It asks once for long and once for 0.4 s. A row stands for all failures that behave alike.
`generate.py` refuses to write the table if the model contradicts a row.

<!-- table: failures -->
| What breaks | What happens | Power off after a stop switch: bench, leg | How you notice |
| --- | --- | --- | --- |
| A wire or contact of the emergency stop, the second stop switch or K3's two channel contacts is open | Power goes off | already off | At once |
| One contact of the emergency stop or the second stop switch does not open, or its two wires touch | Nothing. The other channel cuts the power | 0.07 s, 1.29 s | Test before each session: both input lamps of the stop relay must go out |
| Wires of different channels touch, or one touches the frame | The stop relay sees the short: power goes off | already off | At once |
| START or the feedback loop is open | Nothing | 0.07 s, 1.29 s | Next start: it does not start |
| START is stuck closed | Nothing. The relay waits for the button to be let go | 0.07 s, 1.29 s | Next start: it does not start |
| A feedback contact is stuck closed | Nothing. The other contactor cuts the power | 0.07 s, 1.29 s | Monthly test: 21-22 must open when the contactor pulls in |
| K1 or K2 is welded or stays on | Nothing. The other contactor cuts the power | 0.07 s, 1.29 s | Next start: it does not start |
| A contact of the stop relay is welded | Nothing. The other contactor cuts the power | 0.07 s, 1.29 s | Next start: the stop relay checks its own contacts and does not start |
| A wire, contact or coil in the coil lines is open | Power goes off | already off | At once |
| The way around the holding contact of K5 is open | Nothing | 0.07 s, 1.29 s | Next start: one click, and the bus stays empty |
| The holding contact of K5 does not close, or its wire is broken | Nothing. The next stop of the leg comes without the delay | 0.07 s, 0.08 s | Next stop of the leg: the contactors open at once |
| The holding contact of K5 is stuck closed | Nothing. If K3 drops out for a moment only, the power of the leg can come back until the delay is over | 0.07 s, 1.29 s | Monthly test of K5's contacts |
| One contact of K3 is welded | Nothing. K3's other contacts cut the power. With 41-44 welded, the leg behaves as in the row above | 0.07 s, 1.29 s | Monthly test of K3's contacts |
| K3 stays on, or its driver is shorted | Nothing. Both stop switches work, **the watchdog and the permit do not** | 0.07 s, 1.78 s | Test before each session: START before the profile is chosen must do nothing. Next stop of the leg with working drives: the Teensy reports `CONTACTOR_STUCK` |
| C201 is shorted | Nothing. Both stop switches and the permit work, **the watchdog does not**: when the Teensy hangs, power stays on until the watchdog of its own chip restarts it | 0.07 s, 1.29 s | Monthly test: heartbeat held at 5 V |
| The Teensy hangs | K3 drops out within 0.2 s, the drives stop by themselves after 0.05 s | already off | At once |
| The permit is stuck high | Nothing. When the Teensy wants the power off, it stops its heartbeat too, 0.3 s later. Both stop switches work | 0.07 s, 1.59 s | Test before each session: START before the profile is chosen must do nothing. Next stop of the leg with working drives: the Teensy reports `CONTACTOR_STUCK` |
| A wire between the Teensy and the supervisor board is broken, or the permit is stuck low | K3 drops out, power goes off | already off | At once |
| The stop request to the Teensy is broken | The Teensy reads "stop": it sits the leg down and power goes off. While no drive works, power goes after 2 s | already off | At once |
| The stop request reads "go on" for ever | Nothing. In a stop the leg is not sat down, power goes when the relay's delay is over | 0.07 s, 1.78 s | Next stop: the Teensy reports an open contactor instead of a stop |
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
| The over-voltage comparators are dead | Nothing. The Teensy watches the same limit, and the clamp and the supply's own limit still hold the voltage | 0.07 s, 1.29 s | Half-yearly test: turn the supply up without drives |
| The thermal switch does not open | Nothing | 0.07 s, 1.29 s | Half-yearly test with hot air |
| A wire of the clamp, the brake resistor, a bleeder or C1 is broken | Nothing. The clamp may be weak or dead, the over-voltage trip remains | 0.07 s, 1.29 s | Every stop: BUS LIVE must be almost dark 2 s after the click of the contactors |
| The wire of the reverse-polarity diode to 0 V is broken | Nothing | 0.07 s, 1.29 s | Yearly check of all terminals |
| An earth wire is broken | Nothing | 0.07 s, 1.29 s | Yearly check of all terminals |
| A wire to a drive, a lamp or the fan is broken | The drive, lamp or fan goes dark | 0.07 s, 1.29 s | At once |
| Two neighboring terminals of K1, K2, K3, K5 or KS touch | Depends on the pair: power goes off, or nothing changes | 0.07 s, 1.78 s | At once, at the next start, or not at all. A ferrule on every wire end prevents it |
<!-- end -->

What the table says in short:

- **The emergency stop and the second stop switch survive every single failure.** Most failures cut the power by
  themselves, or the next start fails.
- **K3 and its electronics have one channel.** If K3 sticks, a hanging Teensy no longer cuts the power. The drives
  then still stop by themselves, because they hear no commands any more (`drive_timeout` in `robot.yaml`), and the
  emergency stop works. The tests below find such a failure.
- **Power never returns by itself once a stop is over.** On the leg a welded K5 31-34 or K3 41-44, or two terminals
  that touch, can let it return for the rest of the delay, if K3 drops out for less than half a second in addition.

**What the table does not cover:**

- **Failures inside the stop relay** other than a welded contact. The relay checks itself, that is what its
  certificate is for.
- **Shorts on the circuit board,** its terminals included. `python -m electrical.pcb.shorts` tries them. No short there
  keeps a stop from cutting the power. [`boards.md`](boards.md#when-something-breaks-on-the-board) lists what else they
  do.
- **What 48 V does to the 24 V side.** If the two touch, the model lets every part live on, because a dead relay is
  the better case for a stop. In truth 48 V can destroy the stop relay, which is made for 24 V + 20 %. Ferrules, a tug
  at every wire and the measurements before the first power keep the two apart. If they touch all the same, the
  thyristor Q201 on the [circuit board](boards.md) shorts the 24 V side above 27.5 V, so that every coil drops.
- **Two failures at once.** The tests below find the hidden ones before a second one comes.

## Tests to repeat

A failure that nobody sees waits for a second one. These tests find it.

| When | Do | Right |
| --- | --- | --- |
| Before each session | Switch 24 V on. Press START before you select a profile on the computer | nothing happens |
| | Press the emergency stop | the lamps In1 and In2 on the stop relay both go out |
| | Release it, press START | two clicks, BUS LIVE lights |
| | Press the other stop button | both contactors open within the time above, BUS LIVE is almost dark 2 s later |
| Monthly | Power on, no drive plugged in. Press the small button on the Teensy: its program stops | both contactors open within 0.3 s. Then pull the 24 V adapter once: the Teensy starts anew |
| | Everything off. Take wire 410 out of terminal HB of the supervisor board, put a short wire from HB to terminal 5V. 24 V on, choose the profile | K3 stays off, In1 and In2 dark. Everything off, wire 410 back |
| | Power off. Pull K3 out of its socket, meter on its contacts 11-14, 21-24, 31-34 and 41-44 | all four open |
| | The same with K5, contacts 11-14, 21-24 and 31-34. **Do not swap the two relays** when you put them back | all three open |
| | Push K1 in by hand with a screwdriver, then K2, meter on 21-22 | 21-22 opens each time |
| Half-yearly | Without drives: set the supply's over-voltage protection to 56 V, press START, turn the voltage up slowly | power goes off between 52.9 and 53.9 V. Set 48 V and 52 V again |
| | 48 V off, 24 V on, profile chosen. Warm the plate beside TH1 with hot air, thermometer on the plate | In1 and In2 go dark between 80 and 90 °C |
| Yearly | All plugs out. Tug at every wire. Measure earth wires and 0 V links | nothing moves, each below 0.5 Ω |

[Chapter 12](../docs/guide/12-wire-the-leg.md#e4-every-stop) describes the tests with power on step by step, in E4 and
E5.

## Parts that can take the relay's place

A substitute must watch two channels and shorts between them, start on the falling edge with a feedback loop, have two
contacts that open at once and two that open after a set delay of 0 to 1.5 s, and be certified to EN ISO 13849-1.
Omron's G9SE-221-T05 does this. Its terminals carry other numbers: write them into `wiring.yaml` and the pictures
follow. If its terminal blocks cannot be pulled off, take its wires out for the tests before power.
